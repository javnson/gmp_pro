/**
 * @file detail.hpp
 * @brief One-sample PI, synchronizer, handover and damping calculations shared by PV and ESS.
 * @details Each call advances one PWM interval at PVESS_CONTROL_HZ. Use converter pu bases for voltage, power
 * and current. Angles are relative electrical radians, rates are rad/s, and a positive current leaves the
 * bridge toward the PCC.
 */

#pragma once

#include "control.hpp"
#include <cctl/ctl_component/intrinsic/complex/dq_pi.hpp>
#include <cmath>
#include <ctl/component/digital_power/inv/inv_gfm_transition.h>
#include <ctl/component/digital_power/inv/inv_gfm_vsm_ctrl.h>
#include <ctl/component/intrinsic/discrete/biquad_filter.h>

namespace pvess::detail
{
#if PVESS_CENTERED_F32
static_assert(sizeof(Real) == sizeof(float), "Centered VSM requires GMP float");
#else
static_assert(sizeof(Real) == sizeof(double), "SIL reference requires GMP double");
#endif
/** @brief Typed split-axis PI operations shared with the CTL d-q controller. */
using DqPi = cctl::ctl_component::dq_pi<Real>;
/** @brief Electrical radians per full turn. */
constexpr Real two_pi = Real(6.28318530717958647693);
/** @brief Synchronous frame frequency in Hz. */
constexpr Real fbase = Real(PVESS_GRID_HZ);
/** @brief Time per control and PWM sample in seconds. */
constexpr Real dt = Real(1.0) / Real(PVESS_CONTROL_HZ);

/**
 * @brief Prepare gains, initial operating point and optional damping poles before the first sample.
 * @details For the current PI, Kp = X fc / fbase and Ki Ts = Kp 2 pi fzero dt. The damping filter prewarps
 * its center frequency and checks discrete pole stability.
 * @tparam storage True selects storage with bidirectional handover. False selects the grid-following PV path.
 * @param[in,out] destination State replaced only after validation succeeds.
 * @param[in] config Host parameters with time in s and frequencies in Hz.
 * @return True when all enabled paths are valid. On failure the previous destination remains usable.
 */
template <bool storage> inline bool init(State& destination, const Params& config) noexcept
{
    const auto p = config.cast<Real>();
    if (!(p.x > 0 && p.r >= 0 && p.fc > 0 && p.fzero >= 0 && p.fn > 0 && p.tau > 0 && p.imax > 0 && p.vmax > 0 &&
            (!storage ||
                (p.H > 0 && p.D >= 0 && p.xv > 0 && p.rv >= 0 && p.fleak >= 0 && p.fq > 0 && two_pi * dt * p.fq < 1))))
        return false;

    if (storage && p.low && !(p.kv > 0 && p.kiv >= 0 && p.fx >= 0 && two_pi * dt * p.fx < 1))
        return false;

    if (storage && !p.low && p.damp &&
        !(p.damp >= 1 && p.damp <= 4 && std::isfinite(p.kd) && std::isfinite(p.kqj) && p.fd > 0 &&
            p.fd * dt < Real(.5) && p.bw > 0 && std::isfinite(p.bw) && p.dmax >= 0 && std::isfinite(p.dmax) &&
            (p.damp < 3 || (p.rise > 0 && p.rise <= p.fall && p.fall < p.stop && p.stop <= 1)) &&
            (p.damp != 3 || (p.head > 0 && std::isfinite(p.head)))))
        return false;

    if (storage && ((p.transfer != Transfer::reactance && (p.linear || p.low)) ||
                       (edge_transfer(p.transfer) && p.damp && !(p.transfer == Transfer::latch && p.damp == 3)) ||
                       (p.transfer == Transfer::track && !(p.track_hz > 0 && std::isfinite(p.track_hz)))))
        return false;
    if (p.protect && (!storage || p.low || p.protect < 1 || p.protect > 2 ||
                         !(p.vtrip > 0 && p.vtrip < 1 && p.itrip > 0 && p.tvi_on > 0 && p.kr >= 0 && p.recovery > 0 &&
                             p.recovery <= 1 && p.emergency > 0)))
        return false;
    if (storage && (p.dual < 0 || p.dual > 2 ||
                       (p.dual && (p.low || p.transfer != Transfer::reactance ||
                                      !(p.kv > Real(0.) && p.kiv >= Real(0.) && p.fx > Real(0.)))) ||
                       (p.emf_error != 0 && !(p.kq > Real(0.))) ||
                       (p.protect && !(p.ramp >= dt && p.arrest >= Real(0.) && p.arrest <= Real(1.) &&
                                         p.support >= Real(0.) && p.support <= Real(1.)))))
        return false;
    State s{};
    const ctl_vector2_t initial{{p.i0, 0}};
    ctl_reset_inv_gfm_handover(&s.handover, &initial);
    if (storage && p.transfer == Transfer::track)
        s.track_gain = -std::expm1(-two_pi * p.track_hz * dt);
    s.p = p;
    s.zd = p.i0 * p.r;
    s.pole = std::exp(-dt / p.tau);
    s.kp = p.x * p.fc / fbase;
    s.ki_dt = s.kp * two_pi * p.fzero * dt;
    const Real wn = two_pi * p.fn;
    s.pll_kp = (p.low ? 2 * Real(.707) : std::sqrt(Real(2.0))) * wn;
    s.pll_ki = wn * wn;

    if (storage && !p.low && p.damp)
    {
        // Prewarp the centre only. Divide the Tustin polynomials by (2 fs)^2.
        const Real t = std::tan(Real(.5) * two_pi * p.fd * dt);
        const Real b = Real(.5) * two_pi * p.bw * dt;
        const Real den = 1 + b + t * t;
        s.b0 = b / den;
        s.a1 = 2 * (t * t - 1) / den;
        s.a2 = (1 - b + t * t) / den;
        if (!(std::abs(s.a2) < 1 && std::abs(s.a1) < 1 + s.a2))
            return false;
    }
    destination = s;
    return true;
}

/**
 * @brief Advance a first-order PCC voltage filter.
 * @param[in] v Present axis voltage in pu.
 * @param[in] old Previous filtered voltage in pu.
 * @param[in] pole Discrete pole exp(-dt/tau).
 * @return Filtered voltage in pu for this sample.
 */
inline Real lowpass(Real v, Real old, Real pole)
{
    ctl_filter_IIR1_t filter{};
    filter.y1 = old;
    filter.a1 = -pole;
    filter.b0 = 1 - pole;
    return ctl_step_filter_iir1(&filter, v);
}

/**
 * @brief Apply a radial limit while preserving the d-q direction.
 * @param[in,out] d Direct-axis value in pu.
 * @param[in,out] q Quadrature-axis value on the same base.
 * @param[in] bound Positive maximum magnitude in pu.
 * @return True only when the original magnitude exceeds the radius.
 */
inline bool limit_vector(Real& d, Real& q, Real bound)
{
    const Real energy = d * d + q * q;
    if (energy <= bound * bound)
        return false;
    const Real scale = bound / std::sqrt(energy);
    d *= scale;
    q *= scale;
    return true;
}

/**
 * @brief Invert virtual impedance to form the local current request.
 * @details The scheduled and linearly blended admittances agree at a = 0 and a = 1 but generally differ
 * between them.
 * @param[in] p Validated parameters on this converter base.
 * @param[in] a Forming fraction in [0, 1], zero for GFL and one for GFM.
 * @param[in] ed Internal d voltage minus measured d voltage in pu.
 * @param[in] eq Internal q voltage minus measured q voltage in pu.
 * @param[out] rd Direct current command in pu including the operating bias.
 * @param[out] rq Quadrature current command in pu.
 * @post The resulting reference is still unlimited.
 */
inline void reference(const NativeParams& p, Real a, Real ed, Real eq, Real& rd, Real& rq)
{
    const Real r = p.linear ? p.rv : p.rv * a;
    const Real scale = a / (r * r + p.xv * p.xv);
    rd = p.i0 + scale * (r * ed + p.xv * eq);
    rq = scale * (r * eq - p.xv * ed);
}

/**
 * @brief Form the live, captured or tracked reference in local d-q.
 * @details The edge laws change synchronization source when fired. Only release of the stored mismatch
 * follows the continuous progress variable. A reverse transition releases with 1-a.
 * @param[in,out] s Local state of one converter.
 * @param[in] x Boundary sample in common d-q, with positive current toward the PCC.
 * @param[in] v Filtered local PCC voltage in pu.
 * @param[in] i Boundary bridge current in local coordinates in pu.
 * @param[in,out] o Input synchronization weight and output current and mismatch vectors in pu.
 * @post The handover history and diagnostic record are updated.
 */
inline void transfer_reference(State& s,
    const NativeInput& x,
    const ctl_vector2_t& v,
    const ctl_vector2_t& i,
    NativeOutput& o)
{
    const auto& p = s.p;
    const ctl_vector2_t following{{p.i0, 0}};
    ctl_vector2_t forming{};
    reference(p, Real(1.), s.emf - v.dat[0], -v.dat[1], forming.dat[0], forming.dat[1]);
    ctl_vector2_t cmd{};
    if (p.transfer == Transfer::blend)
        ctl_mix_inv_gfm_reference(&following, &forming, o.sync, &cmd);
    else
    {
        const auto& active = x.reverse ? forming : following;
        const auto& target = x.reverse ? following : forming;
        if (!x.fired)
        {
            cmd = active;
            // Standby follows the limited reference of the active controller.
            ctl_vector2_t applied = active;
            limit_vector(applied.dat[0], applied.dat[1], p.imax);
            ctl_track_inv_gfm_reference(&s.handover, &applied, &target, s.track_gain);
        }
        else
        {
            const Real w = x.reverse ? Real(1.) - x.a : x.a;
            if (p.transfer == Transfer::match && !x.reverse)
            {
                const ctl_vector2_t measured{{v.dat[0], 0}}, live{{s.emf, 0}};
                ctl_vector2_t held{};
                ctl_match_inv_gfm_reference(&s.handover, &measured, &live, w, &held);
                reference(p, Real(1.), held.dat[0] - v.dat[0], -v.dat[1], cmd.dat[0], cmd.dat[1]);
            }
            else if (p.transfer == Transfer::match)
                // Inverting the measured P,Q at the same nonzero v gives i.
                ctl_match_inv_gfm_reference(&s.handover, &i, &target, w, &cmd);
            else
                ctl_release_inv_gfm_reference(&s.handover, &target, w, p.transfer == Transfer::latch, &cmd);
            o.corr_d = cmd.dat[0] - target.dat[0];
            o.corr_q = cmd.dat[1] - target.dat[1];
        }
    }
    o.rd = cmd.dat[0];
    o.rq = cmd.dat[1];
}

/**
 * @brief Interpolate the release gate with zero slope at both ends.
 * @param[in] t Dimensionless progress, clipped to [0, 1].
 * @return Cubic gate value from zero to one.
 */
inline Real smooth(Real t)
{
    t = ctl_sat(t, Real(1.), Real(0.));
    return t * t * (3 - 2 * t);
}

/**
 * @brief Advance one axis of the supplementary voltage band-pass filter.
 * @param[in] s Controller with coefficients obtained from fd and bw in Hz.
 * @param[in,out] memory Two-sample history belonging to this axis only.
 * @param[in] v Local voltage deviation in pu.
 * @return Filtered deviation in pu at the current sample.
 */
inline Real bandpass(const State& s, State::Biquad& memory, Real v)
{
    ctl_biquad_filter_t f{};
    f.a[0] = s.a1;
    f.a[1] = s.a2;
    f.b[0] = s.b0;
    f.b[2] = -s.b0;
    f.x[0] = memory.x1;
    f.x[1] = memory.x2;
    f.y[0] = memory.y1;
    f.y[1] = memory.y2;
    const Real y = ctl_step_biquad_filter(&f, v);
    memory = {f.x[0], f.x[1], f.y[0], f.y[1]};
    return y;
}

/**
 * @brief Inject a scheduled correction before the common current limiter.
 * @details While enabled the filters run even at a closed transition window. Mode 3 caps the injection at the
 * remaining current reserve. A full protection hold resets filter memory at the caller.
 * @param[in,out] s Local state of one converter.
 * @param[in] a Forming fraction in [0, 1], zero for GFL and one for GFM.
 * @param[in] vloc Filtered local d-q PCC voltage in pu.
 * @param[in,out] o Local current command, gate, window and injected current in pu.
 * @post Writes the local correction and advances both filter histories.
 */
inline void damping(State& s, Real a, const ctl_vector2_t& vloc, NativeOutput& o)
{
    const auto& p = s.p;
    const Real d = bandpass(s, s.bpd, vloc.dat[0] - Real(1.));
    const Real q = bandpass(s, s.bpq, vloc.dat[1]);
    o.bp = std::hypot(d, q);
    if (p.damp == 1)
        o.window = Real(1.);
    else if (p.damp == 2)
        o.window = 4 * a * (1 - a);
    else
        o.window = smooth(a / p.rise) * smooth((p.stop - a) / (p.stop - p.fall));

    o.gate = Real(1.);
    Real cap = p.dmax;
    if (p.damp == 3)
    {
        const Real reserve = p.imax - std::hypot(o.rd, o.rq);
        o.gate = smooth(reserve / p.head);
        if (reserve < cap)
            cap = reserve;
    }
    o.gate *= s.enable;
    const Real weight = o.window * o.gate;
    // Skip even addition of signed zero, preserving endpoint bits.
    if (weight == 0 || cap <= 0)
        return;
    o.add_d = -weight * (p.kd * d - p.kqj * q);
    o.add_q = -weight * (p.kd * q + p.kqj * d);
    limit_vector(o.add_d, o.add_q, cap);
    o.rd += o.add_d;
    o.rq += o.add_q;
}

/**
 * @brief Detect voltage sag or overcurrent using measurements available at this sample.
 * @details The trigger uses the previous mean PCC voltage and present bridge current. The actual grid
 * strength and experiment event time are not inputs.
 * @param[in,out] s Local state of one converter.
 * @param[in] x Boundary sample in common d-q, with positive current toward the PCC.
 * @param[in,out] o Fault weight and transient virtual resistance in pu.
 * @post The hold counter and release fraction update once per sample.
 */
inline void fault_update(State& s, const NativeInput& x, NativeOutput& o)
{
    const auto& p = s.p;
    const Real cur = std::hypot(x.id, x.iq);
    if (std::hypot(x.vd, x.vq) < p.vtrip || cur > p.itrip)
        s.hold = int(std::ceil(p.recovery / dt));
    if (s.hold > 0)
    {
        --s.hold;
        s.enable = Real(0.);
    }
    else if (s.enable < Real(1.))
        s.enable = std::fmin(Real(1.), s.enable + dt / p.ramp);
    o.fault = Real(1.) - s.enable;
    if (p.protect == 2 && cur > p.tvi_on)
        o.tvi = std::fmin(Real(.55), p.kr * (cur - p.tvi_on));
}

/**
 * @brief Blend in a fault command with q-axis priority.
 * @details Negative local q current supplies positive reactive power when the PCC lies on +d.
 * @param[in] s Controller state with filtered PCC voltage.
 * @param[in] x Boundary sample in common d-q, with positive current toward the PCC.
 * @param[in] ph Local orientation [sin(theta), cos(theta)] computed from relative electrical radians.
 * @param[in,out] o Local reference in pu and active fault weight.
 * @post The d-axis request uses the current radius remaining after q support.
 */
inline void reactive_priority(const State& s, const NativeInput& x, const ctl_vector2_t& ph, NativeOutput& o)
{
    const auto& p = s.p;
    const Real weight = p.support * o.fault;
    if (weight <= 0)
        return;
    const Real bound = std::fmin(p.imax, p.emergency);
    const Real sag = std::fmax(Real(0.), Real(1.) - std::hypot(s.hd, s.hq));
    // Transient conductance applied only while substituting a fault reference.
    // At constant PCC voltage this innovation decays identically to zero.
    const Real d = p.transient * (s.hd - x.vd), q = p.transient * (s.hq - x.vq);
    const Real iq = ctl_sat(-p.qgain * sag + q * ph.dat[1] - d * ph.dat[0], bound, -bound);
    const Real head = std::sqrt(std::fmax(Real(0.), bound * bound - iq * iq));
    const Real id = ctl_sat(p.i0 * (Real(1.) - p.curtail * sag) + d * ph.dat[1] + q * ph.dat[0], head, -head);
    o.rd += weight * (id - o.rd);
    o.rq += weight * (iq - o.rq);
}

/**
 * @brief Advance the virtual swing and reactive-power droop at the control rate.
 * @details The GMP VSM expects Hz. Single precision centers the frequency around zero to preserve small
 * increments. Only reactive power is filtered in this model.
 * @param[in,out] s Local state of one converter.
 * @param[in] h Common-frame filtered PCC voltage in pu.
 * @param[in] i Common-frame bridge current in pu, positive toward the PCC.
 * @post Stores virtual speed deviation in pu, filtered reactive power in pu and internal voltage
 * in pu.
 */
inline void vsm_step(State& s, ctl_vector2_t& h, ctl_vector2_t& i)
{
    const auto& p = s.p;
    inv_gfm_vsm_ctrl_t vsm{};
#if PVESS_CENTERED_F32
    // In single precision a tiny swing increment can be lost if added to 50 Hz.
    // The GMP VSM uses only the deviation from nominal, so shift both by -50 Hz.
    vsm.frequency_nominal_hz = 0;
    vsm.frequency_ref_hz = fbase * s.omega;
#else
    vsm.frequency_nominal_hz = fbase;
    vsm.frequency_ref_hz = fbase * (1 + s.omega);
#endif
    vsm.inertia_s = 2 * p.H / fbase;
    vsm.damping_pu_per_hz = p.D / fbase;
    vsm.inv_fs = dt;
    vsm.voltage_nominal = Real(1.0);
    vsm.q_droop_v_per_pu = p.kq;
    // Unconstrained swing and droop in the small-signal model.
    vsm.frequency_delta_limit_hz = Real(1e12);
    vsm.voltage_min = -Real(1e12);
    vsm.voltage_max = Real(1e12);
    vsm.power_lpf[0].b0 = Real(1.0);
    vsm.power_lpf[1].b0 = two_pi * p.fq * dt;
    vsm.power_lpf[1].a1 = vsm.power_lpf[1].b0 - Real(1.0);
    vsm.power_lpf[1].y1 = s.qf;
    ctl_attach_inv_gfm_vsm(&vsm, &h, &i);
    ctl_set_inv_gfm_vsm_power_reference(&vsm, p.i0, 0);
    ctl_enable_inv_gfm_vsm(&vsm);
    ctl_step_inv_gfm_vsm(&vsm);
    s.omega = (vsm.frequency_ref_hz - vsm.frequency_nominal_hz) / fbase;
    s.qf = vsm.pq_filt.dat[1];
    s.emf = vsm.vdq_ref.dat[0];
}

/**
 * @brief Commit both voltage-loop integrals after limiting the current request.
 * @details Use the same axes for errors and residuals. In low mode they are common d-q. In dual mode they are
 * local d-q.
 * @param[in,out] s Local state of one converter.
 * @param[in] a Forming fraction in [0, 1], zero for GFL and one for GFM.
 * @param[in] gain Integral gain per second, including the standby policy.
 * @param[in] ed Effective direct voltage error in pu.
 * @param[in] eq Effective quadrature voltage error in pu.
 * @param[in] rd Applied minus requested d current in pu.
 * @param[in] rq Applied minus requested q current in pu.
 * @post The stored integral current for the next sample includes standby decay at (1-a)*2*pi*fx
 * per second.
 */
inline void update_voltage_integral(State& s, Real a, Real gain, Real ed, Real eq, Real rd, Real rq)
{
    const Real leak = (Real(1) - a) * two_pi * s.p.fx;
    s.zvd = DqPi::ctl_step_dq_pi_axis_integral(s.zvd, ed, rd, s.p.kv, gain, leak, dt);
    s.zvq = DqPi::ctl_step_dq_pi_axis_integral(s.zvq, eq, rq, s.p.kv, gain, leak, dt);
}

/**
 * @brief Apply PI back-calculation after the voltage limiter.
 * @details The stored gain already contains the sample interval, so the split PI receives a unit time
 * increment and zero leakage.
 * @param[in,out] s Local state of one converter.
 * @param[in] ed Direct current error in pu.
 * @param[in] eq Quadrature current error in pu.
 * @param[in] rd Applied minus requested d voltage projected into the PI frame (pu).
 * @param[in] rq Applied minus requested q voltage in that frame (pu).
 * @post Both integral voltage states advance exactly once.
 */
inline void update_current_integral(State& s, Real ed, Real eq, Real rd, Real rq)
{
    s.zd = DqPi::ctl_step_dq_pi_axis_integral(s.zd, ed, rd, s.kp, s.ki_dt, Real(0), Real(1));
    s.zq = DqPi::ctl_step_dq_pi_axis_integral(s.zq, eq, rq, s.kp, s.ki_dt, Real(0), Real(1));
}

/**
 * @brief Form the high-frequency storage voltage-loop command in local coordinates.
 * @details Use the instantaneous capacitor voltage at the PWM boundary. The series-resistance correction is
 * valid at the fundamental. Mode 1 schedules the virtual reactance from 5 Xv to Xv and mode 2 holds Xv fixed.
 * @param[in,out] s Local state of one converter.
 * @param[in] x Boundary sample in common d-q, with positive current toward the PCC.
 * @param[in] a Forming fraction in [0, 1], zero for GFL and one for GFM.
 * @param[in] ph Local orientation [sin(theta), cos(theta)] computed from relative electrical radians.
 * @param[in] iloc Local bridge current in pu.
 * @param[in,out] o Local d-q current request in pu before the common limiter.
 * @post Updates the voltage PI using its own circular current limit.
 */
inline void dual_reference(State& s,
    const NativeInput& x,
    Real a,
    const ctl_vector2_t& ph,
    const ctl_vector2_t& iloc,
    NativeOutput& o)
{
    const auto& p = s.p;
    const Real vd = ph.dat[1] * x.vcd + ph.dat[0] * x.vcq;
    const Real vq = ph.dat[1] * x.vcq - ph.dat[0] * x.vcd;
    // The fixed fundamental ESR correction (1 + j Bc Rc) maps the nominal
    // capacitor phasor to 1 + j0. This is not broadband ESR cancellation.
    const Real id = iloc.dat[0] - p.i0, iq = iloc.dat[1];
    const Real xv = p.xv * (p.dual == 1 ? Real(5.) - Real(4.) * a : Real(1.));
    const Real ed = s.emf - (vd - p.bc_rc * vq) - p.rv * id + xv * iq;
    const Real eq = -(vq + p.bc_rc * vd) - p.rv * iq - xv * id;
    o.rd = p.i0 + a * DqPi::ctl_dq_pi_axis_command(p.kv, ed, s.zvd, Real(0));
    o.rq = a * DqPi::ctl_dq_pi_axis_command(p.kv, eq, s.zvq, Real(0));

    // Back-calculate the outer PI against its own circular current limit.
    // Actual limiting, supplementary damping and inner-loop anti-windup are
    // applied in the shared path. The leaky standby PI needs no division by a.
    const Real mag = std::hypot(o.rd, o.rq);
    const Real residual = mag > p.imax ? p.imax / mag - Real(1.) : Real(0.);
    update_voltage_integral(s, a, p.kiv, ed, eq, residual * o.rd, residual * o.rq);
}

/**
 * @brief Evaluate the low-frequency voltage and current loops in the common frame.
 * @details Use common axes for both integrals. Account for X J i only once. At zero forming weight the
 * disconnected voltage integrator decays without tracking a clipped GFL bias.
 * @tparam storage True selects storage with bidirectional handover. False selects the grid-following PV path.
 * @param[in,out] s Local state of one converter.
 * @param[in] x Boundary sample in common d-q, with positive current toward the PCC.
 * @param[in] a Forming fraction in [0, 1], zero for GFL and one for GFM.
 * @param[in] ph Local orientation [sin(theta), cos(theta)] computed from relative electrical radians.
 * @param[in,out] o Common-frame d-q current and voltage requests in pu and limiter flags.
 * @post Updates the active integrators after their respective limiters.
 */
template <bool storage>
inline void low_current(State& s, const NativeInput& x, Real a, const ctl_vector2_t& ph, NativeOutput& o)
{
    const auto& p = s.p;
    const Real bd = p.i0 * ph.dat[1];
    const Real bq = p.i0 * ph.dat[0];
    o.rd = bd;
    o.rq = bq;
    if constexpr (storage)
    {
        // Virtual impedance acts on i - I0*n, preserving both equilibria.
        const Real vd = s.emf * ph.dat[1] - s.hd - p.rv * (x.id - bd) + p.xv * (x.iq - bq);
        const Real vq = s.emf * ph.dat[0] - s.hq - p.rv * (x.iq - bq) - p.xv * (x.id - bd);
        const Real rd = bd + a * DqPi::ctl_dq_pi_axis_command(p.kv, vd, s.zvd, Real(0));
        const Real rq = bq + a * DqPi::ctl_dq_pi_axis_command(p.kv, vq, s.zvq, Real(0));
        o.rd = rd;
        o.rq = rq;
        if (limit_vector(o.rd, o.rq, p.imax))
            o.limit |= 1;
        // At a=0 only the GFL bias may clip. Never feed its residual into
        // the disconnected voltage regulator, even when imax < |I0|.
        const Real gain = a > Real(0.) ? p.kiv : Real(0.);
        update_voltage_integral(s, a, gain, a * vd, a * vq, o.rd - rd, o.rq - rq);
    }
    else if (limit_vector(o.rd, o.rq, p.imax))
        o.limit |= 1;

    const Real ed = o.rd - x.id;
    const Real eq = o.rq - x.iq;
    const Real ud = DqPi::ctl_dq_pi_axis_command(s.kp, ed, s.zd, s.hd - p.x * x.iq);
    const Real uq = DqPi::ctl_dq_pi_axis_command(s.kp, eq, s.zq, s.hq + p.x * x.id);
    o.ud = ud;
    o.uq = uq;
    if (limit_vector(o.ud, o.uq, p.vmax))
        o.limit |= 2;
    update_current_integral(s, ed, eq, o.ud - ud, o.uq - uq);
}

/**
 * @brief Advance one controller using only measurements available at this boundary.
 * @details Call once per control tick after initialization. Capture angle, swing and inner PI telemetry
 * before integration. The angle remains unwrapped so that a cycle slip stays observable.
 * @tparam storage True selects storage with bidirectional handover. False selects the grid-following PV path.
 * @param[in,out] s Local state of one converter.
 * @param[in] sample Host measurements and commanded forming fraction for this PWM interval.
 * @return Requested common-frame bridge voltage and diagnostics before PWM delay.
 */
template <bool storage> inline Output step(State& s, const Input& sample) noexcept
{
    const auto x = sample.cast<Real>();
    const auto& p = s.p;
    const Real a = storage ? ctl_sat(x.a, Real(1.), Real(0.)) : Real(0.);
    if constexpr (storage)
    {
        if (!x.fired && s.edge)
            ctl_reset_inv_gfm_handover(&s.handover, &s.handover.last);
        if (x.fired && !s.edge)
        {
            if (p.angle_error != Real(0.))
                s.theta = ctl_takeover_inv_gfm_angle(s.theta, p.angle_error);
            if (p.emf_error != Real(0.))
            {
                s.emf += p.emf_error;
                s.qf -= p.emf_error / p.kq;
            }
        }
        s.edge = x.fired;
    }
    s.hd = lowpass(x.vd, s.hd, s.pole);
    s.hq = lowpass(x.vq, s.hq, s.pole);
    ctl_vector2_t h{{s.hd, s.hq}}, i{{x.id, x.iq}};
    const ctl_vector2_t ph{{std::sin(s.theta), std::cos(s.theta)}};
    ctl_vector2_t vloc{}, iloc{};
    ctl_ct_park2(&h, &ph, &vloc);
    ctl_ct_park2(&i, &ph, &iloc);

    NativeOutput o{};
    o.sync = storage && edge_transfer(p.transfer) ? Real(x.fired != x.reverse) : a;
    o.hd = s.hd;
    o.hq = s.hq;
    o.zd = s.zd;
    o.zq = s.zq;
    o.p = s.hd * x.id + s.hq * x.iq;
    o.q = s.hq * x.id - s.hd * x.iq;
    o.theta = s.theta;
    o.pll = s.pll_kp * vloc.dat[1] + s.pll_int;
    o.omega = s.omega;
    o.emf = s.emf;
    if (p.low)
        low_current<storage>(s, x, a, ph, o);
    else
    {
        o.rd = p.i0;
        if constexpr (storage)
        {
            if (p.dual)
                dual_reference(s, x, a, ph, iloc, o);
            else if (p.transfer == Transfer::reactance)
                reference(p, a, s.emf - vloc.dat[0], -vloc.dat[1], o.rd, o.rq);
            else
                transfer_reference(s, x, vloc, iloc, o);
            o.raw_d = o.rd - o.corr_d;
            o.raw_q = o.rq - o.corr_q;
            if (p.protect)
                fault_update(s, x, o);
            if (p.damp && s.enable > Real(0.))
                damping(s, a, vloc, o);
            else if (p.damp)
                s.bpd = s.bpq = State::Biquad{};
            if (p.protect == 2)
                reactive_priority(s, x, ph, o);
        }
        else if (p.dc_h > Real(0.))
        {
            const Real wn = two_pi * p.dc_hz;
            const Real gain = 2 * p.dc_h * wn;
            const Real err = x.dc - Real(1.);
            o.rd += Real(1.414213562373095) * gain * err + s.dc_int;
            s.dc_int += dt * (gain * wn * err + wn * (ctl_sat(o.rd, p.imax, -p.imax) - o.rd));
        }
        o.before = std::hypot(o.rd, o.rq);
        if (limit_vector(o.rd, o.rq, p.imax))
            o.limit |= 1;

        const Real ed = o.rd - iloc.dat[0];
        const Real eq = o.rq - iloc.dat[1];
        const ctl_vector2_t pi_output{{DqPi::ctl_dq_pi_axis_command(s.kp, ed, s.zd, Real(0)),
            DqPi::ctl_dq_pi_axis_command(s.kp, eq, s.zq, Real(0))}};
        ctl_vector2_t corr{};
        ctl_ct_ipark2(&pi_output, &ph, &corr);
        const Real ud = s.hd - p.x * x.iq + corr.dat[0];
        const Real uq = s.hq + p.x * x.id + corr.dat[1];
        o.ud = ud;
        o.uq = uq;
        if (o.tvi > Real(0.))
        {
            o.ud -= o.tvi * x.id;
            o.uq -= o.tvi * x.iq;
        }
        if (limit_vector(o.ud, o.uq, p.vmax))
            o.limit |= 2;

        // Explicit integrator plus back-calculation with tracking gain Ki/Kp.
        const ctl_vector2_t residual{{o.ud - ud, o.uq - uq}};
        ctl_vector2_t tracking{};
        ctl_ct_park2(&residual, &ph, &tracking);
        update_current_integral(s, ed, eq, tracking.dat[0], tracking.dat[1]);
    }

    Real rate = o.pll;
    if constexpr (storage)
    {
        inv_gfm_transition_t tr{};
        tr.blend = o.sync;
        const ctl_vector2_t tracking_rate{{o.pll, s.pll_ki * vloc.dat[1]}};
        const ctl_vector2_t forming_rate{{two_pi * fbase * s.omega, -two_pi * p.fleak * s.pll_int}};
        ctl_vector2_t mixed{};
        ctl_blend_inv_gfm_transition(&tr, &tracking_rate, &forming_rate, &mixed);
        rate = mixed.dat[0];
        s.pll_int += dt * mixed.dat[1];
        vsm_step(s, h, i);
        // A current-limited converter cannot supply the VSM torque request.
        // Reduce windup and align against measured local q voltage on hold.
        if (p.protect == 2 && o.fault > Real(0.) && p.arrest > Real(0.))
        {
            const Real weight = o.fault * p.arrest;
            rate += weight * (p.align * vloc.dat[1] - rate);
            s.omega += weight * ((o.omega - s.omega) - dt * Real(200.) * o.omega);
            s.pll_int += weight * (-dt * Real(100.) * s.pll_int);
        }
    }
    else
        s.pll_int += dt * s.pll_ki * vloc.dat[1];
    s.theta += dt * rate; // unwrapped relative angle, retained to detect cycle slips
    return o.cast<double>();
}
} // namespace pvess::detail
