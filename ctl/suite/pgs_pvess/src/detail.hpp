#pragma once

#include "control.hpp"
#include "dual_loop.hpp"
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
constexpr Real two_pi = Real(6.28318530717958647693);
constexpr Real fbase = Real(PVESS_GRID_HZ);
constexpr Real dt = Real(1.0) / Real(PVESS_CONTROL_HZ);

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

inline Real lowpass(Real v, Real old, Real pole)
{
    ctl_filter_IIR1_t filter{};
    filter.y1 = old;
    filter.a1 = -pole;
    filter.b0 = 1 - pole;
    return ctl_step_filter_iir1(&filter, v);
}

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

// Form the current increment in local dq by explicitly inverting R I + X J.
// a Y(1) and a (a R I + X J)^-1 are equal at a=0,1 only.
inline void reference(const NativeParams& p, Real a, Real ed, Real eq, Real& rd, Real& rq)
{
    const Real r = p.linear ? p.rv : p.rv * a;
    const Real scale = a / (r * r + p.xv * p.xv);
    rd = p.i0 + scale * (r * ed + p.xv * eq);
    rq = scale * (r * eq - p.xv * ed);
}

// All candidates use the same *local* dq coordinates and the same current PI.
// Input a is scheduled in the GFM direction. Edge transfers use it only to
// release a stored value, not to interpolate PLL / VSM rates.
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

inline Real smooth(Real t)
{
    t = ctl_sat(t, Real(1.), Real(0.));
    return t * t * (3 - 2 * t);
}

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

// The inputs and the injected current are LOCAL dq. Filtering runs before
// scheduling, never freezes at a closed window and never receives clamp error.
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

// The detector sees the last period mean voltage and the boundary current,
// never the experiment's event clock, future samples or true grid strength.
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

// GMP VSM uses Hz, the paper uses pu speed. P is unfiltered; the Q filter
// advances by forward Euler. No control state or pointer is shared across calls.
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

// Low band uses common synchronous coordinates for BOTH integrators. The
// physical inductance accounts for R*i and -X*J*i. Add +X*J*i once here.
// A local PI would add a spurious linear term R*I0*theta to the q command.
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
        const Real rd = bd + a * (p.kv * vd + s.zvd);
        const Real rq = bq + a * (p.kv * vq + s.zvq);
        o.rd = rd;
        o.rq = rq;
        if (limit_vector(o.rd, o.rq, p.imax))
            o.limit |= 1;
        // At a=0 only the GFL bias may clip. Never feed its residual into
        // the disconnected voltage regulator, even when imax < |I0|.
        const Real leak = (1 - a) * two_pi * p.fx;
        const Real gain = a > Real(0.) ? p.kiv : Real(0.);
        s.zvd += dt * (gain * (a * vd + (o.rd - rd) / p.kv) - leak * s.zvd);
        s.zvq += dt * (gain * (a * vq + (o.rq - rq) / p.kv) - leak * s.zvq);
    }
    else if (limit_vector(o.rd, o.rq, p.imax))
        o.limit |= 1;

    const Real ed = o.rd - x.id;
    const Real eq = o.rq - x.iq;
    const Real ud = s.hd - p.x * x.iq + s.kp * ed + s.zd;
    const Real uq = s.hq + p.x * x.id + s.kp * eq + s.zq;
    o.ud = ud;
    o.uq = uq;
    if (limit_vector(o.ud, o.uq, p.vmax))
        o.limit |= 2;
    s.zd += s.ki_dt * (ed + (o.ud - ud) / s.kp);
    s.zq += s.ki_dt * (eq + (o.uq - uq) / s.kp);
}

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
        const ctl_vector2_t pi_output{{s.zd + s.kp * ed, s.zq + s.kp * eq}};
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
        s.zd += s.ki_dt * (ed + tracking.dat[0] / s.kp);
        s.zq += s.ki_dt * (eq + tracking.dat[1] / s.kp);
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
