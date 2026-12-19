#pragma once

#include <cmath>
#include <stdexcept>
#include "control.hpp"
#include <ctl/component/digital_power/inv/inv_gfm_transition.h>
#include <ctl/component/digital_power/inv/inv_gfm_vsm_ctrl.h>

namespace pvess::detail {
static_assert(sizeof(ctrl_gt) == sizeof(double), "SIL reference requires GMP double");
constexpr double two_pi = 6.28318530717958647693;
constexpr double fbase = 50.0;
constexpr double dt = 1.0 / 20000.0;

template<bool storage>
inline void init(State& s, const Params& p)
{
    if (!(p.x > 0 && p.r >= 0 && p.fc > 0 && p.fzero >= 0 && p.fn > 0 &&
          p.tau > 0 && p.imax > 0 && p.vmax > 0 &&
          (!storage || (p.H > 0 && p.D >= 0 && p.xv > 0 && p.rv >= 0 &&
                        p.fleak >= 0 && p.fq > 0 && two_pi * dt * p.fq < 1))))
        throw std::invalid_argument("Invalid PV/ESS control parameters");

    if (storage && p.low &&
        !(p.kv > 0 && p.kiv >= 0 && p.fx >= 0 && two_pi * dt * p.fx < 1))
        throw std::invalid_argument("Invalid low-band voltage PI parameters");

    s = State{};
    s.p = p;
    s.zd = p.i0 * p.r;
    s.pole = std::exp(-dt / p.tau);
    s.kp = p.x * p.fc / fbase;
    s.ki_dt = s.kp * two_pi * p.fzero * dt;
    const double wn = two_pi * p.fn;
    s.pll_kp = (p.low ? 2 * .707 : std::sqrt(2.0)) * wn;
    s.pll_ki = wn * wn;
}

inline double lowpass(double v, double old, double pole)
{
    ctl_filter_IIR1_t filter{};
    filter.y1 = old;
    filter.a1 = -pole;
    filter.b0 = 1 - pole;
    return ctl_step_filter_iir1(&filter, v);
}

inline bool limit_vector(double& d, double& q, double bound)
{
    const double energy = d*d + q*q;
    if (energy <= bound*bound)
        return false;
    const double scale = bound / std::sqrt(energy);
    d *= scale;
    q *= scale;
    return true;
}

// Form the current increment in local dq by explicitly inverting R I + X J.
// a Y(1) and a (a R I + X J)^-1 are equal at a=0,1 only.
inline void reference(const Params& p, double a, double ed, double eq, double& rd, double& rq)
{
    const double r = p.linear ? p.rv : p.rv * a;
    const double scale = a / (r*r + p.xv*p.xv);
    rd = p.i0 + scale * (r*ed + p.xv*eq);
    rq = scale * (r*eq - p.xv*ed);
}

// GMP VSM uses Hz, the paper uses pu speed. P is unfiltered; the Q filter
// advances by forward Euler. No control state or pointer is shared across calls.
inline void vsm_step(State& s, ctl_vector2_t& h, ctl_vector2_t& i)
{
    const auto& p = s.p;
    inv_gfm_vsm_ctrl_t vsm{};
    vsm.frequency_nominal_hz = fbase;
    vsm.frequency_ref_hz = fbase * (1 + s.omega);
    vsm.inertia_s = 2 * p.H / fbase;
    vsm.damping_pu_per_hz = p.D / fbase;
    vsm.inv_fs = dt;
    vsm.voltage_nominal = 1.0;
    vsm.q_droop_v_per_pu = p.kq;
    // Unconstrained swing and droop in the small-signal model.
    vsm.frequency_delta_limit_hz = 1e12;
    vsm.voltage_min = -1e12;
    vsm.voltage_max = 1e12;
    vsm.power_lpf[0].b0 = 1.0;
    vsm.power_lpf[1].b0 = two_pi * p.fq * dt;
    vsm.power_lpf[1].a1 = vsm.power_lpf[1].b0 - 1.0;
    vsm.power_lpf[1].y1 = s.qf;
    ctl_attach_inv_gfm_vsm(&vsm, &h, &i);
    ctl_set_inv_gfm_vsm_power_reference(&vsm, p.i0, 0);
    ctl_enable_inv_gfm_vsm(&vsm);
    ctl_step_inv_gfm_vsm(&vsm);
    s.omega = (vsm.frequency_ref_hz - fbase) / fbase;
    s.qf = vsm.pq_filt.dat[1];
    s.emf = vsm.vdq_ref.dat[0];
}

// Low band uses common synchronous coordinates for BOTH integrators. The
// physical inductance accounts for R*i and -X*J*i. Add +X*J*i once here.
// A local PI would add a spurious linear term R*I0*theta to the q command.
template<bool storage>
inline void low_current(State& s, const Input& x, double a, const ctl_vector2_t& ph, Output& o)
{
    const auto& p = s.p;
    const double bd = p.i0 * ph.dat[1];
    const double bq = p.i0 * ph.dat[0];
    o.rd = bd;
    o.rq = bq;
    if constexpr (storage)
    {
        // Virtual impedance acts on i - I0*n, preserving both equilibria.
        const double vd = s.emf*ph.dat[1] - s.hd - p.rv*(x.id-bd) + p.xv*(x.iq-bq);
        const double vq = s.emf*ph.dat[0] - s.hq - p.rv*(x.iq-bq) - p.xv*(x.id-bd);
        const double rd = bd + a*(p.kv*vd + s.zvd);
        const double rq = bq + a*(p.kv*vq + s.zvq);
        o.rd = rd;
        o.rq = rq;
        if (limit_vector(o.rd, o.rq, p.imax))
            o.limit |= 1;
        // At a=0 only the GFL bias may clip. Never feed its residual into
        // the disconnected voltage regulator, even when imax < |I0|.
        const double leak = (1-a) * two_pi * p.fx;
        const double gain = a > 0. ? p.kiv : 0.;
        s.zvd += dt * (gain*(a*vd + (o.rd-rd)/p.kv) - leak*s.zvd);
        s.zvq += dt * (gain*(a*vq + (o.rq-rq)/p.kv) - leak*s.zvq);
    }
    else if (limit_vector(o.rd, o.rq, p.imax))
        o.limit |= 1;

    const double ed = o.rd - x.id;
    const double eq = o.rq - x.iq;
    const double ud = s.hd - p.x*x.iq + s.kp*ed + s.zd;
    const double uq = s.hq + p.x*x.id + s.kp*eq + s.zq;
    o.ud = ud;
    o.uq = uq;
    if (limit_vector(o.ud, o.uq, p.vmax))
        o.limit |= 2;
    s.zd += s.ki_dt * (ed + (o.ud-ud)/s.kp);
    s.zq += s.ki_dt * (eq + (o.uq-uq)/s.kp);
}

template<bool storage>
inline Output step(State& s, const Input& x)
{
    const auto& p = s.p;
    const double a = storage ? ctl_sat(x.a, 1., 0.) : 0.;
    s.hd = lowpass(x.vd, s.hd, s.pole);
    s.hq = lowpass(x.vq, s.hq, s.pole);
    ctl_vector2_t h{{s.hd, s.hq}}, i{{x.id, x.iq}};
    const ctl_vector2_t ph{{std::sin(s.theta), std::cos(s.theta)}};
    ctl_vector2_t vloc{}, iloc{};
    ctl_ct_park2(&h, &ph, &vloc);
    ctl_ct_park2(&i, &ph, &iloc);

    Output o{};
    o.hd = s.hd;
    o.hq = s.hq;
    o.zd = s.zd;
    o.zq = s.zq;
    o.p = s.hd*x.id + s.hq*x.iq;
    o.q = s.hq*x.id - s.hd*x.iq;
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
            reference(p, a, s.emf - vloc.dat[0], -vloc.dat[1], o.rd, o.rq);
        if (limit_vector(o.rd, o.rq, p.imax))
            o.limit |= 1;

        const double ed = o.rd - iloc.dat[0];
        const double eq = o.rq - iloc.dat[1];
        const ctl_vector2_t pi_output{{s.zd + s.kp*ed, s.zq + s.kp*eq}};
        ctl_vector2_t corr{};
        ctl_ct_ipark2(&pi_output, &ph, &corr);
        const double ud = s.hd - p.x*x.iq + corr.dat[0];
        const double uq = s.hq + p.x*x.id + corr.dat[1];
        o.ud = ud;
        o.uq = uq;
        if (limit_vector(o.ud, o.uq, p.vmax))
            o.limit |= 2;

        // Explicit integrator plus back-calculation with tracking gain Ki/Kp.
        const ctl_vector2_t residual{{o.ud - ud, o.uq - uq}};
        ctl_vector2_t tracking{};
        ctl_ct_park2(&residual, &ph, &tracking);
        s.zd += s.ki_dt * (ed + tracking.dat[0]/s.kp);
        s.zq += s.ki_dt * (eq + tracking.dat[1]/s.kp);
    }

    double rate = o.pll;
    if constexpr (storage)
    {
        inv_gfm_transition_t tr{};
        tr.blend = a;
        const ctl_vector2_t tracking_rate{{o.pll, s.pll_ki * vloc.dat[1]}};
        const ctl_vector2_t forming_rate{{two_pi * fbase * s.omega, -two_pi * p.fleak * s.pll_int}};
        ctl_vector2_t mixed{};
        ctl_blend_inv_gfm_transition(&tr, &tracking_rate, &forming_rate, &mixed);
        rate = mixed.dat[0];
        s.pll_int += dt * mixed.dat[1];
        vsm_step(s, h, i);
    }
    else
        s.pll_int += dt * s.pll_ki * vloc.dat[1];
    s.theta += dt * rate; // unwrapped relative angle, retained to detect cycle slips
    return o;
}
} // namespace pvess
