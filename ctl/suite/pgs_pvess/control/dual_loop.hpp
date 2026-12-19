#pragma once

#include "control.hpp"
#include <cmath>

namespace pvess::detail {

// High-band ESS outer voltage PI. 'dual=1' sweeps X from 5 Xv to Xv,
// 'dual=2' keeps Xv fixed. Both paths release the same voltage-loop output
// by a. Reuse the two low-band PI states only in this mutually exclusive mode.
// ph = (sin theta, cos theta), iloc = local bridge current. x.vc is the
// physical capacitor voltage at the sampling boundary, not the PCC average.
inline void dual_reference(State& s, const Input& x, double a, const ctl_vector2_t& ph,
                           const ctl_vector2_t& iloc, Output& o)
{
    const auto& p = s.p;
    constexpr double sample_time = 1.0 / 20000.;
    constexpr double two_pi_local = 6.28318530717958647693;
    const double vd = ph.dat[1] * x.vcd + ph.dat[0] * x.vcq;
    const double vq = ph.dat[1] * x.vcq - ph.dat[0] * x.vcd;
    // The fixed fundamental ESR correction (1 + j Bc Rc) maps the nominal
    // capacitor phasor to 1 + j0. This is not broadband ESR cancellation.
    const double id = iloc.dat[0] - p.i0, iq = iloc.dat[1];
    const double xv = p.xv * (p.dual == 1 ? 5. - 4. * a : 1.);
    const double ed = s.emf - (vd - p.bc_rc * vq) - p.rv * id + xv * iq;
    const double eq = -(vq + p.bc_rc * vd) - p.rv * iq - xv * id;
    o.rd = p.i0 + a * (p.kv * ed + s.zvd);
    o.rq = a * (p.kv * eq + s.zvq);

    // Back-calculate the outer PI against its own circular current limit.
    // Actual limiting, supplementary damping and inner-loop anti-windup are
    // applied in the shared path. The leaky standby PI needs no division by a.
    const double mag = std::hypot(o.rd, o.rq);
    const double residual = mag > p.imax ? p.imax / mag - 1. : 0.;
    const double leak = (1. - a) * two_pi_local * p.fx;
    s.zvd += sample_time * (p.kiv * (ed + residual * o.rd / p.kv) - leak * s.zvd);
    s.zvq += sample_time * (p.kiv * (eq + residual * o.rq / p.kv) - leak * s.zvq);
}

} // namespace pvess::detail

