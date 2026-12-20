/**
 * @file test_dq_pi.cpp
 * @brief Verify the PVESS split PI against an independent complex-valued sampled controller.
 * @details The checks use pu voltages and currents at the suite control rate. Local and common frames differ
 * by the reported relative angle in radians.
 */

// Independent complex-arithmetic check of the sample order, frames and limiter residuals.
#include "detail.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <ctl/component/intrinsic/complex/dq_pi.h>
#include <limits>

namespace
{
using namespace pvess;
using namespace pvess::detail;
/** @brief Independent double-precision d+jq reference. */
using Z = std::complex<double>;
/** @brief Electrical radians in one turn. */
constexpr double pi2 = 6.28318530717958647693;
/** @brief Control sample interval in seconds. */
constexpr double period = 1.0 / PVESS_CONTROL_HZ;

/**
 * @brief Project a complex reference onto its circular bound.
 * @param[in] v Reference d+jq in pu.
 * @param[in] radius Positive bound in pu.
 * @return Limited reference in the same frame.
 */
Z limited(Z v, double radius)
{
    return std::abs(v) > radius ? v * (radius / std::abs(v)) : v;
}

/**
 * @brief Compare the standard C PI first update with the explicit split-axis order.
 * @return True if the first two outputs and zero-gain integral case match the expected samples.
 */
bool sample_order()
{
    // The standard C controller integrates before output. PVESS must defer that
    // update until both axes and the voltage limiter have acted.
    ctl_dq_pi_t regulator{};
    ctl_init_dq_pi(&regulator, 0.5, 1250, 0.5, 1250, PVESS_CONTROL_HZ);
    const ctl_vector2_t ref{{Real(.5), Real(-.25)}}, fb{};
    ctl_step_dq_pi(&regulator, &ref, &fb, nullptr, nullptr);
    const Real first = DqPi::ctl_dq_pi_axis_command(Real(.5), Real(.5), 0, 0);
    const Real z = DqPi::ctl_step_dq_pi_axis_integral(0, Real(.5), 0, Real(.5), Real(.0625), 0, 1);
    const Real next = DqPi::ctl_dq_pi_axis_command(Real(.5), Real(.5), z, 0);
    const Real pure_i = DqPi::ctl_step_dq_pi_axis_integral(1, Real(-.25), 1, 0, Real(.5), Real(.25), 1);
    return first == Real(.25) && z == Real(.03125) && next == regulator.out.dat[0] &&
           regulator.out.dat[1] == Real(-.140625) && pure_i == Real(.625) &&
           first == ctl_dq_pi_axis_command(Real(.5), Real(.5), 0, 0) &&
           z == ctl_step_dq_pi_axis_integral(0, Real(.5), 0, Real(.5), Real(.0625), 0, 1);
}

/**
 * @brief Sweep transition weights in both directions for 256 control samples.
 * @param[in] mode Zero for common d-q and one or two for scheduled or fixed reactance in local d-q.
 * @return True when both limiters engage and release and all commands and integrals agree within 128 scalar
 * epsilons.
 */
bool voltage_and_current_loops(int mode)
{
    Params p;
    p.low = mode == 0;
    p.dual = mode;
    p.kv = .75;
    p.kiv = 660;
    p.fx = 2.5;
    p.bc_rc = .05;
    p.imax = .56; // Even the disconnected voltage loop can see a clipped current bias.
    p.vmax = 1.1;
    State s;
    if (!init<true>(s, p))
        return false;
    s.zvd = Real(.07);
    s.zvq = Real(-.04);
    Z zv(s.zvd, s.zvq), zi(s.zd, s.zq);
    double worst = 0;
    int limits_seen = 0, linear_seen = 0;
    // Sweep the release weight in both directions and include standby samples.
    for (int k = 0; k < 256; ++k)
    {
        Input x;
        x.a = std::min(1., std::abs((k % 64) - 32) / 24.);
        x.id = .45 + .53 * std::sin(.13 * k);
        x.iq = .26 * std::cos(.17 * k);
        x.vd = .96 + .18 * std::cos(.09 * k);
        x.vq = .13 * std::sin(.21 * k);
        x.vcd = .98 + .18 * std::cos(.11 * k);
        x.vcq = .12 * std::sin(.19 * k);

        const Output o = step<true>(s, x);
        const Z phase = std::polar(1., o.theta), frame = p.low ? Z(1.) : phase;
        const Z h(o.hd, o.hq), i(x.id, x.iq), cap(x.vcd, x.vcq);
        const Z bias = p.i0 * phase / frame;
        const Z measured = p.low ? h : cap * Z(1., p.bc_rc) / frame;
        const double xv = p.xv * (mode == 1 ? 5. - 4. * x.a : 1.);
        const Z ev = o.emf * phase / frame - measured - Z(p.rv, xv) * (i / frame - bias);
        const Z raw_i = bias + x.a * (p.kv * ev + zv);
        const Z iref = limited(raw_i, p.imax);
        const Z ei = iref - i / frame;
        const double kp = p.x * p.fc / PVESS_GRID_HZ;
        const Z raw_v = h + Z(0., p.x) * i + frame * (kp * ei + zi);
        const Z voltage = limited(raw_v, p.vmax);
        const int flags = (std::abs(raw_i) > p.imax ? 1 : 0) | (std::abs(raw_v) > p.vmax ? 2 : 0);
        if (flags != o.limit)
            return false;
        limits_seen |= flags;
        linear_seen |= (~flags) & 3;

        const double gain = p.low && x.a == 0 ? 0 : p.kiv;
        const double leak = (1 - x.a) * pi2 * p.fx;
        zv += period * (gain * ((p.low ? x.a : 1.) * ev + (iref - raw_i) / p.kv) - leak * zv);
        zi += period * pi2 * p.fzero * (kp * ei + (voltage - raw_v) / frame);
        for (double err : {std::abs(Z(o.rd, o.rq) - iref),
                 std::abs(Z(o.ud, o.uq) - voltage),
                 std::abs(Z(s.zvd, s.zvq) - zv),
                 std::abs(Z(s.zd, s.zq) - zi)})
        {
            if (!std::isfinite(err))
                return false;
            worst = std::max(worst, err);
        }
    }
    std::printf("mode=%d bits=%zu max_abs_err=%.12g limited=%d linear=%d\n",
        mode,
        sizeof(Real) * 8,
        worst,
        limits_seen,
        linear_seen);
    return limits_seen == 3 && linear_seen == 3 && worst <= 128 * std::numeric_limits<Real>::epsilon();
}
} // namespace

/**
 * @brief Run sample-order and three voltage-loop regression cases.
 * @return Zero on success, one for sample-order failure or two plus the failing mode.
 */
int main()
{
    if (!sample_order())
        return 1;
    for (int mode : {0, 1, 2})
        if (!voltage_and_current_loops(mode))
            return 2 + mode;
    return 0;
}
