// Independent numerical contract. Always active in optimized builds.
#include "detail.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <string_view>

namespace
{
using namespace pvess;
using Z = std::complex<double>;
constexpr double hz = 6.28318530717958647693;
constexpr double fs = 20000.;
int failures = 0;

void check(const char* name, unsigned n, double error, double tolerance)
{
    const bool good = std::isfinite(error) && error <= tolerance;
    std::printf("%s,%u,%.12g,%.12g,%s\n", name, n, error, tolerance, good ? "pass" : "fail");
    failures += !good;
}

// Scalar complex recurrence. No GMP routines, production integrators or
// production saturation helpers enter this independent reference calculation.
struct Reference
{
    Params p;
    Z h{1., 0.}, z, zv{};
    double theta = 0., gi = 0., om = 0., e = 1.;
    explicit Reference(const Params& params) : p(params), z(p.i0 * p.r, 0.)
    {
    }
    Output advance(Input x, bool battery)
    {
        Output y{};
        const double a = battery ? std::clamp(x.a, 0., 1.) : 0.;
        const Z i(x.id, x.iq), v(x.vd, x.vq), rot = std::polar(1., theta), j(0., 1.);
        h += (v - h) * (-std::expm1(-1.0 / (p.tau * fs)));
        const Z pq = h * std::conj(i), vl = h / rot;
        const double wn = hz * p.fn;
        const double rate = (p.low ? 1.414 : std::sqrt(2.)) * wn * vl.imag() + gi;
        Z ref(p.i0, 0.);
        const Z ev = e * rot - h - Z(p.rv, p.xv) * (i - p.i0 * rot);
        if (p.low)
            ref = p.i0 * rot + a * (p.kv * ev + zv);
        else if (battery && a > 0)
            ref += (e - vl) / Z(p.rv / (p.linear ? a : 1.), p.xv / a);
        const Z demand = ref;
        if (std::abs(ref) > p.imax)
        {
            y.limit |= 1;
            ref = std::polar(p.imax, std::arg(ref));
        }
        if (p.low && battery)
            zv += ((a > 0. ? p.kiv / p.kv : 0.) * (ref - demand + a * p.kv * ev) - (1. - a) * hz * p.fx * zv) / fs;
        const Z frame = p.low ? Z(1., 0.) : rot;
        const Z err = ref - i / frame;
        const double kp = p.fc * p.x / 50.;
        const Z raw = h + j * p.x * i + frame * (z + kp * err);
        Z u = raw;
        if (std::abs(raw) > p.vmax)
        {
            y.limit |= 2;
            u = std::polar(p.vmax, std::arg(raw));
        }
        y.ud = u.real();
        y.uq = u.imag();
        y.theta = theta;
        y.pll = rate;
        y.omega = om;
        y.emf = e;
        y.hd = h.real();
        y.hq = h.imag();
        y.rd = ref.real();
        y.rq = ref.imag();
        y.zd = z.real();
        y.zq = z.imag();
        y.p = pq.real();
        y.q = pq.imag();
        z += (kp * err + (u - raw) / frame) * (hz * p.fzero / fs);
        theta += (rate + a * (hz * 50. * om - rate)) / fs;
        gi += ((1. - a) * wn * wn * vl.imag() - a * hz * p.fleak * gi) / fs;
        if (battery)
        {
            om += (p.i0 - pq.real() - p.D * om) / (2. * p.H * fs);
            e += (1. - p.kq * pq.imag() - e) * hz * p.fq / fs;
        }
        return y;
    }
};

double error(const Output& x, const Output& y)
{
    const double residual[] = {x.ud - y.ud,
        x.uq - y.uq,
        x.theta - y.theta,
        x.pll - y.pll,
        x.omega - y.omega,
        x.emf - y.emf,
        x.hd - y.hd,
        x.hq - y.hq,
        x.rd - y.rd,
        x.rq - y.rq,
        x.zd - y.zd,
        x.zq - y.zq,
        x.p - y.p,
        x.q - y.q,
        double(x.limit - y.limit)};
    double peak = 0.;
    for (double e : residual)
    {
        if (!std::isfinite(e))
            return INFINITY;
        peak = std::max(peak, std::abs(e));
    }
    return peak;
}

void modules()
{
    double park_error = 0., inverse_error = 0., adm_error = 0., filter_error = 0., blend_error = 0.;
    double h = 0.;
    const double pole = std::exp(-1. / (fs * .0004));
    for (int k = 0; k <= 1000; ++k)
    {
        const double a = .001 * k;
        const double t = hz * a;
        const ctl_vector2_t ph{{std::sin(t), std::cos(t)}}, ab{{.56, -.43}};
        ctl_vector2_t loc{}, back{};
        ctl_ct_park2(&ab, &ph, &loc);
        ctl_ct_ipark2(&loc, &ph, &back);
        park_error = std::max(park_error, std::abs(Z(.56, -.43) * std::polar(1., -t) - Z(loc.dat[0], loc.dat[1])));
        inverse_error = std::max(inverse_error, std::abs(Z(.56, -.43) - Z(back.dat[0], back.dat[1])));
        h = detail::lowpass(1., h, pole);
        filter_error = std::max(filter_error, std::abs(h - (1. - std::exp(-(k + 1.) / (fs * .0004)))));
        inv_gfm_transition_t tr{};
        tr.blend = a;
        ctl_vector2_t y{};
        ctl_blend_inv_gfm_transition(&tr, &ab, &loc, &y);
        for (int j = 0; j < 2; ++j)
            blend_error = std::max(blend_error, std::abs(y.dat[j] - (ab.dat[j] + a * (loc.dat[j] - ab.dat[j]))));
        for (int linear : {0, 1})
        {
            Params p;
            p.linear = linear;
            double rd, rq;
            detail::reference(p, a, .04, -.02, rd, rq);
            const Z lhs = Z(rd - p.i0, rq) * Z(linear ? p.rv : a * p.rv, p.xv);
            adm_error = std::max(adm_error, std::abs(lhs - a * Z(.04, -.02)));
        }
    }
    check("GMP_park", 1001, park_error, 1e-14);
    check("GMP_ipark", 1001, inverse_error, 1e-14);
    check("GMP_IIR1_step", 1001, filter_error, 1e-13);
    check("GMP_transition_weight", 1001, blend_error, 1e-14);
    check("virtual_admittance_two_paths", 2002, adm_error, 1e-14);

    detail::State s;
    Params p;
    detail::init<true>(s, p);
    s.omega = -.007;
    s.qf = .02;
    ctl_vector2_t v{{1., 0.}}, i{{.48, -.2}};
    detail::vsm_step(s, v, i);
    check("GMP_VSM_swing", 1, std::abs(s.omega - (-.007 + (.6 - .48 + .007 * 16.) / (.6 * fs))), 1e-14);
    check("GMP_Q_droop", 1, std::abs(s.emf - (1. - .05 * (.02 + hz * 20. * (.2 - .02) / fs))), 1e-14);

    ESS b;
    b.init(p);
    auto r = b.step({1, 0, .59, 0, 0});
    auto r1 = b.step({1, 0, .59, 0, 0});
    check("PI_startup_Kp", 1, std::abs(r.ud - (1. + .006 + .77 * .01)), 1e-14);
    check("PI_zero_Hz", 1, std::abs((r1.zd - r.zd) * fs / (hz * .77 * .01) - 60.), 1e-11);
    check("q_decoupling", 1, std::abs(r.uq - .11 * .59), 1e-14);
    PV g;
    g.init(p);
    r = g.step({1, .1, .6, 0, 0});
    r1 = g.step({1, .1, .6, 0, 0});
    check("SRF_PLL_rate",
        1,
        std::abs(r.pll - std::sqrt(2.) * hz * 10. * .1 * (1. - std::exp(-1. / (fs * p.tau)))),
        1e-13);
    check("SRF_PLL_angle", 1, std::abs(r1.theta - r.pll / fs), 1e-15);
}

void sample_sequence()
{
    double eq = 0., peak[3] = {}, clamp = 0., separation = 0.;
    unsigned saturated = 0, voltage = 0, current = 0;
    for (int mode = 0; mode < 3; ++mode)
    {
        const bool ess = mode != 0;
        Params p;
        p.linear = mode == 2;
        if (!ess)
        {
            p.x = .05;
            p.tau = .0004;
            p.fc = 375.;
            p.i0 = .85;
        }
        ESS b;
        PV g;
        b.init(p);
        g.init(p);
        Reference ref(p);
        for (int k = 0; k <= 1000; ++k)
        {
            const auto in = Input{1., 0., p.i0, 0., .001 * k};
            const auto out = ess ? b.step(in) : g.step(in);
            eq = std::max(eq, error(out, ref.advance(in, ess)));
            eq = std::max(eq, std::hypot(out.ud - 1. - p.r * p.i0, out.uq - p.x * p.i0));
        }
        // Two-way ramp, chirped signals, voltage sag, command saturation and recovery.
        for (int k = 0; k < 10000; ++k)
        {
            const double t = k / fs, a = .5 - .5 * std::cos(hz * 2. * t);
            const bool sag = k >= 2000 && k < 2800;
            const auto in = Input{1. + .03 * std::sin(hz * 6 * t) - (sag ? .45 : 0.),
                .04 * std::sin(hz * t * (80. + 150. * t)),
                p.i0 + .03 * std::sin(hz * 9 * t) - (sag ? .6 : 0.),
                .02 * std::cos(hz * 120 * t) + (sag ? .4 : 0.),
                a};
            const auto out = ess ? b.step(in) : g.step(in);
            peak[mode] = std::max(peak[mode], error(out, ref.advance(in, ess)));
            saturated += out.limit != 0;
            current += (out.limit & 1) != 0;
            voltage += (out.limit & 2) != 0;
            clamp = std::max({clamp, std::hypot(out.rd, out.rq) - p.imax, std::hypot(out.ud, out.uq) - p.vmax});
        }
    }
    check("equilibrium_all_weights", 3003, eq, 1e-12);
    check("PV_srf_fixed_current", 10000, peak[0], 1e-9);
    check("ESS_variable_impedance", 10000, peak[1], 1e-9);
    check("ESS_linear_admittance", 10000, peak[2], 1e-9);
    check("limiter_and_antiwindup", saturated, (current && voltage) ? clamp : 1., 1e-12);

    ESS left, right;
    Params p;
    left.init(p);
    right.init(p);
    for (int k = 0; k < 5000; ++k)
    {
        left.step({.9, .05, .3, -.1, .6});
        const auto o = right.step({1., 0., .6, 0., .5});
        separation = std::max(separation, std::abs(o.theta) + std::abs(o.omega) + std::abs(o.zd - .006));
    }
    left.init(p);
    auto u = Input{1., 0., .6, 0., 0.};
    separation = std::max(separation, error(left.step(u), right.step(u)));
    check("instance_isolation_reset", 5001, separation, 1e-14);

    p.xv = 0.;
    const bool rejected = !left.init(p);
    check("invalid_impedance_rejected", 1, rejected ? 0. : 1., 0.);
}
Params low_case(bool storage)
{
    Params p;
    p.low = true;
    p.i0 = storage ? -.60 : .90;
    p.x = .12;
    p.fc = 400.;
    p.fzero = p.r * 50. / p.x;
    p.tau = 1. / (hz * 400.);
    p.fn = storage ? 7. : 11.;
    p.H = .1;
    p.D = 10.;
    p.kq = .04;
    p.fq = 30.;
    p.fleak = 10.;
    p.rv = .03;
    p.xv = .05;
    p.kv = .50;
    p.kiv = hz * 120.;
    p.fx = 3.;
    return p;
}

void low_sequence()
{
    double eq = 0., peak[3] = {}, clamp = 0.;
    unsigned saturated = 0, current = 0, voltage = 0;
    for (int mode = 0; mode < 3; ++mode)
    {
        const bool ess = mode != 0;
        Params p = low_case(ess);
        if (mode == 2)
            p.i0 = .60;
        ESS b;
        PV g;
        b.init(p);
        g.init(p);
        Reference ref(p);
        for (int k = 0; k <= 1000; ++k)
        {
            const auto in = Input{1., 0., p.i0, 0., .001 * k};
            const auto out = ess ? b.step(in) : g.step(in);
            eq = std::max(eq, error(out, ref.advance(in, ess)));
            eq = std::max(eq, std::hypot(out.ud - 1. - p.r * p.i0, out.uq - p.x * p.i0));
        }
        for (int k = 0; k < 10000; ++k)
        {
            const double t = k / fs, a = .5 - .5 * std::cos(hz * 2. * t);
            const bool sag = k >= 4400 && k < 5200;
            const auto in = Input{1. + .003 * std::sin(hz * 6 * t) - (sag ? .25 : 0.),
                .004 * std::sin(hz * t * (10. + 130. * t)),
                p.i0 + .003 * std::sin(hz * 9 * t) - (sag ? .5 : 0.),
                .002 * std::cos(hz * 21 * t) + (sag ? .1 : 0.),
                a};
            const auto out = ess ? b.step(in) : g.step(in);
            peak[mode] = std::max(peak[mode], error(out, ref.advance(in, ess)));
            saturated += out.limit != 0;
            current += (out.limit & 1) != 0;
            voltage += (out.limit & 2) != 0;
            clamp = std::max({clamp, std::hypot(out.rd, out.rq) - p.imax, std::hypot(out.ud, out.uq) - p.vmax});
        }
    }
    check("A_equilibrium", 3003, eq, 1e-12);
    check("A_PV_fixed", 10000, peak[0], 1e-9);
    check("A_ESS_charge", 10000, peak[1], 1e-9);
    check("A_ESS_discharge", 10000, peak[2], 1e-9);
    check("A_limits", saturated, (current && voltage) ? clamp : 1., 1e-12);

    // Hold the angle at zero during leakage. The last reference directly
    // reveals the remaining common-frame d component of the voltage integral.
    const auto p = low_case(true);
    ESS b;
    b.init(p);
    const auto start = b.step({.99, 0., p.i0, 0., 1.});
    for (int k = 0; k < 1000; ++k)
        b.step({1., 0., p.i0, 0., 0.});
    const auto end = b.step({1., 0., p.i0, 0., 1.});
    const double exact = (1. - start.hd) * p.kiv / fs * std::pow(1. - hz * p.fx / fs, 1000);
    const double decay_error = std::abs(end.rd - p.i0 - p.kv * (1. - end.hd) - exact);

    // Synthetic inactive-limit test. Reveal the integral using one voltage
    // sample that reduces the reference magnitude below imax before clipping.
    auto clipped = p;
    clipped.imax = .50;
    b.init(clipped);
    for (int k = 0; k < 1000; ++k)
        b.step({1., 0., p.i0, 0., 0.});
    const auto reentry = b.step({-2., 0., p.i0, 0., 1.});
    const double inactive_error = std::abs(reentry.rd - p.i0 - p.kv * (1. - reentry.hd));
    check("A_voltage_integral_leak", 2000, std::max(decay_error, inactive_error), 1e-14);
}
} // namespace

int main(int argc, char** argv)
{
    std::puts("test,samples,max_abs_error,limit,status");
    if (argc == 2 && std::string_view(argv[1]) == "--low")
    {
        low_sequence();
        return failures ? 1 : 0;
    }
    modules();
    sample_sequence();
    return failures ? 1 : 0;
}
