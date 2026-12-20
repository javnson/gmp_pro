// Controller-only tests. Use the public API and an independent trapezoidal
// state-space reference. Intended to run also in optimized builds.
#include "control.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string_view>

namespace
{
using namespace pvess;
using C = std::complex<double>;
constexpr double tau = 6.28318530717958647693;
constexpr int fs = 20000;
int failures = 0;

Params scenario(int mode)
{
    Params p;
    p.damp = mode;
    p.x = .115;
    p.fzero = 62.;
    p.tau = .0026;
    return p;
}

void check(const char* name, int n, double x, double tol)
{
    const bool good = (n > 0 && std::isfinite(x) && x <= tol);
    std::printf("%s,%d,%.12g,%.12g,%s\n", name, n, x, tol, good ? "pass" : "fail");
    failures += !good;
}

bool same(double x, double y)
{
    return std::memcmp(&x, &y, sizeof x) == 0;
}

// Compare only pre-existing signals. gate and window are new diagnostics.
bool same_legacy(const Output& x, const Output& y)
{
    return same(x.ud, y.ud) && same(x.uq, y.uq) && same(x.theta, y.theta) && same(x.pll, y.pll) &&
           same(x.omega, y.omega) && same(x.emf, y.emf) && same(x.hd, y.hd) && same(x.hq, y.hq) && same(x.rd, y.rd) &&
           same(x.rq, y.rq) && same(x.zd, y.zd) && same(x.zq, y.zq) && same(x.p, y.p) && same(x.q, y.q) &&
           x.limit == y.limit;
}

bool zero(const Output& y)
{
    return same(y.add_d, 0.) && same(y.add_q, 0.) && same(y.window, 0.);
}

double sigmoid(double u)
{
    if (u <= 0)
        return 0.;
    if (u >= 1)
        return 1.;
    return 3 * u * u - 2 * u * u * u;
}

C clipped(C x, double cap)
{
    return std::abs(x) <= cap ? x : std::polar(cap, std::arg(x));
}

// Two independent real filters are represented as one complex oscillator.
// Position derivative = Omega*velocity, velocity derivative =
// -Omega*position + B*(input-velocity). Output = velocity.
struct Oscillator
{
    C pos{}, vel{}, old{};
    C step(C x, const Params& p)
    {
        const double a = std::tan(tau * p.fd / (2 * fs));
        const double b = tau * p.bw / (2 * fs);
        const C rhs1 = pos + a * vel;
        const C rhs2 = (1. - b) * vel - a * pos + b * (x + old);
        vel = (rhs2 - a * rhs1) / (1. + b + a * a);
        pos = rhs1 + a * vel;
        old = x;
        return vel;
    }
};

Input excitation(int k, double a)
{
    const double t = double(k) / fs;
    const double gap = (k >= 2100 && k < 2750) ? .25 : 0.;
    return {1. + .14 * std::sin(tau * 110 * t) - gap,
        .09 * std::cos(tau * t * (67 + 130 * t)),
        .6 + .05 * std::sin(tau * 6 * t),
        .04 * std::sin(tau * 33 * t),
        a};
}

void endpoints()
{
    int mismatch = 0, errors = 0, active = 0, n = 0;
    for (int linear : {0, 1})
        for (double a : {0., 1.})
            for (int mode : {2, 3, 4})
            {
                Params p = scenario(mode);
                p.linear = linear;
                ESS on, off;
                on.init(p);
                p.damp = 0;
                off.init(p);
                for (int k = 0; k < 5000; ++k)
                {
                    const auto x = excitation(k, a);
                    const auto y = on.step(x);
                    const auto ref = off.step(x);
                    mismatch += !same_legacy(ref, y);
                    errors += !zero(y) || !zero(ref) || !same(ref.gate, 0.);
                    ++n;
                }
            }
    check("endpoint_legacy_bits", n, mismatch, 0.);
    check("endpoint_injection_bits", n, errors, 0.);

    int unchanged = 0;
    for (bool low : {false, true})
    {
        Params p = scenario(3);
        p.low = low;
        PV on, off;
        ESS a, b;
        on.init(p);
        a.init(p);
        p.damp = 0;
        off.init(p);
        b.init(p);
        for (int k = 0; k < 4000; ++k)
        {
            const auto x = excitation(k, .5);
            const auto pv = on.step(x);
            unchanged += !same_legacy(pv, off.step(x)) || !zero(pv) || !same(pv.gate, 0.);
            if (low)
            {
                const auto y = a.step(x);
                unchanged += !same_legacy(y, b.step(x)) || !zero(y) || !same(y.gate, 0.);
            }
        }
    }
    check("pv_and_low_unchanged", 12000, unchanged, 0.);

    ESS always;
    always.init(scenario(1));
    for (int k = 0; k < 2000; ++k)
    {
        auto y = always.step(excitation(k, k < 1000 ? 0. : 1.));
        active += std::hypot(y.add_d, y.add_q) > 1e-8 && y.window == 1. && y.gate == 1.;
    }
    check("always_on_comparator", 2000, 2000 - active, 0.);
}

void sequences()
{
    double diff = 0., weights = 0., reference = 0., excess = 0.;
    int n = 0, partial = 0, blocked = 0, reserve_cap = 0, vector_cap = 0, exits = 0, residual = 0;
    for (int mode : {1, 2, 3, 4})
        for (int variant : {0, 1, 2})
        {
            Params p = scenario(mode);
            if (variant == 1)
            {
                p.kd = -3.;
                p.kqj = 4.1;
                p.imax = .68;
                p.dmax = .025;
                p.linear = 1;
            }
            if (variant == 2)
            {
                p.kd = 9.;
                p.kqj = -8.;
                p.imax = .78;
                p.head = .09;
            }
            Oscillator osc;
            ESS b;
            b.init(p);
            C h = 1.;
            for (int k = 0; k < 8000; ++k)
            {
                // A nonzero voltage excites the filter before entry and after
                // exit. Each direction includes sustained endpoint samples.
                const double a = std::clamp(std::min((k - 1000) / 2000., (7000 - k) / 2000.), 0., 1.);
                const auto x = excitation(k, a);
                const auto o = b.step(x);
                h += (C(x.vd, x.vq) - h) * (-std::expm1(-1. / (fs * p.tau)));
                const C local = h * std::polar(1., -o.theta);
                const C v = osc.step(local - 1., p);
                const C r = p.i0 + a * (o.emf - local) / C((p.linear ? 1. : a) * p.rv, p.xv);
                const double reserve = p.imax - std::abs(r);
                const double g = mode == 3 ? sigmoid(reserve / p.head) : 1.;
                const double w = mode == 1   ? 1.
                                 : mode == 2 ? 1. - std::pow(2 * a - 1., 2)
                                             : sigmoid(a / p.rise) * (1. - sigmoid((a - p.fall) / (p.stop - p.fall)));
                const double bound = mode == 3 ? std::clamp(reserve, 0., p.dmax) : p.dmax;
                const C raw = -(w * g) * C(p.kd, p.kqj) * v;
                const C inj = clipped(raw, bound);
                const C measured(o.add_d, o.add_q);
                const C demand(o.rd, o.rq);
                if (!std::isfinite(std::abs(measured) + std::abs(demand) + o.window + o.gate))
                    throw std::runtime_error("Nonfinite damping output");
                weights = std::max({weights, std::abs(o.gate - g), std::abs(o.window - w)});
                diff = std::max(diff, std::abs(measured - inj));
                reference = std::max(reference, std::abs(demand - clipped(r + inj, p.imax)));
                excess = std::max(excess, std::abs(measured) - bound);
                if (mode == 3 && w > 0.)
                {
                    partial += g > 0. && g < 1.;
                    blocked += g == 0.;
                    reserve_cap += bound > 0. && bound < p.dmax && std::abs(raw) > bound;
                }
                vector_cap += bound == p.dmax && std::abs(raw) > bound;
                if (mode >= 2 && k >= 3000 && (a == 0. || a == 1.))
                {
                    ++exits;
                    residual += !zero(o);
                }
                ++n;
            }
        }
    check("signed_gains_oscillator", n, diff, 1e-10);
    check("prelimit_reference", n, reference, 1e-10);
    check("window_and_gate", n, weights, 1e-11);
    check("current_margin_partial", partial, excess, 1e-12);
    check("current_margin_closed", blocked, excess, 1e-12);
    check("current_margin_clipped", reserve_cap, excess, 1e-12);
    check("injection_dmax_clipped", vector_cap, excess, 1e-12);
    check("post_switch_zero_bits", exits, residual, 0.);
}

void invalid()
{
    int accepted = 0;
    for (int flag = 0; flag < 8; ++flag)
    {
        auto p = scenario(3);
        if (flag == 0)
            p.damp = 5;
        if (flag == 1)
            p.fd = fs / 2.;
        if (flag == 2)
            p.bw = 0;
        if (flag == 3)
            p.rise = 0;
        if (flag == 4)
            p.stop = p.fall;
        if (flag == 5)
            p.head = 0;
        if (flag == 6)
            p.dmax = -1;
        if (flag == 7)
            p.kqj = INFINITY;
        ESS b;
        accepted += b.init(p);
    }
    check("invalid_parameters", 8, accepted, 0.);
}

void curves()
{
    std::puts("a,reserve,quadratic,risk,gate");
    for (int k = 0; k <= 1000; ++k)
    {
        const double a = k * .001, reserve = .36 * a - .09;
        Params p = scenario(3);
        p.imax = p.i0 + reserve;
        ESS gated, quad;
        gated.init(p);
        p.damp = 2;
        quad.init(p);
        const Input x{1., 0., p.i0, 0., a};
        const auto q = quad.step(x);
        const auto g = gated.step(x);
        std::printf("%.12g,%.12g,%.12g,%.12g,%.12g\n", a, reserve, q.window, g.window, g.gate);
    }
}

// Forced inputs for an isolated waveform: the plant is intentionally absent.
// Identical inputs drive both controllers so only reserve scheduling differs.
void waveform()
{
    auto p = scenario(3);
    p.imax = .80;
    ESS guarded, unrestricted;
    guarded.init(p);
    p.damp = 4;
    unrestricted.init(p);
    std::puts("t,a,vd,hd,r0,window,gate,add_d,add_q,norm3,norm4,cmd3,cmd4,limit3,limit4");
    for (int k = 0; k <= 5400; ++k)
    {
        const double t = double(k) / fs;
        const double a = sigmoid(std::min((k - 600) / 1800., (4800 - k) / 1800.));
        const Input x{1. + .12 * std::sin(tau * p.fd * t), 0., p.i0, 0., a};
        const auto y = guarded.step(x);
        const auto z = unrestricted.step(x);
        const C local = C(y.hd, y.hq) * std::polar(1., -y.theta);
        const C r = p.i0 + a * (y.emf - local) / C(a * p.rv, p.xv);
        const C i3(y.add_d, y.add_q), i4(z.add_d, z.add_q);
        std::printf("%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d\n",
            t,
            a,
            x.vd,
            y.hd,
            std::abs(r),
            y.window,
            y.gate,
            y.add_d,
            y.add_q,
            std::abs(i3),
            std::abs(i4),
            std::abs(r + i3),
            std::abs(r + i4),
            y.limit & 1,
            z.limit & 1);
    }
}

void sweep()
{
    const int tones[] = {1,
        2,
        3,
        5,
        7,
        10,
        15,
        20,
        25,
        30,
        40,
        45,
        48,
        50,
        55,
        60,
        70,
        80,
        90,
        100,
        105,
        110,
        115,
        116,
        117,
        120,
        125,
        130,
        140,
        150,
        160,
        180,
        200,
        220,
        240,
        250,
        258,
        260,
        270,
        300,
        350,
        400,
        500,
        600,
        800,
        1000,
        1250,
        1500,
        2000,
        2500,
        3000,
        4000,
        5000,
        6000,
        7000,
        8000,
        9000};
    std::puts("mode,a,input_axis,output_axis,hz,mag_sil,mag_z,phase_sil_deg,phase_z_deg,mag_err_pct,phase_err_deg");
    double max_amplitude = 0., max_phase = 0.;
    int count = 0;
    for (int mode : {1, 2, 3, 4})
    {
        const double a = mode == 1 ? 1. : mode == 4 ? .75 : .30;
        auto p = scenario(mode);
        p.i0 = 0.; // decouple VSM and droop, keep the actual PLL path
        const double w = mode == 1   ? 1.
                         : mode == 2 ? 4 * a * (1 - a)
                                     : sigmoid(a / p.rise) * sigmoid((p.stop - a) / (p.stop - p.fall));
        for (const int f : tones)
            for (int axis : {0, 1})
            {
                ESS b;
                b.init(p);
                C input{}, extracted[2]{};
                for (int k = 0; k < 3 * fs; ++k)
                {
                    const double angle = tau * f * (k % fs) / fs;
                    const double probe = 2e-5 * std::sin(angle);
                    const auto y = b.step({1. + (axis ? 0. : probe), axis ? probe : 0., 0., 0., a});
                    if (y.limit || y.gate != 1.)
                        throw std::runtime_error("Saturated damping FRF");
                    if (k < 2 * fs)
                        continue;
                    const auto m = std::polar(1., -angle);
                    input += m * probe;
                    extracted[0] += m * y.add_d;
                    extracted[1] += m * y.add_q;
                }
                const auto z = std::polar(1., tau * f / fs);
                const double pole = std::exp(-1. / (fs * p.tau));
                const C F = (1. - pole) / (1. - pole / z);
                const double omega = 2. * fs * std::tan(.5 * tau * p.fd / fs);
                const C s(0., 2. * fs * std::tan(.5 * tau * f / fs));
                const C H = (tau * p.bw * s) / (s * s + tau * p.bw * s + omega * omega);
                const C L = (1. / fs) / (z - 1.);
                const double wn = tau * p.fn;
                const C P = std::sqrt(2.) * wn + (1. - a) * wn * wn * L / (1. + a * tau * p.fleak * L);
                const C channel = axis ? 1. / (1. + (1. - a) * L * P) : C(1.);
                for (int j : {0, 1})
                {
                    const double gain = axis == j ? p.kd : (axis ? -p.kqj : p.kqj);
                    const C theory = -w * gain * F * H * channel;
                    const C measured = extracted[j] / input;
                    const C ratio = measured / theory;
                    const double dm = 100. * std::abs(std::abs(ratio) - 1.);
                    const double dp = 360. * std::abs(std::arg(ratio)) / tau;
                    if (!std::isfinite(dm + dp))
                        throw std::runtime_error("Nonfinite damping FRF");
                    max_amplitude = std::max(max_amplitude, dm);
                    max_phase = std::max(max_phase, dp);
                    ++count;
                    std::printf("%d,%.2f,%d,%d,%d,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g\n",
                        mode,
                        a,
                        axis,
                        j,
                        f,
                        std::abs(measured),
                        std::abs(theory),
                        360. * std::arg(measured) / tau,
                        360. * std::arg(theory) / tau,
                        dm,
                        dp);
                }
            }
    }
    std::fprintf(stderr,
        "%d damping transfer ratios, maximum magnitude error %.8g %%, phase error %.8g deg\n",
        count,
        max_amplitude,
        max_phase);
    failures += (max_amplitude >= .001 || max_phase >= .001);
}
} // namespace

int main(int argc, char** argv)
{
    if (argc == 2 && std::string_view(argv[1]) == "--frequency")
        sweep();
    else if (argc == 2 && std::string_view(argv[1]) == "--curves")
        curves();
    else if (argc == 2 && std::string_view(argv[1]) == "--waveform")
        waveform();
    else
    {
        std::puts("test,samples,max_abs_error,limit,status");
        endpoints();
        sequences();
        invalid();
    }
    return failures ? 1 : 0;
}
