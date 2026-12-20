// Controller-only frequency identification. Use the public boundary-sample
// interface. No plant, PWM, or previous-period transport lag is in these FRFs.
#include "control.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <stdexcept>
#include <string_view>

namespace
{
using namespace pvess;
using C = std::complex<double>;
constexpr double radians = 6.28318530717958647692528676656;
constexpr int fs = 20000;
constexpr double T = 1. / fs;
constexpr double amplitude = 1e-4;
constexpr int tones[] = {1,
    2,
    5,
    8,
    10,
    12,
    15,
    20,
    25,
    30,
    40,
    50,
    60,
    62,
    75,
    80,
    90,
    100,
    110,
    115,
    120,
    121,
    122,
    125,
    130,
    140,
    150,
    160,
    170,
    180,
    190,
    200,
    208,
    220,
    240,
    260,
    280,
    300,
    350,
    375,
    400,
    500,
    600,
    800,
    1000,
    1500,
    2000};

struct Report
{
    double mag_error = 0., phase_error = 0.;
    int n = 0;
    void log(const char* scenario, const char* module, int f, C measured, C predicted)
    {
        const C ratio = measured / predicted;
        const double dm = 100. * std::abs(std::abs(ratio) - 1.);
        const double dp = 360. * std::abs(std::arg(ratio)) / radians;
        if (!(std::isfinite(dm) && std::isfinite(dp)))
            throw std::runtime_error("Nonfinite FRF");
        mag_error = std::max(dm, mag_error);
        phase_error = std::max(dp, phase_error);
        ++n;
        std::printf("%s,%s,%d,%.15g,%.15g,%.15g,%.15g,%.15g,%.15g\n",
            scenario,
            module,
            f,
            std::abs(measured),
            std::abs(predicted),
            360. * std::arg(measured) / radians,
            360. * std::arg(predicted) / radians,
            dm,
            dp);
    }
};

void sweep(Report& report, bool retuned)
{
    const char* tag = retuned ? "dc_source" : "near_parameters";
    Params p;
    p.x = .05;
    p.i0 = .85;
    p.fc = 375.;
    p.tau = .0004;
    Params b;
    if (retuned)
    {
        p.fzero = b.fzero = 62.;
        b.x = .115;
        b.tau = .0026;
    }
    for (const int f : tones)
    {
        PV pv_angle, pv_pi;
        ESS ess_swing, ess_q, ess_angle;
        pv_angle.init(p);
        pv_pi.init(p);
        ess_swing.init(b);
        ess_q.init(b);
        ess_angle.init(b);
        C excitation{}, pv_h{}, pv_theta{}, pv_d{}, ess_d{}, ess_qd{}, speed{}, emf{}, ess_h{}, ess_theta{};
        for (int k = 0; k < 3 * fs; ++k)
        {
            const double angle = radians * f * (k % fs) / fs;
            const double signal = amplitude * std::sin(angle);
            const auto pa = pv_angle.step({1., signal, p.i0, 0., 0.});
            const auto pi = pv_pi.step({1., 0., p.i0 + signal, 0., 0.});
            const auto ba = ess_angle.step({1., signal, b.i0, 0., 0.});
            const auto bi = ess_swing.step({1., 0., b.i0 + signal, 0., 0.});
            const auto bq = ess_q.step({1., 0., b.i0, signal, 0.});
            if (pa.limit || pi.limit || ba.limit || bi.limit || bq.limit)
                throw std::runtime_error("Small-signal FRF was limited");
            if (k < 2 * fs)
                continue;
            const auto w = std::polar(1., -angle);
            excitation += signal * w;
            pv_h += pa.hq * w;
            pv_theta += pa.theta * w;
            pv_d += (1. + p.i0 * p.r - pi.ud) * w;
            ess_h += ba.hq * w;
            ess_theta += ba.theta * w;
            ess_d += (1. + b.i0 * b.r - bi.ud) * w;
            ess_qd += (bi.uq - b.x * b.i0) * w;
            speed += bi.omega * w;
            emf += (bq.emf - 1.) * w;
        }
        const auto z = std::polar(1., radians * f / fs);
        const auto integrator = T / (z - 1.);
        auto lpf = [&](const Params& a) {
            const double pole = std::exp(-T / a.tau);
            return (1. - pole) / (1. - pole / z);
        };
        auto pll = [&](const Params& a) {
            const double wn = radians * a.fn;
            const auto ol = integrator * (std::sqrt(2.) * wn + wn * wn * integrator);
            return lpf(a) * ol / (1. + ol);
        };
        auto current = [&](const Params& a) { return (a.x * a.fc / 50.) * (1. + radians * a.fzero * integrator); };
        report.log(tag, "PV_LPF", f, pv_h / excitation, lpf(p));
        report.log(tag, "PV_PLL", f, pv_theta / excitation, pll(p));
        report.log(tag, "PV_PI", f, pv_d / excitation, current(p));
        report.log(tag, "ESS_LPF", f, ess_h / excitation, lpf(b));
        report.log(tag, "ESS_PLL", f, ess_theta / excitation, pll(b));
        report.log(tag, "ESS_PI", f, ess_d / excitation, current(b));
        report.log(tag, "ESS_cross", f, ess_qd / excitation, b.x);
        report.log(tag, "ESS_VSM", f, speed / excitation, -integrator / (2. * b.H + b.D * integrator));
        report.log(tag,
            "ESS_QV",
            f,
            emf / excitation,
            b.kq * radians * b.fq * integrator / (1. + radians * b.fq * integrator));
    }
}
// Clamp h=(1,0), inject i_q only. Then P=I0, theta=0 and E is
// perturbed only by Q. This isolates the q voltage PI and the d Q-V loop.
void low_sweep(Report& report)
{
    Params b;
    b.low = true;
    b.i0 = -.60;
    b.x = .12;
    b.fc = 400.;
    b.fzero = b.r * 50. / b.x;
    b.tau = 1. / (radians * 400.);
    b.fn = 7.;
    b.H = .1;
    b.D = 10.;
    b.kq = .04;
    b.fq = 30.;
    b.fleak = 10.;
    b.rv = .03;
    b.xv = .05;
    for (const double a : {.5, 1.})
    {
        for (const int f : tones)
        {
            ESS ess;
            ess.init(b);
            C excitation{}, rd{}, rq{}, uq{};
            for (int k = 0; k < 3 * fs; ++k)
            {
                const double angle = radians * f * (k % fs) / fs;
                // The half-sample cosine sums to a zero-mean sine at each
                // boundary. An unshifted sine leaves a DC term in the pure
                // a=1 voltage integral, causing a ramp in the current PI.
                const double signal = amplitude * std::cos(angle + .5 * radians * f / fs);
                const auto y = ess.step({1., 0., b.i0, signal, a});
                if (y.limit)
                    throw std::runtime_error("Low band FRF was limited");
                if (k < 2 * fs)
                    continue;
                const auto w = std::polar(1., -angle);
                excitation += signal * w;
                rd += (y.rd - b.i0) * w;
                rq += y.rq * w;
                uq += (y.uq - b.x * b.i0) * w;
            }
            const auto z = std::polar(1., radians * f / fs);
            const auto L = T / (z - 1.);
            const auto V = a * (b.kv + a * b.kiv * L / (1. + (1. - a) * radians * b.fx * L));
            const auto Ci = (b.x * b.fc / 50.) * (1. + radians * b.fzero * L);
            const auto Q = b.kq * radians * b.fq * L / (1. + radians * b.fq * L);
            const char* tag = a < 1. ? "A_mid" : "A_gfm";
            report.log(tag, "A_voltage_PI", f, -rq / excitation / b.rv, V);
            report.log(tag, "A_droop_virtual_X", f, rd / excitation, V * (b.xv + Q));
            report.log(tag, "A_loop_command", f, -uq / excitation, Ci * (1. + b.rv * V));
        }
    }
}
} // namespace

int main(int argc, char** argv)
{
    Report report;
    std::puts("case,module,hz,mag_sil,mag_z,phase_sil_deg,phase_z_deg,mag_err_percent,phase_err_deg");
    if (argc == 2 && std::string_view(argv[1]) == "--low")
        low_sweep(report);
    else
    {
        sweep(report, false);
        sweep(report, true);
    }
    std::fprintf(stderr,
        "%d controller tones. Max magnitude error %.6g %%, phase error %.6g deg\n",
        report.n,
        report.mag_error,
        report.phase_error);
    return (report.mag_error < .001 && report.phase_error < .001) ? 0 : 1;
}
