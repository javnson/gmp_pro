// Host-only checks of the sensor and switching interfaces used by PIL.
#include "xplt/adc.hpp"
#include <cstdio>
#include <stdexcept>

namespace
{
using namespace pvess;
void check(bool ok, const char* what)
{
    if (!ok)
        throw std::runtime_error(what);
}

void check_adc()
{
    AdcCodes codes{};
    for (unsigned n = 0; n < 65536; ++n)
    {
        codes.fill(static_cast<std::uint16_t>(n));
        const Adc x = adc_decode(codes);
        check(adc_clip_mask(x) == 0 && adc_encode(x) == codes, "ADC code round-trip");
    }
    for (unsigned j = 0; j < adc_channels; ++j)
    {
        Adc x{};
        x[j] = adc_bottom(j) - 1.;
        check(adc_clip_mask(x) == (1u << j) && adc_encode(x)[j] == 0, "negative rail");
        x[j] = adc_bottom(j) + adc_span(j);
        check(adc_clip_mask(x) == (1u << j) && adc_encode(x)[j] == 65535, "positive rail");
    }
}

void check_pulses(unsigned counts)
{
    // Exact pulse area from all register widths, including a single tick.
    PwmBank bank;
    const double current[] = {.8, -.6, -.2};
    for (unsigned width = 0; width <= counts; ++width)
    {
        const double d = double(width) / counts;
        ABC compare{d, 0., 1.};
        bank.latch(compare, counts, 0., current);
        const double start = .5 * (1. - d), half_tick = .25 / counts;
        for (double t : {start - half_tick, start + half_tick, 1. - start - half_tick, 1. - start + half_tick})
        {
            if (t <= 0. || t >= 1.)
                continue;
            const auto volts = bank.voltage(t, 3.);
            const double va = std::abs(2. * t - 1.) < d ? 3. : 0.;
            check(volts[0] - volts[1] == va && volts[2] - volts[1] == 3., "compare edge");
        }
    }
}

void check_interval_widths(unsigned counts, unsigned edge_steps, double dead)
{
    // Include constant rails, a single tick and a single missing tick.
    for (unsigned width : {0U, 1U, counts / 2, counts - 1U, counts})
    {
        Params b, p;
        Circuit z(b, p, .06, .1);
        z.pwm_counts = counts;
        z.edge_steps = edge_steps;
        z.dead = dead;
        struct Record
        {
            double t = 0.;
            double area[6]{};
            std::size_t n = 0;
        } record;
        z.interval_context = &record;
        z.on_interval =
            [](void* ptr, double t0, double t1, unsigned mask, const ABC& vb, const ABC& vp, const LCPlant&) {
                auto& row = *static_cast<Record*>(ptr);
                check(t0 == row.t && t1 > t0 && t1 - t0 <= Ts / 50. + 1.e-16, "MNA step coverage");
                check(mask < 64 && (mask >> 3) == (mask & 7U) && vb == vp, "simultaneous bridge edges");
                for (unsigned j = 0; j < 6; ++j)
                    if ((mask >> j) & 1U)
                        row.area[j] += t1 - t0;
                ++row.n;
                row.t = t1;
            };
        const double duty = double(width) / counts;
        const ABC d{duty, duty, duty};
        z.advance_pwm(0., d, d, {.95, -.29}, .2, 50, 2.45);
        check(record.t == Ts && z.intervals == record.n, "carrier duration");
        for (unsigned i = 0; i < 6; ++i)
        {
            double expected = duty;
            if (width && width < counts)
                expected = i % 3 == 0 ? std::max(0., duty - dead / Ts) : std::min(.5 * (1. + duty), duty + dead / Ts);
            check(std::abs(record.area[i] / Ts - expected) < 1.e-12, "dead time pulse area");
        }
    }
}
double compare(const Circuit& a, const Circuit& b)
{
    double error = 0.;
    for (unsigned i = 0; i < 3; ++i)
        error = std::max({error,
            std::abs(a.lc.ib[i] - b.lc.ib[i]),
            std::abs(a.lc.ip[i] - b.lc.ip[i]),
            std::abs(a.lc.ig[i] - b.lc.ig[i]),
            std::abs(a.lc.vc[i] - b.lc.vc[i])});
    return error;
}

void check_trajectory(unsigned counts, double dead)
{
    constexpr double dc = 2.45, ratio = 1.25;
    Params b, p;
    b.x = .115;
    p.x = .05;
    p.i0 = .85;
    Circuit direct(b, p, .06, .1, ratio), reference = direct;
    direct.dead = reference.dead = dead;
    direct.pwm_counts = counts;
    double err = 0., aperture_gap = 0.;
    for (int k = 0; k < 1200; ++k)
    {
        const double t = k * Ts;
        const Adc x = adc_snapshot(direct, t, dc, .001, -.002);
        Sample ess{}, pv{};
        adc_samples(x, k, ess, pv);
        check(std::abs(ess.u.vd - direct.v.d - .001) < 1.e-12 && std::abs(ess.u.vq - direct.v.q + .002) < 1.e-12 &&
                  std::abs(pv.u.vd - direct.v.d) < 1.e-12 && std::abs(pv.u.iq - direct.p.q / ratio) < 1.e-12 &&
                  std::abs(ess.u.id - direct.b.d) < 1.e-12 && std::abs(ess.gd - direct.grid.d) < 1.e-12 &&
                  std::abs(ess.mq - direct.meanGrid.q) < 1.e-12 && std::abs(ess.u.vcq - direct.cap.q) < 1.e-12 &&
                  pv.u.dc == 1.,
            "sample selection and orientation");

        const Adc raw = adc_snapshot(direct, t, dc, 0., 0., true);
        adc_samples(raw, k, ess, pv, true);
        aperture_gap = std::max(aperture_gap, std::abs(ess.u.vd - direct.v.d));
        if (k)
        {
            const auto expected = Reference((k - .5) * Ts).dq(direct.avgPccAbc.data());
            check(raw[0] == direct.avgPccAbc[0] && raw[15] == direct.avgGridAbc[0] &&
                      std::abs(ess.u.vd - expected.d) < 1.e-12,
                "plain aperture timing");
        }

        const DQ u{1.006, .069}, w{1.0085, .0425}, e{.95, -.29};
        const double xg = k < 400 ? .199 : .269;
        ABC db = duty(Reference(t + .5 * Ts).abc(u), dc);
        ABC dp = duty(Reference(t + .5 * Ts).abc(w), dc);
        if (counts)
        {
            for (ABC* d : {&db, &dp})
                for (double& v : *d)
                    v = std::round(v * counts) / counts;
            // Compares CCTL gates against an independent continuous carrier
            // limited to the same quantized widths and exact dead time.
            reference.advance_pwm(t, db, dp, e, xg, 50, dc);
        }
        else
            reference.advance(t, u, w, e, xg, 50, true, dc, nullptr);
        direct.advance_pwm(t, db, dp, e, xg, 50, dc);
        err = std::max(err, compare(direct, reference));
    }
    std::printf("counts=%u dead_s=%.3g max_state_error=%.5g max_aperture_gap=%.5g\n", counts, dead, err, aperture_gap);
    check(err < 1.e-11 && aperture_gap > 1.e-9, "trajectory or aperture check");
}
} // namespace

int main()
{
    try
    {
        check_adc();
        for (unsigned counts : {0U, 2500U, 5000U})
        {
            if (counts)
            {
                check_pulses(counts);
                for (unsigned m : {1U, 2U, 4U, 8U})
                    for (double dead : {0., 1.e-6})
                        check_interval_widths(counts, m, dead);
            }
            for (double dead : {0., 1.e-6})
                check_trajectory(counts, dead);
        }
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "PIL I/O test failed: %s\n", e.what());
        return 1;
    }
    return 0;
}
