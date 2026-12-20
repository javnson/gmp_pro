// Repeat one frozen PWM train. The timed region excludes all disk I/O,
// the control law, ADC codecs and any communication with a target.
#include "hw/circuit.hpp"
#include <chrono>
#include <vector>

int main()
{
    using namespace pvess;
    constexpr unsigned periods = 1200, counts = 2500;
    const double dc = 800. / (400. * std::sqrt(2. / 3.));
    Params b, p;
    b.x = .115;
    p.x = .05;
    p.i0 = .85;
    Circuit initial(b, p, .06, .1);
    initial.pwm_counts = counts;
    const double pre = .5 / 2.5 / std::sqrt(1.01), post = .5 / 1.85 / std::sqrt(1.01);
    const DQ source{1. - pre * (.1 * initial.grid.d - initial.grid.q), -pre * (initial.grid.d + .1 * initial.grid.q)};
    std::vector<ABC> db(periods), dp(periods);
    for (unsigned k = 0; k < periods; ++k)
    {
        db[k] = pwm_duty((k + .5) * Ts, 1.006, .069, dc);
        dp[k] = pwm_duty((k + .5) * Ts, 1.0085, .0425, dc);
        for (auto* compare : {&db[k], &dp[k]})
            for (double& v : *compare)
                v = std::round(v * counts) / counts;
    }

    std::vector<std::array<double, 12>> states(periods);
    for (unsigned n : {8U, 10U, 25U, 50U, 100U})
    {
        for (unsigned m : {1U, 2U, 4U, 8U})
        {
            std::array<double, 7> seconds{};
            std::size_t intervals = 0;
            for (unsigned repeat = 0; repeat <= seconds.size(); ++repeat)
            {
                Circuit z = initial;
                z.edge_steps = m;
                intervals = 0;
                auto start = std::chrono::steady_clock::now();
                for (unsigned k = 0; k < periods; ++k)
                {
                    z.advance_pwm(k * Ts, db[k], dp[k], source, k < 400 ? pre : post, n, dc);
                    intervals += z.intervals;
                    auto sample = states[k].begin();
                    for (const auto* v : {z.lc.ib, z.lc.ip, z.lc.ig, z.lc.vc})
                        sample = std::copy_n(v, 3, sample);
                }
                const auto elapsed = std::chrono::steady_clock::now() - start;
                if (repeat)
                    seconds[repeat - 1] = std::chrono::duration<double>(elapsed).count();
            }
            std::sort(seconds.begin(), seconds.end());
            for (unsigned k = 0; k < periods; ++k)
            {
                std::printf("%u,%u,%zu,%.12g,%u", n, m, intervals, seconds[seconds.size() / 2], k);
                for (double x : states[k])
                    std::printf(",%.17g", x);
                std::putchar('\n');
            }
        }
    }
    return std::ferror(stdout) ? 1 : 0;
}
