#pragma once
#include "pil/io.hpp"
#include <cctl/component/control_peripheral/ti_epwm.hpp>

namespace pvess
{
// A host-side, three-leg time-base model. The inputs are register widths
// in duty units. Restore integer counts with round, never floor. Internal
// TBCLK is doubled to represent width=1 as an interior compare, leaving
// both endpoint codes (constant low and high) unambiguous.
class PwmBank
{
    std::array<cctl::ti_epwm<double>, 3> leg;
    std::array<bool, 3> negative{};

  public:
    double latch(ABC& d, unsigned counts, double dead, const double* currents)
    {
        const unsigned db = static_cast<unsigned>(std::llround(2. * counts * dead / Ts));
        for (unsigned i = 0; i < 3; ++i)
        {
            const unsigned high = static_cast<unsigned>(std::llround(counts * d[i]));
            const unsigned blank = currents[i] == 0. ? 0U : 2U * db;
            leg[i] = cctl::ti_epwm<double>::make(4. * counts / Ts, 2U * counts - 1U, blank, blank);
            leg[i].apply_control(static_cast<std::int32_t>(2U * (counts - high)), true);
            d[i] = double(high) / counts;
            negative[i] = currents[i] < 0.;
        }
        return db / (2. * counts);
    }

    ABC voltage(double phase, double dc, unsigned* state = nullptr, unsigned shift = 0)
    {
        ABC v{};
        double sum = 0.;
        for (unsigned i = 0; i < 3; ++i)
        {
            const auto gates = leg[i].sample(phase * Ts);
            // In the both-off interval, negative converter current returns
            // through the upper diode. Hold the boundary polarity for one T.
            v[i] = (gates.upper || (!gates.lower && negative[i])) ? dc : 0.;
            if (state && v[i] != 0.)
                *state |= 1u << (i + shift);
            sum += v[i];
        }
        for (double& x : v)
            x -= sum / 3.;
        return v;
    }
};
} // namespace pvess
