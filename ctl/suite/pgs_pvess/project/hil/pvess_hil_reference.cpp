/**
 * @file pvess_hil_reference.cpp
 * @brief CCTL three-phase PWM and generated LC kernel as an independent oracle.
 */
#include "../cctl/hw/circuit.hpp"
#include <ctrl_settings.h>
#include <iomanip>
#include <iostream>
#include <string>

namespace
{
/** @brief Track requested state samples, excluding any padded last carrier. */
struct Capture
{
    unsigned remaining;
    std::size_t total = 0;
};

/** @brief Project one set of three branch values to stationary alpha-beta. */
void axes(const double* abc)
{
    const auto point = pvess::Reference(0).dq(abc);
    std::cout << point.d << ' ' << point.q << ' ';
}

/** @brief Report measured converter voltages and all LC states after each physical interval. */
void observe(void* context,
    double start,
    double end,
    unsigned,
    const pvess::ABC& ess,
    const pvess::ABC& pv,
    const pvess::LCPlant& cell)
{
    auto& capture = *static_cast<Capture*>(context);
    if (std::abs(end - start - pvess::Ts / PVESS_MNA_STEPS) > 1e-14)
        throw std::runtime_error("PWM edge did not land on the requested time grid");
    ++capture.total;
    if (capture.remaining)
    {
        axes(ess.data());
        axes(pv.data());
        axes(cell.ib);
        axes(cell.ip);
        axes(cell.ig);
        axes(cell.vc);
        std::cout << '\n';
        --capture.remaining;
    }
}
} // namespace

/** @brief Run the suite circuit directly on two preloaded, held dq voltage commands. */
int main(int argc, char** argv)
{
    using namespace pvess;
    if (argc != 2)
        return 2;
    Capture capture{static_cast<unsigned>(std::stoul(argv[1]))};
    std::cout << std::setprecision(17);
    Params ess{}, pv{};
    ess.i0 = 0.6;
    pv.i0 = 0.85;
    ess.x = 0.115;
    pv.x = 0.05;
    Circuit plant(ess, pv, 0.06, 0.10);
    plant.pwm_counts = PVESS_MNA_STEPS / 2;
    plant.on_interval = observe;
    plant.interval_context = &capture;
    const double dc = 800 / (400 * std::sqrt(2.0 / 3.0));
    const double x = 0.5 / 2.5 / std::sqrt(1.01);
    const DQ source{1 - x * (plant.rx * plant.grid.d - plant.grid.q), -x * (plant.grid.d + plant.rx * plant.grid.q)};
    for (unsigned k = 0; capture.remaining; ++k)
    {
        const auto b = pwm_duty((k + 0.5) * Ts, 1 + ess.r * ess.i0, ess.x * ess.i0, dc);
        const auto p = pwm_duty((k + 0.5) * Ts, 1 + pv.r * pv.i0, pv.x * pv.i0, dc);
        const double scr = k < 40 ? 2.5 : 1.85;
        plant.advance_pwm(k * Ts, b, p, source, 0.5 / scr / std::sqrt(1.01), PVESS_MNA_STEPS, dc);
        if (capture.total != std::size_t(k + 1) * PVESS_MNA_STEPS)
            return 3;
    }
    return 0;
}
