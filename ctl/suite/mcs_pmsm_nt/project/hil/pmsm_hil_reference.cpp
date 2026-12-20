/**
 * @file pmsm_hil_reference.cpp
 * @brief Check the matrix replay against the nonlinear CCTL current-source motor.
 */
#include <cctl/component/circuit_model/pmsm_cs.hpp>
#ifdef GMP_HIL_MNA
#include <pmsmcircuit.hpp>
#endif
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

/** @brief Run the CCTL motor with ideal poles or the generated inverter and sensor network. */
int main(int argc, char** argv)
{
    if (argc != 2)
        return 2;
    const unsigned steps = static_cast<unsigned>(std::stoul(argv[1]));
    cctl::pmsm_cs_parameters<double> p;
    p.integration_method = cctl::pmsm_cs_integration_method::forward_euler;
    p.viscous_friction_nm_s = 247.3e-6;
    cctl::pmsm_cs<double> motor(p);
    std::cout << std::setprecision(17);
    std::array<double, 3> width{};
    constexpr double dc = 48.0;
#ifdef GMP_HIL_MNA
    PmsmCircuit bridge;
    PmsmCircuit::Inputs input;
    input.VS1 = dc;
    for (unsigned k = 0; k < 200; ++k)
        bridge.step_short(input);
#endif
    for (unsigned k = 0; k < steps; ++k)
    {
        if (k % 500 == 0)
        {
            const auto theta = motor.output.electrical_angle_rad;
            for (int i = 0; i < 3; ++i)
            {
                const double phase = theta - (2.0 * std::acos(-1.0) / 3.0) * i;
                width[i] = 0.75 * std::cos(phase) - 3.0 * std::sin(phase);
            }
            const double offset = 0.5 * (std::fmax(width[0], std::fmax(width[1], width[2])) +
                                            std::fmin(width[0], std::fmin(width[1], width[2])));
            for (double& v : width)
                v = std::round(250 * (0.5 + (v - offset) / dc));
        }
        std::array<double, 3> pole{};
        for (int i = 0; i < 3; ++i)
            pole[i] = std::abs(double(k % 500) - 249.5) < width[i] ? dc : 0;
#ifdef GMP_HIL_MNA
        input.PWM1 = pole[0] > 0;
        input.PWM2 = !input.PWM1;
        input.PWM3 = pole[1] > 0;
        input.PWM4 = !input.PWM3;
        input.PWM5 = pole[2] > 0;
        input.PWM6 = !input.PWM5;
        input.IPMSM1_A = motor.output.phase_current_a[0];
        input.IPMSM1_B = motor.output.phase_current_a[1];
        input.IPMSM1_C = motor.output.phase_current_a[2];
        const auto& v = bridge.step_normal(input);
        motor.step(v.VPMSM1_A, v.VPMSM1_B, v.VPMSM1_C, k < 1000 ? 0.0 : 0.02);
        std::cout << bridge.last_calculation_state_index() << ' ';
        for (unsigned i = 0; i < PmsmCircuit::state_count; ++i)
            std::cout << bridge.state_physical(i) << ' ';
        for (double value : {v.VADC_VDC,
                 v.VADC_VC,
                 v.VADC_VB,
                 v.VADC_VA,
                 v.VADC_IC,
                 v.VADC_IB,
                 v.VADC_IA,
                 v.VAM3,
                 v.VAM2,
                 v.VAM1,
                 v.VPMSM1_A,
                 v.VPMSM1_B,
                 v.VPMSM1_C})
            std::cout << value << ' ';
#else
        const double common = (pole[0] + pole[1] + pole[2]) / 3;
        motor.step(pole[0] - common, pole[1] - common, pole[2] - common, k < 1000 ? 0.0 : 0.02);
#endif
        for (unsigned i = 0; i < 4; ++i)
            std::cout << motor.state()[i] << (i == 3 ? '\n' : ' ');
    }
    return 0;
}
