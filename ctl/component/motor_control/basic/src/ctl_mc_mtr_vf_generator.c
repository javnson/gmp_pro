/**
 * @file ctl_mc_mtr_vf_generator.c
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Configure electrical angle ramps and open-loop voltage profiles.
 * @details Public parameters and units are defined in vf_generator.h. Electrical angle uses turns
 * (1.0 == 2*pi rad). The ramp advances once per control interrupt.
 * @version 0.1
 * @date 2024-09-30
 *
 * @copyright Copyright GMP(c) 2024
 *
 */

#include <ctl/math_block/gmp_math.h>


//////////////////////////////////////////////////////////////////////////
// const f module

#include <ctl/component/motor_control/basic/vf_generator.h>

void ctl_init_const_f_controller(ctl_const_f_controller* ctrl, parameter_gt frequency, parameter_gt isr_freq)
{
    // ctl_setup_ramp_gen(&ctrl->rg, real2ctrl(frequency / isr_freq), 1, 0);

    ctrl->enc.elec_position = 0;
    ctrl->enc.position = 0;

    ctl_init_ramp_generator_via_freq(&ctrl->rg, isr_freq, frequency, 1, 0);
}

// Const slope Frequency module

void ctl_init_const_slope_f_controller(
    // controller object
    ctl_slope_f_controller* ctrl,
    // target frequency, Hz
    parameter_gt frequency,
    // frequency slope, Hz/s
    parameter_gt freq_slope,
    // ISR frequency
    parameter_gt isr_freq)
{
    ctrl->enc.elec_position = 0;
    ctrl->enc.position = 0;

    // init ramp frequency is 0
    ctl_init_ramp_generator_via_freq(&ctrl->rg, isr_freq, 0, 1, 0);

    ctrl->target_frequency = frequency / isr_freq;

    ctl_init_slope_limiter(&ctrl->freq_slope, real2ctrl(freq_slope / isr_freq), -real2ctrl(freq_slope / isr_freq),
                           isr_freq);
}

// change target frequency
void ctl_set_slope_f_freq(
    // Const VF controller
    ctl_slope_f_controller* ctrl,
    // target frequency, unit Hz
    parameter_gt target_freq,
    // Main ISR frequency
    parameter_gt isr_freq)
{
    ctrl->target_frequency = real2ctrl(target_freq / isr_freq);
}

/**
 * @brief Initializes the Constant Slope Frequency Controller (PU).
 */
void ctl_init_const_slope_f_pu_controller(ctl_slope_f_pu_controller* ctrl, parameter_gt frequency,
                                          parameter_gt freq_slope, parameter_gt rated_krpm, parameter_gt pole_pairs,
                                          parameter_gt isr_freq)
{
    // 1. Calculate Base Frequency (Rated Electrical Hz)
    // f_base = (RPM * Poles) / 60
    // rated_krpm is in 1000 RPM
    parameter_gt base_freq_hz = (rated_krpm * 1000.0f * pole_pairs) / 60.0f;

    // Prevent divide by zero if user inputs bad data
    if (base_freq_hz < 0.1f)
        base_freq_hz = 1.0f;

    // 2. Clear Positions
    ctrl->enc.elec_position = 0;
    ctrl->enc.position = 0;

    // 3. Init Ramp Generator
    // The slope will be updated in the step function, init with 0.
    // Range is [0, 1) for electrical angle.
    ctl_init_ramp_generator_via_freq(&ctrl->rg, isr_freq, 0, 1, 0);

    // 4. Calculate Conversion Ratio
    // This ratio converts "1.0 pu frequency" into "step size per ISR tick"
    // step = (f_base / f_isr)
    ctrl->ratio_freq_pu_to_step = real2ctrl(base_freq_hz / isr_freq);

    // 5. Initialize Target Frequency in PU
    // target_pu = target_hz / base_hz
    ctrl->target_freq_pu = real2ctrl(frequency / base_freq_hz);

    // 6. Initialize Slope Limiter
    // The limiter needs to limit the change of PU per Tick.
    // Max Change (Hz/s) = freq_slope
    // Max Change (PU/s) = freq_slope / base_freq_hz
    ctrl_gt slope_limit_per_tick = real2ctrl(freq_slope / base_freq_hz);

    ctl_init_slope_limiter(&ctrl->freq_slope, slope_limit_per_tick, -slope_limit_per_tick, isr_freq);

    // Set initial output of limiter to current target (assuming instant start if needed, or 0)
    // Usually start from 0 for soft start
    ctrl->freq_slope.out = 0;
    ctrl->current_freq_pu = 0;
}

// VF controller

void ctl_init_const_vf_controller(ctl_const_vf_controller* ctrl, parameter_gt isr_freq, parameter_gt frequency,
                                  parameter_gt freq_slope, ctrl_gt voltage_bound, ctrl_gt voltage_over_frequency,
                                  ctrl_gt voltage_bias)
{
    gmp_ctl_assert(ctrl);
    gmp_ctl_assert(isr_freq > CTL_PARAM_CONST_ZERO);
    gmp_ctl_assert(freq_slope > CTL_PARAM_CONST_ZERO);
    gmp_ctl_assert(voltage_bound > CTL_CTRL_CONST_ZERO);

    ctrl->enc.elec_position = CTL_CTRL_CONST_ZERO;
    ctrl->enc.position = CTL_CTRL_CONST_ZERO;
    ctrl->enc.revolutions = 0;
    ctl_init_ramp_generator_via_freq(&ctrl->rg, isr_freq, 0, 1, 0);

    // The ramp takes electrical turns per tick. Convert the V/Hz gain once in the parameter domain.
    ctrl->target_frequency = param2ctrl(frequency / isr_freq);
    ctrl->current_freq = CTL_CTRL_CONST_ZERO;
    ctrl->freq_deadband = CTL_CTRL_CONST_ZERO;
    ctrl->target_voltage = CTL_CTRL_CONST_ZERO;
    ctrl->v_over_f = param2ctrl(ctrl2param(voltage_over_frequency) * isr_freq);
    ctrl->v_bias = voltage_bias;

    // The limiter divides this normalized rate per second by the sample frequency internally.
    ctl_init_slope_limiter(&ctrl->freq_slope, freq_slope / isr_freq, -freq_slope / isr_freq, isr_freq);
    ctl_init_saturation(&ctrl->volt_sat, -voltage_bound, voltage_bound);
    ctrl->volt_sat.out = CTL_CTRL_CONST_ZERO;
}

// change target frequency
void ctl_set_const_vf_target_freq(
    // Const VF controller
    ctl_const_vf_controller* ctrl,
    // target frequency, unit Hz
    parameter_gt target_freq,
    // Main ISR frequency
    parameter_gt isr_freq)
{
    ctrl->target_frequency = real2ctrl(target_freq / isr_freq);
}
