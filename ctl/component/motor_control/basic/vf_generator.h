/**
 * @file vf_generator.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Provides open-loop V/F (Voltage/Frequency) profile generators for motor control.
 * @details The angle outputs represent electrical turns (1.0 == 2*pi rad). Call each step once per
 * interrupt at the frequency passed to its initializer. A negative target reverses rotation.
 * @version 0.2
 * @date 2024-09-30
 *
 * @copyright Copyright GMP(c) 2024
 *
 */

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/basic/divider.h>
#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/component/intrinsic/basic/slope_limiter.h>
#include <ctl/component/intrinsic/discrete/signal_generator.h>
#include <ctl/component/motor_control/interface/encoder.h>

#ifndef _FILE_CONST_VF_H_
#define _FILE_CONST_VF_H_

#ifdef __cplusplus
extern "C"
{
#endif //__cplusplus

/*---------------------------------------------------------------------------*/
/* Constant Frequency Generator                                              */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup ConstFGen Constant Frequency Generator
 * @brief A module to generate a constant frequency signal output.
 * @details This file includes modules for generating constant frequency, sloped frequency,
 * and a full constant V/F profile. These are typically used for simple open-loop
 * control of AC motors.
 * This module uses a ramp generator to produce a continuously incrementing
 * angle (position) at a fixed frequency.
 * @{
 */

/**
 * @brief Data structure for the Constant Frequency Controller.
 */
typedef struct _tag_const_f
{
    /** @brief Encoder output interface, provides position information. */
    rotation_ift enc;

    /** @brief Ramp generator to produce the angle signal. */
    ctl_ramp_generator_t rg;

} ctl_const_f_controller;

/**
 * @brief Initializes the Constant Frequency Controller.
 * @param[out] ctrl Pointer to the ctl_const_f_controller object.
 * @param[in] frequency The desired constant frequency in Hz.
 * @param[in] isr_freq The frequency of the interrupt service routine (ISR) in Hz.
 */
void ctl_init_const_f_controller(ctl_const_f_controller* ctrl, parameter_gt frequency, parameter_gt isr_freq);

/**
 * @brief Executes one step of the constant frequency controller.
 * @details This function calculates the next electrical position based on the fixed
 * frequency and should be called periodically within the control ISR.
 * @param[in,out] ctrl Pointer to the ctl_const_f_controller object.
 */
GMP_STATIC_INLINE void ctl_step_const_f_controller(ctl_const_f_controller* ctrl)
{
    ctrl->enc.elec_position = ctl_step_ramp_generator(&ctrl->rg);
    ctrl->enc.position = ctrl->enc.elec_position;
}

/** @} */ // end of ConstFGen group

/*---------------------------------------------------------------------------*/
/* Slope Frequency Generator                                                 */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup SlopeFGen Slope Frequency Generator
 * @ingroup CTL_MC_COMPONENT
 * @brief A module that generates a frequency signal with a controlled slope.
 *
 * This module changes the output frequency from its current value to a
 * target value gradually, following a defined slope (rate of change).
 * @{
 */

/**
 * @brief Data structure for the Slope Frequency Controller.
 */
typedef struct _tag_slope_f
{
    /** @brief Encoder output interface, provides position information. */
    rotation_ift enc;

    /** @brief Input: The target frequency for the generator in pu, base value is isr_freq. */
    ctrl_gt target_frequency;

    /** @brief Output: The current instantaneous frequency in pu, base value is isr_freq. */
    ctrl_gt current_freq;

    /** @brief Ramp generator to produce the angle signal. */
    ctl_ramp_generator_t rg;

    /** @brief Slope limiter to control the rate of frequency change, pu isr_freq/s. */
    ctl_slope_limiter_t freq_slope;

} ctl_slope_f_controller;

/**
 * @brief Initializes the Constant Slope Frequency Controller.
 * @param[out] ctrl Pointer to the ctl_slope_f_controller object.
 * @param[in] frequency The initial target frequency in Hz.
 * @param[in] freq_slope The maximum rate of frequency change in Hz/s.
 * @param[in] isr_freq The frequency of the interrupt service routine (ISR) in Hz.
 */
void ctl_init_const_slope_f_controller(ctl_slope_f_controller* ctrl, parameter_gt frequency, parameter_gt freq_slope,
                                       parameter_gt isr_freq);

/**
 * @brief Executes one step of the slope frequency controller.
 * @details This function updates the current frequency based on the slope,
 * and then generates the next electrical angle.
 * @param[in,out] ctrl Pointer to the ctl_slope_f_controller object.
 * @return ctrl_gt The new electrical position (angle).
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_slope_f(ctl_slope_f_controller* ctrl)
{
    // Step to the next frequency according to the slope limit
    ctrl->current_freq = ctl_step_slope_limiter(&ctrl->freq_slope, ctrl->target_frequency);

    // Update the ramp generator's slope (i.e., its frequency)
    ctl_set_ramp_generator_slope(&ctrl->rg, ctrl->current_freq);

    // Generate the next angle based on the new frequency
    ctrl->enc.elec_position = ctl_step_ramp_generator(&ctrl->rg);
    ctrl->enc.position = ctrl->enc.elec_position;

    return ctrl->enc.elec_position;
}

/**
 * @brief Resets the internal state of the frequency slope limiter.
 * @param[in,out] ctrl Pointer to the ctl_slope_f_controller object.
 */
GMP_STATIC_INLINE void ctl_clear_slope_f(ctl_slope_f_controller* ctrl)
{
    ctl_clear_slope_limiter(&ctrl->freq_slope);
}

/**
 * @brief Sets a new target frequency for the slope generator.
 * @param[in,out] ctrl Pointer to the ctl_slope_f_controller object.
 * @param[in] target_freq The new target frequency in Hz.
 * @param[in] isr_freq The frequency of the interrupt service routine (ISR) in Hz.
 */
void ctl_set_slope_f_freq(ctl_slope_f_controller* ctrl, parameter_gt target_freq, parameter_gt isr_freq);

/**
 * @brief Data structure for the Slope Frequency Controller (Per-Unit Version).
 */
typedef struct _tag_slope_f_pu
{
    /** @brief Encoder output interface, provides position information. */
    rotation_ift enc;

    /** @brief Input: The target frequency for the generator in pu.
     * 1.0 pu = Motor Rated Electrical Frequency. */
    ctrl_gt target_freq_pu;

    /** @brief Output: The current instantaneous frequency in pu. */
    ctrl_gt current_freq_pu;

    /** @brief Coefficient to convert frequency PU to Ramp Generator Slope (Step).
     * Calculation: (Rated_Freq_Hz / ISR_Freq_Hz).
     * Real_Step = current_freq_pu * ratio_freq_pu_to_step. */
    ctrl_gt ratio_freq_pu_to_step;

    /** @brief Ramp generator to produce the angle signal. */
    ctl_ramp_generator_t rg;

    /** @brief Slope limiter to control the rate of frequency change.
     * The limits here are in (PU / ISR_Tick). */
    ctl_slope_limiter_t freq_slope;

} ctl_slope_f_pu_controller;

/**
 * @brief Initializes the Constant Slope Frequency Controller (PU).
 * @param[out] ctrl Pointer to the ctl_slope_f_pu_controller object.
 * @param[in] frequency The initial target frequency in Hz.
 * @param[in] freq_slope The maximum rate of frequency change in Hz/s.
 * @param[in] rated_krpm The motor rated speed in krpm (Base value source).
 * @param[in] pole_pairs The motor pole pairs (Base value source).
 * @param[in] isr_freq The frequency of the interrupt service routine (ISR) in Hz.
 */
void ctl_init_const_slope_f_pu_controller(ctl_slope_f_pu_controller* ctrl, parameter_gt frequency,
                                          parameter_gt freq_slope, parameter_gt rated_krpm, parameter_gt pole_pairs,
                                          parameter_gt isr_freq);

/**
 * @brief Executes one step of the slope frequency controller (PU).
 * @param[in,out] ctrl Pointer to the ctl_slope_f_pu_controller object.
 * @return ctrl_gt The new electrical position (angle).
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_slope_f_pu(ctl_slope_f_pu_controller* ctrl)
{
    // 1. Ramp the Frequency in PU domain
    // Input: Target PU (e.g., 0.5 for half speed)
    // Output: Current PU (e.g., ramps 0.1, 0.11, 0.12...)
    ctrl->current_freq_pu = ctl_step_slope_limiter(&ctrl->freq_slope, ctrl->target_freq_pu);

    // 2. Convert PU Frequency to Ramp Generator Slope (Angle Increment)
    // Slope = Current_PU * (Base_Hz / ISR_Hz)
    ctrl_gt rg_slope = ctl_mul(ctrl->current_freq_pu, ctrl->ratio_freq_pu_to_step);

    // 3. Update Ramp Generator
    ctl_set_ramp_generator_slope(&ctrl->rg, rg_slope);

    // 4. Step Ramp Generator to get Angle
    ctrl->enc.elec_position = ctl_step_ramp_generator(&ctrl->rg);
    ctrl->enc.position = ctrl->enc.elec_position;

    return ctrl->enc.elec_position;
}

/**
 * @brief Resets the internal state of the frequency slope limiter.
 * @param[in,out] ctrl Pointer to the ctl_slope_f_controller object.
 */
GMP_STATIC_INLINE void ctl_clear_slope_f_pu(ctl_slope_f_pu_controller* ctrl)
{
    ctl_clear_slope_limiter(&ctrl->freq_slope);
}

/**
 * @brief Sets the target frequency (Converting Hz input to PU).
 * @param[in,out] ctrl Controller instance.
 * @param[in] target_freq_hz Target frequency in Hz.
 * @param[in] rated_krpm Motor rated speed (Base).
 * @param[in] pole_pairs Motor pole pairs (Base).
 */
GMP_STATIC_INLINE void ctl_set_slope_f_pu_freq(ctl_slope_f_pu_controller* ctrl, parameter_gt target_freq_hz,
                                               parameter_gt rated_krpm, parameter_gt pole_pairs)
{
    // Re-calculate base to be safe, or store base_freq in struct to save math
    parameter_gt base_freq_hz = (rated_krpm * 1000.0f * pole_pairs) / 60.0f;

    if (base_freq_hz > 0.1f)
    {
        ctrl->target_freq_pu = real2ctrl(target_freq_hz / base_freq_hz);
    }
}

/** @} */ // end of SlopeFGen group

/*---------------------------------------------------------------------------*/
/* Constant V/F Profile Generator                                            */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup ConstVFGen Constant V/F Profile Generator
 * @ingroup CTL_MC_COMPONENT
 * @brief A module to generate a constant Volts/Hertz (V/F) profile.
 *
 * This module is used for open-loop speed control of an AC motor. It generates
 * a variable frequency to control speed and a variable voltage that maintains
 * a constant V/F ratio, which helps in keeping the motor's magnetic flux constant.
 * @{
 */

/**
 * @brief Data structure for the Constant V/F Controller.
 */
typedef struct _tag_const_vf
{
    /** @brief Encoder output interface, provides position information. */
    rotation_ift enc;

    /** @brief Signed target in electrical turns per interrupt (frequency / isr_freq). */
    ctrl_gt target_frequency;

    /** @brief Output: The calculated target voltage magnitude (p.u.). */
    ctrl_gt target_voltage;

    /** @brief Slew-limited electrical frequency in turns per interrupt. */
    ctrl_gt current_freq;

    /** @brief Zero-voltage threshold in turns per interrupt. Set after initialization if needed. */
    ctrl_gt freq_deadband;

    /**
     * @brief Voltage gain in pu per electrical turn per interrupt, scaled from the input pu/Hz ratio.
     * @details This parameter defines the proportional relationship between voltage and frequency.
     * The underlying electromagnetic principle is:
     * @f[ E = 4.44 \cdot N \cdot \Phi \cdot f = V_{ratio} \cdot f @f]
     * where @f( E @f) is the EMF, @f( N @f) is the number of turns, @f( \Phi @f) is the magnetic flux,
     * and @f( f @f) is the frequency.
     */
    ctrl_gt v_over_f;

    /** @brief A voltage boost applied at low frequencies to compensate for stator resistance (IR drop). */
    ctrl_gt v_bias;

    /** @brief Ramp generator to produce the angle signal. */
    ctl_ramp_generator_t rg;

    /** @brief Slope limiter to control the rate of frequency change. */
    ctl_slope_limiter_t freq_slope;

    /** @brief Saturation block to limit the output voltage magnitude. */
    ctl_saturation_t volt_sat;

} ctl_const_vf_controller;

/**
 * @brief Initializes the Constant V/F Controller.
 * @details The ISR frequency is the second argument. The signed target in Hz is converted to turns
 * per interrupt, and the voltage request is bias plus the gain times the absolute frequency in Hz.
 * For fixed point, both the scaled gain (voltage_over_frequency times isr_freq) and the slope step
 * (freq_slope divided by isr_freq squared) must be representable in ctrl_gt.
 * @pre Positive ISR rate, frequency slew limit and voltage bound. Use a nonnegative ratio and bias.
 * @post Starts at zero speed, zero angle and zero voltage with a zero deadband.
 * @param[out] ctrl Pointer to the ctl_const_vf_controller object.
 * @param[in] isr_freq The frequency of the interrupt service routine (ISR) in Hz.
 * @param[in] frequency The initial target frequency in Hz.
 * @param[in] freq_slope The maximum rate of frequency change in Hz/s.
 * @param[in] voltage_bound The maximum output voltage magnitude (p.u.).
 * @param[in] voltage_over_frequency The V/F ratio constant (p.u./Hz).
 * @param[in] voltage_bias The voltage boost at low frequencies (p.u.).
 */
void ctl_init_const_vf_controller(ctl_const_vf_controller* ctrl, parameter_gt isr_freq, parameter_gt frequency,
                                  parameter_gt freq_slope, ctrl_gt voltage_bound, ctrl_gt voltage_over_frequency,
                                  ctrl_gt voltage_bias);

/**
 * @brief Executes one step of the constant V/F controller.
 * @details This function calculates the next frequency and the corresponding voltage
 * magnitude based on the V/F profile. It then generates the next electrical angle.
 * The voltage is zero inside the frequency deadband, including at standstill.
 * @param[in,out] ctrl Pointer to the ctl_const_vf_controller object.
 * @return ctrl_gt The calculated target voltage amplitude (p.u.).
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_const_vf(ctl_const_vf_controller* ctrl)
{
    // Step to the next frequency according to the slope limit
    ctrl->current_freq = ctl_step_slope_limiter(&ctrl->freq_slope, ctrl->target_frequency);

    // Calculate the absolute value of the frequency for voltage calculation
    ctrl_gt freq_abs = (ctrl->current_freq >= 0) ? ctrl->current_freq : -ctrl->current_freq;

    // Calculate target voltage magnitude based on the V/F profile
    if (freq_abs > ctrl->freq_deadband)
    {
        ctrl->target_voltage = ctl_step_saturation(&ctrl->volt_sat, ctrl->v_bias + ctl_mul(ctrl->v_over_f, freq_abs));
    }
    else // In dead-band
    {
        ctrl->target_voltage = 0;
    }

    // Update the ramp generator's slope (i.e., its frequency)
    ctl_set_ramp_generator_slope(&ctrl->rg, ctrl->current_freq);

    // Generate the next angle based on the new frequency
    ctrl->enc.elec_position = ctl_step_ramp_generator(&ctrl->rg);
    ctrl->enc.position = ctrl->enc.elec_position;

    // Return the calculated voltage magnitude
    return ctrl->target_voltage;
}

/**
 * @brief Sets a new target frequency for the V/F controller.
 * @param[in,out] ctrl Pointer to the ctl_const_vf_controller object.
 * @param[in] target_freq The new target frequency in Hz.
 * @param[in] isr_freq The frequency of the interrupt service routine (ISR) in Hz.
 */
void ctl_set_const_vf_target_freq(ctl_const_vf_controller* ctrl, parameter_gt target_freq, parameter_gt isr_freq);

/**
 * @}
 */ // end of ConstVFGen group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_CONST_VF_H_
