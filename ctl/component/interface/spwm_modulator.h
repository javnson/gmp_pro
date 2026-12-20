/**
 * @file spwm_modulator.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Three-level neutral-point-clamped PWM with current-dependent dead-time compensation.
 * @version 1.0
 * @date 2026-01-15
 *
 * @copyright Copyright GMP(c) 2025
 */

/**
 * @defgroup CTL_TP_MODULATION_API Three-Phase Modulation API
 * @{
 * @ingroup GMP_CTL_COMMON_INTERFACES
 * @brief Provides functions for generating three-phase PWM signals from voltage commands,
 * including dead-time compensation based on current direction.
 */

#ifndef _FILE_THREE_PHASE_MODULATION_H_
#define _FILE_THREE_PHASE_MODULATION_H_

#include <ctl/math_block/gmp_math.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @brief This macro notice that using negative logic.
 */
#ifndef PWM_MODULATOR_USING_NEGATIVE_LOGIC
/**
 * @brief Set to one to invert the sign of the phase command before duty conversion.
 */
#define PWM_MODULATOR_USING_NEGATIVE_LOGIC (0)
#endif // PWM_MODULATOR_USING_NEGATIVE_LOGIC

//////////////////////////////////////////////////////////////////////////
// SPWM modulator
//

/**
 * @brief Data structure for the three-phase bridge SPWM modulation module.
 * @note Recommended Value for Current Dead band:
 * - Theoretical Minimum: I_min = 2 * Coss * Vdc / T_dt
 * - Practical Setting: Typically 1% to 3% of the rated current.
 * - Tuning Guide: Set higher if zero-crossing oscillation occurs; set lower if crossover distortion is observed.
 * Ensure value is strictly larger than the ADC noise floor.
 */
typedef struct _tag_spwm_modulator
{
    // --- Input ---
    ctl_vector3_t vab0_out; //!< RO: target output voltage v alpha beta 0 (Input must be Per-Unit: -1.0 to 1.0).
    ctl_vector3_t* iuvw;    //!< RO: Filtered three-phase currents. POSITIVE direction = Flowing OUT of inverter.

    // --- Output Ports ---
    pwm_gt pwm_out[3]; //!< Final PWM compare values {A, B, C}.

    // --- Parameters ---
    pwm_gt pwm_full_scale;           //!< PWM counter period value (100% duty cycle).
    pwm_gt pwm_deadband_comp_val;    //!< Dead-time compensation value (in PWM counts). Added/Subtracted from CMP value.
    ctrl_gt current_deadband;        //!< Base threshold for dead-time compensation (e.g., 0.02pu).
    ctrl_gt current_hysteresis_band; //!< Hysteresis band width (e.g., 0.005pu).

    // --- Internal State ---
    vector3_gt vabc_out; //!< Three phase modulation references in p.u.
    signed short last_current_dir[3];         //!< State memory: 1(Pos), -1(Neg), 0(None).
    fast_gt flag_enable_deadband_compensator; //!< Enable dead band compensator.
} spwm_modulator_t;

/**
 * @brief Clears the internal states of the modulation module.
 * @ingroup CTL_TP_MODULATION_API
 * @param[in,out] mod Pointer to the @ref spwm_modulator_t structure.
 */
GMP_STATIC_INLINE void ctl_clear_spwm_modulator(spwm_modulator_t* mod)
{
    mod->pwm_out[phase_A] = 0;
    mod->pwm_out[phase_B] = 0;
    mod->pwm_out[phase_C] = 0;

    ctl_vector3_clear(&mod->vabc_out);

    mod->last_current_dir[phase_A] = 0;
    mod->last_current_dir[phase_B] = 0;
    mod->last_current_dir[phase_C] = 0;
}

/**
 * @brief Initializes the three-phase bridge modulation module.
 * @ingroup CTL_TP_MODULATION_API
 *
 * @param[out] mod SPWM compare outputs and current-direction state to initialize.
 * @param[in] pwm_full_scale PWM counter period in timer ticks.
 * @param[in] pwm_deadband_comp_val Dead-time correction magnitude in timer ticks.
 * @param[in] iuvw Borrowed A/B/C current vector. Refresh it before each compensated PWM update.
 * @param[in] current_deadband Zero-current deadband in phase-current units.
 * @param[in] current_hysteresis Width of the direction hysteresis band in phase-current units.
 */
void ctl_init_spwm_modulator(spwm_modulator_t* mod, pwm_gt pwm_full_scale, pwm_gt pwm_deadband_comp_val,
                             ctl_vector3_t* iuvw, ctrl_gt current_deadband, ctrl_gt current_hysteresis);

/**
 * @brief Enable current-polarity dead-time compensation in the compare output.
 * @param[in,out] mod SPWM modulator instance.
 */
GMP_STATIC_INLINE void ctl_enable_spwm_deadtime_compensation(spwm_modulator_t* mod)
{
    mod->flag_enable_deadband_compensator = 1;
}

/**
 * @brief Disable current-polarity dead-time compensation in the compare output.
 * @param[in,out] mod SPWM modulator instance.
 */
GMP_STATIC_INLINE void ctl_disable_spwm_deadtime_compensation(spwm_modulator_t* mod)
{
    mod->flag_enable_deadband_compensator = 0;
}

/**
 * @brief Executes one step of the three-phase modulation algorithm.
 * @ingroup CTL_TP_MODULATION_API
 * @details Converts per-unit voltage commands (-1.0 to 1.0) to PWM compare values,
 * and applies dead-time compensation based on the direction of phase currents.
 *
 * @param[in,out] mod Pointer to the @ref spwm_modulator_t structure.
 */
GMP_STATIC_INLINE void ctl_step_spwm_modulator(spwm_modulator_t* mod)
{
    gmp_ctl_assert(mod);
    gmp_ctl_assert(mod->iuvw);
    gmp_ctl_assert(mod->pwm_out);

    // Temp variable to handle signed calculations safely
    pwm_gt pwm_value;
    int i;

    // Modulation, SPWM
    ctl_ct_iclarke(&mod->vab0_out, &mod->vabc_out);

    // --- Calculate Raw PWM Values ---
    // Convert voltage command (-1.0 to 1.0) to duty cycle (0 to 1.0), then to raw PWM value.
    for (i = 0; i < 3; ++i)
    {
#if PWM_MODULATOR_USING_NEGATIVE_LOGIC == 1
        ctrl_gt pwm_pu = ctl_div2(ctl_add(CTL_CTRL_CONST_1, -mod->vabc_out.dat[i]));
#else  // Positive logic
        ctrl_gt pwm_pu = ctl_div2(ctl_add(CTL_CTRL_CONST_1, mod->vabc_out.dat[i]));
#endif // PWM_MODULATOR_USING_NEGATIVE_LOGIC

        // Convert voltage command (-1.0 to 1.0) to duty cycle (0 to 1.0), then to raw PWM value.
        pwm_value = pwm_mul(pwm_pu, mod->pwm_full_scale);

        //
        // NOTE: pwm_gt must be a signed int number.
        // Or dead-time compensator would get a wrong result, when low modulation ratio.
        //

        // dead-time compensation
        if (mod->flag_enable_deadband_compensator)
        {
            // ---------------------------------------------------------
            // ZONE 1: Strong Positive Current -> Apply Positive Comp
            // ---------------------------------------------------------
            if (mod->iuvw->dat[i] > mod->current_deadband + mod->current_hysteresis_band)
            {
                pwm_value += mod->pwm_deadband_comp_val;
                mod->last_current_dir[i] = 1;
            }

            // ---------------------------------------------------------
            // ZONE 2: Strong Negative Current -> Apply Negative Comp
            // ---------------------------------------------------------
            else if (mod->iuvw->dat[i] < (-mod->current_deadband - mod->current_hysteresis_band))
            {
                if (pwm_value >= mod->pwm_deadband_comp_val)
                {
                    pwm_value -= mod->pwm_deadband_comp_val;
                }
                else
                {
                    pwm_value = 0; // avoid unsigned number underflow.
                }

                mod->last_current_dir[i] = -1;
            }

            // ---------------------------------------------------------
            // ZONE 3: Inside Deadband (Parasitic Cap Zone) -> No Comp
            // ---------------------------------------------------------
            else if ((mod->iuvw->dat[i] > -mod->current_deadband) && (mod->iuvw->dat[i] < mod->current_deadband))
            {
                mod->last_current_dir[i] = 0;
            }

            // ---------------------------------------------------------
            // ZONE 4: Hysteresis Band -> Keep Last State
            // ---------------------------------------------------------
            else
            {
                // Current is in the gray area:
                // [Deadband, Deadband + Hysteresis] OR [-Deadband - Hysteresis, -Deadband]

                if (mod->last_current_dir[i] == 1)
                {
                    pwm_value += mod->pwm_deadband_comp_val;
                }
                else if (mod->last_current_dir[i] == -1)
                {
                    if (pwm_value >= mod->pwm_deadband_comp_val)
                    {
                        pwm_value -= mod->pwm_deadband_comp_val;
                    }
                    else
                    {
                        pwm_value = 0; // avoid unsigned number underflow.
                    }
                }
                else
                {
                    // last_current_dir == 0
                    // We came from the dead band zone, so we stay 0 (no comp)
                    // until we cross the outer hysteresis limit.
                }
            }
        }

        // Saturate final PWM values to ensure they are within valid range.
        pwm_value = pwm_sat(pwm_value, mod->pwm_full_scale, 0);

        // write back correct number
        mod->pwm_out[i] = pwm_value;
    }
}

//////////////////////////////////////////////////////////////////////////
// SVPWM modulator
//

/**
 * @brief Executes one step of the three-phase modulation algorithm.
 * @ingroup CTL_TP_MODULATION_API
 * @details Converts per-unit voltage commands (-1.0 to 1.0) to PWM compare values,
 * and applies dead-time compensation based on the direction of phase currents.
 * SPWM and SVPWM are using the same data structure.
 *
 * @param[in,out] mod Pointer to the @ref spwm_modulator_t structure.
 */
GMP_STATIC_INLINE void ctl_step_svpwm_modulator(spwm_modulator_t* mod)
{
    gmp_ctl_assert(mod);
    gmp_ctl_assert(mod->iuvw);
    gmp_ctl_assert(mod->pwm_out);

    // Temp variable to handle signed calculations safely
    pwm_gt pwm_value;
    int i;

    // Modulation, SVPWM
    //ctl_ct_iclarke(&mod->vab0_out, &mod->vabc_out);
    ctl_ct_svpwm(&mod->vab0_out, &mod->vabc_out);

    // --- Calculate Raw PWM Values ---
    // Convert voltage command (-1.0 to 1.0) to duty cycle (0 to 1.0), then to raw PWM value.
    for (i = 0; i < 3; ++i)
    {
#if PWM_MODULATOR_USING_NEGATIVE_LOGIC == 1
        ctrl_gt pwm_pu = ctl_div2(ctl_add(CTL_CTRL_CONST_1, -mod->vabc_out.dat[i]));
#else  // Positive logic
        ctrl_gt pwm_pu = ctl_div2(ctl_add(CTL_CTRL_CONST_1, mod->vabc_out.dat[i]));
#endif // PWM_MODULATOR_USING_NEGATIVE_LOGIC

        // Convert voltage command (-1.0 to 1.0) to duty cycle (0 to 1.0), then to raw PWM value.
        pwm_value = pwm_mul(pwm_pu, mod->pwm_full_scale);

        //
        // NOTE: pwm_gt must be a signed int number.
        // Or dead-time compensator would get a wrong result, when low modulation ratio.
        //

        // dead-time compensation
        if (mod->flag_enable_deadband_compensator)
        {
            // ---------------------------------------------------------
            // ZONE 1: Strong Positive Current -> Apply Positive Comp
            // ---------------------------------------------------------
            if (mod->iuvw->dat[i] > mod->current_deadband + mod->current_hysteresis_band)
            {
                pwm_value += mod->pwm_deadband_comp_val;
                mod->last_current_dir[i] = 1;
            }

            // ---------------------------------------------------------
            // ZONE 2: Strong Negative Current -> Apply Negative Comp
            // ---------------------------------------------------------
            else if (mod->iuvw->dat[i] < (-mod->current_deadband - mod->current_hysteresis_band))
            {
                if (pwm_value >= mod->pwm_deadband_comp_val)
                {
                    pwm_value -= mod->pwm_deadband_comp_val;
                }
                else
                {
                    pwm_value = 0; // avoid unsigned number underflow.
                }

                mod->last_current_dir[i] = -1;
            }

            // ---------------------------------------------------------
            // ZONE 3: Inside Deadband (Parasitic Cap Zone) -> No Comp
            // ---------------------------------------------------------
            else if ((mod->iuvw->dat[i] > -mod->current_deadband) && (mod->iuvw->dat[i] < mod->current_deadband))
            {
                mod->last_current_dir[i] = 0;
            }

            // ---------------------------------------------------------
            // ZONE 4: Hysteresis Band -> Keep Last State
            // ---------------------------------------------------------
            else
            {
                // Current is in the gray area:
                // [Deadband, Deadband + Hysteresis] OR [-Deadband - Hysteresis, -Deadband]

                if (mod->last_current_dir[i] == 1)
                {
                    pwm_value += mod->pwm_deadband_comp_val;
                }
                else if (mod->last_current_dir[i] == -1)
                {
                    if (pwm_value >= mod->pwm_deadband_comp_val)
                    {
                        pwm_value -= mod->pwm_deadband_comp_val;
                    }
                    else
                    {
                        pwm_value = 0; // avoid unsigned number underflow.
                    }
                }
                else
                {
                    // last_current_dir == 0
                    // We came from the dead band zone, so we stay 0 (no comp)
                    // until we cross the outer hysteresis limit.
                }
            }
        }

        // Saturate final PWM values to ensure they are within valid range.
        pwm_value = pwm_sat(pwm_value, mod->pwm_full_scale, 0);

        // write back correct number
        mod->pwm_out[i] = pwm_value;
    }
}

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_THREE_PHASE_MODULATION_H_

/**
 * @}
 */
