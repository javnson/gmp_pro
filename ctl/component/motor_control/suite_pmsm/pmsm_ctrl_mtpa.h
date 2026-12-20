/**
 * @file pmsm_ctrl_mtpa.h
 * @brief Run the MTPA PMSM field-oriented controller.
 * @details Sample at fs Hz and use the configured divider for speed updates. Electrical angles are in turns
 * (1.0 == 2*pi rad). Use the same pu bases throughout feedback, references and limits. Attach the motor, PWM
 * output and a calibrated distribution table before entering velocity mode.
 *
 */

#ifndef _FILE_PMSM_CTRL_MTPA_H_
#define _FILE_PMSM_CTRL_MTPA_H_

// Necessary support
#include <ctl/component/interface/interface_base.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/component/motor_control/interface/motor_universal_interface.h>
#include <ctl/component/motor_control/distributor/lut_fw_distributor.h>

#include <ctl/math_block/coordinate/coord_trans.h>

#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
#include <ctl/component/intrinsic/discrete/track_discrete_pid.h>
#else
#include <ctl/component/intrinsic/continuous/track_pid.h>
#endif // PMSM_CTRL_USING_DISCRETE_CTRL

#include <ctl/component/motor_control/basic/decouple.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/*---------------------------------------------------------------------------*/
/* PMSM MTPA (Maximum Torque Per Ampere) Controller                          */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup PMSM_MTPA_CONTROLLER MTPA PMSM controller
 * @brief Run current and velocity loops with a calibrated current-angle law.
 * @details Attach the motor, PWM output and a calibrated distribution table before entering velocity mode.
 * The d axis follows rotor flux. The LUT gives the angle from +d towards +q for motoring and mirrors the
 * angle for braking.
 * @{
 */

//================================================================================
// Pragma Defines
//================================================================================

#ifndef MTR_CTRL_CURRENT_MEASUREMENT_PHASES
/**
 * @brief Select three phase currents or reconstruct the third from phases A and B.
 */
#define MTR_CTRL_CURRENT_MEASUREMENT_PHASES ((3))
#endif // MTR_CTRL_CURRENT_MEASUREMENT_PHASES

#ifndef MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES
/**
 * @brief Select three voltage measurements, two balanced phase measurements, or zero for zero voltage
 * feedback.
 */
#define MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES ((0))
#endif // MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES

#ifndef MTR_CTRL_FEEDFORWARD_STRATEGY
/**
 * @brief Reserved feedforward selector. This controller adds explicit d-q feedforward only.
 */
#define MTR_CTRL_FEEDFORWARD_STRATEGY (1)
#endif // MTR_CTRL_FEEDFORWARD_STRATEGY

/**
 * @brief Interpret speed output as signed current magnitude and use a calibrated angle table.
 */
#define PMSM_CTRL_USING_CURRENT_DISTRIBUTOR

//================================================================================
// Type Defines
//================================================================================

/**
 * @brief Main structure for the PMSM MTPA Controller.
 * @details This structure holds all the state variables, interfaces, controller
 * instances, and flags required for the MTPA FOC algorithm.
 */
typedef struct _tag_pmsm_mtpa_bare_controller
{
    //--------------------------------------------------------------------------
    // Interfaces
    //--------------------------------------------------------------------------
    mtr_ift mtr_interface; /**< Borrowed current, voltage, electrical angle and mechanical speed feedback interfaces. */
    tri_pwm_ift* pwm_out; /**< Borrowed phase A, B and C duty outputs (pu). */

    //--------------------------------------------------------------------------
    // Controller Entities
    //--------------------------------------------------------------------------
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
    discrete_pid_t current_ctrl[2]; /**< Discrete PID controllers for d-q axis currents. */
    ctl_tracking_discrete_pid_t spd_ctrl; /**< Discrete tracking PID controller for speed. */
#else                                     // use continuous controller
    ctl_pid_t current_ctrl[2]; /**< Continuous PID controllers for d-q axis currents. */
    ctl_tracking_continuous_pid_t spd_ctrl; /**< Continuous tracking PID controller for speed. */
#endif

#ifdef PMSM_CTRL_USING_CURRENT_DISTRIBUTOR
    ctl_lut_fw_distributor_t* distributor; /**< Borrowed, calibrated MTPA angle table and state. */
#endif

    //--------------------------------------------------------------------------
    // Controller Intermediate Variables
    //--------------------------------------------------------------------------
    vector3_gt iab0; /**< Measured alpha, beta and zero-sequence current (pu). */
    vector3_gt idq0; /**< Rotor-frame d, q and zero-sequence current (pu). */
    vector3_gt uab0; /**< Stationary alpha, beta and zero-sequence voltage (pu). */
    vector3_gt udq0; /**< Rotor-frame d, q and zero-sequence voltage (pu). */

    //--------------------------------------------------------------------------
    // Controller Feedforward Parameters
    //--------------------------------------------------------------------------
    vector2_gt idq_ff; /**< Rotor d-q current bias or current-mode target (pu). */
    vector2_gt vdq_ff; /**< Rotor d-q voltage bias or voltage-mode target (pu). */

    //--------------------------------------------------------------------------
    // Controller Setpoints
    //--------------------------------------------------------------------------
    int32_t revolution_set; /**< Reserved whole mechanical revolutions for position mode. */
    ctrl_gt pos_set; /**< Reserved fractional mechanical turn in [0, 1). */
    ctrl_gt speed_set; /**< Mechanical speed command in pu of base speed. */
    ctrl_gt im_set; /**< Signed current magnitude requested by the speed loop (pu). */
    vector2_gt idq_set; /**< Rotor d-q current references after bias (pu). */
    vector3_gt vdq_set; /**< Rotor d-q voltage command with zero-sequence component (pu). */
    vector3_gt vab0_set; /**< Stationary voltage command passed to modulation (pu). */

    //--------------------------------------------------------------------------
    // State Flags & Counters
    //--------------------------------------------------------------------------
    fast16_gt isr_tick; /**< Count of calls to the controller step, including disabled samples. */
    fast_gt flag_enable_controller; /**< Master flag to enable or disable the entire controller. */
    fast_gt flag_enable_output; /**< Flag to enable or disable the PWM output. */
    fast_gt flag_enable_modulation; /**< Flag to enable inverse Park transform and modulation. */
    fast_gt flag_enable_current_ctrl; /**< Flag to enable the current control loop. */
    fast_gt flag_enable_velocity_ctrl; /**< Flag to enable the velocity control loop. */
    fast_gt flag_enable_position_ctrl; /**< Reserved mode flag. The position regulator is not implemented. */

} pmsm_mtpa_controller_t;

/**
 * @brief Initialization parameters for the PMSM MTPA Controller.
 */
typedef struct _tag_pmsm_mtpa_bare_controller_init
{
    parameter_gt fs; /**< Controller sampling frequency (Hz). */

    //--- Current Controller ---
    parameter_gt current_d_pid_gain; /**< Direct current gain in pu voltage per pu current. */
    parameter_gt current_q_pid_gain; /**< Quadrature current gain in pu voltage per pu current. */
    parameter_gt current_d_Ti; /**< Integral time constant (Ti) for the d-axis current controller in seconds. */
    parameter_gt current_q_Ti; /**< Integral time constant (Ti) for the q-axis current controller in seconds. */
    parameter_gt current_d_Td; /**< Derivative time constant (Td) for the d-axis current controller in seconds. */
    parameter_gt current_q_Td; /**< Derivative time constant (Td) for the q-axis current controller in seconds. */
    parameter_gt voltage_limit_max; /**< Upper d-q current regulator output limit (pu voltage). */
    parameter_gt voltage_limit_min; /**< Lower d-q current regulator output limit (pu voltage). */

    //--- Speed Controller ---
    parameter_gt spd_pid_gain; /**< Speed gain in pu current per pu speed. */
    parameter_gt spd_Ti; /**< Integral time constant (Ti) for the speed controller in seconds. */
    parameter_gt spd_Td; /**< Derivative time constant (Td) for the speed controller in seconds. */
    parameter_gt current_limit_max; /**< Maximum signed speed-loop current request (pu). */
    parameter_gt current_limit_min; /**< Minimum signed speed-loop current request (pu). */
    parameter_gt acc_limit_max; /**< Maximum acceleration limit (p.u./s). */
    parameter_gt acc_limit_min; /**< Minimum deceleration limit (p.u./s). */
    uint32_t spd_ctrl_div; /**< Number of current samples per speed update, at least one. */

} pmsm_mtpa_controller_init_t;

//================================================================================
// Function Prototypes
//================================================================================

/**
 * @brief Initialize current and speed control for one MTPA PMSM drive.
 * @details The two current axes have independent gains. The distributor is detached on initialization.
 * Reattach the borrowed table before enabling velocity control.
 * @param[out] ctrl Storage for the controller and its local loop states.
 * @param[in] init Sampling rate in Hz, positive speed divider, time constants in seconds and pu limits.
 * @post The controller starts disabled in stationary voltage mode.
 */
void ctl_init_pmsm_mtpa_bare_controller(pmsm_mtpa_controller_t* ctrl, pmsm_mtpa_controller_init_t* init);

/**
 * @brief Bind a three-phase duty command destination before the first ISR.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @param[in,out] pwm_out Borrowed buffer for phase A, B and C duties in pu. Keep it alive during all steps.
 * @post The controller stores a pointer and writes duty commands on subsequent calls.
 */
void ctl_attach_pmsm_mtpa_bare_output(pmsm_mtpa_controller_t* ctrl, tri_pwm_ift* pwm_out);

#if defined(PMSM_CTRL_USING_CURRENT_DISTRIBUTOR)
/**
 * @brief Bind a calibrated MTPA current-angle table after controller initialization.
 * @details Use at least two pairs of absolute current in pu and angle in electrical turns. For a fixed angle,
 * use equal angles at both endpoints. A missing table inhibits velocity output. The optional weakening PI
 * uses the preceding d-q voltage request.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @param[in,out] distributor Borrowed LUT distributor and PI state. Keep its table alive for every velocity
 *     step.
 * @post The speed loop writes the distributor state on each enabled step.
 */
void ctl_attach_idq_distributor(pmsm_mtpa_controller_t* ctrl, ctl_lut_fw_distributor_t* distributor);
#endif

/**
 * @brief Clear the current and speed loop histories between runs.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post Gains, attached interfaces and LUT calibration remain in place.
 */
GMP_STATIC_INLINE void ctl_clear_pmsm_mtpa_ctrl(pmsm_mtpa_controller_t* ctrl)
{
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
    ctl_clear_discrete_pid(&ctrl->current_ctrl[phase_d]);
    ctl_clear_discrete_pid(&ctrl->current_ctrl[phase_q]);
    ctl_clear_tracking_pid(&ctrl->spd_ctrl);
#else  // continuous controller
    ctl_clear_pid(&ctrl->current_ctrl[phase_d]);
    ctl_clear_pid(&ctrl->current_ctrl[phase_q]);
    ctl_clear_tracking_continuous_pid(&ctrl->spd_ctrl);
#endif // PMSM_CTRL_USING_DISCRETE_CTRL
}

/**
 * @brief Run one field-oriented control sample at the configured current-loop rate.
 * @details Supply a valid PWM buffer even when disabled. Update ADC and rotor feedback before stepping. In
 * velocity mode the table converts each held speed-loop output to d and q current.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post The attached PWM buffer receives three duties. The disabled controller writes zero, while
 * disabling only its output writes half duty.
 */
GMP_STATIC_INLINE void ctl_step_pmsm_mtpa_ctrl(pmsm_mtpa_controller_t* ctrl)
{
    ctl_vector2_t phasor;
    ctrl_gt etheta;
    ctrl_gt vq_limit = CTL_CTRL_CONST_1;

    ctrl->isr_tick += 1;

    if (ctrl->flag_enable_controller &&
        (!ctrl->flag_enable_velocity_ctrl ||
         (ctrl->distributor && ctrl->distributor->im_lut.table && ctrl->distributor->im_lut.size >= 2)))
    {
        // Clark Transformation
#if MTR_CTRL_CURRENT_MEASUREMENT_PHASES == 3
        ctl_ct_clarke(&ctrl->mtr_interface.iabc->value, &ctrl->iab0);
#elif MTR_CTRL_CURRENT_MEASUREMENT_PHASES == 2
        {
            const ctl_vector3_t* abc = &ctrl->mtr_interface.iabc->value;
            const ctl_vector2_t measured = {{abc->dat[phase_A], abc->dat[phase_B]}};
            ctl_vector2_t result;
            ctl_ct_clarke_2ph(&measured, &result);
            ctrl->iab0.dat[phase_alpha] = result.dat[phase_alpha];
            ctrl->iab0.dat[phase_beta] = result.dat[phase_beta];
            ctrl->iab0.dat[phase_0] = CTL_CTRL_CONST_ZERO;
        }
#else
#error("Wrong parameter for macro MTR_CTRL_CURRENT_MEASUREMENT_PHASES")
#endif

#if MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES == 3
        ctl_ct_clarke(&ctrl->mtr_interface.uabc->value, &ctrl->uab0);
#elif MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES == 2
        {
            const ctl_vector3_t* abc = &ctrl->mtr_interface.uabc->value;
            const ctl_vector2_t measured = {{abc->dat[phase_A], abc->dat[phase_B]}};
            ctl_vector2_t result;
            ctl_ct_clarke_2ph(&measured, &result);
            ctrl->uab0.dat[phase_alpha] = result.dat[phase_alpha];
            ctrl->uab0.dat[phase_beta] = result.dat[phase_beta];
            ctrl->uab0.dat[phase_0] = CTL_CTRL_CONST_ZERO;
        }
#elif MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES == 0
        ctl_vector3_clear(&ctrl->uab0);
#else
#error("Wrong parameter for macro MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES")
#endif

        // Park Transformation
        etheta = ctl_get_mtr_elec_theta(&ctrl->mtr_interface);
        ctl_set_phasor_via_angle(etheta, &phasor);
        ctl_ct_park(&ctrl->iab0, &phasor, &ctrl->idq0);

#if MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES != 0
        ctl_ct_park(&ctrl->uab0, &phasor, &ctrl->udq0);
#else
        ctl_vector3_clear(&ctrl->udq0);
#endif

        // Position Controller
        if (ctrl->flag_enable_position_ctrl)
        {
            // Position control logic is not yet implemented.
        }

        // Velocity Controller
        if (ctrl->flag_enable_velocity_ctrl)
        {
#if defined(PMSM_CTRL_USING_CURRENT_DISTRIBUTOR)
            // With MTPA, speed controller outputs total current magnitude
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
            ctrl->im_set =
                ctl_step_tracking_pid(&ctrl->spd_ctrl, ctrl->speed_set, ctl_get_mtr_velocity(&ctrl->mtr_interface));
#else // using continuous controller
            ctrl->im_set = ctl_step_tracking_continuous_pid(&ctrl->spd_ctrl, ctrl->speed_set,
                                                            ctl_get_mtr_velocity(&ctrl->mtr_interface));
#endif
            // The optional FW loop uses the voltage requested at the preceding tick.
            ctl_step_lut_fw_distributor(ctrl->distributor, ctrl->im_set, ctrl->vdq_set.dat[phase_d],
                                        ctrl->vdq_set.dat[phase_q]);
            ctl_vector2_add(&ctrl->idq_set, ctl_get_lut_fw_distributor_idq_ref(ctrl->distributor), &ctrl->idq_ff);
#else
            // Without MTPA, speed controller outputs only iq
            ctrl->idq_set.dat[phase_d] = ctrl->idq_ff.dat[phase_d];
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
            ctrl->idq_set.dat[phase_q] = ctl_step_tracking_pid(&ctrl->spd_ctrl, ctrl->speed_set,
                                                                     ctl_get_mtr_velocity(&ctrl->mtr_interface)) +
                                         ctrl->idq_ff.dat[phase_q];
#else  // using continuous controller
            ctrl->idq_set.dat[phase_q] = ctl_step_tracking_continuous_pid(&ctrl->spd_ctrl, ctrl->speed_set,
                                                                          ctl_get_mtr_velocity(&ctrl->mtr_interface)) +
                                         ctrl->idq_ff.dat[phase_q];
#endif // PMSM_CTRL_USING_DISCRETE_CTRL
#endif // PMSM_CTRL_USING_CURRENT_DISTRIBUTOR

#if MTR_CTRL_FEEDFORWARD_STRATEGY == 1
            // Decoupling logic is commented out.
            // ctl_mtr_pmsm_decouple(&ctrl->vdq_set, &ctrl->idq_set, ctrl->Ld, ctrl->Lq,
            //                       ctl_get_mtr_velocity(ctrl->mtr_interface), ctrl->psi_e);
#endif
        }
        else
        {
            ctrl->idq_set.dat[phase_d] = ctrl->idq_ff.dat[phase_d];
            ctrl->idq_set.dat[phase_q] = ctrl->idq_ff.dat[phase_q];
        }

        // Current Controller
        if (ctrl->flag_enable_current_ctrl)
        {
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
            ctrl->vdq_set.dat[phase_d] = ctl_step_discrete_pid(&ctrl->current_ctrl[phase_d],
                                                               ctrl->idq_set.dat[phase_d] - ctrl->idq0.dat[phase_d]) +
                                         ctrl->vdq_ff.dat[phase_d];
            ctrl->vdq_set.dat[phase_q] = ctl_step_discrete_pid(&ctrl->current_ctrl[phase_q],
                                                               ctrl->idq_set.dat[phase_q] - ctrl->idq0.dat[phase_q]) +
                                         ctrl->vdq_ff.dat[phase_q];
#else //  using continuous controller
            ctrl->vdq_set.dat[phase_d] =
                ctl_step_pid_ser(&ctrl->current_ctrl[phase_d], ctrl->idq_set.dat[phase_d] - ctrl->idq0.dat[phase_d]) +
                ctrl->vdq_ff.dat[phase_d];

            vq_limit = ctl_sqrt(CTL_CTRL_CONST_1 - ctl_mul(ctrl->vdq_set.dat[phase_d], ctrl->vdq_set.dat[phase_d]));
            ctl_set_pid_limit(&ctrl->current_ctrl[phase_q], vq_limit, -vq_limit);

            ctrl->vdq_set.dat[phase_q] =
                ctl_step_pid_ser(&ctrl->current_ctrl[phase_q], ctrl->idq_set.dat[phase_q] - ctrl->idq0.dat[phase_q]) +
                ctrl->vdq_ff.dat[phase_q];
#endif
            ctrl->vdq_set.dat[phase_0] = 0;
        }
        else
        {
            ctrl->vdq_set.dat[phase_d] = ctrl->vdq_ff.dat[phase_d];
            ctrl->vdq_set.dat[phase_q] = ctrl->vdq_ff.dat[phase_q];
            ctrl->vdq_set.dat[phase_0] = 0;
        }

        // Inverse Park Transformation & Modulation
        if (ctrl->flag_enable_modulation)
        {
            ctl_ct_ipark(&ctrl->vdq_set, &phasor, &ctrl->vab0_set);
        }

        // SVPWM Output Stage
        if (ctrl->flag_enable_output)
        {
            ctl_ct_svpwm_calc(&ctrl->vab0_set, &ctrl->pwm_out->value);
        }
        else
        {
            ctrl->pwm_out->value.dat[phase_A] = CTL_CTRL_CONST_1_OVER_2;
            ctrl->pwm_out->value.dat[phase_B] = CTL_CTRL_CONST_1_OVER_2;
            ctrl->pwm_out->value.dat[phase_C] = CTL_CTRL_CONST_1_OVER_2;
        }
    }
    else // Controller is disabled
    {
        ctrl->pwm_out->value.dat[phase_A] = 0;
        ctrl->pwm_out->value.dat[phase_B] = 0;
        ctrl->pwm_out->value.dat[phase_C] = 0;
        ctl_clear_pmsm_mtpa_ctrl(ctrl);
    }
}

//--------------------------------------------------------------------------
// Enable / Disable and Mode Setting Functions
// (These functions are identical in structure to the HFI controller)
//--------------------------------------------------------------------------

/**
 * @brief Allow the next ISR to execute the selected control loops.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post Bind the required feedback and output interfaces before stepping.
 */
GMP_STATIC_INLINE void ctl_enable_pmsm_mtpa_ctrl(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_controller = 1;
}

/**
 * @brief Request disabled operation at the next sample.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post The next step clears the loop states. Physical bridge shutdown belongs to the application.
 */
GMP_STATIC_INLINE void ctl_disable_pmsm_mtpa_ctrl(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_controller = 0;
}

/**
 * @brief Allow calculated duty commands to reach the bound PWM buffer.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_enable_pmsm_mtpa_ctrl_output(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
}

/**
 * @brief Request equal half-duty commands while keeping the loops active.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_disable_pmsm_mtpa_ctrl_output(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_output = 0;
}

/**
 * @brief Select direct stationary-frame voltage modulation without the current loop.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_pmsm_mtpa_ctrl_valphabeta_mode(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 0;
    ctrl->flag_enable_current_ctrl = 0;
    ctrl->flag_enable_velocity_ctrl = 0;
    ctrl->flag_enable_position_ctrl = 0;
}

/**
 * @brief Set the direct stationary voltage vector and clear zero sequence.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @param[in] valpha Stationary alpha voltage in pu.
 * @param[in] vbeta Stationary beta voltage in pu.
 * @post Stationary voltage mode uses this pair on the next sample.
 */
GMP_STATIC_INLINE void ctl_set_pmsm_mtpa_ctrl_valphabeta(pmsm_mtpa_controller_t* ctrl, ctrl_gt valpha, ctrl_gt vbeta)
{
    ctrl->vab0_set.dat[phase_A] = valpha;
    ctrl->vab0_set.dat[phase_B] = vbeta;
    ctrl->vab0_set.dat[phase_0] = 0;
}

/**
 * @brief Select open-loop rotor voltage control with inverse Park transformation.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_pmsm_mtpa_ctrl_voltage_mode(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 1;
    ctrl->flag_enable_current_ctrl = 0;
    ctrl->flag_enable_velocity_ctrl = 0;
    ctrl->flag_enable_position_ctrl = 0;
}

/**
 * @brief Store the rotor d-q voltage request or additive feedforward.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @param[in] vd Direct-axis voltage in pu.
 * @param[in] vq Quadrature-axis voltage in pu.
 * @post Values persist until replaced or reinitialized.
 */
GMP_STATIC_INLINE void ctl_set_pmsm_mtpa_ctrl_vdq_ff(pmsm_mtpa_controller_t* ctrl, ctrl_gt vd, ctrl_gt vq)
{
    ctrl->vdq_ff.dat[phase_d] = vd;
    ctrl->vdq_ff.dat[phase_q] = vq;
}

/**
 * @brief Close the d-q current loops using the stored current targets.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_pmsm_mtpa_ctrl_current_mode(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 1;
    ctrl->flag_enable_current_ctrl = 1;
    ctrl->flag_enable_velocity_ctrl = 0;
    ctrl->flag_enable_position_ctrl = 0;
}

/**
 * @brief Update rotor current targets or the bias added in velocity mode.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @param[in] id Flux-axis current in pu.
 * @param[in] iq Torque-axis current in pu.
 * @post The next control step reads the new pair.
 */
GMP_STATIC_INLINE void ctl_set_pmsm_mtpa_ctrl_idq_ff(pmsm_mtpa_controller_t* ctrl, ctrl_gt id, ctrl_gt iq)
{
    ctrl->idq_ff.dat[phase_d] = id;
    ctrl->idq_ff.dat[phase_q] = iq;
}

/**
 * @brief Close the speed loop around the current regulators.
 * @details Attach the motor, PWM output and a calibrated distribution table before entering velocity mode.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_pmsm_mtpa_ctrl_velocity_mode(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 1;
    ctrl->flag_enable_current_ctrl = 1;
    ctrl->flag_enable_velocity_ctrl = 1;
    ctrl->flag_enable_position_ctrl = 0;
}

/**
 * @brief Set a signed mechanical speed request.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @param[in] spd Mechanical speed in pu of the configured speed base.
 * @post The speed trajectory updates at the divided sample rate.
 */
GMP_STATIC_INLINE void ctl_set_pmsm_mtpa_ctrl_speed(pmsm_mtpa_controller_t* ctrl, ctrl_gt spd)
{
    ctrl->speed_set = spd;
}

/**
 * @brief Set the reserved position flag and enable velocity and current control.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @post Position feedback does not drive speed in this implementation.
 */
GMP_STATIC_INLINE void ctl_pmsm_mtpa_ctrl_position_mode(pmsm_mtpa_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 1;
    ctrl->flag_enable_current_ctrl = 1;
    ctrl->flag_enable_velocity_ctrl = 1;
    ctrl->flag_enable_position_ctrl = 1;
}

/**
 * @brief Store the reserved multi-turn mechanical target.
 * @param[in,out] ctrl Initialized MTPA PMSM instance.
 * @param[in] revolution Signed whole mechanical revolutions.
 * @param[in] pos Fraction of one mechanical turn in [0, 1).
 * @post No position regulator consumes this target yet.
 */
GMP_STATIC_INLINE void ctl_set_pmsm_mtpa_ctrl_position(pmsm_mtpa_controller_t* ctrl, int32_t revolution, ctrl_gt pos)
{
    ctrl->revolution_set = revolution;
    ctrl->pos_set = pos;
}

/** @} */ // end of PMSM_MTPA_CONTROLLER group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_PMSM_CTRL_MTPA_H_
