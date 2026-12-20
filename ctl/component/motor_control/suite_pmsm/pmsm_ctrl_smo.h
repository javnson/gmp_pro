/**
 * @file pmsm_ctrl_smo.h
 * @brief Run the sensorless PMSM field-oriented controller.
 * @details Sample at fs Hz and use the configured divider for speed updates. Electrical angles are in turns
 * (1.0 == 2*pi rad). Use the same pu bases throughout feedback, references and limits. Enable the ESMO during
 * open-loop ramp operation. Validate its estimate before requesting the one-way transfer.
 *
 */

#ifndef _FILE_PMSM_CTRL_SMO_H_
#define _FILE_PMSM_CTRL_SMO_H_

// Necessary support
#include <ctl/component/interface/interface_base.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/component/motor_control/interface/motor_universal_interface.h>
#include <ctl/component/motor_control/basic/vf_generator.h>
#include <ctl/component/motor_control/observer/pmsm_esmo.h>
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
/* PMSM SMO (Sliding Mode Observer) Sensorless Controller                    */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup PMSM_SMO_CONTROLLER sensorless PMSM controller
 * @brief Run current and velocity loops with estimated position.
 * @details Enable the ESMO during open-loop ramp operation. Validate its estimate before requesting the
 * one-way transfer. The application decides when the rotor speed is sufficient for reliable back-EMF
 * tracking.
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
 * @brief Select three voltage measurements, two balanced phase measurements, or zero for the previous voltage
 * command.
 */
#define MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES ((3))
#endif // MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES

#ifndef MTR_CTRL_FEEDFORWARD_STRATEGY
/**
 * @brief Reserved feedforward selector. This controller adds explicit d-q feedforward only.
 */
#define MTR_CTRL_FEEDFORWARD_STRATEGY (1)
#endif // MTR_CTRL_FEEDFORWARD_STRATEGY

//================================================================================
// Type Defines
//================================================================================

/**
 * @brief Main structure for the PMSM SMO Sensorless Controller.
 */
typedef struct _tag_pmsm_smo_bare_controller
{
    //--------------------------------------------------------------------------
    // Interfaces
    //--------------------------------------------------------------------------
    mtr_ift mtr_interface; /**< Borrowed current, voltage, electrical angle and mechanical speed feedback interfaces. */
    tri_pwm_ift* pwm_out; /**< Borrowed phase A, B and C duty outputs (pu). */

    //--------------------------------------------------------------------------
    // Controller & Observer Entities
    //--------------------------------------------------------------------------
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
    discrete_pid_t current_ctrl[2]; /**< Discrete PID controllers for d-q axis currents. */
    ctl_tracking_discrete_pid_t spd_ctrl; /**< Discrete tracking PID controller for speed. */
#else                                     // use continuous controller
    ctl_pid_t current_ctrl[2]; /**< Continuous PID controllers for d-q axis currents. */
    ctl_tracking_continuous_pid_t spd_ctrl; /**< Continuous tracking PID controller for speed. */
#endif
    ctl_pmsm_esmo_t smo; /**< Extended sliding mode observer. */
    ctl_slope_f_controller ramp_gen; /**< Open-loop V/f ramp generator for startup. */
    ctrl_gt ramp_freq_spd_set_sf; /**< Convert electrical turns per tick to mechanical speed in pu. */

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
    ctrl_gt speed_set; /**< Mechanical speed command in pu of base speed. */
    vector2_gt idq_set; /**< Rotor d-q current references after bias (pu). */
    vector3_gt vdq_set; /**< Rotor d-q voltage command with zero-sequence component (pu). */
    vector3_gt vab0_set; /**< Stationary voltage command passed to modulation (pu). */

    //--------------------------------------------------------------------------
    // State Flags & Counters
    //--------------------------------------------------------------------------
    fast_gt flag_enable_controller; /**< Master flag to enable or disable the entire controller. */
    fast_gt flag_enable_output; /**< Flag to enable or disable the PWM output. */
    fast_gt flag_enable_modulation; /**< Flag to enable inverse Park transform and modulation. */
    fast_gt flag_enable_current_ctrl; /**< Flag to enable the current control loop. */
    fast_gt flag_enable_velocity_ctrl; /**< Flag to enable the velocity control loop. */
    fast_gt flag_enable_smo; /**< Flag to enable the SMO calculations. */
    fast_gt flag_switch_cplt; /**< Flag indicating the switch from open-loop to SMO is complete. */

} pmsm_smo_controller_t;

/**
 * @brief Initialization parameters for the PMSM SMO Controller.
 */
typedef struct _tag_pmsm_smo_bare_controller_init
{
    parameter_gt fs; /**< Controller sampling frequency (Hz). */

    //--- Current Controller ---
    parameter_gt current_pid_gain; /**< Both current-loop gains in pu voltage per pu current. */
    parameter_gt current_Ti; /**< Integral time constant (Ti) for the current controllers in seconds. */
    parameter_gt current_Td; /**< Derivative time constant (Td) for the current controllers in seconds. */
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

    //--- SMO Observer ---
    parameter_gt Rs; /**< Motor Stator Resistance (Ohm). */
    parameter_gt Ld; /**< Motor d-axis Inductance (H). */
    parameter_gt Lq; /**< Motor q-axis Inductance (H). */
    uint16_t pole_pairs; /**< Number of motor pole pairs. */
    parameter_gt u_base; /**< Base voltage for per-unit conversion (V). */
    parameter_gt i_base; /**< Base current for per-unit conversion (A). */
    parameter_gt speed_base_rpm; /**< Mechanical speed base in revolutions per minute. */
    parameter_gt smo_fc_e; /**< Back-EMF filter cutoff in Hz, positive and below Nyquist. */
    // The ESMO derives the sliding gain from flux and tunes its ATO from bandwidth.
    // The retired SMO's direct PLL gains and speed LPF have no equivalent mapping.
    parameter_gt flux_linkage; /**< Permanent magnet flux linkage (Wb). */
    parameter_gt ato_bw_hz; /**< Observer tracking bandwidth (Hz). */
    parameter_gt fault_time_ms; /**< Divergence detection interval (ms). */
    parameter_gt current_err_limit_pu; /**< Observer current-error threshold (pu). */
    parameter_gt z_margin_pu; /**< Sliding-mode saturation margin (pu). */

    //--- Ramp Generator ---
    parameter_gt ramp_target_freq; /**< Final open-loop electrical frequency (Hz). */
    parameter_gt ramp_target_freq_slope; /**< Open-loop electrical frequency slew rate (Hz/s). */

} pmsm_smo_controller_init_t;

//================================================================================
// Function Prototypes
//================================================================================

/**
 * @brief Initialize current and speed control for one sensorless PMSM drive.
 * @details The ESMO computes the sliding gain from flux linkage. Supply flux linkage in Wb, ATO bandwidth in
 * Hz and the boundary and health thresholds explicitly. The retired direct PLL gains have no equivalent
 * mapping.
 * @param[out] ctrl Storage for the controller and its local loop states.
 * @param[in] init Sampling rate in Hz, positive speed divider, time constants in seconds and pu limits.
 * @post The controller starts disabled in stationary voltage mode.
 */
void ctl_init_pmsm_smo_bare_controller(pmsm_smo_controller_t* ctrl, pmsm_smo_controller_init_t* init);

/**
 * @brief Bind a three-phase duty command destination before the first ISR.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @param[in,out] pwm_out Borrowed buffer for phase A, B and C duties in pu. Keep it alive during all steps.
 * @post The controller stores a pointer and writes duty commands on subsequent calls.
 */
void ctl_attach_pmsm_smo_bare_output(pmsm_smo_controller_t* ctrl, tri_pwm_ift* pwm_out);

/**
 * @brief Clear the current and speed loop histories between runs.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post Position feedback returns to the ramp and the estimator lock indication clears.
 */
GMP_STATIC_INLINE void ctl_clear_pmsm_smo_ctrl(pmsm_smo_controller_t* ctrl)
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

    // Reset to open-loop V/f control for startup
    ctl_attach_mtr_position(&ctrl->mtr_interface, &ctrl->ramp_gen.enc);
    ctl_clear_slope_f(&ctrl->ramp_gen);
    ctl_clear_pmsm_esmo(&ctrl->smo);

    ctrl->flag_switch_cplt = 0;
}

/**
 * @brief Run one field-oriented control sample at the configured current-loop rate.
 * @details Update all attached ADC inputs first. The ESMO advances from the previous stationary voltage and
 * current before the present Clarke transform. The speed divider affects only the tracking PID.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post The attached PWM buffer receives three duties. A disabled controller writes zero duties
 * and clears histories.
 */
GMP_STATIC_INLINE void ctl_step_pmsm_smo_ctrl(pmsm_smo_controller_t* ctrl)
{
    ctl_vector2_t phasor;
    ctrl_gt etheta;

    if (!ctrl->flag_enable_controller)
    {
        // When disabled, ensure PWM is off and states are cleared.
        if (ctrl->pwm_out)
        {
            ctrl->pwm_out->value.dat[phase_A] = 0;
            ctrl->pwm_out->value.dat[phase_B] = 0;
            ctrl->pwm_out->value.dat[phase_C] = 0;
        }
        ctl_clear_pmsm_smo_ctrl(ctrl);
        return;
    }

    // --- State Estimation & Startup ---
    // The ramp runs throughout startup. ESMO steps only once enabled.
    // The active angle source is managed by ctl_attach_mtr_position.
    ctl_step_slope_f(&ctrl->ramp_gen); // Open-loop ramp for startup
    ctl_step_pmsm_esmo(&ctrl->smo, ctrl->vab0_set.dat[phase_alpha], ctrl->vab0_set.dat[phase_beta],
                       ctrl->iab0.dat[phase_alpha], ctrl->iab0.dat[phase_beta]);

    // --- FOC Transformations ---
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
    // If no voltage measurement, use the setpoint voltage for the observer
    ctrl->uab0.dat[phase_alpha] = ctrl->vab0_set.dat[phase_alpha];
    ctrl->uab0.dat[phase_beta] = ctrl->vab0_set.dat[phase_beta];
    ctrl->uab0.dat[phase_0] = ctrl->vab0_set.dat[phase_0];
#else
#error("Wrong parameter for macro MTR_CTRL_VOLTAGE_MEASUREMENT_PHASES")
#endif

    // Park Transformation
    etheta = ctl_get_mtr_elec_theta(&ctrl->mtr_interface);
    ctl_set_phasor_via_angle(etheta, &phasor);
    ctl_ct_park(&ctrl->iab0, &phasor, &ctrl->idq0);
    ctl_ct_park(&ctrl->uab0, &phasor, &ctrl->udq0);

    // --- Control Loops ---
    // Velocity Controller
    if (ctrl->flag_enable_velocity_ctrl)
    {
        ctrl->idq_set.dat[phase_d] = ctrl->idq_ff.dat[phase_d];
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
        ctrl->idq_set.dat[phase_q] =
            ctl_step_tracking_pid(&ctrl->spd_ctrl, ctrl->speed_set, ctl_get_mtr_velocity(&ctrl->mtr_interface)) +
            ctrl->idq_ff.dat[phase_q];
#else // using continuous controller
        ctrl->idq_set.dat[phase_q] = ctl_step_tracking_continuous_pid(&ctrl->spd_ctrl, ctrl->speed_set,
                                                                      ctl_get_mtr_velocity(&ctrl->mtr_interface)) +
                                     ctrl->idq_ff.dat[phase_q];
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
        ctrl->vdq_set.dat[phase_d] =
            ctl_step_discrete_pid(&ctrl->current_ctrl[phase_d], ctrl->idq_set.dat[phase_d] - ctrl->idq0.dat[phase_d]) +
            ctrl->vdq_ff.dat[phase_d];
        ctrl->vdq_set.dat[phase_q] =
            ctl_step_discrete_pid(&ctrl->current_ctrl[phase_q], ctrl->idq_set.dat[phase_q] - ctrl->idq0.dat[phase_q]) +
            ctrl->vdq_ff.dat[phase_q];
#else //  using continuous controller
        ctrl->vdq_set.dat[phase_d] =
            ctl_step_pid_ser(&ctrl->current_ctrl[phase_d], ctrl->idq_set.dat[phase_d] - ctrl->idq0.dat[phase_d]) +
            ctrl->vdq_ff.dat[phase_d];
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

    // --- Output Stage ---
    // Inverse Park Transformation
    if (ctrl->flag_enable_modulation)
    {
        ctl_ct_ipark(&ctrl->vdq_set, &phasor, &ctrl->vab0_set);
    }

    // SVPWM
    if (ctrl->flag_enable_output && ctrl->pwm_out)
    {
        ctl_ct_svpwm_calc(&ctrl->vab0_set, &ctrl->pwm_out->value);
    }
    else if (ctrl->pwm_out)
    {
        ctrl->pwm_out->value.dat[phase_A] = 0;
        ctrl->pwm_out->value.dat[phase_B] = 0;
        ctrl->pwm_out->value.dat[phase_C] = 0;
    }
}

//--------------------------------------------------------------------------
// Enable / Disable and Mode Setting Functions
//--------------------------------------------------------------------------

/**
 * @brief Allow the next ISR to execute the selected control loops.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post Bind the required feedback and output interfaces before stepping.
 */
GMP_STATIC_INLINE void ctl_enable_pmsm_smo_ctrl(pmsm_smo_controller_t* ctrl)
{
    ctrl->flag_enable_controller = 1;
}

/**
 * @brief Request disabled operation at the next sample.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post The next step clears the loop states. Physical bridge shutdown belongs to the application.
 */
GMP_STATIC_INLINE void ctl_disable_pmsm_smo_ctrl(pmsm_smo_controller_t* ctrl)
{
    ctrl->flag_enable_controller = 0;
}

/**
 * @brief Enable the ESMO during ramp operation.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post Angle feedback remains on the existing source until an explicit switch.
 */
GMP_STATIC_INLINE void ctl_enable_pmsm_smo(pmsm_smo_controller_t* ctrl)
{
    ctl_enable_pmsm_esmo(&ctrl->smo);
    ctrl->flag_enable_smo = 1;
}

/**
 * @brief Select direct stationary-frame voltage modulation without the current loop.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_pmsm_smo_ctrl_valphabeta_mode(pmsm_smo_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 0;
    ctrl->flag_enable_current_ctrl = 0;
    ctrl->flag_enable_velocity_ctrl = 0;
}

/**
 * @brief Select open-loop rotor voltage control with inverse Park transformation.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_pmsm_smo_ctrl_voltage_mode(pmsm_smo_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 1;
    ctrl->flag_enable_current_ctrl = 0;
    ctrl->flag_enable_velocity_ctrl = 0;
}

/**
 * @brief Store the rotor d-q voltage request or additive feedforward.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @param[in] vd Direct-axis voltage in pu.
 * @param[in] vq Quadrature-axis voltage in pu.
 * @post Values persist until replaced or reinitialized.
 */
GMP_STATIC_INLINE void ctl_set_pmsm_smo_ctrl_vdq_ff(pmsm_smo_controller_t* ctrl, ctrl_gt vd, ctrl_gt vq)
{
    ctrl->vdq_ff.dat[phase_d] = vd;
    ctrl->vdq_ff.dat[phase_q] = vq;
}

/**
 * @brief Close the d-q current loops using the stored current targets.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_pmsm_smo_ctrl_current_mode(pmsm_smo_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 1;
    ctrl->flag_enable_current_ctrl = 1;
    ctrl->flag_enable_velocity_ctrl = 0;
}

/**
 * @brief Update rotor current targets or the bias added in velocity mode.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @param[in] id Flux-axis current in pu.
 * @param[in] iq Torque-axis current in pu.
 * @post The next control step reads the new pair.
 */
GMP_STATIC_INLINE void ctl_set_pmsm_smo_ctrl_idq_ff(pmsm_smo_controller_t* ctrl, ctrl_gt id, ctrl_gt iq)
{
    ctrl->idq_ff.dat[phase_d] = id;
    ctrl->idq_ff.dat[phase_q] = iq;
}

/**
 * @brief Close the speed loop around the current regulators.
 * @details Enable the ESMO during open-loop ramp operation. Validate its estimate before requesting the
 * one-way transfer.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post The mode takes effect on the next enabled sample.
 */
GMP_STATIC_INLINE void ctl_pmsm_smo_ctrl_velocity_mode(pmsm_smo_controller_t* ctrl)
{
    ctrl->flag_enable_output = 1;
    ctrl->flag_enable_modulation = 1;
    ctrl->flag_enable_current_ctrl = 1;
    ctrl->flag_enable_velocity_ctrl = 1;
}

/**
 * @brief Set a signed mechanical speed request.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @param[in] spd Mechanical speed in pu of the configured speed base.
 * @post The speed trajectory updates at the divided sample rate.
 */
GMP_STATIC_INLINE void ctl_set_pmsm_smo_ctrl_speed(pmsm_smo_controller_t* ctrl, ctrl_gt spd)
{
    ctrl->speed_set = spd;
}

//--------------------------------------------------------------------------
// SMO Related Functions
//--------------------------------------------------------------------------

/**
 * @brief Transfer angle feedback to the ESMO and preload the speed and current loops.
 * @details Call only after confirming sufficient speed and a trustworthy estimate. This function checks
 * enable and transfer flags only. It projects stationary current and voltage into the new rotor frame and
 * initializes the speed reference from the ramp target.
 * @param[in,out] ctrl Initialized sensorless PMSM instance.
 * @post A successful switch sets flag_switch_cplt. Repeated requests are ignored until reset.
 */
GMP_STATIC_INLINE void ctl_switch_pmsm_smo_ctrl_using_smo(pmsm_smo_controller_t* ctrl)
{
    if ((ctrl->flag_enable_smo) && (!ctrl->flag_switch_cplt))
    {
        ctl_vector2_t phasor;
        vector3_gt udq0_at_switch;
        vector3_gt idq0_at_switch;

        // 1. Switch angle source from ramp generator to SMO observer
        ctl_attach_mtr_position(&ctrl->mtr_interface, &ctrl->smo.pos_out);

        // 2. Set the controller to closed-loop velocity mode
        ctl_pmsm_smo_ctrl_velocity_mode(ctrl);
        ctl_set_pmsm_smo_ctrl_speed(ctrl, ctl_mul(ctrl->ramp_gen.target_frequency, ctrl->ramp_freq_spd_set_sf));

        // 3. Calculate current system state for bumpless transfer
        ctl_set_phasor_via_angle(ctrl->smo.pos_out.elec_position, &phasor);
        ctl_ct_park(&ctrl->vab0_set, &phasor, &udq0_at_switch);
        ctl_ct_park(&ctrl->iab0, &phasor, &idq0_at_switch);

        // 4. Clear any feedforward from the startup phase
        ctrl->idq_ff.dat[phase_q] = 0;
        ctrl->idq_ff.dat[phase_d] = 0;

        // 5. Initialize PID controller internal states for bumpless transfer
#ifdef PMSM_CTRL_USING_DISCRETE_CTRL
        // Pre-load the output of the PID controllers from the last cycle
        ctrl->spd_ctrl.pid.output_1 = idq0_at_switch.dat[phase_q];
        ctrl->current_ctrl[phase_d].output_1 = udq0_at_switch.dat[phase_d];
        ctrl->current_ctrl[phase_q].output_1 = udq0_at_switch.dat[phase_q];
#else // using continuous controller
        // Tracking PID uses series anti-windup. Its integral state precedes Kp.
        ctl_pid_aw_t* speed = &ctrl->spd_ctrl.pid;
        speed->out = ctl_sat(idq0_at_switch.dat[phase_q], speed->out_max, speed->out_min);
        speed->out_without_sat = speed->out;
        speed->sn = speed->kp != CTL_CTRL_CONST_ZERO ? ctl_div(speed->out, speed->kp) : CTL_CTRL_CONST_ZERO;
        ctl_set_pid_integrator(&ctrl->current_ctrl[phase_d], udq0_at_switch.dat[phase_d]);
        ctl_set_pid_integrator(&ctrl->current_ctrl[phase_q], udq0_at_switch.dat[phase_q]);
#endif // PMSM_CTRL_USING_DISCRETE_CTRL

        ctrl->flag_switch_cplt = 1;
    }
}

/** @} */ // end of PMSM_SMO_CONTROLLER group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_PMSM_CTRL_SMO_H_
