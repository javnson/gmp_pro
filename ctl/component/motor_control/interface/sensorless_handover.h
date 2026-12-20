/**
 * @file sensorless_handover.h
 * @brief Coordinated sensorless angle handover and startup Id release.
 *
 * @details This application-neutral orchestrator owns no observer.  It combines
 * a bumpless angle/same-frame-speed switcher with a speed-scheduled startup
 * excitation reference.  During source A operation Id first decreases from
 * the forced-start value toward the handover value.  During A-to-B angle
 * transfer the exact same ownership weight blends Id toward its closed-loop
 * value.  Reverse transfer raises Id along the reciprocal path.
 */

#ifndef _FILE_SENSORLESS_HANDOVER_H_
#define _FILE_SENSORLESS_HANDOVER_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/motor_control/interface/encoder_switcher.h>
#include <ctl/component/motor_control/interface/startup_excitation.h>

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief Sensorless handover data and operating state.
 */
typedef struct _tag_sensorless_handover
{
    ctl_angle_switcher_t angle; //!< State for transferring electrical angle and speed between I/F and the estimator.
    ctl_startup_excitation_t if_excitation; //!< Speed-dependent d-axis excitation for open-loop I/F startup.
    ctrl_gt closed_loop_id_ref; //!< Closed-loop d-axis current command in p.u.
    ctrl_gt id_ref_out; //!< Blended d-axis current command in p.u.
} ctl_sensorless_handover_t;

/**
 * @brief Initialize the sensorless handover.
 * @param[out] handover Sensorless handover instance.
 * @param[in] transition_time_s Duration of the offset ramp in seconds.
 * @param[in] isr_frequency_hz Control update rate in Hz.
 * @param[in] if_startup_id_ref Initial I/F d-axis current in p.u.
 * @param[in] if_handover_id_ref I/F d-axis current at the end of the excitation ramp in p.u.
 * @param[in] closed_loop_id_ref Closed-loop d-axis current command in p.u.
 * @param[in] id_fade_start_speed_pu Speed magnitude in p.u. at which d-axis excitation begins to change.
 * @param[in] id_fade_end_speed_pu Speed magnitude in p.u. at which the final d-axis current is reached.
 */
GMP_STATIC_INLINE void ctl_init_sensorless_handover(
    ctl_sensorless_handover_t* handover,
    parameter_gt transition_time_s, parameter_gt isr_frequency_hz,
    ctrl_gt if_startup_id_ref, ctrl_gt if_handover_id_ref,
    ctrl_gt closed_loop_id_ref, ctrl_gt id_fade_start_speed_pu,
    ctrl_gt id_fade_end_speed_pu)
{
    ctl_init_angle_switcher(&handover->angle, transition_time_s, isr_frequency_hz);
    ctl_init_startup_excitation(&handover->if_excitation, if_startup_id_ref,
                                if_handover_id_ref, id_fade_start_speed_pu,
                                id_fade_end_speed_pu);
    handover->closed_loop_id_ref = closed_loop_id_ref;
    handover->id_ref_out = if_startup_id_ref;
}

/**
 * @brief Connect the sensorless handover.
 * @param[in,out] handover Sensorless handover instance.
 * @param[in] if_position Retained open-loop I/F electrical angle source in turns.
 * @param[in] if_speed Retained open-loop I/F speed source in p.u.
 * @param[in] closed_position Retained sensorless electrical angle estimate in turns.
 * @param[in] closed_speed Retained sensorless speed estimate on the same p.u. base.
 */
GMP_STATIC_INLINE void ctl_attach_sensorless_handover(
    ctl_sensorless_handover_t* handover,
    rotation_ift* if_position, velocity_ift* if_speed,
    rotation_ift* closed_position, velocity_ift* closed_speed)
{
    ctl_attach_angle_switcher(&handover->angle, if_position, closed_position);
    ctl_attach_angle_switcher_speed(&handover->angle, if_speed, closed_speed);
}

/**
 * @brief Reset the sensorless handover.
 * @param[in,out] handover Sensorless handover instance.
 */
GMP_STATIC_INLINE void ctl_clear_sensorless_handover(ctl_sensorless_handover_t* handover)
{
    ctl_select_angle_source_immediate(&handover->angle, 0);
    handover->if_excitation.id_ref_out = handover->if_excitation.startup_id_ref;
    handover->if_excitation.closed_loop_weight = CTL_CTRL_CONST_ZERO;
    handover->id_ref_out = handover->if_excitation.startup_id_ref;
}

/**
 * @brief Configure sensorless handover speed qualification.
 * @param[in,out] handover Sensorless handover instance.
 * @param[in] enter_tolerance_pu Speed mismatch threshold for starting qualification in p.u.
 * @param[in] exit_tolerance_pu Speed mismatch threshold for interrupting qualification in p.u.
 * @param[in] qualify_time_s Required continuous speed match in seconds.
 * @param[in] isr_frequency_hz Control update rate in Hz.
 */
GMP_STATIC_INLINE void ctl_configure_sensorless_handover_speed_qualification(
    ctl_sensorless_handover_t* handover,
    parameter_gt enter_tolerance_pu, parameter_gt exit_tolerance_pu,
    parameter_gt qualify_time_s, parameter_gt isr_frequency_hz)
{
    ctl_configure_angle_switcher_speed_qualification(
        &handover->angle, enter_tolerance_pu, exit_tolerance_pu,
        qualify_time_s, isr_frequency_hz);
}

/**
 * @brief Request a source change subject to the configured speed qualification.
 * @param[in,out] handover Sensorless handover instance.
 * @param[in] closed_loop_source Nonzero selects the closed-loop estimator, zero selects open-loop I/F.
 */
GMP_STATIC_INLINE void ctl_request_sensorless_handover(
    ctl_sensorless_handover_t* handover, fast_gt closed_loop_source)
{
    ctl_trigger_angle_transition(&handover->angle, closed_loop_source);
}

/**
 * @brief Cancel sensorless handover request.
 * @param[in,out] handover Sensorless handover instance.
 */
GMP_STATIC_INLINE void ctl_cancel_sensorless_handover_request(
    ctl_sensorless_handover_t* handover)
{
    ctl_cancel_angle_transition_request(&handover->angle);
}

/**
 * @brief Bypass qualification, primarily for a confirmed observer-loss fallback.
 * @param[in,out] handover Sensorless handover instance.
 * @param[in] closed_loop_source Nonzero selects the closed-loop estimator, zero selects open-loop I/F.
 */
GMP_STATIC_INLINE void ctl_force_sensorless_handover(
    ctl_sensorless_handover_t* handover, fast_gt closed_loop_source)
{
    ctl_begin_angle_transition(&handover->angle, closed_loop_source);
}

/**
 * @brief Advance the live angle source and d-axis excitation together once per interrupt.
 * @param[in,out] handover Sensorless handover instance.
 * @param[in] if_speed_pu I/F speed in p.u.
 * @return Scheduled d-axis current reference in p.u.
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_sensorless_handover(
    ctl_sensorless_handover_t* handover, ctrl_gt if_speed_pu)
{
    ctrl_gt if_id_ref = ctl_step_startup_excitation(&handover->if_excitation,
                                                     if_speed_pu);
    ctrl_gt closed_weight;

    (void)ctl_step_angle_switcher(&handover->angle);
    closed_weight = handover->angle.weight;
    handover->id_ref_out = if_id_ref + ctl_mul(
        closed_weight, handover->closed_loop_id_ref - if_id_ref);
    return handover->id_ref_out;
}

/**
 * @brief Read the sensorless handover position.
 * @param[in] handover Sensorless handover instance.
 * @return Borrowed position interface of the selected source.
 */
GMP_STATIC_INLINE rotation_ift* ctl_get_sensorless_handover_position(
    ctl_sensorless_handover_t* handover)
{
    return &handover->angle.out_enc;
}

/**
 * @brief Read the sensorless handover speed.
 * @param[in] handover Sensorless handover instance.
 * @return Borrowed speed interface of the selected source.
 */
GMP_STATIC_INLINE velocity_ift* ctl_get_sensorless_handover_speed(
    ctl_sensorless_handover_t* handover)
{
    return &handover->angle.out_spd;
}

#ifdef __cplusplus
}
#endif

#endif
