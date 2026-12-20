/**
 * @file encoder_calibrate.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Calibrate a single-turn absolute position encoder at a fixed electrical angle.
 * @details Mechanical position is measured in turns (1.0 == 2*pi rad). Each task call consumes one fresh
 * sample. The application supplies a wrapping unsigned tick and owns the FOC, angle source, bridge and
 * protection.
 * @version 0.3
 * @date 2026-12-20
 *
 * @copyright Copyright GMP(c) 2024
 */

#ifndef _FILE_ENCODER_CALIBRATE_H_
#define _FILE_ENCODER_CALIBRATE_H_

#include <ctl/component/motor_control/current_loop/foc_core.h>
#include <ctl/component/motor_control/interface/encoder.h>

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @defgroup EncoderCalibrate Absolute Position Encoder Calibration
 * @brief Align the rotor with a fixed electrical angle and capture the mechanical zero.
 * @details The application owns the FOC execution, fixed zero angle source, bridge
 * enable and independent protection. The calibrator only writes current references,
 * clears voltage feedforward and updates the encoder offset on completion.
 * Feed one fresh encoder sample and one q-current measurement per call. Stop calling
 * the task on completion or error until the application explicitly starts another run.
 * @{
 */

/** @brief Calibration status local to the controller, independent of platform error codes. */
typedef enum
{
    CTL_ENCODER_CALIBRATION_RUNNING = 0, /**< Keep applying alignment current. */
    CTL_ENCODER_CALIBRATION_COMPLETE = 1, /**< Offset committed and current request cleared. */
    CTL_ENCODER_CALIBRATION_ERROR = -1 /**< Invalid sample, configuration or q-current trip. The offset is unchanged. */
} ctl_encoder_calibration_status_t;

/** @brief Calibration configuration and state. Both attached objects are borrowed. */
typedef struct _tag_position_enc_calibrate
{
    ctrl_gt offset; /**< Last committed mechanical offset in turns. */
    mc_foc_core_t* mc; /**< Current controller. */
    pos_encoder_t* pos_enc; /**< Single-turn absolute encoder. */
    ctrl_gt current_target; /**< Alignment d current (pu). */
    ctrl_gt current_limit; /**< Absolute q-current trip threshold (pu). */
    ctrl_gt position_delta_target; /**< Maximum stable displacement per sample in turns. */
    uint32_t wait_time; /**< Extra dwell ticks after convergence. */
    ctrl_gt old_position; /**< Previous mechanical position in turns. */
    fast_gt flag_position_convergence; /**< Last four comparisons, one bit per unstable sample. */
    fast_gt flag_stage1; /**< Zero during alignment, one while waiting. */
    uint32_t switch_time; /**< First tick of the dwell interval. */
} position_enc_calibrate_t;

/**
 * @brief Reset alignment and clear current references and voltage feedforward.
 * @details The committed encoder offset and the caller's drive enable are preserved.
 * @param[in,out] obj Initialized calibrator.
 * @post The next run requires four fresh stable displacements.
 */
GMP_STATIC_INLINE void ctl_clear_position_encoder_calibrator(position_enc_calibrate_t* obj)
{
    obj->flag_stage1 = 0;
    obj->flag_position_convergence = 0x0F;
    obj->switch_time = 0;
    obj->old_position = obj->pos_enc ? obj->pos_enc->encif.position : CTL_CTRL_CONST_ZERO;
    if (obj->mc)
    {
        ctl_set_foc_core_idq_ref(obj->mc, CTL_CTRL_CONST_ZERO, CTL_CTRL_CONST_ZERO);
        ctl_vector2_clear(&obj->mc->vdq_ff);
    }
}

/**
 * @brief Bind the controller and single-turn encoder after their initialization.
 * @param[out] obj Calibrator state.
 * @param[in,out] mc FOC core with a fixed electrical zero angle during alignment.
 * @param[in,out] pos_enc Encoder with a valid initial sample.
 * @param[in] align_current Positive d-axis current reference (pu).
 * @param[in] current_limit Positive q-current trip threshold (pu).
 * @param[in] pos_delta Stable displacement threshold in mechanical turns, in (0, 0.5].
 * @param[in] wait_time_ticks Dwell in ticks, strictly less than UINT32_MAX.
 * @post The borrowed controller is left with zero current references and zero voltage feedforward.
 */
GMP_STATIC_INLINE void ctl_init_position_encoder_calibrator(position_enc_calibrate_t* obj,
    mc_foc_core_t* mc,
    pos_encoder_t* pos_enc,
    ctrl_gt align_current,
    ctrl_gt current_limit,
    ctrl_gt pos_delta,
    uint32_t wait_time_ticks)
{
    obj->mc = mc;
    obj->pos_enc = pos_enc;
    obj->offset = pos_enc ? pos_enc->offset : CTL_CTRL_CONST_ZERO;
    obj->current_target = align_current;
    obj->current_limit = current_limit;
    obj->position_delta_target = pos_delta;
    obj->wait_time = wait_time_ticks;
    ctl_clear_position_encoder_calibrator(obj);
}

/**
 * @brief Apply d-axis current, check four consecutive displacements, then wait and capture zero.
 * @param[in,out] obj Calibrator state.
 * @param[in] now Unsigned tick supplied by the caller. The dwell must end within one counter cycle.
 * @details Compare the shorter mechanical arc for four consecutive samples. Commit after elapsed ticks
 * exceed the dwell, including across counter rollover. The absolute sample already contains the mechanical
 * zero position. Repeating this task at the same position does not accumulate the previous offset.
 * @return Running, complete or error. A q-current trip in either stage leaves the encoder unchanged.
 */
GMP_STATIC_INLINE ctl_encoder_calibration_status_t ctl_task_position_encoder_offset_calibrate(
    position_enc_calibrate_t* obj,
    uint32_t now)
{
    if (!obj)
        return CTL_ENCODER_CALIBRATION_ERROR;

    if (!obj->mc || !obj->pos_enc || !(obj->current_target > CTL_CTRL_CONST_ZERO) ||
        !(obj->current_limit > CTL_CTRL_CONST_ZERO) || !(obj->position_delta_target > CTL_CTRL_CONST_ZERO) ||
        !(obj->position_delta_target <= CTL_CTRL_CONST_1_OVER_2) || obj->wait_time == UINT32_MAX)
    {
        ctl_clear_position_encoder_calibrator(obj);
        return CTL_ENCODER_CALIBRATION_ERROR;
    }

    const ctrl_gt iq = obj->mc->idq0.dat[phase_q];
    const ctrl_gt position = ctl_get_encoder_position(&obj->pos_enc->encif);
    if (!(iq >= -obj->current_limit && iq <= obj->current_limit) ||
        !(position >= CTL_CTRL_CONST_ZERO && position <= CTL_CTRL_CONST_1))
    {
        ctl_clear_position_encoder_calibrator(obj);
        return CTL_ENCODER_CALIBRATION_ERROR;
    }

    if (!obj->flag_stage1)
    {
        ctl_set_foc_core_idq_ref(obj->mc, obj->current_target, CTL_CTRL_CONST_ZERO);
        ctl_vector2_clear(&obj->mc->vdq_ff);

        // The shorter arc gives a continuous displacement across a single-turn rollover.
        ctrl_gt delta = position - obj->old_position;
        if (delta < CTL_CTRL_CONST_ZERO)
            delta = -delta;
        if (delta > CTL_CTRL_CONST_1_OVER_2)
            delta = CTL_CTRL_CONST_1 - delta;

        obj->flag_position_convergence =
            ((obj->flag_position_convergence << 1) | (delta >= obj->position_delta_target)) & 0x0F;
        obj->old_position = position;
        if (obj->flag_position_convergence == 0)
        {
            obj->switch_time = now;
            obj->flag_stage1 = 1;
        }
        return CTL_ENCODER_CALIBRATION_RUNNING;
    }

    if ((uint32_t)(now - obj->switch_time) <= obj->wait_time)
        return CTL_ENCODER_CALIBRATION_RUNNING;

    // encif.position is the raw mechanical turn. ctl_step_pos_encoder subtracts
    // offset before multiplying by pole pairs. Adding the old offset would drift.
    obj->offset = position == CTL_CTRL_CONST_1 ? CTL_CTRL_CONST_ZERO : position;
    ctl_set_pos_encoder_offset(obj->pos_enc, obj->offset);
    ctl_clear_position_encoder_calibrator(obj);
    return CTL_ENCODER_CALIBRATION_COMPLETE;
}

/** @} */

#ifdef __cplusplus
}
#endif

#endif // _FILE_ENCODER_CALIBRATE_H_
