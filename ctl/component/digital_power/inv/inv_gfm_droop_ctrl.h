/**
 * @file inv_gfm_droop_ctrl.h
 * @brief Grid-forming power-to-frequency and power-to-voltage droop.
 */

#ifndef _FILE_DP_INV_GFM_DROOP_CTRL_H_
#define _FILE_DP_INV_GFM_DROOP_CTRL_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/component/intrinsic/discrete/discrete_filter.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief Droop outer-loop state.
 * @details This module only converts measured power into frequency and voltage
 * references. It deliberately owns neither the voltage PI nor the angle source,
 * so it can be replaced by VSM, virtual-oscillator, inertia-synchronization, or
 * other grid-forming algorithms without changing the inner loops.
 */
typedef struct _tag_inv_gfm_droop_ctrl
{
    ctl_vector2_t* vdq; /**< Measured d-q terminal voltage in p.u. */
    ctl_vector2_t* idq; /**< Measured d-q output current in p.u. */

    ctl_vector2_t pq_inst; /**< Instantaneous active and reactive power in p.u. */
    ctl_vector2_t pq_filt; /**< Filtered active and reactive power in p.u. */
    ctl_vector2_t pq_set; /**< Active and reactive power dispatch in p.u. */
    ctl_vector2_t vdq_ref; /**< Generated d-q voltage reference in p.u. */

    ctl_filter_IIR1_t power_lpf[2]; /**< Low-pass filter states for active and reactive power. */

    ctrl_gt frequency_nominal_hz; /**< Nominal electrical frequency in Hz. */
    ctrl_gt voltage_nominal; /**< Nominal voltage magnitude in p.u. */
    ctrl_gt frequency_ref_hz; /**< Electrical frequency command in Hz. */
    ctrl_gt droop_p_hz_per_pu; /**< Frequency reduction in Hz per p.u. of active power surplus. */
    ctrl_gt droop_q_v_per_pu; /**< Voltage reduction in p.u. per p.u. of reactive power surplus. */
    ctrl_gt frequency_delta_limit_hz; /**< Maximum absolute frequency deviation from nominal in Hz. */
    ctrl_gt voltage_min; /**< Lower d-axis reference limit in p.u. */
    ctrl_gt voltage_max; /**< Upper d-axis reference limit in p.u. */

    fast_gt flag_enable; /**< Nonzero enables the control action. */
} inv_gfm_droop_ctrl_t;

/** @brief Design inputs for the grid-forming droop reference generator. */
typedef struct _tag_inv_gfm_droop_init
{
    parameter_gt fs; /**< Positive control execution rate in Hz. */
    parameter_gt frequency_nominal_hz; /**< Nominal electrical frequency in Hz. */
    parameter_gt voltage_nominal; /**< Nominal voltage magnitude in p.u. */
    parameter_gt power_lpf_hz; /**< P/Q low-pass cutoff in Hz. */
    parameter_gt droop_p_hz_per_pu; /**< Frequency reduction in Hz per p.u. of active power surplus. */
    parameter_gt droop_q_v_per_pu; /**< Voltage reduction in p.u. per p.u. of reactive power surplus. */
    parameter_gt frequency_delta_limit_hz; /**< Maximum absolute frequency deviation from nominal in Hz. */
    parameter_gt voltage_min; /**< Lower d-axis reference limit in p.u. */
    parameter_gt voltage_max; /**< Upper d-axis reference limit in p.u. */
} inv_gfm_droop_init_t;

/**
 * @brief Initialize the droop reference generator with nominal outputs and power correction disabled.
 * @param[in,out] droop Droop-loop state for one converter.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_init_inv_gfm_droop(inv_gfm_droop_ctrl_t* droop, const inv_gfm_droop_init_t* init);

/**
 * @brief Clear the P/Q filters and restore nominal voltage and frequency.
 * @param[in,out] droop Droop-loop state for one converter.
 */
GMP_STATIC_INLINE void ctl_clear_inv_gfm_droop(inv_gfm_droop_ctrl_t* droop)
{
    ctl_vector2_clear(&droop->pq_inst);
    ctl_vector2_clear(&droop->pq_filt);
    ctl_clear_filter_iir1(&droop->power_lpf[0]);
    ctl_clear_filter_iir1(&droop->power_lpf[1]);
    droop->frequency_ref_hz = droop->frequency_nominal_hz;
    droop->vdq_ref.dat[phase_d] = droop->voltage_nominal;
    droop->vdq_ref.dat[phase_q] = 0;
}

/**
 * @brief Bind live voltage and output current in one rotating frame.
 * @param[in,out] droop Droop-loop state for one converter.
 * @param[in] vdq Live d-q voltage in p.u. in the selected electrical frame.
 * @param[in] idq Live d-q output current in p.u. in the selected electrical frame.
 */
GMP_STATIC_INLINE void ctl_attach_inv_gfm_droop(inv_gfm_droop_ctrl_t* droop,
                                                 ctl_vector2_t* vdq, ctl_vector2_t* idq)
{
    gmp_ctl_assert(droop);
    droop->vdq = vdq;
    droop->idq = idq;
}

/**
 * @brief Set active and reactive power dispatch before the next droop sample.
 * @param[in,out] droop Droop-loop state for one converter.
 * @param[in] p Requested active power in p.u.
 * @param[in] q Requested reactive power in p.u.
 */
GMP_STATIC_INLINE void ctl_set_inv_gfm_droop_power_reference(inv_gfm_droop_ctrl_t* droop,
                                                             ctrl_gt p, ctrl_gt q)
{
    droop->pq_set.dat[0] = p;
    droop->pq_set.dat[1] = q;
}

/**
 * @brief Enable frequency and voltage corrections on the next sample.
 * @param[in,out] droop Droop-loop state for one converter.
 */
GMP_STATIC_INLINE void ctl_enable_inv_gfm_droop(inv_gfm_droop_ctrl_t* droop)
{
    droop->flag_enable = 1;
}

/**
 * @brief Return to nominal outputs on the next sample while continuing to filter P/Q.
 * @param[in,out] droop Droop-loop state for one converter.
 */
GMP_STATIC_INLINE void ctl_disable_inv_gfm_droop(inv_gfm_droop_ctrl_t* droop)
{
    droop->flag_enable = 0;
}

/**
 * @brief Filter P/Q at fs and calculate bounded frequency and d-axis voltage references.
 * @details Refresh voltage and current before each tick, including disabled ticks. P = Vd Id + Vq Iq and Q = Vq
 * Id - Vd Iq. Positive excess P lowers frequency in Hz and positive excess Q lowers d-axis voltage in p.u.
 * @param[in,out] droop Droop-loop state for one converter.
 */
GMP_STATIC_INLINE void ctl_step_inv_gfm_droop(inv_gfm_droop_ctrl_t* droop)
{
    ctrl_gt p_error;
    ctrl_gt q_error;

    gmp_ctl_assert(droop);
    gmp_ctl_assert(droop->vdq);
    gmp_ctl_assert(droop->idq);

    droop->pq_inst.dat[0] =
        ctl_mul(droop->vdq->dat[phase_d], droop->idq->dat[phase_d]) +
        ctl_mul(droop->vdq->dat[phase_q], droop->idq->dat[phase_q]);
    droop->pq_inst.dat[1] =
        ctl_mul(droop->vdq->dat[phase_q], droop->idq->dat[phase_d]) -
        ctl_mul(droop->vdq->dat[phase_d], droop->idq->dat[phase_q]);

    droop->pq_filt.dat[0] =
        ctl_step_filter_iir1(&droop->power_lpf[0], droop->pq_inst.dat[0]);
    droop->pq_filt.dat[1] =
        ctl_step_filter_iir1(&droop->power_lpf[1], droop->pq_inst.dat[1]);

    if (!droop->flag_enable)
    {
        droop->frequency_ref_hz = droop->frequency_nominal_hz;
        droop->vdq_ref.dat[phase_d] = droop->voltage_nominal;
        droop->vdq_ref.dat[phase_q] = 0;
        return;
    }

    p_error = droop->pq_filt.dat[0] - droop->pq_set.dat[0];
    q_error = droop->pq_filt.dat[1] - droop->pq_set.dat[1];

    droop->frequency_ref_hz =
        ctl_sat(droop->frequency_nominal_hz - ctl_mul(droop->droop_p_hz_per_pu, p_error),
                droop->frequency_nominal_hz + droop->frequency_delta_limit_hz,
                droop->frequency_nominal_hz - droop->frequency_delta_limit_hz);
    droop->vdq_ref.dat[phase_d] =
        ctl_sat(droop->voltage_nominal - ctl_mul(droop->droop_q_v_per_pu, q_error),
                droop->voltage_max, droop->voltage_min);
    droop->vdq_ref.dat[phase_q] = 0;
}

#ifdef __cplusplus
}
#endif

#endif
