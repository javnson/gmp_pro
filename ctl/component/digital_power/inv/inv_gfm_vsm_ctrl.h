/**
 * @file inv_gfm_vsm_ctrl.h
 * @brief Virtual synchronous machine frequency and voltage references.
 */

#ifndef _FILE_DP_INV_GFM_VSM_CTRL_H_
#define _FILE_DP_INV_GFM_VSM_CTRL_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/component/intrinsic/discrete/discrete_filter.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Virtual synchronous machine power and frequency states. */
typedef struct _tag_inv_gfm_vsm_ctrl
{
    ctl_vector2_t* vdq; /**< Measured d-q terminal voltage in p.u. */
    ctl_vector2_t* idq; /**< Measured d-q output current in p.u. */
    ctl_vector2_t pq_inst; /**< Instantaneous active and reactive power in p.u. */
    ctl_vector2_t pq_filt; /**< Filtered active and reactive power in p.u. */
    ctl_vector2_t pq_set; /**< Active and reactive power dispatch in p.u. */
    ctl_vector2_t vdq_ref; /**< Generated d-q voltage reference in p.u. */
    ctl_filter_IIR1_t power_lpf[2]; /**< Low-pass filter states for active and reactive power. */

    ctrl_gt frequency_nominal_hz; /**< Nominal electrical frequency in Hz. */
    ctrl_gt frequency_ref_hz; /**< Electrical frequency command in Hz. */
    ctrl_gt voltage_nominal; /**< Nominal voltage magnitude in p.u. */
    ctrl_gt inertia_s; /**< Positive inertia setting in seconds for the implemented frequency update. */
    ctrl_gt damping_pu_per_hz; /**< Damping power in p.u. per Hz of frequency deviation. */
    ctrl_gt q_droop_v_per_pu; /**< Voltage reduction in p.u. per p.u. of reactive power surplus. */
    ctrl_gt inv_fs; /**< Execution period in seconds. */
    ctrl_gt frequency_delta_limit_hz; /**< Maximum absolute frequency deviation from nominal in Hz. */
    ctrl_gt voltage_min; /**< Lower d-axis reference limit in p.u. */
    ctrl_gt voltage_max; /**< Upper d-axis reference limit in p.u. */
    fast_gt flag_enable; /**< Nonzero enables the control action. */
} inv_gfm_vsm_ctrl_t;

/** @brief Swing-equation constants, power filters and command bounds. */
typedef struct _tag_inv_gfm_vsm_init
{
    parameter_gt fs; /**< Positive control execution rate in Hz. */
    parameter_gt frequency_nominal_hz; /**< Nominal electrical frequency in Hz. */
    parameter_gt voltage_nominal; /**< Nominal voltage magnitude in p.u. */
    parameter_gt power_lpf_hz; /**< P/Q low-pass cutoff in Hz. */
    parameter_gt inertia_s; /**< Positive inertia setting in seconds for the implemented frequency update. */
    parameter_gt damping_pu_per_hz; /**< Damping power in p.u. per Hz of frequency deviation. */
    parameter_gt q_droop_v_per_pu; /**< Voltage reduction in p.u. per p.u. of reactive power surplus. */
    parameter_gt frequency_delta_limit_hz; /**< Maximum absolute frequency deviation from nominal in Hz. */
    parameter_gt voltage_min; /**< Lower d-axis reference limit in p.u. */
    parameter_gt voltage_max; /**< Upper d-axis reference limit in p.u. */
} inv_gfm_vsm_init_t;

/**
 * @brief Initialize power filters, virtual inertia and nominal references with swing dynamics disabled.
 * @param[in,out] vsm Virtual synchronous machine state for one converter.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_init_inv_gfm_vsm(inv_gfm_vsm_ctrl_t* vsm, const inv_gfm_vsm_init_t* init);

/**
 * @brief Bind live voltage and current in the same rotating frame.
 * @param[in,out] vsm Virtual synchronous machine state for one converter.
 * @param[in] vdq Live d-q voltage in p.u. in the selected electrical frame.
 * @param[in] idq Live d-q output current in p.u. in the selected electrical frame.
 */
GMP_STATIC_INLINE void ctl_attach_inv_gfm_vsm(inv_gfm_vsm_ctrl_t* vsm,
                                               ctl_vector2_t* vdq, ctl_vector2_t* idq)
{
    gmp_ctl_assert(vsm);
    vsm->vdq = vdq;
    vsm->idq = idq;
}

/**
 * @brief Set the virtual machine's electrical P/Q dispatch.
 * @param[in,out] vsm Virtual synchronous machine state for one converter.
 * @param[in] p Requested active power in p.u.
 * @param[in] q Requested reactive power in p.u.
 */
GMP_STATIC_INLINE void ctl_set_inv_gfm_vsm_power_reference(inv_gfm_vsm_ctrl_t* vsm,
                                                            ctrl_gt p, ctrl_gt q)
{
    vsm->pq_set.dat[0] = p;
    vsm->pq_set.dat[1] = q;
}

/**
 * @brief Reset power filters, frequency state and voltage command to their initial values.
 * @param[in,out] vsm Virtual synchronous machine state for one converter.
 */
GMP_STATIC_INLINE void ctl_clear_inv_gfm_vsm(inv_gfm_vsm_ctrl_t* vsm)
{
    ctl_vector2_clear(&vsm->pq_inst);
    ctl_vector2_clear(&vsm->pq_filt);
    ctl_clear_filter_iir1(&vsm->power_lpf[0]);
    ctl_clear_filter_iir1(&vsm->power_lpf[1]);
    vsm->frequency_ref_hz = vsm->frequency_nominal_hz;
    vsm->vdq_ref.dat[phase_d] = vsm->voltage_nominal;
    vsm->vdq_ref.dat[phase_q] = 0;
}

/**
 * @brief Enable the swing equation and reactive droop on subsequent samples.
 * @param[in,out] vsm Virtual synchronous machine state for one converter.
 */
GMP_STATIC_INLINE void ctl_enable_inv_gfm_vsm(inv_gfm_vsm_ctrl_t* vsm)
{
    vsm->flag_enable = 1;
}

/**
 * @brief Restore nominal outputs on the next sample while the P/Q filters continue running.
 * @param[in,out] vsm Virtual synchronous machine state for one converter.
 */
GMP_STATIC_INLINE void ctl_disable_inv_gfm_vsm(inv_gfm_vsm_ctrl_t* vsm)
{
    vsm->flag_enable = 0;
}

/**
 * @brief Integrate the damped power imbalance at fs and apply the frequency and voltage bounds.
 * @details The Euler increment in Hz is Ts times the net power imbalance divided by inertia_s. Damping uses
 * frequency error in Hz. Disabled steps keep the power filters running and reset the frequency to nominal.
 * @param[in,out] vsm Virtual synchronous machine state for one converter.
 */
GMP_STATIC_INLINE void ctl_step_inv_gfm_vsm(inv_gfm_vsm_ctrl_t* vsm)
{
    ctrl_gt frequency_error;
    ctrl_gt acceleration_hz_s;
    ctrl_gt q_error;

    gmp_ctl_assert(vsm);
    gmp_ctl_assert(vsm->vdq);
    gmp_ctl_assert(vsm->idq);

    vsm->pq_inst.dat[0] =
        ctl_mul(vsm->vdq->dat[phase_d], vsm->idq->dat[phase_d]) +
        ctl_mul(vsm->vdq->dat[phase_q], vsm->idq->dat[phase_q]);
    vsm->pq_inst.dat[1] =
        ctl_mul(vsm->vdq->dat[phase_q], vsm->idq->dat[phase_d]) -
        ctl_mul(vsm->vdq->dat[phase_d], vsm->idq->dat[phase_q]);
    vsm->pq_filt.dat[0] =
        ctl_step_filter_iir1(&vsm->power_lpf[0], vsm->pq_inst.dat[0]);
    vsm->pq_filt.dat[1] =
        ctl_step_filter_iir1(&vsm->power_lpf[1], vsm->pq_inst.dat[1]);

    if (!vsm->flag_enable)
    {
        vsm->frequency_ref_hz = vsm->frequency_nominal_hz;
        vsm->vdq_ref.dat[phase_d] = vsm->voltage_nominal;
        vsm->vdq_ref.dat[phase_q] = 0;
        return;
    }

    /* Normalized swing equation. inertia_s is the time needed for a
     * one-PU power mismatch to change frequency by one hertz. */
    frequency_error = vsm->frequency_ref_hz - vsm->frequency_nominal_hz;
    acceleration_hz_s =
        ctl_div(vsm->pq_set.dat[0] - vsm->pq_filt.dat[0] -
                    ctl_mul(vsm->damping_pu_per_hz, frequency_error),
                vsm->inertia_s);
    vsm->frequency_ref_hz += ctl_mul(acceleration_hz_s, vsm->inv_fs);
    vsm->frequency_ref_hz =
        ctl_sat(vsm->frequency_ref_hz,
                vsm->frequency_nominal_hz + vsm->frequency_delta_limit_hz,
                vsm->frequency_nominal_hz - vsm->frequency_delta_limit_hz);

    q_error = vsm->pq_filt.dat[1] - vsm->pq_set.dat[1];
    vsm->vdq_ref.dat[phase_d] =
        ctl_sat(vsm->voltage_nominal - ctl_mul(vsm->q_droop_v_per_pu, q_error),
                vsm->voltage_max, vsm->voltage_min);
    vsm->vdq_ref.dat[phase_q] = 0;
}

#ifdef __cplusplus
}
#endif

#endif
