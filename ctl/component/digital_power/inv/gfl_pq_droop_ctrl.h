/**
 * @file gfl_pq_droop_ctrl.h
 * @brief Frequency and voltage droop for grid-following power dispatch.
 */

#ifndef _FILE_DP_INV_GFL_PQ_DROOP_CTRL_H_
#define _FILE_DP_INV_GFL_PQ_DROOP_CTRL_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/component/intrinsic/discrete/discrete_filter.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Frequency and voltage feedback for grid-following dispatch. */
typedef struct _tag_gfl_pq_droop_ctrl
{
    ctrl_gt* frequency_hz; /**< Live electrical frequency measurement in Hz. */
    ctl_vector2_t* vdq; /**< Measured d-q terminal voltage in p.u. */
    ctl_vector2_t pq_base; /**< Active and reactive power base commands in p.u. */
    ctl_vector2_t pq_ref; /**< Active and reactive power references in p.u. */
    ctl_filter_IIR1_t frequency_lpf; /**< Electrical frequency filter state. */
    ctl_filter_IIR1_t voltage_lpf; /**< Voltage magnitude filter state. */
    ctrl_gt frequency_nominal_hz; /**< Nominal electrical frequency in Hz. */
    ctrl_gt voltage_nominal; /**< Nominal voltage magnitude in p.u. */
    ctrl_gt p_gain_pu_per_hz; /**< Active power increase in p.u. per Hz below nominal. */
    ctrl_gt q_gain_pu_per_v_pu; /**< Reactive power increase per p.u. of voltage deficit. */
    ctrl_gt p_min; /**< Minimum active power request in p.u. */
    ctrl_gt p_max; /**< Maximum active power request in p.u. */
    ctrl_gt q_min; /**< Minimum reactive power request in p.u. */
    ctrl_gt q_max; /**< Maximum reactive power request in p.u. */
    ctrl_gt frequency_filt_hz; /**< Filtered electrical frequency in Hz. */
    ctrl_gt voltage_filt; /**< Filtered terminal voltage magnitude in p.u. */
    fast_gt flag_enable; /**< Nonzero enables the control action. */
} gfl_pq_droop_ctrl_t;

/** @brief Grid-following droop gains and power bounds. */
typedef struct _tag_gfl_pq_droop_init
{
    parameter_gt fs; /**< Positive control execution rate in Hz. */
    parameter_gt lpf_hz; /**< Measurement low-pass cutoff in Hz. */
    parameter_gt frequency_nominal_hz; /**< Nominal electrical frequency in Hz. */
    parameter_gt voltage_nominal; /**< Nominal voltage magnitude in p.u. */
    parameter_gt p_gain_pu_per_hz; /**< Active power increase in p.u. per Hz below nominal. */
    parameter_gt q_gain_pu_per_v_pu; /**< Reactive power increase per p.u. of voltage deficit. */
    parameter_gt p_min; /**< Minimum active power request in p.u. */
    parameter_gt p_max; /**< Maximum active power request in p.u. */
    parameter_gt q_min; /**< Minimum reactive power request in p.u. */
    parameter_gt q_max; /**< Maximum reactive power request in p.u. */
} gfl_pq_droop_init_t;

/**
 * @brief Configure and clear the frequency and voltage filters for P/Q droop.
 * @param[in,out] droop Droop-loop state for one converter.
 * @param[in] init Design settings with positive control rate fs in Hz.
 */
void ctl_init_gfl_pq_droop(gfl_pq_droop_ctrl_t* droop,
                           const gfl_pq_droop_init_t* init);

/**
 * @brief Bind electrical frequency and terminal voltage measurements for subsequent droop steps.
 * @param[in,out] droop Droop-loop state for one converter.
 * @param[in] frequency_hz Live grid frequency estimate in Hz.
 * @param[in] vdq Live d-q voltage in p.u. in the selected electrical frame.
 */
GMP_STATIC_INLINE void ctl_attach_gfl_pq_droop(
    gfl_pq_droop_ctrl_t* droop, ctrl_gt* frequency_hz, ctl_vector2_t* vdq)
{
    gmp_ctl_assert(droop);
    droop->frequency_hz = frequency_hz;
    droop->vdq = vdq;
}

/**
 * @brief Set the power dispatch before applying frequency and voltage corrections.
 * @param[in,out] droop Droop-loop state for one converter.
 * @param[in] p Requested active power in p.u.
 * @param[in] q Requested reactive power in p.u.
 */
GMP_STATIC_INLINE void ctl_set_gfl_pq_droop_base(
    gfl_pq_droop_ctrl_t* droop, ctrl_gt p, ctrl_gt q)
{
    droop->pq_base.dat[0] = p;
    droop->pq_base.dat[1] = q;
}

/**
 * @brief Reset the filters and copy the retained base P/Q into the output.
 * @param[in,out] droop Droop-loop state for one converter.
 */
GMP_STATIC_INLINE void ctl_clear_gfl_pq_droop(gfl_pq_droop_ctrl_t* droop)
{
    ctl_clear_filter_iir1(&droop->frequency_lpf);
    ctl_clear_filter_iir1(&droop->voltage_lpf);
    droop->frequency_filt_hz = droop->frequency_nominal_hz;
    droop->voltage_filt = droop->voltage_nominal;
    ctl_vector2_copy(&droop->pq_ref, &droop->pq_base);
}

/**
 * @brief Enable bounded P/Q corrections on the next outer-loop tick.
 * @param[in,out] droop Droop-loop state for one converter.
 */
GMP_STATIC_INLINE void ctl_enable_gfl_pq_droop(gfl_pq_droop_ctrl_t* droop)
{
    droop->flag_enable = 1;
}

/**
 * @brief Pass the base dispatch through on subsequent ticks while the two filters continue to update.
 * @param[in,out] droop Droop-loop state for one converter.
 */
GMP_STATIC_INLINE void ctl_disable_gfl_pq_droop(gfl_pq_droop_ctrl_t* droop)
{
    droop->flag_enable = 0;
}

/**
 * @brief Filter frequency and voltage magnitude at fs, then update the bounded P/Q dispatch if enabled.
 * @details Read the bound ports even in bypass. The active correction uses nominal minus filtered frequency in
 * Hz. The reactive correction uses nominal minus filtered voltage magnitude in p.u.
 * @param[in,out] droop Droop-loop state for one converter.
 */
GMP_STATIC_INLINE void ctl_step_gfl_pq_droop(gfl_pq_droop_ctrl_t* droop)
{
    ctrl_gt voltage;

    gmp_ctl_assert(droop);
    gmp_ctl_assert(droop->frequency_hz);
    gmp_ctl_assert(droop->vdq);

    voltage = ctl_vector2_mag(droop->vdq);
    droop->frequency_filt_hz =
        ctl_step_filter_iir1(&droop->frequency_lpf, *droop->frequency_hz);
    droop->voltage_filt =
        ctl_step_filter_iir1(&droop->voltage_lpf, voltage);

    if (!droop->flag_enable)
    {
        ctl_vector2_copy(&droop->pq_ref, &droop->pq_base);
        return;
    }

    droop->pq_ref.dat[0] =
        ctl_sat(droop->pq_base.dat[0] +
                    ctl_mul(droop->p_gain_pu_per_hz,
                            droop->frequency_nominal_hz -
                                droop->frequency_filt_hz),
                droop->p_max, droop->p_min);
    droop->pq_ref.dat[1] =
        ctl_sat(droop->pq_base.dat[1] +
                    ctl_mul(droop->q_gain_pu_per_v_pu,
                            droop->voltage_nominal - droop->voltage_filt),
                droop->q_max, droop->q_min);
}

#ifdef __cplusplus
}
#endif

#endif
