/**
 * @file inv_neg_ctrl.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Negative-sequence voltage and current control for three-phase inverters.
 * @version 1.0
 * @date 2026-01-26
 *
 * @copyright Copyright GMP(c) 2025
 */

/** 
 * @addtogroup CTL_TOPOLOGY_GFL_INV_H_API
 * @{
 */

#ifndef _FILE_DP_INV_NEG_CTRL_
#define _FILE_DP_INV_NEG_CTRL_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

#include <ctl/math_block/gmp_math.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>

#include <ctl/component/intrinsic/discrete/biquad_filter.h>
#include <ctl/component/intrinsic/discrete/lead_lag.h>
#include <ctl/component/intrinsic/discrete/proportional_resonant.h>

#include <ctl/component/digital_power/inv/gfl_core.h>

//////////////////////////////////////////////////////////////////////////
// negative sequence controller
//

/**
 * @brief Main data structure for the three-phase negative sequence controller.
 */
typedef struct _tag_neg_inv_ctrl_type
{
    //
    // --- Input Ports (Pointers to Main Controller Data) ---
    //
    ctl_vector2_t* iab; /**< Output current in stationary alpha-beta coordinates in p.u. */
    ctl_vector2_t* vab; /**< Terminal voltage in stationary alpha-beta coordinates in p.u. */
    ctl_vector2_t* phasor; /**< Electrical sine and cosine indexed by phasor_sin and phasor_cos. */

    //
    // --- Output Ports ---
    //
    ctl_vector2_t vab_out; /**< Stationary alpha-beta compensation voltage in p.u. */

    //
    // --- Setpoints & Intermediate Variables ---
    //
    ctl_vector2_t idqn_set; /**< Negative-sequence d-q current setpoint in p.u. */
    ctl_vector2_t vdqn_set; /**< Negative-sequence d-q voltage setpoint in p.u. */

    //
    // --- Measurement & Internal State Variables ---
    //
    ctl_vector2_t idqn_raw; /**< Negative-frame d-q current before sequence filtering in p.u. */
    ctl_vector2_t idqn; /**< Filtered negative-sequence d-q current in p.u. */

    ctl_vector2_t vdqn_raw; /**< Negative-frame d-q voltage before sequence filtering in p.u. */
    ctl_vector2_t vdqn; /**< Filtered negative-sequence d-q voltage in p.u. */

    ctl_vector2_t idqn_ref_int; /**< Inner-loop d-q current reference in p.u. */
    ctl_vector2_t vdqn_out; /**< Negative-frame d-q voltage command in p.u. */

    //
    // --- Controller Objects ---
    //

    // Filters to remove 2*omega (100Hz) ripple caused by positive sequence
    // Using 2nd Order Biquad Filter for better attenuation
    ctl_filter_IIR2_t filter_idqn[2]; /**< Negative-sequence d-q current isolation filters. */
    ctl_filter_IIR2_t filter_vdqn[2]; /**< Negative-sequence d-q voltage isolation filters. */

    // Controllers
    ctl_pid_t pid_idqn[2]; /**< Inner Loop: Current Control */
    ctl_pid_t pid_vdqn[2]; /**< Outer Loop: Voltage Control */

    //
    // --- Control Flags ---
    //
    fast_gt flag_enable_negative_current_ctrl; /**< Enable Inner Loop (Current Suppression) */
    fast_gt flag_enable_negative_voltage_ctrl; /**< Enable Outer Loop (Voltage Support/Compensation) */

} inv_neg_ctrl_t;

/**
 * @brief Reset sequence extraction, both PI loops and the stationary-frame compensation voltage.
 * @param[in,out] neg Negative-sequence controller state.
 */
GMP_STATIC_INLINE void ctl_clear_neg_inv(inv_neg_ctrl_t* neg)
{
    // Clear Outputs
    ctl_vector2_clear(&neg->vab_out);
    ctl_vector2_clear(&neg->vdqn_out);

    // Clear Internal States
    ctl_vector2_clear(&neg->idqn_raw);
    ctl_vector2_clear(&neg->idqn);
    ctl_vector2_clear(&neg->vdqn_raw);
    ctl_vector2_clear(&neg->vdqn);
    ctl_vector2_clear(&neg->idqn_ref_int);

    // Clear Filters
    ctl_clear_biquad_filter(&neg->filter_idqn[phase_d]);
    ctl_clear_biquad_filter(&neg->filter_idqn[phase_q]);
    ctl_clear_biquad_filter(&neg->filter_vdqn[phase_d]);
    ctl_clear_biquad_filter(&neg->filter_vdqn[phase_q]);

    // Clear PIDs
    ctl_clear_pid(&neg->pid_idqn[phase_d]);
    ctl_clear_pid(&neg->pid_idqn[phase_q]);
    ctl_clear_pid(&neg->pid_vdqn[phase_d]);
    ctl_clear_pid(&neg->pid_vdqn[phase_q]);
}

/**
 * @brief Initialization structure for auto-tuning the negative sequence controller.
 */
typedef struct _tag_neg_inv_ctrl_init
{
    parameter_gt fs; /**< Positive control execution rate in Hz. */
    parameter_gt freq_base; /**< Nominal electrical grid frequency in Hz. */

    // --- Filter settings (Crucial for separating Neg/Pos sequence) ---
    parameter_gt seq_filter_fc; /**< Sequence separation cutoff in Hz. */
    parameter_gt seq_filter_q; /**< Quality factor for the Biquad LPF (e.g., 0.707 for Butterworth). */

    // --- Current Loop (Inner) ---
    parameter_gt kp_current; /**< Proportional gain for negative current loop. */
    parameter_gt ki_current; /**< Integral gain for negative current loop. */
    parameter_gt limit_current_out; /**< Voltage output limit (p.u.). */

    // --- Voltage Loop (Outer) - Optional ---
    parameter_gt kp_voltage; /**< Proportional gain for negative voltage loop. */
    parameter_gt ki_voltage; /**< Integral gain for negative voltage loop. */
    parameter_gt limit_voltage_out; /**< Current reference limit (p.u.). */

} inv_neg_ctrl_init_t;

/**
 * @brief Derive sequence-filter and loop parameters from the positive-sequence design.
 * @param[out] neg_init Negative-sequence filter, gains and output limits.
 * @param[in] gfl_init GFL design including control and nominal electrical frequencies in Hz.
 */
void ctl_auto_tuning_neg_inv(inv_neg_ctrl_init_t* neg_init, const gfl_inv_ctrl_init_t* gfl_init);

/**
 * @brief Apply negative-sequence filters, gains and limits before running the controller.
 * @param[in,out] neg Negative-sequence controller state.
 * @param[in] neg_init Negative-sequence filter, gains and output limits.
 */
void ctl_update_neg_inv_coeff(inv_neg_ctrl_t* neg, const inv_neg_ctrl_init_t* neg_init);

/**
 * @brief Initialize sequence extraction and negative-sequence current and voltage control.
 * @param[in,out] neg Negative-sequence controller state.
 * @param[in] neg_init Negative-sequence filter, gains and output limits.
 */
void ctl_init_neg_inv(inv_neg_ctrl_t* neg, const inv_neg_ctrl_init_t* neg_init);

/**
 * @brief Extract the negative sequence and produce an alpha-beta compensation voltage at fs.
 * @param[in,out] neg Negative-sequence controller state.
 */
GMP_STATIC_INLINE void ctl_step_neg_inv_ctrl(inv_neg_ctrl_t* neg)
{
    // Safety checks
    if (!neg->flag_enable_negative_current_ctrl)
    {
        ctl_vector2_clear(&neg->vab_out);
        // Optional: Reset internal states if desired when disabled
        return;
    }

    // Check pointers are valid
    gmp_ctl_assert(neg->iab);
    gmp_ctl_assert(neg->phasor);

    // --- 1. Coordinate Transformation (AlphaBeta -> Neg DQ) ---
    ctl_ct_park2_neg(neg->iab, neg->phasor, &neg->idqn_raw);

    if (neg->vab != NULL)
    {
        ctl_ct_park2_neg(neg->vab, neg->phasor, &neg->vdqn_raw);
    }

    // --- 2. Filtering (Critical: 2nd Order Biquad) ---
    // Remove 2*omega ripple to extract DC negative sequence component
    neg->idqn.dat[phase_d] = ctl_step_biquad_filter(&neg->filter_idqn[phase_d], neg->idqn_raw.dat[phase_d]);
    neg->idqn.dat[phase_q] = ctl_step_biquad_filter(&neg->filter_idqn[phase_q], neg->idqn_raw.dat[phase_q]);

    if (neg->flag_enable_negative_voltage_ctrl && neg->vab != NULL)
    {
        neg->vdqn.dat[phase_d] = ctl_step_biquad_filter(&neg->filter_vdqn[phase_d], neg->vdqn_raw.dat[phase_d]);
        neg->vdqn.dat[phase_q] = ctl_step_biquad_filter(&neg->filter_vdqn[phase_q], neg->vdqn_raw.dat[phase_q]);
    }

    // --- 3. Outer Loop: Voltage Control (Optional) ---
    if (neg->flag_enable_negative_voltage_ctrl)
    {
        // Calculate Error: V_set - V_meas
        ctrl_gt err_vd = neg->vdqn_set.dat[phase_d] - neg->vdqn.dat[phase_d];
        ctrl_gt err_vq = neg->vdqn_set.dat[phase_q] - neg->vdqn.dat[phase_q];

        neg->idqn_ref_int.dat[phase_d] = ctl_step_pid_ser(&neg->pid_vdqn[phase_d], err_vd);
        neg->idqn_ref_int.dat[phase_q] = ctl_step_pid_ser(&neg->pid_vdqn[phase_q], err_vq);
    }
    else
    {
        // Direct Current Suppression (Ref usually 0)
        neg->idqn_ref_int.dat[phase_d] = neg->idqn_set.dat[phase_d];
        neg->idqn_ref_int.dat[phase_q] = neg->idqn_set.dat[phase_q];
    }

    // --- 4. Inner Loop: Current Control ---
    // Error: I_ref - I_meas
    ctrl_gt err_id = neg->idqn_ref_int.dat[phase_d] - neg->idqn.dat[phase_d];
    ctrl_gt err_iq = neg->idqn_ref_int.dat[phase_q] - neg->idqn.dat[phase_q];

    neg->vdqn_out.dat[phase_d] = ctl_step_pid_ser(&neg->pid_idqn[phase_d], err_id);
    neg->vdqn_out.dat[phase_q] = ctl_step_pid_ser(&neg->pid_idqn[phase_q], err_iq);

    // --- 5. Coordinate Transformation (Neg DQ -> AlphaBeta) ---
    // Uses the provided optimized function with Positive Phasor
    ctl_ct_ipark2_neg(&neg->vdqn_out, neg->phasor, &neg->vab_out);
}

/**
 * @brief Borrow alpha-beta measurements and the positive-sequence phasor from the GFL core.
 * @param[in,out] neg Negative-sequence controller state.
 * @param[in] gfl GFL core with current measurements and electrical phase state.
 */
GMP_STATIC_INLINE void ctl_attach_neg_inv_to_gfl(inv_neg_ctrl_t* neg, gfl_inv_ctrl_t* gfl)
{
    gmp_ctl_assert(neg);
    gmp_ctl_assert(gfl);

    // Casting ctl_vector3_t* to ctl_vector2_t* assumes the memory layout
    // of the first two elements (alpha, beta) matches.
    neg->iab = (ctl_vector2_t*)&gfl->iab0;
    neg->vab = (ctl_vector2_t*)&gfl->vab0;

    // Phasor is already vector2
    neg->phasor = &gfl->phasor;
}

/**
 * @brief Bind stationary-frame measurements and the positive-sequence reference phasor.
 * @param[in,out] neg Negative-sequence controller state.
 * @param[in] iab Live stationary alpha-beta current in p.u.
 * @param[in] vab Live stationary alpha-beta terminal voltage in p.u. May be null for current-only operation.
 * @param[in] phasor Unit phasor containing sine and cosine of the electrical angle.
 */
GMP_STATIC_INLINE void ctl_attach_neg_inv(inv_neg_ctrl_t* neg, ctl_vector2_t* iab, ctl_vector2_t* vab,
                                          ctl_vector2_t* phasor)
{
    neg->iab = iab;
    neg->vab = vab;
    neg->phasor = phasor;
}

/**
 * @brief Select negative-sequence current control without the outer voltage loop.
 * @param[in,out] neg Negative-sequence controller state.
 */
GMP_STATIC_INLINE void ctl_enable_neg_current_inv(inv_neg_ctrl_t* neg)
{
    neg->flag_enable_negative_current_ctrl = 1;
    neg->flag_enable_negative_voltage_ctrl = 0;
}

/**
 * @brief Enable cascaded negative-sequence voltage and current control.
 * @param[in,out] neg Negative-sequence controller state.
 */
GMP_STATIC_INLINE void ctl_enable_neg_voltage_inv(inv_neg_ctrl_t* neg)
{
    neg->flag_enable_negative_current_ctrl = 1;
    neg->flag_enable_negative_voltage_ctrl = 1;
}

/**
 * @brief Inhibit both loops. The next step zeros the compensation voltage.
 * @param[in,out] neg Negative-sequence controller state.
 */
GMP_STATIC_INLINE void ctl_disable_neg_inv(inv_neg_ctrl_t* neg)
{
    neg->flag_enable_negative_current_ctrl = 0;
    neg->flag_enable_negative_voltage_ctrl = 0;
}

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_DP_INV_NEG_CTRL_

/**
 * @}
 */
