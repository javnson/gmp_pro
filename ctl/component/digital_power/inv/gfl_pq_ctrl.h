/**
 * @file gfl_pq_ctrl.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Grid-following active and reactive power controller.
 * @version 1.0
 * @date 2026-01-11
 *
 * @copyright Copyright GMP(c) 2025
 */

/** 
 * @defgroup CTL_TOPOLOGY_GFL_INV_H_API Three-Phase GFL Inverter Topology API (Header)
 * @{
 * @ingroup CTL_DP_LIB
 * @brief Defines the data structures, control flags, and function interfaces for a
 * comprehensive three-phase inverter, including harmonic compensation, droop control,
 * and multiple operating modes.
 */

#ifndef _FILE_INV_GFL_PQ_CTRL_
#define _FILE_INV_GFL_PQ_CTRL_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

#include <ctl/math_block/gmp_math.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#include <ctl/component/intrinsic/basic/saturation.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>

#include <ctl/component/intrinsic/discrete/discrete_filter.h>
#include <ctl/component/intrinsic/discrete/lead_lag.h>
#include <ctl/component/intrinsic/discrete/proportional_resonant.h>
#include <ctl/component/intrinsic/discrete/signal_generator.h>

#include <ctl/component/digital_power/inv/pll_srf.h>
#include <ctl/component/digital_power/inv/pll_dsogi.h>
#include <ctl/component/digital_power/inv/gfl_core.h>

//////////////////////////////////////////////////////////////////////////
// PQ controller
//

/**
 * @brief P-Q Grid-Following Power Controller.
 * * This controller sits on top of the Current Controller.
 * It regulates Active Power (P) and Reactive Power (Q) by adjusting 
 * the d-axis and q-axis current references.
 * * Topology:
 * P_ref ---(-)--> [PID_P] ----> Id_ref
 * Q_ref ---(-)--> [PID_Q] ----> Iq_ref
 */
typedef struct _tag_gfl_pq_ctrl
{
    //
    // --- Input Interfaces (Pointers) ---
    //
    ctl_vector2_t* vdq_meas; /**< Live d-q voltage measurement in p.u. */
    ctl_vector2_t* idq_meas; /**< Live d-q current measurement in p.u. */

    //
    // --- Output Interface ---
    //
    ctl_vector2_t idq_set_out; /**< Limited d-q current command in p.u. */

    //
    // --- Setpoints (User Settings) ---
    //
    ctl_vector2_t pq_set; /**< Active and reactive power dispatch in p.u. */

    //
    // --- Measurement & State (Read-Only) ---
    //
    ctl_vector2_t pq_meas; /**< RO: Calculated instantaneous Active/Reactive Power. */
    ctrl_gt s_mag_sq; /**< Squared apparent power in p.u. squared. */

    //
    // --- Controllers & Limits ---
    //
    ctl_pid_t pid_p; /**< CTRL: PID for Active Power. Output is Id_ref. */
    ctl_pid_t pid_q; /**< CTRL: PID for Reactive Power. Output is Iq_ref. */

    ctrl_gt max_i2_mag; /**< Squared current magnitude limit in p.u. squared. */

    //
    // --- Control Flags ---
    //
    fast_gt flag_enable; /**< Nonzero enables the control action. */

} gfl_pq_ctrl_t;

/**
 * @brief Initialize the P/Q outer loop in the disabled state and configure the current magnitude bound.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 * @param[in] p_kp Active-loop proportional gain in p.u. current per p.u. power.
 * @param[in] p_ki Active-loop series integral gain in inverse seconds.
 * @param[in] q_kp Reactive-loop proportional gain in p.u. current per p.u. power.
 * @param[in] q_ki Reactive-loop series integral gain in inverse seconds.
 * @param[in] i_out_max Positive d-q current magnitude bound in p.u.
 * @param[in] fs Positive execution rate of this loop in Hz.
 */
void ctl_init_gfl_pq(gfl_pq_ctrl_t* pq, parameter_gt p_kp, parameter_gt p_ki, parameter_gt q_kp, parameter_gt q_ki,
                     parameter_gt i_out_max, parameter_gt fs);

/**
 * @brief Reset both PI states and their d-q current command without changing the P/Q setpoint.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 */
GMP_STATIC_INLINE void ctl_clear_gfl_pq(gfl_pq_ctrl_t* pq)
{
    ctl_clear_pid(&pq->pid_p);
    ctl_clear_pid(&pq->pid_q);

    pq->idq_set_out.dat[phase_d] = 0;
    pq->idq_set_out.dat[phase_q] = 0;
}

/**
 * @brief Set requested active and reactive power for the next outer-loop sample.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 * @param[in] p_ref Active power reference in p.u.
 * @param[in] q_ref Reactive power reference in p.u.
 */
GMP_STATIC_INLINE void ctl_set_gfl_pq_ref(gfl_pq_ctrl_t* pq, ctrl_gt p_ref, ctrl_gt q_ref)
{
    pq->pq_set.dat[0] = p_ref;
    pq->pq_set.dat[1] = q_ref;
}

/**
 * @brief Bind d-q feedback vectors in the same electrical reference frame.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 * @param[in] vdq Live d-q voltage in p.u. in the selected electrical frame.
 * @param[in] idq Live d-q output current in p.u. in the selected electrical frame.
 */
void ctl_attach_gfl_pq(gfl_pq_ctrl_t* pq, ctl_vector2_t* vdq, ctl_vector2_t* idq);

/**
 * @brief Read the GFL core's live d-q feedback through borrowed pointers.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 * @param[in] core GFL core supplying live voltage and current samples in p.u.
 */
void ctl_attach_gfl_pq_to_core(gfl_pq_ctrl_t* pq, gfl_inv_ctrl_t* core);

/**
 * @brief Compute P/Q and, when enabled, generate a bounded d-q current command once per outer-loop tick.
 * @details Measurements and references use the same p.u. base. P = Vd Id + Vq Iq and Q = Vq Id - Vd Iq. Copy
 * idq_set_out to the inner current loop before its next command update.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 */
GMP_STATIC_INLINE void ctl_step_gfl_pq(gfl_pq_ctrl_t* pq)
{
    // Safety check for pointers
    if (!pq->vdq_meas || !pq->idq_meas)
        return;

    // Local variables for readability
    ctrl_gt vd = pq->vdq_meas->dat[phase_d];
    ctrl_gt vq = pq->vdq_meas->dat[phase_q];
    ctrl_gt id = pq->idq_meas->dat[phase_d];
    ctrl_gt iq = pq->idq_meas->dat[phase_q];

    // -----------------------------------------------------------
    // 1. Calculate Instantaneous Power (Per-Unit assumption)
    //    P = vd*id + vq*iq
    //    Q = vq*id - vd*iq  (Standard convention, verify with your grid standard)
    // -----------------------------------------------------------
    // Note: If Vq is strictly regulated to 0 by PLL, P ~= Vd*Id, Q ~= -Vd*Iq

    pq->pq_meas.dat[0] = ctl_mul(vd, id) + ctl_mul(vq, iq); // Active Power P
    pq->pq_meas.dat[1] = ctl_mul(vq, id) - ctl_mul(vd, iq); // Reactive Power Q
    pq->s_mag_sq = ctl_mul(pq->pq_meas.dat[0], pq->pq_meas.dat[0]) +
                   ctl_mul(pq->pq_meas.dat[1], pq->pq_meas.dat[1]);

    // -----------------------------------------------------------
    // 2. Main Control Loop
    // -----------------------------------------------------------
    if (pq->flag_enable)
    {
        // --- Active Power Control (P -> Id) ---
        // Error = Setpoint - Measure
        ctrl_gt p_err = pq->pq_set.dat[0] - pq->pq_meas.dat[0];

        // PID Output is Id reference
        // Source convention: P>0 means discharging to grid.
        pq->idq_set_out.dat[phase_d] = ctl_step_pid_ser(&pq->pid_p, p_err);

        // --- Reactive Power Control (Q -> Iq) ---
        // Error = Setpoint - Measure
        ctrl_gt q_err = pq->pq_set.dat[1] - pq->pq_meas.dat[1];

        // With Q = Vq*Id - Vd*Iq and a locked PLL (Vq ~= 0), positive Q
        // requires negative Iq. Negate the regulator output to preserve
        // negative feedback under this power convention.
        pq->idq_set_out.dat[phase_q] = -ctl_step_pid_ser(&pq->pid_q, q_err);

        // -----------------------------------------------------------
        // 3. Current Limiting (Circular Saturation)
        //    Prevent the reference from exceeding converter capability.
        // -----------------------------------------------------------
        ctrl_gt id_ref = pq->idq_set_out.dat[phase_d];
        ctrl_gt iq_ref = pq->idq_set_out.dat[phase_q];

        ctrl_gt i_mag_sq = ctl_mul(id_ref, id_ref) + ctl_mul(iq_ref, iq_ref);
        ctrl_gt i2_limit = pq->max_i2_mag;

        if (i_mag_sq > i2_limit)
        {
            // Scale both components by the same factor to preserve vector direction.
            ctrl_gt scaler = ctl_sqrt(ctl_div(i2_limit, i_mag_sq));
            pq->idq_set_out.dat[phase_d] = ctl_mul(scaler, id_ref);
            pq->idq_set_out.dat[phase_q] = ctl_mul(scaler, iq_ref);

            // Keep both integrators consistent with the externally limited current vector.
            ctl_pid_clamping_correction_using_real_output(&pq->pid_p, pq->idq_set_out.dat[phase_d]);
            ctl_pid_clamping_correction_using_real_output(&pq->pid_q, -pq->idq_set_out.dat[phase_q]);
        }
    }
    else
    {
        // If disabled, reset integrators and zero output
        pq->idq_set_out.dat[phase_d] = 0;
        pq->idq_set_out.dat[phase_q] = 0;
    }
}

/**
 * @brief Enable PI-based current commands on the next P/Q tick.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 */
GMP_STATIC_INLINE void ctl_enable_gfl_pq_ctrl(gfl_pq_ctrl_t* pq)
{
    pq->flag_enable = 1;
}

/**
 * @brief Disable PI commands. The next valid measurement tick zeros the current request.
 * @param[in,out] pq Power-loop state with its own d-axis and q-axis PI histories.
 */
GMP_STATIC_INLINE void ctl_disable_gfl_pq_ctrl(gfl_pq_ctrl_t* pq)
{
    pq->flag_enable = 0;
    ctl_clear_gfl_pq(pq);
}


/**
 * @}
 */

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_INV_GFL_PQ_CTRL_

