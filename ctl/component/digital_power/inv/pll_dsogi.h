/**
 * @file pll_dsogi.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Dual SOGI positive-sequence voltage extraction and SRF-PLL tracking.
 * @version 1.1
 * @date 2025-08-05
 *
 * @copyright Copyright GMP(c) 2025
 */

/**
 * @addtogroup CTL_PLL_API
 * @{
 */


#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/discrete/discrete_sogi.h>
#include <ctl/component/digital_power/inv/pll_srf.h>


#ifndef _FILE_THREE_PHASE_PLL_DSOGI_H_
#define _FILE_THREE_PHASE_PLL_DSOGI_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus


/**
 * @brief Data structure for the DSOGI-PLL controller.
 * @details This structure combines two SOGI blocks (for alpha and beta axes)
 * and an SRF-PLL to perform robust grid synchronization under distorted or
 * unbalanced grid conditions.
 */
typedef struct _tag_dsogi_pll
{
    //
    // Internal SOGI blocks
    //
    discrete_sogi_t sogi_alpha; /**< SOGI filter for the Alpha axis. */
    discrete_sogi_t sogi_beta; /**< SOGI filter for the Beta axis. */

    //
    // Internal SRF-PLL block
    //
    srf_pll_t srf_pll; /**< The standard SRF-PLL instance. */

    //
    // Intermediate Variables (Output of PNSC)
    //
    vector2_gt v_pos_seq; /**< Positive-sequence stationary voltage in p.u. */

} dsogi_pll_t;

/**
 * @brief Initialize the two stationary-frame SOGIs and the downstream SRF-PLL.
 * @param[in,out] dsogi SOGI and downstream PLL state for one terminal.
 * @param[in] f_base Nominal electrical frequency in Hz.
 * @param[in] f_ctrl Positive PLL execution rate in Hz.
 * @param[in] v_mag Expected positive-sequence voltage magnitude in p.u.
 * @param[in] bw_pll Target PLL bandwidth in Hz.
 * @param[in] k_sogi Dimensionless SOGI damping gain.
 */
void ctl_init_dsogi_pll(dsogi_pll_t* dsogi, parameter_gt f_base, parameter_gt f_ctrl, parameter_gt v_mag,
                        parameter_gt bw_pll, parameter_gt k_sogi);

/**
 * @brief Reset the SOGI filters and the positive-sequence PLL.
 * @param[in,out] dsogi SOGI and downstream PLL state for one terminal.
 */
GMP_STATIC_INLINE void ctl_clear_dsogi_pll(dsogi_pll_t* dsogi)
{
    ctl_clear_discrete_sogi(&dsogi->sogi_alpha);
    ctl_clear_discrete_sogi(&dsogi->sogi_beta);
    ctl_clear_pll_3ph(&dsogi->srf_pll);
    ctl_vector2_clear(&dsogi->v_pos_seq);
}

/**
 * @brief Extract positive-sequence voltage and step the SRF-PLL once at f_ctrl.
 * @details Feed simultaneous stationary voltage samples. The downstream SRF-PLL returns its angle after the
 * frequency increment.
 * @param[in,out] dsogi SOGI and downstream PLL state for one terminal.
 * @param[in] alpha Stationary alpha-axis voltage in p.u.
 * @param[in] beta Stationary beta-axis voltage in p.u.
 * @return Updated electrical angle in turns, 1.0 == 2*pi rad.
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_dsogi_pll(dsogi_pll_t* dsogi, ctrl_gt alpha, ctrl_gt beta)
{
    ctrl_gt v_alpha_p, v_alpha_q; // Alpha axis: In-phase & Quadrature
    ctrl_gt v_beta_p, v_beta_q;   // Beta axis:  In-phase & Quadrature

    // ---------------------------------------------------------
    // Step 1: Run SOGI Filters
    // ---------------------------------------------------------
    ctl_step_discrete_sogi(&dsogi->sogi_alpha, alpha);
    ctl_step_discrete_sogi(&dsogi->sogi_beta, beta);

    // Retrieve filtered signals
    // p = prime (in-phase/direct), q = quadrature (90 deg lag)
    v_alpha_p = ctl_get_discrete_sogi_ds(&dsogi->sogi_alpha);
    v_alpha_q = ctl_get_discrete_sogi_qs(&dsogi->sogi_alpha);

    v_beta_p = ctl_get_discrete_sogi_ds(&dsogi->sogi_beta);
    v_beta_q = ctl_get_discrete_sogi_qs(&dsogi->sogi_beta);

    // ---------------------------------------------------------
    // Step 2: Positive Sequence Calculation (PNSC)
    // Formula:
    // v_alpha+ = 0.5 * (v_alpha' - q * v_beta')
    // v_beta+  = 0.5 * (q * v_alpha' + v_beta')
    // ---------------------------------------------------------

    // v_pos_alpha = 0.5 * (v_alpha_p - v_beta_q)
    dsogi->v_pos_seq.dat[phase_alpha] = ctl_div2(v_alpha_p - v_beta_q);

    // v_pos_beta  = 0.5 * (v_alpha_q + v_beta_p)
    dsogi->v_pos_seq.dat[phase_beta] = ctl_div2(v_alpha_q + v_beta_p);

    // ---------------------------------------------------------
    // Step 3: Run SRF-PLL with Positive Sequence Voltage
    // ---------------------------------------------------------
    return ctl_step_pll_3ph(&dsogi->srf_pll, dsogi->v_pos_seq.dat[phase_alpha], dsogi->v_pos_seq.dat[phase_beta]);
}

/**
 * @}
 */

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_THREE_PHASE_PLL_DSOGI_H_


