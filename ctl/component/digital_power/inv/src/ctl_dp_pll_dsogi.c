/**
 * @file ctl_dp_pll_dsogi.c
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Dual SOGI positive-sequence voltage extraction and SRF-PLL tracking.
 * @version 1.05
 * @date 2025-08-05
 *
 * @copyright Copyright GMP(c) 2024
 */

#include <ctl/math_block/gmp_math.h>
#include <math.h>

//////////////////////////////////////////////////////////////////////////
// Three Phase PLL

#include <ctl/component/digital_power/inv/pll_dsogi.h>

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
                        parameter_gt bw_pll, parameter_gt k_sogi)
{
    // 1. Initialize the two SOGI blocks
    // Note: They are initialized at the nominal grid frequency (f_base).
    ctl_init_discrete_sogi(&dsogi->sogi_alpha, k_sogi, f_base, f_ctrl);
    ctl_init_discrete_sogi(&dsogi->sogi_beta, k_sogi, f_base, f_ctrl);

    // 2. Initialize the internal SRF-PLL using Auto-Tune
    // Damping ratio for PLL is typically fixed at 0.707
    ctl_init_srf_pll_auto_tune(&dsogi->srf_pll, f_base, f_ctrl, v_mag, bw_pll, 0.707f);

    // 3. Clear internal states
    ctl_vector2_clear(&dsogi->v_pos_seq);
}
