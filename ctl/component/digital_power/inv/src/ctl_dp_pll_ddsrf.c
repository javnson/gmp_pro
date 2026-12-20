/**
 * @file ctl_dp_pll_ddsrf.c
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Decoupled dual synchronous-frame PLL for unbalanced grid voltages.
 * @version 1.05
 * @date 2025-08-05
 *
 * @copyright Copyright GMP(c) 2024
 */

#include <ctl/math_block/gmp_math.h>
#include <math.h>

//////////////////////////////////////////////////////////////////////////
// Three Phase PLL

#include <ctl/component/digital_power/inv/pll_ddsrf.h>

/**
 * @brief Initialize both rotating frames, decoupling filters and the PLL regulator.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 * @param[in] f_base Nominal electrical frequency in Hz.
 * @param[in] pid_kp PLL proportional gain in p.u. frequency per p.u. voltage.
 * @param[in] pid_ki PLL integral gain per second.
 * @param[in] f_ctrl Positive PLL execution rate in Hz.
 * @param[in] decoupling_fc Cutoff frequency of the sequence decoupling filters in Hz.
 */
void ctl_init_ddsrf_pll(ddsrf_pll_t* pll, parameter_gt f_base, parameter_gt pid_kp, parameter_gt pid_ki,
                        parameter_gt f_ctrl, parameter_gt decoupling_fc)
{
    // Clear State
    ctl_clear_ddsrf_pll(pll);

    // Init Frequency Scaling Factor
    pll->freq_sf = real2ctrl(f_base / f_ctrl);

    // Init PID
    ctl_init_pid(&pll->pid_pll, pid_kp, pid_ki, 0, f_ctrl);

    // Init Decoupling LPFs
    ctl_init_filter_iir1_lpf(&pll->lpf_pos_d, f_ctrl, decoupling_fc);
    ctl_init_filter_iir1_lpf(&pll->lpf_pos_q, f_ctrl, decoupling_fc);
    ctl_init_filter_iir1_lpf(&pll->lpf_neg_d, f_ctrl, decoupling_fc);
    ctl_init_filter_iir1_lpf(&pll->lpf_neg_q, f_ctrl, decoupling_fc);
}

/**
 * @brief Derive the DDSRF regulator and decoupling filters from the design bandwidth.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 * @param[in] f_base Nominal electrical frequency in Hz.
 * @param[in] f_ctrl Positive PLL execution rate in Hz.
 * @param[in] voltage_mag Expected positive-sequence voltage magnitude in p.u.
 * @param[in] bandwidth_hz Target PLL bandwidth in Hz.
 */
void ctl_init_ddsrf_pll_auto_tune(ddsrf_pll_t* pll, parameter_gt f_base, parameter_gt f_ctrl, parameter_gt voltage_mag,
                                  parameter_gt bandwidth_hz)
{
    // 1. Calculate Loop Gains (Same as SRF-PLL)
    parameter_gt omega_n = CTL_PARAM_CONST_2PI * bandwidth_hz;
    parameter_gt loop_gain_constant = CTL_PARAM_CONST_2PI * voltage_mag * f_base;

    if (loop_gain_constant < 0.0001f)
        loop_gain_constant = 0.0001f;

    parameter_gt damping = 0.707f;
    parameter_gt kp = (2.0f * damping * omega_n) / loop_gain_constant;
    parameter_gt ki = (omega_n * omega_n) / loop_gain_constant;

    // 2. Set Decoupling Bandwidth
    // Optimal is usually freq_grid / sqrt(2)
    parameter_gt decoupling_fc = f_base / 1.414f;

    // 3. Initialize
    ctl_init_ddsrf_pll(pll, f_base, kp, ki, f_ctrl, decoupling_fc);
}
