/**
 * @file pll_ddsrf.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Decoupled dual synchronous-frame PLL for unbalanced grid voltages.
 * @version 1.1
 * @date 2025-08-05
 *
 * @copyright Copyright GMP(c) 2025
 */

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/component/intrinsic/discrete/discrete_filter.h>

/**
 * @addtogroup CTL_PLL_API
 * @{
 */

#ifndef _FILE_THREE_PHASE_PLL_DDSRF_H_
#define _FILE_THREE_PHASE_PLL_DDSRF_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

#ifndef CTL_DDSRF_USE_DOUBLE_ANGLE_FORMULA
/** @brief Set to 1 to derive the double-angle phasor algebraically from the PLL phasor. */
#define CTL_DDSRF_USE_DOUBLE_ANGLE_FORMULA (0)
#endif // CTL_DDSRF_USE_DOUBLE_ANGLE_FORMULA

/**
 * @brief Data structure for the Decoupled Double Synchronous Reference Frame (DDSRF) PLL.
 * @details This PLL structure handles unbalanced grid conditions by decoupling the
 * positive and negative sequence components.
 */
typedef struct _tag_ddsrf_pll
{
    //
    // Input Variables
    //
    ctrl_gt e_alpha; /**< Alpha-axis voltage input in p.u. */
    ctrl_gt e_beta; /**< Beta-axis voltage input in p.u. */

    //
    // --- Decoupling Network States ---
    //
    ctl_vector2_t v_pos_raw; /**< Positive-frame voltage before decoupling in p.u. */
    ctl_vector2_t v_neg_raw; /**< Negative-frame voltage before decoupling in p.u. */

    ctl_vector2_t v_pos_dc; /**< Decoupled (Filtered) Positive Sequence Voltage (DC). */
    ctl_vector2_t v_neg_dc; /**< Decoupled (Filtered) Negative Sequence Voltage (DC). */

    //
    // --- Output Variables ---
    //
    ctrl_gt v_pos_mag; /**< Positive-frame d-axis voltage estimate in p.u. */
    ctrl_gt v_neg_mag; /**< Signed d-axis voltage in the negative frame in p.u. Use both axes for magnitude. */

    ctrl_gt theta; /**< Integrated electrical angle in turns, 1.0 == 2*pi rad. */
    ctl_vector2_t phasor; /**< Electrical sine and cosine indexed by phasor_sin and phasor_cos. */
    ctrl_gt freq_pu; /**< Estimated electrical frequency divided by nominal frequency in Hz. */

    //
    // Intermediate Variables
    //
    ctrl_gt e_error; /**< PLL q-axis voltage error in p.u. */

    ctl_vector2_t phasor_2w; /**< Double-angle sine and cosine used for sequence decoupling. */

    //
    // Parameters
    //
    ctrl_gt freq_sf; /**< Electrical turns per tick at nominal frequency. */

    //
    // Internal Controller Objects
    //
    ctl_pid_t pid_pll; /**< PI controller for the phase-locking loop. Output is the frequency deviation. */

    // Four Low-Pass Filters are required for the decoupling network.
    // Cutoff frequency is typically set to freq_grid / sqrt(2).
    ctl_filter_IIR1_t lpf_pos_d; /**< Positive-sequence d-axis voltage filter. */
    ctl_filter_IIR1_t lpf_pos_q; /**< Positive-sequence q-axis voltage filter. */
    ctl_filter_IIR1_t lpf_neg_d; /**< Negative-sequence d-axis voltage filter. */
    ctl_filter_IIR1_t lpf_neg_q; /**< Negative-sequence q-axis voltage filter. */

} ddsrf_pll_t;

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
                        parameter_gt f_ctrl, parameter_gt decoupling_fc);

/**
 * @brief Derive the DDSRF regulator and decoupling filters from the design bandwidth.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 * @param[in] f_base Nominal electrical frequency in Hz.
 * @param[in] f_ctrl Positive PLL execution rate in Hz.
 * @param[in] voltage_mag Expected positive-sequence voltage magnitude in p.u.
 * @param[in] bandwidth_hz Target PLL bandwidth in Hz.
 */
void ctl_init_ddsrf_pll_auto_tune(ddsrf_pll_t* pll, parameter_gt f_base, parameter_gt f_ctrl, parameter_gt voltage_mag,
                                  parameter_gt bandwidth_hz);

/**
 * @brief Reset sequence filters and phase state to zero angle and nominal frequency.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 */
GMP_STATIC_INLINE void ctl_clear_ddsrf_pll(ddsrf_pll_t* pll)
{
    pll->e_alpha = CTL_CTRL_CONST_ZERO;
    pll->e_beta = CTL_CTRL_CONST_ZERO;
    pll->e_error = CTL_CTRL_CONST_ZERO;

    // Reset Angle & Freq
    pll->theta = CTL_CTRL_CONST_ZERO;
    pll->freq_pu = CTL_CTRL_CONST_1; // 1.0 p.u.
    ctl_set_phasor_via_angle(pll->theta, &pll->phasor);

    // Reset Decoupling States
    ctl_vector2_clear(&pll->v_pos_raw);
    ctl_vector2_clear(&pll->v_neg_raw);
    ctl_vector2_clear(&pll->v_pos_dc);
    ctl_vector2_clear(&pll->v_neg_dc);

    // Reset Filters
    ctl_clear_filter_iir1(&pll->lpf_pos_d);
    ctl_clear_filter_iir1(&pll->lpf_pos_q);
    ctl_clear_filter_iir1(&pll->lpf_neg_d);
    ctl_clear_filter_iir1(&pll->lpf_neg_q);

    // Reset PID
    ctl_clear_pid(&pll->pid_pll);

    pll->v_pos_mag = CTL_CTRL_CONST_ZERO;
    pll->v_neg_mag = CTL_CTRL_CONST_ZERO;
}

/**
 * @brief Extract the positive sequence in two rotating frames and advance the electrical angle at f_ctrl.
 * @details The phasor is evaluated at the start of the sample. The returned electrical angle includes the
 * current frequency increment.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 * @param[in] alpha Stationary alpha-axis voltage in p.u.
 * @param[in] beta Stationary beta-axis voltage in p.u.
 * @return Updated electrical angle in turns, 1.0 == 2*pi rad.
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_ddsrf_pll(ddsrf_pll_t* pll, ctrl_gt alpha, ctrl_gt beta)
{
    // Store inputs
    pll->e_alpha = alpha;
    pll->e_beta = beta;

    // Prepare vector for optimized park functions
    ctl_vector2_t v_ab_2;
    v_ab_2.dat[phase_alpha] = alpha;
    v_ab_2.dat[phase_beta] = beta;

    // 1. Update Phasor (Theta -> Sin, Cos)
    ctl_set_phasor_via_angle(pll->theta, &pll->phasor);

    // 2. Calculate 2*Theta Phasor for Decoupling
#if CTL_DDSRF_USE_DOUBLE_ANGLE_FORMULA == 1
    // cos(2x) = cos^2(x) - sin^2(x)
    // sin(2x) = 2*sin(x)*cos(x)
    // Note: Using ctl_mul for fixed-point safety
    ctrl_gt cos_sq = ctl_mul(pll->phasor.dat[phasor_cos], pll->phasor.dat[phasor_cos]);
    ctrl_gt sin_sq = ctl_mul(pll->phasor.dat[phasor_sin], pll->phasor.dat[phasor_sin]);

    pll->phasor_2w.dat[phasor_cos] = cos_sq - sin_sq;
    pll->phasor_2w.dat[phasor_sin] =
        ctl_mul2(ctl_mul(pll->phasor.dat[phasor_sin], pll->phasor.dat[phasor_cos]));

#else
    // calculate directly.
    ctl_set_phasor_via_angle(ctl_mul2(pll->theta), &pll->phasor_2w);

#endif //CTL_DDSRF_USE_DOUBLE_ANGLE_FORMULA

    ctrl_gt cos_2theta = pll->phasor_2w.dat[phasor_cos];
    ctrl_gt sin_2theta = pll->phasor_2w.dat[phasor_sin];

    // 3. Raw Transformation (Coupled)
    // Positive Sequence Frame (+omega)
    ctl_ct_park2(&v_ab_2, &pll->phasor, &pll->v_pos_raw);

    // Negative Sequence Frame (-omega)
    ctl_ct_park2_neg(&v_ab_2, &pll->phasor, &pll->v_neg_raw);

    // 4. Decoupling Network Calculation
    // Use the *filtered DC values* from the previous step to cancel the *current raw ripple*

    // --- Decouple Positive Sequence ---
    // Remove V_neg component which appears as V_neg_dc * e^(-j2theta)
    // d_pos* = d_pos_raw - (d_neg_dc * cos2t + q_neg_dc * sin2t)
    // q_pos* = q_pos_raw - (q_neg_dc * cos2t - d_neg_dc * sin2t)

    ctrl_gt term_p1 = ctl_mul(pll->v_neg_dc.dat[phase_d], cos_2theta);
    ctrl_gt term_p2 = ctl_mul(pll->v_neg_dc.dat[phase_q], sin_2theta);

    ctrl_gt term_p3 = ctl_mul(pll->v_neg_dc.dat[phase_q], cos_2theta);
    ctrl_gt term_p4 = ctl_mul(pll->v_neg_dc.dat[phase_d], sin_2theta);

    ctrl_gt v_pos_d_decoupled = pll->v_pos_raw.dat[phase_d] - (term_p1 + term_p2);
    ctrl_gt v_pos_q_decoupled = pll->v_pos_raw.dat[phase_q] - (term_p3 - term_p4);

    // --- Decouple Negative Sequence ---
    // Remove V_pos component which appears as V_pos_dc * e^(+j2theta)
    // d_neg* = d_neg_raw - (d_pos_dc * cos2t - q_pos_dc * sin2t)
    // q_neg* = q_neg_raw - (q_pos_dc * cos2t + d_pos_dc * sin2t)

    ctrl_gt term_n1 = ctl_mul(pll->v_pos_dc.dat[phase_d], cos_2theta);
    ctrl_gt term_n2 = ctl_mul(pll->v_pos_dc.dat[phase_q], sin_2theta);

    ctrl_gt term_n3 = ctl_mul(pll->v_pos_dc.dat[phase_q], cos_2theta);
    ctrl_gt term_n4 = ctl_mul(pll->v_pos_dc.dat[phase_d], sin_2theta);

    ctrl_gt v_neg_d_decoupled = pll->v_neg_raw.dat[phase_d] - (term_n1 - term_n2);
    ctrl_gt v_neg_q_decoupled = pll->v_neg_raw.dat[phase_q] - (term_n3 + term_n4);

    // 5. Low Pass Filtering (Extract DC)
    pll->v_pos_dc.dat[phase_d] = ctl_step_filter_iir1(&pll->lpf_pos_d, v_pos_d_decoupled);
    pll->v_pos_dc.dat[phase_q] = ctl_step_filter_iir1(&pll->lpf_pos_q, v_pos_q_decoupled);

    pll->v_neg_dc.dat[phase_d] = ctl_step_filter_iir1(&pll->lpf_neg_d, v_neg_d_decoupled);
    pll->v_neg_dc.dat[phase_q] = ctl_step_filter_iir1(&pll->lpf_neg_q, v_neg_q_decoupled);

    // 6. Loop Control (PI on Positive Q-Axis)
    // Error signal is the decoupled positive sequence q-axis voltage
    pll->e_error = pll->v_pos_dc.dat[phase_q];

    ctl_step_pid_par(&pll->pid_pll, pll->e_error);

    // 7. Update Frequency and Angle
    pll->freq_pu = CTL_CTRL_CONST_1 + pll->pid_pll.out;

    // theta = theta + freq * Ts_gain
    pll->theta += ctl_mul(pll->freq_pu, pll->freq_sf);
    pll->theta = ctrl_mod_1(pll->theta); // Wrap [0, 1.0]

    // These legacy fields expose signed d-axis projections. For either magnitude, use both DC axes.
    pll->v_pos_mag = pll->v_pos_dc.dat[phase_d];
    pll->v_neg_mag = pll->v_neg_dc.dat[phase_d];

    return pll->theta;
}

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_THREE_PHASE_PLL_DDSRF_H_

/**
 * @}
 */
