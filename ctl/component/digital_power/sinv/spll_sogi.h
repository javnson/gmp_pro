/**
 * @file spll_sogi.h
 * @author javnson (javnson@zju.edu.cn)
 * @brief Implements a Single-Phase Phase-Locked Loop (SPLL) using a Second-Order Generalized Integrator (SOGI).
 * @version 1.05
 * @date 2025-05-28
 *
 * @copyright Copyright (c) 2025
 *
 */

#ifndef _FILE_SINGLE_PHASE_PLL_H_
#define _FILE_SINGLE_PHASE_PLL_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/interface/interface_base.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/component/intrinsic/discrete/discrete_filter.h>
#include <ctl/component/intrinsic/discrete/discrete_sogi.h>
#include <ctl/math_block/coordinate/coord_trans.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @defgroup spll_api Single Phase PLL API
 * @brief A Phase-Locked Loop for single-phase grid synchronization.
 * @details This file provides an implementation of a SOGI-based PLL, which is a robust method
 * for tracking the phase and frequency of a single-phase AC signal. It is commonly used
 * in grid-tied applications like PFC rectifiers and inverters.
 *
 * The PLL operates as follows:
 * 1.  A Second-Order Generalized Integrator (SOGI) takes the single-phase input and
 * generates a pair of orthogonal @f((\alpha -\beta)@f) signals.
 * 2.  A Park transform converts these @f((\alpha -\beta)@f) signals into a rotating d-q frame using the
 * PLL's estimated phase angle.
 * 3.  A PI controller acts as a loop filter, driving the q-component of the transformed
 * signal to zero.
 * 4.  A Voltage-Controlled Oscillator (VCO) integrates the output of the loop filter to
 * generate the estimated frequency and phase, which closes the loop.
 * @{
 * @ingroup CTL_DP_LIB
 */

/**
 * @brief Data structure for the Single-Phase PLL controller.
 */
typedef struct _tag_single_phase_pll
{
    /*-- Outputs --*/
    ctrl_gt frequency; /**< Estimated grid frequency in per-unit (1.0 = nominal frequency). */
    ctrl_gt theta;     /**< Electrical phase in turns, 1.0 == 2*pi rad. */
    vector2_gt phasor; /**< Sine and cosine evaluated before advancing the phase. */
    ctrl_gt v_mag;     /**< Signed d-axis voltage in p.u., equal to the peak estimate at lock. */

    /*-- Internal Variables --*/
    vector2_gt uab;     /**< Alpha-Beta voltage (SOGI output) */
    vector2_gt udq;     /**< Rotating-frame voltage in p.u. at the previous electrical phase. */
    ctrl_gt freq_error; /**< PI correction in p.u. of nominal grid frequency. */

    /*-- Parameters --*/
    ctrl_gt freq_sf; /**< Electrical turns per sample at nominal frequency, fg/fs. */

    /*-- Submodules --*/
    discrete_sogi_t sogi;            /**< The SOGI-based orthogonal signal generator. */
    ctl_pid_t spll_ctrl;             /**< The PI controller that acts as the loop filter. */
    ctl_low_pass_filter_t filter_uq; /**< Low-pass filter for the q-axis component to reduce harmonics. */

} ctl_single_phase_pll, spll_sogi_t; /**< Alias for the single-phase SOGI PLL state. */

/**
 * @brief Initializes the Single-Phase PLL module.
 * @param[out] spll Pointer to the Single-Phase PLL instance.
 * @param[in] gain PI gain in p.u. frequency correction per p.u. quadrature voltage.
 * @param[in] ki Series PI integral gain in inverse seconds.
 * @param[in] fc Cutoff frequency (Hz) for the q-axis low-pass filter.
 * @param[in] fg Nominal grid frequency (e.g., 50 or 60 Hz).
 * @param[in] fs Controller execution frequency (Hz).
 */
void ctl_init_single_phase_pll(ctl_single_phase_pll* spll, parameter_gt gain, parameter_gt ki, parameter_gt fc,
                               parameter_gt fg, parameter_gt fs);

/**
 * @brief Initializes the Single-Phase PLL module.
 * @param[out] spll Pointer to the Single-Phase PLL instance.
 * @param[in] gain PI gain in p.u. frequency correction per p.u. quadrature voltage.
 * @param[in] Ti Integral time constant (s) for the PLL's PI loop filter.
 * @param[in] fc Cutoff frequency (Hz) for the q-axis low-pass filter.
 * @param[in] fg Nominal grid frequency (e.g., 50 or 60 Hz).
 * @param[in] fs Controller execution frequency (Hz).
 */
void ctl_init_single_phase_pll_T(ctl_single_phase_pll* spll, parameter_gt gain, parameter_gt Ti, parameter_gt fc,
                                 parameter_gt fg, parameter_gt fs);

/**
 * @brief Clears the internal states of the PLL.
 * @details Resets the SOGI, filters, and phase angle to a known initial state.
 * @param[in,out] spll Pointer to the Single-Phase PLL instance.
 */
GMP_STATIC_INLINE void ctl_clear_single_phase_pll(ctl_single_phase_pll* spll)
{
    ctl_clear_lowpass_filter(&spll->filter_uq);
    ctl_clear_discrete_sogi(&spll->sogi);
    ctl_clear_pid(&spll->spll_ctrl);

    spll->theta = CTL_CTRL_CONST_ZERO;
    spll->frequency = CTL_CTRL_CONST_1;
    spll->freq_error = CTL_CTRL_CONST_ZERO;
    spll->v_mag = CTL_CTRL_CONST_ZERO;
    ctl_vector2_clear(&spll->uab);
    ctl_vector2_clear(&spll->udq);
    ctl_set_phasor_via_angle(spll->theta, &spll->phasor);
}

/**
 * @brief Update the single-phase PLL once per voltage sample at fs.
 * @details The Park transform uses the phase at the start of the tick. The PI corrects frequency in p.u.
 * of fg. The final angle advances by frequency times fg/fs in turns, 1.0 == 2*pi rad.
 * The stored phasor still represents the start of the tick.
 * @param[in,out] spll Pointer to the Single-Phase PLL instance.
 * @param[in] ac_input Instantaneous terminal voltage in p.u. at the PLL sample rate.
 */
GMP_STATIC_INLINE void ctl_step_single_phase_pll(ctl_single_phase_pll* spll, ctrl_gt ac_input)
{
    // 1. Orthogonal Signal Generation using SOGI
    // SOGI generates v_alpha (in-phase) and v_beta (quadrature, 90 deg lag)
    ctl_step_discrete_sogi(&spll->sogi, ac_input);

    // 2. Park Transform from stationary \alpha - \beta to rotating d-q frame
    // For a sine input, D(s) is sin(theta) and the lagging Q(s) is
    // -cos(theta).  Park.h expects [alpha,beta] = [cos(theta),sin(theta)].
    spll->uab.dat[phase_alpha] = -ctl_get_discrete_sogi_qs(&spll->sogi);
    spll->uab.dat[phase_beta] = ctl_get_discrete_sogi_ds(&spll->sogi);

    // 3. Update the phasor (sin/cos) for the next iteration's Park transform.
    ctl_set_phasor_via_angle(spll->theta, &spll->phasor);

    // 4. Park Transform (AlphaBeta -> DQ)
    // We want to lock to the Alpha axis (Input Voltage Vector).
    // In a locked system:
    // Vd = Valpha*cos + Vbeta*sin  --> Magnitude
    // Vq = -Valpha*sin + Vbeta*cos --> Error (to be driven to 0)
    ctl_ct_park2(&spll->uab, &spll->phasor, &spll->udq);

    // When Vq is regulated to 0, Vd represents the full vector magnitude.
    spll->v_mag = spll->udq.dat[phase_d];

    // 5. Loop Filter: PI controller drives the q-axis component (phase error) to zero.
    ctl_step_lowpass_filter(&spll->filter_uq, spll->udq.dat[phase_q]);
    spll->freq_error = ctl_step_pid_ser(&spll->spll_ctrl, ctl_get_lowpass_filter_result(&spll->filter_uq));

    // 6. Voltage-Controlled Oscillator (VCO)
    // The nominal frequency (1.0 p.u.) is adjusted by the error from the loop filter.
    spll->frequency = CTL_CTRL_CONST_1 + spll->freq_error;

    // Integrate the frequency to get the new phase angle, and warp.
    spll->theta = ctrl_mod_1(spll->theta + ctl_mul(spll->frequency, spll->freq_sf));
}

/**
 * @brief Gets the filtered q-axis component, which represents the phase error.
 * @param[in] spll Pointer to the Single-Phase PLL instance.
 * @return The filtered phase error signal (udq.q).
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_spll_error_fbk(ctl_single_phase_pll* spll)
{
    return ctl_get_lowpass_filter_result(&spll->filter_uq);
}

/** @} */ // end of spll_api group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_SINGLE_PHASE_PLL_H_
