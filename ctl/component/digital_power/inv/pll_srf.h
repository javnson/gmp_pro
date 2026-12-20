/**
 * @file pll_srf.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Three-phase synchronous-frame PLL and frequency estimation.
 * @version 1.1
 * @date 2025-08-05
 *
 * @copyright Copyright GMP(c) 2025
 */

/**
 * @defgroup CTL_PLL_API Phase-Locked Loop (PLL) API
 * @{
 * @ingroup CTL_DP_LIB
 * @brief A standard three-phase SRF-PLL for grid synchronization.
 */

#ifndef _FILE_THREE_PHASE_PLL_H_
#define _FILE_THREE_PHASE_PLL_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/component/intrinsic/discrete/discrete_sogi.h>
#include <ctl/math_block/coordinate/coord_trans.h>

/**
 * @brief Data structure for the three-phase PLL controller.
 */
typedef struct _tag_srf_pll_3ph
{
    //
    // Input Variables
    //
    vector2_gt e_ab; /**< Stationary alpha-beta input voltage in p.u. */

    //
    // Output Variables
    //
    ctrl_gt theta; /**< Integrated electrical angle in turns, 1.0 == 2*pi rad. */
    ctl_vector2_t phasor; /**< Electrical sine and cosine indexed by phasor_sin and phasor_cos. */
    ctrl_gt freq_pu; /**< Estimated electrical frequency divided by nominal frequency in Hz. */
    ctrl_gt v_mag; /**< Estimated d-axis grid voltage in p.u. */

    //
    // Intermediate Variables
    //
    ctrl_gt e_error; /**< PLL q-axis voltage error in p.u. */

    //
    // Parameters
    //
    ctrl_gt freq_sf; /**< Electrical turns per tick at nominal frequency. */

    //
    // Internal Controller Objects
    //
    ctl_pid_t pid_pll; /**< PI controller for the phase-locking loop. Output is the frequency deviation. */

} srf_pll_t;

/**
 * @brief Configure the SRF-PLL with proportional gain and integral and derivative times.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 * @param[in] f_base Nominal electrical frequency in Hz.
 * @param[in] pid_kp PLL proportional gain in p.u. frequency per p.u. voltage.
 * @param[in] pid_Ti Integral time in seconds.
 * @param[in] pid_Td Derivative time in seconds.
 * @param[in] f_ctrl Positive PLL execution rate in Hz.
 */
void ctl_init_sfr_pll_T(srf_pll_t* pll, parameter_gt f_base, parameter_gt pid_kp, parameter_gt pid_Ti,
                        parameter_gt pid_Td, parameter_gt f_ctrl);

/**
 * @brief Configure the SRF-PLL with explicit proportional, integral and derivative gains.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 * @param[in] f_base Nominal electrical frequency in Hz.
 * @param[in] pid_kp PLL proportional gain in p.u. frequency per p.u. voltage.
 * @param[in] pid_ki PLL integral gain per second.
 * @param[in] pid_kd PLL derivative gain in seconds.
 * @param[in] f_ctrl Positive PLL execution rate in Hz.
 */
void ctl_init_sfr_pll(srf_pll_t* pll, parameter_gt f_base, parameter_gt pid_kp, parameter_gt pid_ki,
                      parameter_gt pid_kd, parameter_gt f_ctrl);

/**
 * @brief Design the SRF-PLL from operating voltage, target bandwidth and damping ratio.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 * @param[in] f_base Nominal electrical frequency in Hz.
 * @param[in] f_ctrl Positive PLL execution rate in Hz.
 * @param[in] voltage_mag Expected positive-sequence voltage magnitude in p.u.
 * @param[in] bandwidth_hz Target PLL bandwidth in Hz.
 * @param[in] damping_factor Dimensionless PLL damping ratio.
 */
void ctl_init_srf_pll_auto_tune(srf_pll_t* pll, parameter_gt f_base, parameter_gt f_ctrl, parameter_gt voltage_mag,
                                parameter_gt bandwidth_hz, parameter_gt damping_factor);

/**
 * @brief Restore zero angle, unit frequency and a cleared loop regulator.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 */
GMP_STATIC_INLINE void ctl_clear_pll_3ph(srf_pll_t* pll)
{
    ctl_vector2_clear(&pll->e_ab);

    pll->e_error = CTL_CTRL_CONST_ZERO;
    pll->theta = CTL_CTRL_CONST_ZERO;
    pll->v_mag = CTL_CTRL_CONST_ZERO;

    // Initialize frequency to nominal (1.0 p.u.).
    pll->freq_pu = CTL_CTRL_CONST_1;

    // Update the phasor based on the cleared angle.
    ctl_set_phasor_via_angle(pll->theta, &pll->phasor);

    // Clear the PI controller states.
    ctl_clear_pid(&pll->pid_pll);
}

/**
 * @brief Use the measured q-axis voltage error to update frequency and electrical phase once at f_ctrl.
 * @details The stored phasor uses the previous angle for Park transformation. The return value is the angle
 * after this sample's frequency increment.
 * @param[in,out] pll PLL state, frequency estimate and electrical phase accumulator.
 * @param[in] alpha Stationary alpha-axis voltage in p.u.
 * @param[in] beta Stationary beta-axis voltage in p.u.
 * @return Updated electrical angle in turns, 1.0 == 2*pi rad.
 */
GMP_STATIC_INLINE ctrl_gt ctl_step_pll_3ph(srf_pll_t* pll, ctrl_gt alpha, ctrl_gt beta)
{
    // Store input variables for monitoring.
    ctl_vector2_t vdq_temp;
    pll->e_ab.dat[phase_alpha] = alpha;
    pll->e_ab.dat[phase_beta] = beta;

    // 1. Generate the phasor {sin(theta), cos(theta)} from the current angle estimate.
    ctl_set_phasor_via_angle(pll->theta, &pll->phasor);

    // 2. Perform Park transform to get the q-axis voltage (error signal).
    // Vq = -Valpha * sin(theta) + Vbeta * cos(theta)
    ctl_ct_park2(&pll->e_ab, &pll->phasor, &vdq_temp);
    pll->e_error = vdq_temp.dat[phase_q];
    pll->v_mag = vdq_temp.dat[phase_d];

    // 3. Step the PI controller with the error signal to get the frequency deviation.
    ctl_step_pid_par(&pll->pid_pll, pll->e_error);

    // 4. Update the estimated frequency (nominal frequency + deviation).
    pll->freq_pu = CTL_CTRL_CONST_1 + pll->pid_pll.out;

    // 5. Integrate the frequency to update the angle (VCO - Voltage Controlled Oscillator).
    pll->theta += ctl_mul(pll->freq_pu, pll->freq_sf);
    pll->theta = ctrl_mod_1(pll->theta); // Wrap angle between 0 and 1.0.

    return pll->theta;
}


#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_THREE_PHASE_PLL_H_

/**
 * @}
 */
