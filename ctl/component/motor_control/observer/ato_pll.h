/**
 * @file ato_pll.h
 * @brief Implements an industrial Angle Tracking Observer (Closed-loop PLL).
 * @details Extracts noise-free velocity and position from phase error signals.
 * The input error is expressed in electrical revolutions (1.0 PU = 2*pi rad),
 * the speed output is normalized by `omega_base`, and the angle output is in
 * electrical revolutions modulo one. The auto-tuner supplies continuous-time
 * PI gains; `ctl_init_pid()` discretizes the integral gain exactly once.
 * Un-nested, pure mathematical engine utilizing standard PID components.
 *
 * @version 1.3
 * @date 2024-10-27
 */

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>

#ifndef _FILE_ATO_PLL_H_
#define _FILE_ATO_PLL_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/*---------------------------------------------------------------------------*/
/* Angle Tracking Observer (Software PLL)                                    */
/*---------------------------------------------------------------------------*/

/**
 * @brief Ato PLL data and operating state.
 */
typedef struct _tag_ato_pll_t
{
    // --- Core Sub-modules ---
    ctl_pid_t pi_ctrl; //!< Standard PID controller for tracking loop.

    // --- Scale Factors ---
    ctrl_gt sf_w_to_angle; //!< Scale factor: integrates PU speed to PU angle (W_base * Ts / 2*PI).

    // --- Output States (PU) ---
    ctrl_gt elec_angle_pu; //!< Estimated electrical angle (0.0 ~ 1.0 PU).
    ctrl_gt elec_speed_pu; //!< Estimated electrical speed (PU, 1.0 = W_base).

} ctl_ato_pll_t;

/**
 * @brief Auto-tunes and initializes the Angle Tracking Observer.
 * @param[out] pll ATO instance.
 * @param[in] bandwidth_hz Closed-loop natural-frequency target in Hz.
 * @param[in] damping_ratio Second-order damping ratio (normally 0.7 to 1.0).
 * @param[in] omega_base Electrical angular-speed base in rad/s.
 * @param[in] fs Execution rate in Hz.
 * @param[in] spd_limit_max Maximum electrical speed in PU.
 * @param[in] spd_limit_min Minimum electrical speed in PU.
 */
void ctl_init_ato_pll(ctl_ato_pll_t* pll, parameter_gt bandwidth_hz, parameter_gt damping_ratio,
                      parameter_gt omega_base, parameter_gt fs, parameter_gt spd_limit_max, parameter_gt spd_limit_min);

/**
 * @brief Clears the internal states of the PLL.
 * @param[in,out] pll Ato PLL instance.
 */
GMP_STATIC_INLINE void ctl_clear_ato_pll(ctl_ato_pll_t* pll)
{
    ctl_clear_pid(&pll->pi_ctrl);
    pll->elec_angle_pu = CTL_CTRL_CONST_ZERO;
    pll->elec_speed_pu = CTL_CTRL_CONST_ZERO;
}

/**
 * @brief Dynamically updates the PLL tracking gains (Gain Scheduling API).
 * @details Allows outer loops to adjust PLL bandwidth based on speed for robustness.
 * @param[in,out] pll Ato PLL instance.
 * @param[in] kp_pu_new Updated proportional gain on the tracking loop base.
 * @param[in] ki_pu_new Updated integral gain on the tracking loop base.
 */
GMP_STATIC_INLINE void ctl_set_ato_pll_gains(ctl_ato_pll_t* pll, ctrl_gt kp_pu_new, ctrl_gt ki_pu_new)
{
    pll->pi_ctrl.kp = kp_pu_new;
    pll->pi_ctrl.ki = ki_pu_new;
}

/**
 * @brief Forces the PLL angle and speed to specific values (Bumpless start).
 * @param[in,out] pll Ato PLL instance.
 * @param[in] angle_pu Electrical angle in turns, 1.0 == 2*pi rad.
 * @param[in] speed_pu Speed in p.u.
 */
GMP_STATIC_INLINE void ctl_sync_ato_pll(ctl_ato_pll_t* pll, ctrl_gt angle_pu, ctrl_gt speed_pu)
{
    pll->elec_angle_pu = angle_pu;
    pll->elec_speed_pu = speed_pu;
    pll->pi_ctrl.i_term = speed_pu; // reset integral
}

/**
 * @brief Executes one step of the Angle Tracking Observer.
 * @param[in,out] pll Ato PLL instance.
 * @param[in] phase_err Phase tracking error.
 */
GMP_STATIC_INLINE void ctl_step_ato_pll(ctl_ato_pll_t* pll, ctrl_gt phase_err)
{
    // 1. Closed-Loop Tracking (Standard PI Controller -> Generates Speed)
    // Saturations and anti-windup are automatically handled by ctl_step_pid_par
    pll->elec_speed_pu = ctl_step_pid_par(&pll->pi_ctrl, phase_err);

    // 2. Integration (Speed -> Generates Angle)
    pll->elec_angle_pu += ctl_mul(pll->elec_speed_pu, pll->sf_w_to_angle);

    // 3. Fast, branchless angle wrapping
    pll->elec_angle_pu = ctrl_mod_1(pll->elec_angle_pu);
}

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_ATO_PLL_H_
