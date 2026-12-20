/**
 * @file ipm_fw_distributor.h
 * @brief Fixed-angle IPM current distribution with voltage feedback.
 * @details The selected d-to-q angle is in electrical radians. The signed current multiplies both
 * trigonometric components. An angle of pi/2 therefore gives zero d current for either sign of the request.
 * Update once per current-control sample at fs Hz.
 *
 * @version 0.1
 * @date 2024-10-25
 *
 */

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>


#ifndef _FILE_CONST_CURRENT_DISTRIBUTOR_H_
#define _FILE_CONST_CURRENT_DISTRIBUTOR_H_


#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @defgroup CONST_CURRENT_DISTRIBUTOR Fixed-angle IPM current distribution
 * @brief Map signed current to d and q references with optional field weakening.
 * @details The feedback amplitude is the Euclidean norm of the d and q voltages divided by the voltage base.
 * The series PI uses a positive excess over the voltage limit to increase the weakening angle. The selected
 * d-to-q angle is in electrical radians. The signed current multiplies both trigonometric components. An
 * angle of pi/2 therefore gives zero d current for either sign of the request.
 * @{
 */

//================================================================================
// Type Defines & Macros
//================================================================================

/**
 * @brief Initialization parameters for the Constant Angle Current Distributor.
 * @details Use the controller parameter type for offline gains, limits and base values.
 */
typedef struct _tag_const_distributor_init
{
    parameter_gt fs; /**< Control loop execution frequency (Hz). */
    parameter_gt v_lim; /**< Absolute voltage limit for FW intervention (V). */
    parameter_gt v_base; /**< Base voltage for per-unit conversion (V). */

    parameter_gt kp_fw; /**< Series proportional gain in radians per pu voltage error. */
    parameter_gt ki_fw; /**< Series integral rate in inverse seconds. */
    parameter_gt alpha_lim_fw; /**< Upper bound on the total electrical angle in radians. */

    parameter_gt alpha_const; /**< Electrical angle for nonnegative signed current (rad). */
    parameter_gt alpha_neg_torque; /**< Electrical angle for negative signed current (rad). */

} ipm_fw_distributor_init_t;

/**
 * @brief Main structure for the Constant Angle Distributor real-time execution.
 * @details Retains only internal states, configuration, and outputs.
 */
typedef struct _tag_const_distributor
{
    // --- Outputs ---
    ctrl_gt id; /**< Direct-axis reference (pu). */
    ctrl_gt iq; /**< Quadrature-axis reference (pu). */
    ctrl_gt alpha_out; /**< Applied d-to-q electrical angle in radians. */

    // --- Internal States & Configurations ---
    ctrl_gt vs_limit; /**< Per-unit voltage limit for FW triggering. */
    ctrl_gt alpha_lim_fw; /**< Upper bound on the total electrical angle in radians. */
    ctrl_gt alpha_const; /**< Electrical angle for nonnegative signed current (rad). */
    ctrl_gt alpha_neg_torque; /**< Electrical angle for negative signed current (rad). */
    
    fast_gt flag_enable_fw; /**< Flag to enable (1) or disable (0) Field Weakening. */

    // --- Sub-modules ---
    ctl_pid_t fw_pid; /**< PID controller for Field Weakening. */

} ipm_fw_distributor_t;


//================================================================================
// Function Prototypes & Inline Definitions
//================================================================================

/**
 * @brief Initialize the current distributor and reset its PI state.
 * @details Field weakening starts enabled. Both the PI correction and total angle are bounded by alpha_lim_fw
 * in radians.
 * @param[out] dist Distributor storage for one motor.
 * @param[in] init Execution rate in Hz, voltage base and limit in V, and controller gains.
 * @post The initialized distributor is ready for periodic calls.
 */
void ctl_init_const_distributor(ipm_fw_distributor_t* dist, const ipm_fw_distributor_init_t* init);

/**
 * @brief Zero the current outputs, angle telemetry and PI memory.
 * @param[in,out] dist Distributor with valid configuration.
 * @post The enable flag, gains and configured limits are preserved.
 */
GMP_STATIC_INLINE void ctl_clear_const_distributor(ipm_fw_distributor_t* dist)
{
    dist->id = CTL_CTRL_CONST_ZERO;
    dist->iq = CTL_CTRL_CONST_ZERO;
    dist->alpha_out = CTL_CTRL_CONST_ZERO;

    ctl_clear_pid(&dist->fw_pid);
}

/**
 * @brief Resolve a signed current request into the rotor d-q frame.
 * @details Call once per sample at fs Hz. The selected d-to-q angle is in electrical radians. The signed
 * current multiplies both trigonometric components. An angle of pi/2 therefore gives zero d current for
 * either sign of the request.
 * @param[in,out] dist Distributor with valid configuration.
 * @param[in] im Signed current request in pu. Positive requests select the motoring branch.
 * @param[in] ud Direct-axis feedback voltage in pu on the configured base.
 * @param[in] uq Quadrature-axis feedback voltage in pu on the same base.
 * @post Read the updated d and q references from dist.
 */
GMP_STATIC_INLINE void ctl_step_const_distributor(ipm_fw_distributor_t* dist, ctrl_gt im, ctrl_gt ud, ctrl_gt uq)
{
    ctrl_gt alpha_base;

    // 1. Determine base angle based on torque direction
    if (im < CTL_CTRL_CONST_ZERO)
    {
        // Negative torque mode (braking)
        alpha_base = dist->alpha_neg_torque;
    }
    else
    {
        // Positive torque mode: use the configured angle from the d axis
        alpha_base = dist->alpha_const;
    }

    // 2. Field Weakening Angle Compensation
    ctrl_gt delta_alpha = CTL_CTRL_CONST_ZERO;
    if (dist->flag_enable_fw)
    {
        // Calculate voltage amplitude: U_amp = sqrt(ud^2 + uq^2)
        ctrl_gt u_sq = ctl_mul(ud, ud) + ctl_mul(uq, uq);
        ctrl_gt u_amp = ctl_sqrt(u_sq);
        
        // Calculate error and step PID: err = U_amp - V_limit
        ctrl_gt fw_err = u_amp - dist->vs_limit;
        delta_alpha = ctl_step_pid_ser(&dist->fw_pid, fw_err);
    }

    // 3. Output Saturation
    // Total angle = Base angle + FW compensation
    dist->alpha_out = ctl_sat(alpha_base + delta_alpha, dist->alpha_lim_fw, CTL_CTRL_CONST_ZERO);

    // 4. Calculate id, iq components
    dist->id = ctl_mul(im, ctl_cos_rad(dist->alpha_out));
    dist->iq = ctl_mul(im, ctl_sin_rad(dist->alpha_out));
}

/**
 * @brief Read the most recent d-axis reference without advancing the PI.
 * @param[in] dist Initialized current distributor.
 * @return Signed rotor d-axis current reference in pu.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_const_distributor_id_ref(const ipm_fw_distributor_t* dist)
{
    return dist->id;
}

/**
 * @brief Read the most recent q-axis reference without advancing the PI.
 * @param[in] dist Initialized current distributor.
 * @return Signed rotor q-axis current reference in pu.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_const_distributor_iq_ref(const ipm_fw_distributor_t* dist)
{
    return dist->iq;
}

/** @} */ // end of CONST_CURRENT_DISTRIBUTOR group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_CONST_CURRENT_DISTRIBUTOR_H_
