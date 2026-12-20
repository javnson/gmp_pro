/**
 * @file lut_fw_distributor.h
 * @brief Calibrated MTPA current distribution with voltage feedback.
 * @details Table entries map nonnegative current magnitude in pu to the angle from +d towards +q in
 * electrical turns (1.0 == 2*pi rad). Reverse torque mirrors the angle across the d axis. Keep the ordered
 * table alive throughout operation. Update once per current-control sample at fs Hz.
 *
 * @version 1.0
 * @date 2024-10-25
 *
 */

#include <ctl/math_block/gmp_math.h>
#include <ctl/math_block/vector_lite/vector2.h>
#include <ctl/component/intrinsic/advance/paired_lut1d.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>

#ifndef _FILE_LUT_FW_DISTRIBUTOR_H_
#define _FILE_LUT_FW_DISTRIBUTOR_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @defgroup LUT_FW_DISTRIBUTOR Calibrated MTPA current distribution
 * @brief Map signed current to d and q references with optional field weakening.
 * @details The feedback amplitude is the Euclidean norm of the d and q voltages divided by the voltage base.
 * The series PI uses a positive excess over the voltage limit to increase the weakening angle. Table entries
 * map nonnegative current magnitude in pu to the angle from +d towards +q in electrical turns (1.0 == 2*pi
 * rad). Reverse torque mirrors the angle across the d axis. Keep the ordered table alive throughout
 * operation.
 * @{
 */

//================================================================================
// Type Defines & Macros
//================================================================================

/**
 * @brief Initialization parameters for the LUT FW Distributor.
 */
typedef struct _tag_lut_fw_distributor_init
{
    // --- User Provided Essential Parameters ---
    parameter_gt fs; /**< Control loop execution frequency (Hz). */
    parameter_gt v_base; /**< Base voltage for per-unit conversion (V). */
    parameter_gt v_nom; /**< Nominal/Max output phase voltage limit of the inverter (V). */

    // --- Calibration Table Parameters ---
    const ctl_lut1d_pair_t* lut_table; //!< Pointer to the {Im, alpha(PU)} calibration table.
    uint32_t lut_size; /**< Number of calibration pairs, at least two. */

    // --- Auto-tunable / Optional Parameters ---
    parameter_gt v_fw_margin; /**< Voltage margin coefficient for FW triggering. */
    parameter_gt kp_fw; /**< Series proportional gain in turns per pu voltage error. */
    parameter_gt ki_fw; /**< Series integral rate in inverse seconds. */
    parameter_gt alpha_max_fw_pu; /**< Maximum weakening correction in electrical turns. */

} ctl_lut_fw_distributor_init_t;

/**
 * @brief Main structure for the LUT FW Distributor real-time execution.
 */
typedef struct _tag_lut_fw_distributor
{
    // --- Outputs ---
    ctl_vector2_t idq_ref; /**< Direct and quadrature current references [d, q] in pu. */
    ctrl_gt delta_alpha_pu; /**< Field-weakening correction in electrical turns. */
    ctrl_gt alpha_out_pu; /**< Final electrical angle from +d toward +q in turns. */

    // --- Internal States & Limits (All in PU) ---
    ctrl_gt vs_limit_pu; /**< FW trigger voltage threshold in PU. */
    ctrl_gt alpha_max_fw_pu; /**< Maximum weakening correction in electrical turns. */

    // --- Control Flags ---
    fast_gt flag_enable_fw; /**< Flag to enable (1) or disable (0) Field Weakening. */

    // --- Sub-modules ---
    ctl_pid_t fw_pid; /**< PID controller for Field Weakening. */
    ctl_paired_lut1d_t im_lut; /**< Paired 1D Look-Up Table object for Im -> alpha_pu mapping. */

} ctl_lut_fw_distributor_t;

//================================================================================
// Function Prototypes & Inline Definitions
//================================================================================

/**
 * @brief Set the default voltage margin, angle allowance and series PI gains.
 * @details Call before initialization. These fixed defaults require verification against the motor and
 * available voltage.
 * @param[in,out] init Offline settings with frequency in Hz and voltage bases in V.
 * @post The selected defaults are stored in init.
 */
void ctl_autotuning_lut_fw_distributor(ctl_lut_fw_distributor_init_t* init);
/**
 * @brief Initialize the current distributor and reset its PI state.
 * @details Field weakening starts disabled. An invalid table produces zero current. The table is referenced
 * directly.
 * @param[out] dist Distributor storage for one motor.
 * @param[in] init Execution rate in Hz, voltage base and limit in V, and controller gains.
 * @post The initialized distributor is ready for periodic calls.
 */
void ctl_init_lut_fw_distributor(ctl_lut_fw_distributor_t* dist, const ctl_lut_fw_distributor_init_t* init);

/**
 * @brief Zero the current outputs, angle telemetry and PI memory.
 * @param[in,out] dist Distributor with valid configuration.
 * @post The enable flag, gains and configured limits are preserved.
 */
GMP_STATIC_INLINE void ctl_clear_lut_fw_distributor(ctl_lut_fw_distributor_t* dist)
{
    ctl_vector2_clear(&dist->idq_ref);
    dist->delta_alpha_pu = CTL_CTRL_CONST_ZERO;
    dist->alpha_out_pu = CTL_CTRL_CONST_ZERO;
    ctl_clear_pid(&dist->fw_pid);
}

/**
 * @brief Enable voltage feedback and clear the previous PI correction.
 * @param[in,out] dist Distributor with valid configuration.
 * @post The first new correction appears on the next step.
 */
GMP_STATIC_INLINE void ctl_enable_lut_fw_distributor(ctl_lut_fw_distributor_t* dist)
{
    ctl_clear_pid(&dist->fw_pid);
    dist->delta_alpha_pu = CTL_CTRL_CONST_ZERO;
    dist->flag_enable_fw = 1;
}

/**
 * @brief Disable voltage feedback and set the weakening correction to zero.
 * @param[in,out] dist Distributor with valid configuration.
 * @post The next step still generates the base current reference.
 */
GMP_STATIC_INLINE void ctl_disable_lut_fw_distributor(ctl_lut_fw_distributor_t* dist)
{
    dist->flag_enable_fw = 0;
    dist->delta_alpha_pu = CTL_CTRL_CONST_ZERO; // Cut off the output immediately
}

/**
 * @brief Resolve a signed current request into the rotor d-q frame.
 * @details Call once per sample at fs Hz. Table entries map nonnegative current magnitude in pu to the angle
 * from +d towards +q in electrical turns (1.0 == 2*pi rad). Reverse torque mirrors the angle across the d
 * axis. Keep the ordered table alive throughout operation.
 * @param[in,out] dist Distributor with valid configuration.
 * @param[in] im Signed current request in pu. Positive requests select the motoring branch.
 * @param[in] ud Direct-axis feedback voltage in pu on the configured base.
 * @param[in] uq Quadrature-axis feedback voltage in pu on the same base.
 * @post Read the updated d and q references from dist.
 */
GMP_STATIC_INLINE void ctl_step_lut_fw_distributor(ctl_lut_fw_distributor_t* dist, ctrl_gt im, ctrl_gt ud, ctrl_gt uq)
{
    ctrl_gt alpha_pos_base_pu;
    ctrl_gt alpha_base_pu;
    ctrl_gt im_mag = (im < CTL_CTRL_CONST_ZERO) ? -im : im;

    // An uncalibrated distributor must not dereference the invalid table.
    if (!dist->im_lut.table || dist->im_lut.size < 2)
    {
        ctl_clear_lut_fw_distributor(dist);
        return;
    }

    // 1. Determine base angle via LUT Interpolation
    // Always interpolate using the absolute magnitude to get the 1st/2nd quadrant MTPA angle
    alpha_pos_base_pu = ctl_step_interpolate_paired_lut1d(&dist->im_lut, im_mag);

    // Map to negative torque quadrant if necessary
    if (im < CTL_CTRL_CONST_ZERO)
    {
        // Symmetrical mirroring across the d-axis for generation/braking mode
        alpha_base_pu = CTL_CTRL_CONST_1 - alpha_pos_base_pu;
    }
    else
    {
        alpha_base_pu = alpha_pos_base_pu;
    }

    // 2. Field Weakening Angle Compensation
    if (dist->flag_enable_fw)
    {
        ctrl_gt u_sq = ctl_mul(ud, ud) + ctl_mul(uq, uq);
        ctrl_gt u_amp = ctl_sqrt(u_sq);

        ctrl_gt fw_err = u_amp - dist->vs_limit_pu;
        dist->delta_alpha_pu = ctl_step_pid_ser(&dist->fw_pid, fw_err);
    }
    else
    {
        dist->delta_alpha_pu = CTL_CTRL_CONST_ZERO;
    }

    // 3. Final Angle Calculation (Quadrant Safe)
    // To weaken the field, we always want to push the angle towards the -d axis (0.5 PU)
    if (im < CTL_CTRL_CONST_ZERO)
    {
        dist->alpha_out_pu = alpha_base_pu - dist->delta_alpha_pu;
    }
    else
    {
        dist->alpha_out_pu = alpha_base_pu + dist->delta_alpha_pu;
    }

    // ctl_cos and ctl_sin take turns. The LUT already stores angles in turns.
    dist->idq_ref.dat[phase_d] = ctl_mul(im_mag, ctl_cos(dist->alpha_out_pu));
    dist->idq_ref.dat[phase_q] = ctl_mul(im_mag, ctl_sin(dist->alpha_out_pu));
}

/**
 * @brief Access the most recent pair of current references.
 * @param[in] dist Initialized current distributor.
 * @return Borrowed [d, q] current vector in pu. Copy it before the next update to retain a sample.
 */
GMP_STATIC_INLINE ctl_vector2_t* ctl_get_lut_fw_distributor_idq_ref(ctl_lut_fw_distributor_t* dist)
{
    return &dist->idq_ref;
}

/** @} */

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_LUT_FW_DISTRIBUTOR_H_
