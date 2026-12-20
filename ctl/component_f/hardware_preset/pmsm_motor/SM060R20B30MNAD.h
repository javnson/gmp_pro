// Archived float preset from ctl/component/hardware_preset/pmsm_motor/SM060R20B30MNAD.h. New presets are maintained in SDPE.
/**
 * @file SM060R20B30MNAD.h
 * @brief Defines the parameters for the SM060R20B30MNAD Brushless Gimbal Motor (PMSM).
 * @warning The stored current and voltage limits are below the rated values. Verify all four settings.
 * @details This file contains the electrical, mechanical, and operational parameters
 * for the specified Permanent Magnet Synchronous Motor. These macros are intended
 * to be used throughout the motor control application to configure various
 * algorithms and safety limits.
 *
 * @note Information Source: https://zhuanlan.zhihu.com/p/545688192
 */

#ifndef _FILE_MOTOR_PARAM_SM060R20B30MNAD_H_
#define _FILE_MOTOR_PARAM_SM060R20B30MNAD_H_

#include "../../motor_control/consultant/unit_consultant.h"

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/*---------------------------------------------------------------------------*/
/* Parameter Definitions for PMSM (SM060R20B30MNAD)                            */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup PMSM_SM060R20B30MNAD_PARAMETERS Motor Parameters (SM060R20B30MNAD)
 * @ingroup CTL_MC_PRESET
 * @brief Contains all parameter definitions for the specified PMSM.
 * @{
 */

//================================================================================
// Motor & System Identification
//================================================================================
/** @brief Specifies the motor type as a Permanent Magnet Synchronous Motor. */
#define MOTOR_TYPE PMSM_MOTOR

//================================================================================
// Electrical Parameters
//================================================================================
/** @brief Stator resistance per phase (Ohm). */
#define MOTOR_PARAM_RS ((0.165f))
/** @brief Stator inductance per phase (H). The non-salient model assumes Ld = Lq = Ls. */
#define MOTOR_PARAM_LS ((0.45e-3f))
/** @brief Permanent magnet flux linkage (Wb), calculated from Kv. */
#define MOTOR_PARAM_FLUX                                                                                               \
    ((MOTOR_PARAM_CALCULATE_FLUX_BY_KV(                                                                                \
        MOTOR_PARAM_KV, MOTOR_PARAM_POLE_PAIRS)))

//================================================================================
// Mechanical Parameters
//================================================================================
/** @brief Number of pole pairs in the motor. */
#define MOTOR_PARAM_POLE_PAIRS ((4))
/** @brief Total rotor inertia (g*cm^2). */
#define MOTOR_PARAM_INERTIA    ((497.0f))
/** @brief Viscous friction coefficient (uN*m*s/rad). */
#define MOTOR_PARAM_FRICTION   ((755.0f))

//================================================================================
// Characteristic Constants
//================================================================================
/** @brief Motor velocity constant (mechanical RPM/V). */
#define MOTOR_PARAM_KV  ((206.2f))
/** @brief Back-EMF constant (V/kRPM). */
#define MOTOR_PARAM_EMF ((4.85f))

//================================================================================
// Rated Operating Parameters
//================================================================================
/** @brief Rated operating voltage (V). */
#define MOTOR_PARAM_RATED_VOLTAGE   ((36.0f))
/** @brief Rated phase current (A, Peak). */
#define MOTOR_PARAM_RATED_CURRENT   ((7.5f))
/** @brief No-load phase current (A, Peak). */
#define MOTOR_PARAM_NO_LOAD_CURRENT ((0.01f))
/** @brief Rated electrical frequency in Hz. */
#define MOTOR_PARAM_RATED_FREQUENCY ((200.0f))

//================================================================================
// Absolute Maximum Ratings & Limits
//================================================================================
/** @brief Preset maximum speed (mechanical RPM). */
#define MOTOR_PARAM_MAX_SPEED      ((3000.0f))
/** @brief Maximum intermittent torque (N*m). */
#define MOTOR_PARAM_MAX_TORQUE     ((0.981f))
/** @brief Preset upper DC bus voltage in V. */
#define MOTOR_PARAM_MAX_DC_VOLTAGE ((14.2f))
/** @brief Preset maximum phase current (A, Peak). */
#define MOTOR_PARAM_MAX_PH_CURRENT ((5.0f))

/** @} */ // end of PMSM_SM060R20B30MNAD_PARAMETERS group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_MOTOR_PARAM_SM060R20B30MNAD_H_
