// Archived float preset from ctl/component/hardware_preset/pmsm_motor/TYI_5010_360KV.h. New presets are maintained in SDPE.
/**
 * @file TYI_5010_360KV.h
 * @brief Defines the parameters for the TYI-5010 KV360 Brushless Motor (PMSM).
 * @details This file contains the electrical, mechanical, and operational parameters
 * for the specified Permanent Magnet Synchronous Motor, commonly used in UAVs
 * and gimbals. These macros are intended to be used throughout the motor
 * control application to configure various algorithms and safety limits.
 */

#ifndef _FILE_MOTOR_PARAM_TYI5010_KV360_H_
#define _FILE_MOTOR_PARAM_TYI5010_KV360_H_

#include "../../motor_control/consultant/unit_consultant.h"

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/*---------------------------------------------------------------------------*/
/* Parameter Definitions for PMSM (TYI-5010 KV360)                           */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup PMSM_TYI5010_PARAMETERS Motor Parameters (TYI-5010 KV360)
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
#define MOTOR_PARAM_RS   ((0.12f))
/** @brief Stator inductance per phase (H). Assumes Ld = Lq. */
#define MOTOR_PARAM_LS   ((50.0e-6f))
/** @brief Permanent magnet flux linkage (Wb). */
#define MOTOR_PARAM_FLUX ((0.0021f))

//================================================================================
// Mechanical Parameters
//================================================================================
/** @brief Number of pole pairs in the motor. */
#define MOTOR_PARAM_POLE_PAIRS ((7))

//================================================================================
// Characteristic Constants
//================================================================================
/**
 * @brief Motor velocity constant (RPM/V).
 * @note This value may not be perfectly consistent with the provided flux linkage
 * under all measurement conditions.
 */
#define MOTOR_PARAM_KV ((360.0f))

/**
 * @brief Back-EMF constant (V/kRPM).
 * @note This value may not be perfectly consistent with the provided flux linkage.
 */
#define MOTOR_PARAM_EMF ((4.85f))

//================================================================================
// Rated Operating Parameters
//================================================================================
/** @brief Rated operating voltage (V). */
#define MOTOR_PARAM_RATED_VOLTAGE   ((24.0f))
/** @brief No-load phase current (A, Peak). */
#define MOTOR_PARAM_NO_LOAD_CURRENT ((0.5f))

//================================================================================
// Absolute Maximum Ratings & Limits
//================================================================================
/** @brief Preset maximum speed (mechanical RPM). */
#define MOTOR_PARAM_MAX_SPEED      ((8600))
/** @brief Maximum intermittent torque (N*m). */
#define MOTOR_PARAM_MAX_TORQUE     ((0.25f))
/** @brief Preset upper DC bus voltage in V. */
#define MOTOR_PARAM_MAX_DC_VOLTAGE ((25.2f))
/** @brief Preset maximum phase current (A, Peak). */
#define MOTOR_PARAM_MAX_PH_CURRENT ((23.0f))

/** @} */ // end of PMSM_TYI5010_PARAMETERS group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif //_FILE_MOTOR_PARAM_TYI5010_KV360_H_
