// Archived float preset from ctl/component/hardware_preset/pmsm_motor/PMSRM_4P_15KW520V.h. New presets are maintained in SDPE.
/**
 * @file PMSRM_4P_15KW520V.h
 * @brief Defines parameters for a 15kW Permanent Magnet Synchronous Reluctance Motor (PMSRM).
 * @warning MOTOR_PARAM_EMF requires an application-defined MOTOR_PARAM_CALCULATE_EMF_BY_FLUX conversion.
 * @warning MOTOR_PARAM_KV requires an application-defined MOTOR_PARAM_CALCULATE_KV_BY_FLUX conversion.
 * @warning The stored phase current limit is below the rated phase current. Verify both settings.
 * @details This file contains the electrical, mechanical, and operational parameters
 * for a specific high-power, salient-pole PMSM. These macros are intended
 * to be used throughout the motor control application to configure various
 * algorithms (like MTPA) and safety limits.
 *
 * @note Information Source: Lin Minyi (lammanyee@zju.edu.cn)
 */

#ifndef _FILE_PMSRM_4P_15KW520V_H_
#define _FILE_PMSRM_4P_15KW520V_H_

#include "../../motor_control/consultant/unit_consultant.h"

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/*---------------------------------------------------------------------------*/
/* Parameter Definitions for PMSRM (4-Pole, 15kW, 520V)                      */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup PMSRM_4P_15KW_PARAMETERS Motor Parameters (PMSRM 4-Pole 15kW)
 * @ingroup CTL_MC_PRESET
 * @brief Contains all parameter definitions for the specified PMSRM.
 * @{
 */

//================================================================================
// Motor & System Identification
//================================================================================
/** @brief Specifies the motor type as a Permanent Magnet Synchronous Motor. */
#define MOTOR_TYPE         PMSM_MOTOR
/** @brief Specifies the encoder type as an RS485 absolute encoder. */
#define MOTOR_ENCODER_TYPE RS485_ABS

//================================================================================
// Electrical Parameters
//================================================================================
/** @brief Stator resistance per phase (Ohm). */
#define MOTOR_PARAM_RS   ((0.1215f))
/** @brief D-axis inductance (H). */
#define MOTOR_PARAM_LD   ((3.03e-3f))
/** @brief Q-axis inductance (H). Note: Lq > Ld indicates a salient-pole machine. */
#define MOTOR_PARAM_LQ   ((20.19e-3f))
/** @brief Permanent magnet flux linkage (Wb). */
#define MOTOR_PARAM_FLUX ((0.44f))

//================================================================================
// Mechanical Parameters
//================================================================================
/** @brief Number of pole pairs in the motor. */
#define MOTOR_PARAM_POLE_PAIRS ((2))
/** @brief Total rotor inertia (kg*m^2). */
#define MOTOR_PARAM_INERTIA    ((0.018f))

//================================================================================
// Characteristic Constants (Calculated)
//================================================================================
#if defined(MOTOR_PARAM_CALCULATE_KV_BY_FLUX)
/**
 * @brief Motor velocity constant (RPM/V), calculated from flux linkage.
 */
#define MOTOR_PARAM_KV ((MOTOR_PARAM_CALCULATE_KV_BY_FLUX(MOTOR_PARAM_FLUX, MOTOR_PARAM_POLE_PAIRS)))
#endif

#if defined(MOTOR_PARAM_CALCULATE_EMF_BY_FLUX)
/**
 * @brief Back-EMF constant (V_LN_RMS / kRPM), calculated from flux linkage.
 */
#define MOTOR_PARAM_EMF ((MOTOR_PARAM_CALCULATE_EMF_BY_FLUX(MOTOR_PARAM_FLUX, MOTOR_PARAM_POLE_PAIRS)))
#endif

//================================================================================
// Rated Operating Parameters
//================================================================================
/** @brief Rated operating voltage (V). */
#define MOTOR_PARAM_RATED_VOLTAGE   ((500.0f))
/** @brief Rated phase current (A, Peak). */
#define MOTOR_PARAM_RATED_CURRENT   ((32.09f))
/** @brief Rated electrical frequency in Hz. */
#define MOTOR_PARAM_RATED_FREQUENCY ((100.0f))
/** @brief Rated operating speed (mechanical RPM). */
#define MOTOR_PARAM_RATED_SPEED     ((3000))
/** @brief Rated continuous torque (N*m). */
#define MOTOR_PARAM_RATED_TORQUE    ((47.8f))

//================================================================================
// Absolute Maximum Ratings & Limits
//================================================================================
/** @brief Preset maximum speed (mechanical RPM). */
#define MOTOR_PARAM_MAX_SPEED      ((3000))
/** @brief Preset maximum phase current (A, Peak). */
#define MOTOR_PARAM_MAX_PH_CURRENT ((20.0f))
/**
 * @brief Preset upper DC bus voltage in V.
 * @warning The maximum DC bus voltage is defined as 150V, which seems unusually
 * low for a motor rated at 500V. Please verify this value.
 */
#define MOTOR_PARAM_MAX_DC_VOLTAGE ((150.0f))

/** @} */ // end of PMSRM_4P_15KW_PARAMETERS group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_PMSRM_4P_15KW520V_H_
