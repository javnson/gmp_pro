/**
 * @file ACM_4P24V.h
 * @brief Defines the parameters for a specific AC Induction Motor (ACM).
 * @details This file contains the electrical, mechanical, and operational parameters
 * for a 24V, 4-pole AC induction motor. These macros are intended to be used
 * throughout the motor control application to configure various algorithms
 * and safety limits.
 */

#ifndef _FILE_ACM_4P24V_H_
#define _FILE_ACM_4P24V_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/*---------------------------------------------------------------------------*/
/* Parameter Definitions for AC Induction Motor (4-Pole, 24V)                */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup ACM_4P24V_PARAMETERS Motor Parameters (ACM 4-Pole 24V)
 * @ingroup CTL_MC_PRESET
 * @brief Contains all parameter definitions for the specified AC Induction Motor.
 * @{
 */

//================================================================================
// Motor & System Identification
//================================================================================
/** @brief Specifies the motor type as an Induction Motor. */
#define MOTOR_TYPE   INDUCTION_MOTOR
/** @brief Specifies the type of encoder used with this motor. */
#define ENCODER_TYPE QEP_INC_ENCODER

//================================================================================
// Electrical Parameters
//================================================================================
/** @brief Stator resistance per phase (Ohm). */
#define MOTOR_PARAM_RS  ((0.329))
/** @brief Stator leakage inductance (H). */
#define MOTOR_PARAM_L1S ((0.0003))
/** @brief Rotor resistance per phase, referred to the stator (Ohm). */
#define MOTOR_PARAM_RR  ((0.44))
/** @brief Rotor leakage inductance, referred to the stator (H). */
#define MOTOR_PARAM_L1R ((0.0005))
/** @brief Main magnetizing inductance (H). */
#define MOTOR_PARAM_LM  ((0.0012))

//================================================================================
// Mechanical Parameters
//================================================================================
/** @brief Number of pole pairs in the motor. */
#define MOTOR_PARAM_POLE_PAIRS ((2))
/** @brief Total rotor inertia (kg*m^2). */
#define MOTOR_PARAM_INERTIA    ((0.001))
/** @brief Viscous friction coefficient (N*m*s/rad). */
#define MOTOR_PARAM_FRICTION   ((0.00001))

//================================================================================
// Rated Operating Parameters
//================================================================================
/** @brief Rated line-to-line voltage (V). */
#define MOTOR_PARAM_RATED_VOLTAGE   ((24.0))
/** @brief Rated phase current (A, RMS). */
#define MOTOR_PARAM_RATED_CURRENT   ((8.5))
/** @brief No-load phase current (A, RMS). */
#define MOTOR_PARAM_NO_LOAD_CURRENT ((0.5))
/** @brief Rated electrical frequency in Hz. */
#define MOTOR_PARAM_RATED_FREQUENCY ((50.0))
/** @brief Rated (or maximum continuous) speed (mechanical RPM). */
#define MOTOR_PARAM_MAX_SPEED       ((1450))

//================================================================================
// Absolute Maximum Ratings & Limits
//================================================================================
/** @brief Maximum intermittent torque (N*m). */
#define MOTOR_PARAM_MAX_TORQUE     ((0.981))
/** @brief Preset upper DC bus voltage in V. */
#define MOTOR_PARAM_MAX_DC_VOLTAGE ((36.0))
/** @brief Preset maximum phase current (A, RMS). */
#define MOTOR_PARAM_MAX_PH_CURRENT ((10.0))

/** @} */ // end of ACM_4P24V_PARAMETERS group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_ACM_4P24V_H_
