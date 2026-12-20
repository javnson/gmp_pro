/**
 * @file motor_universal_interface.h
 * @author Javnson (javnson@zju.edu.cn)
 * @brief Defines a universal interface for motor controllers and sensors.
 * @version 0.1
 * @date 2024-09-30
 *
 * @copyright Copyright GMP(c) 2024
 *
 */

#ifndef _FILE_MOTOR_UNIVERSAL_INTERFACE_H_
#define _FILE_MOTOR_UNIVERSAL_INTERFACE_H_

#include <ctl/math_block/gmp_math.h>
#include <ctl/component/interface/interface_base.h>

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/**
 * @defgroup MC_INTERFACE Motor Control Interface
 * @brief Standardized interfaces for motor sensors and controllers.
 * @details This file implements a set of standardized, abstract interfaces for various
 * motor sensors (position, speed, torque, etc.) and a universal structure
 * to aggregate these interfaces for a single motor controller.
 *
 */

/*---------------------------------------------------------------------------*/
/* Rotation Sensor Interface                                                 */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup MC_ROTATION_IF Rotation Sensor Interface
 * @ingroup MC_INTERFACE
 * @brief Defines the standard interface for a rotation/position sensor.
 * @{
 */

/**
 * @brief Standard data structure for a rotation encoder interface.
 *
 * Any structure representing a position sensor should have these members
 * at its beginning to allow for generic casting and access.
 */
typedef struct _tag_rotation_encoder_t
{
    ctrl_gt position;      /**< @brief Mechanical position of the encoder, in per-unit (p.u.). */
    ctrl_gt elec_position; /**< @brief Electrical position of the motor, in per-unit (p.u.). */
    int32_t revolutions;   /**< @brief Mechanical revolution count of the motor. */
} rotation_ift;

/**
 * @brief Gets the mechanical position from a rotation interface.
 * @param[in] enc Pointer to the rotation interface structure.
 * @return Mechanical position in per-unit.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_encoder_position(rotation_ift* enc)
{
    return enc->position;
}

/**
 * @brief Gets the electrical position from a rotation interface.
 * @note There is a typo in the original function name (`postion` instead of `position`).
 * @param[in] enc Pointer to the rotation interface structure.
 * @return Electrical position in per-unit.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_encoder_elec_postion(rotation_ift* enc)
{
    return enc->elec_position;
}

// Override the maximum admissible position error in whole turns at compile time.
// The default is five turns. Select a larger value only if the numeric range permits it.
#ifndef MC_POS_ERROR_REV_LIMIT
/**
 * @brief Maximum whole-turn difference used to bound a mechanical position error.
 */
#define MC_POS_ERROR_REV_LIMIT 5
#endif

/**
 * @brief Safely calculates the position error, preventing fixed-point overflow.
 * @details Computes the difference between target and feedback positions.
 * The mechanical revolution difference is saturated to MC_POS_ERROR_REV_LIMIT
 * before being converted to the ctrl_gt type to guarantee numeric safety.
 * @param[in] target_revs Target mechanical revolutions (integer part).
 * @param[in] target_angle Target mechanical position (fractional part, 0.0~1.0 PU).
 * @param[in] pos_fb Pointer to the rotation encoder feedback interface.
 * @return ctrl_gt The bounded total position error in PU.
 */
GMP_STATIC_INLINE ctrl_gt ctl_calc_position_error(int32_t target_revs, ctrl_gt target_angle, const rotation_ift* pos_fb)
{
    // 1. Calculate integer revolution error
    int32_t rev_error = target_revs - pos_fb->revolutions;

    // 2. Saturate the revolution error to strictly prevent ctrl_gt overflow
    if (rev_error > MC_POS_ERROR_REV_LIMIT)
    {
        rev_error = MC_POS_ERROR_REV_LIMIT;
    }
    else if (rev_error < -MC_POS_ERROR_REV_LIMIT)
    {
        rev_error = -MC_POS_ERROR_REV_LIMIT;
    }

    // 3. Calculate fractional angle error in PU
    ctrl_gt ang_error = target_angle - pos_fb->position;

    // 4. Safely convert bounded integer to ctrl_gt and combine
    // Convert to float first to ensure real2ctrl macro works correctly
    // whether the underlying type is float or fixed-point.
    ctrl_gt total_error = real2ctrl((float)rev_error) + ang_error;

    return total_error;
}

/** @} */ // end of MC_ROTATION_IF group

/*---------------------------------------------------------------------------*/
/* Velocity Sensor Interface                                                 */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup MC_VELOCITY_IF Velocity Sensor Interface
 * @ingroup MC_INTERFACE
 * @brief Defines the standard interface for a velocity/speed sensor.
 * @{
 */

/**
 * @brief Standard data structure for a speed encoder interface.
 */
typedef struct _tag_speed_encoder_t
{
    ctrl_gt speed; /**< @brief Mechanical speed output, in per-unit (p.u.). */
} velocity_ift;

/**
 * @brief Gets the speed from a velocity interface.
 * @param[in] enc Pointer to the velocity interface structure.
 * @return Mechanical speed in per-unit.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_encoder_speed(velocity_ift* enc)
{
    return enc->speed;
}

/** @} */ // end of MC_VELOCITY_IF group

/*---------------------------------------------------------------------------*/
/* Torque Sensor Interface                                                   */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup MC_TORQUE_IF Torque Sensor Interface
 * @ingroup MC_INTERFACE
 * @brief Defines the standard interface for a torque sensor.
 * @{
 */

/**
 * @brief Standard data structure for a torque sensor interface.
 */
typedef struct _tag_torque_sensor_interface_t
{
    ctrl_gt torque; /**< @brief Mechanical torque output, in per-unit (p.u.). */
} torque_ift;

/** @} */ // end of MC_TORQUE_IF group

/*---------------------------------------------------------------------------*/
/* Interface Type Casting Macros                                             */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup MC_INTERFACE_CASTING Interface Casting Macros
 * @ingroup MC_INTERFACE
 * @brief Macros for safely casting generic pointers to specific interface types.
 * @{
 */

/**
 * @brief Access a position feedback interface without copying its state.
 * @param[in] X Pointer to storage compatible with rotation_ift.
 * @return Borrowed rotation interface pointer.
 */
#define CTL_POSITION_IF(X) ((rotation_ift*)X)
/**
 * @brief Access a speed feedback interface without copying its state.
 * @param[in] X Pointer to storage compatible with velocity_ift.
 * @return Borrowed velocity interface pointer.
 */
#define CTL_SPEED_IF(X)    ((velocity_ift*)X)

/** @} */ // end of MC_INTERFACE_CASTING group

/*---------------------------------------------------------------------------*/
/* Universal Motor Interface                                                 */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup MC_UNIVERSAL_IF Universal Motor Interface
 * @ingroup MC_INTERFACE
 * @brief An aggregator structure that holds pointers to all sensor interfaces for a motor.
 * @{
 */

/**
 * @brief Universal motor interface structure.
 *
 * This structure contains pointers to all sensor inputs for a single motor,
 * providing a unified access point for control algorithms.
 */
typedef struct _tag_universal_mtr_if_t
{
    tri_adc_ift* uabc;      /**< @brief Pointer to the three-phase voltage sensor interface. */
    tri_adc_ift* iabc;      /**< @brief Pointer to the three-phase current sensor interface. */
    adc_ift* udc;           /**< @brief Pointer to the DC bus voltage sensor interface. */
    adc_ift* idc;           /**< @brief Pointer to the DC bus current sensor interface. */
    rotation_ift* position; /**< @brief Pointer to the position encoder interface. */
    velocity_ift* velocity; /**< @brief Pointer to the speed encoder interface. */
    torque_ift* torque;     /**< @brief Pointer to the torque sensor interface. */
} mtr_ift;

// --- Accessor Functions ---

/**
 * @brief Gets a single-phase current value.
 * @param[in] mtr Pointer to the universal motor interface.
 * @param[in] phase The phase index (0 for U, 1 for V, 2 for W).
 * @return The current value for the specified phase.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_mtr_current_single(mtr_ift* mtr, uint32_t phase)
{
    gmp_ctl_assert(mtr->iabc);
    gmp_ctl_assert(phase < 3); // Corrected from 4 to 3 for 3-phase systems
    return mtr->iabc->value.dat[phase];
}

/**
 * @brief Gets a pointer to the three-phase current vector.
 * @param[in] mtr Pointer to the universal motor interface.
 * @return Pointer to the vector3_gt structure containing phase currents.
 */
GMP_STATIC_INLINE vector3_gt* ctl_get_mtr_current(mtr_ift* mtr)
{
    gmp_ctl_assert(mtr->iabc);
    return &mtr->iabc->value;
}

/**
 * @brief Gets the DC bus voltage.
 * @param[in] mtr Pointer to the universal motor interface.
 * @return The DC bus voltage value.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_mtr_dc_voltage(mtr_ift* mtr)
{
    gmp_ctl_assert(mtr->udc);
    return mtr->udc->value;
}

/**
 * @brief Gets the motor's electrical angle (theta).
 * @param[in] mtr Pointer to the universal motor interface.
 * @return The electrical angle in per-unit.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_mtr_elec_theta(mtr_ift* mtr)
{
    gmp_ctl_assert(mtr->position);
    return mtr->position->elec_position;
}

/**
 * @brief Gets the motor's mechanical angle (theta).
 * @param[in] mtr Pointer to the universal motor interface.
 * @return The mechanical angle in per-unit.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_mtr_theta(mtr_ift* mtr)
{
    gmp_ctl_assert(mtr->position);
    return mtr->position->position;
}

/**
 * @brief Gets the motor's revolution count.
 * @param[in] mtr Pointer to the universal motor interface.
 * @return The total number of full revolutions.
 */
GMP_STATIC_INLINE int32_t ctl_get_mtr_revolution(mtr_ift* mtr)
{
    gmp_ctl_assert(mtr->position);
    return mtr->position->revolutions;
}

/**
 * @brief Gets the motor's velocity.
 * @param[in] mtr Pointer to the universal motor interface.
 * @return The mechanical velocity in per-unit.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_mtr_velocity(mtr_ift* mtr)
{
    gmp_ctl_assert(mtr->velocity);
    return mtr->velocity->speed;
}

/**
 * @brief Gets the motor's torque.
 * @param[in] mtr Pointer to the universal motor interface.
 * @return The measured torque in per-unit.
 */
GMP_STATIC_INLINE ctrl_gt ctl_get_mtr_torque(mtr_ift* mtr)
{
    gmp_ctl_assert(mtr->torque);
    return mtr->torque->torque;
}

// --- Attachment Functions ---

/**
 * @brief Attaches all interfaces to universal motor interface.
 * @param[in,out] mtr Motor parameters in the specified machine model.
 * @param[in] _iabc Simultaneous three-phase current feedback in p.u.
 * @param[in] _uabc Three-phase voltage feedback in p.u.
 * @param[in] _idc DC bus current feedback in p.u.
 * @param[in] _udc Retained ADC interface for DC bus voltage in p.u.
 */
GMP_STATIC_INLINE void ctl_attach_mtr_adc_channels(mtr_ift* mtr, tri_adc_ift* _iabc, tri_adc_ift* _uabc, adc_ift* _idc,
    adc_ift* _udc)
{
    mtr->iabc = _iabc;
    mtr->uabc = _uabc;
    mtr->idc = _idc;
    mtr->udc = _udc;
}

/**
 * @brief Attaches a three-phase current sensor interface to the universal motor interface.
 * @param[in,out] mtr Pointer to the universal motor interface.
 *
 * @param[in] _iabc Simultaneous three-phase current feedback in p.u.
 */
GMP_STATIC_INLINE void ctl_attach_mtr_current(mtr_ift* mtr, tri_adc_ift* _iabc)
{
    mtr->iabc = _iabc;
}


/**
 * @brief Attaches a position encoder interface to the universal motor interface.
 * @param[in,out] mtr Pointer to the universal motor interface.
 * @param[in] pos Pointer to the rotation interface.
 */
GMP_STATIC_INLINE void ctl_attach_mtr_position(mtr_ift* mtr, rotation_ift* pos)
{
    mtr->position = pos;
}

/**
 * @brief Attaches a velocity sensor interface to the universal motor interface.
 * @param[in,out] mtr Pointer to the universal motor interface.
 * @param[in] vel Pointer to the velocity interface.
 */
GMP_STATIC_INLINE void ctl_attach_mtr_velocity(mtr_ift* mtr, velocity_ift* vel)
{
    mtr->velocity = vel;
}

/**
 * @brief Attaches a torque sensor interface to the universal motor interface.
 * @param[in,out] mtr Pointer to the universal motor interface.
 * @param[in] torque Pointer to the torque interface.
 */
GMP_STATIC_INLINE void ctl_attach_mtr_torque(mtr_ift* mtr, torque_ift* torque)
{
    mtr->torque = torque;
}

/*---------------------------------------------------------------------------*/
/* Current Controller interface                                              */
/*---------------------------------------------------------------------------*/

/**
 * @brief Universal motor current interface structure.
 */
typedef struct _tag_universal_mtr_current_if_t
{
    vector2_gt* idq; //!< Borrowed d- and q-axis current vector in p.u.
} mtr_current_ift;

/** @} */ // end of MC_UNIVERSAL_IF group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_MOTOR_UNIVERSAL_INTERFACE_H_
