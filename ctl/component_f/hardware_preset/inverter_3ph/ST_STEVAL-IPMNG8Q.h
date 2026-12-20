// Archived float preset from ctl/component/hardware_preset/inverter_3ph/ST_STEVAL-IPMNG8Q.h. New presets are maintained in SDPE.
/**
 * @file    ST_STEVAL-IPMNG8Q.h
 * @brief   Hardware Abstraction Layer (HAL) for the ST STEVAL-IPMNG8Q evaluation board.
 * @version 1.0
 * @date    2025-08-12
 * @author  Gemini (based on user template and ST manual um2280)
 * @note    This file contains the hardware parameters for the STMicroelectronics
 * STEVAL-IPMNG8Q motor control power board. The values are derived
 * from the official user manual (um2280).
 * By defining 'STEVAL_IPMNG8Q_IS_DEFAULT_PARAM', these parameters can be
 * mapped to the generic 'MY_BOARD_' macros for general use.
 */

#include "inverter_3ph_general.h"

#ifndef MOTOR_DRIVER_HAL_STEVAL_IPMNG8Q_H
/** @brief Guard the ST_STEVAL-IPMNG8Q board preset against repeated inclusion. */
#define MOTOR_DRIVER_HAL_STEVAL_IPMNG8Q_H

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @defgroup hal_steval_ipmng8q STEVAL-IPMNG8Q Hardware Abstraction Layer
 * @ingroup CTL_MC_PRESET
 * @brief Parameters for the ST STEVAL-IPMNG8Q motor driver board.
 * @details reference https://www.st.com/en/evaluation-tools/steval-ipmng8q.html
 * @{
 */

//=================================================================================================
/**
 * @defgroup hal_steval_ipmng8q_nameplate Nameplate
 * @ingroup hal_steval_ipmng8q
 * @brief This section records the key hardware models of the board for identification and traceability.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Board name or hardware revision. */
#define STEVAL_IPMNG8Q_NAME                 "ST STEVAL-IPMNG8Q"
/** @brief Gate driver part number. */
#define STEVAL_IPMNG8Q_GATE_DRIVER_IC       "Integrated in STGIPQ8C60T-HZ"
/** @brief Power switch part number. */
#define STEVAL_IPMNG8Q_MOSFET_PART_NUMBER   "STGIPQ8C60T-HZ (SLLIMM-nano 2nd series IPM)"
/** @brief Current sensor or amplifier model. */
#define STEVAL_IPMNG8Q_CURRENT_SENSOR_MODEL "Low-side Shunt + TSV994 OPAMP / Internal IPM OPAMP"
/** @brief Temperature sensor or thermal fault indicator model. */
#define STEVAL_IPMNG8Q_THERMAL_SENSOR_MODEL "IPM internal NTC"

/** @} */ // end of hal_steval_ipmng8q_nameplate
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_steval_ipmng8q_limits Physical Operating Limits
 * @ingroup hal_steval_ipmng8q
 * @brief Preset operating limits. Verify these settings against the installed hardware.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Minimum DC bus voltage in V. */
#define STEVAL_IPMNG8Q_VBUS_MIN_V        (125.0f) // Minimum DC bus operating voltage (V), per manual section 1
/** @brief Upper DC bus voltage setting in V. */
#define STEVAL_IPMNG8Q_VBUS_MAX_V        (400.0f) // Maximum DC bus operating voltage (V), per manual section 1
/** @brief Continuous phase current setting in A RMS. */
#define STEVAL_IPMNG8Q_CURRENT_MAX_RMS_A (4.8f)   // Maximum continuous phase current (RMS, A), per manual section 1
/** @brief Peak phase current setting in A. */
#define STEVAL_IPMNG8Q_CURRENT_MAX_PEAK_A                                                                              \
    (10.2f)                                // Maximum allowed peak phase current (Peak, A), per manual section 4.3.2
/** @brief Upper temperature setting in degrees Celsius. */
#define STEVAL_IPMNG8Q_TEMP_MAX_C (100.0f) // Typical max operating temperature for IPM module.

/** @} */ // end of hal_steval_ipmng8q_limits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_steval_ipmng8q_topology Sensing Topology
 * @ingroup hal_steval_ipmng8q
 * @brief This section describes the type and layout of the onboard sensors.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Phase current sensor type code. */
#define STEVAL_IPMNG8Q_PH_CURRENT_SENSE_TYPE     (1) // SENSOR_TYPE_SHUNT (Single- or three-shunt configurable)
/** @brief Phase current sensor placement code. */
#define STEVAL_IPMNG8Q_PH_CURRENT_SENSE_TOPOLOGY (1) // CS_TOPOLOGY_LOW_SIDE (Low-side current sensing)
/** @brief Phase voltage measurement reference code. */
#define STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_TYPE     (0) // VS_TYPE_NONE (No direct phase voltage sensing for FOC)
/** @brief DC bus voltage measurement reference code. */
#define STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_TYPE  (1) // VS_TYPE_PHASE_GND (Resistive divider for Vbus)
/** @brief DC bus current sensor type code. */
#define STEVAL_IPMNG8Q_DCBUS_CURRENT_SENSE_TYPE  (0) // SENSOR_NONE (No DC bus current sensor present)
/** @brief Temperature sensor type code. */
#define STEVAL_IPMNG8Q_THERMAL_SENSE_TYPE        (1) // THERMAL_SENSOR_NTC (Embedded in IPM)

/** @} */ // end of hal_steval_ipmng8q_topology
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_steval_ipmng8q_circuits Sensing Circuit Parameters
 * @ingroup hal_steval_ipmng8q
 * @brief This section defines the detailed electrical parameters of all sensing circuits.
 * @{
 */
//-------------------------------------------------------------------------------------------------

//--- 4.1: Phase Current Sensing ---
#if (STEVAL_IPMNG8Q_PH_CURRENT_SENSE_TYPE == 1)         // SENSOR_TYPE_SHUNT
/** @brief Phase current shunt resistance in ohms. */
#define STEVAL_IPMNG8Q_PH_SHUNT_RESISTANCE_OHM (0.082f) // Resistance of the shunt resistor (Ohm), per manual table 1.
/** @brief Phase shunt amplifier voltage gain in V/V. */
#define STEVAL_IPMNG8Q_PH_CSA_GAIN_V_V         (1.9f)   // Amplifying network gain, per manual section 5.
/** @brief Phase shunt amplifier output bias in V. */
#define STEVAL_IPMNG8Q_PH_CSA_BIAS_V           (1.65f)  // Bias is VREF/2 (3.3V / 2).
#endif
/** @brief Phase current measurement pole frequency in Hz. */
#define STEVAL_IPMNG8Q_PH_CURRENT_SENSE_POLE_HZ (482000.0f) // Approx. 1 / (2 * PI * 1k * 330pF) from schematic.

//--- 4.2: Phase Voltage Sensing ---
#if (STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_TYPE != 0) // Not SENSOR_NONE
// Not applicable for this board
#endif

//--- 4.3: DC Bus Voltage Sensing ---
#if (STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_TYPE != 0) // Not SENSOR_NONE
/** @brief DC bus voltage measurement gain in V/V. */
#define STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_GAIN                                                                        \
    (0.008f) // Gain of the voltage sensing circuit (V/V), 1/125 per FOC SDK parameters table.
/** @brief DC bus voltage sensor output at zero input in V. */
#define STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_BIAS_V  (0.0f)   // Bias of the voltage sensing circuit (V).
/** @brief DC bus voltage measurement pole frequency in Hz. */
#define STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_POLE_HZ (132.0f) // Approx. 1 / (2 * PI * 120k * 10nF) from schematic.
#endif

//--- 4.4: DC Bus Current Sensing ---
#if (STEVAL_IPMNG8Q_DCBUS_CURRENT_SENSE_TYPE != 0)
// Not applicable for this board
#endif

//--- 4.5: Thermal Sensing ---
#if (STEVAL_IPMNG8Q_THERMAL_SENSE_TYPE == 1)                   // THERMAL_SENSOR_NTC
/** @brief Thermistor divider pull-up resistance in ohms. */
#define STEVAL_IPMNG8Q_THERMAL_PULLUP_RESISTANCE_OHM (1000.0f) // Pull-up resistor R10 (Ohm) from schematic.
/** @brief NTC thermistor beta coefficient in K. */
#define STEVAL_IPMNG8Q_THERMAL_NTC_BETA_VALUE        (3950.0f) // Assumed Beta value for typical NTC.
/** @brief NTC resistance at the nominal temperature in ohms. */
#define STEVAL_IPMNG8Q_THERMAL_NTC_NOMINAL_R_OHM                                                                       \
    (85000.0f) // Nominal resistance of NTC at 25°C (Ohm), per manual section 6.1.
/** @brief NTC reference temperature in degrees Celsius. */
#define STEVAL_IPMNG8Q_THERMAL_NTC_NOMINAL_TEMP_C (25.0f) // Nominal temperature (°C).
#endif

/** @} */ // end of hal_steval_ipmng8q_circuits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_steval_ipmng8q_mapping Default Parameter Mapping
 * @ingroup hal_steval_ipmng8q
 * @brief This section maps the board-specific parameters to the generic 'MY_BOARD_' macros.
 * @{
 */
//-------------------------------------------------------------------------------------------------
#if defined(STEVAL_IPMNG8Q_IS_DEFAULT_PARAM)

// Nameplate
/** @brief Alias for @c STEVAL_IPMNG8Q_NAME (board name or hardware revision). */
#define MY_BOARD_NAME                 STEVAL_IPMNG8Q_NAME
/** @brief Alias for @c STEVAL_IPMNG8Q_GATE_DRIVER_IC (gate driver part number). */
#define MY_BOARD_GATE_DRIVER_IC       STEVAL_IPMNG8Q_GATE_DRIVER_IC
/** @brief Alias for @c STEVAL_IPMNG8Q_MOSFET_PART_NUMBER (power switch part number). */
#define MY_BOARD_MOSFET_PART_NUMBER   STEVAL_IPMNG8Q_MOSFET_PART_NUMBER
/** @brief Alias for @c STEVAL_IPMNG8Q_CURRENT_SENSOR_MODEL (current sensor or amplifier model). */
#define MY_BOARD_CURRENT_SENSOR_MODEL STEVAL_IPMNG8Q_CURRENT_SENSOR_MODEL
/** @brief Alias for @c STEVAL_IPMNG8Q_THERMAL_SENSOR_MODEL (temperature sensor or thermal fault indicator model). */
#define MY_BOARD_THERMAL_SENSOR_MODEL STEVAL_IPMNG8Q_THERMAL_SENSOR_MODEL

// Operating Limits
/** @brief Alias for @c STEVAL_IPMNG8Q_VBUS_MIN_V (minimum DC bus voltage in V). */
#define MY_BOARD_VBUS_MIN_V         STEVAL_IPMNG8Q_VBUS_MIN_V
/** @brief Alias for @c STEVAL_IPMNG8Q_VBUS_MAX_V (upper DC bus voltage setting in V). */
#define MY_BOARD_VBUS_MAX_V         STEVAL_IPMNG8Q_VBUS_MAX_V
/** @brief Alias for @c STEVAL_IPMNG8Q_CURRENT_MAX_RMS_A (continuous phase current setting in A RMS). */
#define MY_BOARD_CURRENT_MAX_RMS_A  STEVAL_IPMNG8Q_CURRENT_MAX_RMS_A
/** @brief Alias for @c STEVAL_IPMNG8Q_CURRENT_MAX_PEAK_A (peak phase current setting in A). */
#define MY_BOARD_CURRENT_MAX_PEAK_A STEVAL_IPMNG8Q_CURRENT_MAX_PEAK_A
/** @brief Alias for @c STEVAL_IPMNG8Q_TEMP_MAX_C (upper temperature setting in degrees Celsius). */
#define MY_BOARD_TEMP_MAX_C         STEVAL_IPMNG8Q_TEMP_MAX_C

// Sensing Topology
/** @brief Alias for @c STEVAL_IPMNG8Q_PH_CURRENT_SENSE_TYPE (phase current sensor type code). */
#define MY_BOARD_PH_CURRENT_SENSE_TYPE     STEVAL_IPMNG8Q_PH_CURRENT_SENSE_TYPE
/** @brief Alias for @c STEVAL_IPMNG8Q_PH_CURRENT_SENSE_TOPOLOGY (phase current sensor placement code). */
#define MY_BOARD_PH_CURRENT_SENSE_TOPOLOGY STEVAL_IPMNG8Q_PH_CURRENT_SENSE_TOPOLOGY
/** @brief Alias for @c STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_TYPE (phase voltage measurement reference code). */
#define MY_BOARD_PH_VOLTAGE_SENSE_TYPE     STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_TYPE (DC bus voltage measurement reference code). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_TYPE  STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c STEVAL_IPMNG8Q_DCBUS_CURRENT_SENSE_TYPE (DC bus current sensor type code). */
#define MY_BOARD_DCBUS_CURRENT_SENSE_TYPE  STEVAL_IPMNG8Q_DCBUS_CURRENT_SENSE_TYPE
/** @brief Alias for @c STEVAL_IPMNG8Q_THERMAL_SENSE_TYPE (temperature sensor type code). */
#define MY_BOARD_THERMAL_SENSE_TYPE        STEVAL_IPMNG8Q_THERMAL_SENSE_TYPE

// Sensing Circuit Parameters
/** @brief Alias for @c STEVAL_IPMNG8Q_PH_SHUNT_RESISTANCE_OHM (phase current shunt resistance in ohms). */
#define MY_BOARD_PH_SHUNT_RESISTANCE_OHM       STEVAL_IPMNG8Q_PH_SHUNT_RESISTANCE_OHM
/** @brief Alias for @c STEVAL_IPMNG8Q_PH_CSA_GAIN_V_V (phase shunt amplifier voltage gain in V/V). */
#define MY_BOARD_PH_CSA_GAIN_V_V               STEVAL_IPMNG8Q_PH_CSA_GAIN_V_V
/** @brief Alias for @c STEVAL_IPMNG8Q_PH_CSA_BIAS_V (phase shunt amplifier output bias in V). */
#define MY_BOARD_PH_CSA_BIAS_V                 STEVAL_IPMNG8Q_PH_CSA_BIAS_V
/** @brief Alias for @c STEVAL_IPMNG8Q_PH_CURRENT_SENSE_POLE_HZ (phase current measurement pole frequency in Hz). */
#define MY_BOARD_PH_CURRENT_SENSE_POLE_HZ      STEVAL_IPMNG8Q_PH_CURRENT_SENSE_POLE_HZ
/**
 * @brief Phase voltage measurement gain in V/V for the selected board.
 * @warning The preset omits @c STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_GAIN.
 * Check the sensing capability before using this alias.
 */
#define MY_BOARD_PH_VOLTAGE_SENSE_GAIN         STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_GAIN
/**
 * @brief Phase voltage sensor output at zero input in V for the selected board.
 * @warning The preset omits @c STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_BIAS_V.
 * Check the sensing capability before using this alias.
 */
#define MY_BOARD_PH_VOLTAGE_SENSE_BIAS_V       STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_BIAS_V
/**
 * @brief Phase voltage measurement pole frequency in Hz for the selected board.
 * @warning The preset omits @c STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_POLE_HZ.
 * Check the sensing capability before using this alias.
 */
#define MY_BOARD_PH_VOLTAGE_SENSE_POLE_HZ      STEVAL_IPMNG8Q_PH_VOLTAGE_SENSE_POLE_HZ
/** @brief Alias for @c STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_GAIN (DC bus voltage measurement gain in V/V). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_GAIN      STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_GAIN
/** @brief Alias for @c STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_BIAS_V (DC bus voltage sensor output at zero input in V). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_BIAS_V    STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_BIAS_V
/** @brief Alias for @c STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_POLE_HZ (DC bus voltage measurement pole frequency in Hz). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_POLE_HZ   STEVAL_IPMNG8Q_DCBUS_VOLTAGE_SENSE_POLE_HZ
/** @brief Alias for @c STEVAL_IPMNG8Q_THERMAL_PULLUP_RESISTANCE_OHM (thermistor divider pull-up resistance in ohms). */
#define MY_BOARD_THERMAL_PULLUP_RESISTANCE_OHM STEVAL_IPMNG8Q_THERMAL_PULLUP_RESISTANCE_OHM
/** @brief Alias for @c STEVAL_IPMNG8Q_THERMAL_NTC_BETA_VALUE (NTC thermistor beta coefficient in K). */
#define MY_BOARD_THERMAL_NTC_BETA_VALUE        STEVAL_IPMNG8Q_THERMAL_NTC_BETA_VALUE
/** @brief Alias for @c STEVAL_IPMNG8Q_THERMAL_NTC_NOMINAL_R_OHM (NTC resistance at the nominal temperature in ohms). */
#define MY_BOARD_THERMAL_NTC_NOMINAL_R_OHM     STEVAL_IPMNG8Q_THERMAL_NTC_NOMINAL_R_OHM
/** @brief Alias for @c STEVAL_IPMNG8Q_THERMAL_NTC_NOMINAL_TEMP_C (NTC reference temperature in degrees Celsius). */
#define MY_BOARD_THERMAL_NTC_NOMINAL_TEMP_C    STEVAL_IPMNG8Q_THERMAL_NTC_NOMINAL_TEMP_C

#endif // STEVAL_IPMNG8Q_IS_DEFAULT_PARAM

/** @} */ // end of hal_steval_ipmng8q_mapping
//=================================================================================================

/** @} */ // end of hal_steval_ipmng8q

#ifdef __cplusplus
}
#endif

#endif // MOTOR_DRIVER_HAL_STEVAL_IPMNG8Q_H
