// Archived float preset from ctl/component/hardware_preset/inverter_3ph/ST_EVLSERVO1.H. New presets are maintained in SDPE.
/**
 * @file    ST_EVLSERVO1.H
 * @brief   Hardware Abstraction Layer (HAL) for the ST EVLSERVO1 evaluation board.
 * @version 1.0
 * @date    2025-08-12
 * @author  Gemini (based on user template and ST manual um3375)
 * @note    This file contains the hardware parameters for the STMicroelectronics
 * EVLSERVO1 servo motor evaluation board. The values are derived
 * from the official user manual (um3375).
 * By defining 'EVLSERVO1_IS_DEFAULT_PARAM', these parameters can be
 * mapped to the generic 'MY_BOARD_' macros for general use.
 */

#include "inverter_3ph_general.h"

#ifndef MOTOR_DRIVER_HAL_EVLSERVO1_H
/** @brief Guard the ST_EVLSERVO1 board preset against repeated inclusion. */
#define MOTOR_DRIVER_HAL_EVLSERVO1_H

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @defgroup hal_evlservo1 EVLSERVO1 Hardware Abstraction Layer
 * @ingroup CTL_MC_PRESET
 * @brief Parameters for the ST EVLSERVO1 servo motor driver board.
 * @{
 */

//=================================================================================================
/**
 * @defgroup hal_evlservo1_nameplate Nameplate
 * @ingroup hal_evlservo1
 * @brief This section records the key hardware models of the board for identification and traceability.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Board name or hardware revision. */
#define EVLSERVO1_NAME                 "ST EVLSERVO1"
/** @brief Gate driver part number. */
#define EVLSERVO1_GATE_DRIVER_IC       "STSPIN32G4 (System-in-Package)"
/** @brief Power switch part number. */
#define EVLSERVO1_MOSFET_PART_NUMBER   "STL160N10F8"
/** @brief Current sensor or amplifier model. */
#define EVLSERVO1_CURRENT_SENSOR_MODEL "Low-side Shunt + TSV991AIQ OPAMP"
/** @brief Temperature sensor or thermal fault indicator model. */
#define EVLSERVO1_THERMAL_SENSOR_MODEL "NTC on board"

/** @} */ // end of hal_evlservo1_nameplate
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_evlservo1_limits Physical Operating Limits
 * @ingroup hal_evlservo1
 * @brief Preset operating limits. Verify these settings against the installed hardware.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Minimum DC bus voltage in V. */
#define EVLSERVO1_VBUS_MIN_V (10.0f) // Minimum DC bus operating voltage (V), per manual table 2
/** @brief Upper DC bus voltage setting in V. */
#define EVLSERVO1_VBUS_MAX_V (48.0f) // Maximum DC bus operating voltage (V), per manual table 2
/** @brief Continuous phase current setting in A RMS. */
#define EVLSERVO1_CURRENT_MAX_RMS_A                                                                                    \
    (42.0f) // Maximum continuous phase current (RMS, A) with passive cooling, per manual table 2
/** @brief Peak phase current setting in A. */
#define EVLSERVO1_CURRENT_MAX_PEAK_A (90.0f) // Maximum allowed peak phase current (Peak, A), per manual table 2
/** @brief Upper temperature setting in degrees Celsius. */
#define EVLSERVO1_TEMP_MAX_C         (85.0f) // Recommended maximum PCB operating temperature (°C), provisional default

/** @} */ // end of hal_evlservo1_limits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_evlservo1_topology Sensing Topology
 * @ingroup hal_evlservo1
 * @brief This section describes the type and layout of the onboard sensors.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Phase current sensor type code. */
#define EVLSERVO1_PH_CURRENT_SENSE_TYPE     (1) // SENSOR_TYPE_SHUNT (Triple-shunt topology)
/** @brief Phase current sensor placement code. */
#define EVLSERVO1_PH_CURRENT_SENSE_TOPOLOGY (1) // CS_TOPOLOGY_LOW_SIDE (Low-side current sensing)
/** @brief Phase voltage measurement reference code. */
#define EVLSERVO1_PH_VOLTAGE_SENSE_TYPE     (0) // VS_TYPE_NONE (No direct phase voltage sensing for FOC)
/** @brief DC bus voltage measurement reference code. */
#define EVLSERVO1_DCBUS_VOLTAGE_SENSE_TYPE  (1) // VS_TYPE_PHASE_GND (Resistive divider for Vbus)
/** @brief DC bus current sensor type code. */
#define EVLSERVO1_DCBUS_CURRENT_SENSE_TYPE  (0) // SENSOR_NONE (No DC bus current sensor present)
/** @brief Temperature sensor type code. */
#define EVLSERVO1_THERMAL_SENSE_TYPE        (1) // THERMAL_SENSOR_NTC (NTC on board)

/** @} */ // end of hal_evlservo1_topology
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_evlservo1_circuits Sensing Circuit Parameters
 * @ingroup hal_evlservo1
 * @brief This section defines the detailed electrical parameters of all sensing circuits.
 * @{
 */
//-------------------------------------------------------------------------------------------------

//--- 4.1: Phase Current Sensing ---
#if (EVLSERVO1_PH_CURRENT_SENSE_TYPE == 1) // SENSOR_TYPE_SHUNT
/** @brief Phase current shunt resistance in ohms. */
#define EVLSERVO1_PH_SHUNT_RESISTANCE_OHM                                                                              \
    (0.0005f)                             // Resistance of the shunt resistor (500 uOhm), per manual section 5.5
/** @brief Phase shunt amplifier voltage gain in V/V. */
#define EVLSERVO1_PH_CSA_GAIN_V_V (20.0f) // Amplifying network gain, per manual section 5.5
/** @brief Phase shunt amplifier output bias in V. */
#define EVLSERVO1_PH_CSA_BIAS_V   (1.65f) // Bias is VREF+/2 (3.3V / 2).
#endif
/** @brief Phase current measurement pole frequency in Hz. */
#define EVLSERVO1_PH_CURRENT_SENSE_POLE_HZ (94000.0f) // Approx. 1 / (2 * PI * 51k * 33nF) from schematic.

//--- 4.2: Phase Voltage Sensing ---
#if (EVLSERVO1_PH_VOLTAGE_SENSE_TYPE != 0) // Not SENSOR_NONE
// Not applicable for this board
#endif

//--- 4.3: DC Bus Voltage Sensing ---
#if (EVLSERVO1_DCBUS_VOLTAGE_SENSE_TYPE != 0) // Not SENSOR_NONE
/** @brief DC bus voltage measurement gain in V/V. */
#define EVLSERVO1_DCBUS_VOLTAGE_SENSE_GAIN                                                                             \
    (0.04f) // Gain of the voltage sensing circuit (V/V), attenuation is 0.04 per manual section 5.7
/** @brief DC bus voltage sensor output at zero input in V. */
#define EVLSERVO1_DCBUS_VOLTAGE_SENSE_BIAS_V  (0.0f)     // Bias of the voltage sensing circuit (V).
/** @brief DC bus voltage measurement pole frequency in Hz. */
#define EVLSERVO1_DCBUS_VOLTAGE_SENSE_POLE_HZ (55000.0f) // Approx. 1 / (2 * PI * 2.89k * 1nF) from schematic.
#endif

//--- 4.4: DC Bus Current Sensing ---
#if (EVLSERVO1_DCBUS_CURRENT_SENSE_TYPE != 0)
// Not applicable for this board
#endif

//--- 4.5: Thermal Sensing ---
#if (EVLSERVO1_THERMAL_SENSE_TYPE == 1)                   // THERMAL_SENSOR_NTC
/** @brief Thermistor divider pull-up resistance in ohms. */
#define EVLSERVO1_THERMAL_PULLUP_RESISTANCE_OHM (4700.0f) // Pull-up resistor R52 (Ohm) from schematic.
/** @brief NTC thermistor beta coefficient in K. */
#define EVLSERVO1_THERMAL_NTC_BETA_VALUE        (3455.0f) // Beta value of the NTC (K), per manual section 5.8.
/** @brief NTC resistance at the nominal temperature in ohms. */
#define EVLSERVO1_THERMAL_NTC_NOMINAL_R_OHM                                                                            \
    (10000.0f) // Nominal resistance of NTC at nominal temperature (Ohm), per manual section 5.8.
/** @brief NTC reference temperature in degrees Celsius. */
#define EVLSERVO1_THERMAL_NTC_NOMINAL_TEMP_C (25.0f) // Nominal temperature (298K), per manual section 5.8.
#endif

/** @} */ // end of hal_evlservo1_circuits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_evlservo1_mapping Default Parameter Mapping
 * @ingroup hal_evlservo1
 * @brief This section maps the board-specific parameters to the generic 'MY_BOARD_' macros.
 * @{
 */
//-------------------------------------------------------------------------------------------------
#if defined(EVLSERVO1_IS_DEFAULT_PARAM)

// Nameplate
/** @brief Alias for @c EVLSERVO1_NAME (board name or hardware revision). */
#define MY_BOARD_NAME                 EVLSERVO1_NAME
/** @brief Alias for @c EVLSERVO1_GATE_DRIVER_IC (gate driver part number). */
#define MY_BOARD_GATE_DRIVER_IC       EVLSERVO1_GATE_DRIVER_IC
/** @brief Alias for @c EVLSERVO1_MOSFET_PART_NUMBER (power switch part number). */
#define MY_BOARD_MOSFET_PART_NUMBER   EVLSERVO1_MOSFET_PART_NUMBER
/** @brief Alias for @c EVLSERVO1_CURRENT_SENSOR_MODEL (current sensor or amplifier model). */
#define MY_BOARD_CURRENT_SENSOR_MODEL EVLSERVO1_CURRENT_SENSOR_MODEL
/** @brief Alias for @c EVLSERVO1_THERMAL_SENSOR_MODEL (temperature sensor or thermal fault indicator model). */
#define MY_BOARD_THERMAL_SENSOR_MODEL EVLSERVO1_THERMAL_SENSOR_MODEL

// Operating Limits
/** @brief Alias for @c EVLSERVO1_VBUS_MIN_V (minimum DC bus voltage in V). */
#define MY_BOARD_VBUS_MIN_V         EVLSERVO1_VBUS_MIN_V
/** @brief Alias for @c EVLSERVO1_VBUS_MAX_V (upper DC bus voltage setting in V). */
#define MY_BOARD_VBUS_MAX_V         EVLSERVO1_VBUS_MAX_V
/** @brief Alias for @c EVLSERVO1_CURRENT_MAX_RMS_A (continuous phase current setting in A RMS). */
#define MY_BOARD_CURRENT_MAX_RMS_A  EVLSERVO1_CURRENT_MAX_RMS_A
/** @brief Alias for @c EVLSERVO1_CURRENT_MAX_PEAK_A (peak phase current setting in A). */
#define MY_BOARD_CURRENT_MAX_PEAK_A EVLSERVO1_CURRENT_MAX_PEAK_A
/** @brief Alias for @c EVLSERVO1_TEMP_MAX_C (upper temperature setting in degrees Celsius). */
#define MY_BOARD_TEMP_MAX_C         EVLSERVO1_TEMP_MAX_C

// Sensing Topology
/** @brief Alias for @c EVLSERVO1_PH_CURRENT_SENSE_TYPE (phase current sensor type code). */
#define MY_BOARD_PH_CURRENT_SENSE_TYPE     EVLSERVO1_PH_CURRENT_SENSE_TYPE
/** @brief Alias for @c EVLSERVO1_PH_CURRENT_SENSE_TOPOLOGY (phase current sensor placement code). */
#define MY_BOARD_PH_CURRENT_SENSE_TOPOLOGY EVLSERVO1_PH_CURRENT_SENSE_TOPOLOGY
/** @brief Alias for @c EVLSERVO1_PH_VOLTAGE_SENSE_TYPE (phase voltage measurement reference code). */
#define MY_BOARD_PH_VOLTAGE_SENSE_TYPE     EVLSERVO1_PH_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c EVLSERVO1_DCBUS_VOLTAGE_SENSE_TYPE (DC bus voltage measurement reference code). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_TYPE  EVLSERVO1_DCBUS_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c EVLSERVO1_DCBUS_CURRENT_SENSE_TYPE (DC bus current sensor type code). */
#define MY_BOARD_DCBUS_CURRENT_SENSE_TYPE  EVLSERVO1_DCBUS_CURRENT_SENSE_TYPE
/** @brief Alias for @c EVLSERVO1_THERMAL_SENSE_TYPE (temperature sensor type code). */
#define MY_BOARD_THERMAL_SENSE_TYPE        EVLSERVO1_THERMAL_SENSE_TYPE

// Sensing Circuit Parameters
/** @brief Alias for @c EVLSERVO1_PH_SHUNT_RESISTANCE_OHM (phase current shunt resistance in ohms). */
#define MY_BOARD_PH_SHUNT_RESISTANCE_OHM       EVLSERVO1_PH_SHUNT_RESISTANCE_OHM
/** @brief Alias for @c EVLSERVO1_PH_CSA_GAIN_V_V (phase shunt amplifier voltage gain in V/V). */
#define MY_BOARD_PH_CSA_GAIN_V_V               EVLSERVO1_PH_CSA_GAIN_V_V
/** @brief Alias for @c EVLSERVO1_PH_CSA_BIAS_V (phase shunt amplifier output bias in V). */
#define MY_BOARD_PH_CSA_BIAS_V                 EVLSERVO1_PH_CSA_BIAS_V
/** @brief Alias for @c EVLSERVO1_PH_CURRENT_SENSE_POLE_HZ (phase current measurement pole frequency in Hz). */
#define MY_BOARD_PH_CURRENT_SENSE_POLE_HZ      EVLSERVO1_PH_CURRENT_SENSE_POLE_HZ
/**
 * @brief Phase voltage measurement gain in V/V for the selected board.
 * @warning The preset omits @c EVLSERVO1_PH_VOLTAGE_SENSE_GAIN.
 * Check the sensing capability before using this alias.
 */
#define MY_BOARD_PH_VOLTAGE_SENSE_GAIN         EVLSERVO1_PH_VOLTAGE_SENSE_GAIN
/**
 * @brief Phase voltage sensor output at zero input in V for the selected board.
 * @warning The preset omits @c EVLSERVO1_PH_VOLTAGE_SENSE_BIAS_V.
 * Check the sensing capability before using this alias.
 */
#define MY_BOARD_PH_VOLTAGE_SENSE_BIAS_V       EVLSERVO1_PH_VOLTAGE_SENSE_BIAS_V
/**
 * @brief Phase voltage measurement pole frequency in Hz for the selected board.
 * @warning The preset omits @c EVLSERVO1_PH_VOLTAGE_SENSE_POLE_HZ.
 * Check the sensing capability before using this alias.
 */
#define MY_BOARD_PH_VOLTAGE_SENSE_POLE_HZ      EVLSERVO1_PH_VOLTAGE_SENSE_POLE_HZ
/** @brief Alias for @c EVLSERVO1_DCBUS_VOLTAGE_SENSE_GAIN (DC bus voltage measurement gain in V/V). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_GAIN      EVLSERVO1_DCBUS_VOLTAGE_SENSE_GAIN
/** @brief Alias for @c EVLSERVO1_DCBUS_VOLTAGE_SENSE_BIAS_V (DC bus voltage sensor output at zero input in V). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_BIAS_V    EVLSERVO1_DCBUS_VOLTAGE_SENSE_BIAS_V
/** @brief Alias for @c EVLSERVO1_DCBUS_VOLTAGE_SENSE_POLE_HZ (DC bus voltage measurement pole frequency in Hz). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_POLE_HZ   EVLSERVO1_DCBUS_VOLTAGE_SENSE_POLE_HZ
/** @brief Alias for @c EVLSERVO1_THERMAL_PULLUP_RESISTANCE_OHM (thermistor divider pull-up resistance in ohms). */
#define MY_BOARD_THERMAL_PULLUP_RESISTANCE_OHM EVLSERVO1_THERMAL_PULLUP_RESISTANCE_OHM
/** @brief Alias for @c EVLSERVO1_THERMAL_NTC_BETA_VALUE (NTC thermistor beta coefficient in K). */
#define MY_BOARD_THERMAL_NTC_BETA_VALUE        EVLSERVO1_THERMAL_NTC_BETA_VALUE
/** @brief Alias for @c EVLSERVO1_THERMAL_NTC_NOMINAL_R_OHM (NTC resistance at the nominal temperature in ohms). */
#define MY_BOARD_THERMAL_NTC_NOMINAL_R_OHM     EVLSERVO1_THERMAL_NTC_NOMINAL_R_OHM
/** @brief Alias for @c EVLSERVO1_THERMAL_NTC_NOMINAL_TEMP_C (NTC reference temperature in degrees Celsius). */
#define MY_BOARD_THERMAL_NTC_NOMINAL_TEMP_C    EVLSERVO1_THERMAL_NTC_NOMINAL_TEMP_C

#endif // EVLSERVO1_IS_DEFAULT_PARAM

/** @} */ // end of hal_evlservo1_mapping
//=================================================================================================

/** @} */ // end of hal_evlservo1

#ifdef __cplusplus
}
#endif

#endif // MOTOR_DRIVER_HAL_EVLSERVO1_H
