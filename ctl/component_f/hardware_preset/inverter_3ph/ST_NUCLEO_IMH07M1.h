// Archived float preset from ctl/component/hardware_preset/inverter_3ph/ST_NUCLEO_IMH07M1.h. New presets are maintained in SDPE.
/**
 * @file    ST_NUCLEO_IMH07M1.h
 * @brief   Hardware Abstraction Layer (HAL) for the ST X-NUCLEO-IHM07M1 expansion board.
 * @version 1.0
 * @date    2025-08-12
 * @author  Gemini (based on user template and ST manual um1943)
 * @note    This file contains the hardware parameters for the STMicroelectronics
 * X-NUCLEO-IHM07M1 motor driver expansion board. The values are derived
 * from the official user manual (um1943).
 * By defining 'X_NUCLEO_IHM07M1_IS_DEFAULT_PARAM', these parameters can be
 * mapped to the generic 'MY_BOARD_' macros for general use.
 */

#include "inverter_3ph_general.h"

#ifndef MOTOR_DRIVER_HAL_X_NUCLEO_IHM07M1_H
/** @brief Guard the ST_NUCLEO_IMH07M1 board preset against repeated inclusion. */
#define MOTOR_DRIVER_HAL_X_NUCLEO_IHM07M1_H

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @defgroup hal_x_nucleo_ihm07m1 X-NUCLEO-IHM07M1 Hardware Abstraction Layer
 * @ingroup CTL_MC_PRESET
 * @brief Parameters for the ST X-NUCLEO-IHM07M1 motor driver board.
 * @details reference https://www.st.com.cn/zh/ecosystems/x-nucleo-ihm07m1.html
 * @{
 */

//=================================================================================================
/**
 * @defgroup hal_x_nucleo_ihm07m1_nameplate Nameplate
 * @ingroup hal_x_nucleo_ihm07m1
 * @brief This section records the key hardware models of the board for identification and traceability.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Board name or hardware revision. */
#define X_NUCLEO_IHM07M1_NAME                 "ST X-NUCLEO-IHM07M1"
/** @brief Gate driver part number. */
#define X_NUCLEO_IHM07M1_GATE_DRIVER_IC       "L6230"
/** @brief Power switch part number. */
#define X_NUCLEO_IHM07M1_MOSFET_PART_NUMBER   "Integrated in L6230"
/** @brief Current sensor or amplifier model. */
#define X_NUCLEO_IHM07M1_CURRENT_SENSOR_MODEL "Low-side Shunt + TSV994IPT OPAMP"
/** @brief Temperature sensor or thermal fault indicator model. */
#define X_NUCLEO_IHM07M1_THERMAL_SENSOR_MODEL "NTC on board (RS model 742-8420)"

/** @} */ // end of hal_x_nucleo_ihm07m1_nameplate
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_x_nucleo_ihm07m1_limits Physical Operating Limits
 * @ingroup hal_x_nucleo_ihm07m1
 * @brief Preset operating limits. Verify these settings against the installed hardware.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Minimum DC bus voltage in V. */
#define X_NUCLEO_IHM07M1_VBUS_MIN_V        (8.0f)  // Minimum DC bus operating voltage (V), per manual section 1.1
/** @brief Upper DC bus voltage setting in V. */
#define X_NUCLEO_IHM07M1_VBUS_MAX_V        (48.0f) // Maximum DC bus operating voltage (V), per manual section 1.1
/** @brief Continuous phase current setting in A RMS. */
#define X_NUCLEO_IHM07M1_CURRENT_MAX_RMS_A (1.4f)  // Maximum continuous phase current (RMS, A), per manual section 1.1
/** @brief Peak phase current setting in A. */
#define X_NUCLEO_IHM07M1_CURRENT_MAX_PEAK_A                                                                            \
    (2.8f)                                  // Maximum allowed peak phase current (Peak, A), per manual section 1.1
/** @brief Upper temperature setting in degrees Celsius. */
#define X_NUCLEO_IHM07M1_TEMP_MAX_C (85.0f) // Recommended maximum PCB operating temperature (°C), provisional default

/** @} */ // end of hal_x_nucleo_ihm07m1_limits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_x_nucleo_ihm07m1_topology Sensing Topology
 * @ingroup hal_x_nucleo_ihm07m1
 * @brief This section describes the type and layout of the onboard sensors.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Phase current sensor type code. */
#define X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_TYPE     (1) // SENSOR_TYPE_SHUNT (Three-shunt and single-shunt configurable)
/** @brief Phase current sensor placement code. */
#define X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_TOPOLOGY (1) // CS_TOPOLOGY_LOW_SIDE (Low-side current sensing)
/** @brief Phase voltage measurement reference code. */
#define X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_TYPE     (1) // VS_TYPE_PHASE_GND (Resistive divider for BEMF)
/** @brief DC bus voltage measurement reference code. */
#define X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_TYPE  (1) // VS_TYPE_PHASE_GND (Resistive divider for Vbus)
/** @brief DC bus current sensor type code. */
#define X_NUCLEO_IHM07M1_DCBUS_CURRENT_SENSE_TYPE  (0) // SENSOR_NONE (No DC bus current sensor present)
/** @brief Temperature sensor type code. */
#define X_NUCLEO_IHM07M1_THERMAL_SENSE_TYPE        (1) // THERMAL_SENSOR_NTC (NTC on board)

/** @} */ // end of hal_x_nucleo_ihm07m1_topology
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_x_nucleo_ihm07m1_circuits Sensing Circuit Parameters
 * @ingroup hal_x_nucleo_ihm07m1
 * @brief This section defines the detailed electrical parameters of all sensing circuits.
 * @{
 */
//-------------------------------------------------------------------------------------------------

//--- 4.1: Phase Current Sensing ---
#if (X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_TYPE == 1) // SENSOR_TYPE_SHUNT
/** @brief Phase current shunt resistance in ohms. */
#define X_NUCLEO_IHM07M1_PH_SHUNT_RESISTANCE_OHM                                                                       \
    (0.33f) // Resistance of the shunt resistor (Ohm), per schematic (R43, R44, R45).
/** @brief Phase shunt amplifier voltage gain in V/V. */
#define X_NUCLEO_IHM07M1_PH_CSA_GAIN_V_V (1.53f) // Overall Gain AV=1.53, per schematic.
/** @brief Phase shunt amplifier output bias in V. */
#define X_NUCLEO_IHM07M1_PH_CSA_BIAS_V   (1.65f) // Bias is typically VREF/2 (3.3V / 2).
#endif
/** @brief Phase current measurement pole frequency in Hz. */
#define X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_POLE_HZ (353000.0f) // 1 / (2 * PI * 680 * 680pF)

//--- 4.2: Phase Voltage Sensing ---
#if (X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_TYPE != 0) // Not SENSOR_NONE
/** @brief Phase voltage measurement gain in V/V. */
#define X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_GAIN                                                                         \
    (0.08333f) // Gain of the voltage sensing circuit (V/V), R40/(R39+R40) = 10k/(10k+10k) is not correct. Assumed 10k/110k for BEMF.
/** @brief Phase voltage sensor output at zero input in V. */
#define X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_BIAS_V                                                                       \
    (0.0f) // Bias of the voltage sensing circuit (V), passive divider to GND.
/** @brief Phase voltage measurement pole frequency in Hz. */
#define X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_POLE_HZ (1000.0f) // Assumed filter bandwidth.
#endif

//--- 4.3: DC Bus Voltage Sensing ---
#if (X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_TYPE != 0) // Not SENSOR_NONE
/** @brief DC bus voltage measurement gain in V/V. */
#define X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_GAIN                                                                      \
    (0.0522f) // Gain of the voltage sensing circuit (V/V), R18 / (R17 + R18) = 9.31k / (169k + 9.31k).
/** @brief DC bus voltage sensor output at zero input in V. */
#define X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_BIAS_V (0.0f) // Bias of the voltage sensing circuit (V).
/** @brief DC bus voltage measurement pole frequency in Hz. */
#define X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_POLE_HZ                                                                   \
    (19280.0f) // Filter bandwidth 1/(2*pi*(R17||R18)*C14) = 1/(2*pi*8.83k*4.7nF)
#endif

//--- 4.4: DC Bus Current Sensing ---
#if (X_NUCLEO_IHM07M1_DCBUS_CURRENT_SENSE_TYPE != 0)
// Not applicable for this board
#endif

//--- 4.5: Thermal Sensing ---
#if (X_NUCLEO_IHM07M1_THERMAL_SENSE_TYPE == 1)                   // THERMAL_SENSOR_NTC
/** @brief Thermistor divider pull-up resistance in ohms. */
#define X_NUCLEO_IHM07M1_THERMAL_PULLUP_RESISTANCE_OHM (4700.0f) // Pull-up resistor R20 (Ohm).
/** @brief NTC thermistor beta coefficient in K. */
#define X_NUCLEO_IHM07M1_THERMAL_NTC_BETA_VALUE        (3950.0f) // Assumed Beta value for typical 10k NTC.
/** @brief NTC resistance at the nominal temperature in ohms. */
#define X_NUCLEO_IHM07M1_THERMAL_NTC_NOMINAL_R_OHM                                                                     \
    (10000.0f) // Nominal resistance of NTC R19 at nominal temperature (Ohm).
/** @brief NTC reference temperature in degrees Celsius. */
#define X_NUCLEO_IHM07M1_THERMAL_NTC_NOMINAL_TEMP_C (25.0f) // Assumed nominal temperature (°C).
#endif

/** @} */ // end of hal_x_nucleo_ihm07m1_circuits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_x_nucleo_ihm07m1_mapping Default Parameter Mapping
 * @ingroup hal_x_nucleo_ihm07m1
 * @brief This section maps the board-specific parameters to the generic 'MY_BOARD_' macros.
 * @{
 */
//-------------------------------------------------------------------------------------------------
#if defined(X_NUCLEO_IHM07M1_IS_DEFAULT_PARAM)

// Nameplate
/** @brief Alias for @c X_NUCLEO_IHM07M1_NAME (board name or hardware revision). */
#define MY_BOARD_NAME                 X_NUCLEO_IHM07M1_NAME
/** @brief Alias for @c X_NUCLEO_IHM07M1_GATE_DRIVER_IC (gate driver part number). */
#define MY_BOARD_GATE_DRIVER_IC       X_NUCLEO_IHM07M1_GATE_DRIVER_IC
/** @brief Alias for @c X_NUCLEO_IHM07M1_MOSFET_PART_NUMBER (power switch part number). */
#define MY_BOARD_MOSFET_PART_NUMBER   X_NUCLEO_IHM07M1_MOSFET_PART_NUMBER
/** @brief Alias for @c X_NUCLEO_IHM07M1_CURRENT_SENSOR_MODEL (current sensor or amplifier model). */
#define MY_BOARD_CURRENT_SENSOR_MODEL X_NUCLEO_IHM07M1_CURRENT_SENSOR_MODEL
/** @brief Alias for @c X_NUCLEO_IHM07M1_THERMAL_SENSOR_MODEL (temperature sensor or thermal fault indicator model). */
#define MY_BOARD_THERMAL_SENSOR_MODEL X_NUCLEO_IHM07M1_THERMAL_SENSOR_MODEL

// Operating Limits
/** @brief Alias for @c X_NUCLEO_IHM07M1_VBUS_MIN_V (minimum DC bus voltage in V). */
#define MY_BOARD_VBUS_MIN_V         X_NUCLEO_IHM07M1_VBUS_MIN_V
/** @brief Alias for @c X_NUCLEO_IHM07M1_VBUS_MAX_V (upper DC bus voltage setting in V). */
#define MY_BOARD_VBUS_MAX_V         X_NUCLEO_IHM07M1_VBUS_MAX_V
/** @brief Alias for @c X_NUCLEO_IHM07M1_CURRENT_MAX_RMS_A (continuous phase current setting in A RMS). */
#define MY_BOARD_CURRENT_MAX_RMS_A  X_NUCLEO_IHM07M1_CURRENT_MAX_RMS_A
/** @brief Alias for @c X_NUCLEO_IHM07M1_CURRENT_MAX_PEAK_A (peak phase current setting in A). */
#define MY_BOARD_CURRENT_MAX_PEAK_A X_NUCLEO_IHM07M1_CURRENT_MAX_PEAK_A
/** @brief Alias for @c X_NUCLEO_IHM07M1_TEMP_MAX_C (upper temperature setting in degrees Celsius). */
#define MY_BOARD_TEMP_MAX_C         X_NUCLEO_IHM07M1_TEMP_MAX_C

// Sensing Topology
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_TYPE (phase current sensor type code). */
#define MY_BOARD_PH_CURRENT_SENSE_TYPE     X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_TYPE
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_TOPOLOGY (phase current sensor placement code). */
#define MY_BOARD_PH_CURRENT_SENSE_TOPOLOGY X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_TOPOLOGY
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_TYPE (phase voltage measurement reference code). */
#define MY_BOARD_PH_VOLTAGE_SENSE_TYPE     X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_TYPE (DC bus voltage measurement reference code). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_TYPE  X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c X_NUCLEO_IHM07M1_DCBUS_CURRENT_SENSE_TYPE (DC bus current sensor type code). */
#define MY_BOARD_DCBUS_CURRENT_SENSE_TYPE  X_NUCLEO_IHM07M1_DCBUS_CURRENT_SENSE_TYPE
/** @brief Alias for @c X_NUCLEO_IHM07M1_THERMAL_SENSE_TYPE (temperature sensor type code). */
#define MY_BOARD_THERMAL_SENSE_TYPE        X_NUCLEO_IHM07M1_THERMAL_SENSE_TYPE

// Sensing Circuit Parameters
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_SHUNT_RESISTANCE_OHM (phase current shunt resistance in ohms). */
#define MY_BOARD_PH_SHUNT_RESISTANCE_OHM       X_NUCLEO_IHM07M1_PH_SHUNT_RESISTANCE_OHM
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_CSA_GAIN_V_V (phase shunt amplifier voltage gain in V/V). */
#define MY_BOARD_PH_CSA_GAIN_V_V               X_NUCLEO_IHM07M1_PH_CSA_GAIN_V_V
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_CSA_BIAS_V (phase shunt amplifier output bias in V). */
#define MY_BOARD_PH_CSA_BIAS_V                 X_NUCLEO_IHM07M1_PH_CSA_BIAS_V
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_POLE_HZ (phase current measurement pole frequency in Hz). */
#define MY_BOARD_PH_CURRENT_SENSE_POLE_HZ      X_NUCLEO_IHM07M1_PH_CURRENT_SENSE_POLE_HZ
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_GAIN (phase voltage measurement gain in V/V). */
#define MY_BOARD_PH_VOLTAGE_SENSE_GAIN         X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_GAIN
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_BIAS_V (phase voltage sensor output at zero input in V). */
#define MY_BOARD_PH_VOLTAGE_SENSE_BIAS_V       X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_BIAS_V
/** @brief Alias for @c X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_POLE_HZ (phase voltage measurement pole frequency in Hz). */
#define MY_BOARD_PH_VOLTAGE_SENSE_POLE_HZ      X_NUCLEO_IHM07M1_PH_VOLTAGE_SENSE_POLE_HZ
/** @brief Alias for @c X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_GAIN (DC bus voltage measurement gain in V/V). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_GAIN      X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_GAIN
/** @brief Alias for @c X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_BIAS_V (DC bus voltage sensor output at zero input in V). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_BIAS_V    X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_BIAS_V
/** @brief Alias for @c X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_POLE_HZ (DC bus voltage measurement pole frequency in Hz). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_POLE_HZ   X_NUCLEO_IHM07M1_DCBUS_VOLTAGE_SENSE_POLE_HZ
/** @brief Alias for @c X_NUCLEO_IHM07M1_THERMAL_PULLUP_RESISTANCE_OHM (thermistor divider pull-up resistance in ohms). */
#define MY_BOARD_THERMAL_PULLUP_RESISTANCE_OHM X_NUCLEO_IHM07M1_THERMAL_PULLUP_RESISTANCE_OHM
/** @brief Alias for @c X_NUCLEO_IHM07M1_THERMAL_NTC_BETA_VALUE (NTC thermistor beta coefficient in K). */
#define MY_BOARD_THERMAL_NTC_BETA_VALUE        X_NUCLEO_IHM07M1_THERMAL_NTC_BETA_VALUE
/** @brief Alias for @c X_NUCLEO_IHM07M1_THERMAL_NTC_NOMINAL_R_OHM (NTC resistance at the nominal temperature in ohms). */
#define MY_BOARD_THERMAL_NTC_NOMINAL_R_OHM     X_NUCLEO_IHM07M1_THERMAL_NTC_NOMINAL_R_OHM
/** @brief Alias for @c X_NUCLEO_IHM07M1_THERMAL_NTC_NOMINAL_TEMP_C (NTC reference temperature in degrees Celsius). */
#define MY_BOARD_THERMAL_NTC_NOMINAL_TEMP_C    X_NUCLEO_IHM07M1_THERMAL_NTC_NOMINAL_TEMP_C

#endif // X_NUCLEO_IHM07M1_IS_DEFAULT_PARAM

/** @} */ // end of hal_x_nucleo_ihm07m1_mapping
//=================================================================================================

/** @} */ // end of hal_x_nucleo_ihm07m1

#ifdef __cplusplus
}
#endif

#endif // MOTOR_DRIVER_HAL_X_NUCLEO_IHM07M1_H
