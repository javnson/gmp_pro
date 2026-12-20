// Archived float preset from ctl/component/hardware_preset/inverter_3ph/TI_BOOSTXL_DRV8301.h. New presets are maintained in SDPE.
/**
 * @file    TI_BOOSTXL_DRV8301.h
 * @brief   Hardware Abstraction Layer (HAL) for the BOOSTXL-DRV8301 motor driver board.
 * @version 2.2
 * @date    2025-08-12
 * @author  Gemini (based on user template and TI manual slvu974.pdf)
 * @note    This file contains the hardware parameters for the Texas Instruments
 * BOOSTXL-DRV8301 Motor Drive BoosterPack. The values are derived from
 * the official hardware user's guide (slvu974.pdf).
 * By defining 'BOOSTXL_DRV8301_IS_DEFAULT_PARAM', these parameters can be
 * mapped to the generic 'MY_BOARD_' macros for general use.
 */

#include "inverter_3ph_general.h"

#ifndef MOTOR_DRIVER_HAL_DRV8301_BOOSTERPACK_H
/** @brief Guard the TI_BOOSTXL_DRV8301 board preset against repeated inclusion. */
#define MOTOR_DRIVER_HAL_DRV8301_BOOSTERPACK_H

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @defgroup hal_boostxl_drv8301 BOOSTXL-DRV8301 Hardware Abstraction Layer
 * @ingroup CTL_MC_PRESET
 * @brief Parameters for the TI BOOSTXL-DRV8301 motor driver board.
 * @details reference: https://www.ti.com.cn/tool/cn/BOOSTXL-DRV8301
 * hardware document: https://www.ti.com.cn/lit/ug/slvu974/slvu974.pdf
 * @{
 */

//=================================================================================================
/**
 * @defgroup hal_drv8301_nameplate Nameplate
 * @ingroup hal_boostxl_drv8301
 * @brief This section records the key hardware models of the board for identification and traceability.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Board name or hardware revision. */
#define BOOSTXL_DRV8301_NAME                 "BOOSTXL-DRV8301 REVB"
/** @brief Gate driver part number. */
#define BOOSTXL_DRV8301_GATE_DRIVER_IC       "DRV8301"
/** @brief Power switch part number. */
#define BOOSTXL_DRV8301_MOSFET_PART_NUMBER   "CSD18533Q5A"
/** @brief Current sensor or amplifier model. */
#define BOOSTXL_DRV8301_CURRENT_SENSOR_MODEL "Shunt + DRV8301 Internal Amp / OPA2374"
/** @brief Temperature sensor or thermal fault indicator model. */
#define BOOSTXL_DRV8301_THERMAL_SENSOR_MODEL "Internal to DRV8301 (via nOCTW pin)"

/** @} */ // end of hal_drv8301_nameplate
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_drv8301_limits Physical Operating Limits
 * @ingroup hal_boostxl_drv8301
 * @brief Preset operating limits. Verify these settings against the installed hardware.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Minimum DC bus voltage in V. */
#define BOOSTXL_DRV8301_VBUS_MIN_V        (6.0f)  // Minimum DC bus operating voltage (V), per manual section 2.1
/** @brief Upper DC bus voltage setting in V. */
#define BOOSTXL_DRV8301_VBUS_MAX_V        (24.0f) // Maximum DC bus operating voltage (V), per manual section 2.1
/** @brief Continuous phase current setting in A RMS. */
#define BOOSTXL_DRV8301_CURRENT_MAX_RMS_A (10.0f) // Maximum continuous phase current (RMS, A), per manual section 2.1
/** @brief Peak phase current setting in A. */
#define BOOSTXL_DRV8301_CURRENT_MAX_PEAK_A                                                                             \
    (14.0f) // Maximum allowed peak phase current (Peak, A), per manual section 2.1
/** @brief Upper temperature setting in degrees Celsius. */
#define BOOSTXL_DRV8301_TEMP_MAX_C                                                                                     \
    (85.0f) // Recommended maximum operating temperature for the power stage (°C). Not specified, using a provisional default.

/** @} */ // end of hal_drv8301_limits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_drv8301_topology Sensing Topology
 * @ingroup hal_boostxl_drv8301
 * @brief This section describes the type and layout of the onboard sensors.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Phase current sensor type code. */
#define BOOSTXL_DRV8301_PH_CURRENT_SENSE_TYPE     (1) // SENSOR_TYPE_SHUNT (Low-side shunts, manual section 5.2)
/** @brief Phase current sensor placement code. */
#define BOOSTXL_DRV8301_PH_CURRENT_SENSE_TOPOLOGY (1) // CS_TOPOLOGY_LOW_SIDE (Per phase low-side sensing)
/** @brief Phase voltage measurement reference code. */
#define BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_TYPE     (1) // VS_TYPE_PHASE_GND (Resistive divider to GND, manual section 5.1)
/** @brief DC bus voltage measurement reference code. */
#define BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_TYPE  (1) // VS_TYPE_PHASE_GND (Resistive divider to GND, manual section 5.1)
/** @brief DC bus current sensor type code. */
#define BOOSTXL_DRV8301_DCBUS_CURRENT_SENSE_TYPE  (0) // SENSOR_NONE (No DC bus current sensor present)
/** @brief Temperature sensor type code. */
#define BOOSTXL_DRV8301_THERMAL_SENSE_TYPE        (0) // SENSOR_NONE (No direct analog thermal sensor for MCU, only fault pin)

/** @} */ // end of hal_drv8301_topology
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_drv8301_circuits Sensing Circuit Parameters
 * @ingroup hal_boostxl_drv8301
 * @brief This section defines the detailed electrical parameters of all sensing circuits.
 * @{
 */
//-------------------------------------------------------------------------------------------------

//--- 4.1: Phase Current Sensing ---
#if (BOOSTXL_DRV8301_PH_CURRENT_SENSE_TYPE == 1)        // SENSOR_TYPE_SHUNT
/** @brief Phase current shunt resistance in ohms. */
#define BOOSTXL_DRV8301_PH_SHUNT_RESISTANCE_OHM (0.01f) // Resistance of the shunt resistor (R34), Ohm.
/** @brief Phase shunt amplifier voltage gain in V/V. */
#define BOOSTXL_DRV8301_PH_CSA_GAIN_V_V                                                                                \
    (10.0f) // Gain of the Current Sense Amplifier (V/V). Set to 10 for both DRV8301 internal and external OPA2374 (R43/R44).
/** @brief Phase shunt amplifier output bias in V. */
#define BOOSTXL_DRV8301_PH_CSA_BIAS_V (1.65f) // Bias voltage of the amplifier's output (V), 3.3V / 2.
#endif
/** @brief Phase current measurement pole frequency in Hz. */
#define BOOSTXL_DRV8301_PH_CURRENT_SENSE_POLE_HZ                                                                       \
    (79500.0f) // Filter bandwidth. Calculated from schematic: 1/(2*pi*(R44+R45)*C31) = 1/(2*pi*2k*1nF)

//--- 4.2: Phase Voltage Sensing ---
#if (BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_TYPE != 0) // Not SENSOR_NONE
/** @brief Phase voltage measurement gain in V/V. */
#define BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_GAIN                                                                          \
    (0.1254f) // Gain of the voltage sensing circuit (V/V), R38 / (R37 + R38) = 4.99k / (34.8k + 4.99k)
/** @brief Phase voltage sensor output at zero input in V. */
#define BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_BIAS_V                                                                        \
    (0.0f) // Bias of the voltage sensing circuit (V), passive divider to GND.
/** @brief Phase voltage measurement pole frequency in Hz. */
#define BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_POLE_HZ                                                                       \
    (364.692f) // Filter bandwidth of the signal path (Hz), as stated in manual section 5.1.
#endif

//--- 4.3: DC Bus Voltage Sensing ---
#if (BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_TYPE != 0)            // Not SENSOR_NONE
/** @brief DC bus voltage measurement gain in V/V. */
#define BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_GAIN    (0.1254f)  // Gain of the voltage sensing circuit (V/V)
/** @brief DC bus voltage sensor output at zero input in V. */
#define BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_BIAS_V  (0.0f)     // Bias of the voltage sensing circuit (V)
/** @brief DC bus voltage measurement pole frequency in Hz. */
#define BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_POLE_HZ (364.692f) // Filter bandwidth of the signal path (Hz)
#endif

//--- 4.4: DC Bus Current Sensing ---
#if (BOOSTXL_DRV8301_DCBUS_CURRENT_SENSE_TYPE == 1)           // SENSOR_TYPE_SHUNT
/** @brief DC bus current shunt resistance in ohms. */
#define BOOSTXL_DRV8301_DCBUS_SHUNT_RESISTANCE_OHM  (0.0f)    // Not applicable
/** @brief DC bus shunt amplifier voltage gain in V/V. */
#define BOOSTXL_DRV8301_DCBUS_CSA_GAIN_V_V          (0.0f)    // Not applicable
/** @brief DC bus shunt amplifier output bias in V. */
#define BOOSTXL_DRV8301_DCBUS_CSA_BIAS_V            (0.0f)    // Not applicable
/** @brief DC bus current measurement pole frequency in Hz. */
#define BOOSTXL_DRV8301_DCBUS_CURRENT_SENSE_POLE_HZ (0.0f)    // Not applicable
#elif (BOOSTXL_DRV8301_DCBUS_CURRENT_SENSE_TYPE == 2)         // SENSOR_TYPE_HALL
/** @brief DC bus current sensor sensitivity in mV/A. */
#define BOOSTXL_DRV8301_DCBUS_CURRENT_SENSITIVITY_MV_A (0.0f) // Not applicable
/** @brief DC bus current sensor output at zero current in V. */
#define BOOSTXL_DRV8301_DCBUS_CURRENT_ZERO_BIAS_V      (0.0f) // Not applicable
/** @brief DC bus current measurement pole frequency in Hz. */
#define BOOSTXL_DRV8301_DCBUS_CURRENT_SENSE_POLE_HZ    (0.0f) // Not applicable
#endif

//--- 4.5: Thermal Sensing ---
#if (BOOSTXL_DRV8301_THERMAL_SENSE_TYPE == 1)                // THERMAL_SENSOR_NTC
/** @brief Thermistor divider pull-up resistance in ohms. */
#define BOOSTXL_DRV8301_THERMAL_PULLUP_RESISTANCE_OHM (0.0f) // Not applicable
/** @brief NTC thermistor beta coefficient in K. */
#define BOOSTXL_DRV8301_THERMAL_NTC_BETA_VALUE        (0.0f) // Not applicable
/** @brief NTC resistance at the nominal temperature in ohms. */
#define BOOSTXL_DRV8301_THERMAL_NTC_NOMINAL_R_OHM     (0.0f) // Not applicable
/** @brief NTC reference temperature in degrees Celsius. */
#define BOOSTXL_DRV8301_THERMAL_NTC_NOMINAL_TEMP_C    (0.0f) // Not applicable
#elif (BOOSTXL_DRV8301_THERMAL_SENSE_TYPE == 3)              // THERMAL_SENSOR_IC
/** @brief Temperature sensor slope in mV per degree Celsius. */
#define BOOSTXL_DRV8301_THERMAL_IC_SENSITIVITY_MV_C (0.0f)   // Not applicable
/** @brief Temperature sensor output at zero degrees Celsius in V. */
#define BOOSTXL_DRV8301_THERMAL_IC_OFFSET_V         (0.0f)   // Not applicable
#endif

/** @} */ // end of hal_drv8301_circuits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_drv8301_mapping Default Parameter Mapping
 * @ingroup hal_boostxl_drv8301
 * @brief This section maps the board-specific parameters to the generic 'MY_BOARD_' macros.
 * @{
 */
//-------------------------------------------------------------------------------------------------
#if defined(BOOSTXL_DRV8301_IS_DEFAULT_PARAM)

// Nameplate
/** @brief Alias for @c BOOSTXL_DRV8301_NAME (board name or hardware revision). */
#define MY_BOARD_NAME                 BOOSTXL_DRV8301_NAME
/** @brief Alias for @c BOOSTXL_DRV8301_GATE_DRIVER_IC (gate driver part number). */
#define MY_BOARD_GATE_DRIVER_IC       BOOSTXL_DRV8301_GATE_DRIVER_IC
/** @brief Alias for @c BOOSTXL_DRV8301_MOSFET_PART_NUMBER (power switch part number). */
#define MY_BOARD_MOSFET_PART_NUMBER   BOOSTXL_DRV8301_MOSFET_PART_NUMBER
/** @brief Alias for @c BOOSTXL_DRV8301_CURRENT_SENSOR_MODEL (current sensor or amplifier model). */
#define MY_BOARD_CURRENT_SENSOR_MODEL BOOSTXL_DRV8301_CURRENT_SENSOR_MODEL
/** @brief Alias for @c BOOSTXL_DRV8301_THERMAL_SENSOR_MODEL (temperature sensor or thermal fault indicator model). */
#define MY_BOARD_THERMAL_SENSOR_MODEL BOOSTXL_DRV8301_THERMAL_SENSOR_MODEL

// Operating Limits
/** @brief Alias for @c BOOSTXL_DRV8301_VBUS_MIN_V (minimum DC bus voltage in V). */
#define MY_BOARD_VBUS_MIN_V         BOOSTXL_DRV8301_VBUS_MIN_V
/** @brief Alias for @c BOOSTXL_DRV8301_VBUS_MAX_V (upper DC bus voltage setting in V). */
#define MY_BOARD_VBUS_MAX_V         BOOSTXL_DRV8301_VBUS_MAX_V
/** @brief Alias for @c BOOSTXL_DRV8301_CURRENT_MAX_RMS_A (continuous phase current setting in A RMS). */
#define MY_BOARD_CURRENT_MAX_RMS_A  BOOSTXL_DRV8301_CURRENT_MAX_RMS_A
/** @brief Alias for @c BOOSTXL_DRV8301_CURRENT_MAX_PEAK_A (peak phase current setting in A). */
#define MY_BOARD_CURRENT_MAX_PEAK_A BOOSTXL_DRV8301_CURRENT_MAX_PEAK_A
/** @brief Alias for @c BOOSTXL_DRV8301_TEMP_MAX_C (upper temperature setting in degrees Celsius). */
#define MY_BOARD_TEMP_MAX_C         BOOSTXL_DRV8301_TEMP_MAX_C

// Sensing Topology
/** @brief Alias for @c BOOSTXL_DRV8301_PH_CURRENT_SENSE_TYPE (phase current sensor type code). */
#define MY_BOARD_PH_CURRENT_SENSE_TYPE     BOOSTXL_DRV8301_PH_CURRENT_SENSE_TYPE
/** @brief Alias for @c BOOSTXL_DRV8301_PH_CURRENT_SENSE_TOPOLOGY (phase current sensor placement code). */
#define MY_BOARD_PH_CURRENT_SENSE_TOPOLOGY BOOSTXL_DRV8301_PH_CURRENT_SENSE_TOPOLOGY
/** @brief Alias for @c BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_TYPE (phase voltage measurement reference code). */
#define MY_BOARD_PH_VOLTAGE_SENSE_TYPE     BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_TYPE (DC bus voltage measurement reference code). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_TYPE  BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c BOOSTXL_DRV8301_DCBUS_CURRENT_SENSE_TYPE (DC bus current sensor type code). */
#define MY_BOARD_DCBUS_CURRENT_SENSE_TYPE  BOOSTXL_DRV8301_DCBUS_CURRENT_SENSE_TYPE
/** @brief Alias for @c BOOSTXL_DRV8301_THERMAL_SENSE_TYPE (temperature sensor type code). */
#define MY_BOARD_THERMAL_SENSE_TYPE        BOOSTXL_DRV8301_THERMAL_SENSE_TYPE

// Sensing Circuit Parameters
/** @brief Alias for @c BOOSTXL_DRV8301_PH_SHUNT_RESISTANCE_OHM (phase current shunt resistance in ohms). */
#define MY_BOARD_PH_SHUNT_RESISTANCE_OHM     BOOSTXL_DRV8301_PH_SHUNT_RESISTANCE_OHM
/** @brief Alias for @c BOOSTXL_DRV8301_PH_CSA_GAIN_V_V (phase shunt amplifier voltage gain in V/V). */
#define MY_BOARD_PH_CSA_GAIN_V_V             BOOSTXL_DRV8301_PH_CSA_GAIN_V_V
/** @brief Alias for @c BOOSTXL_DRV8301_PH_CSA_BIAS_V (phase shunt amplifier output bias in V). */
#define MY_BOARD_PH_CSA_BIAS_V               BOOSTXL_DRV8301_PH_CSA_BIAS_V
/** @brief Alias for @c BOOSTXL_DRV8301_PH_CURRENT_SENSE_POLE_HZ (phase current measurement pole frequency in Hz). */
#define MY_BOARD_PH_CURRENT_SENSE_POLE_HZ    BOOSTXL_DRV8301_PH_CURRENT_SENSE_POLE_HZ
/** @brief Alias for @c BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_GAIN (phase voltage measurement gain in V/V). */
#define MY_BOARD_PH_VOLTAGE_SENSE_GAIN       BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_GAIN
/** @brief Alias for @c BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_BIAS_V (phase voltage sensor output at zero input in V). */
#define MY_BOARD_PH_VOLTAGE_SENSE_BIAS_V     BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_BIAS_V
/** @brief Alias for @c BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_POLE_HZ (phase voltage measurement pole frequency in Hz). */
#define MY_BOARD_PH_VOLTAGE_SENSE_POLE_HZ    BOOSTXL_DRV8301_PH_VOLTAGE_SENSE_POLE_HZ
/** @brief Alias for @c BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_GAIN (DC bus voltage measurement gain in V/V). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_GAIN    BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_GAIN
/** @brief Alias for @c BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_BIAS_V (DC bus voltage sensor output at zero input in V). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_BIAS_V  BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_BIAS_V
/** @brief Alias for @c BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_POLE_HZ (DC bus voltage measurement pole frequency in Hz). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_POLE_HZ BOOSTXL_DRV8301_DCBUS_VOLTAGE_SENSE_POLE_HZ

#endif // BOOSTXL_DRV8301_IS_DEFAULT_PARAM

/** @} */ // end of hal_drv8301_mapping
//=================================================================================================

/** @} */ // end of hal_boostxl_drv8301

#ifdef __cplusplus
}
#endif

#endif // MOTOR_DRIVER_HAL_DRV8301_BOOSTERPACK_H
