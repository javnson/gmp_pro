// Archived float preset from ctl/component/hardware_preset/grid_LC_filter/GMP_Harmonia_3ph_LC_filter.h. New presets are maintained in SDPE.
/**
 * @file    GMP_Harmonia_3ph_LC_filter.h
 * @brief   Hardware Abstraction Layer (HAL) for the Harmonia 3-Phase Grid-Tied LC Filter Board.
 * @version 1.0
 * @date    2026-01-20
 * @author  Gemini (based on Harmonia 3ph LC filter schematic)
 * @note    This file contains the hardware parameters for the Harmonia 3Ph LC Filter.
 * It includes definitions for the TLE4971 current sensors and the AMC1350
 * based high-voltage sensing chain.
 * By defining 'HARMONIA_3PH_LC_FILTER_IS_DEFAULT_PARAM', these parameters can be
 * mapped to the generic 'MY_BOARD_' macros for general use.
 */

#include "../inverter_3ph/inverter_3ph_general.h"

#ifndef MOTOR_DRIVER_HAL_HARMONIA_3PH_LC_FILTER_H
/** @brief Prevent duplicate definitions of the Harmonia LC filter preset. */
#define MOTOR_DRIVER_HAL_HARMONIA_3PH_LC_FILTER_H

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @defgroup hal_harmonia_3ph_lc_filter Harmonia 3Ph LC Filter HAL
 * @ingroup CTL_MC_PRESET
 * @brief Parameters for the Harmonia 3-Phase Grid-Tied LC Filter Board.
 * @{
 */

//=================================================================================================
/**
 * @defgroup hal_harmonia_3ph_lc_filter_nameplate Nameplate
 * @ingroup hal_harmonia_3ph_lc_filter
 * @brief This section records the key hardware models of the board for identification and traceability.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Board name or hardware revision. */
#define HARMONIA_3PH_LC_FILTER_NAME                 "Harmonia 3Ph LC Filter"
/** @brief Gate driver part number. */
#define HARMONIA_3PH_LC_FILTER_GATE_DRIVER_IC       "N.A. (Passive Filter Board)"
/** @brief Power switch part number. */
#define HARMONIA_3PH_LC_FILTER_MOSFET_PART_NUMBER   "N.A."
/** @brief Current sensor or amplifier model. */
#define HARMONIA_3PH_LC_FILTER_CURRENT_SENSOR_MODEL "Infineon TLE4971A025"
/** @brief Voltage sensor model. */
#define HARMONIA_3PH_LC_FILTER_VOLTAGE_SENSOR_MODEL "ResDiv + AMC1350 + TLV9061"

/** @} */ // end of hal_harmonia_3ph_lc_filter_nameplate
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_harmonia_3ph_lc_filter_limits Physical Operating Limits
 * @ingroup hal_harmonia_3ph_lc_filter
 * @brief Preset operating limits. Verify these settings against the installed hardware.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Minimum DC bus voltage in V. */
#define HARMONIA_3PH_LC_FILTER_VBUS_MIN_V        (0.0f)    // Passive device, no minimum voltage.
/** @brief Upper DC bus voltage setting in V. */
#define HARMONIA_3PH_LC_FILTER_VBUS_MAX_V        (1000.0f) // Maximum voltage (V), limited by Banana Connectors.
/** @brief Continuous phase current setting in A RMS. */
#define HARMONIA_3PH_LC_FILTER_CURRENT_MAX_RMS_A (40.0f) // Maximum continuous current (RMS, A), limited by connectors.
/** @brief Peak phase current setting in A. */
#define HARMONIA_3PH_LC_FILTER_CURRENT_MAX_PEAK_A                                                                      \
    (25.0f)                                       // Maximum allowed peak current (Peak, A), limited by Sensor Range.
/** @brief Upper temperature setting in degrees Celsius. */
#define HARMONIA_3PH_LC_FILTER_TEMP_MAX_C (85.0f) // Recommended maximum PCB operating temperature (°C).

//--- Filter Parameters ---
/** @brief Filter inductance in H. */
#define HARMONIA_3PH_LC_FILTER_INDUCTANCE_H  (0.0015f)   // L = 1.5mH Main Filter Inductor.
/** @brief Filter capacitance in F. */
#define HARMONIA_3PH_LC_FILTER_CAPACITANCE_F (0.000005f) // C = 5uF Main Filter Capacitor.

/** @} */ // end of hal_harmonia_3ph_lc_filter_limits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_harmonia_3ph_lc_filter_topology Sensing Topology
 * @ingroup hal_harmonia_3ph_lc_filter
 * @brief This section describes the type and layout of the onboard sensors.
 * @{
 */
//-------------------------------------------------------------------------------------------------

/** @brief Phase current sensor type code. */
#define HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_TYPE     (2) // SENSOR_TYPE_HALL (TLE4971 Coreless Hall)
/** @brief Phase current sensor placement code. */
#define HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_TOPOLOGY (3) // CS_TOPOLOGY_INLINE (In-line phase current sensing)
/** @brief Phase voltage measurement reference code. */
#define HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_TYPE     (1) // VS_TYPE_PHASE_GND (Resistive divider to HV_PGND)
/** @brief DC bus voltage measurement reference code. */
#define HARMONIA_3PH_LC_FILTER_DCBUS_VOLTAGE_SENSE_TYPE  (0) // SENSOR_NONE (Handled by Phase Voltage or external)
/** @brief DC bus current sensor type code. */
#define HARMONIA_3PH_LC_FILTER_DCBUS_CURRENT_SENSE_TYPE  (0) // SENSOR_NONE
/** @brief Temperature sensor type code. */
#define HARMONIA_3PH_LC_FILTER_THERMAL_SENSE_TYPE        (0) // SENSOR_NONE

/** @} */ // end of hal_harmonia_3ph_lc_filter_topology
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_harmonia_3ph_lc_filter_circuits Sensing Circuit Parameters
 * @ingroup hal_harmonia_3ph_lc_filter
 * @brief This section defines the detailed electrical parameters of all sensing circuits.
 * @{
 */
//-------------------------------------------------------------------------------------------------

//--- 4.1: Phase Current Sensing (Infineon TLE4971A025) ---
#if (HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_TYPE == 2)                // SENSOR_TYPE_HALL
/** @brief Phase current sensor sensitivity in mV/A. */
#define HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSITIVITY_MV_A (48.0f)     // Sensitivity for TLE4971A025 is 48 mV/A.
/** @brief Phase current sensor output at zero current in V. */
#define HARMONIA_3PH_LC_FILTER_PH_CURRENT_ZERO_BIAS_V      (1.65f)     // VREF/2 (3.3V/2) internal ref.
/** @brief Phase current measurement pole frequency in Hz. */
#define HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_POLE_HZ    (210000.0f) // Bandwidth is 210kHz per datasheet.
#endif

//--- 4.2: Phase Voltage Sensing (Divider + AMC1350 + OpAmp) ---
#if (HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_TYPE != 0) // Not SENSOR_NONE

// Resistor Configuration for Gain Calculation
// Stage 1: High Voltage Divider (7x 560k Top, 42k Bottom)
/** @brief Total high-side voltage divider resistance in ohms. */
#define HARMONIA_3PH_LC_FILTER_VS_R_TOP_TOTAL_OHM (3920000.0f) // 7 * 560k Ohm
/** @brief Low-side voltage divider resistance in ohms. */
#define HARMONIA_3PH_LC_FILTER_VS_R_BOT_OHM       (560000.0f)   // 560k Ohm

// Stage 2: Isolation Amplifier (AMC1350)
/** @brief Isolation amplifier voltage gain in V/V. */
#define HARMONIA_3PH_LC_FILTER_VS_ISO_GAIN_V_V (0.4f) // Fixed gain of AMC1350.

// Stage 3: Output Differential OpAmp (TLV9061)
// User Note: Gain is approx 1.65/2 (0.825). Adjust R_FB/R_IN to match.
/** @brief Voltage amplifier feedback resistance in ohms. */
#define HARMONIA_3PH_LC_FILTER_VS_OPAMP_R_FB_OHM (1650.0f) // Feedback Resistor
/** @brief Voltage amplifier input resistance in ohms. */
#define HARMONIA_3PH_LC_FILTER_VS_OPAMP_R_IN_OHM (2000.0f) // Input Resistor

// Calculated Total Gain and Bias
/** @brief Phase voltage measurement gain in V/V. */
#define HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_GAIN                                                                   \
    ((HARMONIA_3PH_LC_FILTER_VS_R_BOT_OHM /                                                                            \
      (HARMONIA_3PH_LC_FILTER_VS_R_TOP_TOTAL_OHM + HARMONIA_3PH_LC_FILTER_VS_R_BOT_OHM)) *                             \
     HARMONIA_3PH_LC_FILTER_VS_ISO_GAIN_V_V *                                                                          \
     (HARMONIA_3PH_LC_FILTER_VS_OPAMP_R_FB_OHM / HARMONIA_3PH_LC_FILTER_VS_OPAMP_R_IN_OHM))

/** @brief Phase voltage sensor output at zero input in V. */
#define HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_BIAS_V  (1.65f)     // Target bias at ADC input.
/** @brief Phase voltage measurement pole frequency in Hz. */
#define HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_POLE_HZ (100000.0f) // Approx bandwidth dominated by IsoAmp or filter.
#endif

//--- 4.3: DC Bus Voltage Sensing ---
#if (HARMONIA_3PH_LC_FILTER_DCBUS_VOLTAGE_SENSE_TYPE != 0)
// Not populated on this board definition
#endif

//--- 4.4: DC Bus Current Sensing ---
#if (HARMONIA_3PH_LC_FILTER_DCBUS_CURRENT_SENSE_TYPE == 1)
// Not populated on this board definition
#endif

/** @} */ // end of hal_harmonia_3ph_lc_filter_circuits
//=================================================================================================

//=================================================================================================
/**
 * @defgroup hal_harmonia_3ph_lc_filter_mapping Default Parameter Mapping
 * @ingroup hal_harmonia_3ph_lc_filter
 * @brief This section maps the board-specific parameters to the generic 'MY_BOARD_' macros.
 * @{
 */
//-------------------------------------------------------------------------------------------------
#if defined(HARMONIA_3PH_LC_FILTER_IS_DEFAULT_PARAM)

// Nameplate
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_NAME (board name or hardware revision). */
#define MY_BOARD_NAME                 HARMONIA_3PH_LC_FILTER_NAME
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_GATE_DRIVER_IC (gate driver part number). */
#define MY_BOARD_GATE_DRIVER_IC       HARMONIA_3PH_LC_FILTER_GATE_DRIVER_IC
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_MOSFET_PART_NUMBER (power switch part number). */
#define MY_BOARD_MOSFET_PART_NUMBER   HARMONIA_3PH_LC_FILTER_MOSFET_PART_NUMBER
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_CURRENT_SENSOR_MODEL (current sensor or amplifier model). */
#define MY_BOARD_CURRENT_SENSOR_MODEL HARMONIA_3PH_LC_FILTER_CURRENT_SENSOR_MODEL
/**
 * @brief Temperature sensor or thermal fault indicator model for the selected board.
 * @warning The preset omits @c HARMONIA_3PH_LC_FILTER_THERMAL_SENSOR_MODEL.
 * Check the sensing capability before using this alias.
 */
#define MY_BOARD_THERMAL_SENSOR_MODEL HARMONIA_3PH_LC_FILTER_THERMAL_SENSOR_MODEL

// Operating Limits
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_VBUS_MIN_V (minimum DC bus voltage in V). */
#define MY_BOARD_VBUS_MIN_V         HARMONIA_3PH_LC_FILTER_VBUS_MIN_V
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_VBUS_MAX_V (upper DC bus voltage setting in V). */
#define MY_BOARD_VBUS_MAX_V         HARMONIA_3PH_LC_FILTER_VBUS_MAX_V
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_CURRENT_MAX_RMS_A (continuous phase current setting in A RMS). */
#define MY_BOARD_CURRENT_MAX_RMS_A  HARMONIA_3PH_LC_FILTER_CURRENT_MAX_RMS_A
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_CURRENT_MAX_PEAK_A (peak phase current setting in A). */
#define MY_BOARD_CURRENT_MAX_PEAK_A HARMONIA_3PH_LC_FILTER_CURRENT_MAX_PEAK_A
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_TEMP_MAX_C (upper temperature setting in degrees Celsius). */
#define MY_BOARD_TEMP_MAX_C         HARMONIA_3PH_LC_FILTER_TEMP_MAX_C

// Sensing Topology
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_TYPE (phase current sensor type code). */
#define MY_BOARD_PH_CURRENT_SENSE_TYPE     HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_TYPE
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_TOPOLOGY (phase current sensor placement code). */
#define MY_BOARD_PH_CURRENT_SENSE_TOPOLOGY HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_TOPOLOGY
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_TYPE (phase voltage measurement reference code). */
#define MY_BOARD_PH_VOLTAGE_SENSE_TYPE     HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_DCBUS_VOLTAGE_SENSE_TYPE (DC bus voltage measurement reference code). */
#define MY_BOARD_DCBUS_VOLTAGE_SENSE_TYPE  HARMONIA_3PH_LC_FILTER_DCBUS_VOLTAGE_SENSE_TYPE
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_DCBUS_CURRENT_SENSE_TYPE (DC bus current sensor type code). */
#define MY_BOARD_DCBUS_CURRENT_SENSE_TYPE  HARMONIA_3PH_LC_FILTER_DCBUS_CURRENT_SENSE_TYPE
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_THERMAL_SENSE_TYPE (temperature sensor type code). */
#define MY_BOARD_THERMAL_SENSE_TYPE        HARMONIA_3PH_LC_FILTER_THERMAL_SENSE_TYPE

// Sensing Circuit Parameters
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSITIVITY_MV_A (phase current sensor sensitivity in mV/A). */
#define MY_BOARD_PH_CURRENT_SENSITIVITY_MV_A HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSITIVITY_MV_A
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_CURRENT_ZERO_BIAS_V (phase current sensor output at zero current in V). */
#define MY_BOARD_PH_CURRENT_ZERO_BIAS_V      HARMONIA_3PH_LC_FILTER_PH_CURRENT_ZERO_BIAS_V
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_POLE_HZ (phase current measurement pole frequency in Hz). */
#define MY_BOARD_PH_CURRENT_SENSE_POLE_HZ    HARMONIA_3PH_LC_FILTER_PH_CURRENT_SENSE_POLE_HZ

// Voltage Sensing Mapping
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_GAIN (phase voltage measurement gain in V/V). */
#define MY_BOARD_PH_VOLTAGE_SENSE_GAIN    HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_GAIN
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_BIAS_V (phase voltage sensor output at zero input in V). */
#define MY_BOARD_PH_VOLTAGE_SENSE_BIAS_V  HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_BIAS_V
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_POLE_HZ (phase voltage measurement pole frequency in Hz). */
#define MY_BOARD_PH_VOLTAGE_SENSE_POLE_HZ HARMONIA_3PH_LC_FILTER_PH_VOLTAGE_SENSE_POLE_HZ

// Extra: Filter Parameters
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_INDUCTANCE_H (filter inductance in H). */
#define MY_BOARD_FILTER_INDUCTANCE_H  HARMONIA_3PH_LC_FILTER_INDUCTANCE_H
/** @brief Alias for @c HARMONIA_3PH_LC_FILTER_CAPACITANCE_F (filter capacitance in F). */
#define MY_BOARD_FILTER_CAPACITANCE_F HARMONIA_3PH_LC_FILTER_CAPACITANCE_F

#endif // HARMONIA_3PH_LC_FILTER_IS_DEFAULT_PARAM

/** @} */ // end of hal_harmonia_3ph_lc_filter_mapping
//=================================================================================================

/** @} */ // end of hal_harmonia_3ph_lc_filter

#ifdef __cplusplus
}
#endif

#endif // MOTOR_DRIVER_HAL_HARMONIA_3PH_LC_FILTER_H
