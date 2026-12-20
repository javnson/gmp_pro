// Archived float preset from ctl/component/hardware_preset/inverter_HB/GMP_LVFB_150_2ph_v2.h. New presets are maintained in SDPE.
/**
 * @file GMP_LVFB_150_2ph_v2.h
 * @brief Hardware Abstraction Layer (HAL) for the GMP LVFB 150V 2ph V2 Inverter Board.
 * @note  Based on schematic LVFB_100_2PH.pdf
 * Topology: 2-Phase Full-Bridge (H-Bridge)
 * Gate Driver: UCC21520DW
 * MOSFET: BSC093N15NS5 (150V, 55A @ 100°C)
 */

#ifndef _GMP_LVFB_150_2PH_V2_H_
#define _GMP_LVFB_150_2PH_V2_H_

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @defgroup hal_gmp_lvfb_150_2ph GMP LVFB 150V 2-Phase Full-Bridge Hardware Preset
 * @{
 * @brief Configuration constants, peripheral definitions, and scaling calculations for the GMP LVFB board.
 */

// ============================================================================
// 1. Nameplate & Identification
// ============================================================================

/** @brief Model identification name of the hardware board. */
#define GMP_LVFB_NAME        "GMP LVFB 2ph V6.1"

/** @brief Part number of the integrated gate driver IC. */
#define GMP_LVFB_GATE_DRIVER "UCC21520DWR"

/** @brief Part number of the power MOSFET switches. */
#define GMP_LVFB_MOSFET      "BSC093N15NS5"

/** @brief Part number of the on-board current sensing IC. */
#define GMP_LVFB_CURRENT_SENSOR_NAME "TMCS1133B5A"

/** @brief Part number of the on-board isolated voltage sensing amplifier. */
#define GMP_LVFB_VOLTAGE_SENSOR_NAME "AMC1311BDWVR"

// ============================================================================
// 2. Physical Operating Limits (Derated for Safety)
// ============================================================================

/** @brief Preset derated upper DC bus voltage in V. */
#define GMP_LVFB_VBUS_MAX_V (120.0f)

/** @brief Peak phase current setting in A. */
#define GMP_LVFB_CURRENT_MAX_PEAK_A (55.0f)

/** @brief Continuous phase current setting in A RMS. */
#define GMP_LVFB_CURRENT_MAX_RMS_A  (35.0f)

// ============================================================================
// 3. Hardware Dead-time
// ============================================================================

/** @brief Hardware dead-time duration in nanoseconds, determined by DT resistor (DT = 10 * R_DT). */
#define GMP_LVFB_HW_DEADTIME_NS (523.0f)

// ============================================================================
// 4. On-board Current Sensing
// ============================================================================

/** @brief Current sensor and signal conditioning bandwidth in Hz. */
#define GMP_LVFB_CURRENT_BW_HZ  (300.0e3f)

/** @brief Current sensor output at zero input current in V. */
#define GMP_LVFB_CURRENT_BIAS_V (1.65f)

#ifndef TMCS1133_B7A_S_MV_A
/** @brief Sensitivity of TMCS1133 B7A variant in mV/A (typical range +/-77.5A). */
#define TMCS1133_B7A_S_MV_A (20.0f)
#endif // TMCS1133_B7A_S_MV_A

#ifndef TMCS1133_B1A_S_MV_A
/** @brief Sensitivity of TMCS1133 B1A variant in mV/A (typical range +/-62.0A). */
#define TMCS1133_B1A_S_MV_A (25.0f)
#endif // TMCS1133_B1A_S_MV_A

#ifndef TMCS1133_B8A_S_MV_A
/** @brief Sensitivity of TMCS1133 B8A variant in mV/A (typical range +/-47.0A). */
#define TMCS1133_B8A_S_MV_A (33.0f)
#endif // TMCS1133_B8A_S_MV_A

#ifndef TMCS1133_B2A_S_MV_A
/** @brief Sensitivity of TMCS1133 B2A variant in mV/A (typical range +/-31.0A). */
#define TMCS1133_B2A_S_MV_A (50.0f)
#endif // TMCS1133_B2A_S_MV_A

#ifndef TMCS1133_B3A_S_MV_A
/** @brief Sensitivity of TMCS1133 B3A variant in mV/A (typical range +/-20.7A). */
#define TMCS1133_B3A_S_MV_A (75.0f)
#endif // TMCS1133_B3A_S_MV_A

#ifndef TMCS1133_B5A_S_MV_A
/** @brief Sensitivity of TMCS1133 B5A variant in mV/A (typical range +/-10.3A). */
#define TMCS1133_B5A_S_MV_A (150.0f)
#endif // TMCS1133_B5A_S_MV_A

/**
 * @brief Convert the Hall sensor scale to volts per ampere.
 * @param[in] sensitivity_mv_a Positive sensor sensitivity in mV/A.
 * @return Current sensitivity in V/A.
 */
#define GMP_LVFB_SENSOR_CALC_I_SENSITIVE(sensitivity_mv_a) ((sensitivity_mv_a) / 1000.0f)

/**
 * @brief Convert available voltage swing to an input current magnitude.
 * @param[in] sensitivity_mv_a Positive sensor sensitivity in mV/A.
 * @return Input current magnitude in A.
 */
#define GMP_LVFB_SENSOR_CALC_I_MAX_A(sensitivity_mv_a) (GMP_LVFB_CURRENT_BIAS_V / GMP_LVFB_SENSOR_CALC_I_SENSITIVE(sensitivity_mv_a))

/** @brief Input current magnitude in A corresponding to the available sensor output swing. */
#define GMP_LVFB_SENSOR_I_MAX_A     GMP_LVFB_SENSOR_CALC_I_MAX_A(TMCS1133_B5A_S_MV_A)

/** @brief Selected TMCS1133 current sensor sensitivity in V/A. */
#define GMP_LVFB_SENSOR_I_SENSITIVE GMP_LVFB_SENSOR_CALC_I_SENSITIVE(TMCS1133_B5A_S_MV_A)

// ============================================================================
// 5. On-board Voltage Sensing
// ============================================================================

/** @brief ADC full-scale voltage in V. */
#define GMP_LVFB_VOLTAGE_BASE_V (3.3f)
/** @brief Voltage sensor output at zero bus voltage in V. */
#define GMP_LVFB_VOLTAGE_BIAS_V (0.0f)

/** @brief Voltage sensor bandwidth in Hz. */
#define GMP_LVFB_SENSOR_VOLTAGE_BW_HZ (114.47e3f)

/**
 * @brief Compute the voltage divider and amplifier transfer gain.
 * @param[in] _r_low Positive low-side resistance in ohms.
 * @param[in] _r_high Resistance of each of the three high-side series resistors in ohms.
 * @note Use positive floating-point arguments without side effects.
 * @return Voltage gain in V/V.
 */
#define GMP_LVFB_SENSOR_CALC_V_SENSITIVE(_r_low,_r_high) ((((_r_low)/((_r_low)+(_r_high*3))*1.65f)))

/**
 * @brief Refer the ADC voltage span to the divider input.
 * @param[in] _r_low Positive low-side resistance in ohms.
 * @param[in] _r_high Resistance of each of the three high-side series resistors in ohms.
 * @note Use positive floating-point arguments without side effects.
 * @return Input voltage magnitude in V.
 */
#define GMP_LVFB_SENSOR_CALC_V_MAX(_r_low,_r_high) (GMP_LVFB_VOLTAGE_BASE_V/GMP_LVFB_SENSOR_CALC_V_SENSITIVE(_r_low,_r_high))

/** @brief Low-side divider resistance in ohms. */
#define GMP_LVFB_SENSOR_DEFAULT_R_LOW ((15e3f))

/** @brief Resistance of each series high-side divider element in ohms. */
#define GMP_LVFB_SENSOR_DEFAULT_R_HIGH ((300e3f))

/** @brief Voltage gain of the default divider and amplifier in V/V. */
#define GMP_LVFB_SENSOR_V_SENSITIVE GMP_LVFB_SENSOR_CALC_V_SENSITIVE(GMP_LVFB_SENSOR_DEFAULT_R_LOW, GMP_LVFB_SENSOR_DEFAULT_R_HIGH)

/** @brief Input voltage in V that uses the configured ADC voltage span. */
#define GMP_LVFB_SENSOR_V_MAX GMP_LVFB_SENSOR_CALC_V_MAX(GMP_LVFB_SENSOR_DEFAULT_R_LOW, GMP_LVFB_SENSOR_DEFAULT_R_HIGH)

/** @} */

#ifdef __cplusplus
}
#endif

#endif // _GMP_LVFB_150_2PH_V2_H_
