// Archived float preset from ctl/component/hardware_preset/current_sensor/GMP_Quad_Sensor_Docker.h. New presets are maintained in SDPE.
/**
 * @file GMP_Quad_Sensor_Docker.h
 * @brief Hardware Preset for the 4-Channel Isolated Sensor Docker.
 * @note  Based on schematic QuadSensorDocker.pdf
 * Voltage Sensor: AMC1350 + TLV9061
 * Current Sensor: TMCS1133 Series
 */

#ifndef _QUAD_SENSOR_DOCKER_H_
#define _QUAD_SENSOR_DOCKER_H_

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @defgroup hal_quad_sensor Quad Channel Sensor Docker Preset
 * @{
 * @brief Configuration constants and calculations for the Quad Channel Sensor hardware layer.
 */

/** @brief The official identification name of the hardware board. */
#define QUAD_SENSOR_BOARD_NAME "Quad Channel Sensor V6.2"

/** @brief Hardware production or release date encoded as YYYYMMDD. */
#define QUAD_SENSOR_BOARD_DATE 20260630U

#ifndef QUAD_SENSOR_BASE_BIAS_V
/** @brief Center bias of the 3.3 V sensing circuit in V. */
#define QUAD_SENSOR_BASE_BIAS_V (1.65f)
#endif // QUAD_SENSOR_BASE_BIAS_V

// ============================================================================
// 1. Voltage Sensing Configuration (AMC1350 + TLV9061)
// ============================================================================

/** @brief Dominant pole of the voltage measurement path in Hz. */
#define QUAD_SENSOR_VOLTAGE_BW_HZ (100.0e3f)

/**
 * @brief Compute the voltage divider and amplifier transfer gain.
 * @param[in] _r_low Positive low-side resistance in ohms.
 * @param[in] _r_high Resistance of each of the six high-side series resistors in ohms.
 * @note Use positive floating-point arguments without side effects.
 * @return Voltage gain in V/V.
 */
#define QUAD_SENSOR_CALC_V_SENSITIVE(_r_low,_r_high) ((((_r_low)/((_r_low)+(_r_high*6)))*0.4f))

/**
 * @brief Refer the ADC voltage span to the divider input.
 * @param[in] _r_low Positive low-side resistance in ohms.
 * @param[in] _r_high Resistance of each of the six high-side series resistors in ohms.
 * @note Use positive floating-point arguments without side effects.
 * @return Input voltage magnitude in V.
 */
#define QUAD_SENSOR_CALC_V_MAX(_r_low,_r_high) (QUAD_SENSOR_BASE_BIAS_V/QUAD_SENSOR_CALC_V_SENSITIVE(_r_low,_r_high))

/** @brief Low-side divider resistance in ohms. */
#define QUAD_SENSOR_DEFAULT_R_LOW ((15e3f))

/** @brief Resistance of each series high-side divider element in ohms. */
#define QUAD_SENSOR_DEFAULT_R_HIGH ((71.6e3f))

/** @brief Voltage gain of the default divider and amplifier in V/V. */
#define QUAD_SENSOR_V_SENSITIVE QUAD_SENSOR_CALC_V_SENSITIVE(QUAD_SENSOR_DEFAULT_R_LOW, QUAD_SENSOR_DEFAULT_R_HIGH)

/** @brief Input voltage in V that uses the configured ADC voltage span. */
#define QUAD_SENSOR_V_MAX QUAD_SENSOR_CALC_V_MAX(QUAD_SENSOR_DEFAULT_R_LOW, QUAD_SENSOR_DEFAULT_R_HIGH)

// ============================================================================
// 2. Current Sensing Configuration (TMCS1133 Series)
// ============================================================================

#ifndef QUAD_SENSOR_CURRENT_BW_HZ
/** @brief Hall current sensor bandwidth in Hz. */
#define QUAD_SENSOR_CURRENT_BW_HZ (1.0e6f) // 1 MHz
#endif // QUAD_SENSOR_CURRENT_BW_HZ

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
#define QUAD_SENSOR_CALC_I_SENSITIVE(sensitivity_mv_a) ((sensitivity_mv_a) / 1000.0f)

/**
 * @brief Convert available voltage swing to an input current magnitude.
 * @param[in] sensitivity_mv_a Positive sensor sensitivity in mV/A.
 * @return Input current magnitude in A.
 */
#define QUAD_SENSOR_CALC_I_MAX_A(sensitivity_mv_a) (QUAD_SENSOR_BASE_BIAS_V / QUAD_SENSOR_CALC_I_SENSITIVE(sensitivity_mv_a))

/** @brief Input current magnitude in A corresponding to the available sensor output swing. */
#define QUAD_SENSOR_I_MAX_A     QUAD_SENSOR_CALC_I_MAX_A(TMCS1133_B5A_S_MV_A)

/** @brief Selected TMCS1133 current sensor sensitivity in V/A. */
#define QUAD_SENSOR_I_SENSITIVE QUAD_SENSOR_CALC_I_SENSITIVE(TMCS1133_B5A_S_MV_A)

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif // _QUAD_SENSOR_DOCKER_H_
