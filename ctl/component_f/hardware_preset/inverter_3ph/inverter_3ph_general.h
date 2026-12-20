// Archived float preset from ctl/component/hardware_preset/inverter_3ph/inverter_3ph_general.h. New presets are maintained in SDPE.
/**
 * @file inverter_3ph_general.h
 * @brief Sensor type and wiring codes shared by three-phase inverter presets.
 */

#ifndef _FILE_CONTROLLER_PRESET_GENERAL_H_
#define _FILE_CONTROLLER_PRESET_GENERAL_H_

/**
 * @defgroup SENSOR_ENUMS Sensor Configuration Enumerations
 * @ingroup CTL_MC_PRESET
 * @brief Dimensionless sensor selection codes for board configuration.
 * @{
 */

/**
 * @defgroup SENSOR_CAPABILITY General Sensing Capability
 * @ingroup SENSOR_ENUMS
 * @{
 */
/** @brief Sensor capability shared by the preset families. */
enum
{
    SENSOR_NONE = 0, /**< Indicates that this sensing capability is not available. */
};
/** @} */

/**
 * @defgroup SENSOR_TYPES Current Sensing Types
 * @ingroup SENSOR_ENUMS
 * @{
 */
/** @brief Phase and bus current measurement technologies. */
enum
{
    SENSOR_TYPE_SHUNT = 1,  /**< Shunt resistor-based sensing (requires resistance, gain, bias). */
    SENSOR_TYPE_HALL = 2,   /**< Hall-effect sensor-based sensing (requires sensitivity, zero-offset). */
    SENSOR_TYPE_DIRECT = 3, /**< Other sensors with direct voltage output (same as Hall). */
};
/** @} */

/**
 * @defgroup CS_TOPOLOGIES Current Sensing Topologies
 * @ingroup SENSOR_ENUMS
 * @{
 */
/** @brief Current sensing locations relative to the power stage. */
enum
{
    CS_TOPOLOGY_NONE = 0,      /**< No current measurement channel. */
    CS_TOPOLOGY_LOW_SIDE = 1,  /**< Low-side sensing on inverter legs. */
    CS_TOPOLOGY_HIGH_SIDE = 2, /**< High-side sensing on inverter legs. */
    CS_TOPOLOGY_INLINE = 3,    /**< In-phase (inline) sensing. */
    CS_TOPOLOGY_DC_LINK = 4,   /**< Single DC-link or common return shunt. */
};
/** @} */

/**
 * @defgroup VS_TYPES Voltage Sensing Types
 * @ingroup SENSOR_ENUMS
 * @{
 */
/** @brief Reference point of a voltage measurement. */
enum
{
    VS_TYPE_NONE = 0,      /**< Voltage measurement unavailable. */
    VS_TYPE_PHASE_GND = 1, /**< "Phase voltage" relative to inverter ground (GND). */
    VS_TYPE_LINE_LINE = 2, /**< Line-to-line voltage (e.g., V_ab, V_bc). */
};
/** @} */

/**
 * @defgroup THERMAL_TYPES Thermal Sensing Types
 * @ingroup SENSOR_ENUMS
 * @{
 */
/** @brief Temperature sensor technologies. */
enum
{
    THERMAL_SENSOR_NTC = 1, /**< NTC thermistor (requires B-value, nominal resistance, etc.). */
    THERMAL_SENSOR_PTC = 2, /**< PTC thermistor. */
    THERMAL_SENSOR_IC = 3,  /**< IC sensor with linear voltage output (requires sensitivity and offset). */
};
/** @} */

/** @} */

#endif // _FILE_CONTROLLER_PRESET_GENERAL_H_
