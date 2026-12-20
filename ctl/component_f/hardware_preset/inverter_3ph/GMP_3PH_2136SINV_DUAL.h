// Archived float preset from ctl/component/hardware_preset/inverter_3ph/GMP_3PH_2136SINV_DUAL.h. New presets are maintained in SDPE.
/**
  * @file GMP_3PH_2136SINV_DUAL.h
  * @brief Defines hardware-specific parameters for the GMP 3PH 2136SINV DUAL inverter board.
  * @details This file contains pre-defined constants related to the analog-to-digital
  * converter (ADC) scaling for current and voltage sensing on this specific hardware.
  *
  * @version 1.0
  * @date 2025-08-06
  */

#ifndef _FILE_GMP_3PH_2136SINV_DUAL_H_
#define _FILE_GMP_3PH_2136SINV_DUAL_H_

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

/*---------------------------------------------------------------------------*/
/* Hardware-Specific Board Parameters                                        */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup HW_BOARD_PARAMETERS_2136SINV 2136SINV Inverter Hardware Parameters
 * @ingroup CTL_MC_PRESET
 * @brief Contains definitions specific to the GMP 3PH 2136SINV DUAL hardware.
 * @{
 */

/*---------------------------------------------------------------------------*/
/* ADC Scaling Parameters                                                    */
/*---------------------------------------------------------------------------*/

/**
 * @defgroup HW_ADC_SCALING_2136SINV ADC Scaling and Reference Values
 * @ingroup HW_BOARD_PARAMETERS_2136SINV
 * @brief Defines the scaling factors and reference voltages for ADC conversion.
 * @{
 */

/**
    * @brief ADC reference voltage in V.
    * @details This is the voltage corresponding to the maximum ADC raw value.
    * Unit: Volts (V)
    */
#define ADC_REFERENCE_V ((3.3f))

/**
    * @brief Current equivalent of the ADC full-scale span in A.
    * @details This is the physical current value in Amperes that corresponds to the
    * full-scale ADC input voltage (i.e., ADC_REFERENCE_V).
    * Unit: Amperes (A)
    */
#define ADC_FULLSCALE_CURRENT_A ((30.0f))

/**
    * @brief Bus voltage equivalent of the ADC full-scale span in V.
    * @details This is the physical voltage value in Volts that corresponds to the
    * full-scale ADC input voltage (i.e., ADC_REFERENCE_V).
    * Unit: Volts (V)
    */
#define ADC_FULLSCALE_VOLTAGE_V ((158.4f)) // 3.3V * 48

/**
    * @brief ADC input voltage at zero current in V.
    * @details This value represents the offset in the current sensing circuit.
    * For a bipolar current sensor, this is typically half of the ADC reference voltage.
    * Unit: Volts (V)
    */
#define ADC_CURRENT_OFFSET_V ((1.65f))

/**
    * @brief ADC input voltage at zero DC bus voltage in V.
    * @details This value represents the offset in the voltage sensing circuit.
    * For a unipolar voltage sensor, this is typically zero.
    * Unit: Volts (V)
    */
#define ADC_VOLTAGE_OFFSET_V ((0.0f))

/** @} */ // end of HW_ADC_SCALING_2136SINV group
/** @} */ // end of HW_BOARD_PARAMETERS_2136SINV group

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // _FILE_GMP_3PH_2136SINV_DUAL_H_
