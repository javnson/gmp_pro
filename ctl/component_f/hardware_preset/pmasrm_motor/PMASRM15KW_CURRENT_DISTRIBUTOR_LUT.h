// Archived float preset from ctl/component/hardware_preset/pmasrm_motor/PMASRM15KW_CURRENT_DISTRIBUTOR_LUT.h. New presets are maintained in SDPE.
/**
 * @file PMASRM15KW_CURRENT_DISTRIBUTOR_LUT.h
 * @brief Map per-unit current magnitude to electrical current advance for the 15 kW PMASRM.
 * @details The table stores current in p.u. and electrical angle in turns.
 * For the angle, 1.0 == 2*pi radians. Select the motor base current before lookup.
 * The table has no state and imposes no sampling rate.
 */

#ifndef _FILE_CURRENT_DISTRIBUTOR_LUT_H_
#define _FILE_CURRENT_DISTRIBUTOR_LUT_H_

#include "../../detail/control_math.h"

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Single current-magnitude and electrical-angle lookup point. */
typedef struct
{
    ctrl_gt im;    /**< Current magnitude in p.u. */
    ctrl_gt alpha; /**< Current advance from the d axis in electrical turns. */
} current_lookup_table_t;

/** @brief Lookup points ordered by increasing current magnitude. */
static const current_lookup_table_t CURRENT_DISTRIBUTION_LUT[] = {
    {0.0000f, 0.3056f}, // im = 0.0, alpha = 110.0°
    {0.0623f, 0.3222f}, // im = 2.0, alpha = 116.0°
    {0.1246f, 0.3394f}, // im = 4.0, alpha = 122.2°
    {0.1870f, 0.3500f}, // im = 6.0, alpha = 126.0°
    {0.2493f, 0.3533f}, // im = 8.0, alpha = 127.2°
    {0.3116f, 0.3589f}, // im = 10.0, alpha = 129.2°
    {0.3739f, 0.3639f}, // im = 12.0, alpha = 131.0°
    {0.4363f, 0.3700f}, // im = 14.0, alpha = 133.2°
    {0.4986f, 0.3772f}, // im = 16.0, alpha = 135.8°
    {0.5609f, 0.3844f}, // im = 18.0, alpha = 138.4°
    {0.6232f, 0.3883f}, // im = 20.0, alpha = 139.8°
    {0.6856f, 0.3944f}, // im = 22.0, alpha = 142.0°
    {0.7479f, 0.3978f}, // im = 24.0, alpha = 143.2°
    {0.8102f, 0.4000f}, // im = 26.0, alpha = 144.0°
    {0.8725f, 0.4017f}, // im = 28.0, alpha = 144.6°
    {0.9349f, 0.4050f}, // im = 30.0, alpha = 145.8°
    {0.9972f, 0.4078f}, // im = 32.0, alpha = 146.8°
    {1.0595f, 0.4094f}, // im = 34.0, alpha = 147.4°
    {1.1218f, 0.4106f}, // im = 36.0, alpha = 147.8°
    {1.1842f, 0.4117f}, // im = 38.0, alpha = 148.2°
    {1.2465f, 0.4133f}, // im = 40.0, alpha = 148.8°
    {1.3088f, 0.4144f}, // im = 42.0, alpha = 149.2°
    {1.3711f, 0.4156f}, // im = 44.0, alpha = 149.6°
    {1.4335f, 0.4167f}, // im = 46.0, alpha = 150.0°
    {1.4958f, 0.4183f}, // im = 48.0, alpha = 150.6°
    {1.5581f, 0.4211f}, // im = 50.0, alpha = 151.6°
};

/** @brief Number of current and electrical angle pairs in the table. */
#define CURRENT_DISTRIBUTION_LUT_SIZE (sizeof(CURRENT_DISTRIBUTION_LUT) / sizeof(current_lookup_table_t))

/** @brief Current spacing in p.u. between the first two table samples. */
#define CURRENT_DISTRIBUTION_LUT_STEP (CURRENT_DISTRIBUTION_LUT[1].im - CURRENT_DISTRIBUTION_LUT[0].im)

/** @brief Default electrical advance angle in turns, where 1.0 == 2*pi radians. */
#define CURRENT_DISTRIBUTION_ALPHA (135.0f / 360.0f)

#ifdef __cplusplus
}
#endif

#endif // _FILE_CURRENT_DISTRIBUTOR_LUT_H_
