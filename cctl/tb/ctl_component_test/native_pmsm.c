/**
 * @file native_pmsm.c
 * @brief Isolated C preset for the GBM2804H controller base conversion.
 */
// ACM and PMSM C presets both define MOTOR_PARAM_* in the global macro namespace.
// Keep the second preset in a separate translation unit.
#include <ctl/math_block/gmp_math.h>
#if defined(BENCH_COMPONENT_F)
#include <ctl/component_f/hardware_preset/pmsm_motor/GBM2804H_100T.h>
#else
#include <ctl/component/hardware_preset/pmsm_motor/GBM2804H_100T.h>
#endif

/**
 * @brief Evaluate the preset magnet flux in an isolated C translation unit.
 * @return Flux linkage in Wb.
 */
double bench_pmsm_flux(void)
{
    return MOTOR_PARAM_FLUX;
}
