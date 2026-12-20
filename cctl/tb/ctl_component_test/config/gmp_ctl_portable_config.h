/**
 * @file gmp_ctl_portable_config.h
 * @brief Reference CTL profile for testing the original C implementation.
 */
// Reference CTL only. component_f must find its own configuration instead.
#pragma once
/** @brief Disable board-dependent peripheral services. */
#define SPECIFY_DISABLE_CSP
/** @brief Enable the GMP control library. */
#define SPECIFY_ENABLE_GMP_CTL
#if defined(BENCH_DOUBLE)
/** @brief Select the control scalar for this C profile. */
#define SPECIFY_CTRL_GT_TYPE USING_DOUBLE_FPU
/** @brief Select the parameter scalar for this C profile. */
#define SPECIFY_PARAMETER_GT_TYPE USING_DOUBLE_FPU
#else
/** @brief Select the control scalar for this C profile. */
#define SPECIFY_CTRL_GT_TYPE      USING_FLOAT_FPU
/** @brief Select the parameter scalar for this C profile. */
#define SPECIFY_PARAMETER_GT_TYPE USING_FLOAT_FPU
#endif
/** @brief Use double for the general real scalar. */
#define SPECIFY_REAL_GT_TYPE USING_DOUBLE_FPU
/** @brief Use octets for the portable transport data unit. */
#define GMP_PORT_DATA_T unsigned char
