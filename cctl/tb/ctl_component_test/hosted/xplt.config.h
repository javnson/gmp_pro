/**
 * @file xplt.config.h
 * @brief Platform configuration for the hosted DataLink tests.
 */
// Hosted DataLink needs the full GMP type layer, outside portable CTL mode.
#pragma once
/** @brief Disable board-dependent peripheral services. */
#define SPECIFY_DISABLE_CSP
/** @brief Enable the GMP control library. */
#define SPECIFY_ENABLE_GMP_CTL
/** @brief Use host type and compiler conventions. */
#define SPECIFY_PC_ENVIRONMENT
/** @brief Keep the test trace free of startup messages. */
#define SPECIFY_DISABLE_GMP_LOGO
/** @brief Select the parameter scalar for this C profile. */
#define SPECIFY_PARAMETER_GT_TYPE USING_FLOAT_FPU
/** @brief Use double for the general real scalar. */
#define SPECIFY_REAL_GT_TYPE USING_DOUBLE_FPU
/** @brief Select the control scalar for this C profile. */
#define SPECIFY_CTRL_GT_TYPE USING_FLOAT_FPU
