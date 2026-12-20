/**
 * @file config.h
 * @brief Single-precision C profile. Select it before any GMP numeric header.
 *
 * All translation units of one C executable must use the same ABI. In a
 * portable build define GMP_CTL_PORTABLE and add ctl/component_f to the
 * include path, or force-include this file in every translation unit.
 */
#ifndef GMP_COMPONENT_F_CONFIG_H
#define GMP_COMPONENT_F_CONFIG_H

#include <core/std/cfg/options.cfg.h>

#if defined(SPECIFY_CTRL_GT_TYPE) && SPECIFY_CTRL_GT_TYPE != USING_FLOAT_FPU
#error "component_f requires float ctrl_gt. Use ctl/component for a configurable C ABI."
#endif
#if defined(SPECIFY_PARAMETER_GT_TYPE) && SPECIFY_PARAMETER_GT_TYPE != USING_FLOAT_FPU
#error "component_f requires float parameter_gt."
#endif
#ifndef SPECIFY_CTRL_GT_TYPE
/** @brief Select the native single-precision control domain. */
#define SPECIFY_CTRL_GT_TYPE USING_FLOAT_FPU
#endif
#ifndef SPECIFY_PARAMETER_GT_TYPE
/** @brief Keep gains and initialization parameters in the same single-precision ABI. */
#define SPECIFY_PARAMETER_GT_TYPE USING_FLOAT_FPU
#endif

// An existing platform configuration may supply the peripheral services.
#if !defined(GMP_CTL_MATH_TYPES_AVAILABLE) && !defined(GMP_COMPONENT_F_USE_PLATFORM)
#ifndef GMP_CTL_PORTABLE
/** @brief Use the standalone math profile for controllers without platform services. */
#define GMP_CTL_PORTABLE
#endif
#ifndef GMP_CTL_PORTABLE_CONFIG_HEADER
/** @brief Load this profile when GMP resolves its portable configuration. */
#define GMP_CTL_PORTABLE_CONFIG_HEADER <ctl/component_f/config.h>
#endif
#endif

#endif // GMP_COMPONENT_F_CONFIG_H
