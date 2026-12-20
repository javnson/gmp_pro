/**
 * @file config.h
 * @brief Standard C99 library requirements of the standalone float controllers.
 * @details No platform, runtime or build-time profile is required. Include the
 * component headers directly. The target must provide 32-bit IEEE float.
 */
#pragma once

/** @defgroup CTL_MC_PRESET Archived board and motor data
 *  @brief Historical calibrations kept with the standalone float library.
 */

#include <assert.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "component_f requires a binary32 float implementation."
#endif
