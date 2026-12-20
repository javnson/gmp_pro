/**
 * @file dsa.h
 * @brief Triggering, acquisition and signal analysis.
 * @note This optional C index declares no independent API. Select individual
 * headers in ctl/component_f or cctl/ctl_component for typed implementations.
 */
#ifndef GMP_CTL_COMPONENT_DSA_H
#define GMP_CTL_COMPONENT_DSA_H

#include <ctl/math_block/gmp_math.h>

/**
 * @defgroup CTL_DSA_LIB Dynamic Signal Analysis
 * @brief Signal acquisition and event analysis.
 */

// ACQUISITION
#include <ctl/component/dsa/dsa_scope.h>

/**
 * @addtogroup DSA_TRIGGER Data Acquisition Trigger
 * @ingroup CTL_DSA_LIB
 * @brief A module for event-based data logging.
 */
#include <ctl/component/dsa/dsa_trigger.h>

/**
 * @addtogroup SINE_ANALYZER Sine Wave Analyzer
 * @ingroup CTL_DSA_LIB
 * @brief A module for real-time analysis of sinusoidal signals.
 */
#include <ctl/component/dsa/sine_analyzer.h>

// TI DLOG

/**
 * @addtogroup DATA_LOGGER_4CH 4-Channel Data Logger
 * @ingroup CTL_DSA_LIB
 * @brief [TI Module] A module for triggered, multi-channel data acquisition.
 */
#include <ctl/component/dsa/ti_dlog/dlog_4ch_f.h>

#endif // GMP_CTL_COMPONENT_DSA_H
