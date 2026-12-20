/**
 * @file intrinsic.h
 * @brief Reusable control, filtering and protection blocks.
 * @note This optional C index declares no independent API. Select individual
 * headers in ctl/component_f or cctl/ctl_component for typed implementations.
 */
#ifndef GMP_CTL_COMPONENT_INTRINSIC_H
#define GMP_CTL_COMPONENT_INTRINSIC_H

#include <ctl/math_block/gmp_math.h>

/**
 * @defgroup CTL_INTRINSIC_LIB  Control Template Library Intrinsic
 * @brief The Basic modules in Control Template Library
 */

//
// ----------------- Second Level Groups -----------------
//

/**
 * @defgroup CTL_INTRINSIC_BASIC Basic Components
 * @ingroup CTL_INTRINSIC_LIB
 * @brief Fundamental, reusable building blocks for control template library.
 */

/**
 * @defgroup CTL_INTRINSIC_CONTINUOUS Continuous Components
 * @ingroup CTL_INTRINSIC_LIB
 * @brief Fundamental, reusable building continuous blocks for control template library.
 */

/**
 * @defgroup CTL_INTRINSIC_COMPLEX Complex Components
 * @ingroup CTL_INTRINSIC_LIB
 * @brief Composite multi-axis control building blocks.
 */

/**
 * @defgroup CTL_INTRINSIC_DISCRETE Discrete Components
 * @ingroup CTL_INTRINSIC_LIB
 * @brief Fundamental, reusable building discrete blocks for control template library.
 */

/**
 * @defgroup CTL_INTRINSIC_ADVANCE Advanced Components
 * @ingroup CTL_INTRINSIC_LIB
 * @brief Advanced reusable building blocks for control template library.
 */

/**
 * @defgroup CTL_INTRINSIC_PROTECTION Protection Components
 * @ingroup CTL_INTRINSIC_LIB
 * @brief Fundamental, reusable building protection blocks for control template library.
 */

// BASIC

/**
 * @addtogroup frequency_divider Frequency Divider
 * @ingroup CTL_INTRINSIC_BASIC
 * @brief A simple counter-based module to divide a clock or event frequency.
 */
#include <ctl/component/intrinsic/basic/divider.h>

/**
 * @addtogroup hysteresis_controller Hysteresis Controller
 * @ingroup CTL_INTRINSIC_BASIC
 * @brief A nonlinear controller that switches output based on a hysteresis band.
 */
#include <ctl/component/intrinsic/basic/hysteresis_controller.h>

/**
 * @addtogroup saturation_blocks Saturation (Limiter) Blocks
 * @ingroup CTL_INTRINSIC_BASIC
 * @brief A collection of signal limiting modules.
 */
#include <ctl/component/intrinsic/basic/saturation.h>

/**
 * @addtogroup slope_limiter Slope Limiter
 * @ingroup CTL_INTRINSIC_BASIC
 * @brief A module to constrain the rate of change of a signal.
 */
#include <ctl/component/intrinsic/basic/slope_limiter.h>
#include <ctl/component/intrinsic/basic/state_sequencer.h>

// CONTINUOUS
#include <ctl/component/intrinsic/continuous/continuous_pi.h>

/**
 * @addtogroup continuous_pid_controllers Continuous-Form PID Controllers
 * @ingroup CTL_INTRINSIC_CONTINUOUS
 * @brief A library of discrete PID controllers based on the continuous-time formula.
 */
#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/component/intrinsic/continuous/continuous_pid_aw.h>
#include <ctl/component/intrinsic/continuous/ladrc1.h>
#include <ctl/component/intrinsic/continuous/ladrc2.h>

/**
 * @addtogroup continuous_sogi Continuous-Form SOGI
 * @ingroup CTL_INTRINSIC_CONTINUOUS
 * @brief A SOGI implementation based on discretized continuous-time state equations.
 */
#include <ctl/component/intrinsic/continuous/sogi.h>

/**
 * @addtogroup tracking_continuous_pid Tracking Continuous PID Controller
 * @ingroup CTL_INTRINSIC_CONTINUOUS
 * @brief A composite PID controller for smooth setpoint tracking using a continuous-form PID.
 */
#include <ctl/component/intrinsic/continuous/track_pid.h>

// COMPLEX

/**
 * @addtogroup dq_ladrc1_controller Decoupled D-Q LADRC1 Controller
 * @ingroup CTL_INTRINSIC_COMPLEX
 */
#include <ctl/component/intrinsic/complex/dq_ladrc1.h>

/**
 * @addtogroup dq_pi_controller Decoupled D-Q PI Controller
 * @ingroup CTL_INTRINSIC_COMPLEX
 */
#include <ctl/component/intrinsic/complex/dq_pi.h>

// DISCRETE

/**
 * @addtogroup BIQUAD_filter_api Discrete Filter Library
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A collection of common discrete filters for signal processing.
 */
#include <ctl/component/intrinsic/discrete/biquad_filter.h>

/**
 * @addtogroup df_controllers Direct Form Controllers
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A library of standard direct form IIR filter implementations.
 */
#include <ctl/component/intrinsic/discrete/direct_form.h>

/**
 * @addtogroup discrete_filter_api Discrete Filter Library
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A collection of common discrete filters for signal processing.
 */
#include <ctl/component/intrinsic/discrete/discrete_filter.h>

/**
 * @addtogroup discrete_pid_controller Discrete PID Controller
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief Discrete PID control with configurable sample time.
 */
#include <ctl/component/intrinsic/discrete/discrete_pid.h>

/**
 * @addtogroup discrete_sogi SOGI-based Quadrature Signal Generator
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief Implements a SOGI to generate in-phase and quadrature-phase signals.
 */
#include <ctl/component/intrinsic/discrete/discrete_sogi.h>

/**
 * @addtogroup fir_filter FIR Filter
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A generic FIR filter for custom coefficients.
 */
#include <ctl/component/intrinsic/discrete/fir_filter.h>

/**
 * @addtogroup lead_lag_compensators Lead-Lag Compensators
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A library of discrete IIR filters for control loop compensation.
 */
#include <ctl/component/intrinsic/discrete/lead_lag.h>

/**
 * @addtogroup pole_zero_compensators Pole-Zero Compensators
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A library of discrete IIR filters for control loop compensation.
 */
#include <ctl/component/intrinsic/discrete/pole_zero.h>

/**
 * @addtogroup resonant_controllers Resonant Controllers
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A library of discrete resonant controllers for AC signal tracking.
 */
#include <ctl/component/intrinsic/discrete/proportional_resonant.h>
#include <ctl/component/intrinsic/discrete/proportional_resonant_tuner.h>

/**
 * @addtogroup signal_generators Signal Generators
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A library of modules for generating standard test waveforms.
 */
#include <ctl/component/intrinsic/discrete/signal_generator.h>

/**
 * @addtogroup tracking_pid Tracking PID Controller
 * @ingroup CTL_INTRINSIC_DISCRETE
 * @brief A composite PID controller for smooth setpoint tracking.
 */
#include <ctl/component/intrinsic/discrete/track_discrete_pid.h>

// ADVANCE

/**
 * @addtogroup BACKSTEPPING_CONTROLLER Backstepping Controller
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A nonlinear controller based on systematic Lyapunov design.
 */
#include <ctl/component/intrinsic/advance/back_stepping.h>
#include <ctl/component/intrinsic/advance/fdrc.h>

/**
 * @addtogroup fuzzy_logic_controller Fuzzy Logic Controller
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A complete FLC implementation based on a 2D look-up table.
 */
#include <ctl/component/intrinsic/advance/flc.h>

/**
 * @addtogroup fuzzy_pid_controller Fuzzy PID Controller
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A self-tuning PID controller using fuzzy logic look-up tables.
 */
#include <ctl/component/intrinsic/advance/fuzzy_pid.h>

/**
 * @addtogroup ILC_CONTROLLER Iterative Learning Controller (ILC)
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A controller that improves performance on repetitive tasks by learning from past errors.
 */
#include <ctl/component/intrinsic/advance/ilc.h>

/**
 * @addtogroup IMC_CONTROLLER Internal Model Controller (IMC)
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A robust model-based controller for SISO systems.
 */
#include <ctl/component/intrinsic/advance/imc.h>

/**
 * @addtogroup lms_adaptive_filter LMS Adaptive Filter
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A self-tuning filter that minimizes the mean square error.
 */
#include <ctl/component/intrinsic/advance/lms_filter.h>

/**
 * @addtogroup ADAPTIVE_CONTROLLER Model Reference Adaptive Controller (MRAC)
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief An adaptive controller for SISO systems with unknown or varying parameters.
 */
#include <ctl/component/intrinsic/advance/mrac.h>
#include <ctl/component/intrinsic/advance/paired_lut1d.h>

/**
 * @defgroup repetitive_controller Repetitive Controller (RC)
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief An internal model-based controller for eliminating periodic errors.
 */
#include <ctl/component/intrinsic/advance/repetitive_controller.h>

/**
 * @addtogroup sinc_interpolator Sinc Interpolator
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A high-quality resampling and fractional delay module.
 */
#include <ctl/component/intrinsic/advance/sinc_interpolator.h>

/**
 * @addtogroup sliding_mode_controller Sliding Mode Controller (SMC)
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A nonlinear robust controller based on a sliding surface.
 */
#include <ctl/component/intrinsic/advance/smc.h>

/**
 * @addtogroup lookup_tables Look-Up Tables (LUT)
 * @ingroup CTL_INTRINSIC_ADVANCE
 * @brief A library for 1D and 2D data searching and interpolation.
 */
#include <ctl/component/intrinsic/advance/surf_search.h>

// PROTECTION

/**
 * @addtogroup trip_protector Three-Stage Trip Protector
 * @ingroup CTL_INTRINSIC_PROTECTION
 * @brief An inverse-time overcurrent protection module.
 */
#include <ctl/component/intrinsic/protection/itoc_protection.h>

/**
 * @addtogroup protection_monitor Protection Monitor
 * @ingroup CTL_INTRINSIC_PROTECTION
 * @brief A module for checking multiple variables against their boundaries.
 */
#include <ctl/component/intrinsic/protection/protection.h>
#include <ctl/component/intrinsic/protection/protection_slot.h>
#include <ctl/component/intrinsic/protection/pt100x.h>

/**
 * @addtogroup voltage_event_detector Voltage Sag/Swell Detector
 * @ingroup CTL_INTRINSIC_PROTECTION
 * @brief A module for detecting voltage sag and swell power quality events.
 */
#include <ctl/component/intrinsic/protection/sag_swell.h>

#endif // GMP_CTL_COMPONENT_INTRINSIC_H
