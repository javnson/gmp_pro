/**
 * @file motor_control.h
 * @brief Machine controllers, observers and parameter estimation.
 * @note This optional C index declares no independent API. Select individual
 * headers in ctl/component_f or cctl/ctl_component for typed implementations.
 */
#ifndef GMP_CTL_COMPONENT_MOTOR_CONTROL_H
#define GMP_CTL_COMPONENT_MOTOR_CONTROL_H

#include <ctl/math_block/gmp_math.h>

/**
 * @defgroup CTL_MC_LIB Motor Control Library
 * @brief Motor control loops, estimation and application suites.
 */

//
// ----------------- Second Level Groups -----------------
//

/**
 * @defgroup CTL_MC_COMPONENT Motor Controller Components
 * @ingroup CTL_MC_LIB
 * @brief Fundamental, reusable building blocks for motor control template library.
 */

/**
 * @defgroup CTL_MC_OBSERVER Motor Controller Observer & Estimate
 * @ingroup CTL_MC_LIB
 * @brief Fundamental, reusable building blocks for motor control template library.
 */

/**
 * @defgroup CTL_MC_SUITE Motor Controller Suite
 * @ingroup CTL_MC_LIB
 * @brief Pre-configured controllers for motor control.
 */

/**
 * @defgroup CTL_MC_PRESET Motor - Motor Controller Preset
 * @ingroup CTL_MC_LIB
 * @brief Motor & Motor controller hardware preset.
 */

// Select one board and motor preset separately from ctl/component/hardware_preset.

// INTERFACE

/**
 * @addtogroup MC_ENCODER Encoder Interface
 * @ingroup CTL_MC_COMPONENT
 * @brief This module contains interfaces for various position and speed encoders.
 */
#include <ctl/component/motor_control/interface/encoder.h>
#include <ctl/component/motor_control/interface/encoder_switcher.h>

/**
 * @addtogroup MC_INTERFACE Motor Control Interface
 * @ingroup CTL_MC_COMPONENT
 * @brief Standardized interfaces for motor sensors and controllers.
 */
#include <ctl/component/motor_control/interface/motor_universal_interface.h>
#include <ctl/component/motor_control/interface/sensorless_handover.h>
#include <ctl/component/motor_control/interface/startup_excitation.h>
#include <ctl/component/motor_control/interface/std_sil_motor_interface.h>

// BASIC

/**
 * @addtogroup MC_DECOUPLE_PMSM PMSM Decoupling Control
 * @ingroup CTL_MC_COMPONENT
 * @brief Decoupling voltage calculation for Permanent Magnet Synchronous Motors.
 */
#include <ctl/component/motor_control/basic/decouple.h>

/**
 * @addtogroup EncoderCalibrate Absolute Position Encoder Calibration
 * @ingroup CTL_MC_COMPONENT
 * @brief Align the rotor and record the mechanical zero of a single-turn encoder.
 */
#include <ctl/component/motor_control/basic/encoder_calibrate.h>
#include <ctl/component/motor_control/basic/mtr_protection.h>

/**
 * @addtogroup ConstFGen Constant Frequency Generator
 * @ingroup CTL_MC_COMPONENT
 * @brief A module to generate a constant frequency signal output.
 */
#include <ctl/component/motor_control/basic/vf_generator.h>

/**
 * @addtogroup MC_VOLTAGE_CALCULATOR Voltage Calculator
 * @ingroup CTL_MC_COMPONENT
 * @brief Calculates AC phase voltages from DC bus voltage and SVPWM signals.
 */
#include <ctl/component/motor_control/basic/voltage_calculator.h>

// CONSULTANT

/**
 * @defgroup MC_IM_CONSULTANT Induction Motor Design Consultant
 * @ingroup CTL_MC_COMPONENT
 * @brief A structure to hold all design parameters for an induction motor.
 */
#include <ctl/component/motor_control/consultant/acim_consultant.h>

/**
 * @defgroup MC_DRIVER_CONSULTANT Motor Driver Consultant
 * @ingroup CTL_MC_COMPONENT
 * @brief Defines parameters and structures related to the motor driver hardware and software configuration.
 */
#include <ctl/component/motor_control/consultant/inverter_consultant.h>
#include <ctl/component/motor_control/consultant/mech_consultant.h>
#include <ctl/component/motor_control/consultant/nameplate_consultant.h>

/**
 * @defgroup MC_PMSM_NAMEPLATE PMSM Nameplate Consultant
 * @ingroup CTL_MC_COMPONENT
 * @brief Holds the rated (nameplate) parameters of a PMSM.
 */
#include <ctl/component/motor_control/consultant/pmsm_consultant.h>

/**
 * @defgroup MOTOR_PER_UNIT_SYSTEM Motor Per-Unit System Consultant
 * @ingroup CTL_MC_COMPONENT
 * @brief A module to establish base quantities for per-unit calculations in motor control.
 */
#include <ctl/component/motor_control/consultant/pu_consultant.h>

/**
 * @defgroup MC_DEFINES Motor Control Definitions
 * @ingroup CTL_MC_COMPONENT
 * @brief A collection of common definitions, constants, and macros for motor control.
 */
#include <ctl/component/motor_control/consultant/unit_consultant.h>

// CURRENT LOOP

/**
 * @defgroup DTC_CONTROLLER Direct Torque Controller (DTC)
 * @ingroup CTL_MC_COMPONENT
 * @brief A high-performance controller based on direct flux and torque regulation.
 */
#include <ctl/component/motor_control/current_loop/dtc_svm_core.h>

/**
 * @addtogroup CURRENT_CONTROLLER
 * @ingroup CTL_MC_COMPONENT
 * @brief The core current regulation loop for an FOC motor controller.
 */
#include <ctl/component/motor_control/current_loop/foc_core.h>
#include <ctl/component/motor_control/current_loop/imfoc_core.h>
#include <ctl/component/motor_control/current_loop/pmsm_dbptc.h>

// DISTRIBUTOR
#include <ctl/component/motor_control/distributor/ipm_fw_distributor.h>

/**
 * @defgroup CURRENT_DISTRIBUTOR LUT Current Distributor
 * @ingroup CTL_MC_COMPONENT
 * @brief Distributes a total current command into Id and Iq components via a LUT.
 */
#include <ctl/component/motor_control/distributor/lut_fw_distributor.h>
#include <ctl/component/motor_control/distributor/spm_fw_distributor.h>

// MECHANICAL LOOP
#include <ctl/component/motor_control/mechanical_loop/basic_mech_ctrl.h>
#include <ctl/component/motor_control/mechanical_loop/ladrc_pos_ctrl.h>

/**
 * @defgroup LADRC_SPEED_PU LADRC Speed Controller (Per-Unit)
 * @ingroup CTL_MC_COMPONENT
 * @brief A robust, per-unit speed controller using Active Disturbance Rejection.
 */
#include <ctl/component/motor_control/mechanical_loop/ladrc_spd_ctrl.h>
#include <ctl/component/motor_control/mechanical_loop/mit_mech_ctrl.h>
#include <ctl/component/motor_control/mechanical_loop/smc_mech_ctrl.h>

// MOTION

/**
 * @addtogroup KNOB_POSITION_LOOP Haptic Knob Position Loop
 * @ingroup CTL_MC_COMPONENT
 * @brief A position controller that simulates discrete detents.
 */
#include <ctl/component/motor_control/motion/knob_pos_loop.h>

/**
 * @defgroup S_CURVE_PLANNER S-Curve Trajectory Planner
 * @ingroup CTL_MC_COMPONENT
 * @brief Generates smooth S-shaped velocity profiles.
 */
#include <ctl/component/motor_control/motion/s_curve_traj.h>
#include <ctl/component/motor_control/motion/sogi_traj.h>

/**
 * @defgroup TRAPEZOIDAL_PLANNER Trapezoidal Trajectory Planner
 * @ingroup CTL_MC_COMPONENT
 * @brief Generates trapezoidal velocity profiles for position control.
 */
#include <ctl/component/motor_control/motion/trapezoidal_traj.h>

// OBSERVER

/**
 * @addtogroup IM_FLUX_OBSERVER Induction Motor Flux and Torque Observer
 * @ingroup CTL_MC_OBSERVER
 * @brief A module for estimating IM rotor flux and electromagnetic torque.
 */
#include <ctl/component/motor_control/observer/acim_fo.h>

/**
 * @defgroup ACM_POS_CALC ACM Position Calculator
 * @ingroup CTL_MC_OBSERVER
 * @brief A module for estimating rotor flux angle in an AC Induction Motor.
 * @details Implements the core calculations for indirect field-oriented control (IFOC).
 */
#include <ctl/component/motor_control/observer/acim_pos_calc.h>

/**
 * @defgroup ACM_SMO ACM Sliding Mode Observer
 * @ingroup CTL_MC_OBSERVER
 * @brief A sensorless module for estimating speed and flux angle of an ACM.
 */
#include <ctl/component/motor_control/observer/acim_smo.h>
#include <ctl/component/motor_control/observer/ato_pll.h>

/**
 * @defgroup BLDC_HALL_ESTIMATOR BLDC Hall Sensor Estimator
 * @ingroup CTL_MC_OBSERVER
 * @brief A module for calculating smooth speed and position from Hall sensors.
 */
#include <ctl/component/motor_control/observer/bldc_hall.h>
#include <ctl/component/motor_control/observer/bldc_zcd_obs.h>

/**
 * @addtogroup PMSM_SMO PMSM SMO Estimator
 * @ingroup CTL_MC_OBSERVER
 * @brief A module for sensorless position and speed estimation using SMO.
 * @details Implements the observer model, sliding control law, filtering, and PLL
 * required to track the rotor angle of a PMSM.
 */
#include <ctl/component/motor_control/observer/pmsm_esmo.h>
#include <ctl/component/motor_control/observer/pmsm_esmo_fsm.h>

/**
 * @addtogroup PMSM_FLUX_OBSERVER
 * @ingroup CTL_MC_OBSERVER
 * @brief PMSM Observer of Flux.
 */
#include <ctl/component/motor_control/observer/pmsm_fo.h>

/**
 * @addtogroup PMSM_HFI PMSM HFI Estimator
 * @ingroup CTL_MC_OBSERVER
 * @brief A module for sensorless position and speed estimation using HFI.
 * @details Implements the signal injection, demodulation, filtering, and PLL
 * required to track the rotor angle of a salient PMSM at low speeds.
 */
#include <ctl/component/motor_control/observer/pmsm_hfi.h>

// PARAM EST

/**
 * @defgroup ONLINE_RS_ESTIMATOR Online Rs Estimator (MRAS)
 * @ingroup CTL_MC_OBSERVER
 * @brief An online estimator for stator resistance based on the Model Reference Adaptive System principle.
 * @details This module continuously updates the estimated stator resistance (Rs) to track changes
 * due to temperature variations during motor operation. It uses the d-axis voltage equation
 * as the reference model and a PI controller as the adaptation mechanism.
 */
#include <ctl/component/motor_control/param_est/pmsm_rs_est_mras.h>

// PMSM OFFLINE ID

/**
 * @defgroup OFFLINE_ESTIMATION Offline Parameter Estimation
 * @ingroup CTL_MC_OBSERVER
 * @brief A module to automatically identify key PMSM parameters.
 */
#include <ctl/component/motor_control/pmsm_offline_id/pmsm_offline_id_sm.h>

// SUITE PMSM

/**
 * @addtogroup MC_PMSM_SENSORED_CONTROLLER Sensored PMSM FOC Controller
 * @ingroup CTL_MC_SUITE
 * @brief A complete Field-Oriented Controller for Permanent Magnet Synchronous Motors.
 */
#include <ctl/component/motor_control/suite_pmsm/pmsm_ctrl.h>

/**
 * @addtogroup PMSM_HFI_BARE_CONTROLLER
 * @ingroup CTL_MC_SUITE
 * @brief A module for controlling a PMSM using Field-Oriented Control.
 * @details This module contains the data structures and functions to implement a
 * full FOC controller with cascaded control loops for position, velocity,
 * and current.
 */
#include <ctl/component/motor_control/suite_pmsm/pmsm_ctrl_hfi.h>

/**
 * @addtogroup PMSM_MTPA_CONTROLLER
 * @ingroup CTL_MC_SUITE
 * @brief A module for controlling a PMSM using FOC with an MTPA strategy.
 */
#include <ctl/component/motor_control/suite_pmsm/pmsm_ctrl_mtpa.h>

/**
 * @addtogroup PMSM_SMO_CONTROLLER
 * @ingroup CTL_MC_SUITE
 * @brief A module for sensorless FOC of a PMSM using a Sliding Mode Observer.
 */
#include <ctl/component/motor_control/suite_pmsm/pmsm_ctrl_smo.h>

// SUITE ACIM

/**
 * @addtogroup MC_ACM_SENSORED_CONTROLLER Sensored ACM FOC Controller
 * @ingroup CTL_MC_SUITE
 * @brief A complete Field-Oriented Controller for AC Induction Motors.
 */
#include <ctl/component/motor_control/suite_acim/acm_sensored_ctrl.h>

#endif // GMP_CTL_COMPONENT_MOTOR_CONTROL_H
