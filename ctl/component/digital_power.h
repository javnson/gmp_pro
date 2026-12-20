/**
 * @file digital_power.h
 * @brief Digital power controllers and grid synchronization.
 * @note This optional C index declares no independent API. Select individual
 * headers in ctl/component_f or cctl/ctl_component for typed implementations.
 */
#ifndef GMP_CTL_COMPONENT_DIGITAL_POWER_H
#define GMP_CTL_COMPONENT_DIGITAL_POWER_H

#include <ctl/math_block/gmp_math.h>

/**
 * @defgroup CTL_DP_LIB Digital Power Control Library
 * @brief Digital power conversion, grid interfaces and synchronization.
 */

//
// ----------------- Second Level Groups -----------------
//

/**
 * @defgroup CTL_COMPONENTS Digital Power Components
 * @ingroup CTL_DP_LIB
 * @brief Fundamental, reusable building blocks for digital power applications.
 */

/**
 * @defgroup CTL_TOPOLOGIES Digital Power Topology Presets
 * @ingroup CTL_DP_LIB
 * @brief Pre-configured controllers for common power electronics topologies.
 */

// BASIC

/**
 * @addtogroup protection_strategy_api
 * @ingroup CTL_COMPONENTS
 * @brief Functions and data structures for standard VIP (Voltage, Current, Power) protection.
 */
#include <ctl/component/digital_power/basic/protectoion_strategy.h>

/**
 * @addtogroup sil_interface_api Software-in-the-Loop (SIL) Interface API
 * @ingroup CTL_COMPONENTS
 * @brief Data structures for communication with a simulation environment.
 */
#include <ctl/component/digital_power/basic/std_sil_dp_interface.h>
#include <ctl/component/digital_power/basic/virtual_imp.h>

// DCDC

/**
 * @defgroup boost_controller_api Boost Controller API
 * @ingroup CTL_TOPOLOGIES
 * @brief Functions and data structures for Boost converter control.
 */
#include <ctl/component/digital_power/dcdc/boost.h>

/**
 * @defgroup buck_controller_api Buck Controller API
 * @ingroup CTL_TOPOLOGIES
 * @brief Functions and data structures for Buck converter control.
 */
#include <ctl/component/digital_power/dcdc/buck.h>
#include <ctl/component/digital_power/dcdc/clllc.h>
#include <ctl/component/digital_power/dcdc/dcdc_core.h>

/**
 * @defgroup CTL_BUCKBOOST_API 4-Switch Buck-Boost API
 * @ingroup CTL_TOPOLOGIES
 * @brief Provides a duty cycle calculation strategy for a 4-switch Buck-Boost converter,
 * covering four distinct operating regions for smooth transitions.
 */
#include <ctl/component/digital_power/dcdc/fsbb.h>

// MPPT

/**
 * @defgroup mppt_api MPPT(Maximum Power Point Tracking) API
 * @ingroup CTL_COMPONENTS
 * @brief Maximum Power Point Tracking algorithm.
 */
#include <ctl/component/digital_power/mppt/INC_algorithm.h>
#include <ctl/component/digital_power/mppt/PnO_algorithm.h>

// SINV

/**
 * @defgroup CTL_TOPOLOGY_SINV_H_API Single-Phase Inverter Topology API
 * @ingroup CTL_TOPOLOGIES
 * @brief Defines the data structures, control flags, and function interfaces for a
 * comprehensive single-phase inverter, including harmonic compensation and multiple
 * operating modes.
 */
#include <ctl/component/digital_power/sinv/sinv_core.h>
#include <ctl/component/digital_power/sinv/sinv_outer_loop.h>
#include <ctl/component/digital_power/sinv/sinv_protect.h>
#include <ctl/component/digital_power/sinv/sinv_rc_core.h>
#include <ctl/component/digital_power/sinv/sinv_ref_gen.h>
#include <ctl/component/digital_power/sinv/sms_pq.h>

/**
 * @addtogroup spfc_api Single Phase PFC API
 * @ingroup CTL_TOPOLOGIES
 * @brief Controller for single-phase Power Factor Correction.
 */
#include <ctl/component/digital_power/sinv/spfc.h>

/**
 * @addtogroup spll_api Single Phase PLL API
 * @ingroup CTL_COMPONENTS
 * @brief A Phase-Locked Loop for single-phase grid synchronization.
 */
#include <ctl/component/digital_power/sinv/spll_sogi.h>
#include <ctl/component/digital_power/sinv/spll_sogi_dc.h>

// INV

/**
 * @addtogroup CTL_TOPOLOGY_INV_H_API
 * @ingroup CTL_TOPOLOGIES
 * @brief Defines the data structures, control flags, and function interfaces for a
 * comprehensive three-phase inverter, including harmonic compensation, droop control,
 * and multiple operating modes.
 */
#include <ctl/component/digital_power/inv/gfl_core.h>
#include <ctl/component/digital_power/inv/gfl_pq_ctrl.h>
#include <ctl/component/digital_power/inv/gfl_pq_droop_ctrl.h>
#include <ctl/component/digital_power/inv/gfm_droop.h>
#include <ctl/component/digital_power/inv/inv_gfm_droop_ctrl.h>
#include <ctl/component/digital_power/inv/inv_gfm_handover.h>
#include <ctl/component/digital_power/inv/inv_gfm_transition.h>
#include <ctl/component/digital_power/inv/inv_gfm_virtual_impedance.h>
#include <ctl/component/digital_power/inv/inv_gfm_vsm_ctrl.h>
#include <ctl/component/digital_power/inv/inv_hcm.h>
#include <ctl/component/digital_power/inv/inv_neg_ctrl.h>
#include <ctl/component/digital_power/inv/inv_voltage_ctrl.h>
#include <ctl/component/digital_power/inv/inv_zero_ctrl.h>
#include <ctl/component/digital_power/inv/pll_ddsrf.h>
#include <ctl/component/digital_power/inv/pll_dsogi.h>

/**
 * @addtogroup CTL_PLL_API
 * @ingroup CTL_COMPONENTS
 * @brief A standard three-phase SRF-PLL for grid synchronization.
 */
#include <ctl/component/digital_power/inv/pll_srf.h>

#endif // GMP_CTL_COMPONENT_DIGITAL_POWER_H
