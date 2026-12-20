/**
 * @file templates.cpp
 * @brief Type checks and coexisting float and double runner specializations.
 */
#include "bench.h"
#include <math.h>
#include <string.h>
#include <type_traits>

#include <cctl/ctl_component/digital_power/basic/virtual_imp.hpp>
#include <cctl/ctl_component/digital_power/dcdc/boost.hpp>
#include <cctl/ctl_component/digital_power/inv/gfl_core.hpp>
#include <cctl/ctl_component/digital_power/inv/gfl_pq_droop_ctrl.hpp>
#include <cctl/ctl_component/digital_power/inv/gfm_droop.hpp>
#include <cctl/ctl_component/digital_power/inv/inv_gfm_handover.hpp>
#include <cctl/ctl_component/digital_power/inv/inv_gfm_virtual_impedance.hpp>
#include <cctl/ctl_component/digital_power/mppt/PnO_algorithm.hpp>
#include <cctl/ctl_component/digital_power/sinv/sinv_ref_gen.hpp>
#include <cctl/ctl_component/digital_power/sinv/spfc.hpp>
#include <cctl/ctl_component/dsa/dsa_scope.hpp>
#include <cctl/ctl_component/dsa/dsa_trigger.hpp>
#include <cctl/ctl_component/dsa/ti_dlog/dlog_4ch_f.hpp>
#include <cctl/ctl_component/hardware_preset/acm_motor/ACM_4P24V.hpp>
#include <cctl/ctl_component/hardware_preset/current_sensor/GMP_Quad_Sensor_Docker.hpp>
#include <cctl/ctl_component/hardware_preset/grid_LC_filter/GMP_Harmonia_3ph_LC_filter.hpp>
#include <cctl/ctl_component/hardware_preset/inverter_3ph/GMP_Helios_3PhGaNInv_LV.hpp>
#include <cctl/ctl_component/hardware_preset/inverter_HB/GMP_LVFB_150_2ph_v2.hpp>
#include <cctl/ctl_component/hardware_preset/pmasrm_motor/PMASRM15KW_CURRENT_DISTRIBUTOR_LUT.hpp>
#include <cctl/ctl_component/hardware_preset/pmsm_motor/GBM2804H_100T.hpp>
#include <cctl/ctl_component/interface/adc_channel.hpp>
#include <cctl/ctl_component/interface/dac_channel.hpp>
#include <cctl/ctl_component/interface/gain_model.hpp>
#include <cctl/ctl_component/intrinsic/advance/lms_filter.hpp>
#include <cctl/ctl_component/intrinsic/advance/paired_lut1d.hpp>
#include <cctl/ctl_component/intrinsic/basic/slope_limiter.hpp>
#include <cctl/ctl_component/intrinsic/complex/dq_pi.hpp>
#include <cctl/ctl_component/intrinsic/continuous/continuous_pid.hpp>
#include <cctl/ctl_component/intrinsic/discrete/biquad_filter.hpp>
#include <cctl/ctl_component/intrinsic/discrete/direct_form.hpp>
#include <cctl/ctl_component/intrinsic/discrete/pole_zero.hpp>
#include <cctl/ctl_component/intrinsic/protection/protection_slot.hpp>
#include <cctl/ctl_component/motor_control/basic/decouple.hpp>
#include <cctl/ctl_component/motor_control/consultant/pmsm_consultant.hpp>
#include <cctl/ctl_component/motor_control/current_loop/dtc_svm_core.hpp>
#include <cctl/ctl_component/motor_control/distributor/ipm_fw_distributor.hpp>
#include <cctl/ctl_component/motor_control/distributor/lut_fw_distributor.hpp>
#include <cctl/ctl_component/motor_control/distributor/spm_fw_distributor.hpp>
#include <cctl/ctl_component/motor_control/interface/encoder_switcher.hpp>
#include <cctl/ctl_component/motor_control/mechanical_loop/mit_mech_ctrl.hpp>
#include <cctl/ctl_component/motor_control/motion/knob_pos_loop.hpp>
#include <cctl/ctl_component/motor_control/motion/trapezoidal_traj.hpp>
#include <cctl/ctl_component/motor_control/observer/acim_pos_calc.hpp>
#include <cctl/ctl_component/motor_control/param_est/pmsm_rs_est_mras.hpp>
#include <cctl/ctl_component/motor_control/pmsm_offline_id/pmsm_offline_id_sm.hpp>
#include <cctl/ctl_component/motor_control/suite_acim/acm_sensored_ctrl.hpp>
#include <cctl/ctl_component/motor_control/suite_pmsm/pmsm_ctrl.hpp>

/** @brief Single-precision PI type for the compile-time state check. */
using Pi32 = cctl::ctl_component::dq_pi<float>;
/** @brief Double-precision PI type for the compile-time state check. */
using Pi64 = cctl::ctl_component::dq_pi<double>;
static_assert(std::is_same_v<decltype(Pi32::ctl_dq_pi_t{}.axis[0].kp), float>);
static_assert(std::is_same_v<decltype(Pi64::ctl_dq_pi_t{}.axis[0].kp), double>);

#include "vectors.inc"

/**
 * @brief Run one C++ float behavioral case.
 * @param[in] test Case identifier registered in CTest.
 * @param[in] trace Callback and storage for the ordered samples.
 * @return 1 for a known case, 0 otherwise.
 */
int bench_run_cpp_float(const char* test, bench_trace_t trace)
{
    return bench_run_template<float>(test, trace);
}

/**
 * @brief Run one C++ double behavioral case.
 * @param[in] test Case identifier registered in CTest.
 * @param[in] trace Callback and storage for the ordered samples.
 * @return 1 for a known case, 0 otherwise.
 */
int bench_run_cpp_double(const char* test, bench_trace_t trace)
{
    return bench_run_template<double>(test, trace);
}
