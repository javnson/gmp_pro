/**
 * @file native.c
 * @brief CTL profile selection and the native C numerical runner.
 */
#include "bench.h"
#include <math.h>
#include <string.h>

// TI DLOG accepts a platform-provided float32_t even in a double CTL build.
/** @brief TI DLOG sample scalar, fixed at 32 bits for the original C API. */
typedef float float32_t;

#if defined(BENCH_COMPONENT_F)
#include <ctl/component_f/digital_power/basic/virtual_imp.h>
#include <ctl/component_f/digital_power/dcdc/boost.h>
#include <ctl/component_f/digital_power/inv/gfl_core.h>
#include <ctl/component_f/digital_power/inv/gfl_pq_droop_ctrl.h>
#include <ctl/component_f/digital_power/inv/gfm_droop.h>
#include <ctl/component_f/digital_power/inv/inv_gfm_handover.h>
#include <ctl/component_f/digital_power/inv/inv_gfm_virtual_impedance.h>
#include <ctl/component_f/digital_power/mppt/PnO_algorithm.h>
#include <ctl/component_f/digital_power/sinv/sinv_ref_gen.h>
#include <ctl/component_f/digital_power/sinv/spfc.h>
#include <ctl/component_f/dsa/dsa_scope.h>
#include <ctl/component_f/dsa/dsa_trigger.h>
#include <ctl/component_f/dsa/ti_dlog/dlog_4ch_f.h>
#include <ctl/component_f/hardware_preset/acm_motor/ACM_4P24V.h>
#include <ctl/component_f/hardware_preset/current_sensor/GMP_Quad_Sensor_Docker.h>
#include <ctl/component_f/hardware_preset/grid_LC_filter/GMP_Harmonia_3ph_LC_filter.h>
#include <ctl/component_f/hardware_preset/inverter_3ph/GMP_Helios_3PhGaNInv_LV.h>
#include <ctl/component_f/hardware_preset/inverter_HB/GMP_LVFB_150_2ph_v2.h>
#include <ctl/component_f/hardware_preset/pmasrm_motor/PMASRM15KW_CURRENT_DISTRIBUTOR_LUT.h>
#include <ctl/component_f/interface/adc_channel.h>
#include <ctl/component_f/interface/dac_channel.h>
#include <ctl/component_f/interface/gain_model.h>
#include <ctl/component_f/intrinsic/advance/lms_filter.h>
#include <ctl/component_f/intrinsic/advance/paired_lut1d.h>
#include <ctl/component_f/intrinsic/basic/slope_limiter.h>
#include <ctl/component_f/intrinsic/complex/dq_pi.h>
#include <ctl/component_f/intrinsic/continuous/continuous_pid.h>
#include <ctl/component_f/intrinsic/discrete/biquad_filter.h>
#include <ctl/component_f/intrinsic/discrete/direct_form.h>
#include <ctl/component_f/intrinsic/discrete/pole_zero.h>
#include <ctl/component_f/intrinsic/protection/protection_slot.h>
#include <ctl/component_f/motor_control/basic/decouple.h>
#include <ctl/component_f/motor_control/consultant/pmsm_consultant.h>
#include <ctl/component_f/motor_control/current_loop/dtc_svm_core.h>
#include <ctl/component_f/motor_control/distributor/ipm_fw_distributor.h>
#include <ctl/component_f/motor_control/distributor/lut_fw_distributor.h>
#include <ctl/component_f/motor_control/distributor/spm_fw_distributor.h>
#include <ctl/component_f/motor_control/interface/encoder_switcher.h>
#include <ctl/component_f/motor_control/mechanical_loop/mit_mech_ctrl.h>
#include <ctl/component_f/motor_control/motion/knob_pos_loop.h>
#include <ctl/component_f/motor_control/motion/trapezoidal_traj.h>
#include <ctl/component_f/motor_control/observer/acim_pos_calc.h>
#include <ctl/component_f/motor_control/param_est/pmsm_rs_est_mras.h>
#include <ctl/component_f/motor_control/pmsm_offline_id/pmsm_offline_id_sm.h>
#include <ctl/component_f/motor_control/suite_acim/acm_sensored_ctrl.h>
#include <ctl/component_f/motor_control/suite_pmsm/pmsm_ctrl.h>
#else
#include <ctl/component/digital_power/basic/virtual_imp.h>
#include <ctl/component/digital_power/dcdc/boost.h>
#include <ctl/component/digital_power/inv/gfl_core.h>
#include <ctl/component/digital_power/inv/gfl_pq_droop_ctrl.h>
#include <ctl/component/digital_power/inv/gfm_droop.h>
#include <ctl/component/digital_power/inv/inv_gfm_handover.h>
#include <ctl/component/digital_power/inv/inv_gfm_virtual_impedance.h>
#include <ctl/component/digital_power/mppt/PnO_algorithm.h>
#include <ctl/component/digital_power/sinv/sinv_ref_gen.h>
#include <ctl/component/digital_power/sinv/spfc.h>
#include <ctl/component/dsa/dsa_scope.h>
#include <ctl/component/dsa/dsa_trigger.h>
#include <ctl/component/dsa/ti_dlog/dlog_4ch_f.h>
#include <ctl/component/hardware_preset/acm_motor/ACM_4P24V.h>
#include <ctl/component/hardware_preset/current_sensor/GMP_Quad_Sensor_Docker.h>
#include <ctl/component/hardware_preset/grid_LC_filter/GMP_Harmonia_3ph_LC_filter.h>
#include <ctl/component/hardware_preset/inverter_3ph/GMP_Helios_3PhGaNInv_LV.h>
#include <ctl/component/hardware_preset/inverter_HB/GMP_LVFB_150_2ph_v2.h>
#include <ctl/component/hardware_preset/pmasrm_motor/PMASRM15KW_CURRENT_DISTRIBUTOR_LUT.h>
#include <ctl/component/interface/adc_channel.h>
#include <ctl/component/interface/dac_channel.h>
#include <ctl/component/interface/gain_model.h>
#include <ctl/component/intrinsic/advance/lms_filter.h>
#include <ctl/component/intrinsic/advance/paired_lut1d.h>
#include <ctl/component/intrinsic/basic/slope_limiter.h>
#include <ctl/component/intrinsic/complex/dq_pi.h>
#include <ctl/component/intrinsic/continuous/continuous_pid.h>
#include <ctl/component/intrinsic/discrete/biquad_filter.h>
#include <ctl/component/intrinsic/discrete/direct_form.h>
#include <ctl/component/intrinsic/discrete/pole_zero.h>
#include <ctl/component/intrinsic/protection/protection_slot.h>
#include <ctl/component/motor_control/basic/decouple.h>
#include <ctl/component/motor_control/consultant/pmsm_consultant.h>
#include <ctl/component/motor_control/current_loop/dtc_svm_core.h>
#include <ctl/component/motor_control/distributor/ipm_fw_distributor.h>
#include <ctl/component/motor_control/distributor/lut_fw_distributor.h>
#include <ctl/component/motor_control/distributor/spm_fw_distributor.h>
#include <ctl/component/motor_control/interface/encoder_switcher.h>
#include <ctl/component/motor_control/mechanical_loop/mit_mech_ctrl.h>
#include <ctl/component/motor_control/motion/knob_pos_loop.h>
#include <ctl/component/motor_control/motion/trapezoidal_traj.h>
#include <ctl/component/motor_control/observer/acim_pos_calc.h>
#include <ctl/component/motor_control/param_est/pmsm_rs_est_mras.h>
#include <ctl/component/motor_control/pmsm_offline_id/pmsm_offline_id_sm.h>
#include <ctl/component/motor_control/suite_acim/acm_sensored_ctrl.h>
#include <ctl/component/motor_control/suite_pmsm/pmsm_ctrl.h>
#endif

#if defined(BENCH_DOUBLE)
_Static_assert(sizeof(ctrl_gt) == sizeof(double) && sizeof(parameter_gt) == sizeof(double), "CTL double config");
#else
_Static_assert(sizeof(ctrl_gt) == sizeof(float) && sizeof(parameter_gt) == sizeof(float), "CTL float config");
#endif

/**
 * @brief Evaluate the preset magnet flux in an isolated C translation unit.
 * @return Flux linkage in Wb.
 */
double bench_pmsm_flux(void);

#include "vectors.inc"
