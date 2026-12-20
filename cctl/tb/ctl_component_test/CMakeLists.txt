cmake_minimum_required(VERSION 3.20)
project(ctl_component_test LANGUAGES C CXX)
include(CTest)
get_filename_component(GMP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)

# Deliberately compile both C++ precisions together without any C-side configuration.
add_library(ctl_component_templates OBJECT templates.cpp)
target_compile_features(ctl_component_templates PRIVATE cxx_std_17)
target_include_directories(ctl_component_templates PRIVATE "${GMP_ROOT}")
if(MSVC)
    target_compile_options(ctl_component_templates PRIVATE /bigobj /utf-8 /permissive-)
endif()

set(ctl_sources
    dsa/src/dsa_scope.c
    digital_power/basic/src/ctl_dp_basic.c
    digital_power/inv/src/ctl_dp_gfl_pq_droop_ctrl.c
    digital_power/inv/src/ctl_dp_gfm_virtual_impedance.c
    digital_power/mppt/src/ctl_dp_mppt_po.c
    digital_power/sinv/src/ctl_dp_spfc.c
    digital_power/sinv/src/ctl_sinv_ref_gen.c
    interface/src/ctl_component_interface.c
    intrinsic/advance/src/ctl_adv_lms.c
    intrinsic/advance/src/ctl_adv_lut_pair.c
    intrinsic/basic/src/ctl_divider.c
    intrinsic/basic/src/ctl_saturation.c
    intrinsic/basic/src/ctl_slope_limiter.c
    intrinsic/complex/src/ctl_dq_pi.c
    intrinsic/continuous/src/ctl_continuous_pi.c
    intrinsic/continuous/src/ctl_continuous_pid.c
    intrinsic/discrete/src/ctl_discrete_biquad_filter.c
    intrinsic/discrete/src/ctl_discrete_df.c
    intrinsic/discrete/src/ctl_discrete_filter.c
    intrinsic/discrete/src/ctl_discrete_pole_zero.c
    intrinsic/protection/src/ctl_protection.c
    motor_control/consultant/src/ctl_mc_pmsm_consultant.c
    motor_control/distributor/src/ctl_mc_ipm_fw.c
    motor_control/distributor/src/ctl_mc_lut_fw.c
    motor_control/mechanical_loop/src/ctl_mc_mit_mech_ctrl.c
    motor_control/observer/src/ctl_mc_acim_pos_calc.c
)
list(TRANSFORM ctl_sources PREPEND "${GMP_ROOT}/ctl/component/")

function(register_family family)
    foreach(name IN LISTS ARGN)
        add_test(NAME ${backend}_${name} COMMAND bench_${backend} ${name})
        set_tests_properties(${backend}_${name} PROPERTIES LABELS "${family};${backend}")
        if(backend STREQUAL component_f)
            add_test(NAME same_float_${name}
                COMMAND "${CMAKE_COMMAND}"
                    "-DREFERENCE=$<TARGET_FILE:bench_ctl_float>"
                    "-DCANDIDATE=$<TARGET_FILE:bench_component_f>"
                    "-DCASE=${name}"
                    -P "${CMAKE_CURRENT_SOURCE_DIR}/compare_float.cmake")
            set_tests_properties(same_float_${name} PROPERTIES LABELS "${family};same_float")
        endif()
    endforeach()
endfunction()

# The three C variants have identical symbol names, so each needs its own executable.
foreach(backend IN ITEMS ctl_float ctl_double component_f)
    add_executable(bench_${backend} main.cpp native.c native_pmsm.c ${ctl_sources})
    target_link_libraries(bench_${backend} PRIVATE ctl_component_templates)
    target_compile_features(bench_${backend} PRIVATE c_std_11 cxx_std_17)
    target_compile_definitions(bench_${backend} PRIVATE GMP_CTL_PORTABLE)
    target_include_directories(bench_${backend} PRIVATE "${GMP_ROOT}")
    if(backend STREQUAL component_f)
        target_compile_definitions(bench_${backend} PRIVATE BENCH_COMPONENT_F)
        target_include_directories(bench_${backend} BEFORE PRIVATE "${GMP_ROOT}/ctl/component_f")
    else()
        target_include_directories(bench_${backend} BEFORE PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/config")
        if(backend STREQUAL ctl_double)
            target_compile_definitions(bench_${backend} PRIVATE BENCH_DOUBLE)
        endif()
    endif()
    if(MSVC)
        target_compile_options(bench_${backend} PRIVATE /utf-8)
    else()
        target_link_libraries(bench_${backend} PRIVATE m)
    endif()
    register_family(intrinsic dq_pi continuous_pid direct_form paired_lut1d slope_limiter protection_slot
        lms_filter pole_zero biquad_filter)
    register_family(digital_power inv_gfm_handover virtual_imp PnO_algorithm boost sinv_ref_gen spfc
        gfl_core gfl_pq_droop_ctrl gfm_droop inv_gfm_virtual_impedance)
    register_family(dsa dsa_trigger dlog_4ch_f dsa_scope)
    register_family(interface gain_model adc_channel dac_channel)
    register_family(motor_control decouple encoder_switcher pmsm_consultant mit_mech_ctrl acim_pos_calc
        dtc_svm_core spm_fw_distributor lut_fw_distributor trapezoidal_traj pmsm_rs_est_mras
        pmsm_offline_id_sm acm_sensored_ctrl pmsm_ctrl knob_pos_loop ipm_fw_distributor)
    register_family(hardware_preset harmonia_lc quad_sensor lvfb acm_preset pmsm_preset pmasrm_lut helios)
endforeach()

# DataLink Scope is the platform-bound adapter. Its C API needs xplt.config.h and
# the real DataLink, CRC and Scope services without GMP_CTL_PORTABLE.
set(hosted_sources
    core/base/checksum/src/crc16.c
    core/dev/datalink/src/gmp_datalink.c
    core/dev/datalink/src/gmp_dl_facility.c
    core/dev/datalink/src/gmp_scope.c
    ctl/component/dsa/src/dsa_dl_scope.c
    ctl/component/dsa/src/dsa_scope.c
    ctl/component/dsa/src/dsa_trigger.c
    ctl/component/intrinsic/basic/src/ctl_divider.c
)
list(TRANSFORM hosted_sources PREPEND "${GMP_ROOT}/")
foreach(backend IN ITEMS ctl_float component_f)
    set(target scope_${backend})
    add_executable(${target} hosted/scope.cpp hosted/native_scope.c ${hosted_sources})
    target_compile_features(${target} PRIVATE c_std_11 cxx_std_17)
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/hosted" "${GMP_ROOT}")
    if(backend STREQUAL component_f)
        target_compile_definitions(${target} PRIVATE BENCH_COMPONENT_F)
    endif()
    if(MSVC)
        target_compile_options(${target} PRIVATE /utf-8)
    else()
        target_link_libraries(${target} PRIVATE m)
    endif()
    add_test(NAME ${target}_dsa_dl_scope COMMAND ${target})
    set_tests_properties(${target}_dsa_dl_scope PROPERTIES LABELS "dsa;hosted;${backend}")
endforeach()

foreach(name IN ITEMS numeric objects)
    add_executable(test_${name} ${name}.cpp)
    target_compile_features(test_${name} PRIVATE cxx_std_17)
    target_include_directories(test_${name} PRIVATE "${GMP_ROOT}")
    if(MSVC)
        target_compile_options(test_${name} PRIVATE /utf-8 /permissive-)
    endif()
    add_test(NAME cpp_${name} COMMAND test_${name})
    set_tests_properties(cpp_${name} PROPERTIES LABELS "cpp;intrinsic")
endforeach()
