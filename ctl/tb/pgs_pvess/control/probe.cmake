# Compile the positive-sequence current controller separately for each choice.
# No definitions or arithmetic backends leak into either SIL controller library.
set(INV_SRC "${PVESS_ROOT}/ctl/component/digital_power/inv/src")
set(CTL_SRC "${PVESS_ROOT}/ctl/component/intrinsic")
set(IQ_SRC "${PVESS_ROOT}/third_party/iqmath/src")

function(pvess_probe target components parallel injection)
    add_executable(${target} control/test_gfl_contract.c "${INV_SRC}/ctl_dp_gfl_core.c")
    target_link_libraries(${target} PRIVATE ${components})
    target_compile_definitions(${target} PRIVATE
        PROBE_EXPECT_PARALLEL=${parallel} PROBE_EXPECT_INJECTION=${injection})
    # Test the original convention by leaving both macros undefined.
    if(parallel)
        target_compile_definitions(${target} PRIVATE GFL_CURRENT_PI_PARALLEL=1)
    endif()
    if(injection)
        target_compile_definitions(${target} PRIVATE GFL_DECOUPLE_INJECTION_POSITIVE=1)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

function(pvess_probe_backend suffix config)
    set(lib pvess_probe_components${suffix})
    add_library(${lib} STATIC
        "${INV_SRC}/ctl_dp_pll_srf.c"
        "${CTL_SRC}/continuous/src/ctl_continuous_pid.c"
        "${CTL_SRC}/discrete/src/ctl_discrete_filter.c"
        "${CTL_SRC}/discrete/src/ctl_discrete_lead_lag.c"
        "${CTL_SRC}/discrete/src/ctl_discrete_sg.c"
        "${CTL_SRC}/discrete/src/ctl_discrete_biquad_filter.c")
    target_include_directories(${lib} PUBLIC "${config}" "${PVESS_ROOT}")
    target_compile_definitions(${lib} PUBLIC GMP_CTL_PORTABLE)
    if(suffix STREQUAL "_iq24")
        target_compile_definitions(${lib} PUBLIC GMP_CTL_TEST_IQMATH GLOBAL_IQ=24)
        target_sources(${lib} PRIVATE
            "${IQ_SRC}/_IQNmpy.c" "${IQ_SRC}/_IQNtoF.c"
            "${IQ_SRC}/_IQNsin_cos.c" "${IQ_SRC}/_IQNtables.c"
            "${IQ_SRC}/_IQNfrac.c" "${IQ_SRC}/_IQNdiv.c")
    endif()
    if(MSVC)
        target_compile_options(${lib} PRIVATE /utf-8)
    else()
        target_link_libraries(${lib} PUBLIC m)
    endif()
    if(suffix STREQUAL "_iq24")
        # Limit IQ24 coverage to feedforward conventions and the handover API.
        pvess_probe(pvess_gfl_decouple_iq24      ${lib} 0 0)
        pvess_probe(pvess_gfl_decouple_sign_iq24 ${lib} 0 1)
        return()
    endif()
    pvess_probe(pvess_gfl_probe${suffix}      ${lib} 0 0)
    pvess_probe(pvess_gfl_probe_pi${suffix}   ${lib} 1 0)
    pvess_probe(pvess_gfl_probe_sign${suffix} ${lib} 0 1)
    pvess_probe(pvess_gfl_probe_both${suffix} ${lib} 1 1)
endfunction()

pvess_probe_backend("" "${PVESS_SUITE}/src")
pvess_probe_backend("_float" "${CMAKE_CURRENT_LIST_DIR}/float")
pvess_probe_backend("_iq24" "${PVESS_ROOT}/ctl/unit_test/config")
add_executable(pvess_inv_handover_iq24 control/test_inv_handover.c)
target_link_libraries(pvess_inv_handover_iq24 PRIVATE pvess_probe_components_iq24)
add_test(NAME pvess_inv_handover_iq24 COMMAND pvess_inv_handover_iq24)
