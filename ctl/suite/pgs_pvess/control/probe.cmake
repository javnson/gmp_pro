# Compile each positive-sequence convention with isolated target definitions.
# This probes upstream code, without changing either SIL controller library.
set(INV_SRC "${PVESS_ROOT}/ctl/component/digital_power/inv/src")
set(CTL_SRC "${PVESS_ROOT}/ctl/component/intrinsic")
add_library(pvess_probe_components STATIC
    "${INV_SRC}/ctl_dp_pll_srf.c"
    "${CTL_SRC}/continuous/src/ctl_continuous_pid.c"
    "${CTL_SRC}/discrete/src/ctl_discrete_filter.c"
    "${CTL_SRC}/discrete/src/ctl_discrete_lead_lag.c"
    "${CTL_SRC}/discrete/src/ctl_discrete_sg.c"
    "${CTL_SRC}/discrete/src/ctl_discrete_biquad_filter.c")
target_include_directories(pvess_probe_components PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${PVESS_ROOT}")
target_compile_definitions(pvess_probe_components PUBLIC GMP_CTL_PORTABLE)
if(NOT MSVC)
    target_link_libraries(pvess_probe_components PUBLIC m)
endif()

function(pvess_probe target parallel injection)
    add_executable(${target} test_gfl_contract.c "${INV_SRC}/ctl_dp_gfl_core.c")
    target_link_libraries(${target} PRIVATE pvess_probe_components)
    target_compile_definitions(${target} PRIVATE
        PROBE_EXPECT_PARALLEL=${parallel} PROBE_EXPECT_INJECTION=${injection})
    # Inactive options intentionally use the upstream default.
    if(parallel)
        target_compile_definitions(${target} PRIVATE GFL_CURRENT_PI_PARALLEL=1)
    endif()
    if(injection)
        target_compile_definitions(${target} PRIVATE GFL_DECOUPLE_INJECTION_POSITIVE=1)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

pvess_probe(pvess_gfl_probe 0 0)
# Allow carrying the suite into a checkout without the two optional upstream switches.
file(READ "${INV_SRC}/../gfl_core.h" GFL_CORE_HEADER)
if(GFL_CORE_HEADER MATCHES "GFL_CURRENT_PI_PARALLEL" AND GFL_CORE_HEADER MATCHES "GFL_DECOUPLE_INJECTION_POSITIVE")
    pvess_probe(pvess_gfl_probe_pi 1 0)
    pvess_probe(pvess_gfl_probe_sign 0 1)
    pvess_probe(pvess_gfl_probe_both 1 1)
else()
    message(STATUS "Upstream GFL convention switches absent. Testing default convention only.")
endif()
