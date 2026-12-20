cmake_minimum_required(VERSION 3.20)
project(pmsm_hil LANGUAGES CXX)
include(CTest)
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
get_filename_component(gmp_root "${CMAKE_CURRENT_SOURCE_DIR}/../../../../.." ABSOLUTE)

add_executable(pmsm_reference pmsm_hil_reference.cpp)
target_compile_features(pmsm_reference PRIVATE cxx_std_17)
target_include_directories(pmsm_reference PRIVATE "${gmp_root}")
if(MSVC)
    target_compile_options(pmsm_reference PRIVATE /utf-8)
endif()

if(BUILD_TESTING)
    add_test(NAME pmsm_matrix_reference
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/verify.py"
                "$<TARGET_FILE:pmsm_reference>")
endif()

option(GMP_HIL_MNA "Also build the generated PMSM.CIR solver and run the coupled C++ test" OFF)
if(GMP_HIL_MNA)
    find_path(EIGEN3_INCLUDE_DIR Eigen/Dense PATH_SUFFIXES eigen3 REQUIRED)
    set(mna_dir "${CMAKE_CURRENT_BINARY_DIR}/inverter")
    set(solver_dir "${gmp_root}/tools/cctl_studio/mna_solver")
    file(GLOB solver_sources CONFIGURE_DEPENDS "${solver_dir}/*.py")
    add_custom_command(
        OUTPUT "${mna_dir}/pmsmcircuit.hpp" "${mna_dir}/pmsmcircuit.archive"
        BYPRODUCTS "${mna_dir}/PMSM.json"
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/verify_mna.py" --generate "${mna_dir}"
        DEPENDS case.py mna_case.py verify_mna.py ${solver_sources}
            ../cctl/hw/PMSM.CIR ../cctl/sdpe_mgr/sdpe_requirement.json
            "${gmp_root}/ctl/hardware_preset/sdpe_src/power_switch/bsc040n10ns5.json"
        VERBATIM)
    add_executable(pmsm_mna_reference pmsm_hil_reference.cpp "${mna_dir}/pmsmcircuit.hpp")
    target_compile_features(pmsm_mna_reference PRIVATE cxx_std_17)
    target_compile_definitions(pmsm_mna_reference PRIVATE GMP_HIL_MNA)
    target_include_directories(pmsm_mna_reference PRIVATE "${gmp_root}" "${mna_dir}" "${EIGEN3_INCLUDE_DIR}")
    if(MSVC)
        target_compile_options(pmsm_mna_reference PRIVATE /utf-8 /bigobj)
    endif()
    if(BUILD_TESTING)
        add_test(NAME pmsm_mna_reference
            COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/verify_mna.py" --verify
                    "$<TARGET_FILE:pmsm_mna_reference>"
            WORKING_DIRECTORY "${mna_dir}")
    endif()
endif()
