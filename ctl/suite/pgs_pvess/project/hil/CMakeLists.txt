cmake_minimum_required(VERSION 3.20)
project(pvess_hil LANGUAGES CXX)
include(CTest)
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
get_filename_component(gmp_root "${CMAKE_CURRENT_SOURCE_DIR}/../../../../.." ABSOLUTE)

add_executable(pvess_reference pvess_hil_reference.cpp)
target_compile_features(pvess_reference PRIVATE cxx_std_17)
target_include_directories(pvess_reference PRIVATE "${gmp_root}")
if(MSVC)
    target_compile_options(pvess_reference PRIVATE /utf-8)
endif()

# Use the same out-of-tree SDPE generation as the suite's CCTL project.
add_subdirectory(../../src controllers EXCLUDE_FROM_ALL)
target_compile_definitions(pvess_reference PRIVATE GMP_CTL_PORTABLE)
target_include_directories(pvess_reference PRIVATE "../../src" "${CMAKE_CURRENT_BINARY_DIR}/controllers/sdpe_mgr")

if(BUILD_TESTING)
    add_test(NAME pvess_matrix_reference
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/verify.py"
                "$<TARGET_FILE:pvess_reference>")
endif()
