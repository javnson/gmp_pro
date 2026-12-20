get_filename_component(PVESS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
# The native SIL and CCTL hosts share the same simulation settings.
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
set(sdpe "${CMAKE_CURRENT_SOURCE_DIR}/../sdpe_general")
set(settings "${CMAKE_CURRENT_BINARY_DIR}/sdpe_mgr")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${sdpe}/generate.py" "${sdpe}/sdpe_requirement.json"
  "${CMAKE_CURRENT_SOURCE_DIR}/../project/cctl/sdpe_mgr/sdpe_requirement.json"
  "${PVESS_ROOT}/tools/SDPE_v2/sdpe.py" "${PVESS_ROOT}/tools/SDPE_v2/sdpe_settings.json")
execute_process(COMMAND "${Python3_EXECUTABLE}" -B "${sdpe}/generate.py" cctl "${settings}"
  COMMAND_ERROR_IS_FATAL ANY)

if(MSVC)
  string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
endif()

function(pvess_controller target unit)
  add_library(${target} STATIC ${unit}.cpp)
  target_compile_features(${target} PUBLIC cxx_std_17)
  target_compile_definitions(${target} PUBLIC GMP_CTL_PORTABLE)
  target_include_directories(${target} PUBLIC "${settings}" "${CMAKE_CURRENT_SOURCE_DIR}" "${PVESS_ROOT}")
  if(MSVC)
    target_compile_options(${target} PRIVATE /EHs-c- /utf-8 /bigobj)
  else()
    target_compile_options(${target} PRIVATE -fno-exceptions)
  endif()
endfunction()

foreach(unit IN ITEMS pv ess)
  pvess_controller(pvess_${unit} ${unit})
  pvess_controller(pvess_${unit}_f32 ${unit})
  target_compile_definitions(pvess_${unit}_f32 PUBLIC PVESS_CENTERED_F32=1)
endforeach()
