if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
  cmake_minimum_required(VERSION 3.20)
  project(pvess_plant_checks LANGUAGES CXX)
  include(CTest)
endif()

add_executable(pvess_plant_test test_plant.cpp)
target_compile_features(pvess_plant_test PRIVATE cxx_std_17)
if(BUILD_TESTING)
  add_test(NAME pvess_plant COMMAND pvess_plant_test)
endif()

