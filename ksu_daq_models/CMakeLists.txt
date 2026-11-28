# Vehicle models and estimators, independent of any vehicle's CAN build: the controller links
# them, and kmslap (python-data-analysis) can call the same code through the Python module.
# Built as part of ksu_daq, or alone for the Python module (nix/ksu-daq-models-py.nix).
cmake_minimum_required(VERSION 3.22)
project(ksu_daq_models LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(tomlplusplus CONFIG REQUIRED)

add_library(ksu_daq_models STATIC src/vehicle_params.cpp src/wheel_loads.cpp src/pack.cpp)
target_include_directories(ksu_daq_models PUBLIC include)
target_link_libraries(ksu_daq_models PRIVATE tomlplusplus::tomlplusplus)
target_compile_options(ksu_daq_models PRIVATE -Wall -Wextra)
# Linked into the Python module, a shared library
set_target_properties(ksu_daq_models PROPERTIES POSITION_INDEPENDENT_CODE ON)

option(KSU_DAQ_MODELS_PYTHON "Build the Python module" OFF)
if(KSU_DAQ_MODELS_PYTHON)
  find_package(Python 3 COMPONENTS Interpreter Development.Module REQUIRED)
  find_package(nanobind CONFIG REQUIRED)
  nanobind_add_module(ksu_daq_models_py python/module.cpp)
  set_target_properties(ksu_daq_models_py PROPERTIES OUTPUT_NAME ksu_daq_models)
  target_link_libraries(ksu_daq_models_py PRIVATE ksu_daq_models)
  set(KSU_DAQ_MODELS_PYTHON_DIR "lib/python${Python_VERSION_MAJOR}.${Python_VERSION_MINOR}/site-packages"
    CACHE STRING "Where the Python module goes, under the install prefix")
  install(TARGETS ksu_daq_models_py LIBRARY DESTINATION ${KSU_DAQ_MODELS_PYTHON_DIR})
endif()

# Parity with kmslap: its exported parameters and vectors, at the top of ksu_daq
set(KSU_DAQ_MODELS_DATA "${CMAKE_CURRENT_SOURCE_DIR}/.." CACHE PATH
  "Directory with vehicle_params/ and tests/vectors/ (exported by kmslap)")
if(BUILD_TESTING)
  find_package(GTest CONFIG REQUIRED)
  include(GoogleTest)
  add_executable(models_test tests/models_test.cpp)
  target_link_libraries(models_test PRIVATE ksu_daq_models GTest::gtest_main)
  target_compile_definitions(models_test PRIVATE KSU_DAQ_MODELS_DATA="${KSU_DAQ_MODELS_DATA}")
  gtest_discover_tests(models_test)
endif()
