cmake_minimum_required(VERSION 3.22)
project(ksu_daq LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# One build per vehicle: its CAN definitions come from a ksu-can-<vehicle> package
# (nix/vehicle-can.nix), compiled in so the DBC and the schema can't disagree at runtime.
set(KSU_CAN_DIR "" CACHE PATH "Path to a ksu-can-<vehicle> package")
if(NOT KSU_CAN_DIR)
  message(FATAL_ERROR "Set KSU_CAN_DIR to a ksu-can-<vehicle> package (nix build .#ksu-can-<vehicle>)")
endif()

find_package(Protobuf CONFIG REQUIRED)
find_package(foxglove-sdk CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
foxglove_sdk_add_cpp_library(foxglove_cpp TYPE STATIC)

add_compile_options(-Wall -Wextra)

# An OBJECT library, so the generated descriptors are linked in even where no code names
# a message type: the logger finds them by name in the generated pool.
add_library(ksu_can OBJECT ${KSU_CAN_DIR}/src/ksu_can.pb.cc ${KSU_CAN_DIR}/src/can_frames.c
  ${KSU_CAN_DIR}/src/ksu_can_decode.cpp)
target_include_directories(ksu_can SYSTEM PUBLIC ${KSU_CAN_DIR}/include)
target_link_libraries(ksu_can PUBLIC protobuf::libprotobuf)

add_library(ksu_daq_core STATIC ksu_daq_core/src/args.cpp ksu_daq_core/src/signals.cpp)
target_include_directories(ksu_daq_core PUBLIC ksu_daq_core/include)

add_library(ksu_daq_comms STATIC ksu_daq_comms/src/socket_can.cpp ksu_daq_comms/src/chrony_sock.cpp)
target_include_directories(ksu_daq_comms PUBLIC ksu_daq_comms/include)
target_link_libraries(ksu_daq_comms PUBLIC spdlog::spdlog)

add_library(ksu_daq_logging STATIC ksu_daq_logging/src/logger.cpp ksu_daq_logging/src/recorder.cpp)
target_include_directories(ksu_daq_logging PUBLIC ksu_daq_logging/include)
target_link_libraries(ksu_daq_logging PUBLIC foxglove_cpp protobuf::libprotobuf spdlog::spdlog)

add_library(ksu_daq_control STATIC ksu_daq_control/src/pi_command.cpp)
target_include_directories(ksu_daq_control PUBLIC ksu_daq_control/include)
target_link_libraries(ksu_daq_control PRIVATE ksu_can)

set(KSU_VEHICLE "unknown" CACHE STRING "Vehicle this build is for (ksu-ms-dbc vehicles.json)")
set(KSU_DAQ_REV "unknown" CACHE STRING "ksu_daq revision, recorded in each MCAP file")
set(KSU_DBC_REV "unknown" CACHE STRING "ksu-ms-dbc revision, recorded in each MCAP file")

add_executable(ksu_daq ksu_daq_app/main.cpp)
target_link_libraries(ksu_daq PRIVATE ksu_daq_core ksu_daq_comms ksu_daq_logging ksu_can)
target_compile_definitions(ksu_daq PRIVATE KSU_VEHICLE="${KSU_VEHICLE}" KSU_DAQ_REV="${KSU_DAQ_REV}"
  KSU_DBC_REV="${KSU_DBC_REV}")
install(TARGETS ksu_daq)

add_executable(ksu_daq_control_app ksu_daq_control_app/main.cpp)
set_target_properties(ksu_daq_control_app PROPERTIES OUTPUT_NAME ksu_daq_control)
target_link_libraries(ksu_daq_control_app PRIVATE ksu_daq_core ksu_daq_comms ksu_daq_control)
install(TARGETS ksu_daq_control_app)

add_executable(ksu_daq_bms_sim ksu_daq_bms_sim_app/main.cpp)
target_link_libraries(ksu_daq_bms_sim PRIVATE ksu_daq_core ksu_daq_comms ksu_daq_models ksu_can)
target_compile_definitions(ksu_daq_bms_sim PRIVATE KSU_VEHICLE="${KSU_VEHICLE}"
  KSU_DAQ_PARAMS_DIR="${CMAKE_INSTALL_PREFIX}/share/vehicle_params")
install(TARGETS ksu_daq_bms_sim)

include(CTest)

add_subdirectory(ksu_daq_models)

# The virtual car: kmslap's double-track model as it exports it (CasADi-generated C), built
# as kmslap builds it, without contracting a*b+c into FMAs, so it matches kmslap bit for bit
find_package(nlohmann_json CONFIG REQUIRED)
add_library(ksu_daq_plant_model STATIC plant/car_step_dti.c plant/car_step_amk.c)
target_include_directories(ksu_daq_plant_model PUBLIC plant)
# -O2 as kmslap compiles its reference (after the build type's flags, so it wins)
target_compile_options(ksu_daq_plant_model PRIVATE -O2 -ffp-contract=off -fno-fast-math -w)

add_library(ksu_daq_sim STATIC ksu_daq_sim/src/plant_model.cpp ksu_daq_sim/src/track.cpp ksu_daq_sim/src/gamepad.cpp
  ksu_daq_sim/src/plan_follower.cpp)
target_include_directories(ksu_daq_sim PUBLIC ksu_daq_sim/include)
target_link_libraries(ksu_daq_sim PUBLIC ksu_daq_plant_model ksu_daq_models PRIVATE nlohmann_json::nlohmann_json)

add_executable(ksu_daq_plant ksu_daq_plant_app/main.cpp)
target_link_libraries(ksu_daq_plant PRIVATE ksu_daq_core ksu_daq_comms ksu_daq_models ksu_daq_sim ksu_can foxglove_cpp
  nlohmann_json::nlohmann_json spdlog::spdlog)
target_compile_definitions(ksu_daq_plant PRIVATE KSU_VEHICLE="${KSU_VEHICLE}" KSU_DAQ_SHARE_DIR="${CMAKE_INSTALL_PREFIX}/share")
install(TARGETS ksu_daq_plant)

if(BUILD_TESTING)
  find_package(GTest CONFIG REQUIRED)
  include(GoogleTest)

  add_executable(foxglove_smoke tests/foxglove_smoke.cpp)
  target_link_libraries(foxglove_smoke PRIVATE ksu_can foxglove_cpp)
  add_test(NAME foxglove_smoke COMMAND foxglove_smoke ${CMAKE_CURRENT_BINARY_DIR}/smoke.mcap)

  add_executable(decode_test tests/decode_test.cpp)
  target_link_libraries(decode_test PRIVATE ksu_can GTest::gtest)
  add_test(NAME decode_test COMMAND decode_test ${KSU_CAN_DIR}/share/decode_vectors.txt)

  add_executable(pi_command_test tests/pi_command_test.cpp)
  target_link_libraries(pi_command_test PRIVATE ksu_daq_control GTest::gtest_main)
  gtest_discover_tests(pi_command_test)

  add_executable(plant_test tests/plant_test.cpp)
  target_link_libraries(plant_test PRIVATE ksu_daq_sim GTest::gtest_main)
  target_compile_definitions(plant_test PRIVATE KSU_DAQ_DATA="${CMAKE_CURRENT_SOURCE_DIR}")
  gtest_discover_tests(plant_test)

  add_executable(socket_can_test tests/socket_can_test.cpp)
  target_link_libraries(socket_can_test PRIVATE ksu_daq_comms GTest::gtest_main)
  gtest_discover_tests(socket_can_test)
endif()
