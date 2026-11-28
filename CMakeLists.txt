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
foxglove_sdk_add_cpp_library(foxglove_cpp TYPE STATIC)

# An OBJECT library, so the generated descriptors are linked in even where no code names
# a message type: the logger finds them by name in the generated pool.
add_library(ksu_can OBJECT ${KSU_CAN_DIR}/src/ksu_can.pb.cc ${KSU_CAN_DIR}/src/can_frames.c)
target_include_directories(ksu_can PUBLIC ${KSU_CAN_DIR}/include)
target_link_libraries(ksu_can PUBLIC protobuf::libprotobuf)

include(CTest)
if(BUILD_TESTING)
  add_executable(foxglove_smoke tests/foxglove_smoke.cpp)
  target_link_libraries(foxglove_smoke PRIVATE ksu_can foxglove_cpp)
  add_test(NAME foxglove_smoke COMMAND foxglove_smoke ${CMAKE_CURRENT_BINARY_DIR}/smoke.mcap)
endif()
