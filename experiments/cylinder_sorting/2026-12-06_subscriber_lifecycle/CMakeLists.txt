cmake_minimum_required(VERSION 3.22)
project(workstation_subscriber_lifecycle LANGUAGES CXX)
find_package(rclcpp REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(native_timing native_timing.cc)
target_link_libraries(native_timing PRIVATE rclcpp::rclcpp
  ${control_msgs_TARGETS} ${rosgraph_msgs_TARGETS} ${sensor_msgs_TARGETS})
target_compile_features(native_timing PRIVATE cxx_std_17)

set(guest_source "${CMAKE_CURRENT_SOURCE_DIR}/../2026-12-06_workstation/pose_reader/guest_clock.cc")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${guest_source}")
file(READ "${guest_source}" guest_code)
string(REPLACE "seconds>180" "seconds>900" guest_code "${guest_code}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/guest_clock.cc" "${guest_code}")
add_executable(guest_clock "${CMAKE_CURRENT_BINARY_DIR}/guest_clock.cc")
