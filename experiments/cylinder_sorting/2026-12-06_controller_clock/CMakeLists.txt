cmake_minimum_required(VERSION 3.22)
project(workstation_controller_clock LANGUAGES CXX)
find_package(controller_manager REQUIRED)
find_package(joint_trajectory_controller REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(gz-sim 10.5.0 EXACT REQUIRED)

add_library(controller_clock SHARED clock_trace.cc
  ../2026-12-06_workstation_memory_5gb/postupdate_profile.cc)
target_compile_features(controller_clock PRIVATE cxx_std_20)
target_compile_options(controller_clock PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(controller_clock PRIVATE controller_manager::controller_manager
  joint_trajectory_controller::joint_trajectory_controller
  ${rosgraph_msgs_TARGETS} gz-sim::core ${CMAKE_DL_LIBS})
target_link_options(controller_clock PRIVATE -Wl,--no-undefined)
