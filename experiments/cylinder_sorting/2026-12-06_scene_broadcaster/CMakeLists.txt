cmake_minimum_required(VERSION 3.22)
project(workstation_scene_trace LANGUAGES CXX)

find_package(gz-sim 10.5.0 EXACT REQUIRED)
find_package(gz-transport 15.1.0 EXACT REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
set(GZ_SCENE_SOURCE "" CACHE PATH "Directory with the two Gazebo Sim 10.5.0 source files")

set(patched_dir "${CMAKE_CURRENT_BINARY_DIR}/instrumented")
file(MAKE_DIRECTORY "${patched_dir}")

function(check_source filename expected)
  file(SHA256 "${GZ_SCENE_SOURCE}/${filename}" actual)
  if(NOT actual STREQUAL expected)
    message(FATAL_ERROR "${filename} does not match Gazebo Sim 10.5.0")
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${GZ_SCENE_SOURCE}/${filename}")
  file(READ "${GZ_SCENE_SOURCE}/${filename}" pristine)
  file(WRITE "${patched_dir}/${filename}" "${pristine}")
endfunction()

check_source(SceneBroadcaster.cc a6e60d94a4697229158b1d1b6e97a167f5ddf97b96ef422d7102b3a4c05689cf)
check_source(SceneBroadcaster.hh 4bf58ed09dc878fe6662cfbc218f6c6f5dd16fe3d126eb9f872d36a06b0f50a2)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS scene_broadcaster.patch)
find_program(PATCH_COMMAND patch REQUIRED)
execute_process(COMMAND "${PATCH_COMMAND}" --batch --forward -p1 -i
  "${CMAKE_CURRENT_SOURCE_DIR}/scene_broadcaster.patch"
  WORKING_DIRECTORY "${patched_dir}" COMMAND_ERROR_IS_FATAL ANY)

add_library(workstation_scene_trace SHARED "${patched_dir}/SceneBroadcaster.cc")
target_include_directories(workstation_scene_trace PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_features(workstation_scene_trace PRIVATE cxx_std_17)
target_link_libraries(workstation_scene_trace PRIVATE gz-sim::core gz-transport::core gz-plugin::register)
target_link_options(workstation_scene_trace PRIVATE -Wl,--no-undefined)

option(WORKSTATION_TRANSPORT_OWNER "Build the ARM64 user-space transport owner trace" OFF)
if(WORKSTATION_TRANSPORT_OWNER)
  set(transport "/opt/ros/lyrical/opt/gz_transport_vendor/lib/libgz-transport.so.15.1.0")
  execute_process(COMMAND readelf -n "${transport}" OUTPUT_VARIABLE transport_notes
    COMMAND_ERROR_IS_FATAL ANY)
  if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$" OR
     NOT transport_notes MATCHES "Build ID: cbf9503d84c3f4a21f69fb1592bab6129cc9e56f")
    message(FATAL_ERROR "Transport lock-owner addresses require the verified ARM64 library")
  endif()
  add_library(workstation_transport_owner SHARED transport_owner.cc
    ../2026-12-06_workstation_memory_5gb/postupdate_profile.cc)
  target_compile_features(workstation_transport_owner PRIVATE cxx_std_17)
  target_compile_options(workstation_transport_owner PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(workstation_transport_owner PRIVATE
    gz-sim::core gz-transport::core ${CMAKE_DL_LIBS})
  target_link_options(workstation_transport_owner PRIVATE -Wl,--no-undefined)
endif()
