cmake_minimum_required(VERSION 3.22)
project(workstation_pose_reader LANGUAGES CXX)
find_package(gz-transport REQUIRED)
add_executable(workstation_pose_reader main.cc)
target_compile_features(workstation_pose_reader PRIVATE cxx_std_17)
target_link_libraries(workstation_pose_reader PRIVATE gz-transport::core)
find_package(gz-sim REQUIRED)
add_library(workstation_pose_observer SHARED observer.cc)
target_compile_features(workstation_pose_observer PRIVATE cxx_std_17)
target_link_libraries(workstation_pose_observer PRIVATE gz-sim::core gz-transport::core)

find_package(rclcpp REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
add_executable(workstation_ros_timing ros_timing.cc)
target_compile_features(workstation_ros_timing PRIVATE cxx_std_17)
target_link_libraries(workstation_ros_timing PRIVATE rclcpp::rclcpp
    control_msgs::control_msgs__rosidl_typesupport_cpp
    rosgraph_msgs::rosgraph_msgs__rosidl_typesupport_cpp
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp)

add_library(workstation_progression SHARED progression.cc)
target_compile_features(workstation_progression PRIVATE cxx_std_17)
target_link_libraries(workstation_progression PRIVATE gz-sim::core)

add_library(workstation_wait_profile SHARED wait_profile.cc)
target_compile_features(workstation_wait_profile PRIVATE cxx_std_17)
target_link_libraries(workstation_wait_profile PRIVATE ${CMAKE_DL_LIBS})

add_executable(workstation_guest_clock guest_clock.cc)
target_compile_features(workstation_guest_clock PRIVATE cxx_std_17)
