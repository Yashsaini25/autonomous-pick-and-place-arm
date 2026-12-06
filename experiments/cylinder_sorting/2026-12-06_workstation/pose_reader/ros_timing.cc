// Independent native reader for controller state and clock timing.
#include <chrono>
#include <fstream>
#include <string>
#include <time.h>

#include <rclcpp/rclcpp.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

int64_t nanos(clockid_t clock)
{
  timespec stamp{};
  if (clock_gettime(clock,&stamp) != 0)
    return 0;
  return stamp.tv_sec*1000000000LL+stamp.tv_nsec;
}

int main(int argc, char **argv)
{
  if (argc != 3)
    return 2;
  const auto seconds = std::stoi(argv[2]);
  if (seconds < 1 || seconds > 180)
    return 2;
  std::ofstream output(argv[1]);
  if (!output)
    return 3;
  output << "stream sim_ns callback_mono_ns callback_realtime_ns dds_source_ns dds_receive_ns publication_sequence\n";
  rclcpp::init(1,argv);
  rclcpp::NodeOptions options;
  options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
  auto node = std::make_shared<rclcpp::Node>("workstation_native_ros_timing",options);
  const auto qos = rclcpp::QoS(8).best_effort();
  auto capture = [&](const char *source,const builtin_interfaces::msg::Time &stamp,
                     const rclcpp::MessageInfo &info)
  {
    const auto mono = nanos(CLOCK_MONOTONIC);
    const auto realtime = nanos(CLOCK_REALTIME);
    const auto &metadata = info.get_rmw_message_info();
    output << source << ' ' << stamp.sec*1000000000LL+stamp.nanosec << ' '
           << mono << ' ' << realtime << ' ' << metadata.source_timestamp << ' '
           << metadata.received_timestamp << ' ' << metadata.publication_sequence_number << '\n';
  };
  using State = control_msgs::msg::JointTrajectoryControllerState;
  using Clock = rosgraph_msgs::msg::Clock;
  using Joints = sensor_msgs::msg::JointState;
  auto arm = node->create_subscription<State>("/arm_controller/controller_state",qos,
      [&](State::ConstSharedPtr msg,const rclcpp::MessageInfo &info)
      { capture("arm",msg->header.stamp,info); });
  auto gripper = node->create_subscription<State>("/gripper_controller/controller_state",qos,
      [&](State::ConstSharedPtr msg,const rclcpp::MessageInfo &info)
      { capture("gripper",msg->header.stamp,info); });
  auto clock = node->create_subscription<Clock>("/clock",qos,
      [&](Clock::ConstSharedPtr msg,const rclcpp::MessageInfo &info)
      { capture("clock",msg->clock,info); });
  auto joints = node->create_subscription<Joints>("/joint_states",qos,
      [&](Joints::ConstSharedPtr msg,const rclcpp::MessageInfo &info)
      { capture("joint_states",msg->header.stamp,info); });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto end = std::chrono::steady_clock::now()+std::chrono::seconds(seconds);
  while (rclcpp::ok() && std::chrono::steady_clock::now()<end)
    executor.spin_once(std::chrono::milliseconds(5));
  rclcpp::shutdown();
  return output ? 0 : 4;
}
