// Build-ID-gated, observation-only interposition for the managed Gazebo server.
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <controller_manager/controller_manager.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <joint_trajectory_controller/joint_trajectory_controller.hpp>
#include <rcl/publisher.h>
#include <rcl/subscription.h>
#include <rcl/time.h>
#include <rosgraph_msgs/msg/clock.hpp>

namespace
{
using Manager = controller_manager::ControllerManager;
using Controller = joint_trajectory_controller::JointTrajectoryController;
using Time = rclcpp::Time;
using Duration = rclcpp::Duration;
using Return = controller_interface::return_type;

enum Kind : uint64_t { configuration = 1, read_cycle, manager_update, clock_now,
                       clock_applied, clock_take, controller_update, arm_publish, clock_qos };
struct Row
{
  uint64_t sequence, wall, tid, kind, cycle;
  int64_t a, b, c, d, e;
};
static_assert(sizeof(Row) == 80);

uint64_t now()
{
  timespec time{};
  clock_gettime(CLOCK_MONOTONIC, &time);
  return uint64_t(time.tv_sec) * 1000000000 + time.tv_nsec;
}

int socket_fd()
{
  static const int fd = [] {
    const auto *path = std::getenv("WORKSTATION_CONTROLLER_CLOCK_SOCKET");
    sockaddr_un peer{};
    peer.sun_family = AF_UNIX;
    if (!path || !*path || std::strlen(path) >= sizeof(peer.sun_path))
      return -1;
    std::strcpy(peer.sun_path, path);
    const int handle = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (handle >= 0 && connect(handle, reinterpret_cast<sockaddr *>(&peer), sizeof(peer)) == 0)
      return handle;
    if (handle >= 0)
      close(handle);
    return -1;
  }();
  return fd;
}

std::atomic<uint64_t> next_sequence{0};
std::atomic<uint64_t> next_cycle{0};
std::atomic<rcl_clock_t *> manager_clock{nullptr};
thread_local uint64_t cycle = 0;
constexpr uint64_t row_limit = 1500000;

void emit(Kind kind, int64_t a, int64_t b = 0, int64_t c = 0, int64_t d = 0, int64_t e = 0)
{
  if (socket_fd() < 0 || next_sequence.load(std::memory_order_relaxed) >= row_limit)
    return;
  const int saved_errno = errno;
  struct Buffer
  {
    Row rows[16];
    size_t used = 0;
  };
  static thread_local Buffer buffer{};
  static thread_local const uint64_t tid = gettid();
  const auto sequence = next_sequence.fetch_add(1, std::memory_order_relaxed);
  if (sequence < row_limit)
  {
    buffer.rows[buffer.used++] = {sequence, now(), tid, kind, cycle, a, b, c, d, e};
    if (buffer.used == 16)
    {
      send(socket_fd(), buffer.rows, sizeof(buffer.rows), MSG_DONTWAIT | MSG_NOSIGNAL);
      buffer.used = 0;
    }
  }
  errno = saved_errno;
}

template<typename Function>
Function resolve(const char *name, const char *library = nullptr)
{
  void *method = dlsym(RTLD_NEXT, name);
  if (!method && library)
  {
    auto *handle = dlopen(library, RTLD_LAZY | RTLD_NOLOAD);
    if (handle)
    {
      method = dlsym(handle, name);
      dlclose(handle);
    }
  }
  if (!method)
    std::abort();
  return reinterpret_cast<Function>(method);
}

constexpr char cm_read[] = "_ZN18controller_manager17ControllerManager4readERKN6rclcpp4TimeERKNS1_8DurationE";
constexpr char cm_update[] = "_ZN18controller_manager17ControllerManager6updateERKN6rclcpp4TimeERKNS1_8DurationE";
constexpr char jtc_update[] = "_ZN27joint_trajectory_controller25JointTrajectoryController6updateERKN6rclcpp4TimeERKNS1_8DurationE";
constexpr char cm_library[] = "/opt/ros/lyrical/lib/libcontroller_manager.so";
constexpr char jtc_library[] = "/opt/ros/lyrical/lib/libjoint_trajectory_controller.so";

struct Take
{
  int64_t stamp = -1;
  int64_t mono = 0;
  int64_t source = 0;
  int64_t received = 0;
  int64_t sequence = 0;
  const rcl_subscription_t *subscription = nullptr;
};
thread_local Take last_take;
thread_local bool logged_qos = false;

template<typename Stamp>
int64_t stamp_ns(const Stamp & stamp)
{
  return int64_t(stamp.sec) * 1000000000 + stamp.nanosec;
}

uint64_t fingerprint(const std::vector<double> & values)
{
  uint64_t value = 14695981039346656037ULL;
  for (auto element : values)
  {
    uint64_t bits = 0;
    std::memcpy(&bits, &element, sizeof(bits));
    value = (value ^ bits) * 1099511628211ULL;
  }
  return value;
}
}

extern "C" void manager_read(Manager *, const Time &, const Duration &) asm(
    "_ZN18controller_manager17ControllerManager4readERKN6rclcpp4TimeERKNS1_8DurationE");
extern "C" void manager_read(Manager * manager, const Time & time, const Duration & period)
{
  static const auto real = resolve<decltype(&manager_read)>(cm_read, cm_library);
  if (socket_fd() >= 0)
  {
    cycle = next_cycle.fetch_add(1, std::memory_order_relaxed) + 1;
    if (!manager_clock.load(std::memory_order_relaxed))
    {
      auto clock = manager->get_clock();
      manager_clock.store(clock->get_clock_handle(), std::memory_order_release);
      emit(configuration, manager->get_parameter("use_sim_time").as_bool(),
           clock->get_clock_type(), clock->ros_time_is_active(),
           manager->get_node_options().use_clock_thread());
    }
  }
  real(manager, time, period);
  if (cycle)
    emit(read_cycle, time.nanoseconds(), period.nanoseconds());
}

extern "C" Return manager_tick(Manager *, const Time &, const Duration &) asm(
    "_ZN18controller_manager17ControllerManager6updateERKN6rclcpp4TimeERKNS1_8DurationE");
extern "C" Return manager_tick(Manager *manager, const Time & time, const Duration & period)
{
  static const auto real = resolve<decltype(&manager_tick)>(cm_update, cm_library);
  if (cycle)
    emit(manager_update, time.nanoseconds(), period.nanoseconds());
  const auto result = real(manager, time, period);
  cycle = 0;
  return result;
}

extern "C" Return controller_tick(Controller *, const Time &, const Duration &) asm(
    "_ZN27joint_trajectory_controller25JointTrajectoryController6updateERKN6rclcpp4TimeERKNS1_8DurationE");
extern "C" Return controller_tick(Controller *controller, const Time & time, const Duration & period)
{
  static const auto real = resolve<decltype(&controller_tick)>(jtc_update, jtc_library);
  if (socket_fd() >= 0 && std::strcmp(controller->get_node()->get_name(), "arm_controller") == 0)
    emit(controller_update, time.nanoseconds(), period.nanoseconds());
  return real(controller, time, period);
}

extern "C" rcl_ret_t rcl_clock_get_now(rcl_clock_t *clock, rcl_time_point_value_t *value)
{
  static const auto real = resolve<decltype(&rcl_clock_get_now)>("rcl_clock_get_now");
  const auto result = real(clock, value);
  if (result == RCL_RET_OK && cycle && clock == manager_clock.load(std::memory_order_acquire))
    emit(clock_now, *value);
  return result;
}

extern "C" rcl_ret_t rcl_take(const rcl_subscription_t *subscription, void *message,
                              rmw_message_info_t *info, rmw_subscription_allocation_t *allocation)
{
  static const auto real = resolve<decltype(&rcl_take)>("rcl_take");
  const auto result = real(subscription, message, info, allocation);
  if (result != RCL_RET_OK || !info || !manager_clock.load(std::memory_order_relaxed))
    return result;
  const auto *topic = rcl_subscription_get_topic_name(subscription);
  if (topic && std::strcmp(topic, "/clock") == 0)
  {
    const auto stamp = stamp_ns(static_cast<const rosgraph_msgs::msg::Clock *>(message)->clock);
    last_take = {stamp, static_cast<int64_t>(now()), info->source_timestamp,
                 info->received_timestamp, static_cast<int64_t>(info->publication_sequence_number),
                 subscription};
  }
  return result;
}

extern "C" rcl_ret_t rcl_set_ros_time_override(rcl_clock_t *clock, rcl_time_point_value_t value)
{
  static const auto real = resolve<decltype(&rcl_set_ros_time_override)>("rcl_set_ros_time_override");
  const auto result = real(clock, value);
  if (result == RCL_RET_OK && clock == manager_clock.load(std::memory_order_acquire))
  {
    // A take and matching clock application on the same thread identify the
    // manager's actual subscription, rather than an external /clock reader.
    if (last_take.subscription && last_take.stamp == value)
    {
      emit(clock_take, value, last_take.mono, last_take.source, last_take.received, last_take.sequence);
      if (!logged_qos)
      {
        const auto *qos = rcl_subscription_get_actual_qos(last_take.subscription);
        if (qos)
          emit(clock_qos, qos->depth, qos->reliability, qos->durability, qos->history);
        logged_qos = true;
      }
      last_take = {};
    }
    emit(clock_applied, value);
  }
  return result;
}

extern "C" rcl_ret_t rcl_publish(const rcl_publisher_t *publisher, const void *message,
                                 rmw_publisher_allocation_t *allocation)
{
  static const auto real = resolve<decltype(&rcl_publish)>("rcl_publish");
  if (manager_clock.load(std::memory_order_relaxed))
  {
    const auto *topic = rcl_publisher_get_topic_name(publisher);
    if (topic && std::strcmp(topic, "/arm_controller/controller_state") == 0)
    {
      const auto &state = *static_cast<const control_msgs::msg::JointTrajectoryControllerState *>(message);
      emit(arm_publish, stamp_ns(state.header.stamp), fingerprint(state.feedback.positions),
           fingerprint(state.feedback.velocities), state.feedback.positions.size());
    }
  }
  return real(publisher, message, allocation);
}
