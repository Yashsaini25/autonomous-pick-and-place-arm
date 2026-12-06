// Read-only Gazebo subscriber. Send selected model poses to the monitor.
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <limits.h>
#include <sstream>
#include <string>
#include <time.h>
#include <unordered_set>
#include <unistd.h>

#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

int main(int argc, char **argv)
{
  if (argc < 2 || fcntl(STDOUT_FILENO, F_SETFL, O_NONBLOCK) < 0)
    return 2;
  const std::unordered_set<std::string> selected(argv + 1, argv + argc);
  unsigned long sequence[2] = {0, 0};
  gz::transport::Node node;
  const std::string topics[] = {
    "/world/empty/pose/info", "/world/empty/dynamic_pose/info"};
  for (int stream = 0; stream < 2; ++stream)
  {
    std::function<void(const gz::msgs::Pose_V &)> observe =
      [&, stream](const gz::msgs::Pose_V &message)
    {
      timespec received{};
      if (clock_gettime(CLOCK_MONOTONIC, &received) != 0)
        std::_Exit(3);
      const auto &stamp = message.header().stamp();
      std::ostringstream row;
      row << std::setprecision(17) << stream << ' ' << ++sequence[stream] << ' '
          << stamp.sec() * 1e9 + stamp.nsec() << ' '
          << received.tv_sec * 1e9 + received.tv_nsec << ' '
          << message.pose_size() << ' ' << message.ByteSizeLong();
      for (const auto &pose : message.pose())
      {
        if (!selected.count(pose.name()))
          continue;
        const auto &p = pose.position();
        const auto &q = pose.orientation();
        row << ' ' << pose.name() << ' ' << pose.id()
            << ' ' << p.x() << ' ' << p.y() << ' ' << p.z()
            << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w();
      }
      row << '\n';
      const auto packet = row.str();
      if (packet.size() > PIPE_BUF)
        std::_Exit(4);
      const auto written = write(STDOUT_FILENO, packet.data(), packet.size());
      // A lost record is detected by the consumer's sequence check.
      if (written < 0 && errno == EAGAIN)
        return;
      if (written != static_cast<ssize_t>(packet.size()))
        std::_Exit(5);
    };
    if (!node.Subscribe(topics[stream], observe))
      return 6;
  }
  std::cin.get();  // EOF when the owning runner closes.
}
