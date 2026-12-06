// Observe model poses after physics. This system never writes an entity component.
#include <chrono>
#include <array>
#include <atomic>
#include <cstring>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>
#include <vector>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <gz/plugin/Register.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

class WorkstationPoseObserver final :
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
 public:
  ~WorkstationPoseObserver() override
  {
    topicNode.reset();
    if (socketFd >= 0)
      close(socketFd);
  }

  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &config,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    const auto path = config->Get<std::string>("socket");
    if (path.empty() || path.size() >= sizeof(destination.sun_path))
    {
      std::cerr << "Workstation pose observer socket path is invalid\n";
      return;
    }
    world = entity;
    if (config->HasElement("robot"))
    {
      robotName = config->Get<std::string>("robot");
      for (auto joint = config->FindElement("joint"); joint;
           joint = joint->GetNextElement("joint"))
        jointNames.push_back(joint->Get<std::string>());
    }
    destination.sun_family = AF_UNIX;
    std::memcpy(destination.sun_path, path.c_str(), path.size()+1);
    socketFd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (socketFd < 0)
      std::cerr << "Workstation pose observer socket could not open\n";
    else if (config->HasElement("topic_timing") && config->Get<bool>("topic_timing"))
      SubscribeForTiming();
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &) override
  {
    if (!robotName.empty() && !info.paused &&
        info.simTime-last >= std::chrono::milliseconds(10))
    {
      preUpdateNs = MonotonicNs();
      preUpdateThread = std::this_thread::get_id();
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override
  {
    using namespace std::chrono;
    if (socketFd < 0 || info.paused || info.simTime-last < milliseconds(10))
      return;
    last = info.simTime;
    const auto captureNs = MonotonicNs();
    if (captureNs < 0)
      return;
    std::ostringstream poses;
    poses << std::setprecision(17);
    int count = 0;
    auto robot = gz::sim::kNullEntity;
    ecm.Each<gz::sim::components::Model,gz::sim::components::Name,
             gz::sim::components::ParentEntity,gz::sim::components::Pose>(
      [&](const gz::sim::Entity &entity, const gz::sim::components::Model *,
          const gz::sim::components::Name *name, const gz::sim::components::ParentEntity *parent,
          const gz::sim::components::Pose *component)
      {
        if (parent->Data()!=world)
          return true;
        if (name->Data() == robotName)
          robot = entity;
        if (name->Data().rfind("sorting_",0)!=0 && name->Data().rfind("station_",0)!=0)
          return true;
        const auto &pose = component->Data();
        poses << ' ' << name->Data() << ' ' << entity
              << ' ' << pose.Pos().X() << ' ' << pose.Pos().Y() << ' ' << pose.Pos().Z()
              << ' ' << pose.Rot().X() << ' ' << pose.Rot().Y() << ' ' << pose.Rot().Z()
              << ' ' << pose.Rot().W();
        ++count;
        return true;
      });
    const auto body=poses.str();
    std::ostringstream row;
    row << (robotName.empty() ? "2 " : "3 ") << ++sequence << ' '
        << duration_cast<nanoseconds>(info.simTime).count() << ' ' << captureNs << ' '
        << count << ' ' << body.size();
    if (!robotName.empty())
    {
      if (sequence == 1)
        std::cout << "Workstation observer pre/post update thread: "
                  << (preUpdateThread == std::this_thread::get_id() ? "same" : "different")
                  << std::endl;
      std::ostringstream joints;
      joints << std::setprecision(17);
      size_t found = 0;
      if (robot != gz::sim::kNullEntity)
      {
        for (const auto &name : jointNames)
        {
          const auto id = ecm.EntityByComponents(gz::sim::components::Joint(),
              gz::sim::components::ParentEntity(robot),gz::sim::components::Name(name));
          const auto *position = ecm.Component<gz::sim::components::JointPosition>(id);
          if (position && position->Data().size() == 1 && std::isfinite(position->Data()[0]))
          {
            joints << ' ' << name << ' ' << id << ' ' << position->Data()[0];
            ++found;
          }
        }
      }
      row << ' ' << info.iterations << ' ' << preUpdateNs << ' ' << MonotonicNs()
          << ' ' << robot << ' ' << found << joints.str();
    }
    row << body;
    Send(row.str());
  }

 private:
  void Send(const std::string &packet) const
  {
    sendto(socketFd,packet.data(),packet.size(),MSG_DONTWAIT,
           reinterpret_cast<const sockaddr *>(&destination),sizeof(destination));
  }

  void SubscribeForTiming()
  {
    topicNode = std::make_unique<gz::transport::Node>();
    const std::array<std::string,2> topics = {
        "/world/empty/pose/info", "/world/empty/dynamic_pose/info"};
    for (size_t i=0; i<topics.size(); ++i)
    {
      std::function<void(const gz::msgs::Pose_V &)> callback = [this,i](const auto &message)
      {
        const auto received = MonotonicNs();
        const auto &stamp = message.header().stamp();
        std::ostringstream row;
        row << 4+i << ' ' << ++topicSequences[i] << ' '
            << stamp.sec()*1000000000LL+stamp.nsec() << ' ' << received << ' '
            << message.pose_size() << " 0";
        Send(row.str());
      };
      if (!topicNode->Subscribe(topics[i],callback))
        std::cerr << "Workstation pose timing subscription failed: " << topics[i] << '\n';
    }
  }

  static int64_t MonotonicNs()
  {
    timespec stamp{};
    if (clock_gettime(CLOCK_MONOTONIC, &stamp) != 0)
      return -1;
    return stamp.tv_sec*1000000000LL+stamp.tv_nsec;
  }

  int socketFd = -1;
  sockaddr_un destination{};
  gz::sim::Entity world = gz::sim::kNullEntity;
  std::chrono::steady_clock::duration last{};
  unsigned long sequence = 0;
  std::string robotName;
  std::vector<std::string> jointNames;
  int64_t preUpdateNs = 0;
  std::thread::id preUpdateThread;
  std::array<std::atomic<unsigned long>,2> topicSequences{};
  std::unique_ptr<gz::transport::Node> topicNode;
};

GZ_ADD_PLUGIN(WorkstationPoseObserver,gz::sim::System,
              WorkstationPoseObserver::ISystemConfigure,
              WorkstationPoseObserver::ISystemPreUpdate,
              WorkstationPoseObserver::ISystemPostUpdate)
