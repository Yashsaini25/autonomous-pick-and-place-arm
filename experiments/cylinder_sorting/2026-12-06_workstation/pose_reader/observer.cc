// Observe model poses after physics. This system never writes an entity component.
#include <chrono>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>

class WorkstationPoseObserver final :
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPostUpdate
{
 public:
  ~WorkstationPoseObserver() override
  {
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
    destination.sun_family = AF_UNIX;
    std::memcpy(destination.sun_path, path.c_str(), path.size()+1);
    socketFd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (socketFd < 0)
      std::cerr << "Workstation pose observer socket could not open\n";
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override
  {
    using namespace std::chrono;
    if (socketFd < 0 || info.paused || info.simTime-last < milliseconds(10))
      return;
    last = info.simTime;
    timespec capture{};
    if (clock_gettime(CLOCK_MONOTONIC, &capture) != 0)
      return;
    std::ostringstream poses;
    poses << std::setprecision(17);
    int count = 0;
    ecm.Each<gz::sim::components::Model,gz::sim::components::Name,
             gz::sim::components::ParentEntity,gz::sim::components::Pose>(
      [&](const gz::sim::Entity &entity, const gz::sim::components::Model *,
          const gz::sim::components::Name *name, const gz::sim::components::ParentEntity *parent,
          const gz::sim::components::Pose *component)
      {
        if (parent->Data()!=world ||
            (name->Data().rfind("sorting_",0)!=0 && name->Data().rfind("station_",0)!=0))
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
    row << "2 " << ++sequence << ' ' << duration_cast<nanoseconds>(info.simTime).count()
        << ' ' << capture.tv_sec*1000000000LL+capture.tv_nsec << ' ' << count << ' '
        << body.size() << body;
    const auto packet=row.str();
    sendto(socketFd,packet.data(),packet.size(),MSG_DONTWAIT,
           reinterpret_cast<const sockaddr *>(&destination),sizeof(destination));
  }

 private:
  int socketFd = -1;
  sockaddr_un destination{};
  gz::sim::Entity world = gz::sim::kNullEntity;
  std::chrono::steady_clock::duration last{};
  unsigned long sequence = 0;
};

GZ_ADD_PLUGIN(WorkstationPoseObserver,gz::sim::System,
              WorkstationPoseObserver::ISystemConfigure,
              WorkstationPoseObserver::ISystemPostUpdate)
