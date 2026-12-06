// Read-only phase markers. Emit batches of timestamps without blocking Gazebo.
#include <array>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

namespace
{
using namespace gz::sim;

uint64_t Nanoseconds(clockid_t clock)
{
  timespec stamp{};
  if (clock_gettime(clock, &stamp) != 0)
    return 0;
  return static_cast<uint64_t>(stamp.tv_sec)*1000000000ULL + stamp.tv_nsec;
}

struct Sample
{
  uint64_t iteration;
  uint64_t simNs;
  uint64_t preNs;
  uint64_t physicsBeginNs;
  uint64_t physicsEndNs;
  uint64_t physicsBeginCpuNs;
  uint64_t physicsEndCpuNs;
  uint64_t postNs;
};

static_assert(sizeof(Sample)==8*sizeof(uint64_t));

// Gazebo runs PreUpdate/Update serially and joins the PostUpdate phase
// before the following iteration reads or modifies this state.
Sample step{};
}

class WorkstationStepStart final :
  public System, public ISystemConfigurePriority, public ISystemPreUpdate
{
 public:
  System::PriorityType ConfigurePriority() override
  {
    return std::numeric_limits<System::PriorityType>::min();
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &) override
  {
    if (!info.paused)
    {
      step = {};
      step.iteration = info.iterations;
      step.simNs = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
      step.preNs = Nanoseconds(CLOCK_MONOTONIC);
    }
  }
};

class WorkstationPhysicsStart final :
  public System, public ISystemConfigurePriority, public ISystemUpdate
{
 public:
  System::PriorityType ConfigurePriority() override
  {
    return std::numeric_limits<System::PriorityType>::min();
  }

  void Update(const UpdateInfo &info, EntityComponentManager &) override
  {
    if (!info.paused)
    {
      step.physicsBeginNs = Nanoseconds(CLOCK_MONOTONIC);
      step.physicsBeginCpuNs = Nanoseconds(CLOCK_THREAD_CPUTIME_ID);
    }
  }
};

class WorkstationStepFinish final :
  public System, public ISystemConfigure, public ISystemConfigurePriority,
  public ISystemUpdate, public ISystemPostUpdate
{
 public:
  ~WorkstationStepFinish() override
  {
    if (socketFd>=0)
      close(socketFd);
  }

  System::PriorityType ConfigurePriority() override
  {
    return std::numeric_limits<System::PriorityType>::max();
  }

  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &config,
                 EntityComponentManager &, EventManager &) override
  {
    const auto path = config->Get<std::string>("socket");
    if (path.empty() || path.size()>=sizeof(destination.sun_path))
      return;
    destination.sun_family = AF_UNIX;
    std::memcpy(destination.sun_path,path.c_str(),path.size()+1);
    socketFd = socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
  }

  void Update(const UpdateInfo &info, EntityComponentManager &) override
  {
    if (!info.paused)
    {
      step.physicsEndCpuNs = Nanoseconds(CLOCK_THREAD_CPUTIME_ID);
      step.physicsEndNs = Nanoseconds(CLOCK_MONOTONIC);
    }
  }

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &) override
  {
    if (info.paused || socketFd<0)
      return;
    step.postNs = Nanoseconds(CLOCK_MONOTONIC);
    batch[used++] = step;
    if (used==batch.size())
    {
      sendto(socketFd,batch.data(),sizeof(batch),MSG_DONTWAIT,
             reinterpret_cast<const sockaddr *>(&destination),sizeof(destination));
      used = 0;
    }
  }

 private:
  int socketFd{-1};
  sockaddr_un destination{};
  std::array<Sample,10> batch{};
  size_t used{};
};

GZ_ADD_PLUGIN(WorkstationStepStart,gz::sim::System,
              gz::sim::ISystemConfigurePriority,gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN(WorkstationPhysicsStart,gz::sim::System,
              gz::sim::ISystemConfigurePriority,gz::sim::ISystemUpdate)
GZ_ADD_PLUGIN(WorkstationStepFinish,gz::sim::System,gz::sim::ISystemConfigure,
              gz::sim::ISystemConfigurePriority,gz::sim::ISystemUpdate,gz::sim::ISystemPostUpdate)
