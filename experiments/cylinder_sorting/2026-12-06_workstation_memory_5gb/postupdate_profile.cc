// Gazebo Sim 10.5.0 AArch64 diagnostic. See the build ID and call sites in README.md.
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <typeinfo>
#include <vector>

#include <cxxabi.h>
#include <dlfcn.h>
#include <gz/sim/System.hh>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#ifndef __aarch64__
#error This diagnostic requires the installed AArch64 Gazebo build.
#endif

namespace
{
using gz::sim::ISystemPostUpdate;
using gz::sim::EntityComponentManager;
using gz::sim::UpdateInfo;
using Systems = std::vector<ISystemPostUpdate *>;

constexpr auto managerSymbol = "_ZN2gz3sim3v1013SystemManager17SystemsPostUpdateEv";
constexpr auto updateSymbol = "_ZN2gz3sim3v1016SimulationRunner13UpdateSystemsEv";
constexpr auto waitSymbol = "_ZN2gz3sim3v107Barrier4WaitEv";
constexpr uintptr_t updateOffset = 0x13d4a0;
constexpr uintptr_t workerSetupReturn = 0x1410cc;
constexpr uintptr_t workerStartReturn = 0x13d194;
constexpr uintptr_t workerStopReturn = 0x13d1ec;
constexpr uintptr_t mainStartReturn = 0x13d61c;
constexpr uintptr_t mainStopReturn = 0x13d624;
constexpr uint64_t reportThresholdNs = 20000000;
constexpr size_t maxWorkers = 16;
constexpr size_t maxGenerations = 8;

sockaddr_un destination{};
int output = -1;
uintptr_t simBase = 0;
std::atomic<uint64_t> cycle{0};

uint64_t now(clockid_t clock = CLOCK_MONOTONIC)
{
  timespec value{};
  clock_gettime(clock, &value);
  return uint64_t(value.tv_sec) * 1000000000 + value.tv_nsec;
}

struct Timing
{
  uint64_t wake = 0;
  uint64_t begin = 0;
  uint64_t end = 0;
  uint64_t cpu = 0;
  uint64_t arrival = 0;
  uint64_t iteration = 0;
  uint64_t sequence = 0;
  int tid = 0;
};

struct Worker;
thread_local Timing local;
thread_local Worker *currentWorker = nullptr;

struct alignas(64) Worker : ISystemPostUpdate
{
  ISystemPostUpdate *target = nullptr;
  char name[128]{};
  Timing last;
  std::atomic<uint64_t> published{0};

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override
  {
    static thread_local const int tid = gettid();
    currentWorker = this;
    local.tid = tid;
    local.iteration = info.iterations;
    const auto cpu = now(CLOCK_THREAD_CPUTIME_ID);
    local.begin = now();
    target->PostUpdate(info, ecm);
    local.end = now();
    local.cpu = now(CLOCK_THREAD_CPUTIME_ID) - cpu;
  }
};

struct Generation
{
  std::array<Worker, maxWorkers> workers;
  Systems interfaces;
};

std::array<Generation, maxGenerations> generations;
size_t generationCount = 0;
Generation *active = nullptr;

void sendReport(uint64_t start, uint64_t end, uint64_t sequence,
                uint64_t startEntry, uint64_t startExit)
{
  if (!active)
    return;
  char packet[8192];
  int used = std::snprintf(packet, sizeof(packet),
      "%d %llu %llu %s cycle=%llu start_entry=%llu start_exit=%llu workers=%zu",
      getpid(), static_cast<unsigned long long>(start), static_cast<unsigned long long>(end),
      end - start >= reportThresholdNs ? "postupdate_stop" : "postupdate_coverage",
      static_cast<unsigned long long>(sequence), static_cast<unsigned long long>(startEntry),
      static_cast<unsigned long long>(startExit), active->interfaces.size());
  if (used < 0)
    return;
  for (size_t i = 0; i < active->interfaces.size(); ++i)
  {
    auto &worker = active->workers[i];
    if (worker.published.load(std::memory_order_acquire) != sequence)
      continue;
    const auto &row = worker.last;
    const int appended = std::snprintf(packet + used, sizeof(packet) - used,
        " %d,%llu,%llu,%llu,%llu,%llu,%llu,%s", row.tid,
        static_cast<unsigned long long>(row.iteration),
        static_cast<unsigned long long>(row.wake), static_cast<unsigned long long>(row.begin),
        static_cast<unsigned long long>(row.end), static_cast<unsigned long long>(row.cpu),
        static_cast<unsigned long long>(row.arrival), worker.name);
    if (appended < 0 || appended >= static_cast<int>(sizeof(packet)) - used)
      return;
    used += appended;
  }
  sendto(output, packet, used, MSG_DONTWAIT,
         reinterpret_cast<const sockaddr *>(&destination), sizeof(destination));
}

void enable()
{
  const char *path = std::getenv("WORKSTATION_WAIT_TRACE_SOCKET");
  if (!path || !*path || std::strlen(path) >= sizeof(destination.sun_path))
    return;
  void *update = dlsym(RTLD_NEXT, updateSymbol);
  Dl_info module{};
  if (!update || !dladdr(update, &module) ||
      reinterpret_cast<uintptr_t>(update) - reinterpret_cast<uintptr_t>(module.dli_fbase) != updateOffset)
    return;
  simBase = reinterpret_cast<uintptr_t>(module.dli_fbase);
  destination.sun_family = AF_UNIX;
  std::strcpy(destination.sun_path, path);
  output = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
}
}

extern "C" const Systems &profileSystems(void *manager) asm(
    "_ZN2gz3sim3v1013SystemManager17SystemsPostUpdateEv");
extern "C" const Systems &profileSystems(void *manager)
{
  using GetSystems = const Systems &(*)(void *);
  static const auto real = reinterpret_cast<GetSystems>(dlsym(RTLD_NEXT, managerSymbol));
  // Gazebo loads through a CLI wrapper, so resolve after libgz-sim is present.
  static const bool initialized = (enable(), true);
  (void)initialized;
  const auto &systems = real(manager);
  const auto caller = reinterpret_cast<uintptr_t>(__builtin_return_address(0)) - simBase;
  if (output < 0 || caller != workerSetupReturn || getpid() != gettid())
    return systems;
  // The runner joins the previous workers before it builds a new set.
  // Retain the vectors because each Gazebo worker captures its slot by reference.
  active = nullptr;
  if (systems.size() > maxWorkers || generationCount == maxGenerations)
    return systems;
  auto &generation = generations[generationCount++];
  for (auto *system : systems)
  {
    auto &worker = generation.workers[generation.interfaces.size()];
    worker.target = system;
    const char *type = typeid(*system).name();
    char *name = abi::__cxa_demangle(type, nullptr, nullptr, nullptr);
    std::snprintf(worker.name, sizeof(worker.name), "%s", name ? name : type);
    std::free(name);
    for (char &character : worker.name)
      if (character == ' ' || character == ',')
        character = '_';
    generation.interfaces.push_back(&worker);
  }
  active = &generation;
  return generation.interfaces;
}

extern "C" unsigned profileWait(void *barrier) asm("_ZN2gz3sim3v107Barrier4WaitEv");
extern "C" unsigned profileWait(void *barrier)
{
  using Wait = unsigned (*)(void *);
  static const auto real = reinterpret_cast<Wait>(dlsym(RTLD_NEXT, waitSymbol));
  if (output < 0)
    return real(barrier);
  const auto caller = reinterpret_cast<uintptr_t>(__builtin_return_address(0)) - simBase;
  // The main thread advances the sequence before releasing the start barrier.
  static thread_local uint64_t startEntry;
  static thread_local uint64_t startExit;
  if (caller == mainStartReturn)
  {
    cycle.fetch_add(1, std::memory_order_release);
    startEntry = now();
    const auto result = real(barrier);
    startExit = now();
    return result;
  }
  if (caller == workerStartReturn)
  {
    const auto result = real(barrier);
    local = Timing{};
    local.wake = now();
    local.sequence = cycle.load(std::memory_order_acquire);
    currentWorker = nullptr;
    return result;
  }
  if (caller == workerStopReturn && currentWorker)
  {
    local.arrival = now();
    currentWorker->last = local;
    currentWorker->published.store(local.sequence, std::memory_order_release);
    return real(barrier);
  }
  if (caller == mainStopReturn)
  {
    const auto start = now();
    const auto result = real(barrier);
    const auto end = now();
    const auto sequence = cycle.load(std::memory_order_relaxed);
    if (end - start >= reportThresholdNs || sequence % 1024 == 0)
      sendReport(start, end, sequence, startEntry, startExit);
    return result;
  }
  return real(barrier);
}
