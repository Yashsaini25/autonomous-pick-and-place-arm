// Optional user-space trace for the verified ARM64 Gazebo Transport build.
#define WORKSTATION_TRACE_NAMESPACE owner_trace
#define WORKSTATION_TRACE_SOCKET "WORKSTATION_OWNER_TRACE_SOCKET"
#include "scene_trace.hh"

#include <dlfcn.h>
#include <gz/transport/NodeShared.hh>

namespace
{
using Shared = gz::transport::NodeShared;
using Receive = void (*)(Shared *);
constexpr char receive_symbol[] = "_ZN2gz9transport3v1510NodeShared14RecvSrvRequestEv";
constexpr char transport_library[] =
    "/opt/ros/lyrical/opt/gz_transport_vendor/lib/libgz-transport.so.15.1.0";

std::atomic<uintptr_t> transport_base{0};
std::atomic<pthread_mutex_t *> shared_mutex{nullptr};
thread_local pthread_mutex_t *reply_mutex = nullptr;

template<typename Function>
Function Resolve(const char *name)
{
  auto function = reinterpret_cast<Function>(dlsym(RTLD_NEXT, name));
  if (!function)
    std::abort();
  return function;
}

Receive ResolveReceive()
{
  // Gazebo can load the transport library after the preload has initialized.
  // The startup wrapper checks the build ID before enabling this diagnostic.
  auto handle = dlopen(transport_library, RTLD_NOLOAD | RTLD_LAZY);
  auto function = handle ? reinterpret_cast<Receive>(dlsym(handle, receive_symbol)) : nullptr;
  if (!function)
    function = Resolve<Receive>(receive_symbol);

  Dl_info info{};
  if (dladdr(reinterpret_cast<void *>(function), &info))
    transport_base.store(reinterpret_cast<uintptr_t>(info.dli_fbase),
                         std::memory_order_relaxed);
  if (handle)
    dlclose(handle);
  return function;
}
}

extern "C" void ReceiveRequest(Shared *shared) asm(
    "_ZN2gz9transport3v1510NodeShared14RecvSrvRequestEv");
extern "C" void ReceiveRequest(Shared *shared)
{
  static const auto receive = ResolveReceive();
  auto *previous = reply_mutex;
  reply_mutex = shared->mutex.native_handle();
  shared_mutex.store(reply_mutex, std::memory_order_relaxed);
  receive(shared);
  reply_mutex = previous;
}

extern "C" int nanosleep(const timespec *request, timespec *remaining)
{
  using Sleep = int (*)(const timespec *, timespec *);
  static const auto sleep = Resolve<Sleep>("nanosleep");
  const auto caller = reinterpret_cast<uintptr_t>(
      __builtin_extract_return_addr(__builtin_return_address(0)));
  const auto base = transport_base.load(std::memory_order_relaxed);
  // This return address belongs to the sleep helper. The receive wrapper
  // distinguishes its service reply caller from the remote request caller.
  if (reply_mutex && base && caller == base + 0x470a0 &&
      request && request->tv_sec == 0 && request->tv_nsec == 100000000)
  {
    workstation::owner_trace::Span span("transport_reply_sleep", reply_mutex);
    return sleep(request, remaining);
  }
  return sleep(request, remaining);
}

extern "C" int pthread_mutex_lock(pthread_mutex_t *mutex) noexcept
{
  using Lock = int (*)(pthread_mutex_t *);
  static const auto lock = Resolve<Lock>("pthread_mutex_lock");
  if (mutex == shared_mutex.load(std::memory_order_relaxed))
  {
    const auto caller = reinterpret_cast<uintptr_t>(
        __builtin_extract_return_addr(__builtin_return_address(0)));
    const auto base = transport_base.load(std::memory_order_relaxed);
    if (base && caller == base + 0x1ca4c)
    {
      workstation::owner_trace::Span span("transport_connection_lock", mutex);
      return lock(mutex);
    }
  }
  return lock(mutex);
}
