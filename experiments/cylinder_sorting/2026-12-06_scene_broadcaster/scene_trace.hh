#pragma once

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include <utility>

#ifndef WORKSTATION_TRACE_NAMESPACE
#define WORKSTATION_TRACE_NAMESPACE scene_trace
#define WORKSTATION_TRACE_SOCKET "WORKSTATION_SCENE_TRACE_SOCKET"
#endif

namespace workstation::WORKSTATION_TRACE_NAMESPACE
{
inline thread_local uint64_t iteration = 0;

class Iteration
{
  public: explicit Iteration(uint64_t current) : previous(iteration)
  {
    iteration = current;
  }

  public: ~Iteration() { iteration = previous; }
  private: uint64_t previous;
};

inline int trace_socket()
{
  static const int fd = [] {
    const char *path = std::getenv(WORKSTATION_TRACE_SOCKET);
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (!path || !*path || std::strlen(path) >= sizeof(address.sun_path))
      return -1;

    std::strcpy(address.sun_path, path);
    int result = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (result >= 0 && connect(result, reinterpret_cast<sockaddr *>(&address),
                                sizeof(address)) == 0)
      return result;
    if (result >= 0)
      close(result);
    std::fprintf(stderr, "Scene trace collector unavailable at %s\n", path);
    return -1;
  }();
  return fd;
}

inline uint64_t ns(clockid_t clock)
{
  timespec time{};
  clock_gettime(clock, &time);
  return uint64_t(time.tv_sec) * 1000000000 + time.tv_nsec;
}

class Span
{
  public: explicit Span(const char *operation, const void *address = nullptr,
                         uint64_t threshold = 5000000)
      : operation(operation), address(address), threshold(threshold)
  {
    if (trace_socket() >= 0)
    {
      start = ns(CLOCK_MONOTONIC);
      cpu_start = ns(CLOCK_THREAD_CPUTIME_ID);
    }
  }

  public: ~Span()
  {
    if (!start)
      return;
    const auto stop = ns(CLOCK_MONOTONIC);
    if (stop - start < threshold)
      return;

    // Budget includes failed sends. The sequence lets the receiver detect loss.
    static std::atomic<unsigned int> sequence{0};
    if (sequence.load(std::memory_order_relaxed) >= 4096)
      return;
    const auto row = sequence.fetch_add(1, std::memory_order_relaxed);
    if (row >= 4096)
      return;

    const int saved_errno = errno;
    const auto cpu = ns(CLOCK_THREAD_CPUTIME_ID) - cpu_start;
    static thread_local const int tid = gettid();
    char packet[256];
    const int length = std::snprintf(packet, sizeof(packet),
        "scene %u %d %d %llu %llu %llu %llu %p %s\n", row, getpid(), tid,
        static_cast<unsigned long long>(iteration),
        static_cast<unsigned long long>(start),
        static_cast<unsigned long long>(stop),
        static_cast<unsigned long long>(cpu), const_cast<void *>(address),
        operation);
    if (length > 0 && size_t(length) < sizeof(packet))
      send(trace_socket(), packet, length, MSG_DONTWAIT | MSG_NOSIGNAL);
    errno = saved_errno;
  }

  Span(const Span &) = delete;
  Span &operator=(const Span &) = delete;

  private: const char *operation;
  private: const void *address;
  private: uint64_t threshold;
  private: uint64_t start = 0;
  private: uint64_t cpu_start = 0;
};

template<typename Operation>
decltype(auto) WithSpan(const char *name, Operation &&operation)
{
  Span span(name);
  return std::forward<Operation>(operation)();
}

inline std::unique_lock<std::mutex> Acquire(std::mutex &mutex, const char *name)
{
  Span span(name, &mutex);
  return std::unique_lock<std::mutex>(mutex);
}
}
