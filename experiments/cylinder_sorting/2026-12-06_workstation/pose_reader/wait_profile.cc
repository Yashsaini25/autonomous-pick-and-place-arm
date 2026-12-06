// Optional userspace wait attribution. Load in the diagnostic Gazebo server only.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <execinfo.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace
{
sockaddr_un destination{};
int output = -1;
thread_local bool collecting = false;

int64_t now()
{
  timespec stamp{};
  clock_gettime(CLOCK_MONOTONIC,&stamp);
  return stamp.tv_sec*1000000000LL+stamp.tv_nsec;
}

void report(const char *name, int64_t start)
{
  if (!start)
    return;
  const auto end = now();
  if (end-start<20000000)
    return;
  collecting = true;
  void *frames[16];
  const int count = backtrace(frames,16);
  char packet[4096];
  int used = std::snprintf(packet,sizeof(packet),"%d %lld %lld %s",getpid(),
                            static_cast<long long>(start),static_cast<long long>(end),name);
  for (int i=2; i<count && used>0 && used<static_cast<int>(sizeof(packet))-250; ++i)
  {
    Dl_info module{};
    if (!dladdr(frames[i],&module))
      continue;
    const char *base = std::strrchr(module.dli_fname,'/');
    const auto offset = reinterpret_cast<std::uintptr_t>(frames[i])-
                        reinterpret_cast<std::uintptr_t>(module.dli_fbase);
    used += std::snprintf(packet+used,sizeof(packet)-used," %.80s+%llx:%.120s",
                          base ? base+1 : module.dli_fname,static_cast<unsigned long long>(offset),
                          module.dli_sname ? module.dli_sname : "?");
  }
  if (used>0 && used<static_cast<int>(sizeof(packet)))
    sendto(output,packet,used,MSG_DONTWAIT,
           reinterpret_cast<const sockaddr *>(&destination),sizeof(destination));
  collecting = false;
}

int64_t begin()
{
  if (output<0 || collecting)
    return 0;
  static thread_local const bool leader = getpid()==gettid();
  return leader ? now() : 0;
}

__attribute__((constructor)) void setup()
{
  const char *path = std::getenv("WORKSTATION_WAIT_TRACE_SOCKET");
  if (!path || !*path || std::strlen(path)>=sizeof(destination.sun_path))
    return;
  destination.sun_family = AF_UNIX;
  std::strcpy(destination.sun_path,path);
  output = socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
}
}

extern "C" int pthread_cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex)
{
  static const auto real = reinterpret_cast<decltype(&pthread_cond_wait)>(
      dlsym(RTLD_NEXT,"pthread_cond_wait"));
  const auto start = begin();
  const auto result = real(cond,mutex);
  report("pthread_cond_wait",start);
  return result;
}

extern "C" int pthread_cond_timedwait(pthread_cond_t *cond, pthread_mutex_t *mutex,
                                      const timespec *deadline)
{
  static const auto real = reinterpret_cast<decltype(&pthread_cond_timedwait)>(
      dlsym(RTLD_NEXT,"pthread_cond_timedwait"));
  const auto start = begin();
  const auto result = real(cond,mutex,deadline);
  report("pthread_cond_timedwait",start);
  return result;
}

extern "C" int pthread_cond_clockwait(pthread_cond_t *cond, pthread_mutex_t *mutex,
                                      clockid_t clock, const timespec *deadline)
{
  static const auto real = reinterpret_cast<decltype(&pthread_cond_clockwait)>(
      dlsym(RTLD_NEXT,"pthread_cond_clockwait"));
  const auto start = begin();
  const auto result = real(cond,mutex,clock,deadline);
  report("pthread_cond_clockwait",start);
  return result;
}
