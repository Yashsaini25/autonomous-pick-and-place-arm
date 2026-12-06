// Independent guest heartbeat with no Gazebo, ROS, or socket dependencies.
#include <cerrno>
#include <cstdint>
#include <fstream>
#include <string>
#include <time.h>

uint64_t readClock(clockid_t clock)
{
  timespec stamp{};
  if (clock_gettime(clock,&stamp)!=0)
    return 0;
  return uint64_t(stamp.tv_sec)*1000000000+stamp.tv_nsec;
}

int main(int argc,char **argv)
{
  if (argc!=3)
    return 2;
  const auto seconds = std::stoi(argv[2]);
  if (seconds<1 || seconds>180)
    return 2;
  std::ofstream output(argv[1]);
  if (!output)
    return 3;
  output << "deadline_mono_ns mono_ns raw_ns boot_ns thread_cpu_ns\n";
  constexpr auto interval = 5000000ULL;
  const auto start = readClock(CLOCK_MONOTONIC);
  const auto end = start+seconds*1000000000ULL;
  for (auto deadline=start+interval;deadline<=end;)
  {
    timespec wake{static_cast<time_t>(deadline/1000000000ULL),
                  static_cast<long>(deadline%1000000000ULL)};
    int status;
    do
    {
      status=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&wake,nullptr);
    }
    while (status==EINTR);
    if (status!=0)
      return 4;
    const auto wall=readClock(CLOCK_MONOTONIC);
    output << deadline << ' ' << wall << ' ' << readClock(CLOCK_MONOTONIC_RAW)
           << ' ' << readClock(CLOCK_BOOTTIME) << ' ' << readClock(CLOCK_THREAD_CPUTIME_ID) << '\n';
    deadline += ((wall-deadline)/interval+1)*interval;
  }
  return output ? 0 : 5;
}
