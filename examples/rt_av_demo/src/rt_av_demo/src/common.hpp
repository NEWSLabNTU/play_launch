// Shared helpers for the mixed-criticality demo nodes.
//
// `burn_ms` spins on the CPU rather than sleeping, and that distinction is the
// whole experiment: a sleeping node yields, so the scheduler never has to
// choose between it and anything else. Only runnable work creates the
// contention that makes priority observable.
#pragma once

#include <time.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rt_av_demo/msg/stamped.hpp"

namespace rt_av_demo
{

/// RT_AV_DEMO_BURN=cpu, set by `just bound`: burn CPU time rather than wall time,
/// so that preemption adds to the response instead of hiding in the burn, and
/// print nothing per message, since a write can wait for the disk (measured:
/// 692 ms) and the analysis under test takes callbacks not to block.
inline bool for_bound()
{
  static const char * const mode = std::getenv("RT_AV_DEMO_BURN");
  return mode && std::strcmp(mode, "cpu") == 0;
}

/// Occupy a CPU for approximately `ms` milliseconds.
///
/// Deliberately a busy loop with a volatile accumulator so the optimiser
/// cannot elide it. Uses steady_clock, so it burns wall-clock time whether or
/// not this thread is actually scheduled — meaning a preempted node takes
/// LONGER than `ms` to finish, which is precisely the effect under test.
inline void burn_ms(double ms)
{
  if (ms <= 0.0) {return;}
  volatile double sink = 0.0;
  if (for_bound()) {
    const auto used = [] {
        timespec t;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
        return t.tv_sec * 1.0e3 + t.tv_nsec / 1.0e6;
      };
    const double end = used() + ms;
    while (used() < end) {
      for (int i = 0; i < 1000; ++i) {sink += i * 0.5;}
    }
    return;
  }
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::microseconds(static_cast<long>(ms * 1000.0));
  while (std::chrono::steady_clock::now() < deadline) {
    for (int i = 0; i < 1000; ++i) {sink += i * 0.5;}
  }
  (void)sink;
}

/// Stamp a message with the current ROS time.
///
/// Every hop copies the ORIGINAL stamp forward rather than re-stamping, so
/// the final consumer can measure true end-to-end chain latency and the trace
/// exporter can link all three hops into one flow.
inline msg::Stamped make_msg(const rclcpp::Time & stamp, uint32_t seq, const std::string & payload)
{
  msg::Stamped m;
  m.header.stamp = stamp;
  m.seq = seq;
  m.payload = payload;
  return m;
}

}  // namespace rt_av_demo
