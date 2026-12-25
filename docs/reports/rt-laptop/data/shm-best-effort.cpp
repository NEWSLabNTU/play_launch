// One program, three roles: `send` (a timer), `busy` (burns and publishes without
// sleeping), `recv`. The first 8 bytes of a message are CLOCK_MONOTONIC at publish.
#include <sys/resource.h>
#include <algorithm>
#include <cstring>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
using Msg = std_msgs::msg::UInt8MultiArray;
static int64_t now() { timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000000000LL + t.tv_nsec; }
struct Stat {
  std::vector<double> us;
  Stat() { us.reserve(1 << 20); }
  void print(const char *what) {
    std::sort(us.begin(), us.end());
    auto q = [&](double p) { return us.empty() ? 0.0 : us[std::min(us.size() - 1, size_t(p * us.size()))]; };
    size_t late = us.end() - std::upper_bound(us.begin(), us.end(), 1000.0);
    printf("RESULT %s n=%zu p50=%.1f p99=%.1f p99.9=%.1f max=%.1f over_1ms=%zu\n", what, us.size(), q(.5), q(.99), q(.999), us.empty() ? 0.0 : us.back(), late);
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  std::string role = argv[1];
  auto node = std::make_shared<rclcpp::Node>(role);
  size_t bytes = node->declare_parameter("bytes", 1024);
  double hz = node->declare_parameter("hz", 100.0);
  int64_t from = now() + int64_t(1e9 * node->declare_parameter("warmup", 10.0));
  Stat a, b;
  auto rel = rclcpp::QoS(10).reliable(), eff = rclcpp::QoS(1).best_effort();
  rclcpp::Publisher<Msg>::SharedPtr pub;
  rclcpp::TimerBase::SharedPtr timer;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  Msg m; m.data.resize(std::max<size_t>(bytes, 8));
  auto send = [&] {
    int64_t t = now(); memcpy(m.data.data(), &t, 8);
    pub->publish(m);
    if (t > from) a.us.push_back((now() - t) / 1e3);
  };
  if (role == "recv") {
    auto take = [&](Stat &s) { return [&](const Msg &m) { int64_t t; memcpy(&t, m.data.data(), 8); if (t > from) s.us.push_back((now() - t) / 1e3); }; };
    subs.push_back(node->create_subscription<Msg>("rt", rel, take(a)));
    subs.push_back(node->create_subscription<Msg>("be", eff, take(b)));
    rclcpp::spin(node);
  } else if (role == "send") {
    pub = node->create_publisher<Msg>("rt", rel);
    timer = node->create_wall_timer(std::chrono::duration<double>(1.0 / hz), send);
    rclcpp::spin(node);
  } else {
    pub = node->create_publisher<Msg>("be", eff);
    rclcpp::sleep_for(std::chrono::seconds(3));
    while (rclcpp::ok()) { int64_t until = now() + 300000; while (now() < until) {} send(); }
  }
  rusage u; getrusage(RUSAGE_SELF, &u);
  if (role == "recv") { a.print("rt_latency"); b.print("be_latency"); } else a.print((role + "_publish").c_str());
  printf("RESULT %s_cpu_s %.2f\n", role.c_str(), u.ru_utime.tv_sec + u.ru_stime.tv_sec + (u.ru_utime.tv_usec + u.ru_stime.tv_usec) / 1e6);
  fflush(stdout);
  return 0;
}
