// /safety/obstacle_detector — middle hop. criticality: safety.
//
// Bounded work on every scan. Forwards the ORIGINAL stamp so latency
// accumulates across the chain rather than resetting at each hop.
//
// `burn_jitter_ms` (default 0) makes this node a JITTER oracle the way
// `burn_ms` already makes it a cost oracle: successive invocations alternate
// between `burn_ms - j` and `burn_ms + j`, so the true spread of the path's
// latency is 2j by construction. With a fixed burn the spread is ~0 and no
// measurement of it can tell a correct jitter rule from a vacuous one.
#include <cstdio>

#include "common.hpp"

class ObstacleDetector : public rclcpp::Node
{
public:
  ObstacleDetector()
  : Node("obstacle_detector")
  {
    burn_ms_ = this->declare_parameter<double>("burn_ms", 8.0);
    burn_jitter_ms_ = this->declare_parameter<double>("burn_jitter_ms", 0.0);
    // Phase 71: the detector. `watchdog_ms` is the contract's
    // `lease_duration` on this subscription, applied by the node itself
    // (mechanism: application). On expiry the `declare_lost` reaction
    // publishes an "unknown obstacles" message once, so the brake reacts.
    watchdog_ms_ = this->declare_parameter<double>("watchdog_ms", 0.0);
    // `just fault-detector`: after `silent_after` seconds this node stops
    // publishing anything, its watchdog's "lost" included, as a detector
    // that died would. 0 never.
    const double silent_after = this->declare_parameter<double>("silent_after", 0.0);
    if (silent_after > 0.0) {
      silence_at_ = this->now() + rclcpp::Duration::from_seconds(silent_after);
      silences_ = true;
    }
    if (watchdog_ms_ > 0.0) {
      watchdog_ = this->create_wall_timer(
        std::chrono::milliseconds(5),
        [this]() {
          if (!seen_scan_ || lost_ || silent()) {return;}
          const double since_ms = (this->now() - last_scan_).nanoseconds() / 1.0e6;
          if (since_ms >= watchdog_ms_) {
            lost_ = true;
            std::printf("SCAN_LOST after_ms=%.1f\n", since_ms);
            std::fflush(stdout);
            pub_->publish(rt_av_demo::make_msg(this->now(), 0, "lost"));
          }
        });
    }

    pub_ = this->create_publisher<rt_av_demo::msg::Stamped>("obstacles", 10);
    // Phase 74: opt in to the contract's QoS (see lidar_driver.cpp). The
    // lease then makes DDS the detector; the watchdog below stays as the
    // application-level reaction that publishes "lost".
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.qos_overriding_options = rclcpp::QosOverridingOptions({
      rclcpp::QosPolicyKind::Deadline,
      rclcpp::QosPolicyKind::Liveliness,
      rclcpp::QosPolicyKind::LivelinessLeaseDuration,
    });
    // rclcpp takes DDS QoS events only when a callback is registered for
    // them; without this the lease expiry never surfaces as an event and the
    // observer falls back to judging silence on its own clock.
    sub_opts.event_callbacks.liveliness_callback =
      [](rclcpp::QOSLivelinessChangedInfo & info) {
        std::printf("LIVELINESS alive=%d not_alive=%d\n", info.alive_count, info.not_alive_count);
        std::fflush(stdout);
      };
    sub_ = this->create_subscription<rt_av_demo::msg::Stamped>(
      "scan", 10,
      [this](const rt_av_demo::msg::Stamped::SharedPtr in) {
        last_scan_ = this->now();
        seen_scan_ = true;
        if (silent()) {
          if (!said_silent_) {
            said_silent_ = true;
            std::printf("DETECTOR_SILENT\n");
            std::fflush(stdout);
          }
          return;
        }
        // Deterministic alternation, not random: the oracle's answer has to
        // be exact, and a random draw would make it a distribution.
        const double sign = (seq_++ % 2 == 0) ? -1.0 : 1.0;
        rt_av_demo::burn_ms(burn_ms_ + sign * burn_jitter_ms_);
        pub_->publish(rt_av_demo::make_msg(in->header.stamp, in->seq, "obstacles"));
      },
      sub_opts);
  }

private:
  bool silent() {return silences_ && this->now() >= silence_at_;}

  bool silences_ {false}, said_silent_ {false};
  rclcpp::Time silence_at_ {0, 0, RCL_ROS_TIME};
  double burn_ms_;
  double burn_jitter_ms_;
  double watchdog_ms_;
  uint64_t seq_{0};
  rclcpp::Time last_scan_ {0, 0, RCL_ROS_TIME};
  bool seen_scan_ {false}, lost_ {false};
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Publisher<rt_av_demo::msg::Stamped>::SharedPtr pub_;
  rclcpp::Subscription<rt_av_demo::msg::Stamped>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetector>());
  rclcpp::shutdown();
  return 0;
}
