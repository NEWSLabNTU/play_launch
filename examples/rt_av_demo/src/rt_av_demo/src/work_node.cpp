// A node of `just mapper`: `work_ms` of CPU time per job, released by a timer
// (`rate_hz` > 0) or by a message, and the response time of every job.
//
// A timer's job is timed from its place on the timer's grid, not from when the
// callback began: rclcpp calls a late timer once and skips the periods it
// missed, so timing from the callback would hide the lateness under test. A
// message's job is timed from `origin`, set as the first node of the chain
// publishes, on the monotonic clock all processes of a host share.
//
// Times are kept in memory reserved before the first job and written when the
// node ends, since a write during the run can wait for the disk.
#include <cstdio>
#include <vector>

#include "common.hpp"

class WorkNode : public rclcpp::Node
{
public:
  WorkNode()
  : Node("work_node")
  {
    work_ms_ = this->declare_parameter<double>("work_ms", 1.0);
    const auto rate_hz = this->declare_parameter<double>("rate_hz", 0.0);
    const auto in = this->declare_parameter<std::string>("in", "in");
    const auto out = this->declare_parameter<std::string>("out", "out");
    file_ = this->declare_parameter<std::string>("file", "");
    const auto jobs = this->declare_parameter<int64_t>("jobs", 200000);
    jobs_.assign(static_cast<size_t>(jobs), Job{});

    pub_ = this->create_publisher<rt_av_demo::msg::Stamped>(out, 10);
    if (rate_hz > 0.0) {
      period_ns_ = static_cast<int64_t>(1.0e9 / rate_hz);
      timer_ = this->create_wall_timer(
        std::chrono::nanoseconds(period_ns_), [this]() {on_timer();});
    } else {
      sub_ = this->create_subscription<rt_av_demo::msg::Stamped>(
        in, 10, [this](const rt_av_demo::msg::Stamped::SharedPtr m) {
          rt_av_demo::burn_ms(work_ms_);
          const int64_t origin = rclcpp::Time(m->header.stamp).nanoseconds();
          pub_->publish(rt_av_demo::make_msg(m->header.stamp, m->seq, "work"));
          record(origin, 0);
        });
    }
  }

  void write() const
  {
    if (file_.empty()) {return;}
    std::FILE * f = std::fopen(file_.c_str(), "w");
    if (!f) {return;}
    for (size_t i = 0; i < used_; ++i) {
      std::fprintf(
        f, "%ld %ld %ld\n", static_cast<long>(jobs_[i].release),
        static_cast<long>(jobs_[i].response), static_cast<long>(jobs_[i].skipped));
    }
    std::fprintf(f, "end %zu\n", dropped_);
    std::fclose(f);
  }

private:
  struct Job {int64_t release{0}, response{0}, skipped{0};};

  static int64_t now_ns()
  {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000L + t.tv_nsec;
  }

  void on_timer()
  {
    // The next release minus a period is the latest place on the grid that has
    // passed; the job that runs now is the one after the last that ran.
    // Both are read again when this thread was stopped between them: the time left
    // would be shorter than the clock says, and the release that much too early.
    int64_t now, left;
    do {
      now = now_ns();
      left = timer_->time_until_trigger().count();
    } while (now_ns() - now > 20000);
    const int64_t latest = now + left - period_ns_;
    const int64_t skipped = last_ ? (latest - last_ + period_ns_ / 2) / period_ns_ - 1 : 0;
    const int64_t release = latest - (skipped > 0 ? skipped : 0) * period_ns_;
    last_ = latest;
    rt_av_demo::burn_ms(work_ms_);
    pub_->publish(rt_av_demo::make_msg(rclcpp::Time(now_ns()), seq_++, "work"));
    record(release, skipped > 0 ? skipped : 0);
  }

  void record(int64_t release, int64_t skipped)
  {
    if (used_ == jobs_.size()) {++dropped_; return;}
    jobs_[used_++] = Job{release, now_ns() - release, skipped};
  }

  double work_ms_ {0.0};
  int64_t period_ns_ {0}, last_ {0};
  uint32_t seq_ {0};
  std::string file_;
  std::vector<Job> jobs_;
  size_t used_ {0}, dropped_ {0};
  rclcpp::Publisher<rt_av_demo::msg::Stamped>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<rt_av_demo::msg::Stamped>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<WorkNode>();
  rclcpp::spin(node);
  node->write();
  rclcpp::shutdown();
  return 0;
}
