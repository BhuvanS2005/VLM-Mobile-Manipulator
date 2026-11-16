// Forward /clock_gz (1 kHz from Gazebo) to /clock, keeping one message per `period_s` of SIM time.
// Must run with use_sim_time=false (it is the clock source).
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

class ClockThrottle : public rclcpp::Node {
public:
  ClockThrottle() : Node("clock_throttle") {
    period_ns_ = static_cast<int64_t>(declare_parameter("period_s", 0.01) * 1e9);
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock_gz", rclcpp::ClockQoS(), [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
        const int64_t t = rclcpp::Time(m->clock).nanoseconds();
        if (t < last_ns_ || t - last_ns_ >= period_ns_) {   // t < last: sim reset
          last_ns_ = t;
          pub_->publish(*m);
        }
      });
  }

private:
  int64_t period_ns_{10000000};
  int64_t last_ns_{-1000000000000};
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockThrottle>());
  rclcpp::shutdown();
  return 0;
}
