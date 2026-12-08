#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>

#include <gz/msgs/clock.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

namespace
{
class SimClockBridge final : public rclcpp::Node
{
public:
  SimClockBridge()
  : Node("ax_sim_clock_bridge")
  {
    const auto rate = declare_parameter<double>("max_publish_hz", 50.0);
    if (!std::isfinite(rate) || rate < 25.0 || rate > 250.0) {
      throw std::invalid_argument("max_publish_hz must be in [25, 250]");
    }
    period_ = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / rate));
    publisher_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(10));
    if (!transport_.Subscribe("/clock", &SimClockBridge::receive, this)) {
      throw std::runtime_error("Cannot subscribe to the Gazebo clock");
    }
  }

  ~SimClockBridge() override
  {
    transport_.Unsubscribe("/clock");
  }

private:
  using Clock = std::chrono::steady_clock;

  void receive(const gz::msgs::Clock & source)
  {
    if (!source.has_sim()) {
      return;
    }
    const auto seconds = source.sim().sec();
    const auto nanoseconds = source.sim().nsec();
    if (seconds < 0 || seconds > std::numeric_limits<std::int32_t>::max() ||
      nanoseconds < 0 || nanoseconds >= 1'000'000'000)
    {
      return;
    }
    const auto stamp = static_cast<std::int64_t>(seconds) * 1'000'000'000 + nanoseconds;
    const auto wall = Clock::now();
    std::lock_guard<std::mutex> guard(mutex_);
    const bool reset = last_observed_ >= 0 && stamp < last_observed_;
    last_observed_ = stamp;
    // A reset must reach ROS even if it occurs inside the publish interval.
    if (!reset && last_published_ != Clock::time_point{} && wall - last_published_ < period_) {
      return;
    }
    rosgraph_msgs::msg::Clock message;
    message.clock.sec = static_cast<std::int32_t>(seconds);
    message.clock.nanosec = static_cast<std::uint32_t>(nanoseconds);
    publisher_->publish(message);
    last_published_ = wall;
  }

  std::mutex mutex_;
  Clock::duration period_;
  Clock::time_point last_published_{};
  std::int64_t last_observed_{-1};
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr publisher_;
  gz::transport::Node transport_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimClockBridge>());
  rclcpp::shutdown();
  return 0;
}
