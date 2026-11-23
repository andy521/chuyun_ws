#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
using namespace std::chrono_literals;

class JoyTeleop : public rclcpp::Node {
 public:
  JoyTeleop() : Node("joy_teleop") {
    publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    subscriber_ = create_subscription<sensor_msgs::msg::Joy>("joy", 10,
      [this](sensor_msgs::msg::Joy::ConstSharedPtr msg) { on_joy(*msg); });
    timer_ = create_wall_timer(50ms, [this] { on_timer(); });
    RCLCPP_INFO(get_logger(), "Hold LB to drive; release to stop. Limits: 0.25 m/s and 1.0 rad/s.");
  }
 private:
  static constexpr std::size_t kAxisSide = 0, kAxisForward = 1, kAxisYaw = 2, kEnable = 4;
  static constexpr double kMaxLinear = 0.25, kMaxAngular = 1.0;
  static constexpr auto kTimeout = 300ms;
  bool armed_ = false, enabled_ = false, got_joy_ = false;
  int pending_stops_ = 0;
  std::chrono::steady_clock::time_point last_joy_{};
  geometry_msgs::msg::Twist target_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr subscriber_;
  rclcpp::TimerBase::SharedPtr timer_;

  void stop() {
    target_ = geometry_msgs::msg::Twist{};
    if (enabled_) { publisher_->publish(target_); pending_stops_ = 2; }
    enabled_ = false;
  }
  void on_joy(const sensor_msgs::msg::Joy & joy) {
    if (joy.axes.size() <= kAxisYaw || joy.buttons.size() <= kEnable ||
        !std::isfinite(joy.axes[kAxisSide]) || !std::isfinite(joy.axes[kAxisForward]) ||
        !std::isfinite(joy.axes[kAxisYaw])) {
      stop(); armed_ = false; got_joy_ = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid gamepad data; stopped");
      return;
    }
    auto now = std::chrono::steady_clock::now();
    if (got_joy_ && now - last_joy_ > kTimeout) { stop(); armed_ = false; }
    last_joy_ = now; got_joy_ = true;
    if (!joy.buttons[kEnable]) { stop(); armed_ = true; return; }
    if (!armed_) return;
    double x = std::clamp(static_cast<double>(joy.axes[kAxisForward]), -1.0, 1.0);
    double y = std::clamp(static_cast<double>(joy.axes[kAxisSide]), -1.0, 1.0);
    double magnitude = std::hypot(x, y);
    if (magnitude > 1.0) { x /= magnitude; y /= magnitude; }
    target_ = geometry_msgs::msg::Twist{};
    target_.linear.x = x * kMaxLinear;
    target_.linear.y = y * kMaxLinear;
    target_.angular.z = std::clamp(static_cast<double>(joy.axes[kAxisYaw]), -1.0, 1.0) * kMaxAngular;
    enabled_ = true;
    pending_stops_ = 0;
  }
  void on_timer() {
    if (got_joy_ && std::chrono::steady_clock::now() - last_joy_ > kTimeout) {
      stop(); armed_ = false; got_joy_ = false;
      RCLCPP_WARN(get_logger(), "Gamepad messages timed out; stopped and awaiting LB release");
    }
    if (enabled_) publisher_->publish(target_);
    else if (pending_stops_ > 0) { publisher_->publish(geometry_msgs::msg::Twist{}); --pending_stops_; }
  }
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyTeleop>());
  rclcpp::shutdown();
  return 0;
}
