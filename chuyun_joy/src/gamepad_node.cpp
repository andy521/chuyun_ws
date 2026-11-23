#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <linux/input.h>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

using namespace std::chrono_literals;

class GamepadNode : public rclcpp::Node {
 public:
  GamepadNode() : Node("gamepad") {
    device_ = declare_parameter<std::string>("device", "/dev/input/chuyun-gamepad");
    frame_id_ = declare_parameter<std::string>("frame_id", "gamepad");
    deadzone_ = std::clamp(declare_parameter<double>("deadzone", 0.05), 0.0, 0.5);
    publisher_ = create_publisher<sensor_msgs::msg::Joy>("joy", 10);
    neutral();
    timer_ = create_wall_timer(20ms, [this] { tick(); });
  }
  ~GamepadNode() override { if (fd_ >= 0) close(fd_); }

 private:
  static constexpr std::array<int, 8> axes_ = {ABS_X, ABS_Y, ABS_RX, ABS_RY, ABS_Z, ABS_RZ, ABS_HAT0X, ABS_HAT0Y};
  static constexpr std::array<int, 13> keys_ = {BTN_SOUTH, BTN_EAST, BTN_NORTH, BTN_WEST, BTN_TL, BTN_TR, BTN_SELECT, BTN_START, BTN_MODE, BTN_THUMBL, BTN_THUMBR, BTN_TL2, BTN_TR2};
  int fd_ = -1;
  bool dropped_ = false;
  std::string device_, frame_id_;
  double deadzone_;
  std::array<input_absinfo, 8> info_{};
  sensor_msgs::msg::Joy state_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::steady_clock::time_point next_open_{};

  void neutral() {
    state_.axes.assign(axes_.size(), 0.0f);
    state_.axes[4] = state_.axes[5] = 1.0f;
    state_.buttons.assign(keys_.size(), 0);
  }
  float normalize(int value, std::size_t index) const {
    const auto & a = info_[index];
    if (a.maximum <= a.minimum) return index == 4 || index == 5 ? 1.0f : 0.0f;
    double result = 1.0 - 2.0 * (double(value) - a.minimum) / (a.maximum - a.minimum);
    result = std::clamp(result, -1.0, 1.0);
    if (index != 4 && index != 5 && std::abs(result) < deadzone_) result = 0.0;
    return static_cast<float>(result);
  }
  void sync_state() {
    for (std::size_t i = 0; i < axes_.size(); ++i) {
      input_absinfo a{};
      if (ioctl(fd_, EVIOCGABS(axes_[i]), &a) == 0) {
        info_[i] = a;
        state_.axes[i] = normalize(a.value, i);
      }
    }
    constexpr std::size_t bits = sizeof(unsigned long) * 8;
    std::array<unsigned long, (KEY_MAX + bits) / bits> pressed{};
    if (ioctl(fd_, EVIOCGKEY(sizeof(pressed)), pressed.data()) >= 0) {
      for (std::size_t i = 0; i < keys_.size(); ++i)
        state_.buttons[i] = (pressed[keys_[i] / bits] >> (keys_[i] % bits)) & 1UL;
    }
  }
  void publish() {
    state_.header.stamp = now();
    state_.header.frame_id = frame_id_;
    publisher_->publish(state_);
  }
  void disconnect() {
    if (fd_ >= 0) close(fd_);
    fd_ = -1;
    dropped_ = false;
    neutral();
    publish();
    next_open_ = std::chrono::steady_clock::now() + 1s;
    RCLCPP_WARN(get_logger(), "Gamepad disconnected; published neutral state and waiting for reconnection");
  }
  void open_device() {
    if (std::chrono::steady_clock::now() < next_open_) return;
    next_open_ = std::chrono::steady_clock::now() + 1s;
    int fd = open(device_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Waiting for %s: %s", device_.c_str(), std::strerror(errno));
      return;
    }
    input_id id{};
    if (ioctl(fd, EVIOCGID, &id) < 0 || id.vendor != 0x045e || id.product != 0x028e) {
      RCLCPP_ERROR(get_logger(), "Device %s is not the expected 045e:028e gamepad", device_.c_str());
      close(fd);
      return;
    }
    fd_ = fd;
    neutral();
    sync_state();
    RCLCPP_INFO(get_logger(), "Connected to %s; publishing on %s", device_.c_str(), publisher_->get_topic_name());
  }
  void tick() {
    if (fd_ < 0) { open_device(); if (fd_ < 0) return; }
    input_event events[64];
    while (true) {
      ssize_t bytes = read(fd_, events, sizeof(events));
      if (bytes < 0 && errno == EINTR) continue;
      if (bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
      if (bytes <= 0 || bytes % sizeof(input_event) != 0) { disconnect(); return; }
      for (std::size_t i = 0; i < static_cast<std::size_t>(bytes) / sizeof(input_event); ++i) {
        const auto & e = events[i];
        if (e.type == EV_SYN && e.code == SYN_DROPPED) { dropped_ = true; continue; }
        if (dropped_) { if (e.type == EV_SYN && e.code == SYN_REPORT) { sync_state(); dropped_ = false; } continue; }
        if (e.type == EV_ABS) {
          for (std::size_t j = 0; j < axes_.size(); ++j) if (e.code == axes_[j]) state_.axes[j] = normalize(e.value, j);
        } else if (e.type == EV_KEY) {
          for (std::size_t j = 0; j < keys_.size(); ++j) if (e.code == keys_[j]) state_.buttons[j] = e.value != 0;
        }
      }
    }
    publish();
  }
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GamepadNode>());
  rclcpp::shutdown();
  return 0;
}
