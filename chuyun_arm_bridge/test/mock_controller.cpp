#include <rclcpp/rclcpp.hpp>
#include <leap_interfaces/srv/set_arm_pose.hpp>
#include <chrono>
#include <cstdlib>
#include <thread>

int main(int argc, char ** argv)
{
  const auto domain = std::getenv("ROS_DOMAIN_ID");
  if (!domain || std::string(domain) != "89") {
    return 2;
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("arm_bridge_test_controller");
  using Pose = leap_interfaces::srv::SetArmPose;
  auto service = node->create_service<Pose>(
    "/arm_bridge_test/set_arm_pose",
    [](Pose::Request::SharedPtr request, Pose::Response::SharedPtr response) {
      if (request->x == 7.0f) {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
      } else if (request->x == 8.0f) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2300));
      }
      response->success = request->x >= 0;
      response->x = request->x;
      response->y = request->y;
      response->z = request->z;
      response->pitch_deg = request->pitch_deg;
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
