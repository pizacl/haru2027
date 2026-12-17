#include "robot_io.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(haru27_hardware::make_robot_io(rclcpp::NodeOptions{}));
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("robot_io"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
