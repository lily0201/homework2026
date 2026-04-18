#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "auto_aim_hw2026/auto_aim_node.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<auto_aim_hw2026::AutoAimNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
