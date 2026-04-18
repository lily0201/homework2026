#include <rclcpp/rclcpp.hpp>
#include "serial_driver/serial_node.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<serial_driver::SerialNode>());
  rclcpp::shutdown();
  return 0;
}
