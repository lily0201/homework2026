#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>

#include "serial_driver/serial_port.h"
#include "serial_driver/turret_protocol.h"

namespace serial_driver {

class SerialNode : public rclcpp::Node {
 public:
  SerialNode();

 private:
  void OnAngle(const std_msgs::msg::Float32::SharedPtr msg);
  void OnFire(const std_msgs::msg::Bool::SharedPtr msg);

  SerialPort serial_;

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr angle_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fire_sub_;
};

}  // namespace serial_driver
