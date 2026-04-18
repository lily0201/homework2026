#include "serial_driver/serial_node.h"

namespace serial_driver {

SerialNode::SerialNode() : Node("serial_node") {
  const auto port = declare_parameter<std::string>("serial_port", "/dev/pts/0");
  const int baud  = declare_parameter<int>("baud_rate", 115200);

  if (!serial_.Open(port, baud)) {
    RCLCPP_WARN(get_logger(), "Serial open failed: %s", port.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "Serial opened: %s @ %d", port.c_str(), baud);
  }

  angle_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/turret/angle", 10,
      std::bind(&SerialNode::OnAngle, this, std::placeholders::_1));

  fire_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/turret/fire", 10,
      std::bind(&SerialNode::OnFire, this, std::placeholders::_1));
}

void SerialNode::OnAngle(const std_msgs::msg::Float32::SharedPtr msg) {
  if (!serial_.IsOpen()) return;
  const auto pkt = TurretProtocol::BuildAnglePacket(msg->data);
  serial_.Write({pkt.begin(), pkt.end()});
}

void SerialNode::OnFire(const std_msgs::msg::Bool::SharedPtr msg) {
  if (!serial_.IsOpen() || !msg->data) return;
  serial_.Write(TurretProtocol::BuildFirePacket());
}

}  // namespace serial_driver
