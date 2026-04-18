#ifndef AUTO_AIM_HW2026_VISUALIZER_H_
#define AUTO_AIM_HW2026_VISUALIZER_H_

#include <vector>

#include <opencv2/core.hpp>

#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

#include "auto_aim_hw2026/types.h"

namespace auto_aim_hw2026 {

// 每帧可视化所需的数据，由 AutoAimNode 填充后传给 Visualizer
struct VisFrame {
  // 原始图像（BGR）
  cv::Mat bgr;

  // 消息头（用于时间戳对齐）
  std_msgs::msg::Header header;

  // 炮口像素坐标
  cv::Point2f turret;

  // 检测结果（可为空）
  std::vector<ArmorDetection> detections;
  bool has_locked_detection = false;
  ArmorDetection locked_detection;

  // 卡尔曼滤波输出
  bool tracker_initialized = false;
  cv::Point2f kalman_predicted;   // 卡尔曼当帧预测点

  // 弹道计算结果
  bool has_lead = false;
  cv::Point2f lead_point;         // 最终预瞄点（含提前量）
  float lead_time_s = 0.0F;       // 飞行时间（秒）
  cv::Point2f smoothed_velocity;  // 目标速度（px/s）

  // 发出的角度指令
  bool has_angle_cmd = false;
  float angle_cmd_deg = 0.0F;

  // 是否本帧开火
  bool fired = false;
};

class Visualizer {
 public:
  explicit Visualizer(rclcpp::Node* node);

  // 每帧调用一次，绘制并发布调试图像
  void Publish(const VisFrame& frame);

 private:
  // 绘制函数
  void DrawDetections(cv::Mat& vis, const VisFrame& frame) const;
  void DrawKalman(cv::Mat& vis, const VisFrame& frame) const;
  void DrawBulletTrajectory(cv::Mat& vis, const VisFrame& frame) const;
  void DrawHUD(cv::Mat& vis, const VisFrame& frame) const;

  image_transport::Publisher pub_;
};

}  // namespace auto_aim_hw2026

#endif  // AUTO_AIM_HW2026_VISUALIZER_H_
