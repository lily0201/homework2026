#include "auto_aim_hw2026/visualizer.h"

#include <cmath>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>

namespace auto_aim_hw2026 {

namespace {

// 颜色常量（BGR）
const cv::Scalar kColorTurret   {0,   220, 220};  // 黄色  — 炮口
const cv::Scalar kColorDetect   {0,   220,   0};  // 绿色  — 检测框/中心
const cv::Scalar kColorKalman   {230, 100,   0};  // 蓝橙  — 卡尔曼预测点
const cv::Scalar kColorLead     {0,    60, 255};  // 红色  — 预瞄点
const cv::Scalar kColorTraj     {60,  120, 255};  // 浅红  — 弹道线
const cv::Scalar kColorFire     {0,     0, 255};  // 纯红  — 开火提示
const cv::Scalar kColorText     {240, 240, 240};  // 白色  — HUD 文字

}  // namespace

Visualizer::Visualizer(rclcpp::Node* node) {
  pub_ = image_transport::create_publisher(node, "/auto_aim/debug_image");
}

void Visualizer::Publish(const VisFrame& frame) {
  cv::Mat vis = frame.bgr.clone();

  DrawDetections(vis, frame);
  DrawKalman(vis, frame);
  DrawBulletTrajectory(vis, frame);
  DrawHUD(vis, frame);

  auto msg = cv_bridge::CvImage(frame.header, "bgr8", vis).toImageMsg();
  pub_.publish(*msg);
}

// -----------------------------------------------------------------------------
// 1. 检测框与检测中心（绿色）
// -----------------------------------------------------------------------------
void Visualizer::DrawDetections(cv::Mat& vis, const VisFrame& frame) const {
  // 所有候选检测框（浅绿、细线）
  for (const auto& det : frame.detections) {
    cv::rectangle(vis, det.bbox, {0, 150, 0}, 1);
  }

  // 被锁定的目标（亮绿、粗线 + 中心点）
  if (frame.has_locked_detection) {
    cv::rectangle(vis, frame.locked_detection.bbox, kColorDetect, 2);
    cv::circle(vis, frame.locked_detection.center, 5, kColorDetect, -1);
  }
}

// -----------------------------------------------------------------------------
// 2. 卡尔曼预测点（蓝橙色圆圈）
// -----------------------------------------------------------------------------
void Visualizer::DrawKalman(cv::Mat& vis, const VisFrame& frame) const {
  if (!frame.tracker_initialized) {
    return;
  }

  // 卡尔曼当帧预测位置
  cv::circle(vis, frame.kalman_predicted, 7, kColorKalman, 2);

  // 若有锁定目标，画测量值→预测值之间的连线，体现滤波拉力
  if (frame.has_locked_detection) {
    cv::line(vis,
             frame.locked_detection.center,
             frame.kalman_predicted,
             kColorKalman, 1, cv::LINE_AA);
  }
}

// -----------------------------------------------------------------------------
// 3. 弹道线 + 预瞄点（红色）
//
//    图像坐标系中，弹道是从炮口到 lead_point 的直线。
//    代码里的弹道计算是 2D 匀速模型（无重力），所以画折线：
//      炮口 → [1/3 处] → [2/3 处] → lead_point
//    并在飞行时间步长处画小圆点，视觉上体现"子弹飞行路径"。
// -----------------------------------------------------------------------------
void Visualizer::DrawBulletTrajectory(cv::Mat& vis, const VisFrame& frame) const {
  if (!frame.has_lead || !frame.tracker_initialized) {
    return;
  }

  const cv::Point2f& turret    = frame.turret;
  const cv::Point2f& lead      = frame.lead_point;
  const cv::Point2f  mid1      = turret + (lead - turret) * (1.0F / 3.0F);
  const cv::Point2f  mid2      = turret + (lead - turret) * (2.0F / 3.0F);

  // 弹道线段（虚线效果：三段）
  cv::line(vis, turret, mid1,  kColorTraj, 1, cv::LINE_AA);
  cv::line(vis, mid1,   mid2,  kColorTraj, 1, cv::LINE_AA);
  cv::line(vis, mid2,   lead,  kColorTraj, 1, cv::LINE_AA);

  // 飞行路径节点
  cv::circle(vis, mid1, 3, kColorTraj, -1);
  cv::circle(vis, mid2, 3, kColorTraj, -1);

  // 预瞄点（大圆圈 + 十字）
  cv::circle(vis, lead, 10, kColorLead, 2, cv::LINE_AA);
  cv::drawMarker(vis, lead, kColorLead, cv::MARKER_CROSS, 16, 1, cv::LINE_AA);

  // 炮口标记
  cv::drawMarker(vis, turret, kColorTurret, cv::MARKER_CROSS, 24, 2, cv::LINE_AA);
  cv::circle(vis, turret, 4, kColorTurret, -1);
}

// -----------------------------------------------------------------------------
// 4. HUD 文字信息（左上角）
// -----------------------------------------------------------------------------
void Visualizer::DrawHUD(cv::Mat& vis, const VisFrame& frame) const {
  const int x0    = 10;
  int       y     = 26;
  const int step  = 22;
  const double fs = 0.55;

  auto put = [&](const std::string& text, const cv::Scalar& color = kColorText) {
    cv::putText(vis, text, {x0, y}, cv::FONT_HERSHEY_SIMPLEX, fs, {0,0,0}, 3,
                cv::LINE_AA);  // 黑色描边
    cv::putText(vis, text, {x0, y}, cv::FONT_HERSHEY_SIMPLEX, fs, color, 1,
                cv::LINE_AA);
    y += step;
  };

  // 追踪状态
  if (frame.tracker_initialized) {
    put("TRACKING", kColorDetect);
  } else {
    put("SEARCHING", {0, 180, 255});
  }

  // 角度指令
  if (frame.has_angle_cmd) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "angle: %+.1f deg", frame.angle_cmd_deg);
    put(buf);
  }

  // 预瞄提前量（飞行时间）
  if (frame.has_lead) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "lead t: %.1f ms",
                  frame.lead_time_s * 1000.0F);
    put(buf);
  }

  // 目标速度
  if (frame.tracker_initialized) {
    const float spd = std::sqrt(frame.smoothed_velocity.x * frame.smoothed_velocity.x +
                                frame.smoothed_velocity.y * frame.smoothed_velocity.y);
    char buf[64];
    std::snprintf(buf, sizeof(buf), "vel: %.0f px/s", spd);
    put(buf);
  }
}

}  // namespace auto_aim_hw2026
