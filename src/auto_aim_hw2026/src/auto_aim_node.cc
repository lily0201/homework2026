#include "auto_aim_hw2026/auto_aim_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.hpp>

#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>

namespace auto_aim_hw2026 {

AutoAimNode::AutoAimNode() : Node("auto_aim_node") {
  color_override_ = declare_parameter<std::string>("color_override", "auto");
  fire_mode_ = declare_parameter<std::string>("fire_mode", "aligned");
  pixel_to_degree_ = declare_parameter<double>("pixel_to_degree", 0.08);
  turret_x_ratio_ = declare_parameter<double>("turret_x_ratio", 0.5);
  turret_y_ratio_ = declare_parameter<double>("turret_y_ratio", 0.94);
  fire_deadband_px_ = declare_parameter<double>("fire_deadband_px", 12.0);
  lead_time_base_s_ = declare_parameter<double>("lead_time_base_s", 0.04);
  bullet_speed_pxps_ = declare_parameter<double>("bullet_speed_pxps", 600.0);
  max_lead_time_s_ = declare_parameter<double>("max_lead_time_s", 0.20);
  lead_velocity_scale_ = declare_parameter<double>("lead_velocity_scale", 1.20);
  velocity_smooth_alpha_ = declare_parameter<double>("velocity_smooth_alpha", 0.25);
  detect_gate_px_ = declare_parameter<double>("detect_gate_px", 200.0);
  angle_smooth_alpha_ = declare_parameter<double>("angle_smooth_alpha", 0.25);
  angle_send_deadband_deg_ = declare_parameter<double>("angle_send_deadband_deg", 1.5);
  max_angle_step_deg_ = declare_parameter<double>("max_angle_step_deg", 2.8);
  search_step_deg_ = declare_parameter<double>("search_step_deg", 1.0);
  search_limit_deg_ = declare_parameter<double>("search_limit_deg", 70.0);
  max_lost_frames_ = declare_parameter<int>("max_lost_frames", 6);
  fire_burst_count_ = declare_parameter<int>("fire_burst_count", 5);
  const int fire_cooldown_ms = declare_parameter<int>("fire_cooldown_ms", 45);
  fire_cooldown_ = std::chrono::milliseconds(fire_cooldown_ms);

  const float kf_process_noise      = declare_parameter<double>("kf_process_noise", 1e-2);
  const float kf_measurement_noise  = declare_parameter<double>("kf_measurement_noise", 2.5);
  const float kf_error_cov          = declare_parameter<double>("kf_error_cov", 1.0);
  kf_process_noise_ = kf_process_noise;
  kf_measurement_noise_ = kf_measurement_noise;
  kf_error_cov_ = kf_error_cov;
  tracker_.Init(kf_process_noise_, kf_measurement_noise_, kf_error_cov_);

  if (color_override_ == "red") {
    self_color_ = TeamColor::kRed;
    enemy_color_ = TeamColor::kBlue;
  } else if (color_override_ == "blue") {
    self_color_ = TeamColor::kBlue;
    enemy_color_ = TeamColor::kRed;
  }

  angle_pub_ = create_publisher<std_msgs::msg::Float32>("/turret/angle", 10);
  fire_pub_  = create_publisher<std_msgs::msg::Bool>("/turret/fire", 10);

  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&AutoAimNode::OnImage, this, std::placeholders::_1));

  fire_timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&AutoAimNode::OnFireTimer, this));

  visualizer_ = std::make_unique<Visualizer>(this);

  param_cb_handle_ = add_on_set_parameters_callback(
      std::bind(&AutoAimNode::OnParamChange, this, std::placeholders::_1));
}

float AutoAimNode::Clamp(float value, float low, float high) {
  return std::max(low, std::min(value, high));
}

float AutoAimNode::ComputeAimAngleDeg(const cv::Point2f& target_point,
                                      int image_width,
                                      int image_height) const {
  const float turret_x = Clamp(turret_x_ratio_, 0.0F, 1.0F) * image_width;
  const float turret_y = Clamp(turret_y_ratio_, 0.0F, 1.0F) * image_height;
  const float dx = target_point.x - turret_x;
  const float dy = turret_y - target_point.y;
  constexpr double kRad2Deg = 57.29577951308232;
  float angle_deg = static_cast<float>(std::atan2(dy, dx) * kRad2Deg);
  if (std::isnan(angle_deg)) {
    angle_deg = 90.0F;
  }
  return Clamp(angle_deg, -180.0F, 180.0F);
}

TeamColor AutoAimNode::InferSelfColor(const cv::Mat& bgr_image) const {
  if (bgr_image.empty()) {
    return TeamColor::kUnknown;
  }

  const int x = static_cast<int>(bgr_image.cols * 0.42);
  const int y = static_cast<int>(bgr_image.rows * 0.82);
  const int w = static_cast<int>(bgr_image.cols * 0.16);
  const int h = static_cast<int>(bgr_image.rows * 0.16);
  cv::Rect roi(x, y, std::max(1, w), std::max(1, h));
  roi &= cv::Rect(0, 0, bgr_image.cols, bgr_image.rows);
  if (roi.area() <= 0) {
    return TeamColor::kUnknown;
  }

  const cv::Mat patch = bgr_image(roi);
  int red_px = 0;
  int blue_px = 0;
  for (int r = 0; r < patch.rows; ++r) {
    for (int c = 0; c < patch.cols; ++c) {
      const cv::Vec3b px = patch.at<cv::Vec3b>(r, c);
      const int b = px[0];
      const int g = px[1];
      const int rv = px[2];
      if (rv - b > 30 && rv - g > 15) {
        ++red_px;
      } else if (b - rv > 30 && b - g > 15) {
        ++blue_px;
      }
    }
  }

  RCLCPP_INFO_STREAM_THROTTLE(get_logger(),
                              *std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME),
                              2000,
                              "Color inference: red_px=" << red_px
                              << " blue_px=" << blue_px);

  if (red_px == 0 && blue_px == 0) {
    return TeamColor::kUnknown;
  }
  if (red_px > blue_px * 2) {
    return TeamColor::kRed;
  }
  if (blue_px > red_px * 2) {
    return TeamColor::kBlue;
  }
  return TeamColor::kUnknown;
}

void AutoAimNode::OnImage(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
  fired_this_frame_ = false;
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    if (msg->encoding == sensor_msgs::image_encodings::BGR8) {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } else if (msg->encoding == sensor_msgs::image_encodings::RGB8) {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::RGB8);
    } else {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
  } catch (const cv_bridge::Exception& e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge error: %s",
                         e.what());
    return;
  }

  cv::Mat bgr_raw = cv_ptr->image;
  if (msg->encoding == sensor_msgs::image_encodings::RGB8) {
    cv::cvtColor(cv_ptr->image, bgr_raw, cv::COLOR_RGB2BGR);
  }

  cv::Mat bgr;
  if (bgr_raw.cols != kCanonicalWidth || bgr_raw.rows != kCanonicalHeight) {
    cv::resize(bgr_raw, bgr, cv::Size(kCanonicalWidth, kCanonicalHeight),
               0, 0, cv::INTER_LINEAR);
  } else {
    bgr = bgr_raw;
  }

  if (color_override_ == "auto") {
    const TeamColor inferred = InferSelfColor(bgr);
    if (inferred == TeamColor::kRed) {
      red_vote_ = std::min(red_vote_ + 1, 30);
      blue_vote_ = std::max(blue_vote_ - 1, 0);
    } else if (inferred == TeamColor::kBlue) {
      blue_vote_ = std::min(blue_vote_ + 1, 30);
      red_vote_ = std::max(red_vote_ - 1, 0);
    }

    if (!color_locked_) {
      if (red_vote_ >= 6) {
        self_color_ = TeamColor::kRed;
        color_locked_ = true;
      } else if (blue_vote_ >= 6) {
        self_color_ = TeamColor::kBlue;
        color_locked_ = true;
      }
      if (color_locked_) {
        enemy_color_ = OppositeColor(self_color_);
        RCLCPP_INFO(get_logger(), "Auto color locked: self=%s enemy=%s",
                    self_color_ == TeamColor::kRed ? "red" : "blue",
                    enemy_color_ == TeamColor::kRed ? "red" : "blue");
      }
    }
  }

  if (self_color_ == TeamColor::kUnknown) {
    enemy_color_ = TeamColor::kRed;
  } else {
    enemy_color_ = OppositeColor(self_color_);
  }
  const auto all_detections = detector_.DetectAll(bgr, enemy_color_);

  std::vector<ArmorDetection> valid_detections;
  valid_detections.reserve(all_detections.size());
  for (const auto& d : all_detections) {
    if (d.confidence > 0.0F) {
      valid_detections.push_back(d);
    }
  }

  const float turret_x_sel = Clamp(turret_x_ratio_, 0.0F, 1.0F) * bgr.cols;
  const float turret_y_sel = Clamp(turret_y_ratio_, 0.0F, 1.0F) * bgr.rows;

  // --- 可视化帧数据，函数各退出路径都通过 PublishVis 发布 ---
  VisFrame vis_frame;
  vis_frame.bgr      = bgr;
  vis_frame.header   = msg->header;
  vis_frame.turret   = cv::Point2f(turret_x_sel, turret_y_sel);
  vis_frame.detections = valid_detections;

  auto PublishVis = [&]() {
    vis_frame.smoothed_velocity  = smoothed_velocity_;
    vis_frame.has_angle_cmd      = has_last_angle_cmd_;
    vis_frame.angle_cmd_deg      = last_angle_cmd_deg_;
    vis_frame.fired              = fired_this_frame_;
    vis_frame.tracker_initialized = tracker_.IsInitialized();
    if (visualizer_) {
      visualizer_->Publish(vis_frame);
    }
  };

  auto NormalizeAngleDiff = [](float angle_deg, float ref_deg) {
    float d = angle_deg - ref_deg;
    while (d > 180.0F) d -= 360.0F;
    while (d < -180.0F) d += 360.0F;
    return d;
  };

  auto EasiestToHitScore = [this, &bgr, &NormalizeAngleDiff](
      const ArmorDetection& d, float pred_x, float pred_y, bool use_angle) {
    const float aim_deg = ComputeAimAngleDeg(d.center, bgr.cols, bgr.rows);
    float score = 0.01F * d.confidence;
    if (use_angle && has_last_angle_cmd_) {
      const float angle_err = std::abs(NormalizeAngleDiff(aim_deg, last_angle_cmd_deg_));
      score -= angle_err;
    }
    const float dist_to_pred = std::sqrt(
        (d.center.x - pred_x) * (d.center.x - pred_x) +
        (d.center.y - pred_y) * (d.center.y - pred_y));
    score -= 0.005F * dist_to_pred;
    return score;
  };

  std::optional<ArmorDetection> detection;
  if (!valid_detections.empty()) {
    if (!tracker_.IsInitialized()) {
      if (has_last_angle_cmd_) {
        float best_score = -std::numeric_limits<float>::max();
        for (const auto& d : valid_detections) {
          float score = EasiestToHitScore(d, turret_x_sel, turret_y_sel, true);
          if (score > best_score) {
            best_score = score;
            detection = d;
          }
        }
      } else {
        float best_dist = std::numeric_limits<float>::max();
        for (const auto& d : valid_detections) {
          const float dx = d.center.x - turret_x_sel;
          const float dy = d.center.y - turret_y_sel;
          const float dist = std::sqrt(dx * dx + dy * dy);
          if (dist < best_dist) {
            best_dist = dist;
            detection = d;
          }
        }
      }
    } else {
      detection = std::nullopt;
    }
  }

  double dt_sec = 1.0 / 60.0;
  const rclcpp::Time current_stamp(msg->header.stamp);
  if (last_stamp_.nanoseconds() > 0) {
    dt_sec = (current_stamp - last_stamp_).seconds();
  }
  last_stamp_ = current_stamp;

  cv::Point2f predicted = tracker_.Predict(dt_sec);
  bool detection_accepted = false;

  if (tracker_.IsInitialized()) {
    constexpr float kLockGatePx = 55.0F;
    constexpr float kHistoryWeight = 0.4F;
    float best_cost = 1e9F;
    for (const auto& d : valid_detections) {
      const float dx = d.center.x - predicted.x;
      const float dy = d.center.y - predicted.y;
      const float dist_pred = std::sqrt(dx * dx + dy * dy);
      if (dist_pred > kLockGatePx) continue;
      const float dist_locked = std::sqrt(
          (d.center.x - locked_target_center_.x) * (d.center.x - locked_target_center_.x) +
          (d.center.y - locked_target_center_.y) * (d.center.y - locked_target_center_.y));
      const float cost = dist_pred + kHistoryWeight * dist_locked;
      if (cost < best_cost) {
        best_cost = cost;
        detection = d;
        detection_accepted = true;
      }
    }
    if (detection_accepted) {
      predicted = tracker_.Update(detection->center);
      locked_target_center_ = detection->center;
    }
  } else if (detection.has_value()) {
    predicted = tracker_.Update(detection->center);
    locked_target_center_ = detection->center;
    detection_accepted = true;
  }

  if (!tracker_.IsInitialized()) {
    float next_angle = last_angle_cmd_deg_ +
                       static_cast<float>(search_direction_) *
                           std::max(0.2F, search_step_deg_);
    const float limit = std::max(5.0F, search_limit_deg_);
    if (next_angle > limit) {
      next_angle = limit;
      search_direction_ = -1;
    } else if (next_angle < -limit) {
      next_angle = -limit;
      search_direction_ = 1;
    }
    std_msgs::msg::Float32 angle_msg;
    angle_msg.data = next_angle;
    angle_pub_->publish(angle_msg);
    last_angle_cmd_deg_ = next_angle;
    has_last_angle_cmd_ = true;
    PublishVis();
    return;
  }

  if (detection_accepted) {
    lost_frames_ = 0;
    ++target_lock_frames_;
    search_direction_ = (last_angle_cmd_deg_ >= 0.0F) ? -1 : 1;
    if (detection.has_value()) {
      const rclcpp::Time meas_stamp(msg->header.stamp);
      if (has_last_measurement_) {
        const double dt = (meas_stamp - last_measurement_stamp_).seconds();
        if (dt > 1e-3 && dt < 0.25) {
          const cv::Point2f obs_vel(
              static_cast<float>((detection->center.x - last_measurement_.x) / dt),
              static_cast<float>((detection->center.y - last_measurement_.y) / dt));
          const float obs_speed = std::sqrt(obs_vel.x * obs_vel.x + obs_vel.y * obs_vel.y);
          constexpr float kMaxReasonableSpeedPxps = 320.0F;
          if (obs_speed <= kMaxReasonableSpeedPxps) {
            vel_window_.push_back({obs_vel});
            if (static_cast<int>(vel_window_.size()) > kVelWindowSize) {
              vel_window_.pop_front();
            }
            cv::Point2f sum(0.0F, 0.0F);
            for (const auto& s : vel_window_) {
              sum += s.vel;
            }
            smoothed_velocity_ = sum * (1.0F / static_cast<float>(vel_window_.size()));
          }
        }
      }
      has_last_measurement_ = true;
      last_measurement_ = detection->center;
      last_measurement_stamp_ = meas_stamp;
    }
  } else {
    ++lost_frames_;
    if (lost_frames_ > max_lost_frames_) {
      tracker_.Reset();
      has_last_measurement_ = false;
      smoothed_velocity_ = cv::Point2f(0.0F, 0.0F);
      vel_window_.clear();
      has_smoothed_angle_output_ = false;
      target_lock_frames_ = 0;
      fire_packets_on_target_ = 0;
      target_index_ = 0;
      RCLCPP_INFO(get_logger(), "Target lost, resetting to closest target");
      PublishVis();
      return;
    }
  }

  auto ChooseAttackPoint = [](const ArmorDetection& det, const cv::Point2f& /*vel*/) {
    return det.center;
  };

  cv::Point2f ref_point = predicted;
  if (detection_accepted && detection.has_value()) {
    ref_point = ChooseAttackPoint(*detection, smoothed_velocity_);
  }

  const float turret_x = Clamp(turret_x_ratio_, 0.0F, 1.0F) * bgr.cols;
  const float turret_y = Clamp(turret_y_ratio_, 0.0F, 1.0F) * bgr.rows;

  constexpr float kBulletSpeedPxps = 600.0F;
  constexpr float kSystemLatencyS = 0.02F;

  cv::Point2f clamped_vel = {0.0F, 0.0F};
  if (detection_accepted && has_last_measurement_) {
    constexpr float kMaxArmorSpeedPxps = 350.0F;
    const float vel_mag = std::sqrt(smoothed_velocity_.x * smoothed_velocity_.x +
                                    smoothed_velocity_.y * smoothed_velocity_.y);
    clamped_vel = smoothed_velocity_;
    if (vel_mag > kMaxArmorSpeedPxps) {
      clamped_vel = smoothed_velocity_ * (kMaxArmorSpeedPxps / vel_mag);
    }
  }

  float t = std::sqrt(std::pow(ref_point.x - turret_x, 2) + std::pow(ref_point.y - turret_y, 2)) / kBulletSpeedPxps;
  for (int i = 0; i < 3; ++i) {
    cv::Point2f virtual_lead = ref_point + clamped_vel * t;
    float real_dist = std::sqrt(std::pow(virtual_lead.x - turret_x, 2) + std::pow(virtual_lead.y - turret_y, 2));
    t = real_dist / kBulletSpeedPxps + kSystemLatencyS;
  }

  cv::Point2f lead_point = ref_point + clamped_vel * t;
  const float lead_time_s = t;

  // 填充可视化弹道数据
  vis_frame.has_lead         = true;
  vis_frame.lead_point       = lead_point;
  vis_frame.lead_time_s      = lead_time_s;
  vis_frame.kalman_predicted = predicted;
  if (detection_accepted && detection.has_value()) {
    vis_frame.has_locked_detection = true;
    vis_frame.locked_detection     = *detection;
  }

  const float raw_angle_cmd = ComputeAimAngleDeg(lead_point, bgr.cols, bgr.rows);

  constexpr int kAcquireFrames = 5;
  const bool acquiring = (target_lock_frames_ <= kAcquireFrames);

  const float vel_mag = std::sqrt(smoothed_velocity_.x * smoothed_velocity_.x +
                                  smoothed_velocity_.y * smoothed_velocity_.y);
  const float armor_angular_speed_deg_per_frame =
      vel_mag * static_cast<float>(pixel_to_degree_) * static_cast<float>(dt_sec);
  constexpr float kCatchUpFactor = 2.5F;
  const float adaptive_step = Clamp(
      armor_angular_speed_deg_per_frame * kCatchUpFactor,
      1.0F,
      Clamp(std::abs(max_angle_step_deg_), 1.0F, 45.0F));

  float stepped_angle = raw_angle_cmd;
  if (!acquiring && has_last_angle_cmd_) {
    const float diff = raw_angle_cmd - last_angle_cmd_deg_;
    if (std::abs(diff) > adaptive_step) {
      stepped_angle = last_angle_cmd_deg_ + (diff > 0.0F ? adaptive_step : -adaptive_step);
    }
  }

  if (acquiring) {
    has_smoothed_angle_output_ = false;
  }

  constexpr float kAngleEmaAlpha = 0.95F;
  float smooth_angle_cmd;
  if (!has_smoothed_angle_output_) {
    smooth_angle_cmd = stepped_angle;
    smoothed_angle_output_deg_ = stepped_angle;
    has_smoothed_angle_output_ = true;
  } else {
    smooth_angle_cmd = kAngleEmaAlpha * stepped_angle +
                       (1.0F - kAngleEmaAlpha) * smoothed_angle_output_deg_;
    smoothed_angle_output_deg_ = smooth_angle_cmd;
  }

  // --- Send angle (with deadband to avoid flooding serial) ---
  const float send_deadband = std::max(angle_send_deadband_deg_, 2.5F);
  if (!has_last_angle_cmd_ ||
      std::abs(smooth_angle_cmd - last_angle_cmd_deg_) >= send_deadband) {
    std_msgs::msg::Float32 angle_msg;
    angle_msg.data = smooth_angle_cmd;
    angle_pub_->publish(angle_msg);
    last_angle_cmd_deg_ = smooth_angle_cmd;
    has_last_angle_cmd_ = true;
  }

  if (fire_mode_ == "always") {
    PublishVis();
    return;
  }

  if (!detection_accepted) {
    PublishVis();
    return;
  }

  // --- Fire: send burst when tracking ---
  const auto now = std::chrono::steady_clock::now();
  const bool cooldown_ok =
      last_fire_time_ == std::chrono::steady_clock::time_point::min() ||
      now - last_fire_time_ >= fire_cooldown_;

  if (cooldown_ok && tracker_.IsInitialized()) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 300,
                         "Fire! lock=%d lead=%.3fs vel=(%.1f,%.1f)",
                         target_lock_frames_,
                         lead_time_s,
                         smoothed_velocity_.x, smoothed_velocity_.y);
    const int burst = std::max(1, fire_burst_count_);
    for (int i = 0; i < burst; ++i) {
      std_msgs::msg::Bool fire_msg;
      fire_msg.data = true;
      fire_pub_->publish(fire_msg);
    }
    last_fire_time_ = now;
    fired_this_frame_ = true;
    fire_packets_on_target_ += burst;

    if (fire_packets_on_target_ >= kPacketsToDestroy &&
        static_cast<int>(valid_detections.size()) > 1) {
      tracker_.Reset();
      has_last_measurement_ = false;
      smoothed_velocity_ = cv::Point2f(0.0F, 0.0F);
      vel_window_.clear();
      has_smoothed_angle_output_ = false;
      target_lock_frames_ = 0;
      fire_packets_on_target_ = 0;
      target_index_ = 0;
      RCLCPP_INFO(get_logger(), "Target destroyed (%d packets), switching target",
                  kPacketsToDestroy);
    }
  }
  PublishVis();
}

void AutoAimNode::OnFireTimer() {
  if (fire_mode_ != "always") {
    return;
  }
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "OnFireTimer tick");
  FireBurstIfReady();
}

void AutoAimNode::FireBurstIfReady() {
  const auto now = std::chrono::steady_clock::now();
  if (last_fire_time_ != std::chrono::steady_clock::time_point::min() &&
      now - last_fire_time_ < fire_cooldown_) {
    return;
  }

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "Firing!");
  for (int i = 0; i < std::max(1, fire_burst_count_); ++i) {
    std_msgs::msg::Bool fire_msg;
    fire_msg.data = true;
    fire_pub_->publish(fire_msg);
  }
  last_fire_time_ = now;
}

rcl_interfaces::msg::SetParametersResult AutoAimNode::OnParamChange(
    const std::vector<rclcpp::Parameter>& params) {
  bool kf_changed = false;
  for (const auto& p : params) {
    const auto& name = p.get_name();
    if (name == "color_override") {
      color_override_ = p.as_string();
      if (color_override_ == "red") {
        self_color_ = TeamColor::kRed;
        enemy_color_ = TeamColor::kBlue;
        color_locked_ = true;
      } else if (color_override_ == "blue") {
        self_color_ = TeamColor::kBlue;
        enemy_color_ = TeamColor::kRed;
        color_locked_ = true;
      } else {
        color_locked_ = false;
        self_color_ = TeamColor::kUnknown;
        enemy_color_ = TeamColor::kUnknown;
      }
    } else if (name == "fire_mode") {
      fire_mode_ = p.as_string();
    } else if (name == "pixel_to_degree") {
      pixel_to_degree_ = static_cast<float>(p.as_double());
    } else if (name == "turret_x_ratio") {
      turret_x_ratio_ = static_cast<float>(p.as_double());
    } else if (name == "turret_y_ratio") {
      turret_y_ratio_ = static_cast<float>(p.as_double());
    } else if (name == "fire_deadband_px") {
      fire_deadband_px_ = static_cast<float>(p.as_double());
    } else if (name == "lead_time_base_s") {
      lead_time_base_s_ = static_cast<float>(p.as_double());
    } else if (name == "bullet_speed_pxps") {
      bullet_speed_pxps_ = static_cast<float>(p.as_double());
    } else if (name == "max_lead_time_s") {
      max_lead_time_s_ = static_cast<float>(p.as_double());
    } else if (name == "lead_velocity_scale") {
      lead_velocity_scale_ = static_cast<float>(p.as_double());
    } else if (name == "velocity_smooth_alpha") {
      velocity_smooth_alpha_ = static_cast<float>(p.as_double());
    } else if (name == "detect_gate_px") {
      detect_gate_px_ = static_cast<float>(p.as_double());
    } else if (name == "angle_smooth_alpha") {
      angle_smooth_alpha_ = static_cast<float>(p.as_double());
    } else if (name == "angle_send_deadband_deg") {
      angle_send_deadband_deg_ = static_cast<float>(p.as_double());
    } else if (name == "max_angle_step_deg") {
      max_angle_step_deg_ = static_cast<float>(p.as_double());
    } else if (name == "search_step_deg") {
      search_step_deg_ = static_cast<float>(p.as_double());
    } else if (name == "search_limit_deg") {
      search_limit_deg_ = static_cast<float>(p.as_double());
    } else if (name == "max_lost_frames") {
      max_lost_frames_ = static_cast<int>(p.as_int());
    } else if (name == "fire_burst_count") {
      fire_burst_count_ = static_cast<int>(p.as_int());
    } else if (name == "fire_cooldown_ms") {
      fire_cooldown_ = std::chrono::milliseconds(p.as_int());
    } else if (name == "kf_process_noise") {
      kf_process_noise_ = static_cast<float>(p.as_double());
      kf_changed = true;
    } else if (name == "kf_measurement_noise") {
      kf_measurement_noise_ = static_cast<float>(p.as_double());
      kf_changed = true;
    } else if (name == "kf_error_cov") {
      kf_error_cov_ = static_cast<float>(p.as_double());
      kf_changed = true;
    }
  }
  if (kf_changed) {
    tracker_.Init(kf_process_noise_, kf_measurement_noise_, kf_error_cov_);
    tracker_.Reset();
    RCLCPP_INFO(get_logger(), "Kalman params updated: Q=%.4f R=%.4f P=%.4f",
                kf_process_noise_, kf_measurement_noise_, kf_error_cov_);
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  return result;
}

}  // namespace auto_aim_hw2026
