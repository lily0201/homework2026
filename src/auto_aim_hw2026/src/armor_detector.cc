#include "auto_aim_hw2026/armor_detector.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/imgproc.hpp>

namespace auto_aim_hw2026 {

std::vector<ArmorDetector::LightBar> ArmorDetector::ExtractLightBars(
    const cv::Mat& bgr_image, TeamColor enemy_color) const {
  if (bgr_image.empty() || enemy_color == TeamColor::kUnknown) {
    return {};
  }

  
  cv::Mat hsv;
  cv::cvtColor(bgr_image, hsv, cv::COLOR_BGR2HSV);
  std::vector<cv::Mat> hsv_channels;
  cv::split(hsv, hsv_channels);  // H, S, V
  const cv::Mat& h_ch = hsv_channels[0];
  const cv::Mat& s_ch = hsv_channels[1];
  const cv::Mat& v_ch = hsv_channels[2];


  cv::Mat sat_mask, val_mask, sv_mask;
  cv::threshold(s_ch, sat_mask, 40, 255, cv::THRESH_BINARY);
  cv::threshold(v_ch, val_mask, 50, 255, cv::THRESH_BINARY);
  cv::bitwise_and(sat_mask, val_mask, sv_mask);

  cv::Mat hue_mask;
  if (enemy_color == TeamColor::kRed) {

    cv::Mat low_red, high_red;
    cv::inRange(h_ch, cv::Scalar(0), cv::Scalar(20), low_red);
    cv::inRange(h_ch, cv::Scalar(155), cv::Scalar(180), high_red);
    cv::bitwise_or(low_red, high_red, hue_mask);
  } else {
    cv::inRange(h_ch, cv::Scalar(90), cv::Scalar(120), hue_mask);
  }

  cv::Mat binary;
  cv::bitwise_and(hue_mask, sv_mask, binary);
  cv::dilate(binary, binary, cv::Mat(), cv::Point(-1, -1), 1);
  cv::erode(binary, binary, cv::Mat(), cv::Point(-1, -1), 1);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  std::vector<LightBar> bars;
  bars.reserve(contours.size());
  for (const auto& contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < min_light_area_) {
      continue;
    }

    const cv::RotatedRect rect = cv::minAreaRect(contour);
    const float width = std::min(rect.size.width, rect.size.height);
    const float height = std::max(rect.size.width, rect.size.height);
   
    if (width <= 1e-3F || height / width < 0.6F) {
      continue;
    }

    LightBar bar;
    bar.center = rect.center;
    bar.width = width;
    bar.height = height;
    bar.angle_deg = rect.angle;
    bars.push_back(bar);
  }

  return bars;
}

std::optional<ArmorDetection> ArmorDetector::Detect(
    const cv::Mat& bgr_image, TeamColor enemy_color) const {
  const auto all = DetectAll(bgr_image, enemy_color);
  if (all.empty()) {
    return std::nullopt;
  }
  return all.front();
}

std::vector<ArmorDetection> ArmorDetector::DetectAll(
    const cv::Mat& bgr_image, TeamColor enemy_color) const {
  const auto bars = ExtractLightBars(bgr_image, enemy_color);

  std::vector<ArmorDetection> results;

  if (bars.size() >= 2) {
    for (size_t i = 0; i + 1 < bars.size(); ++i) {
      for (size_t j = i + 1; j < bars.size(); ++j) {
        const auto& left =
            (bars[i].center.x <= bars[j].center.x) ? bars[i] : bars[j];
        const auto& right =
            (bars[i].center.x <= bars[j].center.x) ? bars[j] : bars[i];

        const float avg_h = 0.5F * (left.height + right.height);
        const float y_diff = std::abs(left.center.y - right.center.y);
        const float h_ratio =
            std::max(left.height, right.height) /
            std::max(1.0F, std::min(left.height, right.height));
        const float x_dist = std::abs(right.center.x - left.center.x);
        const float angle_diff = std::abs(left.angle_deg - right.angle_deg);

        (void)y_diff;
        (void)h_ratio;
        (void)angle_diff;

        const cv::Point2f center((left.center.x + right.center.x) * 0.5F,
                                 (left.center.y + right.center.y) * 0.5F);
        const int left_x =
            static_cast<int>(std::round(left.center.x - left.width));
        const int top_y =
            static_cast<int>(std::round(center.y - avg_h * 0.6F));
        const int width = static_cast<int>(
            std::round(x_dist + left.width + right.width));
        const int height = static_cast<int>(std::round(avg_h * 1.2F));
        cv::Rect bbox(left_x, top_y, width, height);
        bbox &= cv::Rect(0, 0, bgr_image.cols, bgr_image.rows);
        if (bbox.area() <= 0) continue;

        const float score =
            avg_h * 2.0F - y_diff - std::abs(x_dist - avg_h * 2.0F);
        ArmorDetection det;
        det.center = center;
        det.bbox = bbox;
        det.confidence = score;
        results.push_back(det);
      }
    }
  }


  std::sort(results.begin(), results.end(),
            [](const ArmorDetection& a, const ArmorDetection& b) {
              return a.confidence > b.confidence;
            });


  for (const auto& bar : bars) {
    const int w = static_cast<int>(std::round(bar.width * 4.0F));
    const int h = static_cast<int>(std::round(bar.height * 1.5F));
    cv::Rect box(static_cast<int>(std::round(bar.center.x)) - w / 2,
                 static_cast<int>(std::round(bar.center.y)) - h / 2,
                 std::max(1, w), std::max(1, h));
    box &= cv::Rect(0, 0, bgr_image.cols, bgr_image.rows);
    if (box.area() <= 0) continue;
    ArmorDetection single;
    single.center = bar.center;
    single.bbox = box;
    single.confidence = bar.height * 0.5F;  
    results.push_back(single);
  }

  return results;
}

}  // namespace auto_aim_hw2026
