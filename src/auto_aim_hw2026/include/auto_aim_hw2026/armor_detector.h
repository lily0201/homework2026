#ifndef AUTO_AIM_HW2026_ARMOR_DETECTOR_H_
#define AUTO_AIM_HW2026_ARMOR_DETECTOR_H_

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "auto_aim_hw2026/types.h"

namespace auto_aim_hw2026 {

class ArmorDetector {
 public:
  ArmorDetector() = default;

  // Returns the single best armor detection (legacy interface).
  std::optional<ArmorDetection> Detect(const cv::Mat& bgr_image,
                                       TeamColor enemy_color) const;

  // Returns all valid armor detections sorted by score (highest first).
  std::vector<ArmorDetection> DetectAll(const cv::Mat& bgr_image,
                                        TeamColor enemy_color) const;

 private:
  struct LightBar {
    cv::Point2f center;
    float width = 0.0F;
    float height = 0.0F;
    float angle_deg = 0.0F;
  };

  std::vector<LightBar> ExtractLightBars(const cv::Mat& bgr_image,
                                         TeamColor enemy_color) const;

  double min_light_area_ = 5.0;
};

}  // namespace auto_aim_hw2026

#endif  // AUTO_AIM_HW2026_ARMOR_DETECTOR_H_
