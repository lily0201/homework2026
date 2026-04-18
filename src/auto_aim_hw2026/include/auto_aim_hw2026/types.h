#ifndef AUTO_AIM_HW2026_TYPES_H_
#define AUTO_AIM_HW2026_TYPES_H_

#include <opencv2/core.hpp>

namespace auto_aim_hw2026 {

enum class TeamColor {
  kUnknown = 0,
  kRed = 1,
  kBlue = 2,
};

inline TeamColor OppositeColor(TeamColor color) {
  if (color == TeamColor::kRed) {
    return TeamColor::kBlue;
  }
  if (color == TeamColor::kBlue) {
    return TeamColor::kRed;
  }
  return TeamColor::kUnknown;
}

struct ArmorDetection {
  cv::Point2f center;
  cv::Rect bbox;
  float confidence = 0.0F;
};

}  // namespace auto_aim_hw2026

#endif  // AUTO_AIM_HW2026_TYPES_H_
