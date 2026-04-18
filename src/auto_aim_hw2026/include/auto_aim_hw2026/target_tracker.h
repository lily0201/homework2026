#ifndef AUTO_AIM_HW2026_TARGET_TRACKER_H_
#define AUTO_AIM_HW2026_TARGET_TRACKER_H_

#include <opencv2/video/tracking.hpp>

#include <opencv2/core.hpp>

namespace auto_aim_hw2026 {

class TargetTracker {
 public:
  TargetTracker();
  void Init(float process_noise, float measurement_noise, float error_cov);

  cv::Point2f Predict(double dt_sec);
  cv::Point2f Update(const cv::Point2f& measurement);
  cv::Point2f PredictFuture(double lead_sec) const;

  bool IsInitialized() const { return initialized_; }
  void Reset();

 private:
  cv::KalmanFilter kf_;
  bool initialized_ = false;
  cv::Point2f last_prediction_{0.0F, 0.0F};
};

}  // namespace auto_aim_hw2026

#endif  // AUTO_AIM_HW2026_TARGET_TRACKER_H_
