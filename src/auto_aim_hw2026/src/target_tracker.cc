#include "auto_aim_hw2026/target_tracker.h"

#include <algorithm>

namespace auto_aim_hw2026 {

TargetTracker::TargetTracker() : kf_(4, 2, 0, CV_32F) {
  kf_.measurementMatrix = cv::Mat::zeros(2, 4, CV_32F);
  kf_.measurementMatrix.at<float>(0, 0) = 1.0F;
  kf_.measurementMatrix.at<float>(1, 1) = 1.0F;

  cv::setIdentity(kf_.processNoiseCov, cv::Scalar::all(1e-2));
  cv::setIdentity(kf_.measurementNoiseCov, cv::Scalar::all(2.5));
  cv::setIdentity(kf_.errorCovPost, cv::Scalar::all(1.0));
}

void TargetTracker::Init(float process_noise, float measurement_noise, float error_cov) {
  cv::setIdentity(kf_.processNoiseCov, cv::Scalar::all(process_noise));
  cv::setIdentity(kf_.measurementNoiseCov, cv::Scalar::all(measurement_noise));
  cv::setIdentity(kf_.errorCovPost, cv::Scalar::all(error_cov));
}

void TargetTracker::Reset() {
  initialized_ = false;
  last_prediction_ = cv::Point2f(0.0F, 0.0F);
  kf_.statePost = cv::Mat::zeros(4, 1, CV_32F);
}

cv::Point2f TargetTracker::Predict(double dt_sec) {
  if (!initialized_) {
    return last_prediction_;
  }

  const float dt = static_cast<float>(std::clamp(dt_sec, 0.001, 0.2));
  kf_.transitionMatrix = (cv::Mat_<float>(4, 4) << 1.0F, 0.0F, dt, 0.0F,
                           0.0F, 1.0F, 0.0F, dt,
                           0.0F, 0.0F, 1.0F, 0.0F,
                           0.0F, 0.0F, 0.0F, 1.0F);
  const cv::Mat state = kf_.predict();
  last_prediction_ = cv::Point2f(state.at<float>(0), state.at<float>(1));
  return last_prediction_;
}

cv::Point2f TargetTracker::Update(const cv::Point2f& measurement) {
  if (!initialized_) {
    kf_.statePost.at<float>(0) = measurement.x;
    kf_.statePost.at<float>(1) = measurement.y;
    kf_.statePost.at<float>(2) = 0.0F;
    kf_.statePost.at<float>(3) = 0.0F;
    initialized_ = true;
    last_prediction_ = measurement;
    return last_prediction_;
  }

  cv::Mat z = (cv::Mat_<float>(2, 1) << measurement.x, measurement.y);
  const cv::Mat corrected = kf_.correct(z);
  last_prediction_ = cv::Point2f(corrected.at<float>(0), corrected.at<float>(1));
  return last_prediction_;
}

cv::Point2f TargetTracker::PredictFuture(double lead_sec) const {
  if (!initialized_) {
    return last_prediction_;
  }
  const float t = static_cast<float>(std::clamp(lead_sec, 0.0, 0.5));
  const float x = kf_.statePost.at<float>(0);
  const float y = kf_.statePost.at<float>(1);
  const float vx = kf_.statePost.at<float>(2);
  const float vy = kf_.statePost.at<float>(3);
  return cv::Point2f(x + vx * t, y + vy * t);
}

}  // namespace auto_aim_hw2026
