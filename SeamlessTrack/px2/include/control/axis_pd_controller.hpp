#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

namespace control {

// Use a local PI constant (portable). Prefer this over M_PI (which may require defines on MSVC).
static constexpr double PX_PI = 3.14159265358979323846;

struct AxisPdController
{
  double Kp = 0.0;
  double Kd = 0.0;
  double max_step_deg = 5.0;

  double center_deg = 90.0;
  double min_deg = 0.0;
  double max_deg = 180.0;

  double pos_deg = 0.0;
  double prev_err_deg = 0.0;

  void reset(double pos_deg_init = 0.0)
  {
    pos_deg = pos_deg_init;
    prev_err_deg = 0.0;
  }

  double updateFromErrorRad(double err_rad)
  {
    const double err_deg = err_rad * 180.0 / PX_PI;
    const double d_err_deg = err_deg - prev_err_deg;

    double delta_deg = Kp * err_deg + Kd * d_err_deg;
    delta_deg = std::clamp(delta_deg, -max_step_deg, max_step_deg);

    pos_deg += delta_deg;
    prev_err_deg = err_deg;

    const double servo = center_deg + pos_deg;
    return std::clamp(servo, min_deg, max_deg);
  }
};

static inline double yawErrFromPixels(const cv::Point2f& pt_meas,
                                      const cv::Point2f& pt_tgt,
                                      const cv::Mat& K, const cv::Mat& D)
{
  std::vector<cv::Point2f> src{pt_meas, pt_tgt}, und;
  cv::undistortPoints(src, und, K, D, cv::noArray(), cv::noArray());
  const float dx = und[1].x - und[0].x; // target - meas
  return std::atan2(dx, 1.0);
}

static inline double pitchErrFromPixels(const cv::Point2f& pt_meas,
                                        const cv::Point2f& pt_tgt,
                                        const cv::Mat& K, const cv::Mat& D)
{
  std::vector<cv::Point2f> src{pt_meas, pt_tgt}, und;
  cv::undistortPoints(src, und, K, D, cv::noArray(), cv::noArray());
  const float dy = und[1].y - und[0].y; // target - meas
  return std::atan2(dy, 1.0);
}

} // namespace control
