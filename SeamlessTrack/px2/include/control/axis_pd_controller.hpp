#pragma once

#include <algorithm>   // std::clamp
#include <cmath>       // std::abs, std::round (and M_PI on some platforms)
#include <opencv2/core.hpp>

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

} // namespace control
