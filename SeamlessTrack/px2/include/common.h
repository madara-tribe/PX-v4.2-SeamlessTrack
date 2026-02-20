#pragma once
#include <limits>
#include <string>
#include <vector>
#include <algorithm>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>

inline bool applyCameraSettingsToCap(cv::VideoCapture& cap,
                                const rclcpp::Logger& logger,
                                int width, int height, double fps)
{
  if (!cap.isOpened()) {
    RCLCPP_WARN(logger, "Camera is not opened. applyCameraSettingsToCap skipped.");
    return false;
  }

  if (fps > 0.0) cap.set(cv::CAP_PROP_FPS, fps);
  if (width > 0) cap.set(cv::CAP_PROP_FRAME_WIDTH, width);
  if (height > 0) cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);

  const int rw = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
  const int rh = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
  const double rfps = cap.get(cv::CAP_PROP_FPS);

  RCLCPP_INFO(logger, "Camera settings: %dx%d @ %.2f (requested %dx%d @ %.2f)",
              rw, rh, rfps, width, height, fps);
  return true;
}


cv::Rect2d findBiggestBBox(const std::vector<Result>& results)
{
    // Return empty if no results
    if (results.empty()) return cv::Rect2d(0, 0, 0, 0);

    cv::Rect2d best_bbox(0, 0, 0, 0);
    double maxArea = -1.0;

    for (const auto& r : results) {
        // Calculate dimensions
        // Using abs ensures positive width even if x1 > x2
        double width  = std::abs(r.x2 - r.x1); 
        double height = std::abs(r.y2 - r.y1);
        double area   = width * height;

        if (area > maxArea) {
            maxArea = area;
            
            // CORRECT ASSIGNMENT:
            // cv::Rect2d expects: (TopLeft_X, TopLeft_Y, Width, Height)
            // We use std::min to ensure we get the top-left corner
            best_bbox = cv::Rect2d(
                (double)std::min(r.x1, r.x2), 
                (double)std::min(r.y1, r.y2), 
                width, 
                height
            );
        }
    }
    return best_bbox;
}


/*
cv::Mat frame_bgr = to_bgr8(frame, enforce_bgr8_);
cv::Mat frame_for_update = frame_bgr;
if (global_preproc_enable) {
  applyGlobalPreproc(frame_bgr, gamma_all, clahe_all, sharp_all, frame_for_update);
      }
*/

const double gamma_all  = 2.0;  
const bool   clahe_all  = true; 
const double sharp_all  = 0.1;   

static inline void applyGlobalPreproc(const cv::Mat& src_bgr,
                                      double gamma, bool use_clahe, double sharp_amount,
                                      cv::Mat& dst_bgr)
{
  CV_Assert(!src_bgr.empty() && src_bgr.type() == CV_8UC3);
  dst_bgr = src_bgr.clone();
  // gamma
  if (std::abs(gamma - 1.0) > 1e-3) {
    cv::Mat f; dst_bgr.convertTo(f, CV_32F, 1.0/255.0);
    cv::pow(f, gamma, f);
    f.convertTo(dst_bgr, CV_8U, 255.0);
  }

  // CLAHE（L*チャンネルのみ）
  if (use_clahe) {
    cv::Mat lab; cv::cvtColor(dst_bgr, lab, cv::COLOR_BGR2Lab);
    std::vector<cv::Mat> ch; cv::split(lab, ch);
    auto clahe = cv::createCLAHE(2.0, cv::Size(8,8)); // clip=2.0, tile=8x8
    clahe->apply(ch[0], ch[0]);
    cv::merge(ch, lab);
    cv::cvtColor(lab, dst_bgr, cv::COLOR_Lab2BGR);
  }

  if (sharp_amount > 1e-6) {
    cv::Mat blur; cv::GaussianBlur(dst_bgr, blur, cv::Size(0,0), 1.0);
    cv::addWeighted(dst_bgr, 1.0 + sharp_amount, blur, -sharp_amount, 0.0, dst_bgr);
  }
}
