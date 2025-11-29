#include "custom_csrt_tracker.h"
#include <iostream>

CustomCSRTTracker::CustomCSRTTracker()
{
    try {
        // Customize CSRT parameters (you can tune these later)
        cv::TrackerCSRT::Params params;
        params.use_hog           = true;
        params.use_color_names   = true;
        params.use_gray          = false;
        params.use_rgb           = false;
        params.use_segmentation  = true;

        params.padding           = 3.0f;   // search area scale
        params.template_size     = 200;    // default is 200
        params.psr_threshold     = 0.03f;  // "lost" threshold

        params.gsl_sigma         = 1.0f;
        params.hog_orientations  = 9;
        params.number_of_scales  = 50;
        params.scale_step        = 1.02f;
        params.scale_lr          = 0.025f;

        // If your OpenCV build supports it:
        tracker_ = cv::TrackerCSRT::create(params);

        // If that line fails to compile, fall back to:
        // tracker_ = cv::TrackerCSRT::create();

    } catch (const cv::Exception& e) {
        std::cerr << "[CustomCSRTTracker] creation failed: " << e.what() << std::endl;
        tracker_.release();
    }
}

bool CustomCSRTTracker::init(const cv::Mat& frame_bgr, const cv::Rect2d& bbox)
{
    if (frame_bgr.empty()) {
        std::cerr << "[CustomCSRTTracker] init(): empty frame" << std::endl;
        return false;
    }
    if (tracker_.empty()) {
        std::cerr << "[CustomCSRTTracker] init(): tracker_ is empty" << std::endl;
        return false;
    }
    cv::Rect2d box = bbox;
    // clamp to image bounds
    box &= cv::Rect2d(0, 0, frame_bgr.cols, frame_bgr.rows);
    if (box.area() < 1.0) {
        std::cerr << "[CustomCSRTTracker] init(): invalid bbox" << std::endl;
        return false;
    }
    return tracker_->init(frame_bgr, box);
}

bool CustomCSRTTracker::update(const cv::Mat& frame_bgr, cv::Rect2d& bbox_out)
{
    if (frame_bgr.empty() || tracker_.empty()) {
        return false;
    }
    cv::Rect2d box;
    bool ok = tracker_->update(frame_bgr, box);
    if (!ok || box.width <= 0 || box.height <= 0) {
        return false;
    }
    bbox_out = box;
    return true;
}

