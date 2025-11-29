#pragma once

#include <opencv2/tracking.hpp>
#include <opencv2/core.hpp>

class CustomCSRTTracker
{
public:
    CustomCSRTTracker();
    ~CustomCSRTTracker() = default;

    // Initialize tracker with first frame and bounding box
    // bbox: cv::Rect2d in image coordinates
    bool init(const cv::Mat& frame_bgr, const cv::Rect2d& bbox);

    // Update tracker with new frame, returns false if lost
    bool update(const cv::Mat& frame_bgr, cv::Rect2d& bbox_out);

    bool isInitialized() const { return !tracker_.empty(); }

private:
    cv::Ptr<cv::TrackerCSRT> tracker_;
};

