#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <stdexcept>

class CameraPublisher : public rclcpp::Node
{
public:
  CameraPublisher()
  : Node("camera_publisher"), consecutive_failures_(0)
  {
    // Changed default from /dev/video0 to /dev/video/brio100
    this->declare_parameter<std::string>("device_path", "/dev/video/brio100");
    device_path_ = this->get_parameter("device_path").as_string();

    if (!open_camera()) {
      throw std::runtime_error("Cannot open camera: " + device_path_);
    }

    pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/image_raw", rclcpp::SensorDataQoS());

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(33),
      std::bind(&CameraPublisher::timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "Camera opened at %s", device_path_.c_str());
  }

  ~CameraPublisher()
  {
    if (cap_.isOpened()) {
      cap_.release();
      RCLCPP_INFO(this->get_logger(), "Camera released.");
    }
  }

private:
  bool open_camera()
  {
    cap_.open(device_path_);
    if (!cap_.isOpened()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open camera at %s", device_path_.c_str());
      return false;
    }

    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    cap_.set(cv::CAP_PROP_FPS, 30);

    // Verify camera can actually capture frames (warm-up check)
    cv::Mat test_frame;
    for (int i = 0; i < 5; ++i) {
      if (cap_.read(test_frame) && !test_frame.empty()) {
        RCLCPP_INFO(this->get_logger(), "Camera warm-up successful (frame %dx%d)",
          test_frame.cols, test_frame.rows);
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    RCLCPP_ERROR(this->get_logger(), "Camera opened but failed to capture test frame");
    cap_.release();
    return false;
  }

  void timer_callback()
  {
    cv::Mat frame;
    try {
      if (!cap_.read(frame) || frame.empty()) {
        ++consecutive_failures_;
        RCLCPP_WARN(this->get_logger(), "Failed to capture frame (%d consecutive)",
          consecutive_failures_);

        // Attempt reconnect after too many failures
        if (consecutive_failures_ > 10) {
          RCLCPP_ERROR(this->get_logger(), "Too many failures, attempting reconnect...");
          cap_.release();
          if (open_camera()) {
            RCLCPP_INFO(this->get_logger(), "Reconnected successfully");
          } else {
            RCLCPP_ERROR(this->get_logger(), "Reconnect failed");
          }
          consecutive_failures_ = 0;
        }
        return;
      }

      consecutive_failures_ = 0;

      auto msg = cv_bridge::CvImage(
        std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
      msg->header.stamp = this->now();
      pub_->publish(*msg);

    } catch (const cv::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "OpenCV exception: %s", e.what());
      cap_.release();
      if (!open_camera()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to recover from exception");
      }
    }
  }

  std::string device_path_;
  cv::VideoCapture cap_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int consecutive_failures_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CameraPublisher>());
  } catch (const std::runtime_error & e) {
    RCLCPP_ERROR(rclcpp::get_logger("main"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
