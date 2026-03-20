#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <stdexcept>
#include <thread>
#include <vector>

class CameraPublisher : public rclcpp::Node
{
public:
  CameraPublisher()
  : Node("camera_publisher")
  {
    this->declare_parameter<std::string>("device_path", "/dev/video0");
    device_path_ = this->get_parameter("device_path").as_string();

    openCamera();

    pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/image_raw", rclcpp::SensorDataQoS());

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(33),
      std::bind(&CameraPublisher::timer_callback, this));

    RCLCPP_INFO(this->get_logger(),
      "[camera_pub] Publisher ready. Camera: %s", device_path_.c_str());
  }

  ~CameraPublisher()
  {
    if (cap_.isOpened()) {
      cap_.release();
      RCLCPP_INFO(this->get_logger(), "[camera_pub] Camera released.");
    }
  }

private:
  // ------------------------------------------------------------------
  // openCamera()
  // V4L2 初期化の正しい手順:
  //   cap_.open(device, backend, params) overload で WIDTH/HEIGHT/FPS を
  //   ストリーム開始前にアトミックに設定（STREAMON 1回だけ）。
  //   open() 後に cap_.set() を呼ぶと STREAMON が再起動して
  //   fmt.fmt.pix が不整合になり retrieve() の Mat::setSize() が crash する。
  // ------------------------------------------------------------------
  void openCamera()
  {
    const std::vector<int> params = {
      cv::CAP_PROP_FRAME_WIDTH,  640,
      cv::CAP_PROP_FRAME_HEIGHT, 480,
      cv::CAP_PROP_FPS,          30,
    };

    cap_.open(device_path_, cv::CAP_V4L2, params);

    if (!cap_.isOpened()) {
      RCLCPP_ERROR(this->get_logger(),
        "[camera_pub] Failed to open camera at %s", device_path_.c_str());
      throw std::runtime_error("Cannot open camera: " + device_path_);
    }

    const int    actual_w   = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
    const int    actual_h   = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    const double actual_fps = cap_.get(cv::CAP_PROP_FPS);
    RCLCPP_INFO(this->get_logger(),
      "[camera_pub] Camera opened: %dx%d @ %.1f fps", actual_w, actual_h, actual_fps);
    if (actual_w <= 0 || actual_h <= 0) {
      cap_.release();
      throw std::runtime_error("V4L2 returned invalid resolution after open");
    }

    // STREAMON 後にカメラファームウェアがバッファメタデータを確定させるまで待つ
    RCLCPP_INFO(this->get_logger(),
      "[camera_pub] Waiting 3s for camera firmware to stabilize...");
    sleepWithOkCheck(3000);
    if (!rclcpp::ok()) return;

    // Phase 1: grab() でバッファフラッシュ（Mat::setSize を呼ばないので安全）
    RCLCPP_INFO(this->get_logger(),
      "[camera_pub] Warm-up Phase 1: flushing %d frames via grab()...", kWarmupGrabCount);
    int flushed = 0, grab_timeouts = 0;
    while (flushed < kWarmupGrabCount && rclcpp::ok()) {
      if (!cap_.grab()) {
        ++grab_timeouts;
        RCLCPP_WARN(this->get_logger(),
          "[camera_pub] Phase 1 grab() timeout (%d/%d)", grab_timeouts, kMaxGrabTimeouts);
        if (grab_timeouts >= kMaxGrabTimeouts) {
          cap_.release();
          throw std::runtime_error("Camera not producing frames after STREAMON");
        }
        sleepWithOkCheck(1000);
        continue;
      }
      grab_timeouts = 0;
      ++flushed;
    }
    if (!rclcpp::ok()) return;
    RCLCPP_INFO(this->get_logger(), "[camera_pub] Phase 1 done: flushed %d frames.", flushed);

    // Phase 2: read() で実デコードを検証
    RCLCPP_INFO(this->get_logger(), "[camera_pub] Warm-up Phase 2: validating read()...");
    int success_count = 0, attempt = 0;
    while (rclcpp::ok() &&
           success_count < kWarmupSuccessNeeded &&
           attempt < kWarmupMaxAttempts)
    {
      ++attempt;
      cv::Mat tmp;
      bool ok = false;
      try {
        ok = cap_.read(tmp);
      } catch (const cv::Exception & e) {
        RCLCPP_WARN(this->get_logger(),
          "[camera_pub] Phase 2 attempt %d: cv::Exception: %s — extra grab flush",
          attempt, e.what());
        for (int i = 0; i < kExtraGrabCount && rclcpp::ok(); ++i) cap_.grab();
        success_count = 0;
        continue;
      }
      if (ok && !tmp.empty() && tmp.cols > 0 && tmp.rows > 0) {
        ++success_count;
        RCLCPP_INFO(this->get_logger(),
          "[camera_pub] Phase 2 success %d/%d (attempt %d, size %dx%d)",
          success_count, kWarmupSuccessNeeded, attempt, tmp.cols, tmp.rows);
      } else {
        success_count = 0;
        sleepWithOkCheck(50);
      }
    }
    if (!rclcpp::ok()) return;
    if (success_count < kWarmupSuccessNeeded) {
      cap_.release();
      throw std::runtime_error("Camera warm-up failed");
    }
    RCLCPP_INFO(this->get_logger(), "[camera_pub] Camera warm-up done.");
  }

  void sleepWithOkCheck(int ms)
  {
    for (int e = 0; e < ms && rclcpp::ok(); e += 50)
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  void reopenCamera()
  {
    RCLCPP_WARN(this->get_logger(), "[camera_pub] Reopening camera...");
    cap_.release();
    sleepWithOkCheck(500);
    if (!rclcpp::ok()) return;
    try {
      openCamera();
      RCLCPP_INFO(this->get_logger(), "[camera_pub] Camera reopened successfully.");
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "[camera_pub] Reopen failed: %s", e.what());
    }
  }

  void timer_callback()
  {
    cv::Mat frame;
    bool read_ok = false;
    try {
      read_ok = cap_.read(frame);
    } catch (const cv::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "[camera_pub] cap_.read() exception: %s", e.what());
      reopenCamera();
      return;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "[camera_pub] cap_.read() exception: %s", e.what());
      reopenCamera();
      return;
    }

    if (!read_ok || frame.empty()) {
      if (++fail_count_ >= kMaxConsecFails) { reopenCamera(); fail_count_ = 0; }
      else RCLCPP_WARN(this->get_logger(),
        "[camera_pub] Frame capture FAILED (failures: %d)", fail_count_);
      return;
    }
    if (frame.cols <= 0 || frame.rows <= 0 || frame.cols > 7680 || frame.rows > 4320) {
      RCLCPP_WARN(this->get_logger(), "[camera_pub] Corrupted frame %dx%d", frame.cols, frame.rows);
      return;
    }
    if (fail_count_ > 0) {
      RCLCPP_INFO(this->get_logger(), "[camera_pub] Recovered after %d failure(s)", fail_count_);
      fail_count_ = 0;
    }

    auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
    msg->header.stamp = this->now();
    pub_->publish(*msg);

    if (++publish_count_ % 30 == 0)
      RCLCPP_INFO(this->get_logger(),
        "[camera_pub] Publishing OK — frame #%d, %dx%d → /image_raw",
        publish_count_, frame.cols, frame.rows);
  }

  cv::VideoCapture cap_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string device_path_;
  int publish_count_ = 0;
  int fail_count_    = 0;

  static constexpr int kWarmupGrabCount     = 30;
  static constexpr int kExtraGrabCount      = 30;
  static constexpr int kWarmupSuccessNeeded =  5;
  static constexpr int kWarmupMaxAttempts   = 60;
  static constexpr int kMaxGrabTimeouts     =  5;
  static constexpr int kMaxConsecFails      = 10;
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
