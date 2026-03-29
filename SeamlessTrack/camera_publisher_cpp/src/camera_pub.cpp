#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <atomic>   // 問題③
#include <thread>   // 問題③

class CameraPublisher : public rclcpp::Node
{
public:
  explicit CameraPublisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("camera_publisher", options), consecutive_failures_(0)
  {
    this->declare_parameter<std::string>("device_path", "/dev/video/brio100");
    device_path_ = this->get_parameter("device_path").as_string();

    if (!open_camera()) {
      throw std::runtime_error("Cannot open camera: " + device_path_);
    }

    // [問題②] QoS を BestEffort に変更
    // 変更前: rclcpp::SensorDataQoS() → Reliable
    // 変更後: BestEffort + KeepLast(1)
    // 理由: inference.cpp の subscriber 側も BestEffort のため、
    //       Reliable のまま publish すると QoS 不一致で接続されない
    pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/image_raw",
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile());

    // [問題③] wall_timer を廃止し capture スレッドを起動
    // 変更前: create_wall_timer(33ms, timer_callback)
    // 変更後: std::thread(&CameraPublisher::capture_loop, this)
    // 理由: timer_callback は Executor のタイマー発火を待つため
    //       cap_.read() 完了タイミングとのズレで最大 33ms のジッターが発生する。
    //       capture_loop は cap_.read() 完了直後に publish するためジッターがゼロになる
    capture_thread_ = std::thread(&CameraPublisher::capture_loop, this);

    RCLCPP_INFO(this->get_logger(), "Camera opened at %s", device_path_.c_str());
  }

  ~CameraPublisher()
  {
    // [問題③] スレッドの安全な終了
    // 順序が重要:
    //   1. running_ = false でループ終了を通知
    //   2. cap_.release() で cap_.read() のブロックを解除
    //   3. join() でスレッド終了を待つ
    // ※ cap_.release() より先に join() すると cap_.read() がブロック中のまま
    //    join が詰まるデッドロックになる
    running_.store(false);
    if (cap_.isOpened()) cap_.release();
    if (capture_thread_.joinable()) capture_thread_.join();
    RCLCPP_INFO(this->get_logger(), "Camera released.");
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
    cap_.set(cv::CAP_PROP_FRAME_WIDTH,  640);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    cap_.set(cv::CAP_PROP_FPS,          30);

    // [問題①] バッファサイズを 1 に設定
    // 変更前: デフォルト（通常3〜4フレームをキューに溜める）
    // 変更後: 1フレームのみ保持
    // 理由: YOLO 推論が遅延すると OpenCV バッファに古いフレームが積まれ
    //       処理するたびに「過去の映像」を見ることになる
    cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);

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

  // [問題③] timer_callback を廃止し capture_loop に置き換え
  void capture_loop()
  {
    while (rclcpp::ok() && running_.load()) {
      cv::Mat frame;
      try {
        if (!cap_.read(frame) || frame.empty()) {
          if (!running_.load()) break;  // デストラクタによる解放時は正常終了

          ++consecutive_failures_;
          RCLCPP_WARN(this->get_logger(), "Failed to capture frame (%d consecutive)",
            consecutive_failures_);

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
          continue;
        }

        consecutive_failures_ = 0;

        auto msg = std::make_unique<sensor_msgs::msg::Image>();
        cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg(*msg);
        msg->header.stamp = this->now();
        pub_->publish(std::move(msg));

      } catch (const cv::Exception & e) {
        if (!running_.load()) break;
        RCLCPP_ERROR(this->get_logger(), "OpenCV exception: %s", e.what());
        cap_.release();
        if (!open_camera()) {
          RCLCPP_ERROR(this->get_logger(), "Failed to recover from exception");
        }
      }
    }
  }

  std::string device_path_;
  cv::VideoCapture cap_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  std::thread   capture_thread_;   // [問題③] timer_ の代わり
  std::atomic<bool> running_{true}; // [問題③] ループ制御フラグ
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
