// camera_pub.cpp: スタンドアロン起動用 main()
// クラス実装は camera_publisher.h / camera_publisher.cpp に分離済み
#include "camera_publisher.h"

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
