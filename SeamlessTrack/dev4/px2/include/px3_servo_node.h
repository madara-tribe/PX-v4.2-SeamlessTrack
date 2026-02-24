#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "custom_msgs/msg/abs_result.hpp"

namespace px3_embedded
{

// ピン番号（以前の px3 と同じ）
inline constexpr uint8_t SERVO_X_PIN = 10;
inline constexpr uint8_t SERVO_Y_PIN = 9;

// Telemetrix command IDs (Telemetrix4Arduino)
inline constexpr uint8_t CMD_SERVO_ATTACH = 7;
inline constexpr uint8_t CMD_SERVO_WRITE  = 8;
inline constexpr uint8_t CMD_SERVO_DETACH = 9;

// Telemetrix のシリアル送信クラス
class TelemetrixSerial
{
public:
  TelemetrixSerial(const std::string& port, int baudrate);
  ~TelemetrixSerial();

  void servo_attach(uint8_t pin, uint16_t min_pulse, uint16_t max_pulse);
  void servo_write(uint8_t pin, int angle_deg);
  void servo_detach(uint8_t pin);

  void shutdown();

private:
  // ----- methods -----
  void open_port();
  void fd_write_all(const uint8_t* data, size_t len);
  void send_command(const std::vector<uint8_t>& payload);

  // ----- members -----
  std::string port_;
  int baudrate_{115200};
  int fd_{-1};

  std::atomic<bool> shutdown_done_{false};
  std::thread drain_thread_;  // 将来のread-drain実装用に残す
};

// px3 ノード（以前の AngleForwarder 相当）
class Px3ServoNode : public rclcpp::Node
{
public:
  Px3ServoNode();
  ~Px3ServoNode() override;

private:
  bool init_hardware(const std::string& port, int baud);
  void on_angle(custom_msgs::msg::AbsResult::ConstSharedPtr msg);

private:
  std::unique_ptr<TelemetrixSerial> board_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ack_pub_;
  rclcpp::Subscription<custom_msgs::msg::AbsResult>::SharedPtr sub_;
};

}  // namespace px3_embedded

