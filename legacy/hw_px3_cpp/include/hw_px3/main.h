#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

// ★これが必要：speed_t 定義
#include <termios.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "custom_msgs/msg/abs_result.hpp"

namespace hw_px3
{

inline constexpr int SERVO_X_PIN = 10;
inline constexpr int SERVO_Y_PIN = 9;

inline constexpr uint8_t CMD_SERVO_ATTACH = 7;
inline constexpr uint8_t CMD_SERVO_WRITE  = 8;
inline constexpr uint8_t CMD_SERVO_DETACH = 9;

class TelemetrixSerial
{
public:
  TelemetrixSerial(const std::string & port, int baudrate);
  ~TelemetrixSerial();

  void servo_attach(uint8_t pin, uint16_t min_pulse, uint16_t max_pulse);
  void servo_write(uint8_t pin, int angle_deg);
  void servo_detach(uint8_t pin);

  void shutdown();

private:
  static speed_t to_speed_t(int baudrate);

  void open_port();
  void write_all(const uint8_t * data, size_t len);
  void send_command(const std::vector<uint8_t> & cmd_without_len);

  void drain_tx();

  void start_drain_thread();
  void stop_drain_thread();

private:
  std::string port_;
  int baudrate_{115200};
  int fd_{-1};

  std::atomic<bool> draining_{false};
  std::thread drain_thread_;
  std::atomic<bool> shutdown_done_{false};
};

class AngleForwarder : public rclcpp::Node
{
public:
  AngleForwarder();
  ~AngleForwarder() override;

private:
  void on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg);

private:
  double x_center_deg_{90.0};
  double y_center_deg_{60.0};

  std::unique_ptr<TelemetrixSerial> board_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ack_pub_;
  rclcpp::Subscription<custom_msgs::msg::AbsResult>::SharedPtr sub_;
};

}  // namespace hw_px3

