#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include <thread>
#include <atomic>
#include <memory>
#include <stdexcept>
#include <algorithm>

#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "custom_msgs/msg/abs_result.hpp"

using namespace std::chrono_literals;

static constexpr int SERVO_X_PIN = 10;
static constexpr int SERVO_Y_PIN = 9;

// Telemetrix command IDs (Telemetrix4Arduino)
// SERVO_ATTACH=7, SERVO_WRITE=8, SERVO_DETACH=9
static constexpr uint8_t CMD_SERVO_ATTACH = 7;
static constexpr uint8_t CMD_SERVO_WRITE  = 8;
static constexpr uint8_t CMD_SERVO_DETACH = 9;

class TelemetrixSerial {
public:
  TelemetrixSerial(const std::string& port, int baudrate)
  : port_(port), baudrate_(baudrate)
  {
    open_port();
    start_drain_thread();
  }

  ~TelemetrixSerial() {
    try { shutdown(); } catch (...) {}
  }

  void servo_attach(uint8_t pin, uint16_t min_pulse, uint16_t max_pulse) {
    // Telemetrix4Arduino servo_attach():
    // command_buffer[0]=pin
    // minpulse=(buf[1]<<8)+buf[2]
    // maxpulse=(buf[3]<<8)+buf[4]
    std::vector<uint8_t> cmd = {
      CMD_SERVO_ATTACH,
      pin,
      static_cast<uint8_t>((min_pulse >> 8) & 0xFF),
      static_cast<uint8_t>( min_pulse       & 0xFF),
      static_cast<uint8_t>((max_pulse >> 8) & 0xFF),
      static_cast<uint8_t>( max_pulse       & 0xFF),
    };
    send_command(cmd);
  }

  void servo_write(uint8_t pin, int angle_deg) {
    // Python版は int(msg.x_angle) を送っているので、ここも int→0..180にクランプして送る
    angle_deg = std::clamp(angle_deg, 0, 180);
    std::vector<uint8_t> cmd = {
      CMD_SERVO_WRITE,
      pin,
      static_cast<uint8_t>(angle_deg)
    };
    send_command(cmd);
  }

  void servo_detach(uint8_t pin) {
    std::vector<uint8_t> cmd = {
      CMD_SERVO_DETACH,
      pin
    };
    send_command(cmd);
  }

  void shutdown() {
    if (shutdown_done_.exchange(true)) {
      return;
    }

    // detach を送ってから確実に届かせる
    try {
      servo_detach(static_cast<uint8_t>(SERVO_X_PIN));
      servo_detach(static_cast<uint8_t>(SERVO_Y_PIN));

      // ★送信完了待ち + Arduino処理待ち
      drain_tx();
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    } catch (...) {
      // close優先
    }

    stop_drain_thread();

    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }


private:
  static speed_t to_speed_t(int baudrate) {
    switch (baudrate) {
      case 9600:   return B9600;
      case 19200:  return B19200;
      case 38400:  return B38400;
      case 57600:  return B57600;
      case 115200: return B115200;
      case 230400: return B230400;
      default:
        throw std::runtime_error("Unsupported baudrate (try 115200)");
    }
  }

  void open_port() {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (fd_ < 0) {
      throw std::runtime_error("Failed to open serial port: " + port_ + " (" + std::strerror(errno) + ")");
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
      throw std::runtime_error("tcgetattr failed: " + std::string(std::strerror(errno)));
    }

    cfsetospeed(&tty, to_speed_t(baudrate_));
    cfsetispeed(&tty, to_speed_t(baudrate_));

    // raw-ish
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;  // 8-bit chars
    tty.c_iflag &= ~IGNBRK;
    tty.c_lflag = 0;                              // no signaling chars, no echo, no canonical processing
    tty.c_oflag = 0;                              // no remapping, no delays
    tty.c_cc[VMIN]  = 0;                          // non-blocking read
    tty.c_cc[VTIME] = 1;                          // 0.1s read timeout

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);       // shut off xon/xoff ctrl
    tty.c_cflag |= (CLOCAL | CREAD);              // ignore modem controls, enable reading
    tty.c_cflag &= ~(PARENB | PARODD);            // no parity
    tty.c_cflag &= ~CSTOPB;                       // 1 stop bit
    tty.c_cflag &= ~CRTSCTS;                      // no hw flow control

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      throw std::runtime_error("tcsetattr failed: " + std::string(std::strerror(errno)));
    }

    tcflush(fd_, TCIOFLUSH);
  }

  void write_all(const uint8_t* data, size_t len) {
    size_t off = 0;
    while (off < len) {
      ssize_t n = ::write(fd_, data + off, len - off);
      if (n < 0) {
        if (errno == EINTR) continue;
        throw std::runtime_error("Serial write failed: " + std::string(std::strerror(errno)));
      }
      off += static_cast<size_t>(n);
    }
  }

  void send_command(const std::vector<uint8_t>& cmd_without_len) {
    // Telemetrix パケットは先頭に「長さ（=この後ろのバイト数）」を付ける
    // Python実装も command.insert(0, len(command)) をして送る :contentReference[oaicite:1]{index=1}
    if (cmd_without_len.empty()) {
      throw std::runtime_error("Empty command");
    }
    if (cmd_without_len.size() > 255) {
      throw std::runtime_error("Command too long");
    }

    std::vector<uint8_t> pkt;
    pkt.reserve(cmd_without_len.size() + 1);
    pkt.push_back(static_cast<uint8_t>(cmd_without_len.size()));
    pkt.insert(pkt.end(), cmd_without_len.begin(), cmd_without_len.end());

    write_all(pkt.data(), pkt.size());
  }

  void start_drain_thread() {
    draining_.store(true);
    drain_thread_ = std::thread([this]() {
      uint8_t buf[256];
      while (draining_.load()) {
        if (fd_ < 0) break;
        ssize_t n = ::read(fd_, buf, sizeof(buf));
        if (n > 0) {
          // 受信は今は使わないので捨てる（バッファ詰まり予防）
          continue;
        }
        std::this_thread::sleep_for(5ms);
      }
    });
  }

  void stop_drain_thread() {
    draining_.store(false);
    if (drain_thread_.joinable()) {
      drain_thread_.join();
    }
  }
  void drain_tx() {
      if (fd_ >= 0) {
        // 送信バッファが空になるまで待つ（最後のDETACH等が落ちるのを防ぐ）
        tcdrain(fd_);
      }
    }
private:
  std::string port_;
  int baudrate_{115200};
  int fd_{-1};

  std::atomic<bool> draining_{false};
  std::thread drain_thread_;
  std::atomic<bool> shutdown_done_{false};
};

class AngleForwarder : public rclcpp::Node {
public:
  AngleForwarder()
  : Node("px3")
  {
    // --- Parameters (Python版と同名) ---
    this->declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
    this->declare_parameter<int>("baudrate", 115200);
    this->declare_parameter<double>("Xcenter_deg", 90.0);
    this->declare_parameter<double>("Ycenter_deg", 60.0);

    const auto port = this->get_parameter("serial_port").as_string();
    const auto baud = this->get_parameter("baudrate").as_int();
    x_center_deg_ = this->get_parameter("Xcenter_deg").as_double();
    y_center_deg_ = this->get_parameter("Ycenter_deg").as_double();

    // --- Serial open & servo attach ---
    try {
      board_ = std::make_unique<TelemetrixSerial>(port, baud);

      // Arduino reset待ち（送信前）
      std::this_thread::sleep_for(std::chrono::seconds(4));
      board_->servo_detach(static_cast<uint8_t>(SERVO_X_PIN));
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      board_->servo_detach(static_cast<uint8_t>(SERVO_Y_PIN));
      std::this_thread::sleep_for(std::chrono::milliseconds(200));

      // X attach
      board_->servo_attach(static_cast<uint8_t>(SERVO_X_PIN), 544, 2400);
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      board_->servo_attach(static_cast<uint8_t>(SERVO_Y_PIN), 544, 2400);
      std::this_thread::sleep_for(std::chrono::milliseconds(30));

      // センタ
      board_->servo_write(static_cast<uint8_t>(SERVO_X_PIN), static_cast<int>(x_center_deg_));
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      board_->servo_write(static_cast<uint8_t>(SERVO_Y_PIN), static_cast<int>(y_center_deg_));
      std::this_thread::sleep_for(std::chrono::milliseconds(30));


      RCLCPP_INFO(get_logger(),
        "px3: opened serial %s; Xcentered to %.1f°; Ycentered to %.1f°",
        port.c_str(), x_center_deg_, y_center_deg_);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "px3: serial init failed: %s", e.what());
    }

    // --- Publish px3_ready (latched/transient_local) ---
    auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    ready_pub_ = this->create_publisher<std_msgs::msg::Bool>("px3_ready", ready_qos);

    std_msgs::msg::Bool ready_msg;
    ready_msg.data = true;
    ready_pub_->publish(ready_msg);
    RCLCPP_INFO(get_logger(), "px3: published px3_ready=True");

    // --- ACK publisher (non-latched) ---
    ack_pub_ = this->create_publisher<std_msgs::msg::Bool>("px3_ack", 10);

    // --- Subscribe to setpoints (AbsResult) ---
    sub_ = this->create_subscription<custom_msgs::msg::AbsResult>(
      "inference", 10,
      std::bind(&AngleForwarder::on_angle, this, std::placeholders::_1)
    );
  }

  ~AngleForwarder() override {
    try {
      if (board_) board_->shutdown();
    } catch (...) {}
  }

private:
  void on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg) {
    if (board_) {
      // Python版の「if msg.x_angle:」と同等（0.0のときは送らない）
      if (msg->x_angle != 0.0f) {
        board_->servo_write(static_cast<uint8_t>(SERVO_X_PIN), static_cast<int>(msg->x_angle));
      }
      if (msg->y_angle != 0.0f) {
        board_->servo_write(static_cast<uint8_t>(SERVO_Y_PIN), static_cast<int>(msg->y_angle));
      }
    }

    std_msgs::msg::Bool ack;
    ack.data = true;
    ack_pub_->publish(ack);
  }
private:
  double x_center_deg_{20.0};
  double y_center_deg_{40.0};

  std::unique_ptr<TelemetrixSerial> board_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ack_pub_;
  rclcpp::Subscription<custom_msgs::msg::AbsResult>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<AngleForwarder>();

  rclcpp::ExecutorOptions opts;
  rclcpp::executors::MultiThreadedExecutor exec(opts, 4);
  exec.add_node(node);
  exec.spin();

  rclcpp::shutdown();
  return 0;
}

