#include "hw_px3/main.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <stdexcept>

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

using namespace std::chrono_literals;

namespace hw_px3 {

// ======================= TelemetrixSerial =======================

TelemetrixSerial::TelemetrixSerial(const std::string &port, int baudrate)
    : port_(port), baudrate_(baudrate) {
  open_port();
  start_drain_thread();
}

TelemetrixSerial::~TelemetrixSerial() {
  try {
    shutdown();
  } catch (...) {
  }
}

void TelemetrixSerial::servo_attach(uint8_t pin, uint16_t min_pulse, uint16_t max_pulse) {
  // Telemetrix4Arduino servo_attach():
  // command_buffer[0]=pin
  // minpulse=(buf[1]<<8)+buf[2]
  // maxpulse=(buf[3]<<8)+buf[4]
  std::vector<uint8_t> cmd = {
      CMD_SERVO_ATTACH,
      pin,
      static_cast<uint8_t>((min_pulse >> 8) & 0xFF),
      static_cast<uint8_t>(min_pulse & 0xFF),
      static_cast<uint8_t>((max_pulse >> 8) & 0xFF),
      static_cast<uint8_t>(max_pulse & 0xFF),
  };
  send_command(cmd);
}

void TelemetrixSerial::servo_write(uint8_t pin, int angle_deg) {
  angle_deg = std::clamp(angle_deg, 0, 180);
  std::vector<uint8_t> cmd = {CMD_SERVO_WRITE, pin, static_cast<uint8_t>(angle_deg)};
  send_command(cmd);
}

void TelemetrixSerial::servo_detach(uint8_t pin) {
  std::vector<uint8_t> cmd = {CMD_SERVO_DETACH, pin};
  send_command(cmd);
}

void TelemetrixSerial::shutdown() {
  if (shutdown_done_.exchange(true)) {
    return;
  }

  // detach を送ってから確実に届かせる
  try {
    servo_detach(static_cast<uint8_t>(SERVO_X_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    servo_detach(static_cast<uint8_t>(SERVO_Y_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // 送信完了待ち + Arduino処理待ち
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

speed_t TelemetrixSerial::to_speed_t(int baudrate) {
  switch (baudrate) {
  case 9600:
    return B9600;
  case 19200:
    return B19200;
  case 38400:
    return B38400;
  case 57600:
    return B57600;
  case 115200:
    return B115200;
  case 230400:
    return B230400;
  default:
    throw std::runtime_error("Unsupported baudrate (try 115200)");
  }
}

void TelemetrixSerial::open_port() {
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (fd_ < 0) {
    throw std::runtime_error("Failed to open serial port: " + port_ + " (" + std::strerror(errno) +
                             ")");
  }

  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    throw std::runtime_error("tcgetattr failed: " + std::string(std::strerror(errno)));
  }

  cfsetospeed(&tty, to_speed_t(baudrate_));
  cfsetispeed(&tty, to_speed_t(baudrate_));

  // raw-ish
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_iflag &= ~IGNBRK;
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 1;

  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    throw std::runtime_error("tcsetattr failed: " + std::string(std::strerror(errno)));
  }

  tcflush(fd_, TCIOFLUSH);
}

void TelemetrixSerial::write_all(const uint8_t *data, size_t len) {
  size_t off = 0;
  while (off < len) {
    ssize_t n = ::write(fd_, data + off, len - off);
    if (n < 0) {
      if (errno == EINTR)
        continue;
      throw std::runtime_error("Serial write failed: " + std::string(std::strerror(errno)));
    }
    off += static_cast<size_t>(n);
  }
}

void TelemetrixSerial::send_command(const std::vector<uint8_t> &cmd_without_len) {
  if (cmd_without_len.empty()) {
    throw std::runtime_error("Empty command");
  }
  if (cmd_without_len.size() > 255) {
    throw std::runtime_error("Command too long");
  }

  // Telemetrix: 先頭に length を付ける
  std::vector<uint8_t> pkt;
  pkt.reserve(cmd_without_len.size() + 1);
  pkt.push_back(static_cast<uint8_t>(cmd_without_len.size()));
  pkt.insert(pkt.end(), cmd_without_len.begin(), cmd_without_len.end());

  write_all(pkt.data(), pkt.size());
}

void TelemetrixSerial::drain_tx() {
  if (fd_ >= 0) {
    tcdrain(fd_);
  }
}

void TelemetrixSerial::start_drain_thread() {
  draining_.store(true);
  drain_thread_ = std::thread([this]() {
    uint8_t buf[256];
    while (draining_.load()) {
      if (fd_ < 0)
        break;
      ssize_t n = ::read(fd_, buf, sizeof(buf));
      (void)n;
      std::this_thread::sleep_for(5ms);
    }
  });
}

void TelemetrixSerial::stop_drain_thread() {
  draining_.store(false);
  if (drain_thread_.joinable()) {
    drain_thread_.join();
  }
}

// ======================= AngleForwarder =======================

AngleForwarder::AngleForwarder() : Node("px3") {
  // Parameters (Python版と同名)
  this->declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
  this->declare_parameter<int>("baudrate", 115200);
  this->declare_parameter<double>("Xcenter_deg", 90.0);
  this->declare_parameter<double>("Ycenter_deg", 60.0);

  const auto port = this->get_parameter("serial_port").as_string();
  const auto baud = this->get_parameter("baudrate").as_int();
  x_center_deg_ = this->get_parameter("Xcenter_deg").as_double();
  y_center_deg_ = this->get_parameter("Ycenter_deg").as_double();

  // Serial open & servo attach
  try {
    board_ = std::make_unique<TelemetrixSerial>(port, baud);

    // Arduino reset待ち（送信前）
    std::this_thread::sleep_for(std::chrono::seconds(4));

    // Arduino reset待ち（送信前）
    std::this_thread::sleep_for(std::chrono::seconds(4));
    board_->servo_detach(static_cast<uint8_t>(SERVO_X_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    board_->servo_detach(static_cast<uint8_t>(SERVO_Y_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // attach（必要ならここに30ms間隔を入れて安定化してもOK）
    board_->servo_attach(static_cast<uint8_t>(SERVO_X_PIN), 544, 2400);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    board_->servo_attach(static_cast<uint8_t>(SERVO_Y_PIN), 544, 2400);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // center
    board_->servo_write(static_cast<uint8_t>(SERVO_X_PIN), static_cast<int>(x_center_deg_));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    board_->servo_write(static_cast<uint8_t>(SERVO_Y_PIN), static_cast<int>(y_center_deg_));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    RCLCPP_INFO(get_logger(), "px3: opened serial %s; Xcentered to %.1f°; Ycentered to %.1f°",
                port.c_str(), x_center_deg_, y_center_deg_);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "px3: serial init failed: %s", e.what());
  }

  // px3_ready (latched/transient_local)
  auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  ready_pub_ = this->create_publisher<std_msgs::msg::Bool>("px3_ready", ready_qos);

  std_msgs::msg::Bool ready_msg;
  ready_msg.data = true;
  ready_pub_->publish(ready_msg);

  // ACK publisher
  ack_pub_ = this->create_publisher<std_msgs::msg::Bool>("px3_ack", 10);

  // Subscribe
  sub_ = this->create_subscription<custom_msgs::msg::AbsResult>(
      "inference", 10, std::bind(&AngleForwarder::on_angle, this, std::placeholders::_1));
}

AngleForwarder::~AngleForwarder() {
  try {
    if (board_) {
      board_->shutdown();
    }
  } catch (...) {
  }
}

void AngleForwarder::on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg) {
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

} // namespace hw_px3

// ======================= main() =======================

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<hw_px3::AngleForwarder>();

  rclcpp::ExecutorOptions opts;
  rclcpp::executors::MultiThreadedExecutor exec(opts, 4);
  exec.add_node(node);
  exec.spin();

  rclcpp::shutdown();
  return 0;
}
