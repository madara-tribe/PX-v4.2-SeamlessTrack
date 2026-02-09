#include "px3_servo_node.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <stdexcept>

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

using namespace std::chrono_literals;

namespace px3_embedded
{

// ===== internal helper (cpp に閉じる) =====
static speed_t to_speed_t(int baudrate)
{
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

// ======================= TelemetrixSerial =======================

TelemetrixSerial::TelemetrixSerial(const std::string& port, int baudrate)
: port_(port), baudrate_(baudrate)
{
  open_port();
  start_drain_thread();
}

TelemetrixSerial::~TelemetrixSerial()
{
  try { shutdown(); } catch (...) {}
}

void TelemetrixSerial::servo_attach(uint8_t pin, uint16_t min_pulse, uint16_t max_pulse)
{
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

void TelemetrixSerial::servo_write(uint8_t pin, int angle_deg)
{
  angle_deg = std::clamp(angle_deg, 0, 180);
  std::vector<uint8_t> cmd = { CMD_SERVO_WRITE, pin, static_cast<uint8_t>(angle_deg) };
  send_command(cmd);
}

void TelemetrixSerial::servo_detach(uint8_t pin)
{
  std::vector<uint8_t> cmd = { CMD_SERVO_DETACH, pin };
  send_command(cmd);
}

void TelemetrixSerial::shutdown()
{
  if (shutdown_done_.exchange(true)) return;

  // detach を確実に届ける（2回目起動の不安定化対策）
  try {
    servo_detach(static_cast<uint8_t>(SERVO_X_PIN));
    servo_detach(static_cast<uint8_t>(SERVO_Y_PIN));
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

void TelemetrixSerial::open_port()
{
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

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_iflag &= ~IGNBRK;
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN]  = 0;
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

void TelemetrixSerial::write_all(const uint8_t* data, size_t len)
{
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

void TelemetrixSerial::send_command(const std::vector<uint8_t>& cmd_without_len)
{
  if (cmd_without_len.empty()) throw std::runtime_error("Empty command");
  if (cmd_without_len.size() > 255) throw std::runtime_error("Command too long");

  // Telemetrix: 先頭に length を付ける
  std::vector<uint8_t> pkt;
  pkt.reserve(cmd_without_len.size() + 1);
  pkt.push_back(static_cast<uint8_t>(cmd_without_len.size()));
  pkt.insert(pkt.end(), cmd_without_len.begin(), cmd_without_len.end());

  write_all(pkt.data(), pkt.size());
}

void TelemetrixSerial::drain_tx()
{
  if (fd_ >= 0) tcdrain(fd_);
}

void TelemetrixSerial::start_drain_thread()
{
  draining_.store(true);
  drain_thread_ = std::thread([this]() {
    uint8_t buf[256];
    while (draining_.load()) {
      if (fd_ < 0) break;
      (void)::read(fd_, buf, sizeof(buf)); // 受信は捨てる
      std::this_thread::sleep_for(5ms);
    }
  });
}

void TelemetrixSerial::stop_drain_thread()
{
  draining_.store(false);
  if (drain_thread_.joinable()) drain_thread_.join();
}

// ======================= Px3ServoNode =======================

Px3ServoNode::Px3ServoNode()
: Node("px3_embedded")
{
  // px3 のパラメータ（以前と同名）
  declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
  declare_parameter<int>("baudrate", 115200);
  declare_parameter<double>("Xcenter_deg", 90.0);
  declare_parameter<double>("Ycenter_deg", 60.0);

  const auto port = get_parameter("serial_port").as_string();
  const auto baud = get_parameter("baudrate").as_int();
  x_center_deg_ = get_parameter("Xcenter_deg").as_double();
  y_center_deg_ = get_parameter("Ycenter_deg").as_double();

  bool init_ok = false;

  try {
    board_ = std::make_unique<TelemetrixSerial>(port, baud);

    // Arduino reset待ち（送信前）
    std::this_thread::sleep_for(std::chrono::seconds(4));

    // 前回状態の残りを消す（2回目起動の不安定化対策）
    board_->servo_detach(static_cast<uint8_t>(SERVO_X_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    board_->servo_detach(static_cast<uint8_t>(SERVO_Y_PIN));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // attach（連打しない）
    board_->servo_attach(static_cast<uint8_t>(SERVO_X_PIN), 544, 2400);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    board_->servo_attach(static_cast<uint8_t>(SERVO_Y_PIN), 544, 2400);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // center（取りこぼし防止で2回）
    const int x0 = static_cast<int>(x_center_deg_);
    const int y0 = static_cast<int>(y_center_deg_);
    board_->servo_write(static_cast<uint8_t>(SERVO_X_PIN), x0);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    board_->servo_write(static_cast<uint8_t>(SERVO_Y_PIN), y0);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    init_ok = true;

    RCLCPP_INFO(get_logger(),
      "px3: serial OK %s; Xcenter=%.1f Ycenter=%.1f",
      port.c_str(), x_center_deg_, y_center_deg_);

  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "px3: serial init failed: %s", e.what());
  }

  // px3_ready (latched)
  auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  ready_pub_ = create_publisher<std_msgs::msg::Bool>("px3_ready", ready_qos);

  std_msgs::msg::Bool ready_msg;
  // 以前は常に True を投げていたが、統合後は init 成功時のみ True の方が安全
  ready_msg.data = init_ok;
  ready_pub_->publish(ready_msg);

  // ACK publisher
  ack_pub_ = create_publisher<std_msgs::msg::Bool>("px3_ack", 10);

  // Subscribe setpoints
  sub_ = create_subscription<custom_msgs::msg::AbsResult>(
    "inference", 10,
    std::bind(&Px3ServoNode::on_angle, this, std::placeholders::_1)
  );
}

Px3ServoNode::~Px3ServoNode()
{
  try {
    if (board_) board_->shutdown();
  } catch (...) {}
}

void Px3ServoNode::on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg)
{
  if (board_) {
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

} // namespace px3_embedded

// ======================= 旧 px3 standalone main（統合のためコメントアウト） =======================
// 【要件2】削除せず、確認用に残す
/*
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<px3_embedded::Px3ServoNode>();

  rclcpp::ExecutorOptions opts;
  rclcpp::executors::MultiThreadedExecutor exec(opts, 4);
  exec.add_node(node);
  exec.spin();

  rclcpp::shutdown();
  return 0;
}
*/

