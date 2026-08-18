// 串口发送节点：订阅雷达定位 x/y，按控制器协议连续发送 15 字节数据帧。
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include <geometry_msgs/msg/pose2_d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>

namespace {

constexpr size_t FRAME_SIZE = 15;
constexpr uint8_t FRAME_HEAD_1 = 0xA5;
constexpr uint8_t FRAME_HEAD_2 = 0x5A;
constexpr uint8_t PAYLOAD_LEN = 0x0B;

speed_t baud_to_speed(int baud_rate) {
  switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: return 0;
  }
}

uint8_t crc8(const std::array<uint8_t, FRAME_SIZE>& frame, uint8_t poly, uint8_t init) {
  uint8_t crc = init;
  for (size_t i = 2; i <= 13; ++i) {
    crc ^= frame[i];
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ poly)
                         : static_cast<uint8_t>(crc << 1);
  }
  return crc;
}

void put_float_le(std::array<uint8_t, FRAME_SIZE>& frame, size_t offset, float value) {
  uint32_t bits = 0;
  static_assert(sizeof(bits) == sizeof(value), "float32 is required by the serial protocol");
  std::memcpy(&bits, &value, sizeof(bits));
  for (size_t i = 0; i < sizeof(bits); ++i)
    frame[offset + i] = static_cast<uint8_t>(bits >> (i * 8));
}

}  // namespace

class SerialSenderNode : public rclcpp::Node {
public:
  SerialSenderNode() : Node("serial_sender") {
    declare_parameter<std::string>("pose_topic", "radar_pose");
    declare_parameter<std::string>("camera_out_topic", "target_out");
    declare_parameter<std::string>("manual_out_topic", "skip_pos");
    // Kept for launch-file compatibility; OUT selection is now latched.
    declare_parameter<double>("out_timeout_sec", 0.5);
    declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    declare_parameter<int>("baud_rate", 115200);
    declare_parameter<double>("send_rate_hz", 20.0);
    declare_parameter<int>("current", 0);
    declare_parameter<int>("next", 0);
    declare_parameter<int>("crc_poly", 0x07);
    declare_parameter<int>("crc_init", 0x00);
    declare_parameter<bool>("dry_run", false);

    pose_topic_ = get_parameter("pose_topic").as_string();
    camera_out_topic_ = get_parameter("camera_out_topic").as_string();
    manual_out_topic_ = get_parameter("manual_out_topic").as_string();
    serial_port_ = get_parameter("serial_port").as_string();
    baud_rate_ = get_parameter("baud_rate").as_int();
    send_rate_hz_ = get_parameter("send_rate_hz").as_double();
    current_ = byte_parameter("current", 0, 255);
    next_ = byte_parameter("next", 0, 255);
    crc_poly_ = byte_parameter("crc_poly", 0, 255);
    crc_init_ = byte_parameter("crc_init", 0, 255);
    dry_run_ = get_parameter("dry_run").as_bool();

    if (send_rate_hz_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "send_rate_hz must be positive; use 20 Hz.");
      send_rate_hz_ = 20.0;
    }
    if (baud_to_speed(baud_rate_) == 0) {
      RCLCPP_WARN(get_logger(), "Unsupported baud_rate %d; use 115200.", baud_rate_);
      baud_rate_ = 115200;
    }

    pose_sub_ = create_subscription<geometry_msgs::msg::Pose2D>(
        pose_topic_, 10,
        [this](const geometry_msgs::msg::Pose2D::SharedPtr msg) {
          if (std::isfinite(msg->x) && std::isfinite(msg->y)) {
            x_ = static_cast<float>(msg->x);
            y_ = static_cast<float>(msg->y);
            have_pose_ = true;
          }
        });
    camera_out_sub_ = create_subscription<std_msgs::msg::UInt8>(
        camera_out_topic_, 10,
        [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          if (manual_out_locked_) return;
          if (msg->data >= 1 && msg->data <= 4) {
            camera_out_ = msg->data;
            have_camera_out_ = true;
          } else {
            RCLCPP_WARN(get_logger(), "Ignore invalid camera OUT=%u; expected 1 to 4.", msg->data);
          }
        });
    manual_out_sub_ = create_subscription<std_msgs::msg::UInt8>(
        manual_out_topic_, 10,
        [this](const std_msgs::msg::UInt8::SharedPtr msg) {
          if (manual_out_locked_) return;
          if (msg->data >= 1 && msg->data <= 4) {
            manual_out_ = msg->data;
            manual_out_locked_ = true;
            RCLCPP_INFO(get_logger(), "Manual OUT=%u locked; ignore camera and subsequent manual OUT messages.",
                        msg->data);
          } else {
            RCLCPP_WARN(get_logger(), "Ignore invalid manual OUT=%u; expected 1 to 4.", msg->data);
          }
        });

    const auto period = std::chrono::duration<double>(1.0 / send_rate_hz_);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { send_frame(); });

    RCLCPP_INFO(get_logger(),
                "Serial sender: pose=%s, manual_out=%s, camera_out=%s, manual_latch=true, port=%s, baud=%d, rate=%.1f Hz, dry_run=%s",
                pose_topic_.c_str(), manual_out_topic_.c_str(), camera_out_topic_.c_str(),
                serial_port_.c_str(), baud_rate_, send_rate_hz_,
                dry_run_ ? "true" : "false");
  }

  ~SerialSenderNode() override {
    close_port();
  }

private:
  uint8_t byte_parameter(const std::string& name, int min, int max) {
    int value = get_parameter(name).as_int();
    if (value < min || value > max) {
      RCLCPP_WARN(get_logger(), "%s=%d is invalid; use %d.", name.c_str(), value, min);
      value = min;
    }
    return static_cast<uint8_t>(value);
  }

  std::array<uint8_t, FRAME_SIZE> make_frame() const {
    std::array<uint8_t, FRAME_SIZE> frame{};
    frame[0] = FRAME_HEAD_1;
    frame[1] = FRAME_HEAD_2;
    frame[2] = PAYLOAD_LEN;
    frame[3] = current_;
    frame[4] = next_;
    put_float_le(frame, 5, x_);
    put_float_le(frame, 9, y_);
    frame[13] = active_out();
    frame[14] = crc8(frame, crc_poly_, crc_init_);
    return frame;
  }

  uint8_t active_out() const {
    if (manual_out_locked_) return manual_out_;
    if (have_camera_out_) return camera_out_;
    return 0;
  }

  const char* active_out_source() const {
    if (manual_out_locked_) return "manual-locked";
    if (have_camera_out_) return "camera";
    return "none";
  }

  void report_tx(const std::array<uint8_t, FRAME_SIZE>& frame, const char* status) {
    const auto now = std::chrono::steady_clock::now();
    const char* source = active_out_source();
    if (frame[13] == last_reported_out_ && last_reported_source_ == source &&
        now - last_tx_report_ < std::chrono::seconds(2)) {
      return;
    }
    RCLCPP_INFO(get_logger(), "%s: OUT=%u source=%s, x=%.3f y=%.3f.",
                status, frame[13], source, x_, y_);
    last_reported_out_ = frame[13];
    last_reported_source_ = source;
    last_tx_report_ = now;
  }

  bool open_port() {
    if (fd_ >= 0) return true;
    fd_ = open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      log_open_error();
      return false;
    }

    termios options{};
    if (tcgetattr(fd_, &options) != 0) {
      RCLCPP_ERROR(get_logger(), "Cannot read serial settings for %s.", serial_port_.c_str());
      close_port();
      return false;
    }
    cfmakeraw(&options);
    const speed_t speed = baud_to_speed(baud_rate_);
    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);
    options.c_cflag |= CLOCAL | CREAD;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CRTSCTS;
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &options) != 0) {
      RCLCPP_ERROR(get_logger(), "Cannot configure serial port %s.", serial_port_.c_str());
      close_port();
      return false;
    }
    tcflush(fd_, TCIOFLUSH);
    RCLCPP_INFO(get_logger(), "Serial port connected: %s", serial_port_.c_str());
    return true;
  }

  void close_port() {
    if (fd_ >= 0) {
      close(fd_);
      fd_ = -1;
    }
  }

  void log_open_error() {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_open_error_ >= std::chrono::seconds(2)) {
      RCLCPP_WARN(get_logger(), "Cannot open %s; retrying.", serial_port_.c_str());
      last_open_error_ = now;
    }
  }

  void send_frame() {
    const auto frame = make_frame();
    if (dry_run_) {
      const auto now = std::chrono::steady_clock::now();
      if (now - last_dry_run_log_ >= std::chrono::seconds(1)) {
        RCLCPP_INFO(get_logger(), "TX x=%.3f y=%.3f out=%u pose=%s manual=%s camera=%s crc=0x%02X",
                    x_, y_, frame[13], have_pose_ ? "received" : "default-zero",
                    manual_out_locked_ ? "locked" : "none",
                    have_camera_out_ ? "received" : "none", frame[14]);
        last_dry_run_log_ = now;
      }
      return;
    }
    if (!open_port()) return;

    size_t sent = 0;
    while (sent < frame.size()) {
      const ssize_t written = write(fd_, frame.data() + sent, frame.size() - sent);
      if (written > 0) {
        sent += static_cast<size_t>(written);
        continue;
      }
      RCLCPP_WARN(get_logger(), "Serial write failed; reconnecting.");
      close_port();
      return;
    }
    report_tx(frame, "Serial frame accepted by port");
  }

  std::string pose_topic_;
  std::string camera_out_topic_;
  std::string manual_out_topic_;
  std::string serial_port_;
  int baud_rate_ = 115200;
  double send_rate_hz_ = 20.0;
  uint8_t current_ = 0;
  uint8_t next_ = 0;
  uint8_t camera_out_ = 0;
  uint8_t manual_out_ = 0;
  uint8_t crc_poly_ = 0x07;
  uint8_t crc_init_ = 0x00;
  bool dry_run_ = false;
  int fd_ = -1;
  float x_ = 0.0f;
  float y_ = 0.0f;
  bool have_pose_ = false;
  bool have_camera_out_ = false;
  bool manual_out_locked_ = false;
  std::chrono::steady_clock::time_point last_open_error_{};
  std::chrono::steady_clock::time_point last_dry_run_log_{};
  std::chrono::steady_clock::time_point last_tx_report_{};
  uint8_t last_reported_out_ = 255;
  std::string last_reported_source_;
  rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr pose_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr camera_out_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr manual_out_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SerialSenderNode>());
  rclcpp::shutdown();
  return 0;
}
