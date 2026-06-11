#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

namespace
{

constexpr double kPi = 3.14159265358979323846;

speed_t baud_to_termios(int baud_rate)
{
  switch (baud_rate) {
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
      return 0;
  }
}

std::string bytes_to_hex(const uint8_t * data, ssize_t length)
{
  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (ssize_t i = 0; i < length; ++i) {
    if (i > 0) {
      oss << ' ';
    }
    oss << std::setw(2) << static_cast<int>(data[i]);
  }
  return oss.str();
}

std::string bytes_to_hex(const std::vector<uint8_t> & data)
{
  return bytes_to_hex(data.data(), static_cast<ssize_t>(data.size()));
}

// CRC16 查表数组，原样移植自 stm32_communication.py。
static constexpr std::array<uint8_t, 256> auchcrchi = {
  0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
  0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
  0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
  0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
  0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
  0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
  0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
  0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
  0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
  0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
  0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
  0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
  0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
  0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
  0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
  0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40
};

static constexpr std::array<uint8_t, 256> auchcrclo = {
  0x00, 0xC0, 0xC1, 0x01, 0xC3, 0x03, 0x02, 0xC2, 0xC6, 0x06, 0x07, 0xC7, 0x05, 0xC5, 0xC4, 0x04,
  0xCC, 0x0C, 0x0D, 0xCD, 0x0F, 0xCF, 0xCE, 0x0E, 0x0A, 0xCA, 0xCB, 0x0B, 0xC9, 0x09, 0x08, 0xC8,
  0xD8, 0x18, 0x19, 0xD9, 0x1B, 0xDB, 0xDA, 0x1A, 0x1E, 0xDE, 0xDF, 0x1F, 0xDD, 0x1D, 0x1C, 0xDC,
  0x14, 0xD4, 0xD5, 0x15, 0xD7, 0x17, 0x16, 0xD6, 0xD2, 0x12, 0x13, 0xD3, 0x11, 0xD1, 0xD0, 0x10,
  0xF0, 0x30, 0x31, 0xF1, 0x33, 0xF3, 0xF2, 0x32, 0x36, 0xF6, 0xF7, 0x37, 0xF5, 0x35, 0x34, 0xF4,
  0x3C, 0xFC, 0xFD, 0x3D, 0xFF, 0x3F, 0x3E, 0xFE, 0xFA, 0x3A, 0x3B, 0xFB, 0x39, 0xF9, 0xF8, 0x38,
  0x28, 0xE8, 0xE9, 0x29, 0xEB, 0x2B, 0x2A, 0xEA, 0xEE, 0x2E, 0x2F, 0xEF, 0x2D, 0xED, 0xEC, 0x2C,
  0xE4, 0x24, 0x25, 0xE5, 0x27, 0xE7, 0xE6, 0x26, 0x22, 0xE2, 0xE3, 0x23, 0xE1, 0x21, 0x20, 0xE0,
  0xA0, 0x60, 0x61, 0xA1, 0x63, 0xA3, 0xA2, 0x62, 0x66, 0xA6, 0xA7, 0x67, 0xA5, 0x65, 0x64, 0xA4,
  0x6C, 0xAC, 0xAD, 0x6D, 0xAF, 0x6F, 0x6E, 0xAE, 0xAA, 0x6A, 0x6B, 0xAB, 0x69, 0xA9, 0xA8, 0x68,
  0x78, 0xB8, 0xB9, 0x79, 0xBB, 0x7B, 0x7A, 0xBA, 0xBE, 0x7E, 0x7F, 0xBF, 0x7D, 0xBD, 0xBC, 0x7C,
  0xB4, 0x74, 0x75, 0xB5, 0x77, 0xB7, 0xB6, 0x76, 0x72, 0xB2, 0xB3, 0x73, 0xB1, 0x71, 0x70, 0xB0,
  0x50, 0x90, 0x91, 0x51, 0x93, 0x53, 0x52, 0x92, 0x96, 0x56, 0x57, 0x97, 0x55, 0x95, 0x94, 0x54,
  0x9C, 0x5C, 0x5D, 0x9D, 0x5F, 0x9F, 0x9E, 0x5E, 0x5A, 0x9A, 0x9B, 0x5B, 0x99, 0x59, 0x58, 0x98,
  0x88, 0x48, 0x49, 0x89, 0x4B, 0x8B, 0x8A, 0x4A, 0x4E, 0x8E, 0x8F, 0x4F, 0x8D, 0x4D, 0x4C, 0x8C,
  0x44, 0x84, 0x85, 0x45, 0x87, 0x47, 0x46, 0x86, 0x82, 0x42, 0x43, 0x83, 0x41, 0x81, 0x80, 0x40
};

uint16_t crc16_stm32(const std::vector<uint8_t> & data, size_t length)
{
  uint8_t crchi = 0xFF;
  uint8_t crclo = 0xFF;
  for (size_t i = 0; i < length; ++i) {
    const uint8_t uindex = crchi ^ data[i];
    crchi = crclo ^ auchcrchi[uindex];
    crclo = auchcrclo[uindex];
  }
  return (static_cast<uint16_t>(crchi) << 8) | crclo;
}

double deg_to_rad(double degrees)
{
  return degrees * kPi / 180.0;
}

double normalize_angle(double radians)
{
  while (radians > kPi) {
    radians -= 2.0 * kPi;
  }
  while (radians < -kPi) {
    radians += 2.0 * kPi;
  }
  return radians;
}

geometry_msgs::msg::Quaternion quaternion_from_rpy(double roll, double pitch, double yaw)
{
  geometry_msgs::msg::Quaternion q;

  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);

  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

}  // namespace

struct UsvFrameData
{
  double speed {};
  double direction {};
  double latitude {};
  double longitude {};
  double yaw {};
  double motor_l {};
  double motor_r {};
  double battery_voltage {};
  int setpos_k {};
  double x_e_abs {};
  double y_e_abs {};
  int hour {};
  int minute {};
  int second {};
  double output_surge {};
  double output_yaw {};
  double motor_cq_from_chip1 {};
  double motor_ch_from_chip1 {};
  double pitch {};
  double roll {};
};

class SerialReceiverNode : public rclcpp::Node
{
public:
  SerialReceiverNode()
  : Node("serial_receiver")
  {
    device_ = declare_parameter<std::string>("device", "/dev/ttyTHS1");
    baud_rate_ = declare_parameter<int>("baud_rate", 115200);
    read_chunk_size_ = declare_parameter<int>("read_chunk_size", 256);
    poll_interval_ms_ = declare_parameter<int>("poll_interval_ms", 20);
    log_raw_rx_ = declare_parameter<bool>("log_raw_rx", false);
    log_parsed_data_ = declare_parameter<bool>("log_parsed_data", true);
    publish_standard_msgs_ = declare_parameter<bool>("publish_standard_msgs", true);
    compass_heading_to_ros_yaw_ = declare_parameter<bool>("compass_heading_to_ros_yaw", true);
    gps_topic_ = declare_parameter<std::string>("gps_topic", "/usv/gps/fix");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/usv/imu/data");
    twist_topic_ = declare_parameter<std::string>("twist_topic", "/usv/twist");
    gps_frame_id_ = declare_parameter<std::string>("gps_frame_id", "gps_link");
    imu_frame_id_ = declare_parameter<std::string>("imu_frame_id", "imu_link");
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_link");
    gps_position_variance_ = declare_parameter<double>("gps_position_variance", 25.0);
    orientation_variance_ = declare_parameter<double>("orientation_variance", 0.05);

    read_chunk_size_ = std::clamp(read_chunk_size_, 1, 4096);
    poll_interval_ms_ = std::clamp(poll_interval_ms_, 1, 1000);

    if (publish_standard_msgs_) {
      gps_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(gps_topic_, 10);
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 10);
      twist_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(twist_topic_, 10);
    }

    open_serial();

    timer_ = create_wall_timer(
      std::chrono::milliseconds(poll_interval_ms_),
      std::bind(&SerialReceiverNode::read_serial, this));
  }

  ~SerialReceiverNode() override
  {
    if (fd_ >= 0) {
      if (has_old_termios_) {
        tcsetattr(fd_, TCSANOW, &old_termios_);
      }
      close(fd_);
    }
  }

private:
  void open_serial()
  {
    const speed_t speed = baud_to_termios(baud_rate_);
    if (speed == 0) {
      throw std::runtime_error("unsupported baud_rate: " + std::to_string(baud_rate_));
    }

    fd_ = open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error("failed to open " + device_ + ": " + strerror(errno));
    }

    if (tcgetattr(fd_, &old_termios_) == 0) {
      has_old_termios_ = true;
    }

    termios options {};
    if (tcgetattr(fd_, &options) != 0) {
      throw std::runtime_error("failed to get serial attributes: " + std::string(strerror(errno)));
    }

    cfmakeraw(&options);
    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);

    options.c_cflag |= CLOCAL | CREAD;
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    options.c_cflag &= ~CRTSCTS;

    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 1;

    if (tcsetattr(fd_, TCSANOW, &options) != 0) {
      throw std::runtime_error("failed to set serial attributes: " + std::string(strerror(errno)));
    }

    tcflush(fd_, TCIFLUSH);

    RCLCPP_INFO(
      get_logger(), "Listening on %s at %d baud", device_.c_str(), baud_rate_);
  }

  void read_serial()
  {
    if (fd_ < 0) {
      return;
    }

    std::vector<uint8_t> buffer(static_cast<size_t>(read_chunk_size_));

    while (rclcpp::ok()) {
      const ssize_t n = read(fd_, buffer.data(), buffer.size());
      if (n > 0) {
        if (log_raw_rx_) {
          RCLCPP_INFO(get_logger(), "RX %zd bytes: %s", n, bytes_to_hex(buffer.data(), n).c_str());
        }
        append_to_receive_buffer(buffer.data(), static_cast<size_t>(n));
        parse_frames();
        continue;
      }

      if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      }

      RCLCPP_WARN(get_logger(), "serial read failed: %s", strerror(errno));
      break;
    }
  }

  void append_to_receive_buffer(const uint8_t * data, size_t length)
  {
    for (size_t i = 0; i < length; ++i) {
      if (receive_buffer_.size() >= receive_buffer_max_size_) {
        receive_buffer_.pop_front();
      }
      receive_buffer_.push_back(data[i]);
    }
  }

  void parse_frames()
  {
    while (receive_buffer_.size() >= frame_length_) {
      const auto header_iter = std::search(
        receive_buffer_.begin(), receive_buffer_.end(),
        frame_header_.begin(), frame_header_.end());

      if (header_iter == receive_buffer_.end()) {
        receive_buffer_.pop_front();
        continue;
      }

      const size_t header_index = static_cast<size_t>(
        std::distance(receive_buffer_.begin(), header_iter));
      if (header_index + frame_length_ > receive_buffer_.size()) {
        break;
      }

      std::vector<uint8_t> frame;
      frame.reserve(frame_length_);
      auto frame_iter = receive_buffer_.begin();
      std::advance(frame_iter, static_cast<long>(header_index));
      for (size_t i = 0; i < frame_length_; ++i, ++frame_iter) {
        frame.push_back(*frame_iter);
      }

      const uint16_t received_crc =
        (static_cast<uint16_t>(frame[52]) << 8) | static_cast<uint16_t>(frame[53]);
      const uint16_t calculated_crc = crc16_stm32(frame, crc_calc_range_);

      if (received_crc == calculated_crc) {
        parse_data_fields(frame);
        for (size_t i = 0; i < header_index + frame_length_; ++i) {
          receive_buffer_.pop_front();
        }
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "CRC check failed: received=%04X calculated=%04X candidate=%s",
          received_crc, calculated_crc, bytes_to_hex(frame).c_str());
        receive_buffer_.pop_front();
      }
    }
  }

  void parse_data_fields(const std::vector<uint8_t> & frame)
  {
    const UsvFrameData data = parse_usv_frame(frame);

    if (publish_standard_msgs_) {
      publish_standard_msgs(data);
    }

    if (log_parsed_data_) {
      // SLAM 使用速度、全局位置和姿态；STM32 的 heading 在这里作为 yaw 来源。
      RCLCPP_INFO(
        get_logger(),
        "SLAM data | speed=%.2f lat=%.8f lon=%.8f yaw=%.2f roll=%.2f pitch=%.2f",
        data.speed, data.latitude, data.longitude, data.yaw, data.roll, data.pitch);
    }
  }

  UsvFrameData parse_usv_frame(const std::vector<uint8_t> & frame) const
  {
    UsvFrameData data;

    data.speed = frame[3] + frame[4] / 100.0;
    data.direction = frame[5] * 10.0 + frame[6] / 10.0;
    data.latitude = frame[7] * 100.0 + frame[8] + frame[9] / 100.0 +
      frame[10] / 10000.0 + frame[11] / 1000000.0 + frame[12] / 100000000.0;
    data.longitude = frame[13] * 100.0 + frame[14] + frame[15] / 100.0 +
      frame[16] / 10000.0 + frame[17] / 1000000.0 + frame[18] / 100000000.0;
    data.yaw = frame[19] * 100.0 + frame[20] + frame[21] / 100.0;
    data.motor_l = frame[22] * 100.0 + frame[23];
    data.motor_r = frame[24] * 100.0 + frame[25];
    data.battery_voltage = frame[26] + frame[27] / 100.0;
    data.setpos_k = frame[28];
    data.x_e_abs = frame[29] + frame[30] / 100.0;
    data.y_e_abs = frame[31] + frame[32] / 100.0;
    data.hour = frame[33];
    data.minute = frame[34];
    data.second = frame[35];
    data.output_surge = frame[36] * 100.0 + frame[37] + frame[38] / 100.0 - 1400.0;
    data.output_yaw = frame[39] * 100.0 + frame[40] + frame[41] / 100.0 - 1400.0;
    data.motor_cq_from_chip1 = frame[42] * 100.0 + frame[43];
    data.motor_ch_from_chip1 = frame[44] * 100.0 + frame[45];
    data.pitch = frame[46] * 100.0 + frame[47] + frame[48] / 100.0 - 180.0;
    data.roll = frame[49] * 100.0 + frame[50] + frame[51] / 100.0 - 180.0;

    return data;
  }

  void publish_standard_msgs(const UsvFrameData & data)
  {
    const rclcpp::Time stamp = now();
    const double yaw_rad = heading_degrees_to_ros_yaw_rad(data.yaw);

    sensor_msgs::msg::NavSatFix gps_msg;
    gps_msg.header.stamp = stamp;
    gps_msg.header.frame_id = gps_frame_id_;
    gps_msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    gps_msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    gps_msg.latitude = data.latitude;
    gps_msg.longitude = data.longitude;
    gps_msg.altitude = 0.0;
    gps_msg.position_covariance[0] = gps_position_variance_;
    gps_msg.position_covariance[4] = gps_position_variance_;
    gps_msg.position_covariance[8] = gps_position_variance_;
    gps_msg.position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    gps_pub_->publish(gps_msg);

    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = stamp;
    imu_msg.header.frame_id = imu_frame_id_;
    imu_msg.orientation = quaternion_from_rpy(
      deg_to_rad(data.roll), deg_to_rad(data.pitch), yaw_rad);
    imu_msg.orientation_covariance[0] = orientation_variance_;
    imu_msg.orientation_covariance[4] = orientation_variance_;
    imu_msg.orientation_covariance[8] = orientation_variance_;
    imu_msg.angular_velocity_covariance[0] = -1.0;
    imu_msg.linear_acceleration_covariance[0] = -1.0;
    imu_pub_->publish(imu_msg);

    geometry_msgs::msg::TwistWithCovarianceStamped twist_msg;
    twist_msg.header.stamp = stamp;
    twist_msg.header.frame_id = base_frame_id_;
    twist_msg.twist.twist.linear.x = data.speed;
    twist_msg.twist.covariance[0] = 0.25;
    twist_msg.twist.covariance[7] = 1000.0;
    twist_msg.twist.covariance[14] = 1000.0;
    twist_msg.twist.covariance[21] = 1000.0;
    twist_msg.twist.covariance[28] = 1000.0;
    twist_msg.twist.covariance[35] = 1000.0;
    twist_pub_->publish(twist_msg);
  }

  double heading_degrees_to_ros_yaw_rad(double heading_degrees) const
  {
    const double yaw_degrees = compass_heading_to_ros_yaw_ ?
      90.0 - heading_degrees : heading_degrees;
    return normalize_angle(deg_to_rad(yaw_degrees));
  }

  std::string device_;
  int baud_rate_ {};
  int read_chunk_size_ {};
  int poll_interval_ms_ {};
  bool log_raw_rx_ {false};
  bool log_parsed_data_ {true};
  bool publish_standard_msgs_ {true};
  bool compass_heading_to_ros_yaw_ {true};
  std::string gps_topic_;
  std::string imu_topic_;
  std::string twist_topic_;
  std::string gps_frame_id_;
  std::string imu_frame_id_;
  std::string base_frame_id_;
  double gps_position_variance_ {25.0};
  double orientation_variance_ {0.05};
  int fd_ {-1};
  bool has_old_termios_ {false};
  termios old_termios_ {};
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_pub_;
  std::deque<uint8_t> receive_buffer_;
  static constexpr size_t receive_buffer_max_size_ = 4096;
  static constexpr std::array<uint8_t, 3> frame_header_ = {0xE5, 0xE6, 0xE7};
  static constexpr size_t frame_length_ = 54;
  static constexpr size_t crc_calc_range_ = 52;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<SerialReceiverNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("serial_receiver"), "%s", e.what());
  }

  rclcpp::shutdown();
  return 0;
}
