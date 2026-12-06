// Copyright 2026 Patrol Robot Workspace
// Lightweight non-RTK GPS serial driver (pure C++17 POSIX termios + NMEA/UBX parser).

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"

#include "patrol_bridge/gps_parser.hpp"

namespace
{

speed_t toTermiosBaud(int baudrate) noexcept
{
  switch (baudrate) {
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
    default: return B0;
  }
}

int openSerialPort(const std::string & port, int baudrate, std::string & err_msg)
{
  const speed_t speed = toTermiosBaud(baudrate);
  if (speed == B0) {
    err_msg = "Baudrate serial tidak didukung: " + std::to_string(baudrate);
    return -1;
  }

  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    err_msg = "Gagal membuka port serial " + port + ": " + std::strerror(errno);
    return -1;
  }

  struct termios tty{};
  if (::tcgetattr(fd, &tty) != 0) {
    err_msg = "tcgetattr gagal pada " + port + ": " + std::strerror(errno);
    ::close(fd);
    return -1;
  }

  ::cfmakeraw(&tty);
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
    err_msg = "tcsetattr gagal pada " + port + ": " + std::strerror(errno);
    ::close(fd);
    return -1;
  }
  ::tcflush(fd, TCIFLUSH);
  return fd;
}

}  // namespace

class PatrolGpsDriverNode : public rclcpp::Node
{
public:
  PatrolGpsDriverNode()
  : Node("patrol_gps_driver")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    baudrate_ = declare_parameter<int>("baudrate", 9600);
    frame_id_ = declare_parameter<std::string>("frame_id", "gps_link");
    const auto fix_topic = declare_parameter<std::string>("gps_fix_topic", "/gps/fix");
    const auto hdop_topic = declare_parameter<std::string>("gps_hdop_topic", "/gps/hdop");
    const auto sat_topic = declare_parameter<std::string>("gps_satellites_topic",
      "/gps/satellites");

    patrol_bridge::GpsFilterConfig filter_cfg;
    filter_cfg.min_fix_quality = declare_parameter<int>("min_fix_quality", 1);
    filter_cfg.min_satellites = declare_parameter<int>("min_satellites", 6);
    filter_cfg.max_hdop = declare_parameter<double>("max_hdop", 5.0);

    hdop_scale_m_ = declare_parameter<double>("hdop_scale_m", 1.5);
    min_std_m_ = declare_parameter<double>("min_std_m", 1.5);
    reconnect_sec_ = declare_parameter<double>("reconnect_sec", 2.0);

    if (port_.empty() || toTermiosBaud(baudrate_) == B0 || !filter_cfg.isValid() ||
      !std::isfinite(hdop_scale_m_) || hdop_scale_m_ <= 0.0 ||
      !std::isfinite(min_std_m_) || min_std_m_ <= 0.0 ||
      !std::isfinite(reconnect_sec_) || reconnect_sec_ <= 0.0)
    {
      RCLCPP_FATAL(get_logger(), "Parameter konfigurasi patrol_gps_driver tidak valid");
      throw std::invalid_argument("Invalid patrol_gps_driver parameters");
    }

    parser_ = patrol_bridge::GpsStreamParser(filter_cfg);
    fix_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(fix_topic, 10);
    hdop_pub_ = create_publisher<std_msgs::msg::Float32>(hdop_topic, 10);
    sat_pub_ = create_publisher<std_msgs::msg::Int32>(sat_topic, 10);

    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {onPoll();});
    RCLCPP_INFO(
      get_logger(),
      "Patrol GPS Driver aktif (port=%s, baud=%d, min_sat=%d, max_hdop=%.2f) -> %s, %s, %s",
      port_.c_str(), baudrate_, filter_cfg.min_satellites, filter_cfg.max_hdop,
      fix_topic.c_str(), hdop_topic.c_str(), sat_topic.c_str());
  }

  ~PatrolGpsDriverNode() override
  {
    closePort();
  }

private:
  void closePort() noexcept
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  void tryConnect()
  {
    const auto now = std::chrono::steady_clock::now();
    if (has_retry_ &&
      std::chrono::duration<double>(now - last_retry_).count() < reconnect_sec_)
    {
      return;
    }
    has_retry_ = true;
    last_retry_ = now;

    std::string err_msg;
    fd_ = openSerialPort(port_, baudrate_, err_msg);
    if (fd_ < 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "%s (mencoba ulang tiap %.1fs)",
        err_msg.c_str(), reconnect_sec_);
      return;
    }
    RCLCPP_INFO(get_logger(), "GPS serial terhubung: %s @ %d baud", port_.c_str(), baudrate_);
  }

  void publishFix(const patrol_bridge::GpsParsedFix & fix)
  {
    const auto stamp = get_clock()->now();

    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    msg.latitude = fix.lat_deg;
    msg.longitude = fix.lon_deg;
    msg.altitude = fix.alt_m;

    const double h_sigma = (fix.h_acc_m > 0.0) ?
      std::max(min_std_m_, fix.h_acc_m) :
      std::max(min_std_m_, fix.hdop * hdop_scale_m_);
    const double v_sigma = (fix.v_acc_m > 0.0) ?
      std::max(min_std_m_, fix.v_acc_m) : (2.0 * h_sigma);
    msg.position_covariance[0] = h_sigma * h_sigma;
    msg.position_covariance[4] = h_sigma * h_sigma;
    msg.position_covariance[8] = v_sigma * v_sigma;
    msg.position_covariance_type = (fix.h_acc_m > 0.0) ?
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN :
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    fix_pub_->publish(msg);

    std_msgs::msg::Float32 hdop_msg;
    hdop_msg.data = static_cast<float>(fix.hdop);
    hdop_pub_->publish(hdop_msg);

    std_msgs::msg::Int32 sat_msg;
    sat_msg.data = fix.satellites;
    sat_pub_->publish(sat_msg);
  }

  void onPoll()
  {
    if (fd_ < 0) {
      tryConnect();
      return;
    }

    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int ret = ::poll(&pfd, 1, 0);
    if (ret < 0) {
      if (errno == EINTR) {return;}
      RCLCPP_WARN(get_logger(), "Poll GPS serial error (%s), menutup port", std::strerror(errno));
      closePort();
      return;
    }
    if (ret == 0) {return;}
    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      RCLCPP_WARN(get_logger(), "Perangkat GPS serial terputus (%s)", port_.c_str());
      closePort();
      return;
    }

    uint8_t buf[512];
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n > 0) {
      parser_.feed(buf, static_cast<size_t>(n), [this](const patrol_bridge::GpsParsedFix & fix) {
          publishFix(fix);
        });
    } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
      RCLCPP_WARN(get_logger(), "Baca GPS serial gagal/terputus (%s)", port_.c_str());
      closePort();
    }
  }

  std::string port_, frame_id_;
  int baudrate_ = 9600;
  double hdop_scale_m_ = 1.5, min_std_m_ = 1.5, reconnect_sec_ = 2.0;
  int fd_ = -1;
  bool has_retry_ = false;
  std::chrono::steady_clock::time_point last_retry_{};

  patrol_bridge::GpsStreamParser parser_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr hdop_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr sat_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PatrolGpsDriverNode>());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "[patrol_gps_driver] Fatal: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
