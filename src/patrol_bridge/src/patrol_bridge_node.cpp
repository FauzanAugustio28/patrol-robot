#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_srvs/srv/trigger.hpp"
#if __has_include("tf2_ros/transform_broadcaster.hpp")
#include "tf2_ros/transform_broadcaster.hpp"
#else
#include "tf2_ros/transform_broadcaster.h"
#endif

#include "patrol_bridge/protocol.hpp"
#include "patrol_bridge/udp.hpp"

using namespace std::chrono_literals;

namespace
{

namespace proto = patrol_bridge::proto;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr auto kLoopPeriod = 20ms;  // 50 Hz: feeds STM32 500ms failsafe & drains 20 Hz telemetry
constexpr auto kPulseHold = 300ms;  // firmware edge-detects R1/R2 and diag frames

bool isPositive(double v) noexcept {return std::isfinite(v) && v > 0.0;}

double wrapPi(double a) noexcept
{
  if (!std::isfinite(a)) {return 0.0;}
  a = std::remainder(a, 2.0 * kPi);
  return (a <= -kPi) ? (a + 2.0 * kPi) : a;
}

geometry_msgs::msg::Quaternion rpyToQuat(double r, double p, double y) noexcept
{
  const double cr = std::cos(r * 0.5), sr = std::sin(r * 0.5);
  const double cp = std::cos(p * 0.5), sp = std::sin(p * 0.5);
  const double cy = std::cos(y * 0.5), sy = std::sin(y * 0.5);
  geometry_msgs::msg::Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

}  // namespace

class PatrolBridge : public rclcpp::Node
{
public:
  PatrolBridge()
  : Node("patrol_bridge")
  {
    stm_ip_ = declare_parameter<std::string>("stm_ip", proto::kDefaultStmIp);
    cmd_port_ = declare_parameter<int>("cmd_port", proto::kDefaultCmdPort);
    const int telem_port = declare_parameter<int>("telem_port", proto::kDefaultTelemPort);
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.05);
    track_width_ = declare_parameter<double>("track_width", 0.30);
    counts_per_rev_ = declare_parameter<double>("counts_per_rev", 537.6);
    rpm_target_ = declare_parameter<double>("rpm_target", 100.0);
    cmd_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.5);
    use_imu_yaw_ = declare_parameter<bool>("use_imu_yaw", true);

    if (!isPositive(wheel_radius_) || !isPositive(track_width_) || !isPositive(counts_per_rev_) ||
      !isPositive(rpm_target_) || !isPositive(cmd_timeout_))
    {
      RCLCPP_FATAL(get_logger(), "Parameter kinematika/timeout harus > 0");
      throw std::invalid_argument("invalid kinematics parameter");
    }
    if (cmd_port_ < 1 || cmd_port_ > 65535 || telem_port < 1 || telem_port > 65535) {
      RCLCPP_FATAL(get_logger(), "Port UDP harus 1..65535");
      throw std::invalid_argument("invalid UDP port");
    }
    if (!patrol_bridge::UdpSocket::resolveIpv4(
        stm_ip_.c_str(), static_cast<uint16_t>(cmd_port_), stm_addr_))
    {
      RCLCPP_FATAL(get_logger(), "IP STM32 tidak valid: %s", stm_ip_.c_str());
      throw std::invalid_argument("invalid stm_ip");
    }
    if (!sock_.open(static_cast<uint16_t>(telem_port))) {
      RCLCPP_FATAL(get_logger(), "Gagal membuka UDP port %d (port sedang dipakai?)", telem_port);
      throw std::runtime_error("udp open failed");
    }

    v_max_ = rpm_target_ * 2.0 * kPi * wheel_radius_ / 60.0;

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 20);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    rpm_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("wheel_rpm", 20);
    cur_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("patrol/current", 20);
    flags_pub_ = create_publisher<std_msgs::msg::UInt8>("patrol/flags", 20);
    mode_pub_ = create_publisher<std_msgs::msg::UInt8>("patrol/mode", 20);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!std::isfinite(m->linear.x) || !std::isfinite(m->angular.z)) {return;}
        lin_ = m->linear.x; ang_ = m->angular.z;
        last_cmd_ = SteadyClock::now(); have_cmd_ = true;
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 500, "[SUB /cmd_vel] lin=%.2f m/s, ang=%.2f rad/s",
          lin_, ang_);
      });

    diag_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "patrol/diag", 10, [this](std_msgs::msg::UInt8::ConstSharedPtr m) {
        diag_ = m->data; last_diag_ = SteadyClock::now(); have_diag_ = true;
      });

    auto makeModeSrv = [this](const char * name, SteadyClock::time_point & until, const char * msg)
      {
        return create_service<std_srvs::srv::Trigger>(
          name, [&until, msg](
            const std_srvs::srv::Trigger::Request::SharedPtr,
            std_srvs::srv::Trigger::Response::SharedPtr res) {
            until = SteadyClock::now() + kPulseHold;
            res->success = true; res->message = msg;
          });
      };
    auto_srv_ = makeModeSrv(
      "patrol/set_auto", auto_until_,
      "BTN_AUTO dikirim; cek patrol/mode (AUTO butuh IMU OK & tidak miring)");
    manual_srv_ = makeModeSrv("patrol/set_manual", manual_until_, "BTN_MANUAL dikirim");

    loop_timer_ = create_wall_timer(kLoopPeriod, [this]() {sendCmd(); pollTelem();});

    RCLCPP_INFO(
      get_logger(), "Patrol Bridge aktif -> STM32 %s:%d | telem UDP %d (50 Hz)",
      stm_ip_.c_str(), cmd_port_, telem_port);
  }

  ~PatrolBridge() override {sendPacket(0, 0, 0, 0, false); sock_.close();}

private:
  using SteadyClock = std::chrono::steady_clock;

  void sendPacket(int16_t v, int16_t w, uint8_t diag, uint8_t btn, bool track_link = true)
  {
    proto::CmdPacket pkt{proto::kCmdMagic0, proto::kCmdMagic1, seq_++, v, w, diag, btn, 0};
    pkt.chk = proto::xorChecksum(&pkt, sizeof(pkt) - 1U);
    const bool ok = sock_.sendTo(stm_addr_, &pkt, sizeof(pkt));
    if (!track_link) {return;}
    if (!ok && tx_ok_) {
      RCLCPP_WARN(
        get_logger(), "Gagal mengirim UDP CmdPacket ke %s:%d (cek kabel/IP Ethernet)",
        stm_ip_.c_str(), cmd_port_);
    } else if (ok && !tx_ok_) {
      RCLCPP_INFO(get_logger(), "Pengiriman UDP ke %s:%d pulih", stm_ip_.c_str(), cmd_port_);
    }
    tx_ok_ = ok;
  }

  void sendCmd()
  {
    const auto now = SteadyClock::now();
    const bool fresh =
      have_cmd_ && std::chrono::duration<double>(now - last_cmd_).count() < cmd_timeout_;
    const double vn = std::clamp((fresh ? lin_ : 0.0) / v_max_, -1.0, 1.0);
    const double wn = std::clamp((fresh ? ang_ : 0.0) * track_width_ / (2.0 * v_max_), -1.0, 1.0);
    const uint8_t diag = (have_diag_ && (now - last_diag_) < kPulseHold) ? diag_ : 0U;
    const uint8_t btn = (now < manual_until_ ? proto::kBtnManual : 0U) |
      (now < auto_until_ ? proto::kBtnAuto : 0U);
    sendPacket(
      static_cast<int16_t>(std::lround(vn * 1000.0)),
      static_cast<int16_t>(std::lround(wn * 1000.0)), diag, btn);
  }

  void pollTelem()
  {
    std::array<uint8_t, 128> buf{};
    for (int iter = 0; iter < 32; ++iter) {
      const int n = sock_.recv(buf.data(), buf.size());
      if (n <= 0) {break;}
      if (n != static_cast<int>(sizeof(proto::TelemPacket))) {continue;}
      proto::TelemPacket t{};
      std::memcpy(&t, buf.data(), sizeof(t));
      if (t.magic0 != proto::kTelemMagic0 || t.magic1 != proto::kTelemMagic1 ||
        t.chk != proto::xorChecksum(&t, sizeof(t) - 1U)) {continue;}
      handleTelem(t);
    }
  }

  void handleTelem(const proto::TelemPacket & t)
  {
    const bool imu_ok = (t.flags & proto::kFlagImuOk) != 0;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "[TELEM] Mode=%s | RPM=[%.1f, %.1f, %.1f, %.1f] | IMU=%s",
      (t.mode == proto::kModeAuto ? "AUTO" : "MANUAL"),
      t.rpm10[0] * 0.1, t.rpm10[1] * 0.1, t.rpm10[2] * 0.1, t.rpm10[3] * 0.1,
      (imu_ok ? "OK" : "TIDAK OK"));

    const auto stamp = this->now();
    const double yaw_ros = imu_ok ? publishImu(t, stamp) : 0.0;
    publishOdom(t, stamp, imu_ok, yaw_ros);
    publishTelemetryAux(t);
  }

  double publishImu(const proto::TelemPacket & t, const rclcpp::Time & stamp)
  {
    // Firmware compass heading is CW from North; ROS REP-103 yaw is CCW from East.
    const double yaw_ros = wrapPi(kPi * 0.5 - t.heading_cdeg * 0.01 * kDeg2Rad);
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "imu_link";
    msg.orientation = rpyToQuat(t.roll_cdeg * 0.01 * kDeg2Rad, t.pitch_cdeg * 0.01 * kDeg2Rad,
        yaw_ros);
    msg.angular_velocity.z = t.gz_dps10 * 0.1 * kDeg2Rad;
    msg.linear_acceleration.x = t.ax_cmps2 * 0.01;
    msg.linear_acceleration.y = t.ay_cmps2 * 0.01;
    for (int i : {0, 4, 8}) {
      msg.orientation_covariance[i] = 0.01;
      msg.angular_velocity_covariance[i] = 0.01;
      msg.linear_acceleration_covariance[i] = 0.1;
    }
    imu_pub_->publish(msg);
    return yaw_ros;
  }

  void publishOdom(
    const proto::TelemPacket & t, const rclcpp::Time & stamp, bool imu_ok, double yaw_ros)
  {
    const auto syncBaseline = [&]() {
        for (size_t i = 0; i < 4; ++i) {prev_enc_[i] = t.enc[i];}
        prev_tick_ms_ = t.tick_ms;
      };
    if (!have_prev_) {syncBaseline(); have_prev_ = true; return;}

    // Use STM32 hardware tick_ms so odometry dt is immune to host jitter/bursts.
    const uint32_t dt_ms = static_cast<uint32_t>(t.tick_ms - prev_tick_ms_);
    if (dt_ms > 5000U) {syncBaseline(); return;}  // reboot or >5s gap: resync without jumping pose
    if (dt_ms == 0U) {return;}

    const double dt = static_cast<double>(dt_ms) * 0.001;
    const double m_per_tick = 2.0 * kPi * wheel_radius_ / counts_per_rev_;
    std::array<int32_t, 4> d{};
    for (size_t i = 0; i < 4; ++i) {
      d[i] = static_cast<int32_t>(
        static_cast<uint32_t>(t.enc[i]) - static_cast<uint32_t>(prev_enc_[i]));
    }
    syncBaseline();

    const double dl = 0.5 * (d[0] + d[1]) * m_per_tick;
    const double dr = 0.5 * (d[2] + d[3]) * m_per_tick;
    const double ds = 0.5 * (dl + dr);
    const double dyaw = (dr - dl) / track_width_;
    yaw_ = (use_imu_yaw_ && imu_ok) ? yaw_ros : wrapPi(yaw_ + dyaw);
    const double wz = (use_imu_yaw_ && imu_ok) ? (t.gz_dps10 * 0.1 * kDeg2Rad) : (dyaw / dt);
    x_ += ds * std::cos(yaw_);
    y_ += ds * std::sin(yaw_);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation = rpyToQuat(0.0, 0.0, yaw_);
    odom.twist.twist.linear.x = ds / dt;
    odom.twist.twist.angular.z = wz;
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.rotation = odom.pose.pose.orientation;
    tf_->sendTransform(tf);
  }

  void publishTelemetryAux(const proto::TelemPacket & t)
  {
    std_msgs::msg::Float32MultiArray arr;
    arr.data = {t.rpm10[0] * 0.1f, t.rpm10[1] * 0.1f, t.rpm10[2] * 0.1f, t.rpm10[3] * 0.1f};
    rpm_pub_->publish(arr);
    if ((t.flags & proto::kFlagAcsOk) != 0) {
      arr.data = {t.acs_cA[0] * 0.01f, t.acs_cA[1] * 0.01f};
      cur_pub_->publish(arr);
    }
    std_msgs::msg::UInt8 b;
    b.data = t.flags; flags_pub_->publish(b);
    b.data = t.mode; mode_pub_->publish(b);
  }

  patrol_bridge::UdpSocket sock_;
  std::string stm_ip_;
  int cmd_port_ = proto::kDefaultCmdPort;
  sockaddr_in stm_addr_{};
  double wheel_radius_ = 0.05, track_width_ = 0.30, counts_per_rev_ = 537.6;
  double rpm_target_ = 100.0, cmd_timeout_ = 0.5, v_max_ = 0.0;
  bool use_imu_yaw_ = true, have_cmd_ = false, have_diag_ = false, tx_ok_ = true,
    have_prev_ = false;
  double lin_ = 0.0, ang_ = 0.0, x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  uint8_t seq_ = 0, diag_ = 0;
  SteadyClock::time_point last_cmd_{}, last_diag_{}, auto_until_{}, manual_until_{};
  std::array<int32_t, 4> prev_enc_{};
  uint32_t prev_tick_ms_ = 0;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_pub_, cur_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr flags_pub_, mode_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr diag_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr auto_srv_, manual_srv_;
  rclcpp::TimerBase::SharedPtr loop_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolBridge>());
  rclcpp::shutdown();
  return 0;
}
