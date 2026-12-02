#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "patrol_bridge/protocol.h"
#include "patrol_bridge/udp.h"

using namespace std::chrono_literals;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;

double wrapPi(double a)
{
  if (!std::isfinite(a)) { return 0.0; }
  a = std::remainder(a, 2.0 * kPi);
  return (a <= -kPi) ? (a + 2.0 * kPi) : a;
}

void rpyToQuat(double r, double p, double y, double &qx, double &qy, double &qz, double &qw)
{
  const double cr = std::cos(r * 0.5), sr = std::sin(r * 0.5);
  const double cp = std::cos(p * 0.5), sp = std::sin(p * 0.5);
  const double cy = std::cos(y * 0.5), sy = std::sin(y * 0.5);
  qw = cr * cp * cy + sr * sp * sy;
  qx = sr * cp * cy - cr * sp * sy;
  qy = cr * sp * cy + sr * cp * sy;
  qz = cr * cp * sy - sr * sp * cy;
}

} // namespace

class PatrolBridge : public rclcpp::Node
{
public:
  PatrolBridge() : Node("patrol_bridge")
  {
    stm_ip_         = declare_parameter<std::string>("stm_ip", "192.168.0.50");
    cmd_port_       = declare_parameter<int>("cmd_port", 5000);
    const int telem = declare_parameter<int>("telem_port", 5001);
    wheel_radius_   = declare_parameter<double>("wheel_radius", 0.05);     // GANTI: radius roda (m), tebakan
    track_width_    = declare_parameter<double>("track_width", 0.30);      // GANTI: jarak roda kiri-kanan (m), tebakan
    counts_per_rev_ = declare_parameter<double>("counts_per_rev", 537.6);  // = ENC_COUNTS_PER_REV di config.h
    rpm_target_     = declare_parameter<double>("rpm_target", 100.0);      // = RPM_TARGET di config.h
    cmd_timeout_    = declare_parameter<double>("cmd_vel_timeout", 0.5);
    use_imu_yaw_    = declare_parameter<bool>("use_imu_yaw", true);

    if (wheel_radius_ <= 0.0 || track_width_ <= 0.0 || counts_per_rev_ <= 0.0 ||
        rpm_target_ <= 0.0 || cmd_timeout_ <= 0.0) {
      RCLCPP_FATAL(get_logger(), "Parameter kinematika/timeout harus > 0");
      throw std::invalid_argument("invalid kinematics parameter");
    }
    if (cmd_port_ < 1 || cmd_port_ > 65535 || telem < 1 || telem > 65535) {
      RCLCPP_FATAL(get_logger(), "Port UDP harus 1..65535");
      throw std::invalid_argument("invalid UDP port");
    }
    if (!UdpSocket::resolveIpv4(stm_ip_.c_str(), static_cast<uint16_t>(cmd_port_), stm_addr_)) {
      RCLCPP_FATAL(get_logger(), "IP STM32 tidak valid: %s", stm_ip_.c_str());
      throw std::invalid_argument("invalid stm_ip");
    }

    v_max_ = rpm_target_ * 2.0 * kPi * wheel_radius_ / 60.0;   // kecepatan linear pada RPM_TARGET

    if (!sock_.open(static_cast<uint16_t>(telem))) {
      RCLCPP_FATAL(get_logger(), "Gagal membuka UDP port %d (sudah dipakai pc_controller?)", telem);
      throw std::runtime_error("udp open failed");
    }

    imu_pub_   = create_publisher<sensor_msgs::msg::Imu>("imu/data", 20);
    odom_pub_  = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    rpm_pub_   = create_publisher<std_msgs::msg::Float32MultiArray>("wheel_rpm", 20);
    cur_pub_   = create_publisher<std_msgs::msg::Float32MultiArray>("patrol/current", 20);
    flags_pub_ = create_publisher<std_msgs::msg::UInt8>("patrol/flags", 20);
    mode_pub_  = create_publisher<std_msgs::msg::UInt8>("patrol/mode", 20);
    tf_        = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!std::isfinite(m->linear.x) || !std::isfinite(m->angular.z)) { return; }
        lin_ = m->linear.x;
        ang_ = m->angular.z;
        last_cmd_ = SteadyClock::now();
        have_cmd_ = true;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
          "[SUB /cmd_vel] Terima perintah: lin=%.2f m/s, ang=%.2f rad/s -> Mengirim ke STM32",
          lin_, ang_);
      });

    diag_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "patrol/diag", 10, [this](std_msgs::msg::UInt8::ConstSharedPtr m) {
        diag_ = m->data;
        last_diag_ = SteadyClock::now();
        have_diag_ = true;
      });

    // Firmware mendeteksi "tekan baru" R1/R2, jadi tombol ditahan sebentar lalu dilepas.
    auto_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/set_auto",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        auto_until_ = SteadyClock::now() + 300ms;
        res->success = true;
        res->message = "BTN_AUTO dikirim; cek topik patrol/mode (AUTO butuh IMU OK dan robot tidak miring)";
      });
    manual_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/set_manual",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        manual_until_ = SteadyClock::now() + 300ms;
        res->success = true;
        res->message = "BTN_MANUAL dikirim";
      });

    tx_timer_ = create_wall_timer(20ms, [this]() { sendCmd(); });   // 50 Hz, menjaga failsafe firmware
    rx_timer_ = create_wall_timer(5ms,  [this]() { pollTelem(); });

    RCLCPP_INFO(get_logger(), "==========================================");
    RCLCPP_INFO(get_logger(), " Patrol Bridge Berhasil Berjalan!");
    RCLCPP_INFO(get_logger(), " Target STM32   : %s:%d", stm_ip_.c_str(), cmd_port_);
    RCLCPP_INFO(get_logger(), " Telemetry Port : %d", telem);
    RCLCPP_INFO(get_logger(), " Status         : Mengirim paket ke STM32 (50 Hz)");
    RCLCPP_INFO(get_logger(), "==========================================");
  }

  ~PatrolBridge() override
  {
    sendPacket(0, 0, 0, 0, false);
    sock_.close();
  }

private:
  using SteadyClock = std::chrono::steady_clock;

  void sendPacket(int16_t v, int16_t w, uint8_t diag, uint8_t btn, bool warn = true)
  {
    CmdPacket c{};
    c.magic0 = CMD_MAGIC0;
    c.magic1 = CMD_MAGIC1;
    c.seq    = seq_++;
    c.v      = v;
    c.w      = w;
    c.diag   = diag;
    c.btn    = btn;
    c.chk    = proto_xor(&c, sizeof(CmdPacket) - 1U);
    if (!sock_.sendTo(stm_addr_, &c, static_cast<int>(sizeof(c))) && warn) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Gagal mengirim UDP CmdPacket ke %s:%d", stm_ip_.c_str(), cmd_port_);
    }
  }

  void sendCmd()
  {
    const auto now = SteadyClock::now();
    double lin = 0.0, ang = 0.0;
    if (have_cmd_ && std::chrono::duration<double>(now - last_cmd_).count() < cmd_timeout_) {
      lin = lin_;
      ang = ang_;
    }

    // Normalisasi ke -1..+1: l = v - w (kiri), r = v + w (kanan), tiap sisi maksimal 1.0 = RPM_TARGET
    const double vn = std::clamp(lin / v_max_, -1.0, 1.0);
    const double wn = std::clamp(ang * track_width_ / (2.0 * v_max_), -1.0, 1.0);
    const uint8_t diag = (have_diag_ && (now - last_diag_) < 300ms) ? diag_ : 0U;
    uint8_t btn = 0U;
    if (now < manual_until_) { btn |= BTN_MANUAL; }
    if (now < auto_until_)   { btn |= BTN_AUTO; }

    sendPacket(static_cast<int16_t>(std::lround(vn * 1000.0)),
               static_cast<int16_t>(std::lround(wn * 1000.0)),
               diag, btn);
  }

  void pollTelem()
  {
    uint8_t buf[128];
    for (int iter = 0; iter < 32; iter++) {
      const int n = sock_.recv(buf, static_cast<int>(sizeof(buf)));
      if (n <= 0) { break; }
      if (n != static_cast<int>(sizeof(TelemPacket))) { continue; }
      TelemPacket t;
      std::memcpy(&t, buf, sizeof(t));
      if (t.magic0 != TELEM_MAGIC0 || t.magic1 != TELEM_MAGIC1) { continue; }
      if (t.chk != proto_xor(&t, sizeof(TelemPacket) - 1U)) { continue; }
      handleTelem(t);
    }
  }

  void handleTelem(const TelemPacket &t)
  {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "[TELEM STM32] Data balik diterima: Mode=%s | RPM=[%.1f, %.1f, %.1f, %.1f] | IMU=%s",
      (t.mode == 1 ? "AUTO" : "MANUAL"),
      t.rpm10[0] * 0.1, t.rpm10[1] * 0.1, t.rpm10[2] * 0.1, t.rpm10[3] * 0.1,
      ((t.flags & TELEM_FLAG_IMU_OK) ? "OK" : "TIDAK OK"));

    const auto stamp = this->now();
    const bool imu_ok = (t.flags & TELEM_FLAG_IMU_OK) != 0;
    double yaw_ros = 0.0;

    if (imu_ok) {
      // Firmware: heading kompas (searah jarum jam dari utara, HEADING_CLOCKWISE = 1).
      // ROS (REP-103): yaw berlawanan jarum jam dari timur  ->  yaw = 90 deg - heading.
      const double heading = t.heading_cdeg * 0.01 * kDeg2Rad;
      yaw_ros = wrapPi(kPi / 2.0 - heading);
      const double roll  = t.roll_cdeg  * 0.01 * kDeg2Rad;
      const double pitch = t.pitch_cdeg * 0.01 * kDeg2Rad;

      sensor_msgs::msg::Imu m;
      m.header.stamp = stamp;
      m.header.frame_id = "imu_link";
      double qx, qy, qz, qw;
      rpyToQuat(roll, pitch, yaw_ros, qx, qy, qz, qw);
      m.orientation.x = qx; m.orientation.y = qy; m.orientation.z = qz; m.orientation.w = qw;
      m.angular_velocity.z = t.gz_dps10 * 0.1 * kDeg2Rad;
      m.linear_acceleration.x = t.ax_cmps2 * 0.01;
      m.linear_acceleration.y = t.ay_cmps2 * 0.01;
      for (int i : {0, 4, 8}) {          // kovarians tebakan awal, belum diukur
        m.orientation_covariance[i] = 0.01;
        m.angular_velocity_covariance[i] = 0.01;
        m.linear_acceleration_covariance[i] = 0.1;
      }
      imu_pub_->publish(m);
    }

    // ---- Odometri dari encoder (FL, RL, FR, RR), dt dari tick_ms STM32 agar bebas jitter/burst ----
    if (!have_prev_) {
      for (int i = 0; i < 4; i++) { prev_enc_[i] = t.enc[i]; }
      prev_tick_ms_ = t.tick_ms;
      have_prev_ = true;
    } else {
      const uint32_t dt_ms = static_cast<uint32_t>(t.tick_ms - prev_tick_ms_);
      if (dt_ms > 5000U) {
        // STM32 reboot atau terputus > 5 detik: sinkron ulang baseline tanpa melompatkan posisi
        for (int i = 0; i < 4; i++) { prev_enc_[i] = t.enc[i]; }
        prev_tick_ms_ = t.tick_ms;
      } else if (dt_ms > 0U) {
        const double dt = static_cast<double>(dt_ms) * 0.001;
        const double k  = 2.0 * kPi * wheel_radius_ / counts_per_rev_;
        const int32_t d0 = static_cast<int32_t>(static_cast<uint32_t>(t.enc[0]) - static_cast<uint32_t>(prev_enc_[0]));
        const int32_t d1 = static_cast<int32_t>(static_cast<uint32_t>(t.enc[1]) - static_cast<uint32_t>(prev_enc_[1]));
        const int32_t d2 = static_cast<int32_t>(static_cast<uint32_t>(t.enc[2]) - static_cast<uint32_t>(prev_enc_[2]));
        const int32_t d3 = static_cast<int32_t>(static_cast<uint32_t>(t.enc[3]) - static_cast<uint32_t>(prev_enc_[3]));
        const double dl = 0.5 * (d0 + d1) * k;
        const double dr = 0.5 * (d2 + d3) * k;
        for (int i = 0; i < 4; i++) { prev_enc_[i] = t.enc[i]; }
        prev_tick_ms_ = t.tick_ms;

        const double ds = 0.5 * (dl + dr);
        double wz;
        if (use_imu_yaw_ && imu_ok) {
          yaw_ = yaw_ros;
          wz = t.gz_dps10 * 0.1 * kDeg2Rad;
        } else {
          yaw_ = wrapPi(yaw_ + (dr - dl) / track_width_);
          wz = (dr - dl) / track_width_ / dt;
        }
        x_ += ds * std::cos(yaw_);
        y_ += ds * std::sin(yaw_);

        double qx, qy, qz, qw;
        rpyToQuat(0.0, 0.0, yaw_, qx, qy, qz, qw);

        nav_msgs::msg::Odometry o;
        o.header.stamp = stamp;
        o.header.frame_id = "odom";
        o.child_frame_id = "base_link";
        o.pose.pose.position.x = x_;
        o.pose.pose.position.y = y_;
        o.pose.pose.orientation.x = qx; o.pose.pose.orientation.y = qy;
        o.pose.pose.orientation.z = qz; o.pose.pose.orientation.w = qw;
        o.twist.twist.linear.x = ds / dt;
        o.twist.twist.angular.z = wz;
        odom_pub_->publish(o);

        geometry_msgs::msg::TransformStamped tf;
        tf.header = o.header;
        tf.child_frame_id = "base_link";
        tf.transform.translation.x = x_;
        tf.transform.translation.y = y_;
        tf.transform.rotation = o.pose.pose.orientation;
        tf_->sendTransform(tf);
      }
    }

    // ---- RPM roda (FL, RL, FR, RR), arus, status ----
    std_msgs::msg::Float32MultiArray rpm;
    rpm.data.resize(4);
    for (int i = 0; i < 4; i++) { rpm.data[i] = static_cast<float>(t.rpm10[i]) * 0.1f; }
    rpm_pub_->publish(rpm);

    if (t.flags & TELEM_FLAG_ACS_OK) {
      std_msgs::msg::Float32MultiArray cur;
      cur.data = {static_cast<float>(t.acs_cA[0]) * 0.01f, static_cast<float>(t.acs_cA[1]) * 0.01f};
      cur_pub_->publish(cur);
    }
    std_msgs::msg::UInt8 f; f.data = t.flags; flags_pub_->publish(f);
    std_msgs::msg::UInt8 md; md.data = t.mode; mode_pub_->publish(md);
  }

  UdpSocket sock_;
  std::string stm_ip_;
  int cmd_port_;
  sockaddr_in stm_addr_{};
  double wheel_radius_, track_width_, counts_per_rev_, rpm_target_, cmd_timeout_, v_max_;
  bool use_imu_yaw_;

  double lin_ = 0.0, ang_ = 0.0;
  uint8_t seq_ = 0;
  bool have_cmd_ = false, have_diag_ = false;
  SteadyClock::time_point last_cmd_{};
  SteadyClock::time_point last_diag_{};
  SteadyClock::time_point auto_until_{};
  SteadyClock::time_point manual_until_{};
  uint8_t diag_ = 0;

  bool have_prev_ = false;
  int32_t prev_enc_[4] = {0, 0, 0, 0};
  uint32_t prev_tick_ms_ = 0;
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_pub_, cur_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr flags_pub_, mode_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr diag_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr auto_srv_, manual_srv_;
  rclcpp::TimerBase::SharedPtr tx_timer_, rx_timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolBridge>());
  rclcpp::shutdown();
  return 0;
}
