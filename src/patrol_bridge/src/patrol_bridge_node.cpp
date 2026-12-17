// Copyright 2026 Patrol Robot Workspace
// Pure STM32F407 + W5500 Hardware I/O & Optional GCS UDP Transport Bridge (C++17).

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"
#if __has_include("tf2_ros/transform_broadcaster.hpp")
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#else
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"
#endif

#include "patrol_bridge/low_level_status.hpp"
#include "patrol_bridge/protocol.hpp"
#include "patrol_bridge/udp.hpp"

using namespace std::chrono_literals;

namespace
{

namespace proto = patrol_bridge::proto;

constexpr double kPi = 3.14159265358979323846, kDeg2Rad = kPi / 180.0;
constexpr auto kLoopPeriod = 20ms;  // 50 Hz: feeds STM32 500 ms failsafe & drains 20 Hz telemetry
constexpr auto kPulseHold = 300ms;  // firmware edge-detects R1/R2 and diag frames

constexpr size_t kUdpRxBufBytes = 128;
constexpr size_t kCommRxBufBytes = 256;
constexpr int kMaxTelemDrain = 32, kMaxCommDrain = 16;
constexpr int kCmdLogMs = 500, kTelemLogMs = 1000, kWarnMs = 2000;
constexpr int32_t kMaxTickGapMs = 5000;
constexpr double kCmdScale = 1000.0, kCdegToDeg = 0.01, kDps10ToDps = 0.1;
constexpr double kCmps2ToMps2 = 0.01, kMsToSec = 0.001;
constexpr double kMinSpeedGuardMps = 5.0, kSpeedGuardMult = 5.0;
constexpr uint16_t kDefaultGcsTelemPort = 5010U, kDefaultGcsCmdPort = 5011U;

// Unmeasured sensor axes receive high variance so downstream EKFs ignore them.
constexpr double kUnmeasuredVar = 1e6;
constexpr double kImuRpVar = 0.01, kImuYawVar = 0.02, kImuGzVar = 0.0025, kImuAccVar = 0.1;
constexpr double kOdomPosVar = 0.05, kOdomYawVar = 0.1, kOdomVxVar = 0.02, kOdomVyVar = 0.02;
constexpr double kOdomWzVar = 0.25;  // 4WD skid-steer turn slip > IMU gyro variance

bool isPositive(double v) noexcept {return std::isfinite(v) && v > 0.0;}

double wrapPi(double rad) noexcept
{
  if (!std::isfinite(rad)) {return 0.0;}
  double a = std::remainder(rad, 2.0 * kPi);
  if (a <= -kPi) {a += 2.0 * kPi;}
  if (a > kPi) {a -= 2.0 * kPi;}
  return (a == 0.0) ? 0.0 : a;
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

void setDiagCov3(std::array<double, 9> & cov, double c0, double c1, double c2) noexcept
{
  cov[0] = c0; cov[4] = c1; cov[8] = c2;
}

void setDiagCov6(std::array<double, 36> & cov, double c0, double c1, double c5) noexcept
{
  cov[0] = c0; cov[7] = c1; cov[35] = c5;
  cov[14] = cov[21] = cov[28] = kUnmeasuredVar;
}

std::string_view trimUpperAscii(std::string_view in, char * buf, size_t cap) noexcept
{
  size_t a = 0U, b = in.size();
  while (a < b && std::isspace(static_cast<unsigned char>(in[a])) != 0) {++a;}
  while (b > a && std::isspace(static_cast<unsigned char>(in[b - 1U])) != 0) {--b;}
  const size_t len = std::min(b - a, cap);
  for (size_t i = 0; i < len; ++i) {
    buf[i] = static_cast<char>(std::toupper(static_cast<unsigned char>(in[a + i])));
  }
  return std::string_view(buf, len);
}

}  // namespace

class PatrolBridge : public rclcpp::Node
{
public:
  PatrolBridge()
  : Node("patrol_bridge")
  {
    const auto require = [this](bool ok, const char * msg) {
        if (!ok) {RCLCPP_FATAL(get_logger(), "%s", msg); throw std::invalid_argument(msg);}
      };
    const auto nonEmpty = [&](const char * name, const char * def) {
        auto val = declare_parameter<std::string>(name, def);
        require(!val.empty(), "Parameter topik/string bridge tidak boleh kosong");
        return val;
      };
    const auto param = [this](const char * name, auto & dst) {
        using T = std::decay_t<decltype(dst)>;
        dst = declare_parameter<T>(name, dst);
      };

    // STM32F4 low-level hardware I/O & kinematics parameters.
    stm_ip_ = declare_parameter<std::string>("stm_ip", proto::kDefaultStmIp);
    int telem_port = proto::kDefaultTelemPort;
    param("cmd_port", cmd_port_);
    param("telem_port", telem_port);
    param("wheel_radius", wheel_radius_m_);
    param("track_width", track_width_m_);
    param("counts_per_rev", counts_per_rev_);
    param("rpm_target", rpm_target_);
    param("cmd_vel_timeout", cmd_timeout_sec_);
    param("use_imu_yaw", use_imu_yaw_);
    param("publish_tf", publish_tf_);
    param("imu_yaw_offset_deg", imu_yaw_offset_deg_);

    // Low-level & communication topic contracts (configurable without recompilation).
    const auto cmd_vel_topic = nonEmpty("cmd_vel_topic", "/low_level/cmd_vel");
    const auto estop_topic = nonEmpty("estop_topic", "/low_level/estop");
    const auto ll_cmd_topic = nonEmpty("low_level_cmd_topic", "/low_level/cmd");
    const auto ll_status_topic = nonEmpty("low_level_status_topic", "/low_level/status");
    const auto ll_fault_topic = nonEmpty("low_level_fault_bits_topic", "/low_level/fault_bits");
    const auto battery_topic = nonEmpty("battery_topic", "/low_level/battery_v");
    const auto comm_telem_topic = nonEmpty("comm_telemetry_topic", "/comm/telemetry_raw");
    const auto comm_cmd_topic = nonEmpty("comm_cmd_topic", "/comm/cmd");

    // Optional external GCS UDP communication transport parameters.
    param("comm_enabled", comm_enabled_);
    gcs_ip_ = declare_parameter<std::string>("gcs_ip", "");
    int gcs_telem_port = kDefaultGcsTelemPort;
    int gcs_cmd_port = kDefaultGcsCmdPort;
    param("gcs_telem_port", gcs_telem_port);
    param("gcs_cmd_port", gcs_cmd_port);

    require(
      isPositive(wheel_radius_m_) && isPositive(track_width_m_) && isPositive(counts_per_rev_) &&
      isPositive(rpm_target_) && isPositive(cmd_timeout_sec_) && std::isfinite(imu_yaw_offset_deg_),
      "Parameter kinematika/timeout/offset IMU tidak valid");
    require(
      cmd_port_ >= 1 && cmd_port_ <= 65535 && telem_port >= 1 && telem_port <= 65535,
      "Port UDP STM32 harus 1..65535");

    v_max_mps_ = rpm_target_ * 2.0 * kPi * wheel_radius_m_ / 60.0;
    cmd_timeout_dur_ = std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(cmd_timeout_sec_));

    require(
      patrol_bridge::UdpSocket::resolveIpv4(
        stm_ip_.c_str(), static_cast<uint16_t>(cmd_port_), stm_addr_),
      "IP STM32 tidak valid");
    if (!sock_.open(static_cast<uint16_t>(telem_port))) {
      RCLCPP_FATAL(get_logger(), "Gagal membuka UDP port %d (port sedang dipakai?)", telem_port);
      throw std::runtime_error("stm32 udp open failed");
    }

    if (comm_enabled_) {
      require(
        gcs_telem_port >= 1 && gcs_telem_port <= 65535 &&
        gcs_cmd_port >= 1 && gcs_cmd_port <= 65535 &&
        gcs_cmd_port != telem_port,
        "Port UDP GCS tidak valid atau bentrok dengan telem_port STM32");
      if (!gcs_ip_.empty()) {
        require(
          patrol_bridge::UdpSocket::resolveIpv4(
            gcs_ip_.c_str(), static_cast<uint16_t>(gcs_telem_port), gcs_addr_),
          "IP GCS tidak valid");
        has_gcs_addr_ = true;
      }
      if (!comm_sock_.open(static_cast<uint16_t>(gcs_cmd_port))) {
        RCLCPP_FATAL(
          get_logger(), "Gagal membuka UDP comm port %d (port sedang dipakai?)", gcs_cmd_port);
        throw std::runtime_error("comm udp open failed");
      }
    }

    ll_status_msg_.data.reserve(512);
    comm_cmd_msg_.data.reserve(kCommRxBufBytes);

    // Hardware & low-level publishers.
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 20);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    ll_status_pub_ = create_publisher<std_msgs::msg::String>(ll_status_topic, 20);
    ll_fault_pub_ = create_publisher<std_msgs::msg::UInt16>(ll_fault_topic, 20);
    batt_pub_ = create_publisher<std_msgs::msg::Float32>(battery_topic, 10);
    rpm_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("wheel_rpm", 20);
    cur_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("patrol/current", 20);
    flags_pub_ = create_publisher<std_msgs::msg::UInt8>("patrol/flags", 20);
    mode_pub_ = create_publisher<std_msgs::msg::UInt8>("patrol/mode", 20);
    comm_cmd_pub_ = create_publisher<std_msgs::msg::String>(comm_cmd_topic, 10);

    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
    geometry_msgs::msg::TransformStamped imu_tf;
    imu_tf.header.stamp = this->now();
    imu_tf.header.frame_id = "base_link";
    imu_tf.child_frame_id = "imu_link";
    imu_tf.transform.rotation.w = 1.0;
    static_tf_->sendTransform(imu_tf);
    if (publish_tf_) {tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);}

    // Low-level control & safety subscriptions.
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic, 10, [this, cmd_vel_topic](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!std::isfinite(m->linear.x) || !std::isfinite(m->angular.z)) {return;}
        last_cmd_lin_ = m->linear.x;
        last_cmd_ang_ = m->angular.z;
        last_cmd_tp_ = SteadyClock::now();
        have_cmd_ = true;
        if (watchdog_tripped_) {
          watchdog_tripped_ = false;
          RCLCPP_INFO(
            get_logger(), "[WATCHDOG] Perintah gerak pada %s pulih", cmd_vel_topic.c_str());
        }
        if (std::abs(m->linear.x) > 1e-4 || std::abs(m->angular.z) > 1e-4) {
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), kCmdLogMs,
            "[SUB %s] lin=%.2f m/s, ang=%.2f rad/s",
            cmd_vel_topic.c_str(), m->linear.x, m->angular.z);
        }
      });

    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic, 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        const bool active = m->data;
        if (active != estop_hw_) {
          estop_hw_ = active;
          if (estop_hw_) {
            manual_until_ = SteadyClock::now() + kPulseHold;
            auto_until_ = SteadyClock::time_point{};
            have_diag_ = false;
            diag_ = 0U;
            RCLCPP_ERROR(
              get_logger(), "[BRIDGE SAFETY] E-STOP aktif -> motor dikunci 0 & BTN_MANUAL");
          } else {
            RCLCPP_INFO(get_logger(), "[BRIDGE SAFETY] E-STOP dibersihkan");
          }
        }
      });

    ll_cmd_sub_ = create_subscription<std_msgs::msg::String>(
      ll_cmd_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        handleLowLevelCmd(m->data);
      });

    diag_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "patrol/diag", 10, [this](std_msgs::msg::UInt8::ConstSharedPtr m) {
        if (estop_hw_) {return;}
        diag_ = m->data;
        last_diag_ = SteadyClock::now();
        have_diag_ = (diag_ > 0U);
      });

    // Communication transport subscription: forward compact binary telemetry to GCS UDP.
    comm_telem_sub_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
      comm_telem_topic, 10, [this](std_msgs::msg::UInt8MultiArray::ConstSharedPtr m) {
        if (!comm_enabled_ || !has_gcs_addr_ || m->data.empty()) {return;}
        const bool ok = comm_sock_.sendTo(gcs_addr_, m->data.data(), m->data.size());
        if (!ok && comm_tx_ok_) {
          RCLCPP_WARN(
            get_logger(), "Gagal mengirim frame telemetri UDP ke GCS %s", gcs_ip_.c_str());
        } else if (ok && !comm_tx_ok_) {
          RCLCPP_INFO(get_logger(), "Pengiriman telemetri UDP ke GCS %s pulih", gcs_ip_.c_str());
        }
        comm_tx_ok_ = ok;
      });

    // Direct hardware mode services (available in both integrator and direct modes).
    auto_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/set_auto", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        if (estop_hw_) {
          res->success = false;
          res->message = "Ditolak: E-STOP aktif (bersihkan E-STOP terlebih dahulu)";
          return;
        }
        auto_until_ = SteadyClock::now() + kPulseHold;
        res->success = true;
        res->message = "BTN_AUTO dikirim; cek /low_level/status (AUTO butuh IMU OK & tidak miring)";
      });

    manual_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/set_manual", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        manual_until_ = SteadyClock::now() + kPulseHold;
        res->success = true;
        res->message = "BTN_MANUAL dikirim";
      });

    loop_timer_ = create_wall_timer(kLoopPeriod, [this]() {onLoopTick();});
    RCLCPP_INFO(
      get_logger(),
      "Patrol Bridge (Hardware/Transport) aktif -> STM32 %s:%d | telem UDP %d (50 Hz) | "
      "cmd=%s | TF=%s | GCS=%s",
      stm_ip_.c_str(), cmd_port_, telem_port, cmd_vel_topic.c_str(),
      publish_tf_ ? "ON" : "OFF",
      comm_enabled_ ? (has_gcs_addr_ ? gcs_ip_.c_str() : "RX_ONLY") : "OFF");
  }

  ~PatrolBridge() override
  {
    sendPacket(0, 0, 0, 0, false);
    comm_sock_.close();
    sock_.close();
  }

private:
  using SteadyClock = std::chrono::steady_clock;

  void handleLowLevelCmd(std::string_view raw)
  {
    char buf[32];
    const std::string_view cmd = trimUpperAscii(raw, buf, sizeof(buf));
    if (cmd.empty()) {return;}

    const auto now = SteadyClock::now();
    if (cmd == "MANUAL") {
      manual_until_ = now + kPulseHold;
    } else if (cmd == "AUTO") {
      if (!estop_hw_) {
        auto_until_ = now + kPulseHold;
      }
    } else if (cmd == "RESET") {
      diag_ = 0U;
      have_diag_ = false;
      manual_until_ = now + kPulseHold;
    } else if (cmd.size() > 5U && cmd.substr(0, 5U) == "DIAG:") {
      if (estop_hw_) {return;}
      char num_buf[8];
      const size_t nlen = std::min(cmd.size() - 5U, sizeof(num_buf) - 1U);
      std::memcpy(num_buf, cmd.data() + 5U, nlen);
      num_buf[nlen] = '\0';
      char * end = nullptr;
      const long ch = std::strtol(num_buf, &end, 10);
      if (end != num_buf && *end == '\0' && ch >= 0 && ch <= 8) {
        diag_ = static_cast<uint8_t>(ch);
        last_diag_ = now;
        have_diag_ = (diag_ > 0U);
      }
    }
  }

  void onLoopTick()
  {
    pollTelem();
    pollCommLink();
    sendSafeCmd();
  }

  void sendPacket(int16_t v, int16_t w, uint8_t diag, uint8_t btn, bool track_link = true)
  {
    proto::CmdPacket pkt{proto::kCmdMagic0, proto::kCmdMagic1, seq_++, v, w, diag, btn, 0U};
    pkt.crc16 = proto::crc16Ccitt(&pkt, sizeof(pkt) - sizeof(uint16_t));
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

  void sendSafeCmd()
  {
    const auto now = SteadyClock::now();
    const bool cmd_fresh = have_cmd_ && (now - last_cmd_tp_) <= cmd_timeout_dur_;

    if (have_cmd_ && !cmd_fresh && !watchdog_tripped_) {
      watchdog_tripped_ = true;
      RCLCPP_WARN(
        get_logger(),
        "[WATCHDOG] Perintah gerak timeout (>%.2fs); motor dinolkan secara deterministik",
        cmd_timeout_sec_);
    }

    double lin_mps = 0.0;
    double ang_rad_s = 0.0;
    if (!estop_hw_ && cmd_fresh) {
      lin_mps = last_cmd_lin_;
      ang_rad_s = last_cmd_ang_;
    }

    const double vn = std::clamp(lin_mps / v_max_mps_, -1.0, 1.0);
    const double wn =
      std::clamp(ang_rad_s * track_width_m_ / (2.0 * v_max_mps_), -1.0, 1.0);
    const uint8_t diag =
      (!estop_hw_ && have_diag_ && (now - last_diag_) < kPulseHold) ? diag_ : 0U;
    const uint8_t btn = (estop_hw_ ? proto::kBtnEstop : 0U) |
      (now < manual_until_ ? proto::kBtnManual : 0U) |
      ((!estop_hw_ && now < auto_until_) ? proto::kBtnAuto : 0U);
    sendPacket(
      static_cast<int16_t>(std::lround(vn * kCmdScale)),
      static_cast<int16_t>(std::lround(wn * kCmdScale)), diag, btn);
  }

  void pollCommLink()
  {
    if (!comm_enabled_) {return;}
    std::array<char, kCommRxBufBytes> buf{};
    for (int iter = 0; iter < kMaxCommDrain; ++iter) {
      const int n = comm_sock_.recv(buf.data(), buf.size());
      if (n <= 0) {break;}
      if (n > static_cast<int>(buf.size())) {continue;}
      size_t a = 0U, b = static_cast<size_t>(n);
      while (a < b && std::isspace(static_cast<unsigned char>(buf[a])) != 0) {++a;}
      while (b > a && std::isspace(static_cast<unsigned char>(buf[b - 1U])) != 0) {--b;}
      if (a == b) {continue;}
      bool printable = true;
      for (size_t i = a; i < b; ++i) {
        const auto c = static_cast<unsigned char>(buf[i]);
        if (c < 0x20U || c > 0x7EU) {printable = false; break;}
      }
      if (!printable) {continue;}
      comm_cmd_msg_.data.assign(buf.data() + a, b - a);
      comm_cmd_pub_->publish(comm_cmd_msg_);
    }
  }

  void pollTelem()
  {
    std::array<uint8_t, kUdpRxBufBytes> buf{};
    for (int iter = 0; iter < kMaxTelemDrain; ++iter) {
      const int n = sock_.recv(buf.data(), buf.size());
      if (n <= 0) {break;}
      if (n != static_cast<int>(sizeof(proto::TelemPacket))) {continue;}
      proto::TelemPacket t{};
      std::memcpy(&t, buf.data(), sizeof(t));
      if (t.magic0 != proto::kTelemMagic0 || t.magic1 != proto::kTelemMagic1 ||
        t.crc16 != proto::crc16Ccitt(&t, sizeof(t) - sizeof(uint16_t))) {continue;}
      handleTelem(t);
    }
  }

  void handleTelem(const proto::TelemPacket & t)
  {
    const bool imu_ok = (t.flags & proto::kFlagImuOk) != 0;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), kTelemLogMs,
      "[TELEM] Mode=%s | RPM=[%.1f, %.1f, %.1f, %.1f] | IMU=%s",
      (t.mode == proto::kModeAuto ? "AUTO" : "MANUAL"),
      t.rpm10[0] * kDps10ToDps, t.rpm10[1] * kDps10ToDps,
      t.rpm10[2] * kDps10ToDps, t.rpm10[3] * kDps10ToDps, (imu_ok ? "OK" : "TIDAK OK"));

    const auto stamp = this->now();
    const double yaw_ros = imu_ok ? publishImu(t, stamp) : 0.0;
    publishOdom(t, stamp, imu_ok, yaw_ros);
    publishLowLevelStatus(t);
    publishTelemetryAux(t);
  }

  double publishImu(const proto::TelemPacket & t, const rclcpp::Time & stamp)
  {
    // Firmware compass heading is CW from North; ROS REP-103 ENU yaw is CCW from East.
    const double yaw_ros =
      wrapPi(kPi * 0.5 - (t.heading_cdeg * kCdegToDeg + imu_yaw_offset_deg_) * kDeg2Rad);
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "imu_link";
    msg.orientation = rpyToQuat(
      t.roll_cdeg * kCdegToDeg * kDeg2Rad, t.pitch_cdeg * kCdegToDeg * kDeg2Rad, yaw_ros);
    msg.angular_velocity.z = t.gz_dps10 * kDps10ToDps * kDeg2Rad;
    msg.linear_acceleration.x = t.ax_cmps2 * kCmps2ToMps2;
    msg.linear_acceleration.y = t.ay_cmps2 * kCmps2ToMps2;
    setDiagCov3(msg.orientation_covariance, kImuRpVar, kImuRpVar, kImuYawVar);
    setDiagCov3(msg.angular_velocity_covariance, kUnmeasuredVar, kUnmeasuredVar, kImuGzVar);
    setDiagCov3(msg.linear_acceleration_covariance, kImuAccVar, kImuAccVar, kUnmeasuredVar);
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

    // Hardware tick_ms keeps odometry dt immune to host scheduling jitter.
    const int32_t dt_ms = static_cast<int32_t>(
      static_cast<uint32_t>(t.tick_ms) - static_cast<uint32_t>(prev_tick_ms_));
    if (dt_ms <= 0 && dt_ms > -kMaxTickGapMs) {return;}  // ignore duplicate / slight out-of-order
    if (dt_ms <= -kMaxTickGapMs || dt_ms > kMaxTickGapMs) {
      last_odom_vx_mps_ = 0.0;
      syncBaseline();
      return;  // reboot/gap
    }

    const double dt_sec = static_cast<double>(dt_ms) * kMsToSec;
    const double m_per_tick = 2.0 * kPi * wheel_radius_m_ / counts_per_rev_;
    const auto deltaTick = [&](size_t i) {
        return static_cast<int32_t>(
          static_cast<uint32_t>(t.enc[i]) - static_cast<uint32_t>(prev_enc_[i]));
      };
    const double dl_m = 0.5 * (deltaTick(0) + deltaTick(1)) * m_per_tick;
    const double dr_m = 0.5 * (deltaTick(2) + deltaTick(3)) * m_per_tick;
    syncBaseline();
    const double max_speed_mps = std::max(kMinSpeedGuardMps, kSpeedGuardMult * v_max_mps_);
    if (std::abs(dl_m / dt_sec) > max_speed_mps || std::abs(dr_m / dt_sec) > max_speed_mps) {
      last_odom_vx_mps_ = 0.0;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnMs,
        "Lonjakan encoder tidak wajar (dl=%.2f m, dr=%.2f m, dt=%.3f s); diabaikan",
        dl_m, dr_m, dt_sec);
      return;
    }

    const double ds_m = 0.5 * (dl_m + dr_m);
    const double dyaw = (dr_m - dl_m) / track_width_m_;
    const double yaw_next = (use_imu_yaw_ && imu_ok) ? yaw_ros : wrapPi(yaw_rad_ + dyaw);
    const double yaw_mid = wrapPi(yaw_rad_ + 0.5 * wrapPi(yaw_next - yaw_rad_));
    yaw_rad_ = yaw_next;
    x_m_ += ds_m * std::cos(yaw_mid);
    y_m_ += ds_m * std::sin(yaw_mid);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = x_m_;
    odom.pose.pose.position.y = y_m_;
    odom.pose.pose.orientation = rpyToQuat(0.0, 0.0, yaw_rad_);
    setDiagCov6(odom.pose.covariance, kOdomPosVar, kOdomPosVar, kOdomYawVar);
    odom.twist.twist.linear.x = ds_m / dt_sec;
    last_odom_vx_mps_ = odom.twist.twist.linear.x;
    odom.twist.twist.angular.z =
      (use_imu_yaw_ && imu_ok) ? (t.gz_dps10 * kDps10ToDps * kDeg2Rad) : (dyaw / dt_sec);
    setDiagCov6(odom.twist.covariance, kOdomVxVar, kOdomVyVar, kOdomWzVar);
    odom_pub_->publish(odom);

    if (!tf_) {return;}
    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = x_m_;
    tf.transform.translation.y = y_m_;
    tf.transform.rotation = odom.pose.pose.orientation;
    tf_->sendTransform(tf);
  }

  void publishLowLevelStatus(const proto::TelemPacket & t)
  {
    patrol_bridge::LowLevelMcuStatus st{};
    st.seq = t.seq;
    st.tick_ms = t.tick_ms;
    st.mode = t.mode;
    st.flags = t.flags;
    st.status_bits = t.status_bits;
    st.cnt_bumper = t.cnt_bumper;
    st.cnt_stall = t.cnt_stall;
    st.pwm_l = t.pwmL;
    st.pwm_r = t.pwmR;
    st.rpm_l =
      0.5 * (std::abs(static_cast<double>(t.rpm10[0])) +
      std::abs(static_cast<double>(t.rpm10[1]))) * kDps10ToDps;
    st.rpm_r =
      0.5 * (std::abs(static_cast<double>(t.rpm10[2])) +
      std::abs(static_cast<double>(t.rpm10[3]))) * kDps10ToDps;
    st.vx_mps = have_prev_ ? last_odom_vx_mps_ : (static_cast<double>(t.vx_cms) * 0.01);
    st.yaw_rate_dps = t.yaw_rate_dps;
    st.batt_0v2 = t.batt_0v2;
    st.estop_hw = estop_hw_ || ((t.status_bits & proto::kStatusEstop) != 0U);
    st.watchdog_tripped = watchdog_tripped_;

    patrol_bridge::formatLowLevelStatusJson(st, ll_status_msg_.data);
    ll_status_pub_->publish(ll_status_msg_);

    std_msgs::msg::UInt16 fault_msg;
    fault_msg.data = patrol_bridge::computeHardwareFaultBits(st);
    ll_fault_pub_->publish(fault_msg);

    if (t.batt_0v2 > 0U) {
      std_msgs::msg::Float32 batt_msg;
      batt_msg.data = static_cast<float>(t.batt_0v2) * 0.2f;
      batt_pub_->publish(batt_msg);
    }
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
  patrol_bridge::UdpSocket comm_sock_;
  std::string stm_ip_, gcs_ip_;
  int cmd_port_ = proto::kDefaultCmdPort;
  sockaddr_in stm_addr_{}, gcs_addr_{};
  bool comm_enabled_ = false, has_gcs_addr_ = false, comm_tx_ok_ = true;

  double wheel_radius_m_ = 0.05, track_width_m_ = 0.30, counts_per_rev_ = 537.6;
  double rpm_target_ = 100.0, cmd_timeout_sec_ = 0.5, v_max_mps_ = 0.0, imu_yaw_offset_deg_ = 0.0;
  SteadyClock::duration cmd_timeout_dur_{};
  bool use_imu_yaw_ = false, publish_tf_ = true, have_diag_ = false;
  bool tx_ok_ = true, have_prev_ = false, have_cmd_ = false;
  bool estop_hw_ = false, watchdog_tripped_ = false;
  double last_cmd_lin_ = 0.0, last_cmd_ang_ = 0.0;
  double x_m_ = 0.0, y_m_ = 0.0, yaw_rad_ = 0.0, last_odom_vx_mps_ = 0.0;
  uint8_t seq_ = 0U, diag_ = 0U;
  SteadyClock::time_point last_cmd_tp_{}, last_diag_{}, auto_until_{}, manual_until_{};
  std::array<int32_t, 4> prev_enc_{};
  uint32_t prev_tick_ms_ = 0U;
  std_msgs::msg::String ll_status_msg_;
  std_msgs::msg::String comm_cmd_msg_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ll_status_pub_, comm_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr ll_fault_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr batt_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_pub_, cur_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr flags_pub_, mode_pub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr ll_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr diag_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr comm_telem_sub_;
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
