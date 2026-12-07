// Copyright 2026 Patrol Robot Workspace
// STM32F407 + W5500 UDP <-> ROS 2 bridge with integrated Linux joystick & compact telemetry.

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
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

#include "patrol_bridge/joystick_integrator.hpp"
#include "patrol_bridge/protocol.hpp"
#include "patrol_bridge/telemetry_protocol.hpp"
#include "patrol_bridge/udp.hpp"

using namespace std::chrono_literals;

namespace
{

namespace proto = patrol_bridge::proto;

constexpr double kPi = 3.14159265358979323846, kDeg2Rad = kPi / 180.0;
constexpr auto kLoopPeriod = 20ms;  // 50 Hz: feeds STM32 500ms failsafe & drains 20 Hz telemetry
constexpr auto kPulseHold = 300ms;  // firmware edge-detects R1/R2 and diag frames

constexpr size_t kUdpRxBufBytes = 128;
constexpr int kMaxTelemDrain = 32, kCmdLogMs = 500, kTelemLogMs = 1000, kWarnMs = 2000;
constexpr int32_t kMaxTickGapMs = 5000;
constexpr double kCmdScale = 1000.0, kCdegToDeg = 0.01, kDps10ToDps = 0.1;
constexpr double kCmps2ToMps2 = 0.01, kMsToSec = 0.001;
constexpr double kMinSpeedGuardMps = 5.0, kSpeedGuardMult = 5.0;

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

void formatTelemetryJson(
  const patrol_bridge::TelemetryPayload & p,
  patrol_bridge::CommandSource cmd_src,
  std::string & out)
{
  char buf[768];
  const int n = std::snprintf(
    buf, sizeof(buf),
    "{\"ver\":%u,\"robot_id\":%u,\"seq\":%u,"
    "\"fsm_state\":\"%s\",\"fsm_reason\":\"%s\","
    "\"status_bits\":%u,\"cmd_source\":\"%s\","
    "\"cnt_bumper\":%u,\"cnt_stall\":%u,\"cnt_person\":%u,\"persons_now\":%u,"
    "\"dlat\":%d,\"dlon\":%d,\"hacc_cm\":%u,\"fix_type\":%u,\"sats\":%u,"
    "\"vx_cms\":%d,\"yaw_rate_dps\":%d,\"heading_cdeg\":%u,"
    "\"pitch_cdeg\":%d,\"roll_cdeg\":%d,\"batt_v\":%.1f}",
    static_cast<unsigned>(patrol_bridge::unpackVersion(p.ver_id)),
    static_cast<unsigned>(patrol_bridge::unpackRobotId(p.ver_id)),
    static_cast<unsigned>(p.seq),
    patrol_bridge::fsmStateName(static_cast<patrol_bridge::FsmState>(p.fsm_state)),
    patrol_bridge::fsmReasonName(static_cast<patrol_bridge::FsmReason>(p.fsm_reason)),
    static_cast<unsigned>(p.status_bits),
    patrol_bridge::commandSourceName(cmd_src),
    static_cast<unsigned>(p.cnt_bumper),
    static_cast<unsigned>(p.cnt_stall),
    static_cast<unsigned>(p.cnt_person),
    static_cast<unsigned>(p.persons_now),
    static_cast<int>(p.dlat),
    static_cast<int>(p.dlon),
    static_cast<unsigned>(p.hacc),
    static_cast<unsigned>(patrol_bridge::unpackFixType(p.sat_fix)),
    static_cast<unsigned>(patrol_bridge::unpackNumSats(p.sat_fix)),
    static_cast<int>(p.vx),
    static_cast<int>(p.yaw_rate),
    static_cast<unsigned>(p.heading),
    static_cast<int>(p.pitch),
    static_cast<int>(p.roll),
    patrol_bridge::decodeBattery0v2(p.batt_0v2));
  if (n > 0) {
    out.assign(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));
  } else {
    out = "{}";
  }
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
    const auto param = [this](const char * name, auto & dst) {
        using T = std::decay_t<decltype(dst)>;
        dst = declare_parameter<T>(name, dst);
      };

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

    // Integrated direct Linux joystick + safety arbiter parameters.
    patrol_bridge::JoystickConfig joy_cfg;
    joy_cfg.enabled = declare_parameter<bool>("joystick_enabled", true);
    joy_cfg.dev = declare_parameter<std::string>("manual_dev", "auto");
    joy_cfg.axis_x = declare_parameter<int>("manual_x", 0);
    joy_cfg.axis_y = declare_parameter<int>("manual_y", 1);
    joy_cfg.btn_deadman = declare_parameter<int>("btn_deadman", 4);
    joy_cfg.btn_manual = declare_parameter<int>("btn_manual", 5);
    joy_cfg.btn_turbo = declare_parameter<int>("btn_turbo", 6);
    joy_cfg.btn_auto = declare_parameter<int>("btn_auto", 7);
    joy_cfg.btn_slow = declare_parameter<int>("btn_slow", 0);
    joy_cfg.btn_estop = declare_parameter<int>("btn_estop", 2);
    joy_cfg.btn_estop_reset = declare_parameter<int>("btn_estop_reset", 9);
    joy_cfg.require_deadman = declare_parameter<bool>("require_deadman", true);
    joy_cfg.deadzone = static_cast<float>(declare_parameter<double>("deadzone", 0.12));
    joy_cfg.invert_x = declare_parameter<bool>("invert_x", true);
    joy_cfg.invert_y = declare_parameter<bool>("invert_y", true);
    joy_cfg.normal_scale = static_cast<float>(declare_parameter<double>("joy_normal_scale", 0.70));
    joy_cfg.slow_scale = static_cast<float>(declare_parameter<double>("joy_slow_scale", 0.35));
    joy_cfg.turbo_scale = static_cast<float>(declare_parameter<double>("joy_turbo_scale", 1.00));
    joy_cfg.ros_cmd_timeout_sec = cmd_timeout_sec_;
    joy_cfg.disconnect_hold_sec = declare_parameter<double>("joy_disconnect_hold_sec", 1.0);
    joy_cfg.joy_idle_timeout_sec = declare_parameter<double>("joy_idle_timeout_sec", 0.0);

    // Compact low-level telemetry aggregator parameters.
    patrol_bridge::LowLevelConfig ll_cfg;
    const int robot_id_param = declare_parameter<int>("robot_id", 1);
    const double telemetry_hz = declare_parameter<double>("telemetry_hz", 10.0);
    param("mcu_timeout_sec", ll_cfg.mcu_timeout_sec);
    param("gps_timeout_sec", ll_cfg.gps_timeout_sec);
    param("cam_timeout_sec", ll_cfg.cam_timeout_sec);
    param("person_cooldown_sec", ll_cfg.person_cooldown_sec);
    param("batt_low_v", ll_cfg.batt_low_v);
    param("batt_critical_v", ll_cfg.batt_critical_v);
    param("geofence_radius_m", ll_cfg.geofence_radius_m);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double ref_lat = declare_parameter<double>("ref_lat", nan);
    const double ref_lon = declare_parameter<double>("ref_lon", nan);
    require(
      std::isfinite(ref_lat) == std::isfinite(ref_lon),
      "Parameter ref_lat dan ref_lon harus diisi bersamaan");
    if (std::isfinite(ref_lat)) {
      ll_cfg.has_ref_latlon = true;
      ll_cfg.ref_lat_deg = ref_lat;
      ll_cfg.ref_lon_deg = ref_lon;
    }

    require(
      isPositive(wheel_radius_m_) && isPositive(track_width_m_) && isPositive(counts_per_rev_) &&
      isPositive(rpm_target_) && isPositive(cmd_timeout_sec_) && std::isfinite(imu_yaw_offset_deg_),
      "Parameter kinematika/timeout/offset IMU tidak valid");
    require(
      cmd_port_ >= 1 && cmd_port_ <= 65535 && telem_port >= 1 && telem_port <= 65535,
      "Port UDP harus 1..65535");
    require(
      robot_id_param >= 0 && robot_id_param <= 15 &&
      std::isfinite(telemetry_hz) && telemetry_hz >= 1.0 && telemetry_hz <= 50.0,
      "Parameter robot_id (0..15) atau telemetry_hz (1..50) tidak valid");
    ll_cfg.robot_id = static_cast<uint8_t>(robot_id_param);

    v_max_mps_ = rpm_target_ * 2.0 * kPi * wheel_radius_m_ / 60.0;
    joy_cfg.max_linear_mps = v_max_mps_;
    joy_cfg.max_angular_rad_s = 2.0 * v_max_mps_ / track_width_m_;
    require(joy_cfg.isValid(), "Parameter konfigurasi joystick/arbiter tidak valid");
    require(ll_cfg.isValid(), "Parameter konfigurasi low-level telemetry tidak valid");

    joy_enabled_ = joy_cfg.enabled;
    joy_dev_cfg_ = joy_cfg.dev;
    joy_ = std::make_unique<patrol_bridge::JoystickIntegrator>(joy_cfg);
    low_level_ = patrol_bridge::LowLevelIntegrator(ll_cfg);
    telemetry_period_ns_ = static_cast<int64_t>(1e9 / telemetry_hz);
    telem_raw_msg_.data.resize(patrol_bridge::kTelemetryFrameBytes, 0U);
    telem_json_msg_.data.reserve(768);

    require(
      patrol_bridge::UdpSocket::resolveIpv4(
        stm_ip_.c_str(), static_cast<uint16_t>(cmd_port_), stm_addr_),
      "IP STM32 tidak valid");
    if (!sock_.open(static_cast<uint16_t>(telem_port))) {
      RCLCPP_FATAL(get_logger(), "Gagal membuka UDP port %d (port sedang dipakai?)", telem_port);
      throw std::runtime_error("udp open failed");
    }

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 20);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    rpm_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("wheel_rpm", 20);
    cur_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("patrol/current", 20);
    flags_pub_ = create_publisher<std_msgs::msg::UInt8>("patrol/flags", 20);
    mode_pub_ = create_publisher<std_msgs::msg::UInt8>("patrol/mode", 20);
    telem_raw_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>("patrol/telemetry_raw", 10);
    telem_json_pub_ = create_publisher<std_msgs::msg::String>("patrol/telemetry_json", 10);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
    geometry_msgs::msg::TransformStamped imu_tf;
    imu_tf.header.stamp = this->now();
    imu_tf.header.frame_id = "base_link";
    imu_tf.child_frame_id = "imu_link";
    imu_tf.transform.rotation.w = 1.0;
    static_tf_->sendTransform(imu_tf);
    if (publish_tf_) {tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);}

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!std::isfinite(m->linear.x) || !std::isfinite(m->angular.z)) {return;}
        joy_->onRosCmdVel(m->linear.x, m->angular.z, steadyNowNs());
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), kCmdLogMs,
          "[SUB /cmd_vel] lin=%.2f m/s, ang=%.2f rad/s", m->linear.x, m->angular.z);
      });

    diag_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "patrol/diag", 10, [this](std_msgs::msg::UInt8::ConstSharedPtr m) {
        diag_ = m->data; last_diag_ = SteadyClock::now(); have_diag_ = true;
      });

    gps_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "/gps/fix", 10, [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr m) {
        int fix_type = 0;
        if (m->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX) {
          fix_type = 3;
        } else if (m->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX) {
          fix_type = 2;
        } else if (m->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
          fix_type = 1;
        }
        double hacc_m = -1.0;
        if (m->position_covariance_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN &&
        std::isfinite(m->position_covariance[0]) && std::isfinite(m->position_covariance[4]) &&
        m->position_covariance[0] > 0.0 && m->position_covariance[4] > 0.0)
        {
          hacc_m = std::sqrt(0.5 * (m->position_covariance[0] + m->position_covariance[4]));
        }
        low_level_.onGpsFix(m->latitude, m->longitude, fix_type, hacc_m, steadyNowNs());
      });

    gps_hdop_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/gps/hdop", 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        low_level_.onGpsHdop(static_cast<double>(m->data), steadyNowNs());
      });

    gps_sat_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/gps/satellites", 10, [this](std_msgs::msg::Int32::ConstSharedPtr m) {
        low_level_.onGpsSatellites(m->data, steadyNowNs());
      });

    perception_sub_ = create_subscription<std_msgs::msg::String>(
      "/perception/detections_json", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        const int persons = patrol_bridge::extractPersonCountJson(m->data);
        low_level_.onPerceptionPersons(persons, steadyNowNs());
      });

    batt_sub_ = create_subscription<std_msgs::msg::Float32>(
      "patrol/battery_voltage", 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        low_level_.onBatteryVoltage(static_cast<double>(m->data), steadyNowNs());
      });

    auto_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/set_auto", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        if (joy_->isEstopActive()) {
          res->success = false;
          res->message = "Ditolak: E-STOP aktif (panggil patrol/clear_estop terlebih dahulu)";
          return;
        }
        auto_until_ = SteadyClock::now() + kPulseHold;
        res->success = true;
        res->message = "BTN_AUTO dikirim; cek patrol/mode (AUTO butuh IMU OK & tidak miring)";
      });

    manual_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/set_manual", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        manual_until_ = SteadyClock::now() + kPulseHold;
        res->success = true;
        res->message = "BTN_MANUAL dikirim";
      });

    estop_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/set_estop", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        joy_->setExternalEstop(true);
        manual_until_ = SteadyClock::now() + kPulseHold;
        res->success = true;
        res->message = "E-STOP diaktifkan; kecepatan dikunci 0 dan mode MANUAL dikirim";
      });

    clear_estop_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/clear_estop", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        joy_->setExternalEstop(false);
        res->success = joy_->clearEstop();
        res->message = res->success ?
        "E-STOP dibersihkan" :
        "Gagal membersihkan E-STOP (pastikan tombol E-STOP dilepas & stik di posisi tengah)";
      });

    loop_timer_ = create_wall_timer(kLoopPeriod, [this]() {onLoopTick();});
    RCLCPP_INFO(
      get_logger(),
      "Patrol Bridge aktif -> STM32 %s:%d | telem UDP %d (50 Hz) | Joy=%s (%s, deadman=%s) | Telem=%.1f Hz",
      stm_ip_.c_str(), cmd_port_, telem_port,
      joy_cfg.enabled ? "ON" : "OFF", joy_cfg.dev.c_str(),
      joy_cfg.require_deadman ? "ON" : "OFF", telemetry_hz);
  }

  ~PatrolBridge() override
  {
    sendPacket(0, 0, 0, 0, false);
    if (joy_) {joy_->shutdown();}
    sock_.close();
  }

private:
  using SteadyClock = std::chrono::steady_clock;

  static int64_t steadyNowNs() noexcept
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      SteadyClock::now().time_since_epoch()).count();
  }

  void logJoystickConnection(bool connected, int err)
  {
    const bool perm_err = (err == EACCES || err == EPERM);
    const std::string & dev = joy_->activeDevice().empty() ? joy_dev_cfg_ : joy_->activeDevice();
    if (!joy_state_init_ || connected != prev_joy_connected_) {
      if (connected) {
        last_joy_label_ = dev + " (" + joy_->deviceName() + ")";
        RCLCPP_INFO(get_logger(), "Joystick terhubung: %s", last_joy_label_.c_str());
      } else if (joy_state_init_) {
        RCLCPP_WARN(
          get_logger(),
          "Joystick terputus: %s; failsafe stop (v=0, w=0, MANUAL) & menunggu sambungan ulang...",
          last_joy_label_.c_str());
      } else {
        RCLCPP_WARN(
          get_logger(),
          perm_err ? "Akses joystick %s ditolak (cek grup 'input' / cgroup Docker)" :
          "Joystick %s belum terhubung; menunggu sambungan (fallback /cmd_vel aktif)...",
          dev.c_str());
      }
      joy_state_init_ = true;
      prev_joy_connected_ = connected;
      prev_joy_err_ = err;
    } else if (!connected && err != prev_joy_err_) {
      if (perm_err) {
        RCLCPP_WARN(
          get_logger(), "Akses joystick %s ditolak (cek grup 'input' / cgroup Docker)",
          dev.c_str());
      }
      prev_joy_err_ = err;
    }
  }

  void onLoopTick()
  {
    const int64_t now_ns = steadyNowNs();
    pollTelem(now_ns);
    pollJoystickAndSendCmd(now_ns);
    maybePublishTelemetry(now_ns);
  }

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

  void pollJoystickAndSendCmd(int64_t now_ns)
  {
    const auto now = SteadyClock::now();
    const patrol_bridge::ControlOutput ctrl = joy_->poll(now_ns);
    if (joy_enabled_) {
      logJoystickConnection(ctrl.joy_connected, joy_->lastOpenError());
    }

    if (ctrl.estop_active != prev_estop_) {
      prev_estop_ = ctrl.estop_active;
      if (ctrl.estop_active) {
        RCLCPP_ERROR(get_logger(), "[SAFETY] E-STOP AKTIF -> motor dikunci 0 & mode MANUAL");
      } else {
        RCLCPP_INFO(get_logger(), "[SAFETY] E-STOP dibersihkan");
      }
    }

    if (ctrl.req_manual) {manual_until_ = now + kPulseHold;}
    if (ctrl.req_auto && !ctrl.estop_active) {auto_until_ = now + kPulseHold;}

    last_cmd_source_ = ctrl.source;
    low_level_.onSafetyInput(ctrl.estop_active, ctrl.disconnect_hold);

    const double vn = std::clamp(ctrl.linear_mps / v_max_mps_, -1.0, 1.0);
    const double wn =
      std::clamp(ctrl.angular_rad_s * track_width_m_ / (2.0 * v_max_mps_), -1.0, 1.0);
    const uint8_t diag =
      (!ctrl.estop_active && have_diag_ && (now - last_diag_) < kPulseHold) ? diag_ : 0U;
    const uint8_t btn = (now < manual_until_ ? proto::kBtnManual : 0U) |
      ((!ctrl.estop_active && now < auto_until_) ? proto::kBtnAuto : 0U);
    sendPacket(
      static_cast<int16_t>(std::lround(vn * kCmdScale)),
      static_cast<int16_t>(std::lround(wn * kCmdScale)), diag, btn);

    if (ctrl.joy_active) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), kCmdLogMs,
        "[JOYSTICK] lin=%.2f m/s, ang=%.2f rad/s", ctrl.linear_mps, ctrl.angular_rad_s);
    }
  }

  void maybePublishTelemetry(int64_t now_ns)
  {
    if (has_telem_pub_ && (now_ns - last_telem_pub_ns_) < telemetry_period_ns_) {return;}
    has_telem_pub_ = true;
    last_telem_pub_ns_ = now_ns;

    const patrol_bridge::TelemetryPayload payload = low_level_.buildTelemetry(now_ns);
    if (patrol_bridge::encodeTelemetry(
        payload, telem_raw_msg_.data.data(), telem_raw_msg_.data.size()) ==
      patrol_bridge::kTelemetryFrameBytes)
    {
      telem_raw_pub_->publish(telem_raw_msg_);
    }

    if (telem_json_pub_->get_subscription_count() > 0U) {
      formatTelemetryJson(payload, last_cmd_source_, telem_json_msg_.data);
      telem_json_pub_->publish(telem_json_msg_);
    }
  }

  void pollTelem(int64_t now_ns)
  {
    std::array<uint8_t, kUdpRxBufBytes> buf{};
    for (int iter = 0; iter < kMaxTelemDrain; ++iter) {
      const int n = sock_.recv(buf.data(), buf.size());
      if (n <= 0) {break;}
      if (n != static_cast<int>(sizeof(proto::TelemPacket))) {continue;}
      proto::TelemPacket t{};
      std::memcpy(&t, buf.data(), sizeof(t));
      if (t.magic0 != proto::kTelemMagic0 || t.magic1 != proto::kTelemMagic1 ||
        t.chk != proto::xorChecksum(&t, sizeof(t) - 1U)) {continue;}
      handleTelem(t, now_ns);
    }
  }

  void handleTelem(const proto::TelemPacket & t, int64_t now_ns)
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
    low_level_.onStmTelem(t, last_odom_vx_mps_, now_ns);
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
  std::unique_ptr<patrol_bridge::JoystickIntegrator> joy_;
  patrol_bridge::LowLevelIntegrator low_level_;
  std::string stm_ip_, joy_dev_cfg_, last_joy_label_;
  int cmd_port_ = proto::kDefaultCmdPort;
  sockaddr_in stm_addr_{};
  double wheel_radius_m_ = 0.05, track_width_m_ = 0.30, counts_per_rev_ = 537.6;
  double rpm_target_ = 100.0, cmd_timeout_sec_ = 0.5, v_max_mps_ = 0.0, imu_yaw_offset_deg_ = 0.0;
  bool use_imu_yaw_ = false, publish_tf_ = true, have_diag_ = false,
    tx_ok_ = true, have_prev_ = false;
  bool joy_enabled_ = true, joy_state_init_ = false, prev_joy_connected_ = false;
  bool prev_estop_ = false, has_telem_pub_ = false;
  int prev_joy_err_ = 0;
  int64_t telemetry_period_ns_ = 100000000LL, last_telem_pub_ns_ = 0;
  double x_m_ = 0.0, y_m_ = 0.0, yaw_rad_ = 0.0, last_odom_vx_mps_ = 0.0;
  uint8_t seq_ = 0, diag_ = 0;
  patrol_bridge::CommandSource last_cmd_source_ = patrol_bridge::CommandSource::NONE;
  SteadyClock::time_point last_diag_{}, auto_until_{}, manual_until_{};
  std::array<int32_t, 4> prev_enc_{};
  uint32_t prev_tick_ms_ = 0;
  std_msgs::msg::UInt8MultiArray telem_raw_msg_;
  std_msgs::msg::String telem_json_msg_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_pub_, cur_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr flags_pub_, mode_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr telem_raw_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr telem_json_pub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr diag_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gps_hdop_sub_, batt_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr gps_sat_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr perception_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr auto_srv_, manual_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estop_srv_, clear_estop_srv_;
  rclcpp::TimerBase::SharedPtr loop_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolBridge>());
  rclcpp::shutdown();
  return 0;
}
