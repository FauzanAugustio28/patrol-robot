// Copyright 2026 Patrol Robot Workspace
// Unified Central Robot State Integrator Coordinator (C++17, RAII):
//   1. Localization Sub-Integrator (Dual 2D EKF + non-RTK GPS, bypassable via use_ekf:=false)
//   2. Perception Sub-Integrator (/perception/detections_json -> person alarm & CAM_FAULT)
//   3. Joystick & Arbiter Sub-Integrator (/dev/input/js* USB/BT + safety priority mux)
//   4. Health, FSM & Telemetry Sub-Integrator (16-bit status_bits, geofence, 40 B CRC-16 frame)

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"
#if __has_include("tf2_ros/transform_broadcaster.hpp")
#include "tf2_ros/transform_broadcaster.hpp"
#else
#include "tf2_ros/transform_broadcaster.h"
#endif

#include "patrol_bridge/integrator.hpp"
#include "patrol_bridge/joystick_integrator.hpp"
#include "patrol_bridge/low_level_status.hpp"
#include "patrol_bridge/telemetry_protocol.hpp"

namespace
{

constexpr int64_t kMaxClockSkewNs = 60LL * patrol_bridge::kNsPerSec;  // epoch-mismatch guard
constexpr int64_t kEstopRefreshNs = 100000000LL;  // 10 Hz E-STOP state refresh to bridge
constexpr size_t kStateJsonBufBytes = 1536;
constexpr size_t kTelemJsonBufBytes = 768;
constexpr double kDefaultControlHz = 50.0, kMinControlHz = 10.0, kMaxControlHz = 200.0;
constexpr double kDefaultLoopHz = 20.0, kMinLoopHz = 1.0, kMaxLoopHz = 200.0;
constexpr double kDefaultTelemHz = 10.0, kMinTelemHz = 1.0, kMaxTelemHz = 50.0;
constexpr double kDeg3RoundLimit = 359.9995;  // prevents "%.3f" rounding to 360.000
constexpr double kUnmeasuredVar = 1e6, kLateralVelVar = 0.02;
constexpr int kCmdLogMs = 500, kWarnMs = 2000, kGpsWarnMs = 5000, kClockWarnMs = 10000;

double safeDeg3(double deg) noexcept
{
  const double d = patrol_bridge::normalizeDeg360(deg);
  return (d >= kDeg3RoundLimit) ? 0.0 : d;
}

double noNegZero3(double v) noexcept {return (std::abs(v) < 5e-4) ? 0.0 : v;}
const char * boolJson(bool v) noexcept {return v ? "true" : "false";}
bool isPositive(double v) noexcept {return std::isfinite(v) && v > 0.0;}

geometry_msgs::msg::Quaternion yawToQuat(double yaw_rad) noexcept
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw_rad * 0.5);
  q.w = std::cos(yaw_rad * 0.5);
  return q;
}

void setDiagCov6(std::array<double, 36> & cov, double c0, double c1, double c5) noexcept
{
  cov[0] = c0; cov[7] = c1; cov[35] = c5;
  cov[14] = cov[21] = cov[28] = kUnmeasuredVar;
}

nav_msgs::msg::Odometry makeOdom2D(
  const rclcpp::Time & stamp, const std::string & frame, const std::string & child,
  double x, double y, double yaw, double cov_x, double cov_y, double cov_yaw)
{
  nav_msgs::msg::Odometry msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame;
  msg.child_frame_id = child;
  msg.pose.pose.position.x = x;
  msg.pose.pose.position.y = y;
  msg.pose.pose.orientation = yawToQuat(yaw);
  setDiagCov6(msg.pose.covariance, cov_x, cov_y, cov_yaw);
  return msg;
}

std::string_view trimUpperAscii(std::string_view in, char * buf, size_t cap) noexcept
{
  if (cap == 0U) {return {};}
  size_t a = 0U, b = in.size();
  while (a < b && std::isspace(static_cast<unsigned char>(in[a])) != 0) {++a;}
  while (b > a && std::isspace(static_cast<unsigned char>(in[b - 1U])) != 0) {--b;}
  const size_t len = std::min(b - a, cap - 1U);
  for (size_t i = 0; i < len; ++i) {
    buf[i] = static_cast<char>(std::toupper(static_cast<unsigned char>(in[a + i])));
  }
  buf[len] = '\0';
  return std::string_view(buf, len);
}

void formatTelemetryJson(
  const patrol_bridge::TelemetryPayload & p,
  patrol_bridge::CommandSource cmd_src,
  std::string & out)
{
  char buf[kTelemJsonBufBytes];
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
    out.assign(buf, static_cast<size_t>(std::min<int>(n, static_cast<int>(sizeof(buf) - 1U))));
  } else {
    out = "{}";
  }
}

void formatStateJson(
  double timestamp_sec, bool ekf_enabled, bool mcu_fresh,
  const patrol_bridge::WorldState & ws,
  const patrol_bridge::ControlOutput & ctrl,
  const patrol_bridge::PerceptionState & perc,
  const patrol_bridge::TelemetryPayload & telem,
  std::string & out_json)
{
  auto render = [&](char * dst, size_t cap) {
      return std::snprintf(
        dst, cap,
        "{\"timestamp\":%.3f,\"system_status\":\"%s\",\"ekf_enabled\":%s,"
        "\"localization_mode\":\"%s\","
        "\"fsm\":{\"state\":\"%s\",\"reason\":\"%s\",\"status_bits\":%u,\"mcu_fresh\":%s},"
        "\"control\":{\"source\":\"%s\",\"estop\":%s,\"joy_connected\":%s,"
        "\"joy_active\":%s,\"disconnect_hold\":%s,\"vx\":%.3f,\"wz\":%.3f},"
        "\"perception\":{\"cam_fresh\":%s,\"cam_fault\":%s,\"person_alarm\":%s,"
        "\"persons_now\":%u,\"cnt_person\":%u},"
        "\"gps\":{\"valid\":%s,\"fused\":%s,\"zupt_frozen\":%s,\"datum_ready\":%s,"
        "\"datum_status\":\"%s\",\"datum_samples\":%d,\"datum_target\":%d,\"satellites\":%d,"
        "\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.2f,\"x\":%.3f,\"y\":%.3f,"
        "\"hdop\":%.2f,\"hdop_ok\":%s,\"hdop_source\":\"%s\",\"sigma_m\":%.2f,"
        "\"mahalanobis_d2\":%.2f,\"cov_scale\":%.2f,\"cog_fused\":%s,\"mag_bias_deg\":%.2f},"
        "\"imu\":{\"valid\":%s,\"heading_deg\":%.3f,\"yaw_rate_rad_s\":%.4f,"
        "\"accel_x\":%.3f,\"accel_y\":%.3f,\"roll_deg\":%.2f,\"pitch_deg\":%.2f},"
        "\"ekf\":{\"valid\":%s,\"x\":%.3f,\"y\":%.3f,\"heading_deg\":%.3f,"
        "\"vx\":%.3f,\"vy\":%.3f,\"wz\":%.3f,\"pose_cov_xy\":%.4f,\"pose_cov_yaw\":%.4f},"
        "\"robot_heading\":{\"deg\":%.3f,\"rad\":%.6f,\"source\":\"%s\"},"
        "\"odom\":{\"valid\":%s,\"x\":%.3f,\"y\":%.3f,\"yaw_deg\":%.3f,"
        "\"yaw_rad\":%.6f,\"vx\":%.3f,\"wz\":%.3f}}",
        timestamp_sec, patrol_bridge::systemHealthName(ws.system_status), boolJson(ekf_enabled),
        patrol_bridge::localizationModeName(ws.localization_mode),
        patrol_bridge::fsmStateName(static_cast<patrol_bridge::FsmState>(telem.fsm_state)),
        patrol_bridge::fsmReasonName(static_cast<patrol_bridge::FsmReason>(telem.fsm_reason)),
        static_cast<unsigned>(telem.status_bits), boolJson(mcu_fresh),
        patrol_bridge::commandSourceName(ctrl.source), boolJson(ctrl.estop_active),
        boolJson(ctrl.joy_connected), boolJson(ctrl.joy_active), boolJson(ctrl.disconnect_hold),
        noNegZero3(ctrl.linear_mps), noNegZero3(ctrl.angular_rad_s),
        boolJson(perc.cam_fresh), boolJson(perc.cam_fault), boolJson(perc.person_alarm),
        static_cast<unsigned>(perc.persons_now), static_cast<unsigned>(perc.cnt_person),
        boolJson(ws.gps.valid), boolJson(ws.gps.fused), boolJson(ws.gps.zupt_frozen),
        boolJson(ws.gps.datum_ready), patrol_bridge::datumStatusName(ws.gps.datum_status),
        ws.gps.datum_samples, ws.gps.datum_target_samples, ws.gps.satellites,
        ws.gps.lat, ws.gps.lon, noNegZero3(ws.gps.alt), noNegZero3(ws.gps.x), noNegZero3(ws.gps.y),
        ws.gps.hdop, boolJson(ws.gps.hdop_ok),
        patrol_bridge::hdopSourceName(ws.gps.hdop_source), ws.gps.sigma_m,
        ws.gps.mahalanobis_d2, ws.gps.cov_inflation_scale,
        boolJson(ws.gps.cog_fused), noNegZero3(ws.gps.mag_yaw_bias_deg),
        boolJson(ws.imu.valid), safeDeg3(ws.imu.heading_deg), ws.imu.yaw_rate_rad_s,
        noNegZero3(ws.imu.accel_x), noNegZero3(ws.imu.accel_y),
        noNegZero3(ws.imu.roll_deg), noNegZero3(ws.imu.pitch_deg),
        boolJson(ws.ekf.valid), noNegZero3(ws.ekf.x), noNegZero3(ws.ekf.y),
        safeDeg3(ws.ekf.heading_deg), noNegZero3(ws.ekf.vx), noNegZero3(ws.ekf.vy),
        noNegZero3(ws.ekf.wz), ws.ekf.cov_xy, ws.ekf.cov_yaw,
        safeDeg3(ws.fused_heading_deg), ws.fused_heading_rad,
        patrol_bridge::headingSourceName(ws.heading_source),
        boolJson(ws.odom.valid), noNegZero3(ws.odom.x), noNegZero3(ws.odom.y),
        safeDeg3(ws.odom.yaw_deg), ws.odom.yaw_rad,
        noNegZero3(ws.odom.vx), noNegZero3(ws.odom.wz));
    };

  char buf[kStateJsonBufBytes];
  const int n = render(buf, sizeof(buf));
  if (n <= 0) {out_json = "{}"; return;}
  if (static_cast<size_t>(n) < sizeof(buf)) {out_json.assign(buf, static_cast<size_t>(n)); return;}
  out_json.resize(static_cast<size_t>(n) + 1U);
  render(out_json.data(), out_json.size());
  out_json.resize(static_cast<size_t>(n));
}

}  // namespace

class PatrolIntegratorNode : public rclcpp::Node
{
public:
  PatrolIntegratorNode()
  : Node("patrol_integrator")
  {
    const auto require = [this](bool ok, const char * msg) {
        if (!ok) {RCLCPP_FATAL(get_logger(), "%s", msg); throw std::invalid_argument(msg);}
      };
    const auto nonEmpty = [&](const char * name, const char * def) {
        auto val = declare_parameter<std::string>(name, def);
        require(!val.empty(), "Parameter string/topik tidak boleh kosong");
        return val;
      };
    const auto param = [this](const char * name, auto & dst) {
        using T = std::decay_t<decltype(dst)>;
        dst = declare_parameter<T>(name, dst);
      };

    // Topic contract parameters (Localization, Low-Level, Perception, Communication).
    const auto gps_fix_topic = nonEmpty("gps_fix_topic", "/gps/fix");
    const auto gps_hdop_topic = nonEmpty("gps_hdop_topic", "/gps/hdop");
    const auto gps_satellites_topic = nonEmpty("gps_satellites_topic", "/gps/satellites");
    const auto gps_odom_topic = nonEmpty("gps_odom_topic", "/odometry/gps");
    const auto imu_topic = nonEmpty("imu_topic", "/imu/data");
    const auto heading_topic = nonEmpty("heading_topic", "/robot/heading");
    const auto ekf_topic = nonEmpty("ekf_topic", "/odometry/filtered");
    const auto odom_topic = nonEmpty("odom_topic", "/odom");
    const auto state_topic = nonEmpty("state_topic", "/integrator/state");
    const auto heading_out_topic = nonEmpty("heading_out_topic", "/integrator/heading_deg");
    const auto perception_topic = nonEmpty("perception_topic", "/perception/detections_json");
    const auto cmd_vel_in_topic = nonEmpty("cmd_vel_in_topic", "/cmd_vel");
    const auto ll_cmd_vel_topic = nonEmpty("low_level_cmd_vel_topic", "/low_level/cmd_vel");
    const auto ll_estop_topic = nonEmpty("low_level_estop_topic", "/low_level/estop");
    const auto ll_cmd_topic = nonEmpty("low_level_cmd_topic", "/low_level/cmd");
    const auto ll_status_topic = nonEmpty("low_level_status_topic", "/low_level/status");
    const auto battery_topic = nonEmpty("battery_topic", "/low_level/battery_v");
    const auto comm_telem_raw_topic = nonEmpty("comm_telemetry_raw_topic", "/comm/telemetry_raw");
    const auto comm_telem_json_topic = nonEmpty(
      "comm_telemetry_json_topic", "/comm/telemetry_json");
    const auto comm_cmd_topic = nonEmpty("comm_cmd_topic", "/comm/cmd");
    map_frame_ = nonEmpty("map_frame", "map");
    odom_frame_ = nonEmpty("odom_frame", "odom");
    base_frame_ = nonEmpty("base_frame", "base_link");

    require(
      cmd_vel_in_topic != ll_cmd_vel_topic,
      "cmd_vel_in_topic dan low_level_cmd_vel_topic tidak boleh sama (mencegah topic loop)");

    // Coordinator frequencies.
    double control_hz = kDefaultControlHz;
    double loop_hz = kDefaultLoopHz;
    double telemetry_hz = kDefaultTelemHz;
    param("control_hz", control_hz);
    param("loop_hz", loop_hz);
    param("telemetry_hz", telemetry_hz);
    require(
      std::isfinite(control_hz) && control_hz >= kMinControlHz && control_hz <= kMaxControlHz &&
      std::isfinite(loop_hz) && loop_hz >= kMinLoopHz && loop_hz <= kMaxLoopHz &&
      std::isfinite(telemetry_hz) && telemetry_hz >= kMinTelemHz && telemetry_hz <= kMaxTelemHz,
      "Frekuensi control_hz / loop_hz / telemetry_hz tidak valid");

    // 1. Localization Sub-Integrator (Dual 2D EKF + non-RTK GPS).
    patrol_bridge::IntegratorConfig loc_cfg;
    param("use_ekf", loc_cfg.ekf_enabled);
    param("use_internal_ekf", loc_cfg.use_internal_ekf);
    param("odom_fuse_abs_yaw", loc_cfg.odom_fuse_abs_yaw);
    param("imu_yaw_decorr_scale", loc_cfg.imu_yaw_decorr_scale);
    param("gps_timeout_sec", loc_cfg.gps_timeout_sec);
    param("imu_timeout_sec", loc_cfg.imu_timeout_sec);
    param("ekf_timeout_sec", loc_cfg.ekf_timeout_sec);
    param("odom_timeout_sec", loc_cfg.odom_timeout_sec);
    param("max_hdop", loc_cfg.max_hdop);
    param("gps_hdop_scale_m", loc_cfg.gps_hdop_scale_m);
    param("gps_min_std_m", loc_cfg.gps_min_std_m);
    param("gps_mahalanobis_gate", loc_cfg.gps_mahalanobis_gate);
    param("gps_resync_rejects", loc_cfg.gps_resync_rejects);
    param("gps_adaptive_cov_enabled", loc_cfg.gps_adaptive_cov_enabled);
    param("gps_adaptive_d2_ref", loc_cfg.gps_adaptive_d2_ref);
    param("gps_adaptive_gain", loc_cfg.gps_adaptive_gain);
    param("gps_adaptive_scale_min", loc_cfg.gps_adaptive_scale_min);
    param("gps_adaptive_scale_max", loc_cfg.gps_adaptive_scale_max);
    param("cog_enabled", loc_cfg.cog_enabled);
    param("cog_min_vx_mps", loc_cfg.cog_min_vx_mps);
    param("cog_max_wz_rad_s", loc_cfg.cog_max_wz_rad_s);
    param("cog_max_hdop", loc_cfg.cog_max_hdop);
    param("cog_min_satellites", loc_cfg.cog_min_satellites);
    param("cog_min_disp_m", loc_cfg.cog_min_disp_m);
    param("cog_yaw_var_rad2", loc_cfg.cog_yaw_var_rad2);
    param("cog_max_innov_rad", loc_cfg.cog_max_innov_rad);
    param("cog_bias_alpha", loc_cfg.cog_bias_alpha);
    param("cog_max_bias_rad", loc_cfg.cog_max_bias_rad);
    param("datum_avg_samples", loc_cfg.datum_avg_samples);
    param("datum_avg_timeout_sec", loc_cfg.datum_avg_timeout_sec);
    param("datum_max_hdop", loc_cfg.datum_max_hdop);
    param("datum_min_satellites", loc_cfg.datum_min_satellites);
    param("datum_require_satellites", loc_cfg.datum_require_satellites);
    param("zupt_enabled", loc_cfg.zupt_enabled);
    param("zupt_enter_vx_mps", loc_cfg.zupt_enter_vx_mps);
    param("zupt_enter_wz_rad_s", loc_cfg.zupt_enter_wz_rad_s);
    param("zupt_exit_vx_mps", loc_cfg.zupt_exit_vx_mps);
    param("zupt_exit_wz_rad_s", loc_cfg.zupt_exit_wz_rad_s);
    param("zupt_enter_debounce_sec", loc_cfg.zupt_enter_debounce_sec);
    param("zupt_exit_debounce_sec", loc_cfg.zupt_exit_debounce_sec);
    param("heading_in_degrees", loc_cfg.heading_in_degrees);
    param("publish_tf", publish_tf_);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double datum_lat = declare_parameter<double>("datum_lat", nan);
    const double datum_lon = declare_parameter<double>("datum_lon", nan);
    const double datum_alt = declare_parameter<double>("datum_alt", 0.0);
    require(
      std::isfinite(datum_lat) == std::isfinite(datum_lon),
      "Parameter datum_lat dan datum_lon harus diisi bersamaan");
    if (std::isfinite(datum_lat)) {
      loc_cfg.has_fixed_datum = true;
      loc_cfg.datum_lat_deg = datum_lat;
      loc_cfg.datum_lon_deg = datum_lon;
      loc_cfg.datum_alt_m = datum_alt;
    }
    require(loc_cfg.isValid(), "Parameter konfigurasi localization/EKF tidak valid");

    // 2. Perception Sub-Integrator parameters.
    patrol_bridge::PerceptionConfig perc_cfg;
    param("cam_timeout_sec", perc_cfg.cam_timeout_sec);
    param("person_cooldown_sec", perc_cfg.person_cooldown_sec);
    require(perc_cfg.isValid(), "Parameter konfigurasi perception tidak valid");

    // 3. Joystick & Priority Arbiter Sub-Integrator parameters.
    double wheel_radius_m = 0.05, track_width_m = 0.30, rpm_target = 100.0;
    double cmd_vel_timeout = 0.5;
    param("wheel_radius", wheel_radius_m);
    param("track_width", track_width_m);
    param("rpm_target", rpm_target);
    param("cmd_vel_timeout", cmd_vel_timeout);
    require(
      isPositive(wheel_radius_m) && isPositive(track_width_m) &&
      isPositive(rpm_target) && isPositive(cmd_vel_timeout),
      "Parameter kinematika/cmd_vel_timeout tidak valid");

    const double v_max_mps = rpm_target * 2.0 * patrol_bridge::kPi * wheel_radius_m / 60.0;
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
    joy_cfg.max_linear_mps = v_max_mps;
    joy_cfg.max_angular_rad_s = 2.0 * v_max_mps / track_width_m;
    joy_cfg.ros_cmd_timeout_sec = cmd_vel_timeout;
    joy_cfg.disconnect_hold_sec = declare_parameter<double>("joy_disconnect_hold_sec", 1.0);
    joy_cfg.joy_idle_timeout_sec = declare_parameter<double>("joy_idle_timeout_sec", 0.0);
    require(joy_cfg.isValid(), "Parameter konfigurasi joystick/arbiter tidak valid");

    // 4. Health, FSM & Telemetry Sub-Integrator parameters.
    patrol_bridge::LowLevelConfig telem_cfg;
    const int proto_ver = declare_parameter<int>("protocol_version",
        static_cast<int>(patrol_bridge::kTelemProtoVersion));
    const int robot_id = declare_parameter<int>("robot_id", 1);
    require(
      proto_ver >= 0 && proto_ver <= 15 && robot_id >= 0 && robot_id <= 15,
      "Parameter protocol_version dan robot_id harus 0..15");
    telem_cfg.protocol_version = static_cast<uint8_t>(proto_ver);
    telem_cfg.robot_id = static_cast<uint8_t>(robot_id);
    telem_cfg.gps_timeout_sec = loc_cfg.gps_timeout_sec;
    telem_cfg.cam_timeout_sec = perc_cfg.cam_timeout_sec;
    telem_cfg.person_cooldown_sec = perc_cfg.person_cooldown_sec;
    telem_cfg.gps_hdop_scale_m = loc_cfg.gps_hdop_scale_m;
    telem_cfg.gps_min_std_m = loc_cfg.gps_min_std_m;
    param("mcu_timeout_sec", telem_cfg.mcu_timeout_sec);
    param("batt_timeout_sec", telem_cfg.batt_timeout_sec);
    param("bumper_cooldown_sec", telem_cfg.bumper_cooldown_sec);
    param("stall_duration_sec", telem_cfg.stall_duration_sec);
    param("stall_pwm_thresh", telem_cfg.stall_pwm_thresh);
    param("stall_rpm_thresh", telem_cfg.stall_rpm_thresh);
    param("batt_low_v", telem_cfg.batt_low_v);
    param("batt_critical_v", telem_cfg.batt_critical_v);
    param("geofence_radius_m", telem_cfg.geofence_radius_m);

    const double ref_lat = declare_parameter<double>("ref_lat", nan);
    const double ref_lon = declare_parameter<double>("ref_lon", nan);
    require(
      std::isfinite(ref_lat) == std::isfinite(ref_lon),
      "Parameter ref_lat dan ref_lon harus diisi bersamaan");
    if (std::isfinite(ref_lat)) {
      telem_cfg.has_ref_latlon = true;
      telem_cfg.ref_lat_deg = ref_lat;
      telem_cfg.ref_lon_deg = ref_lon;
    } else if (loc_cfg.has_fixed_datum) {
      telem_cfg.has_ref_latlon = true;
      telem_cfg.ref_lat_deg = loc_cfg.datum_lat_deg;
      telem_cfg.ref_lon_deg = loc_cfg.datum_lon_deg;
    }
    require(telem_cfg.isValid(), "Parameter konfigurasi health/FSM/telemetry tidak valid");

    // Instantiate all 4 modular RAII sub-integrators.
    use_ekf_ = loc_cfg.ekf_enabled;
    use_internal_ekf_ = loc_cfg.ekf_enabled && loc_cfg.use_internal_ekf;
    gps_timeout_ns_ = patrol_bridge::secToNs(loc_cfg.gps_timeout_sec);
    imu_timeout_ns_ = patrol_bridge::secToNs(loc_cfg.imu_timeout_sec);
    odom_timeout_ns_ = patrol_bridge::secToNs(loc_cfg.odom_timeout_sec);
    joy_enabled_ = joy_cfg.enabled;
    joy_dev_cfg_ = joy_cfg.dev;
    control_period_ns_ = static_cast<int64_t>(1e9 / control_hz);
    state_period_ns_ = static_cast<int64_t>(1e9 / loop_hz);
    telemetry_period_ns_ = static_cast<int64_t>(1e9 / telemetry_hz);

    localization_ = patrol_bridge::PatrolIntegrator(loc_cfg);
    perception_ = patrol_bridge::PerceptionSubIntegrator(perc_cfg);
    joystick_ = std::make_unique<patrol_bridge::JoystickIntegrator>(joy_cfg);
    health_telemetry_ = patrol_bridge::LowLevelIntegrator(telem_cfg);

    state_msg_.data.reserve(kStateJsonBufBytes);
    telem_raw_msg_.data.resize(patrol_bridge::kTelemetryFrameBytes, 0U);
    telem_json_msg_.data.reserve(kTelemJsonBufBytes);

    // Publishers: Localization, Low-Level Control, and Communication Telemetry.
    state_pub_ = create_publisher<std_msgs::msg::String>(state_topic, 10);
    heading_pub_ = create_publisher<std_msgs::msg::Float64>(heading_out_topic, 10);
    gps_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(gps_odom_topic, 10);
    ll_cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(ll_cmd_vel_topic, 20);
    ll_estop_pub_ = create_publisher<std_msgs::msg::Bool>(ll_estop_topic, 10);
    ll_cmd_pub_ = create_publisher<std_msgs::msg::String>(ll_cmd_topic, 10);
    comm_telem_raw_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(
      comm_telem_raw_topic, 10);
    comm_telem_json_pub_ = create_publisher<std_msgs::msg::String>(comm_telem_json_topic, 10);
    if (use_internal_ekf_) {
      ekf_pub_ = create_publisher<nav_msgs::msg::Odometry>(ekf_topic, 20);
      if (publish_tf_) {tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);}
    }

    setupSubscriptions(
      gps_fix_topic, gps_hdop_topic, gps_satellites_topic,
      imu_topic, heading_topic, ekf_topic, odom_topic,
      perception_topic, cmd_vel_in_topic, ll_status_topic,
      battery_topic, comm_cmd_topic);

    setupServices();

    const double tick_hz = std::max({control_hz, loop_hz, telemetry_hz});
    const int64_t tick_period_ns = static_cast<int64_t>(1e9 / tick_hz);
    timer_slack_ns_ = std::min<int64_t>(2000000LL, tick_period_ns / 4LL);
    const auto period = std::chrono::nanoseconds(tick_period_ns);
    timer_ = create_wall_timer(period, [this]() {onCoordinatorTick();});

    RCLCPP_INFO(
      get_logger(),
      "Patrol Integrator Coordinator aktif (tick=%.1f Hz | ctrl=%.1f Hz | state=%.1f Hz | "
      "telem=%.1f Hz | EKF=%s | TF=%s | Joy=%s (%s))",
      tick_hz, control_hz, loop_hz, telemetry_hz,
      use_ekf_ ? (use_internal_ekf_ ? "INTERNAL" : "EXTERNAL") : "BYPASS",
      (use_internal_ekf_ && publish_tf_) ? "ON" : "OFF",
      joy_cfg.enabled ? "ON" : "OFF", joy_cfg.dev.c_str());
  }

  ~PatrolIntegratorNode() override
  {
    if (joystick_) {joystick_->shutdown();}
  }

private:
  using SteadyClock = std::chrono::steady_clock;

  static int64_t steadyNowNs() noexcept
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      SteadyClock::now().time_since_epoch()).count();
  }

  int64_t rosNowNs() {return get_clock()->now().nanoseconds();}

  int64_t resolveStampNs(const builtin_interfaces::msg::Time & stamp, int64_t now_ns)
  {
    const int64_t stamp_ns =
      static_cast<int64_t>(stamp.sec) * patrol_bridge::kNsPerSec +
      static_cast<int64_t>(stamp.nanosec);
    if (stamp_ns <= 0) {return now_ns;}
    const int64_t diff_ns = now_ns - stamp_ns;
    if (std::abs(diff_ns) > kMaxClockSkewNs) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kClockWarnMs,
        "Selisih timestamp sensor >60s (beda epoch clock); fallback ke waktu terima lokal");
      return now_ns;
    }
    return (diff_ns < 0) ? now_ns : stamp_ns;
  }

  bool acceptStampNs(
    const builtin_interfaces::msg::Time & stamp, int64_t timeout_ns, int64_t & out_ns)
  {
    const int64_t now_ns = rosNowNs();
    out_ns = resolveStampNs(stamp, now_ns);
    return (now_ns - out_ns) <= timeout_ns;
  }

  void publishLowLevelCmd(const char * cmd)
  {
    std_msgs::msg::String msg;
    msg.data = cmd;
    ll_cmd_pub_->publish(msg);
  }

  void publishLowLevelEstop(bool active, int64_t steady_ns)
  {
    std_msgs::msg::Bool msg;
    msg.data = active;
    ll_estop_pub_->publish(msg);
    has_estop_pub_ = true;
    last_estop_pub_val_ = active;
    last_estop_pub_ns_ = steady_ns;
  }

  void handleCommCmd(std::string_view raw)
  {
    char buf[32];
    const std::string_view cmd = trimUpperAscii(raw, buf, sizeof(buf));
    if (cmd.empty()) {return;}

    const int64_t steady_ns = steadyNowNs();
    if (cmd == "ESTOP") {
      joystick_->setExternalEstop(true);
      publishLowLevelEstop(true, steady_ns);
      publishLowLevelCmd("MANUAL");
      geometry_msgs::msg::Twist zero{};
      ll_cmd_vel_pub_->publish(zero);
      RCLCPP_ERROR(get_logger(), "[COMM_CMD] E-STOP diaktifkan dari link komunikasi");
    } else if (cmd == "CLEAR_ESTOP" || cmd == "RESET_ESTOP") {
      joystick_->setExternalEstop(false);
      if (joystick_->clearEstop()) {
        publishLowLevelEstop(false, steady_ns);
        RCLCPP_INFO(get_logger(), "[COMM_CMD] E-STOP dibersihkan");
      } else {
        RCLCPP_WARN(
          get_logger(),
          "[COMM_CMD] Gagal membersihkan E-STOP (tombol E-STOP aktif / stik belum di tengah)");
      }
    } else if (cmd == "MANUAL") {
      publishLowLevelCmd("MANUAL");
      RCLCPP_INFO(get_logger(), "[COMM_CMD] Perintah mode MANUAL diteruskan ke bridge");
    } else if (cmd == "AUTO") {
      if (joystick_->isEstopActive()) {
        RCLCPP_WARN(get_logger(), "[COMM_CMD] AUTO ditolak: E-STOP aktif");
      } else {
        publishLowLevelCmd("AUTO");
        RCLCPP_INFO(get_logger(), "[COMM_CMD] Perintah mode AUTO diteruskan ke bridge");
      }
    } else if (cmd == "RESET") {
      publishLowLevelCmd("RESET");
    } else if (cmd == "RESET_COUNTERS") {
      perception_.resetCounter();
      health_telemetry_.resetCounters();
      RCLCPP_INFO(get_logger(), "[COMM_CMD] Counter bumper/stall/person direset ke 0");
    } else if (cmd.size() > 5U && cmd.substr(0, 5U) == "DIAG:") {
      if (!joystick_->isEstopActive()) {
        publishLowLevelCmd(buf);
      }
    }
  }

  void setupSubscriptions(
    const std::string & gps_fix_topic, const std::string & gps_hdop_topic,
    const std::string & gps_satellites_topic,
    const std::string & imu_topic, const std::string & heading_topic,
    const std::string & ekf_topic, const std::string & odom_topic,
    const std::string & perception_topic, const std::string & cmd_vel_in_topic,
    const std::string & ll_status_topic, const std::string & battery_topic,
    const std::string & comm_cmd_topic)
  {
    gps_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      gps_fix_topic, 10, [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr m) {
        const int64_t steady_ns = steadyNowNs();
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
        health_telemetry_.onGpsFix(m->latitude, m->longitude, fix_type, hacc_m, steady_ns);

        int64_t stamp_ns = 0;
        if (!acceptStampNs(m->header.stamp, gps_timeout_ns_, stamp_ns)) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kGpsWarnMs, "GPS fix basi, diabaikan");
          return;
        }
        if (!localization_.onGpsFix(
            m->latitude, m->longitude, m->status.status,
            sensor_msgs::msg::NavSatStatus::STATUS_FIX, m->position_covariance_type,
            sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN,
            m->position_covariance[0], m->position_covariance[4], stamp_ns, m->altitude))
        {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), kGpsWarnMs,
            "GPS fix tidak valid (status=%d, lat=%.4f, lon=%.4f)",
            m->status.status, m->latitude, m->longitude);
        }
      });

    gps_hdop_sub_ = create_subscription<std_msgs::msg::Float32>(
      gps_hdop_topic, 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        const double hdop = static_cast<double>(m->data);
        health_telemetry_.onGpsHdop(hdop, steadyNowNs());
        if (!localization_.onGpsHdop(hdop, rosNowNs())) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kGpsWarnMs, "GPS HDOP tidak valid");
        }
      });

    gps_sat_sub_ = create_subscription<std_msgs::msg::Int32>(
      gps_satellites_topic, 10, [this](std_msgs::msg::Int32::ConstSharedPtr m) {
        health_telemetry_.onGpsSatellites(m->data, steadyNowNs());
        localization_.onGpsSatellites(m->data, rosNowNs());
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, 20, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        int64_t stamp_ns = 0;
        if (!acceptStampNs(m->header.stamp, imu_timeout_ns_, stamp_ns)) {return;}
        const double cov_yaw =
        (m->orientation_covariance[0] < 0.0) ? -1.0 : m->orientation_covariance[8];
        const double cov_gz =
        (m->angular_velocity_covariance[0] < 0.0) ? -1.0 : m->angular_velocity_covariance[8];
        if (!localization_.onImu(
            m->orientation.x, m->orientation.y, m->orientation.z, m->orientation.w,
            m->angular_velocity.z, m->linear_acceleration.x, m->linear_acceleration.y,
            stamp_ns, cov_yaw, cov_gz))
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnMs, "Data IMU ditolak");
        }
      });

    heading_sub_ = create_subscription<std_msgs::msg::Float64>(
      heading_topic, 20, [this](std_msgs::msg::Float64::ConstSharedPtr m) {
        if (!localization_.onDirectHeading(m->data, rosNowNs())) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnMs, "Direct heading tidak valid");
        }
      });

    if (use_ekf_ && !use_internal_ekf_) {
      ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        ekf_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const int64_t stamp_ns = resolveStampNs(m->header.stamp, rosNowNs());
          if (!localization_.onEkf(
              m->pose.pose.position.x, m->pose.pose.position.y,
              m->pose.pose.orientation.x, m->pose.pose.orientation.y,
              m->pose.pose.orientation.z, m->pose.pose.orientation.w,
              m->twist.twist.linear.x, m->twist.twist.linear.y, m->twist.twist.angular.z,
              m->pose.covariance[0], m->pose.covariance[7], m->pose.covariance[35], stamp_ns))
          {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnMs, "EKF Odometry ditolak");
          }
        });
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        int64_t stamp_ns = 0;
        if (!acceptStampNs(m->header.stamp, odom_timeout_ns_, stamp_ns)) {return;}
        if (!localization_.onOdom(
            m->pose.pose.position.x, m->pose.pose.position.y,
            m->pose.pose.orientation.x, m->pose.pose.orientation.y,
            m->pose.pose.orientation.z, m->pose.pose.orientation.w,
            m->twist.twist.linear.x, m->twist.twist.angular.z,
            stamp_ns, m->twist.covariance[0], m->twist.covariance[35]))
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnMs, "Data Odometry ditolak");
        }
      });

    perception_sub_ = create_subscription<std_msgs::msg::String>(
      perception_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        perception_.onDetectionsJson(m->data, steadyNowNs());
      });

    cmd_vel_in_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_in_topic, 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!std::isfinite(m->linear.x) || !std::isfinite(m->angular.z)) {return;}
        joystick_->onRosCmdVel(m->linear.x, m->angular.z, steadyNowNs());
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), kCmdLogMs,
          "[SUB /cmd_vel] lin=%.2f m/s, ang=%.2f rad/s", m->linear.x, m->angular.z);
      });

    ll_status_sub_ = create_subscription<std_msgs::msg::String>(
      ll_status_topic, 20, [this](std_msgs::msg::String::ConstSharedPtr m) {
        patrol_bridge::LowLevelMcuStatus st{};
        if (patrol_bridge::parseLowLevelStatusJson(m->data, st)) {
          health_telemetry_.onMcuStatus(st, steadyNowNs());
        }
      });

    batt_sub_ = create_subscription<std_msgs::msg::Float32>(
      battery_topic, 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        health_telemetry_.onBatteryVoltage(static_cast<double>(m->data), steadyNowNs());
      });

    comm_cmd_sub_ = create_subscription<std_msgs::msg::String>(
      comm_cmd_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        handleCommCmd(m->data);
      });
  }

  void setupServices()
  {
    estop_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/set_estop", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        const int64_t steady_ns = steadyNowNs();
        joystick_->setExternalEstop(true);
        publishLowLevelEstop(true, steady_ns);
        publishLowLevelCmd("MANUAL");
        geometry_msgs::msg::Twist zero{};
        ll_cmd_vel_pub_->publish(zero);
        res->success = true;
        res->message = "E-STOP diaktifkan; kecepatan dikunci 0 dan mode MANUAL dikirim";
      });

    clear_estop_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/clear_estop", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        joystick_->setExternalEstop(false);
        res->success = joystick_->clearEstop();
        if (res->success) {
          publishLowLevelEstop(false, steadyNowNs());
        }
        res->message = res->success ?
        "E-STOP dibersihkan" :
        "Gagal membersihkan E-STOP (pastikan tombol E-STOP dilepas & stik di posisi tengah)";
      });
  }

  void logJoystickConnection(bool connected, int err)
  {
    const bool perm_err = (err == EACCES || err == EPERM);
    const std::string & dev =
      joystick_->activeDevice().empty() ? joy_dev_cfg_ : joystick_->activeDevice();
    if (!joy_state_init_ || connected != prev_joy_connected_) {
      if (connected) {
        last_joy_label_ = dev + " (" + joystick_->deviceName() + ")";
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

  void stepJoystickAndArbiter(int64_t steady_ns)
  {
    const patrol_bridge::ControlOutput ctrl = joystick_->poll(steady_ns);
    if (joy_enabled_) {
      logJoystickConnection(ctrl.joy_connected, joystick_->lastOpenError());
    }

    if (ctrl.estop_active != prev_estop_) {
      prev_estop_ = ctrl.estop_active;
      if (ctrl.estop_active) {
        RCLCPP_ERROR(get_logger(), "[SAFETY] E-STOP AKTIF -> motor dikunci 0 & mode MANUAL");
      } else {
        RCLCPP_INFO(get_logger(), "[SAFETY] E-STOP dibersihkan");
      }
    }

    last_ctrl_ = ctrl;
    health_telemetry_.onSafetyInput(ctrl.estop_active, ctrl.disconnect_hold);

    geometry_msgs::msg::Twist cmd_out;
    cmd_out.linear.x = ctrl.linear_mps;
    cmd_out.angular.z = ctrl.angular_rad_s;
    ll_cmd_vel_pub_->publish(cmd_out);

    if (!has_estop_pub_ || ctrl.estop_active != last_estop_pub_val_ ||
      (steady_ns - last_estop_pub_ns_) >= kEstopRefreshNs)
    {
      publishLowLevelEstop(ctrl.estop_active, steady_ns);
    }

    if (ctrl.req_manual) {
      publishLowLevelCmd("MANUAL");
    } else if (ctrl.req_auto && !ctrl.estop_active) {
      publishLowLevelCmd("AUTO");
    }

    if (ctrl.joy_active) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), kCmdLogMs,
        "[JOYSTICK] lin=%.2f m/s, ang=%.2f rad/s", ctrl.linear_mps, ctrl.angular_rad_s);
    }
  }

  void publishInternalEkf(const rclcpp::Time & stamp, const patrol_bridge::WorldState & ws)
  {
    auto msg = makeOdom2D(
      stamp, map_frame_, base_frame_, ws.ekf.x, ws.ekf.y, ws.ekf.heading_rad,
      ws.ekf.cov_x, ws.ekf.cov_y, ws.ekf.cov_yaw);
    msg.twist.twist.linear.x = ws.ekf.vx;
    msg.twist.twist.linear.y = ws.ekf.vy;
    msg.twist.twist.angular.z = ws.ekf.wz;
    setDiagCov6(msg.twist.covariance, ws.ekf.cov_vx, kLateralVelVar, ws.ekf.cov_wz);
    ekf_pub_->publish(msg);
    if (!tf_) {return;}

    auto sendTf = [&](const std::string & parent, const std::string & child,
      const patrol_bridge::Pose2D & p) {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = stamp;
        tf.header.frame_id = parent;
        tf.child_frame_id = child;
        tf.transform.translation.x = p.x;
        tf.transform.translation.y = p.y;
        tf.transform.rotation = yawToQuat(p.yaw);
        tf_->sendTransform(tf);
      };
    sendTf(map_frame_, odom_frame_, ws.map_to_odom);
    sendTf(odom_frame_, base_frame_, ws.odom_filtered_pose);
  }

  void publishGpsOdom(const rclcpp::Time & stamp, const patrol_bridge::WorldState & ws)
  {
    gps_odom_pub_->publish(
      makeOdom2D(
        stamp, map_frame_, base_frame_, ws.gps.x, ws.gps.y, ws.fused_heading_rad,
        ws.gps.var_x, ws.gps.var_y, kUnmeasuredVar));
  }

  void stepLocalization(const rclcpp::Time & ros_now)
  {
    const auto ws = localization_.step(ros_now.nanoseconds());
    last_ws_ = ws;

    if (!localization_.datumReady() &&
      ws.gps.datum_status == patrol_bridge::DatumStatus::COLLECTING &&
      ws.gps.datum_samples != prev_datum_samples_)
    {
      prev_datum_samples_ = ws.gps.datum_samples;
      RCLCPP_INFO(
        get_logger(), "Pengumpulan datum GPS ENU: %d/%d sampel (HDOP=%.2f, sat=%d)",
        ws.gps.datum_samples, ws.gps.datum_target_samples, ws.gps.hdop, ws.gps.satellites);
    }
    if (!logged_datum_ && localization_.datumReady()) {
      logged_datum_ = true;
      health_telemetry_.setRefLatLon(localization_.datumLat(), localization_.datumLon());
      if (localization_.datumStatus() == patrol_bridge::DatumStatus::LOCKED_FALLBACK) {
        RCLCPP_WARN(
          get_logger(),
          "Timeout pengumpulan datum: mengunci datum fallback dari %d/%d fix di "
          "lat=%.7f, lon=%.7f, alt=%.2f m",
          localization_.datumUsedSamples(), localization_.datumTargetSamples(),
          localization_.datumLat(), localization_.datumLon(), localization_.datumAlt());
      } else {
        RCLCPP_INFO(
          get_logger(),
          "Datum GPS ENU terkunci (rata-rata %d/%d fix) di lat=%.7f, lon=%.7f, alt=%.2f m",
          localization_.datumUsedSamples(), localization_.datumTargetSamples(),
          localization_.datumLat(), localization_.datumLon(), localization_.datumAlt());
      }
    }
    if (ws.gps.zupt_frozen != prev_zupt_frozen_) {
      prev_zupt_frozen_ = ws.gps.zupt_frozen;
      RCLCPP_INFO(
        get_logger(), "ZUPT GPS freeze -> %s",
        ws.gps.zupt_frozen ? "FROZEN (diam)" : "ACTIVE (bergerak)");
    }
    if (!has_prev_ || ws.system_status != prev_health_ ||
      ws.localization_mode != prev_mode_ || ws.heading_source != prev_src_)
    {
      has_prev_ = true;
      prev_health_ = ws.system_status;
      prev_mode_ = ws.localization_mode;
      prev_src_ = ws.heading_source;
      RCLCPP_INFO(
        get_logger(), "Status -> %s | mode=%s | heading_src=%s (%.2f deg)",
        patrol_bridge::systemHealthName(ws.system_status),
        patrol_bridge::localizationModeName(ws.localization_mode),
        patrol_bridge::headingSourceName(ws.heading_source), ws.fused_heading_deg);
    }

    // Sync fused localization kinematics & attitude into Health/FSM/Telemetry sub-integrator.
    const double vx = (use_ekf_ && ws.ekf.valid) ? ws.ekf.vx :
      (ws.odom.valid ? ws.odom.vx : std::numeric_limits<double>::quiet_NaN());
    const double yaw_rate_dps = ws.imu.valid ?
      (ws.imu.yaw_rate_rad_s * patrol_bridge::kRad2Deg) :
      (ws.ekf.valid ? (ws.ekf.wz * patrol_bridge::kRad2Deg) : 0.0);
    // Convert REP-103 ENU CCW-from-East heading to compass CW-from-North [0, 360).
    const double heading_compass_deg = (ws.heading_source != patrol_bridge::HeadingSource::NONE) ?
      patrol_bridge::normalizeDeg360(90.0 - ws.fused_heading_deg) : 0.0;
    const double pitch_deg = ws.imu.valid ? ws.imu.pitch_deg : 0.0;
    const double roll_deg = ws.imu.valid ? ws.imu.roll_deg : 0.0;
    health_telemetry_.onMotionState(
      vx, yaw_rate_dps, heading_compass_deg, pitch_deg, roll_deg, ws.imu.valid);

    if (use_internal_ekf_ && ws.ekf.valid) {publishInternalEkf(ros_now, ws);}
    if (ws.gps_updated) {publishGpsOdom(ros_now, ws);}
    heading_msg_.data = ws.fused_heading_deg;
    heading_pub_->publish(heading_msg_);
  }

  void stepHealthFsmTelemetry(int64_t steady_ns)
  {
    last_perc_ = perception_.evaluate(steady_ns);
    health_telemetry_.onPerceptionState(last_perc_);

    const patrol_bridge::TelemetryPayload payload = health_telemetry_.buildTelemetry(steady_ns);
    if (patrol_bridge::encodeTelemetry(
        payload, telem_raw_msg_.data.data(), telem_raw_msg_.data.size()) ==
      patrol_bridge::kTelemetryFrameBytes)
    {
      comm_telem_raw_pub_->publish(telem_raw_msg_);
    }

    if (comm_telem_json_pub_->get_subscription_count() > 0U) {
      formatTelemetryJson(payload, last_ctrl_.source, telem_json_msg_.data);
      comm_telem_json_pub_->publish(telem_json_msg_);
    }
  }

  static bool dueAndAdvance(
    int64_t now_ns, int64_t period_ns, int64_t slack_ns,
    bool & initialized, int64_t & next_ns) noexcept
  {
    if (!initialized) {
      initialized = true;
      next_ns = now_ns + period_ns;
      return true;
    }
    if ((now_ns + slack_ns) < next_ns) {return false;}
    next_ns += period_ns;
    if (next_ns <= now_ns) {next_ns = now_ns + period_ns;}
    return true;
  }

  void onCoordinatorTick()
  {
    const int64_t steady_ns = steadyNowNs();
    const auto ros_now = get_clock()->now();

    // 1. Joystick & Priority Arbiter (50 Hz default).
    if (dueAndAdvance(
        steady_ns, control_period_ns_, timer_slack_ns_, has_ctrl_tick_, next_ctrl_ns_))
    {
      stepJoystickAndArbiter(steady_ns);
    }

    // 2. Localization Sub-Integrator (20 Hz default).
    bool publish_state = false;
    if (dueAndAdvance(
        steady_ns, state_period_ns_, timer_slack_ns_, has_state_tick_, next_state_ns_))
    {
      stepLocalization(ros_now);
      publish_state = true;
    }

    // 3. Perception + Health, FSM & Compact Binary Telemetry (10 Hz default).
    if (dueAndAdvance(
        steady_ns, telemetry_period_ns_, timer_slack_ns_, has_telem_tick_, next_telem_ns_))
    {
      stepHealthFsmTelemetry(steady_ns);
    }

    // 4. Unified State JSON (/integrator/state at loop_hz).
    if (publish_state) {
      last_perc_ = perception_.evaluate(steady_ns);
      formatStateJson(
        ros_now.seconds(), use_ekf_, health_telemetry_.isMcuFresh(steady_ns),
        last_ws_, last_ctrl_, last_perc_, health_telemetry_.lastPayload(), state_msg_.data);
      state_pub_->publish(state_msg_);
    }
  }

  // Modular RAII Sub-Integrators.
  patrol_bridge::PatrolIntegrator localization_;
  patrol_bridge::PerceptionSubIntegrator perception_;
  std::unique_ptr<patrol_bridge::JoystickIntegrator> joystick_;
  patrol_bridge::LowLevelIntegrator health_telemetry_;

  std::string map_frame_, odom_frame_, base_frame_, joy_dev_cfg_, last_joy_label_;
  bool use_ekf_ = true, use_internal_ekf_ = true, publish_tf_ = true;
  bool joy_enabled_ = true, joy_state_init_ = false, prev_joy_connected_ = false;
  bool prev_estop_ = false, has_estop_pub_ = false, last_estop_pub_val_ = false;
  bool has_prev_ = false, logged_datum_ = false, prev_zupt_frozen_ = false;
  bool has_ctrl_tick_ = false, has_state_tick_ = false, has_telem_tick_ = false;
  int prev_joy_err_ = 0, prev_datum_samples_ = -1;
  int64_t gps_timeout_ns_ = 0, imu_timeout_ns_ = 0, odom_timeout_ns_ = 0;
  int64_t control_period_ns_ = 20000000LL, state_period_ns_ = 50000000LL;
  int64_t telemetry_period_ns_ = 100000000LL, timer_slack_ns_ = 2000000LL;
  int64_t next_ctrl_ns_ = 0, next_state_ns_ = 0, next_telem_ns_ = 0;
  int64_t last_estop_pub_ns_ = 0;

  patrol_bridge::SystemHealth prev_health_ = patrol_bridge::SystemHealth::NO_DATA;
  patrol_bridge::LocalizationMode prev_mode_ = patrol_bridge::LocalizationMode::NONE;
  patrol_bridge::HeadingSource prev_src_ = patrol_bridge::HeadingSource::NONE;
  patrol_bridge::WorldState last_ws_{};
  patrol_bridge::ControlOutput last_ctrl_{};
  patrol_bridge::PerceptionState last_perc_{};

  std_msgs::msg::String state_msg_;
  std_msgs::msg::Float64 heading_msg_;
  std_msgs::msg::UInt8MultiArray telem_raw_msg_;
  std_msgs::msg::String telem_json_msg_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ekf_pub_, gps_odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr ll_cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ll_estop_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ll_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr comm_telem_raw_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr comm_telem_json_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;

  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gps_hdop_sub_, batt_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr gps_sat_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr heading_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_, odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr perception_sub_, ll_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr comm_cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_in_sub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estop_srv_, clear_estop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolIntegratorNode>());
  rclcpp::shutdown();
  return 0;
}
