// Copyright 2026 Patrol Robot Workspace
// Unified ROS 2 Patrol Integrator Node: one Integrator class, one periodic integrate() callback,
// one unified Patrol state (localization EKF, ZED 2i person count, joystick mux, FSM, 40 B CRC-16).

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

#include "patrol_bridge/telemetry_protocol.hpp"

namespace
{

constexpr int64_t kMaxClockSkewNs = 60LL * patrol_bridge::kNsPerSec;
constexpr int64_t kEstopRefreshNs = 100000000LL;
constexpr size_t kJsonBufBytes = 1024;
constexpr double kDefaultLoopHz = 20.0, kMinLoopHz = 1.0, kMaxLoopHz = 200.0;
constexpr double kUnmeasuredVar = 1e6, kLateralVelVar = 0.02;
constexpr int kCmdLogMs = 500, kWarnMs = 2000, kGpsWarnMs = 5000, kClockWarnMs = 10000;

double cleanFloat3(double v) noexcept {return (std::abs(v) < 5e-4) ? 0.0 : v;}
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

void formatUnifiedStateJson(
  double timestamp_sec, const patrol_bridge::IntegratorState & st, std::string & out)
{
  const auto & p = st.data;
  const double pose_x = st.world.ekf.valid ? st.world.ekf.x : st.world.odom.x;
  const double pose_y = st.world.ekf.valid ? st.world.ekf.y : st.world.odom.y;
  char buf[kJsonBufBytes];
  const int n = std::snprintf(
    buf, sizeof(buf),
    "{\"timestamp\":%.3f,\"running\":%s,\"ver\":%u,\"robot_id\":%u,\"seq\":%u,"
    "\"fsm_state\":\"%s\",\"fsm_reason\":\"%s\",\"status_bits\":%u,"
    "\"cnt_bumper\":%u,\"cnt_stall\":%u,\"cnt_person\":%u,\"persons_now\":%u,"
    "\"dlat\":%d,\"dlon\":%d,\"hacc_cm\":%u,\"sats\":%u,\"fix_type\":%u,"
    "\"vx_cms\":%d,\"yaw_rate_dps\":%d,\"heading_cdeg\":%u,"
    "\"pitch_cdeg\":%d,\"roll_cdeg\":%d,\"batt_0v2\":%u,\"batt_v\":%.1f,"
    "\"cmd_source\":\"%s\",\"estop\":%s,\"mcu_fresh\":%s,"
    "\"localization_mode\":\"%s\",\"pose_x\":%.3f,\"pose_y\":%.3f}",
    timestamp_sec, boolJson(st.running),
    static_cast<unsigned>(patrol_bridge::unpackVersion(p.ver_id)),
    static_cast<unsigned>(patrol_bridge::unpackRobotId(p.ver_id)),
    static_cast<unsigned>(p.seq),
    patrol_bridge::fsmStateName(static_cast<patrol_bridge::FsmState>(p.fsm_state)),
    patrol_bridge::fsmReasonName(static_cast<patrol_bridge::FsmReason>(p.fsm_reason)),
    static_cast<unsigned>(p.status_bits),
    static_cast<unsigned>(p.cnt_bumper),
    static_cast<unsigned>(p.cnt_stall),
    static_cast<unsigned>(p.cnt_person),
    static_cast<unsigned>(p.persons_now),
    static_cast<int>(p.dlat),
    static_cast<int>(p.dlon),
    static_cast<unsigned>(p.hacc),
    static_cast<unsigned>(patrol_bridge::unpackNumSats(p.sat_fix)),
    static_cast<unsigned>(patrol_bridge::unpackFixType(p.sat_fix)),
    static_cast<int>(p.vx),
    static_cast<int>(p.yaw_rate),
    static_cast<unsigned>(p.heading),
    static_cast<int>(p.pitch),
    static_cast<int>(p.roll),
    static_cast<unsigned>(p.batt_0v2),
    patrol_bridge::decodeBattery0v2(p.batt_0v2),
    patrol_bridge::commandSourceName(st.control.source),
    boolJson(st.control.estop_active),
    boolJson(st.mcu_fresh),
    patrol_bridge::localizationModeName(st.world.localization_mode),
    cleanFloat3(pose_x), cleanFloat3(pose_y));
  if (n > 0) {
    out.assign(buf, static_cast<size_t>(std::min<int>(n, static_cast<int>(sizeof(buf) - 1U))));
  } else {
    out = "{}";
  }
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
        require(!val.empty(), "Topic or frame parameter must not be empty");
        return val;
      };
    const auto param = [this](const char * name, auto & dst) {
        using T = std::decay_t<decltype(dst)>;
        dst = declare_parameter<T>(name, dst);
      };

    // Topic & TF frame contracts.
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
      "cmd_vel_in_topic and low_level_cmd_vel_topic must differ to prevent topic feedback loop");

    // Periodic integration rate (also accepts legacy control_hz / telemetry_hz launch params).
    double loop_hz = kDefaultLoopHz;
    double legacy_control_hz = 50.0, legacy_telem_hz = 10.0;
    param("loop_hz", loop_hz);
    param("control_hz", legacy_control_hz);
    param("telemetry_hz", legacy_telem_hz);
    (void)legacy_control_hz;
    (void)legacy_telem_hz;
    require(
      std::isfinite(loop_hz) && loop_hz >= kMinLoopHz && loop_hz <= kMaxLoopHz,
      "Invalid loop_hz parameter");

    patrol_bridge::UnifiedIntegratorConfig cfg;
    loadPoseConfig(cfg.pose, require, param);
    param("cam_timeout_sec", cfg.perception.cam_timeout_sec);
    param("person_cooldown_sec", cfg.perception.person_cooldown_sec);
    loadJoystickConfig(cfg.joystick, require, param);
    loadTelemetryConfig(cfg.telemetry, cfg.pose, cfg.perception, require, param);
    require(cfg.isValid(), "Invalid unified Integrator configuration");

    use_ekf_ = cfg.pose.ekf_enabled;
    use_internal_ekf_ = cfg.pose.ekf_enabled && cfg.pose.use_internal_ekf;
    gps_timeout_ns_ = patrol_bridge::secToNs(cfg.pose.gps_timeout_sec);
    imu_timeout_ns_ = patrol_bridge::secToNs(cfg.pose.imu_timeout_sec);
    odom_timeout_ns_ = patrol_bridge::secToNs(cfg.pose.odom_timeout_sec);
    joy_enabled_ = cfg.joystick.enabled;
    joy_dev_cfg_ = cfg.joystick.dev;

    integrator_ = std::make_unique<patrol_bridge::Integrator>(cfg);

    state_msg_.data.reserve(kJsonBufBytes);
    telem_raw_msg_.data.resize(patrol_bridge::kTelemetryFrameBytes, 0U);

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

    const auto period = std::chrono::nanoseconds(static_cast<int64_t>(1e9 / loop_hz));
    timer_ = create_wall_timer(period, [this]() {onIntegrateTimer();});

    RCLCPP_INFO(
      get_logger(),
      "Patrol Integrator active (rate=%.1f Hz | EKF=%s | TF=%s | Joy=%s (%s))",
      loop_hz,
      use_ekf_ ? (use_internal_ekf_ ? "INTERNAL" : "EXTERNAL") : "BYPASS",
      (use_internal_ekf_ && publish_tf_) ? "ON" : "OFF",
      joy_enabled_ ? "ON" : "OFF", joy_dev_cfg_.c_str());
  }

private:
  using SteadyClock = std::chrono::steady_clock;

  static int64_t steadyNowNs() noexcept
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      SteadyClock::now().time_since_epoch()).count();
  }

  int64_t rosNowNs() {return get_clock()->now().nanoseconds();}

  template<typename RequireFn, typename ParamFn>
  void loadPoseConfig(
    patrol_bridge::IntegratorConfig & loc, RequireFn && require, ParamFn && param)
  {
    param("use_ekf", loc.ekf_enabled);
    param("use_internal_ekf", loc.use_internal_ekf);
    param("odom_fuse_abs_yaw", loc.odom_fuse_abs_yaw);
    param("imu_yaw_decorr_scale", loc.imu_yaw_decorr_scale);
    param("gps_timeout_sec", loc.gps_timeout_sec);
    param("imu_timeout_sec", loc.imu_timeout_sec);
    param("ekf_timeout_sec", loc.ekf_timeout_sec);
    param("odom_timeout_sec", loc.odom_timeout_sec);
    param("max_hdop", loc.max_hdop);
    param("gps_hdop_scale_m", loc.gps_hdop_scale_m);
    param("gps_min_std_m", loc.gps_min_std_m);
    param("gps_mahalanobis_gate", loc.gps_mahalanobis_gate);
    param("gps_resync_rejects", loc.gps_resync_rejects);
    param("gps_adaptive_cov_enabled", loc.gps_adaptive_cov_enabled);
    param("gps_adaptive_d2_ref", loc.gps_adaptive_d2_ref);
    param("gps_adaptive_gain", loc.gps_adaptive_gain);
    param("gps_adaptive_scale_min", loc.gps_adaptive_scale_min);
    param("gps_adaptive_scale_max", loc.gps_adaptive_scale_max);
    param("cog_enabled", loc.cog_enabled);
    param("cog_min_vx_mps", loc.cog_min_vx_mps);
    param("cog_max_wz_rad_s", loc.cog_max_wz_rad_s);
    param("cog_max_hdop", loc.cog_max_hdop);
    param("cog_min_satellites", loc.cog_min_satellites);
    param("cog_min_disp_m", loc.cog_min_disp_m);
    param("cog_yaw_var_rad2", loc.cog_yaw_var_rad2);
    param("cog_max_innov_rad", loc.cog_max_innov_rad);
    param("cog_bias_alpha", loc.cog_bias_alpha);
    param("cog_max_bias_rad", loc.cog_max_bias_rad);
    param("datum_avg_samples", loc.datum_avg_samples);
    param("datum_avg_timeout_sec", loc.datum_avg_timeout_sec);
    param("datum_max_hdop", loc.datum_max_hdop);
    param("datum_min_satellites", loc.datum_min_satellites);
    param("datum_require_satellites", loc.datum_require_satellites);
    param("zupt_enabled", loc.zupt_enabled);
    param("zupt_enter_vx_mps", loc.zupt_enter_vx_mps);
    param("zupt_enter_wz_rad_s", loc.zupt_enter_wz_rad_s);
    param("zupt_exit_vx_mps", loc.zupt_exit_vx_mps);
    param("zupt_exit_wz_rad_s", loc.zupt_exit_wz_rad_s);
    param("zupt_enter_debounce_sec", loc.zupt_enter_debounce_sec);
    param("zupt_exit_debounce_sec", loc.zupt_exit_debounce_sec);
    param("heading_in_degrees", loc.heading_in_degrees);
    param("publish_tf", publish_tf_);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double datum_lat = declare_parameter<double>("datum_lat", nan);
    const double datum_lon = declare_parameter<double>("datum_lon", nan);
    const double datum_alt = declare_parameter<double>("datum_alt", 0.0);
    require(
      std::isfinite(datum_lat) == std::isfinite(datum_lon),
      "datum_lat and datum_lon must both be set or both omitted");
    if (std::isfinite(datum_lat)) {
      loc.has_fixed_datum = true;
      loc.datum_lat_deg = datum_lat;
      loc.datum_lon_deg = datum_lon;
      loc.datum_alt_m = datum_alt;
    }
  }

  template<typename RequireFn, typename ParamFn>
  void loadJoystickConfig(
    patrol_bridge::JoystickConfig & joy, RequireFn && require, ParamFn && param)
  {
    double wheel_radius_m = 0.05, track_width_m = 0.30, rpm_target = 100.0, cmd_vel_timeout = 0.5;
    param("wheel_radius", wheel_radius_m);
    param("track_width", track_width_m);
    param("rpm_target", rpm_target);
    param("cmd_vel_timeout", cmd_vel_timeout);
    require(
      isPositive(wheel_radius_m) && isPositive(track_width_m) &&
      isPositive(rpm_target) && isPositive(cmd_vel_timeout),
      "Invalid kinematics or cmd_vel_timeout parameter");

    const double v_max_mps = rpm_target * 2.0 * patrol_bridge::kPi * wheel_radius_m / 60.0;
    joy.enabled = declare_parameter<bool>("joystick_enabled", true);
    joy.dev = declare_parameter<std::string>("manual_dev", "auto");
    joy.axis_x = declare_parameter<int>("manual_x", 0);
    joy.axis_y = declare_parameter<int>("manual_y", 1);
    joy.btn_deadman = declare_parameter<int>("btn_deadman", 4);
    joy.btn_manual = declare_parameter<int>("btn_manual", 5);
    joy.btn_turbo = declare_parameter<int>("btn_turbo", 6);
    joy.btn_auto = declare_parameter<int>("btn_auto", 7);
    joy.btn_slow = declare_parameter<int>("btn_slow", 0);
    joy.btn_estop = declare_parameter<int>("btn_estop", 2);
    joy.btn_estop_reset = declare_parameter<int>("btn_estop_reset", 9);
    joy.require_deadman = declare_parameter<bool>("require_deadman", true);
    joy.deadzone = static_cast<float>(declare_parameter<double>("deadzone", 0.12));
    joy.invert_x = declare_parameter<bool>("invert_x", true);
    joy.invert_y = declare_parameter<bool>("invert_y", true);
    joy.normal_scale = static_cast<float>(declare_parameter<double>("joy_normal_scale", 0.70));
    joy.slow_scale = static_cast<float>(declare_parameter<double>("joy_slow_scale", 0.35));
    joy.turbo_scale = static_cast<float>(declare_parameter<double>("joy_turbo_scale", 1.00));
    joy.max_linear_mps = v_max_mps;
    joy.max_angular_rad_s = 2.0 * v_max_mps / track_width_m;
    joy.ros_cmd_timeout_sec = cmd_vel_timeout;
    joy.disconnect_hold_sec = declare_parameter<double>("joy_disconnect_hold_sec", 1.0);
    joy.joy_idle_timeout_sec = declare_parameter<double>("joy_idle_timeout_sec", 0.0);
  }

  template<typename RequireFn, typename ParamFn>
  void loadTelemetryConfig(
    patrol_bridge::LowLevelConfig & telem,
    const patrol_bridge::IntegratorConfig & loc,
    const patrol_bridge::PerceptionConfig & perc,
    RequireFn && require, ParamFn && param)
  {
    const int proto_ver = declare_parameter<int>(
      "protocol_version", static_cast<int>(patrol_bridge::kTelemProtoVersion));
    const int robot_id = declare_parameter<int>("robot_id", 1);
    require(
      proto_ver >= 0 && proto_ver <= 15 && robot_id >= 0 && robot_id <= 15,
      "protocol_version and robot_id must be in range 0..15");
    telem.protocol_version = static_cast<uint8_t>(proto_ver);
    telem.robot_id = static_cast<uint8_t>(robot_id);
    telem.gps_timeout_sec = loc.gps_timeout_sec;
    telem.cam_timeout_sec = perc.cam_timeout_sec;
    telem.person_cooldown_sec = perc.person_cooldown_sec;
    telem.gps_hdop_scale_m = loc.gps_hdop_scale_m;
    telem.gps_min_std_m = loc.gps_min_std_m;
    param("mcu_timeout_sec", telem.mcu_timeout_sec);
    param("batt_timeout_sec", telem.batt_timeout_sec);
    param("bumper_cooldown_sec", telem.bumper_cooldown_sec);
    param("stall_duration_sec", telem.stall_duration_sec);
    param("stall_pwm_thresh", telem.stall_pwm_thresh);
    param("stall_rpm_thresh", telem.stall_rpm_thresh);
    param("batt_low_v", telem.batt_low_v);
    param("batt_critical_v", telem.batt_critical_v);
    param("geofence_radius_m", telem.geofence_radius_m);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double ref_lat = declare_parameter<double>("ref_lat", nan);
    const double ref_lon = declare_parameter<double>("ref_lon", nan);
    require(
      std::isfinite(ref_lat) == std::isfinite(ref_lon),
      "ref_lat and ref_lon must both be set or both omitted");
    if (std::isfinite(ref_lat)) {
      telem.has_ref_latlon = true;
      telem.ref_lat_deg = ref_lat;
      telem.ref_lon_deg = ref_lon;
    } else if (loc.has_fixed_datum) {
      telem.has_ref_latlon = true;
      telem.ref_lat_deg = loc.datum_lat_deg;
      telem.ref_lon_deg = loc.datum_lon_deg;
    }
  }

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
        "Sensor timestamp skew >60s; falling back to local receive clock");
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
      integrator_->setExternalEstop(true);
      publishLowLevelEstop(true, steady_ns);
      publishLowLevelCmd("MANUAL");
      ll_cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});
      RCLCPP_ERROR(get_logger(), "[COMM_CMD] E-STOP activated");
    } else if (cmd == "CLEAR_ESTOP" || cmd == "RESET_ESTOP") {
      integrator_->setExternalEstop(false);
      if (integrator_->clearEstop()) {
        publishLowLevelEstop(false, steady_ns);
        RCLCPP_INFO(get_logger(), "[COMM_CMD] E-STOP cleared");
      } else {
        RCLCPP_WARN(get_logger(),
          "[COMM_CMD] Cannot clear E-STOP (button held or stick off-center)");
      }
    } else if (cmd == "MANUAL") {
      publishLowLevelCmd("MANUAL");
    } else if (cmd == "AUTO") {
      if (!integrator_->isEstopActive()) {publishLowLevelCmd("AUTO");}
    } else if (cmd == "RESET") {
      publishLowLevelCmd("RESET");
    } else if (cmd == "RESET_COUNTERS") {
      integrator_->resetCounters();
      RCLCPP_INFO(get_logger(), "[COMM_CMD] Bumper/stall/person counters reset to 0");
    } else if (cmd.size() > 5U && cmd.substr(0, 5U) == "DIAG:") {
      if (!integrator_->isEstopActive()) {publishLowLevelCmd(buf);}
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
        int64_t stamp_ns = 0;
        if (!acceptStampNs(m->header.stamp, gps_timeout_ns_, stamp_ns)) {return;}
        int fix_type = 0;
        if (m->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX) {
          fix_type = 3;
        } else if (m->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX) {
          fix_type = 2;
        } else if (m->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
          fix_type = 1;
        }
        if (!integrator_->onGpsFix(
            m->latitude, m->longitude, m->status.status,
            sensor_msgs::msg::NavSatStatus::STATUS_FIX, m->position_covariance_type,
            sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN,
            m->position_covariance[0], m->position_covariance[4],
            fix_type, stamp_ns, steadyNowNs(), m->altitude))
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kGpsWarnMs, "Rejected invalid GPS fix");
        }
      });

    gps_hdop_sub_ = create_subscription<std_msgs::msg::Float32>(
      gps_hdop_topic, 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        integrator_->onGpsHdop(static_cast<double>(m->data), rosNowNs(), steadyNowNs());
      });

    gps_sat_sub_ = create_subscription<std_msgs::msg::Int32>(
      gps_satellites_topic, 10, [this](std_msgs::msg::Int32::ConstSharedPtr m) {
        integrator_->onGpsSatellites(m->data, rosNowNs(), steadyNowNs());
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, 20, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        int64_t stamp_ns = 0;
        if (!acceptStampNs(m->header.stamp, imu_timeout_ns_, stamp_ns)) {return;}
        const double cov_yaw =
        (m->orientation_covariance[0] < 0.0) ? -1.0 : m->orientation_covariance[8];
        const double cov_gz =
        (m->angular_velocity_covariance[0] < 0.0) ? -1.0 : m->angular_velocity_covariance[8];
        if (!integrator_->onImu(
            m->orientation.x, m->orientation.y, m->orientation.z, m->orientation.w,
            m->angular_velocity.z, m->linear_acceleration.x, m->linear_acceleration.y,
            stamp_ns, cov_yaw, cov_gz))
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnMs, "Rejected invalid IMU sample");
        }
      });

    heading_sub_ = create_subscription<std_msgs::msg::Float64>(
      heading_topic, 20, [this](std_msgs::msg::Float64::ConstSharedPtr m) {
        integrator_->onDirectHeading(m->data, rosNowNs());
      });

    if (use_ekf_ && !use_internal_ekf_) {
      ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        ekf_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const int64_t stamp_ns = resolveStampNs(m->header.stamp, rosNowNs());
          integrator_->onExternalEkf(
            m->pose.pose.position.x, m->pose.pose.position.y,
            m->pose.pose.orientation.x, m->pose.pose.orientation.y,
            m->pose.pose.orientation.z, m->pose.pose.orientation.w,
            m->twist.twist.linear.x, m->twist.twist.linear.y, m->twist.twist.angular.z,
            m->pose.covariance[0], m->pose.covariance[7], m->pose.covariance[35], stamp_ns);
        });
    }

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        int64_t stamp_ns = 0;
        if (!acceptStampNs(m->header.stamp, odom_timeout_ns_, stamp_ns)) {return;}
        integrator_->onOdom(
          m->pose.pose.position.x, m->pose.pose.position.y,
          m->pose.pose.orientation.x, m->pose.pose.orientation.y,
          m->pose.pose.orientation.z, m->pose.pose.orientation.w,
          m->twist.twist.linear.x, m->twist.twist.angular.z,
          stamp_ns, m->twist.covariance[0], m->twist.covariance[35]);
      });

    perception_sub_ = create_subscription<std_msgs::msg::String>(
      perception_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        integrator_->onDetectionsJson(m->data, steadyNowNs());
      });

    cmd_vel_in_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_in_topic, 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!std::isfinite(m->linear.x) || !std::isfinite(m->angular.z)) {return;}
        integrator_->onRosCmdVel(m->linear.x, m->angular.z, steadyNowNs());
      });

    ll_status_sub_ = create_subscription<std_msgs::msg::String>(
      ll_status_topic, 20, [this](std_msgs::msg::String::ConstSharedPtr m) {
        patrol_bridge::LowLevelMcuStatus st{};
        if (patrol_bridge::parseLowLevelStatusJson(m->data, st)) {
          integrator_->onMcuStatus(st, steadyNowNs());
        }
      });

    batt_sub_ = create_subscription<std_msgs::msg::Float32>(
      battery_topic, 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        integrator_->onBatteryVoltage(static_cast<double>(m->data), steadyNowNs());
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
        integrator_->setExternalEstop(true);
        publishLowLevelEstop(true, steady_ns);
        publishLowLevelCmd("MANUAL");
        ll_cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});
        res->success = true;
        res->message = "E-STOP latched; velocity locked to 0 and MANUAL requested";
      });

    clear_estop_srv_ = create_service<std_srvs::srv::Trigger>(
      "patrol/clear_estop", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        integrator_->setExternalEstop(false);
        res->success = integrator_->clearEstop();
        if (res->success) {publishLowLevelEstop(false, steadyNowNs());}
        res->message = res->success ?
        "E-STOP cleared" :
        "Failed to clear E-STOP (release E-STOP button and center joystick sticks)";
      });
  }

  void publishControlOutputs(const patrol_bridge::ControlOutput & ctrl, int64_t steady_ns)
  {
    if (joy_enabled_) {
      const auto & js = integrator_->joystick();
      const int err = js.lastOpenError();
      const std::string & dev = js.activeDevice().empty() ? joy_dev_cfg_ : js.activeDevice();
      if (!joy_state_init_ || ctrl.joy_connected != prev_joy_connected_) {
        if (ctrl.joy_connected) {
          last_joy_label_ = dev + " (" + js.deviceName() + ")";
          RCLCPP_INFO(get_logger(), "Joystick connected: %s", last_joy_label_.c_str());
        } else if (joy_state_init_) {
          RCLCPP_WARN(get_logger(), "Joystick disconnected: %s -> failsafe stop",
            last_joy_label_.c_str());
        } else {
          RCLCPP_WARN(
            get_logger(),
            (err == EACCES || err == EPERM) ?
            "Joystick %s permission denied (check 'input' group)" :
            "Joystick %s not connected; /cmd_vel fallback active",
            dev.c_str());
        }
        joy_state_init_ = true;
        prev_joy_connected_ = ctrl.joy_connected;
      }
    }

    if (ctrl.estop_active != prev_estop_) {
      prev_estop_ = ctrl.estop_active;
      if (ctrl.estop_active) {
        RCLCPP_ERROR(get_logger(), "[SAFETY] E-STOP ACTIVE -> motors locked to 0 & MANUAL");
      } else {
        RCLCPP_INFO(get_logger(), "[SAFETY] E-STOP cleared");
      }
    }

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

  void publishLocalizationOutputs(
    const rclcpp::Time & stamp, const patrol_bridge::WorldState & ws)
  {
    const auto & pose = integrator_->poseIntegrator();
    if (!logged_datum_ && pose.datumReady()) {
      logged_datum_ = true;
      RCLCPP_INFO(
        get_logger(), "GPS ENU datum locked (%d/%d samples) at lat=%.7f, lon=%.7f",
        pose.datumUsedSamples(), pose.datumTargetSamples(), pose.datumLat(), pose.datumLon());
    }

    if (use_internal_ekf_ && ws.ekf.valid) {
      auto msg = makeOdom2D(
        stamp, map_frame_, base_frame_, ws.ekf.x, ws.ekf.y, ws.ekf.heading_rad,
        ws.ekf.cov_x, ws.ekf.cov_y, ws.ekf.cov_yaw);
      msg.twist.twist.linear.x = ws.ekf.vx;
      msg.twist.twist.linear.y = ws.ekf.vy;
      msg.twist.twist.angular.z = ws.ekf.wz;
      setDiagCov6(msg.twist.covariance, ws.ekf.cov_vx, kLateralVelVar, ws.ekf.cov_wz);
      ekf_pub_->publish(msg);

      if (tf_) {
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
    }

    if (ws.gps_updated) {
      gps_odom_pub_->publish(
        makeOdom2D(
          stamp, map_frame_, base_frame_, ws.gps.x, ws.gps.y, ws.fused_heading_rad,
          ws.gps.var_x, ws.gps.var_y, kUnmeasuredVar));
    }

    heading_msg_.data = ws.fused_heading_deg;
    heading_pub_->publish(heading_msg_);
  }

  // Single periodic integration callback: integrate() -> publish unified state & telemetry.
  void onIntegrateTimer()
  {
    const int64_t steady_ns = steadyNowNs();
    const auto ros_now = get_clock()->now();
    const auto & st = integrator_->integrate(ros_now.nanoseconds(), steady_ns);

    publishControlOutputs(st.control, steady_ns);
    publishLocalizationOutputs(ros_now, st.world);

    formatUnifiedStateJson(ros_now.seconds(), st, state_msg_.data);
    state_pub_->publish(state_msg_);

    if (patrol_bridge::encodeTelemetry(
        st.data, telem_raw_msg_.data.data(), telem_raw_msg_.data.size()) ==
      patrol_bridge::kTelemetryFrameBytes)
    {
      comm_telem_raw_pub_->publish(telem_raw_msg_);
    }

    if (comm_telem_json_pub_->get_subscription_count() > 0U) {
      comm_telem_json_pub_->publish(state_msg_);
    }
  }

  std::unique_ptr<patrol_bridge::Integrator> integrator_;
  std::string map_frame_, odom_frame_, base_frame_, joy_dev_cfg_, last_joy_label_;
  bool use_ekf_ = true, use_internal_ekf_ = true, publish_tf_ = true;
  bool joy_enabled_ = true, joy_state_init_ = false, prev_joy_connected_ = false;
  bool prev_estop_ = false, has_estop_pub_ = false, last_estop_pub_val_ = false;
  bool logged_datum_ = false;
  int64_t gps_timeout_ns_ = 0, imu_timeout_ns_ = 0, odom_timeout_ns_ = 0;
  int64_t last_estop_pub_ns_ = 0;

  std_msgs::msg::String state_msg_;
  std_msgs::msg::Float64 heading_msg_;
  std_msgs::msg::UInt8MultiArray telem_raw_msg_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_, ll_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr comm_telem_json_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ekf_pub_, gps_odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr ll_cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ll_estop_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr comm_telem_raw_pub_;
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
