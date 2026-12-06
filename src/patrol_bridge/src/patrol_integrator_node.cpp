// Copyright 2026 Patrol Robot Workspace
// Central State Aggregator + Dual-Frame 2D EKF node (GPS-ready plug-and-play, IMU + Encoder).

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#if __has_include("tf2_ros/transform_broadcaster.hpp")
#include "tf2_ros/transform_broadcaster.hpp"
#else
#include "tf2_ros/transform_broadcaster.h"
#endif

#include "patrol_bridge/integrator.hpp"

namespace
{

constexpr int64_t kMaxClockSkewNs = 60LL * patrol_bridge::kNsPerSec;  // epoch-mismatch guard
constexpr size_t kJsonBufBytes = 1024;
constexpr double kDefaultLoopHz = 20.0, kMinLoopHz = 1.0, kMaxLoopHz = 200.0;
constexpr double kDeg3RoundLimit = 359.9995;  // prevents "%.3f" rounding to 360.000
constexpr double kUnmeasuredVar = 1e6, kLateralVelVar = 0.02;
constexpr int kWarnMs = 2000, kGpsWarnMs = 5000, kClockWarnMs = 10000;

double safeDeg3(double deg) noexcept
{
  const double d = patrol_bridge::normalizeDeg360(deg);
  return (d >= kDeg3RoundLimit) ? 0.0 : d;
}

double noNegZero3(double v) noexcept {return (std::abs(v) < 5e-4) ? 0.0 : v;}
const char * boolJson(bool v) noexcept {return v ? "true" : "false";}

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

void formatStateJson(
  double timestamp_sec, const patrol_bridge::WorldState & ws, std::string & out_json)
{
  auto render = [&](char * dst, size_t cap) {
      return std::snprintf(
        dst, cap,
        "{\"timestamp\":%.3f,\"system_status\":\"%s\",\"localization_mode\":\"%s\","
        "\"gps\":{\"valid\":%s,\"fused\":%s,\"zupt_frozen\":%s,\"datum_ready\":%s,"
        "\"datum_status\":\"%s\",\"datum_samples\":%d,\"datum_target\":%d,\"satellites\":%d,"
        "\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.2f,\"x\":%.3f,\"y\":%.3f,"
        "\"hdop\":%.2f,\"hdop_ok\":%s,\"hdop_source\":\"%s\",\"sigma_m\":%.2f,"
        "\"mahalanobis_d2\":%.2f,\"cov_scale\":%.2f,\"cog_fused\":%s,\"mag_bias_deg\":%.2f},"
        "\"imu\":{\"valid\":%s,\"heading_deg\":%.3f,\"yaw_rate_rad_s\":%.4f,"
        "\"accel_x\":%.3f,\"accel_y\":%.3f},"
        "\"ekf\":{\"valid\":%s,\"x\":%.3f,\"y\":%.3f,\"heading_deg\":%.3f,"
        "\"vx\":%.3f,\"vy\":%.3f,\"wz\":%.3f,\"pose_cov_xy\":%.4f,\"pose_cov_yaw\":%.4f},"
        "\"robot_heading\":{\"deg\":%.3f,\"rad\":%.6f,\"source\":\"%s\"},"
        "\"odom\":{\"valid\":%s,\"x\":%.3f,\"y\":%.3f,\"yaw_deg\":%.3f,"
        "\"yaw_rad\":%.6f,\"vx\":%.3f,\"wz\":%.3f}}",
        timestamp_sec, patrol_bridge::systemHealthName(ws.system_status),
        patrol_bridge::localizationModeName(ws.localization_mode),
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
        boolJson(ws.ekf.valid), noNegZero3(ws.ekf.x), noNegZero3(ws.ekf.y),
        safeDeg3(ws.ekf.heading_deg), noNegZero3(ws.ekf.vx), noNegZero3(ws.ekf.vy),
        noNegZero3(ws.ekf.wz), ws.ekf.cov_xy, ws.ekf.cov_yaw,
        safeDeg3(ws.fused_heading_deg), ws.fused_heading_rad,
        patrol_bridge::headingSourceName(ws.heading_source),
        boolJson(ws.odom.valid), noNegZero3(ws.odom.x), noNegZero3(ws.odom.y),
        safeDeg3(ws.odom.yaw_deg), ws.odom.yaw_rad,
        noNegZero3(ws.odom.vx), noNegZero3(ws.odom.wz));
    };

  char buf[kJsonBufBytes];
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
    map_frame_ = nonEmpty("map_frame", "map");
    odom_frame_ = nonEmpty("odom_frame", "odom");
    base_frame_ = nonEmpty("base_frame", "base_link");

    double loop_hz = kDefaultLoopHz;
    patrol_bridge::IntegratorConfig cfg;
    param("loop_hz", loop_hz);
    param("gps_timeout_sec", cfg.gps_timeout_sec);
    param("imu_timeout_sec", cfg.imu_timeout_sec);
    param("ekf_timeout_sec", cfg.ekf_timeout_sec);
    param("odom_timeout_sec", cfg.odom_timeout_sec);
    param("max_hdop", cfg.max_hdop);
    param("gps_hdop_scale_m", cfg.gps_hdop_scale_m);
    param("gps_min_std_m", cfg.gps_min_std_m);
    param("gps_mahalanobis_gate", cfg.gps_mahalanobis_gate);
    param("gps_resync_rejects", cfg.gps_resync_rejects);
    param("gps_adaptive_cov_enabled", cfg.gps_adaptive_cov_enabled);
    param("gps_adaptive_d2_ref", cfg.gps_adaptive_d2_ref);
    param("gps_adaptive_gain", cfg.gps_adaptive_gain);
    param("gps_adaptive_scale_min", cfg.gps_adaptive_scale_min);
    param("gps_adaptive_scale_max", cfg.gps_adaptive_scale_max);
    param("cog_enabled", cfg.cog_enabled);
    param("cog_min_vx_mps", cfg.cog_min_vx_mps);
    param("cog_max_wz_rad_s", cfg.cog_max_wz_rad_s);
    param("cog_max_hdop", cfg.cog_max_hdop);
    param("cog_min_satellites", cfg.cog_min_satellites);
    param("cog_min_disp_m", cfg.cog_min_disp_m);
    param("cog_yaw_var_rad2", cfg.cog_yaw_var_rad2);
    param("cog_max_innov_rad", cfg.cog_max_innov_rad);
    param("cog_bias_alpha", cfg.cog_bias_alpha);
    param("cog_max_bias_rad", cfg.cog_max_bias_rad);
    param("datum_avg_samples", cfg.datum_avg_samples);
    param("datum_avg_timeout_sec", cfg.datum_avg_timeout_sec);
    param("datum_max_hdop", cfg.datum_max_hdop);
    param("datum_min_satellites", cfg.datum_min_satellites);
    param("datum_require_satellites", cfg.datum_require_satellites);
    param("zupt_enabled", cfg.zupt_enabled);
    param("zupt_enter_vx_mps", cfg.zupt_enter_vx_mps);
    param("zupt_enter_wz_rad_s", cfg.zupt_enter_wz_rad_s);
    param("zupt_exit_vx_mps", cfg.zupt_exit_vx_mps);
    param("zupt_exit_wz_rad_s", cfg.zupt_exit_wz_rad_s);
    param("zupt_enter_debounce_sec", cfg.zupt_enter_debounce_sec);
    param("zupt_exit_debounce_sec", cfg.zupt_exit_debounce_sec);
    param("use_internal_ekf", cfg.use_internal_ekf);
    param("heading_in_degrees", cfg.heading_in_degrees);
    param("publish_tf", publish_tf_);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double datum_lat = declare_parameter<double>("datum_lat", nan);
    const double datum_lon = declare_parameter<double>("datum_lon", nan);
    const double datum_alt = declare_parameter<double>("datum_alt", 0.0);
    require(
      std::isfinite(datum_lat) == std::isfinite(datum_lon),
      "Parameter datum_lat dan datum_lon harus diisi bersamaan");
    if (std::isfinite(datum_lat)) {
      cfg.has_fixed_datum = true;
      cfg.datum_lat_deg = datum_lat;
      cfg.datum_lon_deg = datum_lon;
      cfg.datum_alt_m = datum_alt;
    }
    require(
      cfg.isValid() && std::isfinite(loop_hz) && loop_hz >= kMinLoopHz && loop_hz <= kMaxLoopHz,
      "Parameter konfigurasi integrator/EKF tidak valid");

    use_internal_ekf_ = cfg.use_internal_ekf;
    gps_timeout_ns_ = patrol_bridge::secToNs(cfg.gps_timeout_sec);
    imu_timeout_ns_ = patrol_bridge::secToNs(cfg.imu_timeout_sec);
    odom_timeout_ns_ = patrol_bridge::secToNs(cfg.odom_timeout_sec);
    integrator_ = patrol_bridge::PatrolIntegrator(cfg);

    state_msg_.data.reserve(kJsonBufBytes);
    state_pub_ = create_publisher<std_msgs::msg::String>(state_topic, 10);
    heading_pub_ = create_publisher<std_msgs::msg::Float64>(heading_out_topic, 10);
    gps_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(gps_odom_topic, 10);
    if (use_internal_ekf_) {
      ekf_pub_ = create_publisher<nav_msgs::msg::Odometry>(ekf_topic, 20);
      if (publish_tf_) {tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);}
    }

    setupSubscriptions(
      gps_fix_topic, gps_hdop_topic, gps_satellites_topic,
      imu_topic, heading_topic, ekf_topic, odom_topic);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / loop_hz));
    timer_ = create_wall_timer(period, [this]() {onTimer();});
    RCLCPP_INFO(
      get_logger(), "Patrol Integrator aktif (%.1f Hz, EKF=%s, TF=%s) -> %s, %s",
      loop_hz, use_internal_ekf_ ? "INTERNAL" : "EXTERNAL",
      (use_internal_ekf_ && publish_tf_) ? "ON" : "OFF", state_topic.c_str(), ekf_topic.c_str());
  }

private:
  int64_t nowNs() {return get_clock()->now().nanoseconds();}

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
    const int64_t now_ns = nowNs();
    out_ns = resolveStampNs(stamp, now_ns);
    return (now_ns - out_ns) <= timeout_ns;
  }

  void setupSubscriptions(
    const std::string & gps_fix_topic, const std::string & gps_hdop_topic,
    const std::string & gps_satellites_topic,
    const std::string & imu_topic, const std::string & heading_topic,
    const std::string & ekf_topic, const std::string & odom_topic)
  {
    gps_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      gps_fix_topic, 10, [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr m) {
        int64_t stamp_ns = 0;
        if (!acceptStampNs(m->header.stamp, gps_timeout_ns_, stamp_ns)) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kGpsWarnMs, "GPS fix basi, diabaikan");
          return;
        }
        if (!integrator_.onGpsFix(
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
        if (!integrator_.onGpsHdop(static_cast<double>(m->data), nowNs())) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kGpsWarnMs, "GPS HDOP tidak valid");
        }
      });

    gps_sat_sub_ = create_subscription<std_msgs::msg::Int32>(
      gps_satellites_topic, 10, [this](std_msgs::msg::Int32::ConstSharedPtr m) {
        integrator_.onGpsSatellites(m->data, nowNs());
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, 20, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        int64_t stamp_ns = 0;
        if (!acceptStampNs(m->header.stamp, imu_timeout_ns_, stamp_ns)) {return;}
        const double cov_yaw =
        (m->orientation_covariance[0] < 0.0) ? -1.0 : m->orientation_covariance[8];
        const double cov_gz =
        (m->angular_velocity_covariance[0] < 0.0) ? -1.0 : m->angular_velocity_covariance[8];
        if (!integrator_.onImu(
            m->orientation.x, m->orientation.y, m->orientation.z, m->orientation.w,
            m->angular_velocity.z, m->linear_acceleration.x, m->linear_acceleration.y,
            stamp_ns, cov_yaw, cov_gz))
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnMs, "Data IMU ditolak");
        }
      });

    heading_sub_ = create_subscription<std_msgs::msg::Float64>(
      heading_topic, 20, [this](std_msgs::msg::Float64::ConstSharedPtr m) {
        if (!integrator_.onDirectHeading(m->data, nowNs())) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnMs, "Direct heading tidak valid");
        }
      });

    if (!use_internal_ekf_) {
      ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        ekf_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const int64_t stamp_ns = resolveStampNs(m->header.stamp, nowNs());
          if (!integrator_.onEkf(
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
        if (!integrator_.onOdom(
            m->pose.pose.position.x, m->pose.pose.position.y,
            m->pose.pose.orientation.x, m->pose.pose.orientation.y,
            m->pose.pose.orientation.z, m->pose.pose.orientation.w,
            m->twist.twist.linear.x, m->twist.twist.angular.z,
            stamp_ns, m->twist.covariance[0], m->twist.covariance[35]))
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnMs, "Data Odometry ditolak");
        }
      });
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

  void onTimer()
  {
    const auto now = get_clock()->now();
    const auto ws = integrator_.step(now.nanoseconds());

    if (!integrator_.datumReady() &&
      ws.gps.datum_status == patrol_bridge::DatumStatus::COLLECTING &&
      ws.gps.datum_samples != prev_datum_samples_)
    {
      prev_datum_samples_ = ws.gps.datum_samples;
      RCLCPP_INFO(
        get_logger(), "Pengumpulan datum GPS ENU: %d/%d sampel (HDOP=%.2f, sat=%d)",
        ws.gps.datum_samples, ws.gps.datum_target_samples, ws.gps.hdop, ws.gps.satellites);
    }
    if (!logged_datum_ && integrator_.datumReady()) {
      logged_datum_ = true;
      if (integrator_.datumStatus() == patrol_bridge::DatumStatus::LOCKED_FALLBACK) {
        RCLCPP_WARN(
          get_logger(),
          "Timeout pengumpulan datum: mengunci datum fallback dari %d/%d fix di "
          "lat=%.7f, lon=%.7f, alt=%.2f m",
          integrator_.datumUsedSamples(), integrator_.datumTargetSamples(),
          integrator_.datumLat(), integrator_.datumLon(), integrator_.datumAlt());
      } else {
        RCLCPP_INFO(
          get_logger(),
          "Datum GPS ENU terkunci (rata-rata %d/%d fix) di lat=%.7f, lon=%.7f, alt=%.2f m",
          integrator_.datumUsedSamples(), integrator_.datumTargetSamples(),
          integrator_.datumLat(), integrator_.datumLon(), integrator_.datumAlt());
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

    if (use_internal_ekf_ && ws.ekf.valid) {publishInternalEkf(now, ws);}
    if (ws.gps_updated) {publishGpsOdom(now, ws);}
    heading_msg_.data = ws.fused_heading_deg;
    heading_pub_->publish(heading_msg_);
    formatStateJson(now.seconds(), ws, state_msg_.data);
    state_pub_->publish(state_msg_);
  }

  patrol_bridge::PatrolIntegrator integrator_;
  std::string map_frame_, odom_frame_, base_frame_;
  bool use_internal_ekf_ = true, publish_tf_ = true, has_prev_ = false, logged_datum_ = false;
  bool prev_zupt_frozen_ = false;
  int prev_datum_samples_ = -1;
  int64_t gps_timeout_ns_ = 0, imu_timeout_ns_ = 0, odom_timeout_ns_ = 0;
  patrol_bridge::SystemHealth prev_health_ = patrol_bridge::SystemHealth::NO_DATA;
  patrol_bridge::LocalizationMode prev_mode_ = patrol_bridge::LocalizationMode::NONE;
  patrol_bridge::HeadingSource prev_src_ = patrol_bridge::HeadingSource::NONE;
  std_msgs::msg::String state_msg_;
  std_msgs::msg::Float64 heading_msg_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ekf_pub_, gps_odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gps_hdop_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr gps_sat_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr heading_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_, odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolIntegratorNode>());
  rclcpp::shutdown();
  return 0;
}
