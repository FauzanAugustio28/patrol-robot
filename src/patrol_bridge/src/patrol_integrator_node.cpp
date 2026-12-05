// Copyright 2026 Patrol Robot Workspace
// GPS + IMU/Heading + EKF sensor fusion integrator node (C++17, minimal & deterministic).

#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"

#include "patrol_bridge/integrator.hpp"

namespace
{

double safeDeg3(double deg) noexcept
{
  const double d = patrol_bridge::normalizeDeg360(deg);
  return (d >= 359.9995) ? 0.0 : d;  // avoid "%.3f" rounding to 360.000
}

const char * boolJson(bool v) noexcept {return v ? "true" : "false";}

void formatStateJson(
  double timestamp_sec, const patrol_bridge::WorldState & ws, std::string & out_json)
{
  auto render = [&](char * dst, size_t cap) {
      return std::snprintf(
        dst, cap,
        "{\"timestamp\":%.3f,\"system_status\":\"%s\","
        "\"gps\":{\"valid\":%s,\"lat\":%.7f,\"lon\":%.7f,"
        "\"hdop\":%.2f,\"hdop_ok\":%s,\"hdop_source\":\"%s\"},"
        "\"imu\":{\"valid\":%s,\"heading_deg\":%.3f,\"yaw_rate_rad_s\":%.4f,"
        "\"accel_x\":%.3f,\"accel_y\":%.3f},"
        "\"ekf\":{\"valid\":%s,\"x\":%.3f,\"y\":%.3f,\"heading_deg\":%.3f,"
        "\"vx\":%.3f,\"vy\":%.3f,\"wz\":%.3f,\"pose_cov_xy\":%.4f},"
        "\"robot_heading\":{\"deg\":%.3f,\"rad\":%.6f,\"source\":\"%s\"},"
        "\"odom\":{\"valid\":%s,\"x\":%.3f,\"y\":%.3f,\"yaw_deg\":%.3f,"
        "\"yaw_rad\":%.6f,\"vx\":%.3f,\"wz\":%.3f}}",
        timestamp_sec, patrol_bridge::systemHealthName(ws.system_status),
        boolJson(ws.gps.valid), ws.gps.lat, ws.gps.lon, ws.gps.hdop, boolJson(ws.gps.hdop_ok),
        patrol_bridge::hdopSourceName(ws.gps.hdop_source),
        boolJson(ws.imu.valid), safeDeg3(ws.imu.heading_deg), ws.imu.yaw_rate_rad_s,
        ws.imu.accel_x, ws.imu.accel_y,
        boolJson(ws.ekf.valid), ws.ekf.x, ws.ekf.y, safeDeg3(ws.ekf.heading_deg),
        ws.ekf.vx, ws.ekf.vy, ws.ekf.wz, ws.ekf.cov_xy,
        safeDeg3(ws.fused_heading_deg), ws.fused_heading_rad,
        patrol_bridge::headingSourceName(ws.heading_source),
        boolJson(ws.odom.valid), ws.odom.x, ws.odom.y, safeDeg3(ws.odom.yaw_deg),
        ws.odom.yaw_rad, ws.odom.vx, ws.odom.wz);
    };

  char stack_buf[1024];
  const int n = render(stack_buf, sizeof(stack_buf));
  if (n <= 0) {out_json = "{}"; return;}
  if (static_cast<size_t>(n) < sizeof(stack_buf)) {
    out_json.assign(stack_buf, static_cast<size_t>(n));
    return;
  }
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
    const auto topic = [this](const char * name, const char * def) {
        auto val = declare_parameter<std::string>(name, def);
        if (val.empty()) {
          RCLCPP_FATAL(get_logger(), "Parameter nama topik '%s' tidak boleh kosong", name);
          throw std::invalid_argument("empty topic parameter");
        }
        return val;
      };

    const auto gps_fix_topic = topic("gps_fix_topic", "/gps/fix");
    const auto gps_hdop_topic = topic("gps_hdop_topic", "/gps/hdop");
    const auto imu_topic = topic("imu_topic", "/imu/data");
    const auto heading_topic = topic("heading_topic", "/robot/heading");
    const auto ekf_topic = topic("ekf_topic", "/odometry/filtered");
    const auto odom_topic = topic("odom_topic", "/odom");
    const auto state_topic = topic("state_topic", "/integrator/state");
    const auto heading_out_topic = topic("heading_out_topic", "/integrator/heading_deg");
    const double loop_hz = declare_parameter<double>("loop_hz", 20.0);

    patrol_bridge::IntegratorConfig cfg;
    cfg.gps_timeout_sec = declare_parameter<double>("gps_timeout_sec", 2.0);
    cfg.imu_timeout_sec = declare_parameter<double>("imu_timeout_sec", 0.5);
    cfg.ekf_timeout_sec = declare_parameter<double>("ekf_timeout_sec", 0.5);
    cfg.odom_timeout_sec = declare_parameter<double>("odom_timeout_sec", 0.5);
    cfg.max_hdop = declare_parameter<double>("max_hdop", 5.0);
    cfg.heading_in_degrees = declare_parameter<bool>("heading_in_degrees", true);

    if (!cfg.isValid() || !std::isfinite(loop_hz) || loop_hz < 1.0 || loop_hz > 200.0) {
      RCLCPP_FATAL(get_logger(), "Parameter timeout/max_hdop/loop_hz tidak valid");
      throw std::invalid_argument("invalid integrator numeric parameter");
    }

    integrator_ = patrol_bridge::PatrolIntegrator(cfg);
    state_msg_.data.reserve(1024);
    state_pub_ = create_publisher<std_msgs::msg::String>(state_topic, 10);
    heading_pub_ = create_publisher<std_msgs::msg::Float64>(heading_out_topic, 10);

    gps_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      gps_fix_topic, 10, [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr m) {
        if (!integrator_.onGpsFix(
            m->latitude, m->longitude, m->status.status,
            sensor_msgs::msg::NavSatStatus::STATUS_FIX, m->position_covariance_type,
            sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN,
            m->position_covariance[0], m->position_covariance[4], nowNs()))
        {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Data GPS fix tidak valid (status=%d, lat=%.4f, lon=%.4f)",
            m->status.status, m->latitude, m->longitude);
        }
      });

    gps_hdop_sub_ = create_subscription<std_msgs::msg::Float32>(
      gps_hdop_topic, 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        if (!integrator_.onGpsHdop(static_cast<double>(m->data), nowNs())) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "Data GPS HDOP tidak valid (NaN/Inf/negatif)");
        }
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, 20, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        if (!integrator_.onImu(
            m->orientation.x, m->orientation.y, m->orientation.z, m->orientation.w,
            m->angular_velocity.z, m->linear_acceleration.x, m->linear_acceleration.y, nowNs()))
        {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "Data IMU ditolak (kuaternion nol/NaN/Inf)");
        }
      });

    heading_sub_ = create_subscription<std_msgs::msg::Float64>(
      heading_topic, 20, [this](std_msgs::msg::Float64::ConstSharedPtr m) {
        if (!integrator_.onDirectHeading(m->data, nowNs())) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "Data direct heading tidak valid (NaN/Inf)");
        }
      });

    ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      ekf_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        if (!integrator_.onEkf(
            m->pose.pose.position.x, m->pose.pose.position.y,
            m->pose.pose.orientation.x, m->pose.pose.orientation.y,
            m->pose.pose.orientation.z, m->pose.pose.orientation.w,
            m->twist.twist.linear.x, m->twist.twist.linear.y, m->twist.twist.angular.z,
            m->pose.covariance[0], m->pose.covariance[7], m->pose.covariance[35], nowNs()))
        {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Data EKF Odometry ditolak (kuaternion/pose/twist tidak valid)");
        }
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        if (!integrator_.onOdom(
            m->pose.pose.position.x, m->pose.pose.position.y,
            m->pose.pose.orientation.x, m->pose.pose.orientation.y,
            m->pose.pose.orientation.z, m->pose.pose.orientation.w,
            m->twist.twist.linear.x, m->twist.twist.angular.z, nowNs()))
        {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Data Odometry ditolak (kuaternion/pose/twist tidak valid)");
        }
      });

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / loop_hz));
    timer_ = create_wall_timer(period, [this]() {onTimer();});
    RCLCPP_INFO(
      get_logger(), "Patrol Integrator aktif (%.1f Hz) -> %s, %s",
      loop_hz, state_topic.c_str(), heading_out_topic.c_str());
  }

private:
  int64_t nowNs() {return get_clock()->now().nanoseconds();}

  void onTimer()
  {
    const auto now = get_clock()->now();
    const auto ws = integrator_.step(now.nanoseconds());
    if (!has_prev_ || ws.system_status != prev_health_ || ws.heading_source != prev_src_) {
      has_prev_ = true; prev_health_ = ws.system_status; prev_src_ = ws.heading_source;
      RCLCPP_INFO(
        get_logger(), "Status -> %s | heading_src=%s (%.2f deg)",
        patrol_bridge::systemHealthName(ws.system_status),
        patrol_bridge::headingSourceName(ws.heading_source), ws.fused_heading_deg);
    }
    heading_msg_.data = ws.fused_heading_deg;
    heading_pub_->publish(heading_msg_);
    formatStateJson(now.seconds(), ws, state_msg_.data);
    state_pub_->publish(state_msg_);
  }

  patrol_bridge::PatrolIntegrator integrator_;
  bool has_prev_ = false;
  patrol_bridge::SystemHealth prev_health_ = patrol_bridge::SystemHealth::NO_DATA;
  patrol_bridge::HeadingSource prev_src_ = patrol_bridge::HeadingSource::NONE;
  std_msgs::msg::String state_msg_;
  std_msgs::msg::Float64 heading_msg_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gps_hdop_sub_;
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
