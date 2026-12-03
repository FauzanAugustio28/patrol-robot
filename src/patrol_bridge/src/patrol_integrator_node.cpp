// Copyright 2026 Patrol Robot Workspace
// GPS + IMU/Heading + EKF sensor fusion integrator node (C++17, minimal & deterministic).

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <memory>
#include <mutex>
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

double safeDeg3(double deg)
{
  const double d = patrol_bridge::normalizeDeg360(deg);
  return (d >= 359.9995) ? 0.0 : d;
}

void formatStateJson(
  double timestamp_sec,
  const patrol_bridge::WorldState & ws,
  std::string & out_json)
{
  auto render = [&](char * dst, size_t cap) -> int {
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
        timestamp_sec,
        patrol_bridge::systemHealthName(ws.system_status),
        ws.gps_valid ? "true" : "false",
        ws.gps_lat, ws.gps_lon,
        ws.gps_hdop,
        ws.gps_hdop_ok ? "true" : "false",
        patrol_bridge::hdopSourceName(ws.gps_hdop_source),
        ws.imu_valid ? "true" : "false",
        safeDeg3(ws.imu_heading_deg), ws.imu_yaw_rate_rad_s,
        ws.imu_accel_x, ws.imu_accel_y,
        ws.ekf_valid ? "true" : "false",
        ws.ekf_x, ws.ekf_y, safeDeg3(ws.ekf_heading_deg),
        ws.ekf_vx, ws.ekf_vy, ws.ekf_wz, ws.ekf_cov_xy,
        safeDeg3(ws.fused_heading_deg), ws.fused_heading_rad,
        patrol_bridge::headingSourceName(ws.heading_source),
        ws.odom_valid ? "true" : "false",
        ws.odom_x, ws.odom_y, safeDeg3(ws.odom_yaw_deg),
        ws.odom_yaw_rad, ws.odom_vx, ws.odom_wz);
    };

  char stack_buf[1024];
  const int n = render(stack_buf, sizeof(stack_buf));
  if (n <= 0) {
    out_json = "{}";
    return;
  }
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
    const std::string gps_fix_topic =
      declare_parameter<std::string>("gps_fix_topic", "/gps/fix");
    const std::string gps_hdop_topic =
      declare_parameter<std::string>("gps_hdop_topic", "/gps/hdop");
    const std::string imu_topic =
      declare_parameter<std::string>("imu_topic", "/imu/data");
    const std::string heading_topic =
      declare_parameter<std::string>("heading_topic", "/robot/heading");
    const std::string ekf_topic =
      declare_parameter<std::string>("ekf_topic", "/odometry/filtered");
    const std::string odom_topic =
      declare_parameter<std::string>("odom_topic", "/odom");
    const std::string state_topic =
      declare_parameter<std::string>("state_topic", "/integrator/state");
    const std::string heading_out_topic =
      declare_parameter<std::string>("heading_out_topic", "/integrator/heading_deg");

    const double loop_hz = declare_parameter<double>("loop_hz", 20.0);

    patrol_bridge::IntegratorConfig cfg;
    cfg.gps_timeout_sec = declare_parameter<double>("gps_timeout_sec", 2.0);
    cfg.imu_timeout_sec = declare_parameter<double>("imu_timeout_sec", 0.5);
    cfg.ekf_timeout_sec = declare_parameter<double>("ekf_timeout_sec", 0.5);
    cfg.odom_timeout_sec = declare_parameter<double>("odom_timeout_sec", 0.5);
    cfg.max_hdop = declare_parameter<double>("max_hdop", 5.0);
    cfg.heading_in_degrees = declare_parameter<bool>("heading_in_degrees", true);

    if (gps_fix_topic.empty() || gps_hdop_topic.empty() || imu_topic.empty() ||
      heading_topic.empty() || ekf_topic.empty() || odom_topic.empty() ||
      state_topic.empty() || heading_out_topic.empty())
    {
      RCLCPP_FATAL(get_logger(), "Parameter nama topik tidak boleh kosong");
      throw std::invalid_argument("empty topic parameter");
    }
    if (!cfg.isValid() || !std::isfinite(loop_hz) || loop_hz < 1.0 || loop_hz > 200.0) {
      RCLCPP_FATAL(get_logger(), "Parameter timeout/max_hdop/loop_hz tidak valid");
      throw std::invalid_argument("invalid integrator numeric parameter");
    }

    integrator_ = patrol_bridge::PatrolIntegrator(cfg);
    state_msg_.data.reserve(1024);

    state_pub_ = create_publisher<std_msgs::msg::String>(state_topic, 10);
    heading_pub_ = create_publisher<std_msgs::msg::Float64>(heading_out_topic, 10);

    gps_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      gps_fix_topic, 10,
      [this](const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {onGpsFix(msg);});

    gps_hdop_sub_ = create_subscription<std_msgs::msg::Float32>(
      gps_hdop_topic, 10,
      [this](const std_msgs::msg::Float32::ConstSharedPtr msg) {onGpsHdop(msg);});

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, 20,
      [this](const sensor_msgs::msg::Imu::ConstSharedPtr msg) {onImu(msg);});

    heading_sub_ = create_subscription<std_msgs::msg::Float64>(
      heading_topic, 20,
      [this](const std_msgs::msg::Float64::ConstSharedPtr msg) {onDirectHeading(msg);});

    ekf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      ekf_topic, 20,
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {onEkf(msg);});

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 20,
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {onOdom(msg);});

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / loop_hz));
    timer_ = create_wall_timer(period, [this]() {onTimer();});

    RCLCPP_INFO(get_logger(), "==========================================");
    RCLCPP_INFO(get_logger(), " Patrol Integrator Node Aktif (%.1f Hz)", loop_hz);
    RCLCPP_INFO(
      get_logger(), " Inputs   : %s, %s, %s, %s, %s, %s",
      gps_fix_topic.c_str(), gps_hdop_topic.c_str(), imu_topic.c_str(),
      heading_topic.c_str(), ekf_topic.c_str(), odom_topic.c_str());
    RCLCPP_INFO(
      get_logger(), " Outputs  : %s, %s",
      state_topic.c_str(), heading_out_topic.c_str());
    RCLCPP_INFO(
      get_logger(), " Timeouts : GPS=%.2fs | IMU=%.2fs | EKF=%.2fs | ODOM=%.2fs | max_hdop=%.2f",
      cfg.gps_timeout_sec, cfg.imu_timeout_sec, cfg.ekf_timeout_sec,
      cfg.odom_timeout_sec, cfg.max_hdop);
    RCLCPP_INFO(get_logger(), "==========================================");
  }

private:
  void onGpsFix(const sensor_msgs::msg::NavSatFix::ConstSharedPtr & msg)
  {
    bool ok = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ok = integrator_.onGpsFix(
        msg->latitude, msg->longitude,
        msg->status.status, sensor_msgs::msg::NavSatStatus::STATUS_FIX,
        msg->position_covariance_type,
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN,
        msg->position_covariance[0], msg->position_covariance[4],
        get_clock()->now().nanoseconds());
    }
    if (!ok) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Data GPS fix tidak valid (status=%d, lat=%.4f, lon=%.4f)",
        msg->status.status, msg->latitude, msg->longitude);
    }
  }

  void onGpsHdop(const std_msgs::msg::Float32::ConstSharedPtr & msg)
  {
    bool ok = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ok = integrator_.onGpsHdop(
        static_cast<double>(msg->data), get_clock()->now().nanoseconds());
    }
    if (!ok) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Data GPS HDOP tidak valid (NaN/Inf/negatif)");
    }
  }

  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
  {
    bool ok = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ok = integrator_.onImu(
        msg->orientation.x, msg->orientation.y,
        msg->orientation.z, msg->orientation.w,
        msg->angular_velocity.z,
        msg->linear_acceleration.x, msg->linear_acceleration.y,
        get_clock()->now().nanoseconds());
    }
    if (!ok) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Data IMU ditolak (kuaternion nol/NaN/Inf)");
    }
  }

  void onDirectHeading(const std_msgs::msg::Float64::ConstSharedPtr & msg)
  {
    bool ok = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ok = integrator_.onDirectHeading(msg->data, get_clock()->now().nanoseconds());
    }
    if (!ok) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Data direct heading tidak valid (NaN/Inf)");
    }
  }

  void onEkf(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
  {
    bool ok = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ok = integrator_.onEkf(
        msg->pose.pose.position.x, msg->pose.pose.position.y,
        msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z, msg->pose.pose.orientation.w,
        msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.angular.z,
        msg->pose.covariance[0], msg->pose.covariance[7], msg->pose.covariance[35],
        get_clock()->now().nanoseconds());
    }
    if (!ok) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Data EKF Odometry ditolak (kuaternion/pose/twist tidak valid)");
    }
  }

  void onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
  {
    bool ok = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ok = integrator_.onOdom(
        msg->pose.pose.position.x, msg->pose.pose.position.y,
        msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z, msg->pose.pose.orientation.w,
        msg->twist.twist.linear.x, msg->twist.twist.angular.z,
        get_clock()->now().nanoseconds());
    }
    if (!ok) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Data Odometry ditolak (kuaternion/pose/twist tidak valid)");
    }
  }

  void onTimer()
  {
    rclcpp::Time now;
    patrol_bridge::WorldState ws;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      now = get_clock()->now();
      ws = integrator_.step(now.nanoseconds());
    }

    if (!has_prev_health_ || ws.system_status != prev_health_ ||
      ws.heading_source != prev_heading_source_)
    {
      has_prev_health_ = true;
      prev_health_ = ws.system_status;
      prev_heading_source_ = ws.heading_source;
      RCLCPP_INFO(
        get_logger(), "Status -> %s | heading_src=%s (%.2f deg)",
        patrol_bridge::systemHealthName(ws.system_status),
        patrol_bridge::headingSourceName(ws.heading_source),
        ws.fused_heading_deg);
    }

    heading_msg_.data = ws.fused_heading_deg;
    heading_pub_->publish(heading_msg_);

    formatStateJson(now.seconds(), ws, state_msg_.data);
    state_pub_->publish(state_msg_);
  }

  std::mutex state_mutex_;
  patrol_bridge::PatrolIntegrator integrator_;

  bool has_prev_health_ = false;
  patrol_bridge::SystemHealth prev_health_ = patrol_bridge::SystemHealth::NO_DATA;
  patrol_bridge::HeadingSource prev_heading_source_ = patrol_bridge::HeadingSource::NONE;

  std_msgs::msg::String state_msg_;
  std_msgs::msg::Float64 heading_msg_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;

  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gps_hdop_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr heading_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolIntegratorNode>());
  rclcpp::shutdown();
  return 0;
}
