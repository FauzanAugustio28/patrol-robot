// Copyright 2026 Patrol Robot Workspace
// Pure C++17 WorldState fusion, validation, quaternion-to-yaw math, and watchdog logic.

#ifndef PATROL_BRIDGE__INTEGRATOR_HPP_
#define PATROL_BRIDGE__INTEGRATOR_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>

namespace patrol_bridge
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kRad2Deg = 180.0 / kPi;
constexpr double kDeg2Rad = kPi / 180.0;

inline double cleanZero(double v)
{
  return (v == 0.0) ? 0.0 : v;
}

inline double normalizeRad(double rad)
{
  if (!std::isfinite(rad)) {
    return 0.0;
  }
  double a = std::remainder(rad, 2.0 * kPi);
  if (a <= -kPi) {
    a += 2.0 * kPi;
  }
  if (a > kPi) {
    a -= 2.0 * kPi;
  }
  return cleanZero(a);
}

inline double normalizeDeg360(double deg)
{
  if (!std::isfinite(deg)) {
    return 0.0;
  }
  double d = std::fmod(deg, 360.0);
  if (d < 0.0) {
    d += 360.0;
  }
  if (d >= 360.0 || d == 0.0) {
    d = 0.0;
  }
  return d;
}

inline double radToDeg360(double rad)
{
  return normalizeDeg360(normalizeRad(rad) * kRad2Deg);
}

inline bool quatToYaw(double qx, double qy, double qz, double qw, double & yaw_rad)
{
  if (!std::isfinite(qx) || !std::isfinite(qy) ||
    !std::isfinite(qz) || !std::isfinite(qw))
  {
    return false;
  }
  const double norm_sq = qx * qx + qy * qy + qz * qz + qw * qw;
  if (!std::isfinite(norm_sq) || norm_sq < 1e-12) {
    return false;
  }
  const double inv = 1.0 / std::sqrt(norm_sq);
  const double x = qx * inv;
  const double y = qy * inv;
  const double z = qz * inv;
  const double w = qw * inv;
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);
  if (!std::isfinite(yaw)) {
    return false;
  }
  yaw_rad = normalizeRad(yaw);
  return true;
}

enum class SystemHealth : uint8_t
{
  NO_DATA = 0,
  DEGRADED,
  OK
};

inline const char * systemHealthName(SystemHealth h)
{
  switch (h) {
    case SystemHealth::OK: return "OK";
    case SystemHealth::DEGRADED: return "DEGRADED";
    case SystemHealth::NO_DATA: return "NO_DATA";
  }
  return "NO_DATA";
}

enum class HeadingSource : uint8_t
{
  NONE = 0,
  EKF,
  HEADING,
  IMU
};

inline const char * headingSourceName(HeadingSource src)
{
  switch (src) {
    case HeadingSource::EKF: return "EKF";
    case HeadingSource::HEADING: return "HEADING";
    case HeadingSource::IMU: return "IMU";
    case HeadingSource::NONE: return "NONE";
  }
  return "NONE";
}

enum class HdopSource : uint8_t
{
  NONE = 0,
  TOPIC,
  COVARIANCE
};

inline const char * hdopSourceName(HdopSource src)
{
  switch (src) {
    case HdopSource::TOPIC: return "TOPIC";
    case HdopSource::COVARIANCE: return "COVARIANCE";
    case HdopSource::NONE: return "NONE";
  }
  return "NONE";
}

struct IntegratorConfig
{
  double gps_timeout_sec = 2.0;
  double imu_timeout_sec = 0.5;
  double ekf_timeout_sec = 0.5;
  double odom_timeout_sec = 0.5;
  double max_hdop = 5.0;
  bool heading_in_degrees = true;

  bool isValid() const
  {
    return std::isfinite(gps_timeout_sec) && gps_timeout_sec > 0.0 &&
           std::isfinite(imu_timeout_sec) && imu_timeout_sec > 0.0 &&
           std::isfinite(ekf_timeout_sec) && ekf_timeout_sec > 0.0 &&
           std::isfinite(odom_timeout_sec) && odom_timeout_sec > 0.0 &&
           std::isfinite(max_hdop) && max_hdop > 0.0;
  }
};

struct WorldState
{
  SystemHealth system_status = SystemHealth::NO_DATA;

  bool gps_valid = false;
  bool gps_fix_ok = false;
  bool gps_hdop_ok = false;
  double gps_lat = 0.0;
  double gps_lon = 0.0;
  double gps_hdop = -1.0;
  HdopSource gps_hdop_source = HdopSource::NONE;

  bool imu_valid = false;
  double imu_heading_rad = 0.0;
  double imu_heading_deg = 0.0;
  double imu_yaw_rate_rad_s = 0.0;
  double imu_accel_x = 0.0;
  double imu_accel_y = 0.0;

  bool direct_heading_valid = false;
  double direct_heading_rad = 0.0;
  double direct_heading_deg = 0.0;

  bool ekf_valid = false;
  double ekf_x = 0.0;
  double ekf_y = 0.0;
  double ekf_heading_rad = 0.0;
  double ekf_heading_deg = 0.0;
  double ekf_vx = 0.0;
  double ekf_vy = 0.0;
  double ekf_wz = 0.0;
  double ekf_cov_xy = 0.0;
  double ekf_cov_yaw = 0.0;

  double fused_heading_rad = 0.0;
  double fused_heading_deg = 0.0;
  HeadingSource heading_source = HeadingSource::NONE;

  bool odom_valid = false;
  double odom_x = 0.0;
  double odom_y = 0.0;
  double odom_yaw_rad = 0.0;
  double odom_yaw_deg = 0.0;
  double odom_vx = 0.0;
  double odom_wz = 0.0;
};

class PatrolIntegrator
{
public:
  explicit PatrolIntegrator(const IntegratorConfig & cfg = IntegratorConfig{})
  : cfg_(cfg),
    gps_timeout_ns_(secToNs(cfg.gps_timeout_sec)),
    imu_timeout_ns_(secToNs(cfg.imu_timeout_sec)),
    ekf_timeout_ns_(secToNs(cfg.ekf_timeout_sec)),
    odom_timeout_ns_(secToNs(cfg.odom_timeout_sec))
  {
  }

  bool onGpsFix(
    double lat, double lon, int8_t fix_status, int8_t min_valid_status,
    uint8_t cov_type, uint8_t unknown_cov_type, double cov_e, double cov_n,
    int64_t now_ns)
  {
    raw_gps_has_fix_ = true;
    raw_gps_last_fix_ns_ = now_ns;

    const bool coords_ok = std::isfinite(lat) && std::isfinite(lon) &&
      lat >= -90.0 && lat <= 90.0 &&
      lon >= -180.0 && lon <= 180.0;
    const bool status_ok = fix_status >= min_valid_status;

    raw_gps_fix_ok_ = coords_ok && status_ok;
    if (raw_gps_fix_ok_) {
      raw_gps_lat_ = cleanZero(lat);
      raw_gps_lon_ = cleanZero(lon);
    } else {
      raw_gps_lat_ = 0.0;
      raw_gps_lon_ = 0.0;
    }

    raw_gps_cov_hdop_ok_ = false;
    raw_gps_cov_hdop_ = -1.0;
    if (cov_type != unknown_cov_type &&
      std::isfinite(cov_e) && std::isfinite(cov_n) &&
      cov_e >= 0.0 && cov_n >= 0.0)
    {
      const double est = std::sqrt(cov_e + cov_n);
      if (std::isfinite(est)) {
        raw_gps_cov_hdop_ok_ = true;
        raw_gps_cov_hdop_ = cleanZero(est);
      }
    }
    return raw_gps_fix_ok_;
  }

  bool onGpsHdop(double hdop, int64_t now_ns)
  {
    raw_gps_has_hdop_ = true;
    raw_gps_last_hdop_ns_ = now_ns;

    if (!std::isfinite(hdop) || hdop < 0.0) {
      raw_gps_hdop_ok_ = false;
      raw_gps_hdop_ = -1.0;
      return false;
    }
    raw_gps_hdop_ok_ = true;
    raw_gps_hdop_ = cleanZero(hdop);
    return true;
  }

  bool onImu(
    double qx, double qy, double qz, double qw,
    double yaw_rate, double ax, double ay, int64_t now_ns)
  {
    raw_imu_has_ = true;
    raw_imu_last_ns_ = now_ns;

    double yaw = 0.0;
    if (!quatToYaw(qx, qy, qz, qw, yaw) ||
      !allFinite({yaw_rate, ax, ay}))
    {
      raw_imu_valid_ = false;
      raw_imu_heading_rad_ = 0.0;
      raw_imu_heading_deg_ = 0.0;
      raw_imu_yaw_rate_ = 0.0;
      raw_imu_ax_ = 0.0;
      raw_imu_ay_ = 0.0;
      return false;
    }

    raw_imu_valid_ = true;
    raw_imu_heading_rad_ = yaw;
    raw_imu_heading_deg_ = radToDeg360(yaw);
    raw_imu_yaw_rate_ = cleanZero(yaw_rate);
    raw_imu_ax_ = cleanZero(ax);
    raw_imu_ay_ = cleanZero(ay);
    return true;
  }

  bool onDirectHeading(double value, int64_t now_ns)
  {
    raw_heading_has_ = true;
    raw_heading_last_ns_ = now_ns;

    if (!std::isfinite(value)) {
      raw_heading_valid_ = false;
      raw_heading_rad_ = 0.0;
      raw_heading_deg_ = 0.0;
      return false;
    }

    raw_heading_valid_ = true;
    if (cfg_.heading_in_degrees) {
      raw_heading_deg_ = normalizeDeg360(value);
      raw_heading_rad_ = normalizeRad(value * kDeg2Rad);
    } else {
      raw_heading_rad_ = normalizeRad(value);
      raw_heading_deg_ = radToDeg360(raw_heading_rad_);
    }
    return true;
  }

  bool onEkf(
    double x, double y, double qx, double qy, double qz, double qw,
    double vx, double vy, double wz, double cov_x, double cov_y, double cov_yaw,
    int64_t now_ns)
  {
    raw_ekf_has_ = true;
    raw_ekf_last_ns_ = now_ns;

    double yaw = 0.0;
    if (!quatToYaw(qx, qy, qz, qw, yaw) ||
      !allFinite({x, y, vx, vy, wz, cov_x, cov_y, cov_yaw}) ||
      cov_x < 0.0 || cov_y < 0.0 || cov_yaw < 0.0)
    {
      raw_ekf_valid_ = false;
      raw_ekf_x_ = 0.0;
      raw_ekf_y_ = 0.0;
      raw_ekf_heading_rad_ = 0.0;
      raw_ekf_heading_deg_ = 0.0;
      raw_ekf_vx_ = 0.0;
      raw_ekf_vy_ = 0.0;
      raw_ekf_wz_ = 0.0;
      raw_ekf_cov_xy_ = 0.0;
      raw_ekf_cov_yaw_ = 0.0;
      return false;
    }

    raw_ekf_valid_ = true;
    raw_ekf_x_ = cleanZero(x);
    raw_ekf_y_ = cleanZero(y);
    raw_ekf_heading_rad_ = yaw;
    raw_ekf_heading_deg_ = radToDeg360(yaw);
    raw_ekf_vx_ = cleanZero(vx);
    raw_ekf_vy_ = cleanZero(vy);
    raw_ekf_wz_ = cleanZero(wz);
    raw_ekf_cov_xy_ = cleanZero(cov_x + cov_y);
    raw_ekf_cov_yaw_ = cleanZero(cov_yaw);
    return true;
  }

  bool onOdom(
    double x, double y, double qx, double qy, double qz, double qw,
    double vx, double wz, int64_t now_ns)
  {
    raw_odom_has_ = true;
    raw_odom_last_ns_ = now_ns;

    double yaw = 0.0;
    if (!quatToYaw(qx, qy, qz, qw, yaw) || !allFinite({x, y, vx, wz})) {
      raw_odom_valid_ = false;
      raw_odom_x_ = 0.0;
      raw_odom_y_ = 0.0;
      raw_odom_yaw_rad_ = 0.0;
      raw_odom_yaw_deg_ = 0.0;
      raw_odom_vx_ = 0.0;
      raw_odom_wz_ = 0.0;
      return false;
    }

    raw_odom_valid_ = true;
    raw_odom_x_ = cleanZero(x);
    raw_odom_y_ = cleanZero(y);
    raw_odom_yaw_rad_ = yaw;
    raw_odom_yaw_deg_ = radToDeg360(yaw);
    raw_odom_vx_ = cleanZero(vx);
    raw_odom_wz_ = cleanZero(wz);
    return true;
  }

  WorldState step(int64_t now_ns)
  {
    WorldState out;

    const bool fix_fresh = isFresh(raw_gps_has_fix_, raw_gps_last_fix_ns_, now_ns, gps_timeout_ns_);
    const bool hdop_fresh = isFresh(
      raw_gps_has_hdop_, raw_gps_last_hdop_ns_, now_ns, gps_timeout_ns_);

    out.gps_fix_ok = fix_fresh && raw_gps_fix_ok_;
    if (out.gps_fix_ok) {
      out.gps_lat = raw_gps_lat_;
      out.gps_lon = raw_gps_lon_;
    }

    if (hdop_fresh && raw_gps_hdop_ok_) {
      out.gps_hdop = raw_gps_hdop_;
      out.gps_hdop_source = HdopSource::TOPIC;
      out.gps_hdop_ok = (out.gps_hdop <= cfg_.max_hdop);
    } else if (fix_fresh && raw_gps_cov_hdop_ok_) {
      out.gps_hdop = raw_gps_cov_hdop_;
      out.gps_hdop_source = HdopSource::COVARIANCE;
      out.gps_hdop_ok = (out.gps_hdop <= cfg_.max_hdop);
    } else {
      out.gps_hdop = -1.0;
      out.gps_hdop_source = HdopSource::NONE;
      out.gps_hdop_ok = false;
    }
    out.gps_valid = out.gps_fix_ok && out.gps_hdop_ok;

    const bool imu_fresh = isFresh(raw_imu_has_, raw_imu_last_ns_, now_ns, imu_timeout_ns_);
    out.imu_valid = imu_fresh && raw_imu_valid_;
    if (out.imu_valid) {
      out.imu_heading_rad = raw_imu_heading_rad_;
      out.imu_heading_deg = raw_imu_heading_deg_;
      out.imu_yaw_rate_rad_s = raw_imu_yaw_rate_;
      out.imu_accel_x = raw_imu_ax_;
      out.imu_accel_y = raw_imu_ay_;
    }

    const bool heading_fresh = isFresh(
      raw_heading_has_, raw_heading_last_ns_, now_ns, imu_timeout_ns_);
    out.direct_heading_valid = heading_fresh && raw_heading_valid_;
    if (out.direct_heading_valid) {
      out.direct_heading_rad = raw_heading_rad_;
      out.direct_heading_deg = raw_heading_deg_;
    }

    const bool ekf_fresh = isFresh(raw_ekf_has_, raw_ekf_last_ns_, now_ns, ekf_timeout_ns_);
    out.ekf_valid = ekf_fresh && raw_ekf_valid_;
    if (out.ekf_valid) {
      out.ekf_x = raw_ekf_x_;
      out.ekf_y = raw_ekf_y_;
      out.ekf_heading_rad = raw_ekf_heading_rad_;
      out.ekf_heading_deg = raw_ekf_heading_deg_;
      out.ekf_vx = raw_ekf_vx_;
      out.ekf_vy = raw_ekf_vy_;
      out.ekf_wz = raw_ekf_wz_;
      out.ekf_cov_xy = raw_ekf_cov_xy_;
      out.ekf_cov_yaw = raw_ekf_cov_yaw_;
    }

    // Prioritas heading: EKF > HEADING > IMU > NONE
    if (out.ekf_valid) {
      out.fused_heading_rad = out.ekf_heading_rad;
      out.fused_heading_deg = out.ekf_heading_deg;
      out.heading_source = HeadingSource::EKF;
    } else if (out.direct_heading_valid) {
      out.fused_heading_rad = out.direct_heading_rad;
      out.fused_heading_deg = out.direct_heading_deg;
      out.heading_source = HeadingSource::HEADING;
    } else if (out.imu_valid) {
      out.fused_heading_rad = out.imu_heading_rad;
      out.fused_heading_deg = out.imu_heading_deg;
      out.heading_source = HeadingSource::IMU;
    } else {
      out.fused_heading_rad = 0.0;
      out.fused_heading_deg = 0.0;
      out.heading_source = HeadingSource::NONE;
    }

    // Odometri encoder hanya dilaporkan di state; yaw encoder drift sehingga bukan sumber heading.
    const bool odom_fresh = isFresh(raw_odom_has_, raw_odom_last_ns_, now_ns, odom_timeout_ns_);
    out.odom_valid = odom_fresh && raw_odom_valid_;
    if (out.odom_valid) {
      out.odom_x = raw_odom_x_;
      out.odom_y = raw_odom_y_;
      out.odom_yaw_rad = raw_odom_yaw_rad_;
      out.odom_yaw_deg = raw_odom_yaw_deg_;
      out.odom_vx = raw_odom_vx_;
      out.odom_wz = raw_odom_wz_;
    }

    const bool imu_or_heading_ok = out.imu_valid || out.direct_heading_valid;
    const bool any_fresh_input =
      fix_fresh || hdop_fresh || imu_fresh || heading_fresh || ekf_fresh || odom_fresh;

    if (!any_fresh_input) {
      out.system_status = SystemHealth::NO_DATA;
    } else if (out.gps_valid && imu_or_heading_ok && out.ekf_valid) {
      out.system_status = SystemHealth::OK;
    } else {
      out.system_status = SystemHealth::DEGRADED;
    }

    return out;
  }

private:
  static int64_t secToNs(double sec)
  {
    return static_cast<int64_t>(std::llround(sec * 1e9));
  }

  static bool allFinite(std::initializer_list<double> values)
  {
    return std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);});
  }

  static bool isFresh(bool has, int64_t last_ns, int64_t now_ns, int64_t timeout_ns)
  {
    if (!has) {
      return false;
    }
    const int64_t age = now_ns - last_ns;
    return age >= 0 && age <= timeout_ns;
  }

  IntegratorConfig cfg_;
  int64_t gps_timeout_ns_;
  int64_t imu_timeout_ns_;
  int64_t ekf_timeout_ns_;
  int64_t odom_timeout_ns_;

  bool raw_gps_has_fix_ = false;
  int64_t raw_gps_last_fix_ns_ = 0;
  bool raw_gps_fix_ok_ = false;
  double raw_gps_lat_ = 0.0;
  double raw_gps_lon_ = 0.0;
  bool raw_gps_cov_hdop_ok_ = false;
  double raw_gps_cov_hdop_ = -1.0;

  bool raw_gps_has_hdop_ = false;
  int64_t raw_gps_last_hdop_ns_ = 0;
  bool raw_gps_hdop_ok_ = false;
  double raw_gps_hdop_ = -1.0;

  bool raw_imu_has_ = false;
  int64_t raw_imu_last_ns_ = 0;
  bool raw_imu_valid_ = false;
  double raw_imu_heading_rad_ = 0.0;
  double raw_imu_heading_deg_ = 0.0;
  double raw_imu_yaw_rate_ = 0.0;
  double raw_imu_ax_ = 0.0;
  double raw_imu_ay_ = 0.0;

  bool raw_heading_has_ = false;
  int64_t raw_heading_last_ns_ = 0;
  bool raw_heading_valid_ = false;
  double raw_heading_rad_ = 0.0;
  double raw_heading_deg_ = 0.0;

  bool raw_ekf_has_ = false;
  int64_t raw_ekf_last_ns_ = 0;
  bool raw_ekf_valid_ = false;
  double raw_ekf_x_ = 0.0;
  double raw_ekf_y_ = 0.0;
  double raw_ekf_heading_rad_ = 0.0;
  double raw_ekf_heading_deg_ = 0.0;
  double raw_ekf_vx_ = 0.0;
  double raw_ekf_vy_ = 0.0;
  double raw_ekf_wz_ = 0.0;
  double raw_ekf_cov_xy_ = 0.0;
  double raw_ekf_cov_yaw_ = 0.0;

  bool raw_odom_has_ = false;
  int64_t raw_odom_last_ns_ = 0;
  bool raw_odom_valid_ = false;
  double raw_odom_x_ = 0.0;
  double raw_odom_y_ = 0.0;
  double raw_odom_yaw_rad_ = 0.0;
  double raw_odom_yaw_deg_ = 0.0;
  double raw_odom_vx_ = 0.0;
  double raw_odom_wz_ = 0.0;
};

}  // namespace patrol_bridge

#endif  // PATROL_BRIDGE__INTEGRATOR_HPP_
