// Copyright 2026 Patrol Robot Workspace
// Pure C++17 WorldState fusion, validation, quaternion-to-yaw math, and watchdog logic.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>

namespace patrol_bridge
{

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kRad2Deg = 180.0 / kPi;
inline constexpr double kDeg2Rad = kPi / 180.0;

inline double cleanZero(double v) noexcept {return (v == 0.0) ? 0.0 : v;}

inline bool allFinite(std::initializer_list<double> values) noexcept
{
  return std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);});
}

inline double normalizeRad(double rad) noexcept
{
  if (!std::isfinite(rad)) {return 0.0;}
  double a = std::remainder(rad, 2.0 * kPi);
  if (a <= -kPi) {a += 2.0 * kPi;}
  if (a > kPi) {a -= 2.0 * kPi;}
  return cleanZero(a);
}

inline double normalizeDeg360(double deg) noexcept
{
  if (!std::isfinite(deg)) {return 0.0;}
  double d = std::fmod(deg, 360.0);
  if (d < 0.0) {d += 360.0;}
  return (d >= 360.0 || d == 0.0) ? 0.0 : d;
}

inline double radToDeg360(double rad) noexcept
{
  return normalizeDeg360(normalizeRad(rad) * kRad2Deg);
}

inline bool quatToYaw(double qx, double qy, double qz, double qw, double & yaw_rad) noexcept
{
  if (!allFinite({qx, qy, qz, qw})) {return false;}
  const double norm_sq = qx * qx + qy * qy + qz * qz + qw * qw;
  if (!std::isfinite(norm_sq) || norm_sq < 1e-12) {return false;}
  const double inv = 1.0 / std::sqrt(norm_sq);
  const double x = qx * inv, y = qy * inv, z = qz * inv, w = qw * inv;
  const double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  if (!std::isfinite(yaw)) {return false;}
  yaw_rad = normalizeRad(yaw);
  return true;
}

enum class SystemHealth : uint8_t { NO_DATA = 0, DEGRADED, OK };
enum class HeadingSource : uint8_t { NONE = 0, EKF, HEADING, IMU };
enum class HdopSource : uint8_t { NONE = 0, TOPIC, COVARIANCE };

inline const char * systemHealthName(SystemHealth h) noexcept
{
  static constexpr const char * kNames[] = {"NO_DATA", "DEGRADED", "OK"};
  const auto i = static_cast<size_t>(h);
  return i < 3 ? kNames[i] : "NO_DATA";
}

inline const char * headingSourceName(HeadingSource src) noexcept
{
  static constexpr const char * kNames[] = {"NONE", "EKF", "HEADING", "IMU"};
  const auto i = static_cast<size_t>(src);
  return i < 4 ? kNames[i] : "NONE";
}

inline const char * hdopSourceName(HdopSource src) noexcept
{
  static constexpr const char * kNames[] = {"NONE", "TOPIC", "COVARIANCE"};
  const auto i = static_cast<size_t>(src);
  return i < 3 ? kNames[i] : "NONE";
}

struct IntegratorConfig
{
  double gps_timeout_sec = 2.0;
  double imu_timeout_sec = 0.5;
  double ekf_timeout_sec = 0.5;
  double odom_timeout_sec = 0.5;
  double max_hdop = 5.0;
  bool heading_in_degrees = true;

  bool isValid() const noexcept
  {
    const auto pos = [](double v) {return std::isfinite(v) && v > 0.0;};
    return pos(gps_timeout_sec) && pos(imu_timeout_sec) && pos(ekf_timeout_sec) &&
           pos(odom_timeout_sec) && pos(max_hdop);
  }
};

struct GpsState
{
  bool valid = false, fix_ok = false, hdop_ok = false;
  double lat = 0.0, lon = 0.0, hdop = -1.0;
  HdopSource hdop_source = HdopSource::NONE;
};

struct ImuState
{
  bool valid = false;
  double heading_rad = 0.0, heading_deg = 0.0, yaw_rate_rad_s = 0.0, accel_x = 0.0, accel_y = 0.0;
};

struct HeadingState
{
  bool valid = false;
  double rad = 0.0, deg = 0.0;
};

struct EkfState
{
  bool valid = false;
  double x = 0.0, y = 0.0, heading_rad = 0.0, heading_deg = 0.0;
  double vx = 0.0, vy = 0.0, wz = 0.0, cov_xy = 0.0, cov_yaw = 0.0;
};

struct OdomState
{
  bool valid = false;
  double x = 0.0, y = 0.0, yaw_rad = 0.0, yaw_deg = 0.0, vx = 0.0, wz = 0.0;
};

struct WorldState
{
  SystemHealth system_status = SystemHealth::NO_DATA;
  GpsState gps;
  ImuState imu;
  HeadingState direct_heading;
  EkfState ekf;
  OdomState odom;
  double fused_heading_rad = 0.0, fused_heading_deg = 0.0;
  HeadingSource heading_source = HeadingSource::NONE;
};

class PatrolIntegrator
{
public:
  explicit PatrolIntegrator(const IntegratorConfig & cfg = IntegratorConfig{})
  : cfg_(cfg),
    gps_timeout_ns_(secToNs(cfg.gps_timeout_sec)),
    imu_timeout_ns_(secToNs(cfg.imu_timeout_sec)),
    ekf_timeout_ns_(secToNs(cfg.ekf_timeout_sec)),
    odom_timeout_ns_(secToNs(cfg.odom_timeout_sec)) {}

  bool onGpsFix(
    double lat, double lon, int8_t fix_status, int8_t min_valid_status,
    uint8_t cov_type, uint8_t unknown_cov_type, double cov_e, double cov_n, int64_t now_ns)
  {
    const bool fix_ok = allFinite({lat, lon}) &&
      lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0 &&
      fix_status >= min_valid_status;

    GpsFixSample sample{};
    if (fix_ok) {sample.lat = cleanZero(lat); sample.lon = cleanZero(lon);}
    if (cov_type != unknown_cov_type && allFinite({cov_e, cov_n}) &&
      cov_e >= 0.0 && cov_n >= 0.0)
    {
      const double est = std::sqrt(cov_e + cov_n);
      if (std::isfinite(est)) {sample.cov_hdop_ok = true; sample.cov_hdop = cleanZero(est);}
    }
    gps_fix_.store(sample, fix_ok, now_ns);
    return fix_ok;
  }

  bool onGpsHdop(double hdop, int64_t now_ns)
  {
    if (!std::isfinite(hdop) || hdop < 0.0) {gps_hdop_.store(-1.0, false, now_ns); return false;}
    gps_hdop_.store(cleanZero(hdop), true, now_ns);
    return true;
  }

  bool onImu(
    double qx, double qy, double qz, double qw,
    double yaw_rate, double ax, double ay, int64_t now_ns)
  {
    double yaw = 0.0;
    if (!quatToYaw(qx, qy, qz, qw, yaw) || !allFinite({yaw_rate, ax, ay})) {
      imu_.invalidate(now_ns);
      return false;
    }
    imu_.store(
      {true, yaw, radToDeg360(yaw), cleanZero(yaw_rate), cleanZero(ax), cleanZero(ay)},
      true, now_ns);
    return true;
  }

  bool onDirectHeading(double value, int64_t now_ns)
  {
    if (!std::isfinite(value)) {heading_.invalidate(now_ns); return false;}
    const double rad = normalizeRad(cfg_.heading_in_degrees ? value * kDeg2Rad : value);
    const double deg = cfg_.heading_in_degrees ? normalizeDeg360(value) : radToDeg360(rad);
    heading_.store({true, rad, deg}, true, now_ns);
    return true;
  }

  bool onEkf(
    double x, double y, double qx, double qy, double qz, double qw,
    double vx, double vy, double wz, double cov_x, double cov_y, double cov_yaw, int64_t now_ns)
  {
    double yaw = 0.0;
    if (!quatToYaw(qx, qy, qz, qw, yaw) ||
      !allFinite({x, y, vx, vy, wz, cov_x, cov_y, cov_yaw}) ||
      cov_x < 0.0 || cov_y < 0.0 || cov_yaw < 0.0)
    {
      ekf_.invalidate(now_ns);
      return false;
    }
    ekf_.store(
      {true, cleanZero(x), cleanZero(y), yaw, radToDeg360(yaw), cleanZero(vx), cleanZero(vy),
        cleanZero(wz), cleanZero(cov_x + cov_y), cleanZero(cov_yaw)},
      true, now_ns);
    return true;
  }

  bool onOdom(
    double x, double y, double qx, double qy, double qz, double qw,
    double vx, double wz, int64_t now_ns)
  {
    double yaw = 0.0;
    if (!quatToYaw(qx, qy, qz, qw, yaw) || !allFinite({x, y, vx, wz})) {
      odom_.invalidate(now_ns);
      return false;
    }
    odom_.store(
      {true, cleanZero(x), cleanZero(y), yaw, radToDeg360(yaw), cleanZero(vx), cleanZero(wz)},
      true, now_ns);
    return true;
  }

  WorldState step(int64_t now_ns) const
  {
    WorldState out;
    const bool fix_fresh = gps_fix_.isFresh(now_ns, gps_timeout_ns_);
    const bool hdop_fresh = gps_hdop_.isFresh(now_ns, gps_timeout_ns_);
    out.gps.fix_ok = fix_fresh && gps_fix_.valid;
    if (out.gps.fix_ok) {out.gps.lat = gps_fix_.data.lat; out.gps.lon = gps_fix_.data.lon;}
    if (hdop_fresh && gps_hdop_.valid) {
      out.gps.hdop = gps_hdop_.data;
      out.gps.hdop_source = HdopSource::TOPIC;
      out.gps.hdop_ok = (out.gps.hdop <= cfg_.max_hdop);
    } else if (fix_fresh && gps_fix_.data.cov_hdop_ok) {
      out.gps.hdop = gps_fix_.data.cov_hdop;
      out.gps.hdop_source = HdopSource::COVARIANCE;
      out.gps.hdop_ok = (out.gps.hdop <= cfg_.max_hdop);
    }
    out.gps.valid = out.gps.fix_ok && out.gps.hdop_ok;

    const bool imu_fresh = imu_.applyIfFresh(now_ns, imu_timeout_ns_, out.imu);
    const bool heading_fresh = heading_.applyIfFresh(now_ns, imu_timeout_ns_, out.direct_heading);
    const bool ekf_fresh = ekf_.applyIfFresh(now_ns, ekf_timeout_ns_, out.ekf);
    const bool odom_fresh = odom_.applyIfFresh(now_ns, odom_timeout_ns_, out.odom);

    // Heading priority: EKF > HEADING > IMU > NONE (wheel odom drifts, excluded).
    if (out.ekf.valid) {
      out.fused_heading_rad = out.ekf.heading_rad;
      out.fused_heading_deg = out.ekf.heading_deg;
      out.heading_source = HeadingSource::EKF;
    } else if (out.direct_heading.valid) {
      out.fused_heading_rad = out.direct_heading.rad;
      out.fused_heading_deg = out.direct_heading.deg;
      out.heading_source = HeadingSource::HEADING;
    } else if (out.imu.valid) {
      out.fused_heading_rad = out.imu.heading_rad;
      out.fused_heading_deg = out.imu.heading_deg;
      out.heading_source = HeadingSource::IMU;
    }

    const bool any_fresh =
      fix_fresh || hdop_fresh || imu_fresh || heading_fresh || ekf_fresh || odom_fresh;
    const bool heading_ok = out.imu.valid || out.direct_heading.valid;
    out.system_status = !any_fresh ? SystemHealth::NO_DATA :
      (out.gps.valid && heading_ok && out.ekf.valid) ? SystemHealth::OK : SystemHealth::DEGRADED;
    return out;
  }

private:
  struct GpsFixSample
  {
    double lat = 0.0, lon = 0.0, cov_hdop = -1.0;
    bool cov_hdop_ok = false;
  };

  template<typename T>
  struct TimedSample
  {
    bool has = false, valid = false;
    int64_t last_ns = 0;
    T data{};

    void store(const T & value, bool ok, int64_t now_ns)
    {
      has = true; valid = ok; last_ns = now_ns; data = value;
    }
    void invalidate(int64_t now_ns) {store(T{}, false, now_ns);}
    bool isFresh(int64_t now_ns, int64_t timeout_ns) const noexcept
    {
      const int64_t age = now_ns - last_ns;
      return has && age >= 0 && age <= timeout_ns;
    }
    bool applyIfFresh(int64_t now_ns, int64_t timeout_ns, T & dst) const noexcept
    {
      const bool fresh = isFresh(now_ns, timeout_ns);
      if (fresh && valid) {dst = data;}
      return fresh;
    }
  };

  static int64_t secToNs(double sec) noexcept
  {
    return static_cast<int64_t>(std::llround(sec * 1e9));
  }

  IntegratorConfig cfg_;
  int64_t gps_timeout_ns_, imu_timeout_ns_, ekf_timeout_ns_, odom_timeout_ns_;
  TimedSample<GpsFixSample> gps_fix_;
  TimedSample<double> gps_hdop_{false, false, 0, -1.0};
  TimedSample<ImuState> imu_;
  TimedSample<HeadingState> heading_;
  TimedSample<EkfState> ekf_;
  TimedSample<OdomState> odom_;
};

}  // namespace patrol_bridge
