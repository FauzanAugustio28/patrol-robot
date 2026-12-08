// Copyright 2026 Patrol Robot Workspace
// Central WorldState aggregator, GPS-ready ENU pipeline, and dual local/global 2D EKF (C++17).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>

#include "patrol_bridge/ekf2d.hpp"

namespace patrol_bridge
{

inline constexpr double kRad2Deg = 180.0 / kPi, kDeg2Rad = kPi / 180.0;
inline constexpr int64_t kNsPerSec = 1000000000LL;
inline constexpr double kSecPerNs = 1e-9;

inline int64_t secToNs(double sec) noexcept
{
  return static_cast<int64_t>(std::llround(sec * static_cast<double>(kNsPerSec)));
}

inline bool allFinite(std::initializer_list<double> values) noexcept
{
  return std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);});
}

inline double normalizeRad(double rad) noexcept {return wrapPi(rad);}

inline double normalizeDeg360(double deg) noexcept
{
  if (!std::isfinite(deg)) {return 0.0;}
  double d = std::fmod(deg, 360.0);
  if (d < 0.0) {d += 360.0;}
  return (d >= 360.0 || d == 0.0) ? 0.0 : d;
}

inline double radToDeg360(double rad) noexcept {return normalizeDeg360(wrapPi(rad) * kRad2Deg);}

inline bool isValidLatLon(double lat_deg, double lon_deg) noexcept
{
  constexpr double kNullIslandEpsDeg = 1e-6;  // reject uninitialized (0, 0) GPS reports
  return allFinite({lat_deg, lon_deg}) &&
         lat_deg >= -90.0 && lat_deg <= 90.0 && lon_deg >= -180.0 && lon_deg <= 180.0 &&
         !(std::abs(lat_deg) < kNullIslandEpsDeg && std::abs(lon_deg) < kNullIslandEpsDeg);
}

inline bool quatToRpy(
  double qx, double qy, double qz, double qw,
  double & roll_rad, double & pitch_rad, double & yaw_rad) noexcept
{
  constexpr double kMinQuatNormSq = 1e-12;
  if (!allFinite({qx, qy, qz, qw})) {return false;}
  const double norm_sq = qx * qx + qy * qy + qz * qz + qw * qw;
  if (!std::isfinite(norm_sq) || norm_sq < kMinQuatNormSq) {return false;}
  const double inv = 1.0 / std::sqrt(norm_sq);
  const double x = qx * inv, y = qy * inv, z = qz * inv, w = qw * inv;
  const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
  const double pitch = std::asin(sinp);
  const double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  if (!allFinite({roll, pitch, yaw})) {return false;}
  roll_rad = wrapPi(roll);
  pitch_rad = cleanZero(pitch);
  yaw_rad = wrapPi(yaw);
  return true;
}

inline bool quatToYaw(double qx, double qy, double qz, double qw, double & yaw_rad) noexcept
{
  double r = 0.0, p = 0.0;
  return quatToRpy(qx, qy, qz, qw, r, p, yaw_rad);
}

// WGS84 local tangent plane conversion (ENU: +X = East, +Y = North) using ellipsoid radii RM/RN.
inline void latLonToEnu(
  double lat_deg, double lon_deg, double ref_lat_deg, double ref_lon_deg,
  double & east_m, double & north_m) noexcept
{
  constexpr double kWgs84SemiMajorM = 6378137.0, kWgs84EccSq = 0.006694379990141316;
  const double lat0 = ref_lat_deg * kDeg2Rad, sin0 = std::sin(lat0), cos0 = std::cos(lat0);
  const double w2 = 1.0 - kWgs84EccSq * sin0 * sin0, w = std::sqrt(w2);
  const double rn = kWgs84SemiMajorM / w, rm = kWgs84SemiMajorM * (1.0 - kWgs84EccSq) / (w * w2);
  east_m = cleanZero(wrapPi((lon_deg - ref_lon_deg) * kDeg2Rad) * rn * cos0);
  north_m = cleanZero((lat_deg - ref_lat_deg) * kDeg2Rad * rm);
}

enum class SystemHealth : uint8_t { NO_DATA = 0, DEGRADED, OK };
enum class LocalizationMode : uint8_t { NONE = 0, LOCAL_EKF, GLOBAL_EKF };
enum class HeadingSource : uint8_t { NONE = 0, EKF, HEADING, IMU };
enum class HdopSource : uint8_t { NONE = 0, TOPIC, COVARIANCE };
enum class DatumStatus : uint8_t { UNINITIALIZED = 0, COLLECTING, LOCKED, LOCKED_FALLBACK };

template<typename Enum, size_t N>
inline const char * enumName(Enum val, const char * const (&names)[N]) noexcept
{
  const auto i = static_cast<size_t>(val);
  return i < N ? names[i] : names[0];
}
inline const char * systemHealthName(SystemHealth h) noexcept
{
  static constexpr const char * k[] = {"NO_DATA", "DEGRADED", "OK"};
  return enumName(h, k);
}
inline const char * localizationModeName(LocalizationMode m) noexcept
{
  static constexpr const char * k[] = {"NONE", "LOCAL_EKF", "GLOBAL_EKF"};
  return enumName(m, k);
}
inline const char * headingSourceName(HeadingSource src) noexcept
{
  static constexpr const char * k[] = {"NONE", "EKF", "HEADING", "IMU"};
  return enumName(src, k);
}
inline const char * hdopSourceName(HdopSource src) noexcept
{
  static constexpr const char * k[] = {"NONE", "TOPIC", "COVARIANCE"};
  return enumName(src, k);
}
inline const char * datumStatusName(DatumStatus st) noexcept
{
  static constexpr const char * k[] = {"UNINITIALIZED", "COLLECTING", "LOCKED", "LOCKED_FALLBACK"};
  return enumName(st, k);
}

struct IntegratorConfig
{
  double gps_timeout_sec = 2.0, imu_timeout_sec = 0.5, ekf_timeout_sec = 0.5;
  double odom_timeout_sec = 0.5, max_hdop = 5.0;
  double gps_hdop_scale_m = 1.5;       // 1-sigma per axis (m) per HDOP unit (non-RTK)
  double gps_min_std_m = 1.5;          // realistic non-RTK 1-sigma floor (nominal 2-5 m accuracy)
  double gps_mahalanobis_gate = 16.0;  // 2-DOF chi^2 gate (~4 sigma) for multipath rejection
  int gps_resync_rejects = 5;          // consistent gated GPS fixes before blackout resync
  // Adaptive GPS covariance inflation based on 2-DOF innovation Mahalanobis d^2.
  bool gps_adaptive_cov_enabled = true;
  double gps_adaptive_d2_ref = 2.0;      // 2-DOF expected innovation E[d^2] = 2.0
  double gps_adaptive_gain = 1.0;        // inflation slope above d2_ref
  double gps_adaptive_scale_min = 1.0;   // lower bound on variance inflation factor
  double gps_adaptive_scale_max = 25.0;  // upper bound on variance inflation factor (5x sigma)
  // GPS Course-Over-Ground (COG) heading fusion for BNO08x magnetometer bias correction.
  // Strictly enabled ONLY during straight forward motion (never stationary or turning).
  bool cog_enabled = true;
  double cog_min_vx_mps = 0.6;           // minimum forward speed (m/s)
  double cog_max_wz_rad_s = 0.1;         // maximum angular rate (rad/s)
  double cog_max_hdop = 2.5;             // maximum HDOP for trustworthy COG
  int cog_min_satellites = 6;            // minimum satellites (when satellite count available)
  double cog_min_disp_m = 1.5;           // minimum ENU chord distance (m) to compute COG
  double cog_yaw_var_rad2 = 0.04;        // measurement variance for COG yaw update (~11.5 deg 1-sig)
  double cog_max_innov_rad = 0.79;       // ~45 deg innovation cap against multipath/reverse errors
  double cog_bias_alpha = 0.2;           // low-pass gain for online BNO08x magnetometer bias
  double cog_max_bias_rad = 0.52;        // ~30 deg clamp on learned magnetometer bias
  // Multi-fix ENU auto-datum averaging for non-RTK GPS startup accuracy.
  int datum_avg_samples = 8;           // N initial quality-filtered fixes to average (default 5-10)
  double datum_avg_timeout_sec = 15.0; // timeout before locking fallback average of collected fixes
  double datum_max_hdop = 3.0;         // stricter HDOP threshold during datum collection
  int datum_min_satellites = 6;        // minimum satellites required when sat count is available
  bool datum_require_satellites = false;  // if true, wait for /gps/satellites before accepting
  // Zero-velocity GPS freeze (ZUPT) with hysteresis and debounce against stationary non-RTK drift.
  bool zupt_enabled = true;
  double zupt_enter_vx_mps = 0.03;
  double zupt_enter_wz_rad_s = 0.03;
  double zupt_exit_vx_mps = 0.06;
  double zupt_exit_wz_rad_s = 0.06;
  double zupt_enter_debounce_sec = 0.8;
  double zupt_exit_debounce_sec = 0.2;
  double imu_yaw_gate_rad = 0.52;      // ~30 deg gate against brief magnetic spikes
  int imu_resync_rejects = 20;         // consistent gated IMU samples before smooth North lock
  bool odom_fuse_abs_yaw = false;      // false: ekf_odom uses gyro_z+odom only (no IMU double-count)
  double imu_yaw_decorr_scale = 2.5;   // variance inflation on ekf_map yaw when gyro_z also fused
  double default_imu_yaw_var = 0.02, default_imu_gz_var = 0.005;
  double default_odom_vx_var = 0.02, default_odom_wz_var = 0.25;
  bool ekf_enabled = true;             // false bypasses EKF (raw /odom + /imu/data fallback)
  bool use_internal_ekf = true, heading_in_degrees = true, has_fixed_datum = false;
  double datum_lat_deg = 0.0, datum_lon_deg = 0.0, datum_alt_m = 0.0;
  Ekf2DConfig ekf_cfg{};

  bool isValid() const noexcept
  {
    return allPositive({
        gps_timeout_sec, imu_timeout_sec, ekf_timeout_sec, odom_timeout_sec, max_hdop,
        gps_hdop_scale_m, gps_min_std_m, gps_mahalanobis_gate,
        gps_adaptive_d2_ref, gps_adaptive_scale_min, gps_adaptive_scale_max,
        cog_min_vx_mps, cog_max_wz_rad_s, cog_max_hdop, cog_min_disp_m,
        cog_yaw_var_rad2, cog_max_innov_rad, cog_max_bias_rad,
        datum_avg_timeout_sec, datum_max_hdop,
        zupt_enter_vx_mps, zupt_enter_wz_rad_s, zupt_exit_vx_mps, zupt_exit_wz_rad_s,
        imu_yaw_gate_rad,
        default_imu_yaw_var, default_imu_gz_var, default_odom_vx_var, default_odom_wz_var}) &&
           std::isfinite(gps_adaptive_gain) && gps_adaptive_gain >= 0.0 &&
           gps_adaptive_scale_min >= 1.0 && gps_adaptive_scale_max >= gps_adaptive_scale_min &&
           std::isfinite(cog_bias_alpha) && cog_bias_alpha > 0.0 && cog_bias_alpha <= 1.0 &&
           cog_min_satellites >= 0 &&
           datum_avg_samples >= 1 && datum_min_satellites >= 0 &&
           std::isfinite(datum_alt_m) &&
           std::isfinite(zupt_enter_debounce_sec) && zupt_enter_debounce_sec >= 0.0 &&
           std::isfinite(zupt_exit_debounce_sec) && zupt_exit_debounce_sec >= 0.0 &&
           zupt_exit_vx_mps >= zupt_enter_vx_mps && zupt_exit_wz_rad_s >= zupt_enter_wz_rad_s &&
           gps_resync_rejects >= 1 && imu_resync_rejects >= 1 &&
           std::isfinite(imu_yaw_decorr_scale) && imu_yaw_decorr_scale >= 1.0 &&
           (!has_fixed_datum || isValidLatLon(datum_lat_deg, datum_lon_deg)) && ekf_cfg.isValid();
  }
};

struct GpsState
{
  bool valid = false, fix_ok = false, hdop_ok = false, datum_ready = false, fused = false;
  bool zupt_frozen = false, cog_fused = false;
  int satellites = -1;
  int datum_samples = 0;
  int datum_target_samples = 1;
  DatumStatus datum_status = DatumStatus::UNINITIALIZED;
  double lat = 0.0, lon = 0.0, alt = 0.0, hdop = -1.0;
  double x = 0.0, y = 0.0, var_x = 0.0, var_y = 0.0, sigma_m = 0.0;
  double mahalanobis_d2 = 0.0, cov_inflation_scale = 1.0;
  double cog_yaw_deg = 0.0, mag_yaw_bias_deg = 0.0;
  HdopSource hdop_source = HdopSource::NONE;
};
struct ImuState
{
  bool valid = false;
  double heading_rad = 0.0, heading_deg = 0.0, yaw_rate_rad_s = 0.0, accel_x = 0.0, accel_y = 0.0;
  double roll_rad = 0.0, pitch_rad = 0.0, roll_deg = 0.0, pitch_deg = 0.0;
};
struct HeadingState {bool valid = false; double rad = 0.0, deg = 0.0;};
struct EkfState
{
  bool valid = false;
  double x = 0.0, y = 0.0, heading_rad = 0.0, heading_deg = 0.0, vx = 0.0, vy = 0.0, wz = 0.0;
  double cov_x = 0.0, cov_y = 0.0, cov_xy = 0.0, cov_yaw = 0.0, cov_vx = 0.0, cov_wz = 0.0;
};
struct OdomState
{
  bool valid = false;
  double x = 0.0, y = 0.0, yaw_rad = 0.0, yaw_deg = 0.0, vx = 0.0, wz = 0.0;
};
struct WorldState
{
  SystemHealth system_status = SystemHealth::NO_DATA;
  LocalizationMode localization_mode = LocalizationMode::NONE;
  GpsState gps;
  ImuState imu;
  HeadingState direct_heading;
  EkfState ekf;
  OdomState odom;
  Pose2D odom_filtered_pose{}, map_to_odom{};
  double fused_heading_rad = 0.0, fused_heading_deg = 0.0;
  HeadingSource heading_source = HeadingSource::NONE;
  bool gps_updated = false;
};

class PatrolIntegrator
{
public:
  explicit PatrolIntegrator(const IntegratorConfig & cfg = IntegratorConfig{})
  : cfg_(cfg), gps_timeout_ns_(secToNs(cfg.gps_timeout_sec)),
    imu_timeout_ns_(secToNs(cfg.imu_timeout_sec)), ekf_timeout_ns_(secToNs(cfg.ekf_timeout_sec)),
    odom_timeout_ns_(secToNs(cfg.odom_timeout_sec)),
    datum_avg_timeout_ns_(secToNs(cfg.datum_avg_timeout_sec)),
    zupt_enter_debounce_ns_(secToNs(cfg.zupt_enter_debounce_sec)),
    zupt_exit_debounce_ns_(secToNs(cfg.zupt_exit_debounce_sec)),
    ekf_odom_(cfg.ekf_cfg), ekf_map_(cfg.ekf_cfg)
  {
    if (cfg_.has_fixed_datum) {
      anchorDatum(
        cfg_.datum_lat_deg, cfg_.datum_lon_deg, cfg_.datum_alt_m,
        0.0, 0.0, DatumStatus::LOCKED, 1);
    }
  }

  bool onGpsFix(
    double lat_deg, double lon_deg, int8_t fix_status, int8_t min_valid_status,
    uint8_t cov_type, uint8_t unknown_cov_type, double cov_e_m2, double cov_n_m2,
    int64_t stamp_ns, double alt_m = 0.0)
  {
    const bool fix_ok = isValidLatLon(lat_deg, lon_deg) && fix_status >= min_valid_status;
    GpsFixSample sample{};
    if (fix_ok) {
      sample.lat_deg = cleanZero(lat_deg);
      sample.lon_deg = cleanZero(lon_deg);
      sample.alt_m = std::isfinite(alt_m) ? cleanZero(alt_m) : 0.0;
    }
    if (cov_type != unknown_cov_type && allPositive({cov_e_m2, cov_n_m2})) {
      const double est_hdop = std::sqrt(0.5 * (cov_e_m2 + cov_n_m2)) / cfg_.gps_hdop_scale_m;
      if (std::isfinite(est_hdop) && est_hdop > 0.0) {
        sample.cov_hdop_ok = true;
        sample.cov_hdop = cleanZero(est_hdop);
        sample.cov_e_m2 = cov_e_m2;
        sample.cov_n_m2 = cov_n_m2;
      }
    }
    gps_fix_.store(sample, fix_ok, stamp_ns);
    gps_pending_ = fix_ok;
    return fix_ok;
  }

  bool onGpsHdop(double hdop, int64_t stamp_ns)
  {
    const bool ok = std::isfinite(hdop) && hdop > 0.0;
    gps_hdop_.store(ok ? cleanZero(hdop) : -1.0, ok, stamp_ns);
    return ok;
  }

  bool onGpsSatellites(int sat_count, int64_t stamp_ns)
  {
    const bool ok = sat_count >= 0;
    gps_sats_.store(ok ? sat_count : -1, ok, stamp_ns);
    return ok;
  }

  bool onImu(
    double qx, double qy, double qz, double qw, double yaw_rate_rad_s,
    double ax_mps2, double ay_mps2, int64_t stamp_ns, double cov_yaw = 0.0, double cov_gz = 0.0)
  {
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    if (!quatToRpy(qx, qy, qz, qw, roll, pitch, yaw) ||
      !allFinite({yaw_rate_rad_s, ax_mps2, ay_mps2}))
    {
      imu_.invalidate(stamp_ns);
      return false;
    }
    // Subtract online BNO08x magnetometer yaw bias estimated from straight-motion GPS COG.
    // On a 4WD chassis with DC motors, BTS7960 drivers, and LiPo power buses, hard/soft-iron
    // fields bias the magnetometer by 5-25 deg; COG is immune to magnetism and gradually
    // removes that bias so the corrected heading persists even when slowing, turning, or stopped.
    last_raw_imu_yaw_rad_ = yaw;
    has_last_raw_imu_yaw_ = true;
    const double corrected_yaw = wrapPi(yaw - mag_yaw_bias_rad_);
    imu_.store(
      {true, corrected_yaw, radToDeg360(corrected_yaw), cleanZero(yaw_rate_rad_s),
        cleanZero(ax_mps2), cleanZero(ay_mps2), roll, pitch,
        cleanZero(roll * kRad2Deg), cleanZero(pitch * kRad2Deg)}, true, stamp_ns);
    if (cfg_.ekf_enabled && cfg_.use_internal_ekf && advanceEkf(stamp_ns, imu_timeout_ns_)) {
      const bool gz_fused =
        updateBothScalar(Ekf2D::W, yaw_rate_rad_s, cov_gz, cfg_.default_imu_gz_var);
      double r_yaw = 0.0;
      if (resolveVar(cov_yaw, cfg_.default_imu_yaw_var, r_yaw)) {
        fuseYawWithGate(corrected_yaw, r_yaw, gz_fused);
        ekf_active_ = true;
      }
    }
    return true;
  }

  bool onDirectHeading(double value, int64_t stamp_ns)
  {
    if (!std::isfinite(value)) {heading_.invalidate(stamp_ns); return false;}
    const double rad = wrapPi(cfg_.heading_in_degrees ? value * kDeg2Rad : value);
    const double deg = cfg_.heading_in_degrees ? normalizeDeg360(value) : radToDeg360(rad);
    heading_.store({true, rad, deg}, true, stamp_ns);
    if (cfg_.ekf_enabled && cfg_.use_internal_ekf && !imu_.isFresh(stamp_ns, imu_timeout_ns_) &&
      advanceEkf(stamp_ns, imu_timeout_ns_))
    {
      fuseYawWithGate(rad, cfg_.default_imu_yaw_var, false);
      ekf_active_ = true;
    }
    return true;
  }

  bool onEkf(
    double x, double y, double qx, double qy, double qz, double qw,
    double vx, double vy, double wz, double cov_x, double cov_y, double cov_yaw, int64_t stamp_ns)
  {
    double yaw = 0.0;
    if (!quatToYaw(qx, qy, qz, qw, yaw) || !allFinite({x, y, vx, vy, wz, cov_x, cov_y, cov_yaw}) ||
      cov_x < 0.0 || cov_y < 0.0 || cov_yaw < 0.0)
    {
      ekf_.invalidate(stamp_ns);
      return false;
    }
    ekf_.store(
      {true, cleanZero(x), cleanZero(y), yaw, radToDeg360(yaw), cleanZero(vx), cleanZero(vy),
        cleanZero(wz), cleanZero(cov_x), cleanZero(cov_y), cleanZero(cov_x + cov_y),
        cleanZero(cov_yaw), 0.0, 0.0}, true, stamp_ns);
    return true;
  }

  bool onOdom(
    double x, double y, double qx, double qy, double qz, double qw,
    double vx_mps, double wz_rad_s, int64_t stamp_ns, double cov_vx = 0.0, double cov_wz = 0.0)
  {
    double yaw = 0.0;
    if (!quatToYaw(qx, qy, qz, qw, yaw) || !allFinite({x, y, vx_mps, wz_rad_s})) {
      odom_.invalidate(stamp_ns);
      return false;
    }
    odom_.store(
      {true, cleanZero(x), cleanZero(y), yaw, radToDeg360(yaw),
        cleanZero(vx_mps), cleanZero(wz_rad_s)}, true, stamp_ns);
    if (cfg_.ekf_enabled && cfg_.use_internal_ekf && advanceEkf(stamp_ns, odom_timeout_ns_)) {
      updateBothScalar(Ekf2D::V, vx_mps, cov_vx, cfg_.default_odom_vx_var);
      updateBothScalar(Ekf2D::W, wz_rad_s, cov_wz, cfg_.default_odom_wz_var);
    }
    return true;
  }

  WorldState step(int64_t now_ns)
  {
    WorldState out;
    bool fix_fresh = false, hdop_fresh = false;
    out.gps = evaluateGps(now_ns, fix_fresh, hdop_fresh);
    const bool imu_fresh = imu_.applyIfFresh(now_ns, imu_timeout_ns_, out.imu);
    const bool heading_fresh = heading_.applyIfFresh(now_ns, imu_timeout_ns_, out.direct_heading);
    const bool odom_fresh = odom_.applyIfFresh(now_ns, odom_timeout_ns_, out.odom);

    bool ekf_fresh = false;
    if (!cfg_.ekf_enabled) {
      stepBypassEkf(now_ns, out);
    } else if (cfg_.use_internal_ekf) {
      ekf_fresh = stepInternalEkf(now_ns, odom_fresh, imu_fresh, heading_fresh, out);
    } else {
      ekf_fresh = stepExternalEkf(now_ns, out);
    }
    selectFusedHeading(out);

    const bool any_fresh =
      fix_fresh || hdop_fresh || imu_fresh || heading_fresh || ekf_fresh || odom_fresh;
    const bool heading_ok = out.imu.valid || out.direct_heading.valid;
    const bool gps_ok = out.gps.valid && (!cfg_.use_internal_ekf || out.gps.fused);
    if (!cfg_.ekf_enabled) {
      out.system_status = !any_fresh ? SystemHealth::NO_DATA :
        (heading_ok && out.odom.valid) ? SystemHealth::OK : SystemHealth::DEGRADED;
    } else {
      out.system_status = !any_fresh ? SystemHealth::NO_DATA :
        (gps_ok && heading_ok && out.ekf.valid) ? SystemHealth::OK : SystemHealth::DEGRADED;
    }
    return out;
  }

  bool datumReady() const noexcept {return datum_ready_;}
  double datumLat() const noexcept {return datum_lat_deg_;}
  double datumLon() const noexcept {return datum_lon_deg_;}
  double datumAlt() const noexcept {return datum_alt_m_;}
  DatumStatus datumStatus() const noexcept {return datum_status_;}
  int datumUsedSamples() const noexcept {return datum_used_samples_;}
  int datumTargetSamples() const noexcept {return cfg_.datum_avg_samples;}
  double magYawBiasRad() const noexcept {return mag_yaw_bias_rad_;}

private:
  static constexpr double kMinMeasVar = 1e-4, kImuClusterTolRad = 0.25;
  static constexpr double kMinGpsClusterTolM = 5.0, kGpsClusterSigmaMult = 3.0;

  struct GpsFixSample
  {
    double lat_deg = 0.0, lon_deg = 0.0, alt_m = 0.0;
    double cov_hdop = -1.0, cov_e_m2 = 0.0, cov_n_m2 = 0.0;
    bool cov_hdop_ok = false;
  };

  struct DatumAccumulator
  {
    int count = 0;
    double ref_lon_deg = 0.0;
    double sum_lat_deg = 0.0, sum_dlon_deg = 0.0, sum_alt_m = 0.0;
    double sum_ekf_x_m = 0.0, sum_ekf_y_m = 0.0;

    void add(double lat, double lon, double alt, double ekf_x, double ekf_y) noexcept
    {
      if (count == 0) {ref_lon_deg = lon;}
      double dlon = lon - ref_lon_deg;
      if (dlon > 180.0) {dlon -= 360.0;}
      if (dlon < -180.0) {dlon += 360.0;}
      sum_lat_deg += lat;
      sum_dlon_deg += dlon;
      sum_alt_m += alt;
      sum_ekf_x_m += ekf_x;
      sum_ekf_y_m += ekf_y;
      ++count;
    }

    void mean(
      double & lat, double & lon, double & alt,
      double & ekf_x, double & ekf_y) const noexcept
    {
      const double inv = 1.0 / static_cast<double>(count);
      lat = cleanZero(sum_lat_deg * inv);
      double avg_lon = ref_lon_deg + sum_dlon_deg * inv;
      if (avg_lon > 180.0) {avg_lon -= 360.0;}
      if (avg_lon < -180.0) {avg_lon += 360.0;}
      lon = cleanZero(avg_lon);
      alt = cleanZero(sum_alt_m * inv);
      ekf_x = cleanZero(sum_ekf_x_m * inv);
      ekf_y = cleanZero(sum_ekf_y_m * inv);
    }
  };

  template<typename T>
  struct TimedSample
  {
    bool has = false, valid = false;
    int64_t last_ns = 0;
    T data{};

    void store(const T & v, bool ok, int64_t t) noexcept
    {
      has = true; valid = ok; last_ns = t; data = v;
    }
    void invalidate(int64_t t) noexcept {store(T{}, false, t);}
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

  template<typename Fn>
  void forBothEkfs(Fn && fn) noexcept {fn(ekf_odom_); fn(ekf_map_);}

  // REP-145: <0 disables axis, 0 uses fallback default, >0 uses measured variance with floor.
  static bool resolveVar(double measured, double fallback, double & out_var) noexcept
  {
    if (!std::isfinite(measured) || measured < 0.0) {return false;}
    out_var = (measured == 0.0) ? fallback : std::max(kMinMeasVar, measured);
    return true;
  }

  bool updateBothScalar(size_t idx, double z, double measured_var, double fallback_var) noexcept
  {
    double r = 0.0;
    if (!resolveVar(measured_var, fallback_var, r)) {return false;}
    forBothEkfs([&](Ekf2D & e) {e.updateScalar(idx, z, r);});
    ekf_active_ = true;
    return true;
  }

  static void selectFusedHeading(WorldState & out) noexcept
  {
    // Priority: EKF > direct heading > IMU (raw wheel odom drifts, excluded).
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
  }

  GpsState evaluateGps(int64_t now_ns, bool & fix_fresh, bool & hdop_fresh) const noexcept
  {
    GpsState gps;
    fix_fresh = gps_fix_.isFresh(now_ns, gps_timeout_ns_);
    hdop_fresh = gps_hdop_.isFresh(now_ns, gps_timeout_ns_);
    gps.fix_ok = fix_fresh && gps_fix_.valid;
    if (gps.fix_ok) {
      gps.lat = gps_fix_.data.lat_deg;
      gps.lon = gps_fix_.data.lon_deg;
      gps.alt = gps_fix_.data.alt_m;
    }
    if (gps_sats_.isFresh(now_ns, gps_timeout_ns_) && gps_sats_.valid) {
      gps.satellites = gps_sats_.data;
    }

    const double min_var = cfg_.gps_min_std_m * cfg_.gps_min_std_m;
    if (hdop_fresh && gps_hdop_.valid) {
      gps.hdop = gps_hdop_.data;
      gps.hdop_source = HdopSource::TOPIC;
      gps.hdop_ok = (gps.hdop > 0.0 && gps.hdop <= cfg_.max_hdop);
      if (gps.hdop_ok) {
        gps.sigma_m = std::max(cfg_.gps_min_std_m, gps.hdop * cfg_.gps_hdop_scale_m);
        gps.var_x = gps.var_y = gps.sigma_m * gps.sigma_m;
      }
    } else if (fix_fresh && gps_fix_.data.cov_hdop_ok) {
      gps.hdop = gps_fix_.data.cov_hdop;
      gps.hdop_source = HdopSource::COVARIANCE;
      gps.hdop_ok = (gps.hdop > 0.0 && gps.hdop <= cfg_.max_hdop);
      if (gps.hdop_ok) {
        gps.var_x = std::max(min_var, gps_fix_.data.cov_e_m2);
        gps.var_y = std::max(min_var, gps_fix_.data.cov_n_m2);
        gps.sigma_m = std::sqrt(0.5 * (gps.var_x + gps.var_y));
      }
    }
    gps.valid = gps.fix_ok && gps.hdop_ok;
    return gps;
  }

  bool stepInternalEkf(
    int64_t now_ns, bool odom_fresh, bool imu_fresh, bool heading_fresh, WorldState & out) noexcept
  {
    const bool motion_fresh = (odom_fresh && out.odom.valid) ||
      (imu_fresh && out.imu.valid) || (heading_fresh && out.direct_heading.valid);
    updateZupt(now_ns, odom_fresh, out.odom, imu_fresh, out.imu);

    // COG motion gate: strictly require straight forward speed > cog_min_vx_mps and
    // low angular rate |wz| < cog_max_wz_rad_s; immediately clear anchor whenever stationary,
    // reversing, or turning so curved segments never generate false chord headings.
    const bool cog_motion_ok =
      cfg_.cog_enabled && !zupt_frozen_ && odom_fresh && out.odom.valid &&
      (out.odom.vx > cfg_.cog_min_vx_mps) &&
      (std::abs(out.odom.wz) < cfg_.cog_max_wz_rad_s) &&
      (!imu_fresh || !out.imu.valid ||
      std::abs(out.imu.yaw_rate_rad_s) < cfg_.cog_max_wz_rad_s);
    if (!cog_motion_ok) {
      cog_anchor_valid_ = false;
    }

    if (!odom_fresh || !out.odom.valid) {
      forBothEkfs([](Ekf2D & e) {e.zeroLinearVelocity();});
      if (!imu_fresh || !out.imu.valid) {forBothEkfs([](Ekf2D & e) {e.zeroAngularVelocity();});}
    } else if (ekf_active_ && has_ekf_stamp_ && now_ns > last_ekf_ns_) {
      const double dt = static_cast<double>(now_ns - last_ekf_ns_) * kSecPerNs;
      if (dt > 0.0 && dt <= cfg_.odom_timeout_sec) {
        const bool stationary = zupt_frozen_;
        forBothEkfs([dt, stationary](Ekf2D & e) {e.predict(dt, stationary);});
        last_ekf_ns_ = now_ns;
      }
    }

    if (out.gps.valid && gps_pending_) {
      gps_pending_ = false;
      processValidGps(out.gps, gps_fix_.last_ns, cog_motion_ok);
      out.gps_updated = out.gps.fused && !zupt_frozen_;
    } else if (!datum_ready_ && datum_collecting_ &&
      (now_ns - datum_collect_start_ns_) >= datum_avg_timeout_ns_)
    {
      finalizeDatumOnTimeout(out.gps, now_ns);
      out.gps_updated = out.gps.fused && !zupt_frozen_;
    } else if (out.gps.valid && datum_ready_) {
      populateGpsEnu(out.gps);
      const int64_t age = now_ns - last_gps_fused_ns_;
      out.gps.fused = has_gps_fused_ && last_gps_accepted_ && age >= 0 && age <= gps_timeout_ns_;
      out.gps.mahalanobis_d2 = last_gps_d2_;
      out.gps.cov_inflation_scale = last_gps_cov_scale_;
    }
    out.gps.datum_ready = datum_ready_;
    out.gps.datum_status = datum_status_;
    out.gps.datum_samples = datum_ready_ ? datum_used_samples_ : datum_strict_.count;
    out.gps.datum_target_samples = cfg_.datum_avg_samples;
    out.gps.zupt_frozen = zupt_frozen_;
    out.gps.mag_yaw_bias_deg = cleanZero(mag_yaw_bias_rad_ * kRad2Deg);

    const bool ekf_fresh = ekf_active_ && (motion_fresh || (out.gps.valid && out.gps.fused));
    if (ekf_fresh) {
      const double yaw = ekf_map_.yaw();
      const double cx = ekf_map_.cov(Ekf2D::X, Ekf2D::X), cy = ekf_map_.cov(Ekf2D::Y, Ekf2D::Y);
      out.ekf = {
        true, cleanZero(ekf_map_.x()), cleanZero(ekf_map_.y()), yaw, radToDeg360(yaw),
        cleanZero(ekf_map_.v()), 0.0, cleanZero(ekf_map_.w()), cleanZero(cx), cleanZero(cy),
        cleanZero(cx + cy), cleanZero(ekf_map_.cov(Ekf2D::YAW, Ekf2D::YAW)),
        cleanZero(ekf_map_.cov(Ekf2D::V, Ekf2D::V)), cleanZero(ekf_map_.cov(Ekf2D::W, Ekf2D::W))
      };
      out.odom_filtered_pose = ekf_odom_.pose();
      out.map_to_odom = composeMapToOdom(ekf_map_.pose(), ekf_odom_.pose());
      out.localization_mode = (out.gps.valid && out.gps.fused) ?
        LocalizationMode::GLOBAL_EKF : LocalizationMode::LOCAL_EKF;
    }
    return ekf_fresh;
  }

  void stepBypassEkf(int64_t now_ns, WorldState & out) noexcept
  {
    if (out.gps.valid && gps_pending_) {
      gps_pending_ = false;
      if (!datum_ready_) {
        accumulateAutoDatum(
          out.gps, gps_fix_.last_ns,
          out.odom.valid ? out.odom.x : 0.0, out.odom.valid ? out.odom.y : 0.0);
      }
      if (datum_ready_) {
        populateGpsEnu(out.gps);
        out.gps_updated = true;
      }
    } else if (!datum_ready_ && datum_collecting_ &&
      (now_ns - datum_collect_start_ns_) >= datum_avg_timeout_ns_)
    {
      if (lockDatumFromAccumulators(DatumStatus::LOCKED_FALLBACK) && out.gps.valid) {
        populateGpsEnu(out.gps);
        out.gps_updated = true;
      }
    } else if (out.gps.valid && datum_ready_) {
      populateGpsEnu(out.gps);
    }
    out.gps.datum_ready = datum_ready_;
    out.gps.datum_status = datum_status_;
    out.gps.datum_samples = datum_ready_ ? datum_used_samples_ : datum_strict_.count;
    out.gps.datum_target_samples = cfg_.datum_avg_samples;
  }

  bool stepExternalEkf(int64_t now_ns, WorldState & out) noexcept
  {
    const bool ekf_fresh = ekf_.applyIfFresh(now_ns, ekf_timeout_ns_, out.ekf);
    if (out.gps.valid && gps_pending_) {
      gps_pending_ = false;
      if (!datum_ready_) {
        accumulateAutoDatum(
          out.gps, gps_fix_.last_ns,
          out.ekf.valid ? out.ekf.x : 0.0, out.ekf.valid ? out.ekf.y : 0.0);
      }
      if (datum_ready_) {
        populateGpsEnu(out.gps);
        out.gps.fused = out.gps_updated = true;
      }
    } else if (!datum_ready_ && datum_collecting_ &&
      (now_ns - datum_collect_start_ns_) >= datum_avg_timeout_ns_)
    {
      if (lockDatumFromAccumulators(DatumStatus::LOCKED_FALLBACK) && out.gps.valid) {
        populateGpsEnu(out.gps);
        out.gps.fused = out.gps_updated = true;
      }
    } else if (out.gps.valid && datum_ready_) {
      populateGpsEnu(out.gps);
    }
    out.gps.datum_ready = datum_ready_;
    out.gps.datum_status = datum_status_;
    out.gps.datum_samples = datum_ready_ ? datum_used_samples_ : datum_strict_.count;
    out.gps.datum_target_samples = cfg_.datum_avg_samples;
    if (out.ekf.valid) {
      out.localization_mode =
        out.gps.valid ? LocalizationMode::GLOBAL_EKF : LocalizationMode::LOCAL_EKF;
    }
    return ekf_fresh;
  }

  bool advanceEkf(int64_t stamp_ns, int64_t max_lag_ns) noexcept
  {
    if (!has_ekf_stamp_) {has_ekf_stamp_ = true; last_ekf_ns_ = stamp_ns; return true;}
    const int64_t diff_ns = stamp_ns - last_ekf_ns_;
    if (diff_ns < -max_lag_ns) {return false;}
    if (diff_ns <= 0) {return true;}  // simultaneous or slight sensor latency
    const double dt = static_cast<double>(diff_ns) * kSecPerNs;
    if (dt > cfg_.ekf_cfg.max_dt_sec) {
      forBothEkfs([](Ekf2D & e) {e.zeroVelocity();});  // avoid runaway across gaps
    } else {
      const bool stationary = zupt_frozen_;
      forBothEkfs([dt, stationary](Ekf2D & e) {e.predict(dt, stationary);});
    }
    last_ekf_ns_ = stamp_ns;
    return true;
  }

  void updateZupt(
    int64_t now_ns, bool odom_fresh, const OdomState & odom,
    bool imu_fresh, const ImuState & imu) noexcept
  {
    if (!cfg_.zupt_enabled || !odom_fresh || !odom.valid) {
      zupt_frozen_ = false;
      zupt_pending_enter_ = false;
      zupt_pending_exit_ = false;
      return;
    }
    const double abs_vx = std::abs(odom.vx);
    const double abs_wz = (imu_fresh && imu.valid) ?
      std::max(std::abs(odom.wz), std::abs(imu.yaw_rate_rad_s)) : std::abs(odom.wz);

    if (!zupt_frozen_) {
      const bool below_enter =
        (abs_vx < cfg_.zupt_enter_vx_mps) && (abs_wz < cfg_.zupt_enter_wz_rad_s);
      if (below_enter) {
        if (!zupt_pending_enter_) {
          zupt_pending_enter_ = true;
          zupt_enter_since_ns_ = now_ns;
        }
        if ((now_ns - zupt_enter_since_ns_) >= zupt_enter_debounce_ns_) {
          zupt_frozen_ = true;
          zupt_pending_enter_ = false;
          zupt_pending_exit_ = false;
        }
      } else {
        zupt_pending_enter_ = false;
      }
      return;
    }

    const bool above_exit =
      (abs_vx > cfg_.zupt_exit_vx_mps) || (abs_wz > cfg_.zupt_exit_wz_rad_s);
    if (above_exit) {
      if (!zupt_pending_exit_) {
        zupt_pending_exit_ = true;
        zupt_exit_since_ns_ = now_ns;
      }
      if ((now_ns - zupt_exit_since_ns_) >= zupt_exit_debounce_ns_) {
        zupt_frozen_ = false;
        zupt_pending_exit_ = false;
        zupt_pending_enter_ = false;
      }
    } else {
      zupt_pending_exit_ = false;
    }
  }

  void fuseYawWithGate(double yaw_rad, double r_yaw, bool gz_fused) noexcept
  {
    // First IMU yaw aligns both frames once so map->odom starts at identity.
    if (!imu_yaw_initialized_) {
      forBothEkfs([&](Ekf2D & e) {e.setYaw(yaw_rad, r_yaw);});
      imu_yaw_initialized_ = true;
      imu_yaw_rejects_ = 0;
      return;
    }

    // Prevent IMU double-counting in ekf_odom: ekf_odom integrates gyro_z + encoder wz only
    // (preserving REP-105 continuity), while ekf_map fuses decorrelated absolute yaw.
    const double r_map = gz_fused ? (r_yaw * cfg_.imu_yaw_decorr_scale) : r_yaw;
    const auto applyYaw = [&](double r_eff) {
        ekf_map_.updateScalar(Ekf2D::YAW, yaw_rad, r_eff, true);
        if (cfg_.odom_fuse_abs_yaw) {
          ekf_odom_.updateScalar(Ekf2D::YAW, yaw_rad, r_eff, true);
        }
      };

    if (std::abs(wrapPi(yaw_rad - ekf_map_.yaw())) <= cfg_.imu_yaw_gate_rad) {
      applyYaw(r_map);
      imu_yaw_rejects_ = 0;
      return;
    }
    // Reject transient magnetic spikes; smoothly adopt sustained shifts (North lock).
    const bool clustered = imu_yaw_rejects_ > 0 &&
      std::abs(wrapPi(yaw_rad - last_rej_yaw_rad_)) < kImuClusterTolRad;
    imu_yaw_rejects_ = clustered ? (imu_yaw_rejects_ + 1) : 1;
    last_rej_yaw_rad_ = yaw_rad;
    if (imu_yaw_rejects_ >= cfg_.imu_resync_rejects) {
      applyYaw(r_map);
    }
  }

  void anchorDatum(
    double lat_deg, double lon_deg, double alt_m,
    double cur_x_m, double cur_y_m, DatumStatus status, int used_samples) noexcept
  {
    datum_ready_ = true;
    datum_collecting_ = false;
    datum_status_ = status;
    datum_used_samples_ = used_samples;
    datum_lat_deg_ = lat_deg;
    datum_lon_deg_ = lon_deg;
    datum_alt_m_ = alt_m;
    origin_x_m_ = cur_x_m;
    origin_y_m_ = cur_y_m;
  }

  bool passesDatumQuality(const GpsState & gps) const noexcept
  {
    if (!gps.valid || gps.hdop <= 0.0 || gps.hdop > cfg_.datum_max_hdop) {
      return false;
    }
    if (gps.satellites >= 0) {
      return gps.satellites >= cfg_.datum_min_satellites;
    }
    return !cfg_.datum_require_satellites;
  }

  bool lockDatumFromAccumulators(DatumStatus status) noexcept
  {
    const DatumAccumulator * src =
      (datum_strict_.count > 0) ? &datum_strict_ :
      ((datum_fallback_.count > 0) ? &datum_fallback_ : nullptr);
    if (src == nullptr) {return false;}
    double lat = 0.0, lon = 0.0, alt = 0.0, ex = 0.0, ey = 0.0;
    src->mean(lat, lon, alt, ex, ey);
    anchorDatum(lat, lon, alt, ex, ey, status, src->count);
    return true;
  }

  bool accumulateAutoDatum(
    const GpsState & gps, int64_t stamp_ns, double cur_x_m, double cur_y_m) noexcept
  {
    if (!datum_collecting_) {
      datum_collecting_ = true;
      datum_collect_start_ns_ = stamp_ns;
      datum_status_ = DatumStatus::COLLECTING;
    }
    datum_fallback_.add(gps.lat, gps.lon, gps.alt, cur_x_m, cur_y_m);
    if (passesDatumQuality(gps)) {
      datum_strict_.add(gps.lat, gps.lon, gps.alt, cur_x_m, cur_y_m);
    }
    if (datum_strict_.count >= cfg_.datum_avg_samples) {
      return lockDatumFromAccumulators(DatumStatus::LOCKED);
    }
    if ((stamp_ns - datum_collect_start_ns_) >= datum_avg_timeout_ns_) {
      return lockDatumFromAccumulators(DatumStatus::LOCKED_FALLBACK);
    }
    return false;
  }

  void finalizeDatumOnTimeout(GpsState & gps, int64_t now_ns) noexcept
  {
    if (!lockDatumFromAccumulators(DatumStatus::LOCKED_FALLBACK)) {return;}
    gps_initialized_ = true;
    if (gps.valid) {
      populateGpsEnu(gps);
      if (ekf_map_.updatePosition2D(gps.x, gps.y, gps.var_x, gps.var_y)) {
        markGpsFused(gps, now_ns);
      }
    }
  }

  void populateGpsEnu(GpsState & gps) const noexcept
  {
    double e_m = 0.0, n_m = 0.0;
    latLonToEnu(gps.lat, gps.lon, datum_lat_deg_, datum_lon_deg_, e_m, n_m);
    gps.x = cleanZero(origin_x_m_ + e_m);
    gps.y = cleanZero(origin_y_m_ + n_m);
  }

  void markGpsFused(GpsState & gps, int64_t stamp_ns) noexcept
  {
    gps.fused = has_gps_fused_ = last_gps_accepted_ = ekf_active_ = true;
    gps_rejects_ = 0;
    last_gps_fused_ns_ = stamp_ns;
  }

  void updateCogHeading(GpsState & gps, bool cog_motion_ok) noexcept
  {
    const bool fix_quality_ok =
      gps.valid && gps.fused && gps.hdop > 0.0 && gps.hdop <= cfg_.cog_max_hdop &&
      (gps.satellites < 0 || gps.satellites >= cfg_.cog_min_satellites);
    if (!cog_motion_ok || !fix_quality_ok) {
      cog_anchor_valid_ = false;
      return;
    }
    if (!cog_anchor_valid_) {
      cog_anchor_valid_ = true;
      cog_anchor_x_m_ = gps.x;
      cog_anchor_y_m_ = gps.y;
      return;
    }
    const double dx = gps.x - cog_anchor_x_m_;
    const double dy = gps.y - cog_anchor_y_m_;
    const double disp_m = std::hypot(dx, dy);
    if (!std::isfinite(disp_m) || disp_m < cfg_.cog_min_disp_m) {
      return;
    }

    // True ENU Course-Over-Ground (0 = East, +pi/2 = North), immune to magnetic distortion.
    const double cog_yaw = wrapPi(std::atan2(dy, dx));
    const double innov = wrapPi(cog_yaw - ekf_map_.yaw());
    cog_anchor_x_m_ = gps.x;
    cog_anchor_y_m_ = gps.y;
    if (std::abs(innov) > cfg_.cog_max_innov_rad) {
      return;
    }

    // Fuse COG directly into global EKF yaw and update the persistent BNO08x magnetometer
    // bias estimate (bias = raw_mag_yaw - true_cog_yaw) via low-pass filter.
    ekf_map_.updateScalar(Ekf2D::YAW, cog_yaw, cfg_.cog_yaw_var_rad2, true);
    if (has_last_raw_imu_yaw_) {
      const double measured_bias = wrapPi(last_raw_imu_yaw_rad_ - cog_yaw);
      const double delta_bias = wrapPi(measured_bias - mag_yaw_bias_rad_);
      mag_yaw_bias_rad_ = std::clamp(
        wrapPi(mag_yaw_bias_rad_ + cfg_.cog_bias_alpha * delta_bias),
        -cfg_.cog_max_bias_rad, cfg_.cog_max_bias_rad);
    }
    gps.cog_fused = true;
    gps.cog_yaw_deg = radToDeg360(cog_yaw);
  }

  void processValidGps(GpsState & gps, int64_t stamp_ns, bool cog_motion_ok) noexcept
  {
    const bool prev_accepted = last_gps_accepted_;
    last_gps_accepted_ = false;
    if (!advanceEkf(stamp_ns, gps_timeout_ns_)) {return;}

    if (!datum_ready_) {
      // Multi-fix auto-datum averaging: collect N quality-filtered fixes before locking ENU origin.
      if (!accumulateAutoDatum(gps, stamp_ns, ekf_map_.x(), ekf_map_.y())) {
        return;
      }
      gps_initialized_ = true;
      populateGpsEnu(gps);
      if (ekf_map_.updatePosition2D(gps.x, gps.y, gps.var_x, gps.var_y)) {
        markGpsFused(gps, stamp_ns);
      }
      return;
    }

    populateGpsEnu(gps);
    if (!gps_initialized_) {
      // Fixed-datum mode: snap map pose on first fix while odom stays smooth.
      gps_initialized_ = true;
      ekf_map_.setPosition(gps.x, gps.y, gps.var_x, gps.var_y);
      markGpsFused(gps, stamp_ns);
      return;
    }
    if (zupt_frozen_) {
      // Freeze GPS position fusion while stationary to prevent non-RTK spider-webbing drift.
      // Hold existing global lock health alive while valid fixes arrive, without touching map->odom.
      gps.zupt_frozen = true;
      gps_rejects_ = 0;
      cog_anchor_valid_ = false;
      if (has_gps_fused_ && prev_accepted) {
        last_gps_accepted_ = true;
        last_gps_fused_ns_ = stamp_ns;
        gps.fused = true;
      }
      return;
    }

    // Evaluate nominal 2-DOF innovation Mahalanobis d^2 for hard gating + adaptive inflation.
    double d2 = 0.0;
    const bool d2_ok = ekf_map_.positionMahalanobisSq(gps.x, gps.y, gps.var_x, gps.var_y, d2);
    if (d2_ok && d2 <= cfg_.gps_mahalanobis_gate) {
      double scale = cfg_.gps_adaptive_scale_min;
      if (cfg_.gps_adaptive_cov_enabled && d2 > cfg_.gps_adaptive_d2_ref) {
        scale = 1.0 + cfg_.gps_adaptive_gain * ((d2 / cfg_.gps_adaptive_d2_ref) - 1.0);
      }
      scale = std::clamp(scale, cfg_.gps_adaptive_scale_min, cfg_.gps_adaptive_scale_max);
      const double eff_vx = gps.var_x * scale;
      const double eff_vy = gps.var_y * scale;
      gps.mahalanobis_d2 = cleanZero(d2);
      gps.cov_inflation_scale = scale;
      gps.var_x = eff_vx;
      gps.var_y = eff_vy;
      gps.sigma_m = std::sqrt(0.5 * (eff_vx + eff_vy));
      last_gps_d2_ = gps.mahalanobis_d2;
      last_gps_cov_scale_ = scale;

      if (ekf_map_.updatePosition2D(gps.x, gps.y, eff_vx, eff_vy, 0.0)) {
        markGpsFused(gps, stamp_ns);
        updateCogHeading(gps, cog_motion_ok);
        return;
      }
    }

    cog_anchor_valid_ = false;

    // Track consistent gated fixes for blackout recovery while blocking random multipath spikes.
    const double dx = gps.x - last_rej_gps_x_m_, dy = gps.y - last_rej_gps_y_m_;
    const double tol = std::max(kMinGpsClusterTolM, kGpsClusterSigmaMult * gps.sigma_m);
    const bool clustered = gps_rejects_ > 0 && (dx * dx + dy * dy) <= (tol * tol);
    gps_rejects_ = clustered ? (gps_rejects_ + 1) : 1;
    last_rej_gps_x_m_ = gps.x;
    last_rej_gps_y_m_ = gps.y;
    if (gps_rejects_ >= cfg_.gps_resync_rejects) {
      ekf_map_.setPosition(gps.x, gps.y, gps.var_x, gps.var_y);
      markGpsFused(gps, stamp_ns);
    }
  }

  IntegratorConfig cfg_;
  int64_t gps_timeout_ns_, imu_timeout_ns_, ekf_timeout_ns_, odom_timeout_ns_;
  int64_t datum_avg_timeout_ns_;
  int64_t zupt_enter_debounce_ns_, zupt_exit_debounce_ns_;
  TimedSample<GpsFixSample> gps_fix_;
  TimedSample<double> gps_hdop_{false, false, 0, -1.0};
  TimedSample<int> gps_sats_{false, false, 0, -1};
  TimedSample<ImuState> imu_;
  TimedSample<HeadingState> heading_;
  TimedSample<EkfState> ekf_;
  TimedSample<OdomState> odom_;

  Ekf2D ekf_odom_, ekf_map_;
  bool ekf_active_ = false, has_ekf_stamp_ = false, imu_yaw_initialized_ = false;
  int64_t last_ekf_ns_ = 0;
  int imu_yaw_rejects_ = 0;
  double last_rej_yaw_rad_ = 0.0;

  bool datum_ready_ = false, datum_collecting_ = false, gps_initialized_ = false,
    gps_pending_ = false;
  bool has_gps_fused_ = false, last_gps_accepted_ = false;
  DatumStatus datum_status_ = DatumStatus::UNINITIALIZED;
  int datum_used_samples_ = 0;
  int64_t datum_collect_start_ns_ = 0;
  DatumAccumulator datum_strict_{}, datum_fallback_{};
  double datum_lat_deg_ = 0.0, datum_lon_deg_ = 0.0, datum_alt_m_ = 0.0;
  double origin_x_m_ = 0.0, origin_y_m_ = 0.0;
  int64_t last_gps_fused_ns_ = 0;
  int gps_rejects_ = 0;
  double last_rej_gps_x_m_ = 0.0, last_rej_gps_y_m_ = 0.0;
  bool zupt_frozen_ = false, zupt_pending_enter_ = false, zupt_pending_exit_ = false;
  int64_t zupt_enter_since_ns_ = 0, zupt_exit_since_ns_ = 0;
  double last_gps_d2_ = 0.0, last_gps_cov_scale_ = 1.0;
  bool has_last_raw_imu_yaw_ = false, cog_anchor_valid_ = false;
  double last_raw_imu_yaw_rad_ = 0.0, mag_yaw_bias_rad_ = 0.0;
  double cog_anchor_x_m_ = 0.0, cog_anchor_y_m_ = 0.0;
};

}  // namespace patrol_bridge
