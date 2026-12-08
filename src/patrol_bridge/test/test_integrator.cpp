// Copyright 2026 Patrol Robot Workspace
// Unit tests for Ekf2D and PatrolIntegrator (GPS-ready plug-and-play, IMU + Encoder + Dual EKF).

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "patrol_bridge/integrator.hpp"

namespace
{

using patrol_bridge::DatumStatus;
using patrol_bridge::Ekf2D;
using patrol_bridge::HeadingSource;
using patrol_bridge::HdopSource;
using patrol_bridge::IntegratorConfig;
using patrol_bridge::LocalizationMode;
using patrol_bridge::PatrolIntegrator;
using patrol_bridge::SystemHealth;
using patrol_bridge::kPi;
using patrol_bridge::latLonToEnu;
using patrol_bridge::normalizeRad;

constexpr int64_t kSec = 1000000000LL, kMs = 1000000LL;
constexpr double kRefLat = -6.2000000, kRefLon = 106.8000000;
constexpr double kDegPerMNorth = 1.0 / 110585.0;  // ~110.585 km/deg lat near -6.2 deg

bool feedImu(PatrolIntegrator & i, double yaw, double gz, int64_t t, double cov_yaw = 0.02)
{
  return i.onImu(
    0.0, 0.0, std::sin(yaw * 0.5), std::cos(yaw * 0.5), gz, 0.0, 0.0, t, cov_yaw, 0.0025);
}

bool feedOdom(PatrolIntegrator & i, double vx, double wz, int64_t t)
{
  return i.onOdom(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, vx, wz, t, 0.02, 0.25);
}

void feedGps(
  PatrolIntegrator & i, double lat, double lon, double hdop, int64_t t,
  double alt = 0.0, int sats = -1)
{
  i.onGpsFix(lat, lon, 0, 0, 0, 0, 0.0, 0.0, t, alt);
  i.onGpsHdop(hdop, t);
  if (sats >= 0) {i.onGpsSatellites(sats, t);}
}

void runMotion(PatrolIntegrator & integ, double yaw, double vx, int64_t & t, int steps)
{
  for (int k = 0; k < steps; ++k) {
    t += 50 * kMs;
    feedImu(integ, yaw, 0.0, t);
    feedOdom(integ, vx, 0.0, t);
    integ.step(t);
  }
}

TEST(IntegratorTest, NoDataWithoutSensors)
{
  PatrolIntegrator integ;
  const auto ws = integ.step(1 * kSec);
  EXPECT_EQ(ws.system_status, SystemHealth::NO_DATA);
  EXPECT_EQ(ws.localization_mode, LocalizationMode::NONE);
  EXPECT_EQ(ws.heading_source, HeadingSource::NONE);
  EXPECT_FALSE(ws.ekf.valid || ws.gps.valid || ws.imu.valid || ws.odom.valid);
}

TEST(IntegratorTest, LocalEkfWithoutGpsRunsSmoothly)
{
  PatrolIntegrator integ;
  const double north = kPi * 0.5;
  int64_t t = 1 * kSec;
  for (int i = 0; i <= 200; ++i) {
    t = 1 * kSec + i * 50 * kMs;
    EXPECT_TRUE(feedImu(integ, north, 0.0, t));
    EXPECT_TRUE(feedOdom(integ, 0.5, 0.0, t));
    const auto ws = integ.step(t);
    EXPECT_TRUE(ws.ekf.valid && !ws.gps.valid);
    EXPECT_EQ(ws.localization_mode, LocalizationMode::LOCAL_EKF);
    EXPECT_EQ(ws.system_status, SystemHealth::DEGRADED);
    EXPECT_EQ(ws.heading_source, HeadingSource::EKF);
    EXPECT_NEAR(ws.map_to_odom.x, 0.0, 1e-9);
    EXPECT_NEAR(ws.map_to_odom.y, 0.0, 1e-9);
    EXPECT_NEAR(ws.map_to_odom.yaw, 0.0, 1e-9);
  }
  const auto ws = integ.step(t);
  EXPECT_NEAR(ws.ekf.x, 0.0, 0.05);
  EXPECT_NEAR(ws.ekf.y, 5.0, 0.15);
  EXPECT_NEAR(ws.ekf.heading_rad, north, 0.02);
  EXPECT_GT(ws.ekf.cov_xy, 0.0);
}

TEST(IntegratorTest, GpsStrictGatingRejectsBadData)
{
  PatrolIntegrator integ;
  const int64_t t = 5 * kSec;
  EXPECT_FALSE(integ.onGpsFix(0.0, 0.0, 0, 0, 0, 0, 0.0, 0.0, t));  // Null Island
  EXPECT_FALSE(
    integ.onGpsFix(std::numeric_limits<double>::quiet_NaN(), kRefLon, 0, 0, 0, 0, 0, 0, t));
  EXPECT_FALSE(integ.onGpsFix(95.0, kRefLon, 0, 0, 0, 0, 0, 0, t));
  EXPECT_FALSE(integ.onGpsFix(kRefLat, kRefLon, -1, 0, 0, 0, 0, 0, t));
  EXPECT_FALSE(integ.onGpsHdop(0.0, t));
  EXPECT_FALSE(integ.onGpsHdop(-1.2, t));
  EXPECT_FALSE(integ.onGpsHdop(std::numeric_limits<double>::infinity(), t));

  feedGps(integ, kRefLat, kRefLon, 8.5, t);  // > max_hdop (5.0)
  const auto ws = integ.step(t);
  EXPECT_TRUE(ws.gps.fix_ok);
  EXPECT_FALSE(ws.gps.hdop_ok || ws.gps.valid || ws.gps.datum_ready || ws.gps_updated);
}

TEST(IntegratorTest, GpsFirstFixZeroJumpAndSingleConsumption)
{
  IntegratorConfig cfg;
  cfg.datum_avg_samples = 1;  // Isolate single-fix zero-jump behavior
  PatrolIntegrator integ(cfg);
  int64_t t = 1 * kSec;
  runMotion(integ, kPi * 0.5, 0.5, t, 200);  // 5 m North before GPS
  const auto before_gps = integ.step(t);
  ASSERT_NEAR(before_gps.ekf.y, 5.0, 0.15);

  // HDOP arrives after NavSatFix -> waits, then locks datum without pose jump.
  t += 50 * kMs;
  EXPECT_TRUE(integ.onGpsFix(kRefLat, kRefLon, 0, 0, 0, 0, 0.0, 0.0, t));
  EXPECT_FALSE(integ.step(t + 10 * kMs).gps.valid);

  EXPECT_TRUE(integ.onGpsHdop(1.2, t + 20 * kMs));
  const auto locked = integ.step(t + 20 * kMs);
  EXPECT_TRUE(locked.gps.valid && locked.gps.fused && locked.gps.datum_ready && locked.gps_updated);
  EXPECT_EQ(locked.localization_mode, LocalizationMode::GLOBAL_EKF);
  EXPECT_EQ(locked.system_status, SystemHealth::OK);
  EXPECT_NEAR(locked.ekf.x, before_gps.ekf.x, 1e-3);
  EXPECT_NEAR(locked.ekf.y, before_gps.ekf.y, 0.05);

  // Subsequent tick with no new fix must not double-consume GPS.
  const auto next = integ.step(t + 70 * kMs);
  EXPECT_FALSE(next.gps_updated);
  EXPECT_TRUE(next.gps.fused);
}

TEST(IntegratorTest, GpsFusionCorrectsDriftAndTfComposesExactly)
{
  IntegratorConfig cfg;
  cfg.datum_avg_samples = 1;  // Immediate datum lock for drift-correction test
  PatrolIntegrator integ(cfg);
  const double north = kPi * 0.5;
  int64_t t = 1 * kSec;
  feedImu(integ, north, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  feedGps(integ, kRefLat, kRefLon, 1.0, t);
  integ.step(t);

  // True motion 1.0 m/s North (y = 10 m) while encoder under-reads 0.8 m/s (y_odom = 8 m).
  for (int i = 1; i <= 200; ++i) {
    t = 1 * kSec + i * 50 * kMs;
    feedImu(integ, north, 0.0, t);
    feedOdom(integ, 0.8, 0.0, t);
    if (i % 10 == 0) {feedGps(integ, kRefLat + (i * 0.05) * kDegPerMNorth, kRefLon, 1.0, t);}
    integ.step(t);
  }
  const auto ws = integ.step(t);
  EXPECT_EQ(ws.localization_mode, LocalizationMode::GLOBAL_EKF);
  EXPECT_NEAR(ws.odom_filtered_pose.y, 8.0, 0.25);
  EXPECT_GT(ws.ekf.y, ws.odom_filtered_pose.y + 0.5);
  EXPECT_LT(std::abs(ws.ekf.y - 10.0), 1.0);

  const double c = std::cos(ws.map_to_odom.yaw), s = std::sin(ws.map_to_odom.yaw);
  EXPECT_NEAR(
    ws.map_to_odom.x + ws.odom_filtered_pose.x * c - ws.odom_filtered_pose.y * s, ws.ekf.x, 1e-9);
  EXPECT_NEAR(
    ws.map_to_odom.y + ws.odom_filtered_pose.x * s + ws.odom_filtered_pose.y * c, ws.ekf.y, 1e-9);
  EXPECT_NEAR(
    normalizeRad(ws.map_to_odom.yaw + ws.odom_filtered_pose.yaw), ws.ekf.heading_rad, 1e-9);
}

TEST(IntegratorTest, GpsMultipathSpikeRejectedAndDropoutFallsBack)
{
  IntegratorConfig cfg;
  cfg.datum_avg_samples = 1;
  PatrolIntegrator integ(cfg);
  int64_t t = 1 * kSec;
  feedImu(integ, 0.0, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  feedGps(integ, kRefLat, kRefLon, 1.0, t);
  ASSERT_TRUE(integ.step(t).gps.fused);

  // Single 60 m multipath spike -> rejected and stays unfused on next tick.
  t += 500 * kMs;
  feedImu(integ, 0.0, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  feedGps(integ, kRefLat + 60.0 * kDegPerMNorth, kRefLon, 1.0, t);
  auto ws = integ.step(t);
  EXPECT_FALSE(ws.gps.fused);
  EXPECT_NEAR(ws.ekf.y, 0.0, 0.1);
  EXPECT_FALSE(integ.step(t + 50 * kMs).gps.fused);

  // GPS blackout (> 2 s) -> graceful fallback to LOCAL_EKF.
  runMotion(integ, 0.0, 0.0, t, 50);
  ws = integ.step(t);
  EXPECT_TRUE(ws.ekf.valid && !ws.gps.valid);
  EXPECT_EQ(ws.localization_mode, LocalizationMode::LOCAL_EKF);
  EXPECT_EQ(ws.system_status, SystemHealth::DEGRADED);
}

TEST(IntegratorTest, ImuMagneticSpikeRejectedAndPersistentShiftResyncs)
{
  PatrolIntegrator integ;
  int64_t t = 1 * kSec;
  runMotion(integ, 0.0, 0.0, t, 10);
  runMotion(integ, kPi * 0.5, 0.0, t, 5);   // brief 0.25 s magnetic spike -> rejected
  EXPECT_NEAR(integ.step(t).ekf.heading_rad, 0.0, 0.05);
  runMotion(integ, kPi * 0.5, 0.0, t, 60);  // sustained 3 s North lock -> smooth convergence
  EXPECT_NEAR(integ.step(t).ekf.heading_rad, kPi * 0.5, 0.1);
}

TEST(IntegratorTest, SensorTimeoutStopsVelocityRunaway)
{
  PatrolIntegrator integ;
  int64_t t = 1 * kSec;
  runMotion(integ, 0.0, 0.5, t, 20);
  const double x_before = integ.step(t).ekf.x;

  for (int i = 0; i < 100; ++i) {
    t += 50 * kMs;
    integ.step(t);
  }
  const auto lost = integ.step(t);
  EXPECT_EQ(lost.system_status, SystemHealth::NO_DATA);
  EXPECT_FALSE(lost.ekf.valid);

  runMotion(integ, 0.0, 0.0, t, 1);
  EXPECT_NEAR(integ.step(t).ekf.x, x_before, 0.35);
}

TEST(IntegratorTest, CovarianceFallbackAndFixedDatumEnuAccuracy)
{
  IntegratorConfig cfg;
  cfg.has_fixed_datum = true;
  cfg.datum_lat_deg = kRefLat;
  cfg.datum_lon_deg = kRefLon;
  ASSERT_TRUE(cfg.isValid());
  PatrolIntegrator integ(cfg);

  const int64_t t = 2 * kSec;
  // cov = 9.0 m^2 -> sigma = 3.0 m -> est_hdop = 2.0 <= 5.0; 10 m North of fixed datum.
  EXPECT_TRUE(integ.onGpsFix(kRefLat + 10.0 * kDegPerMNorth, kRefLon, 0, 0, 2, 0, 9.0, 9.0, t));
  const auto ws = integ.step(t);
  EXPECT_EQ(ws.gps.hdop_source, HdopSource::COVARIANCE);
  EXPECT_NEAR(ws.gps.hdop, 2.0, 1e-6);
  EXPECT_NEAR(ws.gps.sigma_m, 3.0, 1e-6);
  EXPECT_TRUE(ws.gps.valid && ws.gps.fused);
  EXPECT_NEAR(ws.ekf.y, 10.0, 0.05);
  EXPECT_NEAR(ws.odom_filtered_pose.y, 0.0, 1e-6);

  double east_m = 0.0, north_m = 0.0;
  latLonToEnu(0.001, 0.001, 0.0, 0.0, east_m, north_m);
  EXPECT_NEAR(east_m, 111.3195, 0.05);
  EXPECT_NEAR(north_m, 110.5743, 0.05);
}

TEST(IntegratorTest, GpsConsistentResyncVsRandomMultipath)
{
  IntegratorConfig cfg;
  cfg.datum_avg_samples = 1;
  cfg.zupt_enabled = false;  // Isolate blackout-resync logic at zero velocity
  PatrolIntegrator integ(cfg);
  int64_t t = 1 * kSec;
  feedImu(integ, 0.0, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  feedGps(integ, kRefLat, kRefLon, 1.0, t);
  ASSERT_TRUE(integ.step(t).gps.fused);

  for (double dy : {50.0, -70.0, 80.0, -60.0, 90.0, -55.0}) {
    t += 500 * kMs;
    feedImu(integ, 0.0, 0.0, t);
    feedOdom(integ, 0.0, 0.0, t);
    feedGps(integ, kRefLat + dy * kDegPerMNorth, kRefLon, 1.0, t);
    EXPECT_FALSE(integ.step(t).gps.fused);
    EXPECT_NEAR(integ.step(t).ekf.y, 0.0, 0.1);
  }

  bool resynced = false;
  for (int i = 0; i < 5; ++i) {
    t += 500 * kMs;
    feedImu(integ, 0.0, 0.0, t);
    feedOdom(integ, 0.0, 0.0, t);
    feedGps(integ, kRefLat + 40.0 * kDegPerMNorth, kRefLon, 1.0, t);
    if (integ.step(t).gps.fused) {resynced = true;}
  }
  EXPECT_TRUE(resynced);
  EXPECT_NEAR(integ.step(t).ekf.y, 40.0, 0.5);
  EXPECT_NEAR(integ.step(t).odom_filtered_pose.y, 0.0, 0.1);
}

TEST(IntegratorTest, Rep145DisabledAxisAndStaleTimestampIgnored)
{
  PatrolIntegrator integ;
  const int64_t t0 = 5 * kSec, t1 = t0 + 50 * kMs;
  EXPECT_TRUE(feedImu(integ, 0.0, 0.0, t0, 0.02));
  EXPECT_TRUE(feedOdom(integ, 0.0, 0.0, t0));
  ASSERT_NEAR(integ.step(t0).ekf.heading_rad, 0.0, 1e-6);

  EXPECT_TRUE(feedImu(integ, kPi * 0.5, 0.0, t1, -1.0));  // REP-145 cov < 0 disables yaw
  EXPECT_NEAR(integ.step(t1).ekf.heading_rad, 0.0, 1e-4);

  EXPECT_TRUE(feedOdom(integ, 5.0, 0.0, t1 - 2 * kSec));  // stale out-of-order odom ignored
  EXPECT_NEAR(integ.step(t1).ekf.vx, 0.0, 1e-3);
}

TEST(IntegratorTest, CurvedTrajectoryLongRunCovarianceHealthy)
{
  Ekf2D ekf;
  for (int i = 0; i < 2000; ++i) {
    ekf.predict(0.05);
    EXPECT_TRUE(ekf.updateScalar(Ekf2D::V, 0.5, 0.02));
    EXPECT_TRUE(ekf.updateScalar(Ekf2D::W, 0.2, 0.0025));
    EXPECT_TRUE(ekf.updateScalar(Ekf2D::YAW, normalizeRad(0.2 * (i + 1) * 0.05), 0.02, true));
    for (size_t r = 0; r < Ekf2D::kN; ++r) {
      EXPECT_GT(ekf.cov(r, r), 0.0);
      EXPECT_TRUE(std::isfinite(ekf.cov(r, r)));
      for (size_t c = 0; c < Ekf2D::kN; ++c) {
        EXPECT_NEAR(ekf.cov(r, c), ekf.cov(c, r), 1e-12);
      }
    }
  }
  EXPECT_TRUE(std::isfinite(ekf.x()) && std::isfinite(ekf.y()) && std::isfinite(ekf.yaw()));
}

TEST(IntegratorTest, ZuptFreezesGpsAndZeroesStationaryProcessNoiseWithoutJump)
{
  IntegratorConfig cfg;
  cfg.datum_avg_samples = 1;  // Immediate lock before testing ZUPT transitions
  PatrolIntegrator integ(cfg);
  const double north = kPi * 0.5;
  int64_t t = 1 * kSec;

  // Move North so robot starts active and acquires global GPS lock.
  runMotion(integ, north, 0.5, t, 40);
  feedGps(integ, kRefLat, kRefLon, 1.0, t);
  auto ws = integ.step(t);
  ASSERT_TRUE(ws.gps.fused && !ws.gps.zupt_frozen);

  // Stop for 0.5 s (< 0.8 s enter debounce): must NOT freeze yet.
  runMotion(integ, north, 0.0, t, 10);
  ws = integ.step(t);
  EXPECT_FALSE(ws.gps.zupt_frozen);

  // Continue stationary past enter debounce (total > 0.8 s): freezes without map->odom jump.
  const auto pre_freeze = ws;
  runMotion(integ, north, 0.0, t, 10);
  ws = integ.step(t);
  EXPECT_TRUE(ws.gps.zupt_frozen);
  EXPECT_NEAR(ws.map_to_odom.x, pre_freeze.map_to_odom.x, 1e-6);
  EXPECT_NEAR(ws.map_to_odom.y, pre_freeze.map_to_odom.y, 1e-6);

  // Inject 3 m non-RTK stationary wander for 5 s: map->odom & cov_xy stay locked!
  const double frozen_x = ws.ekf.x, frozen_y = ws.ekf.y, frozen_cov = ws.ekf.cov_xy;
  const auto frozen_tf = ws.map_to_odom;
  for (int i = 1; i <= 100; ++i) {
    t += 50 * kMs;
    feedImu(integ, north, 0.0, t);
    feedOdom(integ, 0.01, 0.0, t);  // below enter threshold 0.03
    if (i % 10 == 0) {
      const double wander_m = (i % 20 == 0) ? 3.0 : -3.0;
      feedGps(integ, kRefLat + wander_m * kDegPerMNorth, kRefLon, 1.0, t);
    }
    ws = integ.step(t);
    EXPECT_TRUE(ws.gps.zupt_frozen);
    EXPECT_EQ(ws.localization_mode, LocalizationMode::GLOBAL_EKF);
  }
  EXPECT_NEAR(ws.ekf.x, frozen_x, 1e-4);
  EXPECT_NEAR(ws.ekf.y, frozen_y, 1e-4);
  EXPECT_LE(ws.ekf.cov_xy, frozen_cov + 1e-9);
  EXPECT_NEAR(ws.map_to_odom.x, frozen_tf.x, 1e-9);
  EXPECT_NEAR(ws.map_to_odom.y, frozen_tf.y, 1e-9);

  // Hysteresis deadband (0.045 m/s between 0.03 and 0.06) must NOT flicker or unfreeze.
  runMotion(integ, north, 0.045, t, 15);
  EXPECT_TRUE(integ.step(t).gps.zupt_frozen);

  // Brief 1-tick spike (0.15 m/s for 50 ms < 0.2 s exit debounce) must NOT unfreeze.
  t += 50 * kMs;
  feedImu(integ, north, 0.0, t);
  feedOdom(integ, 0.15, 0.0, t);
  EXPECT_TRUE(integ.step(t).gps.zupt_frozen);
  t += 50 * kMs;
  feedImu(integ, north, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  EXPECT_TRUE(integ.step(t).gps.zupt_frozen);

  // Sustained motion (0.5 m/s > 0.06 m/s for > 0.2 s) unfreezes smoothly without jump.
  runMotion(integ, north, 0.5, t, 6);
  ws = integ.step(t);
  EXPECT_FALSE(ws.gps.zupt_frozen);
  EXPECT_NEAR(ws.map_to_odom.x, frozen_tf.x, 0.05);
  EXPECT_NEAR(ws.map_to_odom.y, frozen_tf.y, 0.05);
}

TEST(IntegratorTest, MultiFixDatumAveragesLatLonAltAndRejectsLowQualityFixes)
{
  IntegratorConfig cfg;
  cfg.datum_avg_samples = 5;
  cfg.datum_max_hdop = 2.5;
  cfg.datum_min_satellites = 6;
  PatrolIntegrator integ(cfg);
  int64_t t = 1 * kSec;

  // Low satellite count (< 6) and high HDOP (> 2.5) must NOT increment strict sample count.
  feedImu(integ, 0.0, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  feedGps(integ, kRefLat + 0.01, kRefLon + 0.01, 1.2, t, 500.0, 4);
  auto ws = integ.step(t);
  EXPECT_FALSE(ws.gps.datum_ready);
  EXPECT_EQ(ws.gps.datum_status, DatumStatus::COLLECTING);
  EXPECT_EQ(ws.gps.datum_samples, 0);

  t += 500 * kMs;
  feedGps(integ, kRefLat + 0.01, kRefLon + 0.01, 3.5, t, 500.0, 9);
  ws = integ.step(t);
  EXPECT_FALSE(ws.gps.datum_ready);
  EXPECT_EQ(ws.gps.datum_samples, 0);

  // Feed 5 qualifying fixes symmetrically around (kRefLat, kRefLon, alt=20.0 m).
  const double d_lat[] = {-2e-5, -1e-5, 0.0, 1e-5, 2e-5};
  const double d_lon[] = {2e-5, 1e-5, 0.0, -1e-5, -2e-5};
  const double alts[] = {18.0, 19.0, 20.0, 21.0, 22.0};
  for (int i = 0; i < 5; ++i) {
    t += 500 * kMs;
    feedImu(integ, 0.0, 0.0, t);
    feedOdom(integ, 0.0, 0.0, t);
    feedGps(integ, kRefLat + d_lat[i], kRefLon + d_lon[i], 1.2, t, alts[i], 8);
    ws = integ.step(t);
    if (i < 4) {
      EXPECT_FALSE(ws.gps.datum_ready);
      EXPECT_EQ(ws.gps.datum_samples, i + 1);
    }
  }
  EXPECT_TRUE(ws.gps.datum_ready && ws.gps.fused);
  EXPECT_EQ(ws.gps.datum_status, DatumStatus::LOCKED);
  EXPECT_EQ(integ.datumUsedSamples(), 5);
  EXPECT_NEAR(integ.datumLat(), kRefLat, 1e-9);
  EXPECT_NEAR(integ.datumLon(), kRefLon, 1e-9);
  EXPECT_NEAR(integ.datumAlt(), 20.0, 1e-6);
}

TEST(IntegratorTest, MultiFixDatumTimeoutLocksFallbackAverage)
{
  IntegratorConfig cfg;
  cfg.datum_avg_samples = 8;
  cfg.datum_avg_timeout_sec = 3.0;
  PatrolIntegrator integ(cfg);
  int64_t t = 1 * kSec;

  // Only 2 qualifying fixes arrive before GPS goes quiet until timeout expires.
  feedImu(integ, 0.0, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  feedGps(integ, kRefLat, kRefLon, 1.5, t, 10.0, 7);
  EXPECT_FALSE(integ.step(t).gps.datum_ready);

  t += 1 * kSec;
  feedImu(integ, 0.0, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  feedGps(integ, kRefLat + 2e-5, kRefLon + 4e-5, 1.5, t, 14.0, 7);
  EXPECT_FALSE(integ.step(t).gps.datum_ready);

  // Advance past 3.0 s timeout from first sample -> locks fallback average of the 2 fixes.
  t += 2100 * kMs;
  feedImu(integ, 0.0, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  const auto ws = integ.step(t);
  EXPECT_TRUE(ws.gps.datum_ready);
  EXPECT_EQ(ws.gps.datum_status, DatumStatus::LOCKED_FALLBACK);
  EXPECT_EQ(integ.datumUsedSamples(), 2);
  EXPECT_NEAR(integ.datumLat(), kRefLat + 1e-5, 1e-9);
  EXPECT_NEAR(integ.datumLon(), kRefLon + 2e-5, 1e-9);
  EXPECT_NEAR(integ.datumAlt(), 12.0, 1e-6);
}

TEST(IntegratorTest, AdaptiveCovarianceInflatesBoundedOnModerateMultipath)
{
  IntegratorConfig cfg_adapt;
  cfg_adapt.datum_avg_samples = 1;
  cfg_adapt.zupt_enabled = false;
  cfg_adapt.gps_adaptive_cov_enabled = true;
  cfg_adapt.gps_adaptive_d2_ref = 2.0;
  cfg_adapt.gps_adaptive_gain = 1.0;
  cfg_adapt.gps_adaptive_scale_min = 1.0;
  cfg_adapt.gps_adaptive_scale_max = 10.0;

  IntegratorConfig cfg_fixed = cfg_adapt;
  cfg_fixed.gps_adaptive_cov_enabled = false;

  PatrolIntegrator integ_adapt(cfg_adapt), integ_fixed(cfg_fixed);
  int64_t t = 1 * kSec;
  for (auto * p : {&integ_adapt, &integ_fixed}) {
    feedImu(*p, kPi * 0.5, 0.0, t);
    feedOdom(*p, 0.5, 0.0, t);
    feedGps(*p, kRefLat, kRefLon, 1.0, t);
    ASSERT_TRUE(p->step(t).gps.fused);
  }

  // Inject a 5.0 m North multipath bias (d^2 ~ 10 < gate 16): adaptive covariance inflates
  // within [scale_min, scale_max] and resists the pull more strongly than fixed covariance.
  t += 500 * kMs;
  for (auto * p : {&integ_adapt, &integ_fixed}) {
    feedImu(*p, kPi * 0.5, 0.0, t);
    feedOdom(*p, 0.0, 0.0, t);
    feedGps(*p, kRefLat + 5.0 * kDegPerMNorth, kRefLon, 1.0, t);
  }
  const auto ws_adapt = integ_adapt.step(t);
  const auto ws_fixed = integ_fixed.step(t);
  EXPECT_TRUE(ws_adapt.gps.fused && ws_fixed.gps.fused);
  EXPECT_GT(ws_adapt.gps.mahalanobis_d2, 2.0);
  EXPECT_GT(ws_adapt.gps.cov_inflation_scale, 1.5);
  EXPECT_LE(ws_adapt.gps.cov_inflation_scale, 10.0);
  EXPECT_LT(ws_adapt.ekf.y, ws_fixed.ekf.y);
}

TEST(IntegratorTest, CogFusesOnlyDuringStraightFastMotionAndCorrectsMagBias)
{
  IntegratorConfig cfg;
  cfg.datum_avg_samples = 1;
  cfg.cog_enabled = true;
  cfg.cog_min_vx_mps = 0.6;
  cfg.cog_max_wz_rad_s = 0.1;
  cfg.cog_min_disp_m = 1.5;
  cfg.cog_bias_alpha = 0.35;
  PatrolIntegrator integ(cfg);

  const double true_yaw = kPi * 0.5;          // True North (90 deg)
  const double mag_bias = 15.0 * kPi / 180.0; // +15 deg BNO08x hard-iron bias
  const double biased_imu_yaw = true_yaw + mag_bias;
  int64_t t = 1 * kSec;

  feedImu(integ, biased_imu_yaw, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  feedGps(integ, kRefLat, kRefLon, 1.0, t, 0.0, 8);
  ASSERT_TRUE(integ.step(t).gps.fused);

  // 1) Turning (wz = 0.25 > 0.1) at 0.8 m/s -> COG MUST NOT fuse!
  for (int i = 1; i <= 6; ++i) {
    t += 500 * kMs;
    feedImu(integ, biased_imu_yaw, 0.25, t);
    feedOdom(integ, 0.8, 0.25, t);
    feedGps(integ, kRefLat + (i * 2.0) * kDegPerMNorth, kRefLon, 1.0, t, 0.0, 8);
    EXPECT_FALSE(integ.step(t).gps.cog_fused);
  }
  EXPECT_NEAR(integ.magYawBiasRad(), 0.0, 1e-9);

  // 2) Slow motion (vx = 0.3 < 0.6) -> COG MUST NOT fuse!
  for (int i = 7; i <= 10; ++i) {
    t += 500 * kMs;
    feedImu(integ, biased_imu_yaw, 0.0, t);
    feedOdom(integ, 0.3, 0.0, t);
    feedGps(integ, kRefLat + (i * 2.0) * kDegPerMNorth, kRefLon, 1.0, t, 0.0, 8);
    EXPECT_FALSE(integ.step(t).gps.cog_fused);
  }
  EXPECT_NEAR(integ.magYawBiasRad(), 0.0, 1e-9);

  // 3) Straight fast forward motion (vx = 1.0 > 0.6, |wz| = 0.0 < 0.1) due North ->
  // COG fuses and learns the +15 deg BNO08x magnetometer bias.
  int cog_fusions = 0;
  double y_true = 20.0;
  for (int i = 1; i <= 20; ++i) {
    for (int sub = 0; sub < 10; ++sub) {
      t += 50 * kMs;
      y_true += 1.0 * 0.05;
      feedImu(integ, biased_imu_yaw, 0.0, t);
      feedOdom(integ, 1.0, 0.0, t);
      if (sub == 9) {
        feedGps(integ, kRefLat + y_true * kDegPerMNorth, kRefLon, 1.0, t, 0.0, 9);
      }
      if (integ.step(t).gps.cog_fused) {++cog_fusions;}
    }
  }
  EXPECT_GE(cog_fusions, 3);
  EXPECT_GT(integ.magYawBiasRad(), 0.18);
  EXPECT_NEAR(integ.magYawBiasRad(), mag_bias, 0.05);
  EXPECT_NEAR(integ.step(t).ekf.heading_rad, true_yaw, 0.08);
}

TEST(IntegratorTest, EkfOdomAvoidsImuDoubleCountingAndPreservesContinuity)
{
  IntegratorConfig cfg;
  cfg.zupt_enabled = false;  // Isolate pure EKF yaw integration from ZUPT exit debounce
  PatrolIntegrator integ(cfg);
  int64_t t = 1 * kSec;

  // Initial alignment at yaw = 0 rad (both frames start aligned at 0).
  feedImu(integ, 0.0, 0.0, t);
  feedOdom(integ, 0.0, 0.0, t);
  ASSERT_NEAR(integ.step(t).odom_filtered_pose.yaw, 0.0, 1e-6);

  // Sustained +0.35 rad magnetometer shift with zero gyro_z and zero encoder wz:
  // ekf_odom must NOT double-count absolute IMU yaw, while ekf_map tracks global yaw.
  for (int i = 0; i < 40; ++i) {
    t += 50 * kMs;
    feedImu(integ, 0.35, 0.0, t);
    feedOdom(integ, 0.0, 0.0, t);
    integ.step(t);
  }
  auto ws = integ.step(t);
  EXPECT_NEAR(ws.odom_filtered_pose.yaw, 0.0, 1e-3);
  EXPECT_NEAR(ws.ekf.heading_rad, 0.35, 0.05);
  EXPECT_NEAR(ws.map_to_odom.yaw, ws.ekf.heading_rad, 1e-3);

  // Turn using gyro_z = 0.5 rad/s for 2 s (1.0 rad total): ekf_odom integrates gyro cleanly.
  double sim_yaw = 0.35;
  for (int i = 0; i < 40; ++i) {
    t += 50 * kMs;
    sim_yaw += 0.5 * 0.05;
    feedImu(integ, sim_yaw, 0.5, t);
    feedOdom(integ, 0.0, 0.5, t);
    integ.step(t);
  }
  ws = integ.step(t);
  EXPECT_NEAR(ws.odom_filtered_pose.yaw, 1.0, 0.08);
  EXPECT_NEAR(ws.ekf.heading_rad, 1.35, 0.08);
}

TEST(IntegratorTest, EkfBypassModeFallsBackToRawOdomAndImu)
{
  IntegratorConfig cfg;
  cfg.ekf_enabled = false;
  cfg.datum_avg_samples = 1;
  ASSERT_TRUE(cfg.isValid());
  PatrolIntegrator integ(cfg);

  // Build quaternion for roll = +10 deg, pitch = -5 deg, yaw = +90 deg (North).
  const double r = 10.0 * kPi / 180.0;
  const double p = -5.0 * kPi / 180.0;
  const double y = 90.0 * kPi / 180.0;
  const double cr = std::cos(r * 0.5), sr = std::sin(r * 0.5);
  const double cp = std::cos(p * 0.5), sp = std::sin(p * 0.5);
  const double cy = std::cos(y * 0.5), sy = std::sin(y * 0.5);
  const double qw = cr * cp * cy + sr * sp * sy;
  const double qx = sr * cp * cy - cr * sp * sy;
  const double qy = cr * sp * cy + sr * cp * sy;
  const double qz = cr * cp * sy - sr * sp * cy;

  const int64_t t = 2 * kSec;
  EXPECT_TRUE(integ.onImu(qx, qy, qz, qw, 0.1, 0.0, 0.0, t, 0.02, 0.0025));
  EXPECT_TRUE(feedOdom(integ, 0.4, 0.1, t));
  feedGps(integ, kRefLat, kRefLon, 1.2, t, 15.0, 8);

  const auto ws = integ.step(t);
  EXPECT_FALSE(ws.ekf.valid);
  EXPECT_EQ(ws.localization_mode, LocalizationMode::NONE);
  EXPECT_EQ(ws.system_status, SystemHealth::OK);
  EXPECT_EQ(ws.heading_source, HeadingSource::IMU);
  EXPECT_NEAR(ws.fused_heading_deg, 90.0, 0.05);
  EXPECT_NEAR(ws.imu.roll_deg, 10.0, 0.05);
  EXPECT_NEAR(ws.imu.pitch_deg, -5.0, 0.05);
  EXPECT_TRUE(ws.odom.valid);
  EXPECT_NEAR(ws.odom.vx, 0.4, 1e-6);
  EXPECT_TRUE(ws.gps.datum_ready);
}

}  // namespace
