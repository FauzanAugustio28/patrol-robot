// Copyright 2026 Patrol Robot Workspace
// Standalone 5-state 2D EKF [x, y, yaw, v, w] (pure C++17, zero external dependencies).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>

namespace patrol_bridge
{

inline constexpr double kPi = 3.14159265358979323846;

inline double cleanZero(double v) noexcept {return (v == 0.0) ? 0.0 : v;}

inline bool allPositive(std::initializer_list<double> values) noexcept
{
  return std::all_of(values.begin(), values.end(), [](double v) {
             return std::isfinite(v) && v > 0.0;
           });
}

// Normalizes angle into (-pi, pi] per ROS REP-103.
inline double wrapPi(double rad) noexcept
{
  if (!std::isfinite(rad)) {return 0.0;}
  double a = std::remainder(rad, 2.0 * kPi);
  if (a <= -kPi) {a += 2.0 * kPi;}
  if (a > kPi) {a -= 2.0 * kPi;}
  return cleanZero(a);
}

struct Pose2D {double x = 0.0, y = 0.0, yaw = 0.0;};

// Solves T_map_odom * T_odom_base = T_map_base in SE(2) for REP-105 TF broadcasting.
inline Pose2D composeMapToOdom(const Pose2D & map_base, const Pose2D & odom_base) noexcept
{
  const double dyaw = wrapPi(map_base.yaw - odom_base.yaw);
  const double c = std::cos(dyaw), s = std::sin(dyaw);
  return {
    map_base.x - (odom_base.x * c - odom_base.y * s),
    map_base.y - (odom_base.x * s + odom_base.y * c),
    dyaw
  };
}

struct Ekf2DConfig
{
  double q_pos_m2_s = 0.05;     // position process noise density (m^2/s), scaled by motion
  double q_yaw_rad2_s = 0.01;   // yaw process noise density (rad^2/s)
  double q_vel_m2_s3 = 0.5;     // linear velocity process noise density (m^2/s^3)
  double q_wz_rad2_s3 = 1.0;    // angular velocity process noise density (rad^2/s^3)
  double max_dt_sec = 0.5;      // cap predict dt to avoid jumps after pauses
  double max_pos_var_m2 = 1e4;  // upper bound during extended GPS blackouts
  double min_var = 1e-6;        // numerical positive-definiteness floor

  bool isValid() const noexcept
  {
    return allPositive({
        q_pos_m2_s, q_yaw_rad2_s, q_vel_m2_s3, q_wz_rad2_s3,
        max_dt_sec, max_pos_var_m2, min_var});
  }
};

class Ekf2D
{
public:
  static constexpr size_t kN = 5;
  enum Index : size_t { X = 0, Y = 1, YAW = 2, V = 3, W = 4 };
  using Mat5 = std::array<std::array<double, kN>, kN>;
  using Vec5 = std::array<double, kN>;

  explicit Ekf2D(const Ekf2DConfig & cfg = Ekf2DConfig{})
  : cfg_(cfg) {reset();}

  void reset() noexcept
  {
    x_ = {};
    P_ = {};
    P_[X][X] = P_[Y][Y] = kInitPosVarM2;
    P_[YAW][YAW] = kInitYawVarRad2;
    P_[V][V] = P_[W][W] = kInitVelVar;
  }

  void setPosition(double px_m, double py_m, double var_x_m2, double var_y_m2) noexcept
  {
    if (!std::isfinite(px_m) || !std::isfinite(py_m)) {return;}
    resetAxis(X, px_m, var_x_m2, kFallbackPosVarM2);
    resetAxis(Y, py_m, var_y_m2, kFallbackPosVarM2);
  }

  void setYaw(double yaw_rad, double var_yaw_rad2) noexcept
  {
    if (!std::isfinite(yaw_rad)) {return;}
    resetAxis(YAW, wrapPi(yaw_rad), var_yaw_rad2, kFallbackYawVarRad2);
  }

  void zeroLinearVelocity() noexcept {x_[V] = 0.0;}
  void zeroAngularVelocity() noexcept {x_[W] = 0.0;}
  void zeroVelocity() noexcept {x_[V] = 0.0; x_[W] = 0.0;}

  void predict(double dt_sec, bool stationary = false) noexcept
  {
    if (!std::isfinite(dt_sec) || dt_sec <= 0.0) {return;}
    const double dt = std::min(dt_sec, cfg_.max_dt_sec);
    const double v = stationary ? 0.0 : x_[V];
    const double w = stationary ? 0.0 : x_[W];
    const double yaw_mid = x_[YAW] + 0.5 * w * dt;
    const double c = std::cos(yaw_mid), s = std::sin(yaw_mid);

    if (!stationary) {
      x_[X] += v * c * dt;
      x_[Y] += v * s * dt;
      x_[YAW] = wrapPi(x_[YAW] + w * dt);
    }

    Mat5 F = identity();
    if (!stationary) {
      F[X][YAW] = -v * s * dt;  F[X][V] = c * dt;  F[X][W] = -0.5 * v * s * dt * dt;
      F[Y][YAW] = v * c * dt;   F[Y][V] = s * dt;  F[Y][W] = 0.5 * v * c * dt * dt;
      F[YAW][W] = dt;
    }

    Mat5 nextP = propagateCov(F);
    const double q_xy = stationary ? 0.0 :
      (cfg_.q_pos_m2_s * (kStationaryPosScale + std::abs(v)) * dt);
    if (!stationary && nextP[X][X] < cfg_.max_pos_var_m2) {nextP[X][X] += q_xy;}
    if (!stationary && nextP[Y][Y] < cfg_.max_pos_var_m2) {nextP[Y][Y] += q_xy;}
    if (nextP[YAW][YAW] < kMaxAuxVar) {nextP[YAW][YAW] += cfg_.q_yaw_rad2_s * dt;}
    if (nextP[V][V] < kMaxAuxVar) {nextP[V][V] += cfg_.q_vel_m2_s3 * dt;}
    if (nextP[W][W] < kMaxAuxVar) {nextP[W][W] += cfg_.q_wz_rad2_s3 * dt;}
    commitCovariance(nextP);
  }

  // Scalar Joseph-form update: P = (I-KH)P(I-KH)^T + KRK^T preserves symmetry & SPD.
  bool updateScalar(
    size_t idx, double z, double var, bool is_angle = false, double gate_sq = 0.0) noexcept
  {
    if (idx >= kN || !std::isfinite(z) || !std::isfinite(var) || var <= 0.0) {return false;}
    const double r = std::max(cfg_.min_var, var);
    const double nu = is_angle ? wrapPi(z - x_[idx]) : (z - x_[idx]);
    const double S = P_[idx][idx] + r;
    if (!std::isfinite(S) || S <= kMinDet || (gate_sq > 0.0 && (nu * nu / S) > gate_sq)) {
      return false;
    }
    Vec5 K{};
    Mat5 A = identity();
    for (size_t i = 0; i < kN; ++i) {
      K[i] = P_[i][idx] / S;
      x_[i] += K[i] * nu;
      A[i][idx] -= K[i];
    }
    x_[YAW] = wrapPi(x_[YAW]);

    Mat5 nextP = propagateCov(A);
    for (size_t i = 0; i < kN; ++i) {
      for (size_t j = 0; j < kN; ++j) {nextP[i][j] += K[i] * r * K[j];}
    }
    commitCovariance(nextP);
    return true;
  }

  // Evaluates 2-DOF Mahalanobis distance squared d^2 = y^T S^-1 y without mutating state.
  bool positionMahalanobisSq(
    double zx_m, double zy_m, double var_x_m2, double var_y_m2, double & out_d2) const noexcept
  {
    if (!std::isfinite(zx_m) || !std::isfinite(zy_m) ||
      !allPositive({var_x_m2, var_y_m2})) {return false;}
    const double rx = std::max(cfg_.min_var, var_x_m2), ry = std::max(cfg_.min_var, var_y_m2);
    const double y0 = zx_m - x_[X], y1 = zy_m - x_[Y];
    const double s00 = P_[X][X] + rx, s01 = P_[X][Y], s10 = P_[Y][X], s11 = P_[Y][Y] + ry;
    const double det = s00 * s11 - s01 * s10;
    if (!std::isfinite(det) || det <= kMinDet) {return false;}
    const double inv = 1.0 / det;
    const double si00 = s11 * inv, si01 = -s01 * inv, si10 = -s10 * inv, si11 = s00 * inv;
    const double d2 = y0 * (si00 * y0 + si01 * y1) + y1 * (si10 * y0 + si11 * y1);
    if (!std::isfinite(d2) || d2 < 0.0) {return false;}
    out_d2 = d2;
    return true;
  }

  // Joint 2D position (X, Y) Joseph-form update with 2-DOF Mahalanobis chi^2 outlier gate.
  bool updatePosition2D(
    double zx_m, double zy_m, double var_x_m2, double var_y_m2, double gate_sq = 0.0) noexcept
  {
    if (!std::isfinite(zx_m) || !std::isfinite(zy_m) ||
      !allPositive({var_x_m2, var_y_m2})) {return false;}
    const double rx = std::max(cfg_.min_var, var_x_m2), ry = std::max(cfg_.min_var, var_y_m2);
    const double y0 = zx_m - x_[X], y1 = zy_m - x_[Y];

    const double s00 = P_[X][X] + rx, s01 = P_[X][Y], s10 = P_[Y][X], s11 = P_[Y][Y] + ry;
    const double det = s00 * s11 - s01 * s10;
    if (!std::isfinite(det) || det <= kMinDet) {return false;}

    const double inv = 1.0 / det;
    const double si00 = s11 * inv, si01 = -s01 * inv, si10 = -s10 * inv, si11 = s00 * inv;
    const double d2 = y0 * (si00 * y0 + si01 * y1) + y1 * (si10 * y0 + si11 * y1);
    if (!std::isfinite(d2) || d2 < 0.0 || (gate_sq > 0.0 && d2 > gate_sq)) {return false;}

    std::array<std::array<double, 2>, kN> K{};
    Mat5 A = identity();
    for (size_t i = 0; i < kN; ++i) {
      K[i][0] = P_[i][X] * si00 + P_[i][Y] * si10;
      K[i][1] = P_[i][X] * si01 + P_[i][Y] * si11;
      x_[i] += K[i][0] * y0 + K[i][1] * y1;
      A[i][X] -= K[i][0];
      A[i][Y] -= K[i][1];
    }
    x_[YAW] = wrapPi(x_[YAW]);

    Mat5 nextP = propagateCov(A);
    for (size_t i = 0; i < kN; ++i) {
      for (size_t j = 0; j < kN; ++j) {
        nextP[i][j] += K[i][0] * rx * K[j][0] + K[i][1] * ry * K[j][1];
      }
    }
    commitCovariance(nextP);
    return true;
  }

  double x() const noexcept {return x_[X];}
  double y() const noexcept {return x_[Y];}
  double yaw() const noexcept {return x_[YAW];}
  double v() const noexcept {return x_[V];}
  double w() const noexcept {return x_[W];}
  Pose2D pose() const noexcept {return {x_[X], x_[Y], x_[YAW]};}
  double cov(size_t r, size_t c) const noexcept {return (r < kN && c < kN) ? P_[r][c] : 0.0;}

private:
  static constexpr double kInitPosVarM2 = 0.05, kInitYawVarRad2 = 1.0, kInitVelVar = 0.25;
  static constexpr double kFallbackPosVarM2 = 1.0, kFallbackYawVarRad2 = 0.05;
  static constexpr double kStationaryPosScale = 0.05, kMaxAuxVar = 10.0, kMinDet = 1e-12;

  static Mat5 identity() noexcept
  {
    Mat5 I{};
    for (size_t i = 0; i < kN; ++i) {I[i][i] = 1.0;}
    return I;
  }

  // Computes M * P_ * M^T in place without external matrix libraries.
  Mat5 propagateCov(const Mat5 & M) const noexcept
  {
    Mat5 MP{}, out{};
    for (size_t i = 0; i < kN; ++i) {
      for (size_t k = 0; k < kN; ++k) {
        if (M[i][k] == 0.0) {continue;}
        for (size_t j = 0; j < kN; ++j) {MP[i][j] += M[i][k] * P_[k][j];}
      }
    }
    for (size_t i = 0; i < kN; ++i) {
      for (size_t j = 0; j < kN; ++j) {
        for (size_t k = 0; k < kN; ++k) {out[i][j] += MP[i][k] * M[j][k];}
      }
    }
    return out;
  }

  // Decouples axis cross-covariance to preserve block-diagonal positive definiteness.
  void resetAxis(size_t idx, double value, double var, double fallback_var) noexcept
  {
    x_[idx] = value;
    for (size_t i = 0; i < kN; ++i) {P_[idx][i] = P_[i][idx] = 0.0;}
    P_[idx][idx] = std::max(cfg_.min_var, std::isfinite(var) ? var : fallback_var);
  }

  void commitCovariance(const Mat5 & nextP) noexcept
  {
    for (size_t i = 0; i < kN; ++i) {
      for (size_t j = 0; j < kN; ++j) {
        if (!std::isfinite(nextP[i][j])) {return;}
      }
    }
    for (size_t i = 0; i < kN; ++i) {
      for (size_t j = i; j < kN; ++j) {
        double sym = 0.5 * (nextP[i][j] + nextP[j][i]);
        if (i == j && sym < cfg_.min_var) {sym = cfg_.min_var;}
        P_[i][j] = P_[j][i] = sym;
      }
    }
  }

  Ekf2DConfig cfg_;
  Vec5 x_{};
  Mat5 P_{};
};

}  // namespace patrol_bridge
