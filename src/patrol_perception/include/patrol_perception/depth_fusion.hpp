// Copyright 2026 Patrol Robot Workspace
// Lightweight 3D depth extraction from ZED depth maps (median 30% center ROI, no point cloud).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>

namespace patrol_perception
{

struct DepthFusionConfig
{
  double roi_ratio = 0.30;        // Center 30% of bounding box width & height
  double min_depth_m = 0.3;       // Minimum valid ZED 2 depth (m)
  double max_depth_m = 20.0;      // Maximum valid depth (m)
  int min_valid_pixels = 3;       // Minimum finite in-range samples in ROI
  double stop_dist_m = 1.2;       // Distance <= stop_dist_m -> STOP (speed_scale = 0.0)
  double slow_dist_m = 3.0;       // Distance < slow_dist_m -> linear SLOW ramp

  bool isValid() const noexcept
  {
    return std::isfinite(roi_ratio) && roi_ratio > 0.0 && roi_ratio <= 1.0 &&
           std::isfinite(min_depth_m) && std::isfinite(max_depth_m) &&
           min_depth_m > 0.0 && max_depth_m > min_depth_m &&
           min_valid_pixels >= 1 &&
           std::isfinite(stop_dist_m) && std::isfinite(slow_dist_m) &&
           stop_dist_m > 0.0 && slow_dist_m > stop_dist_m;
  }
};

struct CameraIntrinsics
{
  bool valid = false;
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  int width = 0, height = 0;
};

struct DepthEstimate
{
  bool valid = false;
  bool has_3d = false;
  float depth_m = 0.0f;
  float x_m = 0.0f, y_m = 0.0f, z_m = 0.0f;
  float range_3d_m = 0.0f;
  int valid_pixels = 0;
};

enum class ObstacleAction : uint8_t { CLEAR = 0, SLOW, STOP };

inline const char * obstacleActionName(ObstacleAction action) noexcept
{
  switch (action) {
    case ObstacleAction::STOP: return "STOP";
    case ObstacleAction::SLOW: return "SLOW";
    default: return "CLEAR";
  }
}

struct ObstacleSummary
{
  bool depth_available = false;
  ObstacleAction action = ObstacleAction::CLEAR;
  float min_dist_m = -1.0f;
  float speed_scale = 1.0f;
};

// Extracts median depth inside the center `roi_ratio` (default 30%) of `bbox`.
// Supports CV_32FC1 (meters, ZED standard) and CV_16UC1 (millimeters), rejecting NaN/Inf/0.
inline DepthEstimate extractMedianCenterRoiDepth(
  const cv::Mat & depth_img, const cv::Rect & bbox, int rgb_w, int rgb_h,
  const DepthFusionConfig & cfg, const CameraIntrinsics & intr,
  std::vector<float> & scratch)
{
  DepthEstimate out{};
  if (depth_img.empty() || bbox.width <= 0 || bbox.height <= 0 || rgb_w <= 0 || rgb_h <= 0) {
    return out;
  }
  const int depth_type = depth_img.type();
  if (depth_type != CV_32FC1 && depth_type != CV_16UC1) {
    return out;
  }

  const double sx = static_cast<double>(depth_img.cols) / static_cast<double>(rgb_w);
  const double sy = static_cast<double>(depth_img.rows) / static_cast<double>(rgb_h);

  const double cx_d = (static_cast<double>(bbox.x) + 0.5 * static_cast<double>(bbox.width)) * sx;
  const double cy_d = (static_cast<double>(bbox.y) + 0.5 * static_cast<double>(bbox.height)) * sy;
  const int roi_w = std::max(1, static_cast<int>(std::round(bbox.width * sx * cfg.roi_ratio)));
  const int roi_h = std::max(1, static_cast<int>(std::round(bbox.height * sy * cfg.roi_ratio)));

  const int x0 = std::clamp(
    static_cast<int>(std::floor(cx_d - 0.5 * roi_w)), 0, depth_img.cols - 1);
  const int y0 = std::clamp(
    static_cast<int>(std::floor(cy_d - 0.5 * roi_h)), 0, depth_img.rows - 1);
  const int x1 = std::clamp(x0 + roi_w, x0 + 1, depth_img.cols);
  const int y1 = std::clamp(y0 + roi_h, y0 + 1, depth_img.rows);

  const float min_d = static_cast<float>(cfg.min_depth_m);
  const float max_d = static_cast<float>(cfg.max_depth_m);
  scratch.clear();
  scratch.reserve(static_cast<size_t>((x1 - x0) * (y1 - y0)));

  if (depth_type == CV_32FC1) {
    for (int y = y0; y < y1; ++y) {
      const float * row = depth_img.ptr<float>(y);
      for (int x = x0; x < x1; ++x) {
        const float z = row[x];
        if (std::isfinite(z) && z >= min_d && z <= max_d) {
          scratch.push_back(z);
        }
      }
    }
  } else {
    constexpr float kMmToM = 0.001f;
    for (int y = y0; y < y1; ++y) {
      const uint16_t * row = depth_img.ptr<uint16_t>(y);
      for (int x = x0; x < x1; ++x) {
        const float z = static_cast<float>(row[x]) * kMmToM;
        if (z >= min_d && z <= max_d) {
          scratch.push_back(z);
        }
      }
    }
  }

  const int required = std::min(cfg.min_valid_pixels, (x1 - x0) * (y1 - y0));
  if (static_cast<int>(scratch.size()) < std::max(1, required)) {
    return out;
  }

  const size_t mid = scratch.size() / 2U;
  std::nth_element(
    scratch.begin(), scratch.begin() + static_cast<std::ptrdiff_t>(mid), scratch.end());
  float median_z = scratch[mid];
  if ((scratch.size() % 2U) == 0U) {
    const float lower_max = *std::max_element(
      scratch.begin(), scratch.begin() + static_cast<std::ptrdiff_t>(mid));
    median_z = 0.5f * (lower_max + median_z);
  }
  if (!std::isfinite(median_z) || median_z < min_d || median_z > max_d) {
    return out;
  }

  out.valid = true;
  out.depth_m = median_z;
  out.z_m = median_z;
  out.range_3d_m = median_z;
  out.valid_pixels = static_cast<int>(scratch.size());

  if (intr.valid && intr.fx > 0.0 && intr.fy > 0.0) {
    const double u = static_cast<double>(bbox.x) + 0.5 * static_cast<double>(bbox.width);
    const double v = static_cast<double>(bbox.y) + 0.5 * static_cast<double>(bbox.height);
    const double scale_u = (intr.width > 0) ?
      (static_cast<double>(intr.width) / static_cast<double>(rgb_w)) : 1.0;
    const double scale_v = (intr.height > 0) ?
      (static_cast<double>(intr.height) / static_cast<double>(rgb_h)) : 1.0;
    const double x_m = ((u * scale_u) - intr.cx) * static_cast<double>(median_z) / intr.fx;
    const double y_m = ((v * scale_v) - intr.cy) * static_cast<double>(median_z) / intr.fy;
    if (std::isfinite(x_m) && std::isfinite(y_m)) {
      out.has_3d = true;
      out.x_m = static_cast<float>(x_m);
      out.y_m = static_cast<float>(y_m);
      out.range_3d_m = static_cast<float>(
        std::sqrt(x_m * x_m + y_m * y_m + static_cast<double>(median_z) * median_z));
    }
  }
  return out;
}

inline ObstacleSummary evaluateObstacleZone(
  const std::vector<float> & obstacle_dists_m, bool depth_available,
  const DepthFusionConfig & cfg) noexcept
{
  ObstacleSummary summary{};
  summary.depth_available = depth_available;
  summary.action = ObstacleAction::CLEAR;
  summary.speed_scale = 1.0f;
  summary.min_dist_m = -1.0f;

  if (!depth_available || obstacle_dists_m.empty()) {
    return summary;
  }

  float min_d = -1.0f;
  for (float d : obstacle_dists_m) {
    if (!std::isfinite(d) || d <= 0.0f) {continue;}
    if (min_d < 0.0f || d < min_d) {min_d = d;}
  }
  if (min_d < 0.0f) {
    return summary;
  }

  summary.min_dist_m = min_d;
  const float stop_d = static_cast<float>(cfg.stop_dist_m);
  const float slow_d = static_cast<float>(cfg.slow_dist_m);
  if (min_d <= stop_d) {
    summary.action = ObstacleAction::STOP;
    summary.speed_scale = 0.0f;
  } else if (min_d < slow_d) {
    summary.action = ObstacleAction::SLOW;
    summary.speed_scale = std::clamp((min_d - stop_d) / (slow_d - stop_d), 0.0f, 1.0f);
  } else {
    summary.action = ObstacleAction::CLEAR;
    summary.speed_scale = 1.0f;
  }
  return summary;
}

}  // namespace patrol_perception
