// Copyright 2026 Patrol Robot Workspace
// Unit tests for ZED depth map 30% center ROI median extraction and obstacle speed scaling.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <opencv2/core.hpp>

#include "patrol_perception/depth_fusion.hpp"

namespace
{

using patrol_perception::CameraIntrinsics;
using patrol_perception::DepthFusionConfig;
using patrol_perception::ObstacleAction;
using patrol_perception::evaluateObstacleZone;
using patrol_perception::extractMedianCenterRoiDepth;

TEST(DepthFusionTest, ExtractsMedianCenter30PercentRoiIgnoringEdgesAndInvalidPixels)
{
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(12.0f));
  depth(cv::Rect(35, 35, 30, 30)).setTo(cv::Scalar(2.0f));
  depth.at<float>(50, 50) = std::numeric_limits<float>::quiet_NaN();
  depth.at<float>(50, 51) = std::numeric_limits<float>::infinity();
  depth.at<float>(51, 50) = -std::numeric_limits<float>::infinity();
  depth.at<float>(51, 51) = 0.05f;
  depth.at<float>(52, 52) = 50.0f;

  DepthFusionConfig cfg;
  CameraIntrinsics intr{true, 500.0, 500.0, 50.0, 50.0, 100, 100};
  std::vector<float> scratch;

  const auto est = extractMedianCenterRoiDepth(
    depth, cv::Rect(0, 0, 100, 100), 100, 100, cfg, intr, scratch);
  ASSERT_TRUE(est.valid);
  EXPECT_TRUE(est.has_3d);
  EXPECT_NEAR(est.depth_m, 2.0f, 1e-4f);
  EXPECT_NEAR(est.x_m, 0.0f, 1e-4f);
  EXPECT_NEAR(est.y_m, 0.0f, 1e-4f);
  EXPECT_NEAR(est.range_3d_m, 2.0f, 1e-4f);
}

TEST(DepthFusionTest, Supports16UC1MillimetersAndRescaledRgbToDepthResolution)
{
  cv::Mat depth_mm(180, 320, CV_16UC1, cv::Scalar(1500));  // 1.50 m
  DepthFusionConfig cfg;
  CameraIntrinsics intr{};
  std::vector<float> scratch;

  const auto est = extractMedianCenterRoiDepth(
    depth_mm, cv::Rect(400, 200, 200, 300), 1280, 720, cfg, intr, scratch);
  ASSERT_TRUE(est.valid);
  EXPECT_FALSE(est.has_3d);
  EXPECT_NEAR(est.depth_m, 1.5f, 1e-4f);
  EXPECT_NEAR(est.range_3d_m, 1.5f, 1e-4f);
}

TEST(DepthFusionTest, SafeFallbackOnEmptyOrAllNanDepth)
{
  DepthFusionConfig cfg;
  CameraIntrinsics intr{};
  std::vector<float> scratch;

  cv::Mat empty_depth;
  EXPECT_FALSE(
    extractMedianCenterRoiDepth(
      empty_depth, cv::Rect(10, 10, 40, 40), 100, 100, cfg, intr, scratch).valid);

  cv::Mat nan_depth(100, 100, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  EXPECT_FALSE(
    extractMedianCenterRoiDepth(
      nan_depth, cv::Rect(10, 10, 40, 40), 100, 100, cfg, intr, scratch).valid);

  const auto fallback = evaluateObstacleZone({0.5f}, false, cfg);
  EXPECT_FALSE(fallback.depth_available);
  EXPECT_EQ(fallback.action, ObstacleAction::CLEAR);
  EXPECT_FLOAT_EQ(fallback.speed_scale, 1.0f);
  EXPECT_LT(fallback.min_dist_m, 0.0f);
}

TEST(DepthFusionTest, EvaluatesObstacleStopSlowClearSpeedScale)
{
  DepthFusionConfig cfg;
  cfg.stop_dist_m = 1.2;
  cfg.slow_dist_m = 3.0;

  const auto stop_s = evaluateObstacleZone({4.5f, 1.0f, 2.5f}, true, cfg);
  EXPECT_TRUE(stop_s.depth_available);
  EXPECT_EQ(stop_s.action, ObstacleAction::STOP);
  EXPECT_FLOAT_EQ(stop_s.min_dist_m, 1.0f);
  EXPECT_FLOAT_EQ(stop_s.speed_scale, 0.0f);

  const auto slow_s = evaluateObstacleZone({5.0f, 2.1f}, true, cfg);
  EXPECT_EQ(slow_s.action, ObstacleAction::SLOW);
  EXPECT_NEAR(slow_s.speed_scale, 0.5f, 1e-4f);

  const auto clear_s = evaluateObstacleZone({3.2f, 8.0f}, true, cfg);
  EXPECT_EQ(clear_s.action, ObstacleAction::CLEAR);
  EXPECT_FLOAT_EQ(clear_s.speed_scale, 1.0f);
}

}  // namespace
