// Copyright 2026 Patrol Robot Workspace
// Unit tests for ZED depth map 30% center ROI median extraction, obstacle speed scaling,
// and rectangular (640x384) / square (640x640) letterbox & inverse coordinate scaling.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <opencv2/core.hpp>

#include "patrol_vision/depth_fusion.hpp"
#include "patrol_vision/yolo11_engine.hpp"

namespace
{

using patrol_vision::CameraIntrinsics;
using patrol_vision::DepthFusionConfig;
using patrol_vision::ObstacleAction;
using patrol_vision::computeLetterbox;
using patrol_vision::evaluateObstacleZone;
using patrol_vision::extractMedianCenterRoiDepth;
using patrol_vision::unletterboxRect;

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

TEST(LetterboxTest, Zed640x360ToRectangular640x384HasMinimalPaddingAndExactUnletterbox)
{
  const auto lb = computeLetterbox(640, 360, 640, 384);
  EXPECT_FLOAT_EQ(lb.scale, 1.0f);
  EXPECT_EQ(lb.new_w, 640);
  EXPECT_EQ(lb.new_h, 360);
  EXPECT_EQ(lb.pad_x, 0);
  EXPECT_EQ(lb.pad_y, 12);

  // Box centered in 640x384 network space -> maps to center of 640x360 frame (y_center = 180).
  const cv::Rect box = unletterboxRect(320.0f, 192.0f, 100.0f, 200.0f, 640, 360, lb);
  EXPECT_EQ(box.x, 270);
  EXPECT_EQ(box.y, 80);
  EXPECT_EQ(box.width, 100);
  EXPECT_EQ(box.height, 200);
}

TEST(LetterboxTest, Hd720And4By3UvcScaleCleanlyIntoRectangular640x384)
{
  // 1280x720 (16:9) -> 640x384: scale=0.5, pad_y=12
  const auto lb_720 = computeLetterbox(1280, 720, 640, 384);
  EXPECT_FLOAT_EQ(lb_720.scale, 0.5f);
  EXPECT_EQ(lb_720.new_w, 640);
  EXPECT_EQ(lb_720.new_h, 360);
  EXPECT_EQ(lb_720.pad_x, 0);
  EXPECT_EQ(lb_720.pad_y, 12);
  const cv::Rect r720 = unletterboxRect(320.0f, 192.0f, 100.0f, 180.0f, 1280, 720, lb_720);
  EXPECT_EQ(r720, cv::Rect(540, 180, 200, 360));

  // 640x480 (4:3 USB UVC) -> 640x384: scale=0.8, pillarbox pad_x=64
  const auto lb_480 = computeLetterbox(640, 480, 640, 384);
  EXPECT_NEAR(lb_480.scale, 0.8f, 1e-6f);
  EXPECT_EQ(lb_480.new_w, 512);
  EXPECT_EQ(lb_480.new_h, 384);
  EXPECT_EQ(lb_480.pad_x, 64);
  EXPECT_EQ(lb_480.pad_y, 0);
  const cv::Rect r480 = unletterboxRect(320.0f, 192.0f, 80.0f, 160.0f, 640, 480, lb_480);
  EXPECT_EQ(r480, cv::Rect(270, 140, 100, 200));
}

TEST(LetterboxTest, Square640x640BackwardCompatibilityAndPaddingRejection)
{
  const auto lb_sq = computeLetterbox(640, 360, 640, 640);
  EXPECT_FLOAT_EQ(lb_sq.scale, 1.0f);
  EXPECT_EQ(lb_sq.pad_x, 0);
  EXPECT_EQ(lb_sq.pad_y, 140);

  const cv::Rect valid = unletterboxRect(320.0f, 320.0f, 120.0f, 160.0f, 640, 360, lb_sq);
  EXPECT_EQ(valid, cv::Rect(260, 100, 120, 160));

  // False detection purely inside top letterbox gray border -> rejected (empty rect).
  const cv::Rect in_pad = unletterboxRect(320.0f, 50.0f, 60.0f, 40.0f, 640, 360, lb_sq);
  EXPECT_EQ(in_pad.width, 0);
  EXPECT_EQ(in_pad.height, 0);
}

}  // namespace
