// Copyright 2026 Patrol Robot Workspace
// YOLOv11s C++17 inference engine interface (TensorRT 8.5+/10.x, ONNX Runtime, OpenCV DNN).
#pragma once

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace patrol_vision
{

struct Detection
{
  int class_id = -1;
  std::string label;
  float confidence = 0.0f;
  int x1 = 0;
  int y1 = 0;
  int x2 = 0;
  int y2 = 0;
  int x_center = 0;
  int y_center = 0;
  int width = 0;
  int height = 0;

  cv::Rect rect() const noexcept {return {x1, y1, width, height};}
};

struct LetterboxMeta
{
  float scale = 1.0f;
  int new_w = 0;
  int new_h = 0;
  int pad_x = 0;
  int pad_y = 0;
};

// Computes aspect-preserving letterbox transform for arbitrary rectangular targets (e.g. 640x384 or 640x640).
inline LetterboxMeta computeLetterbox(int src_w, int src_h, int dst_w, int dst_h) noexcept
{
  if (src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0) {
    return {};
  }
  const float scale = std::min(
    static_cast<float>(dst_w) / static_cast<float>(src_w),
    static_cast<float>(dst_h) / static_cast<float>(src_h));
  const int new_w = std::clamp(static_cast<int>(std::round(src_w * scale)), 1, dst_w);
  const int new_h = std::clamp(static_cast<int>(std::round(src_h * scale)), 1, dst_h);
  return {scale, new_w, new_h, (dst_w - new_w) / 2, (dst_h - new_h) / 2};
}

// Maps network-space center box (cx, cy, bw, bh) back to original frame coordinates, clamped to image bounds.
inline cv::Rect unletterboxRect(
  float cx, float cy, float bw, float bh,
  int frame_w, int frame_h, const LetterboxMeta & lb) noexcept
{
  if (lb.scale <= 0.0f || frame_w <= 0 || frame_h <= 0) {
    return {};
  }
  const float inv_scale = 1.0f / lb.scale;
  const float pad_xf = static_cast<float>(lb.pad_x);
  const float pad_yf = static_cast<float>(lb.pad_y);
  const int x1 = std::clamp(
    static_cast<int>(std::round((cx - 0.5f * bw - pad_xf) * inv_scale)), 0, frame_w);
  const int y1 = std::clamp(
    static_cast<int>(std::round((cy - 0.5f * bh - pad_yf) * inv_scale)), 0, frame_h);
  const int x2 = std::clamp(
    static_cast<int>(std::round((cx + 0.5f * bw - pad_xf) * inv_scale)), 0, frame_w);
  const int y2 = std::clamp(
    static_cast<int>(std::round((cy + 0.5f * bh - pad_yf) * inv_scale)), 0, frame_h);
  if (x2 <= x1 || y2 <= y1) {
    return {};
  }
  return {x1, y1, x2 - x1, y2 - y1};
}

struct EngineConfig
{
  std::string model_path;
  std::string backend = "auto";  // "auto", "tensorrt", "onnxruntime", "opencv"
  int input_width = 640;         // Multiple of 32; overridden automatically if model has static shape
  int input_height = 384;        // Multiple of 32 (384 fits 16:9 ZED 640x360; 640 for square 1:1)
  float conf_thresh = 0.45f;
  float iou_thresh = 0.45f;
  // Default COCO patrol targets: person, car, motorcycle, bus, truck, cat, dog
  std::vector<int> target_classes = {0, 2, 3, 5, 7, 15, 16};
  int num_threads = 0;           // 0 = auto (ONNX Runtime CPU EP)
};

class InferenceBackend
{
public:
  virtual ~InferenceBackend() = default;
  virtual std::string name() const = 0;
  // Optional page-locked host input buffer (used by TensorRT to avoid pageable staging copy).
  virtual float * hostInputBuffer() noexcept {return nullptr;}
  virtual bool infer(
    const float * input_nchw, int net_w, int net_h,
    const float * & out_data, int & out_rows, int & out_cols,
    std::string & err_msg) = 0;
};

class Yolo11Detector
{
public:
  explicit Yolo11Detector(const EngineConfig & cfg);

  bool initialize(std::string & err_msg);
  std::vector<Detection> detect(const cv::Mat & bgr_frame, double & infer_ms);

  std::string backendName() const;
  const std::string & fallbackReason() const noexcept {return fallback_reason_;}
  void appendFallbackReason(const std::string & reason);

  int inputWidth() const noexcept {return net_w_;}
  int inputHeight() const noexcept {return net_h_;}
  int numClasses() const noexcept {return num_classes_;}
  int numProposals() const noexcept {return num_proposals_;}
  const EngineConfig & config() const noexcept {return cfg_;}

  static std::string classLabel(int class_id);
  static const char * cocoClassName(int class_id) noexcept;
  static std::string compiledBackendsSummary();
  static bool hasTensorRtSupport() noexcept;
  static bool hasOnnxRuntimeSupport() noexcept;

private:
  LetterboxMeta preprocess(const cv::Mat & bgr_frame, float * dst_nchw);
  void postprocess(
    const float * output, int out_rows, int out_cols,
    int frame_w, int frame_h, const LetterboxMeta & lb,
    std::vector<Detection> & results);

  EngineConfig cfg_;
  std::unique_ptr<InferenceBackend> backend_;
  std::string fallback_reason_;
  int net_w_ = 640;
  int net_h_ = 384;
  int num_classes_ = 0;
  int num_proposals_ = 0;

  // Pre-allocated buffers to guarantee zero per-frame heap allocations in the hot loop.
  cv::Mat letterbox_buf_;
  int last_frame_w_ = 0;
  int last_frame_h_ = 0;
  std::vector<float> input_nchw_;
  std::vector<int> active_classes_;

  std::vector<cv::Rect> boxes_buf_;
  std::vector<cv::Rect> nms_boxes_buf_;
  std::vector<float> scores_buf_;
  std::vector<int> class_ids_buf_;
  std::vector<int> indices_buf_;
  std::vector<Detection> detections_buf_;
};

}  // namespace patrol_vision
