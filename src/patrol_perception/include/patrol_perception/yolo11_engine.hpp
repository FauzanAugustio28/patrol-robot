// Copyright 2026 Patrol Robot Workspace
// YOLOv11s C++17 inference engine interface (TensorRT / ONNX Runtime / OpenCV DNN).
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace patrol_perception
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

struct EngineConfig
{
  std::string model_path;
  std::string backend = "auto";  // "auto", "tensorrt", "onnxruntime", "opencv"
  int imgsz = 640;
  float conf_thresh = 0.45f;
  float iou_thresh = 0.45f;
  // Default patrol targets: person, car, motorcycle, bus, truck, cat, dog
  std::vector<int> target_classes = {0, 2, 3, 5, 7, 15, 16};
  int num_threads = 0;  // 0 = auto (ONNX Runtime CPU EP)
};

class InferenceBackend
{
public:
  virtual ~InferenceBackend() = default;
  virtual std::string name() const = 0;
  virtual bool infer(
    const float * input_nchw, int imgsz,
    std::vector<float> & output, int & out_rows, int & out_cols,
    std::string & err_msg) = 0;
};

class Yolo11Detector
{
public:
  explicit Yolo11Detector(const EngineConfig & cfg);

  bool initialize(std::string & err_msg);
  std::vector<Detection> detect(const cv::Mat & bgr_frame, double & infer_ms);

  std::string backendName() const;
  int numClasses() const noexcept {return num_classes_;}
  const EngineConfig & config() const noexcept {return cfg_;}

  static std::string classLabel(int class_id);
  static const char * cocoClassName(int class_id) noexcept;
  static std::string compiledBackendsSummary();
  static bool hasTensorRtSupport() noexcept;
  static bool hasOnnxRuntimeSupport() noexcept;

private:
  struct LetterboxMeta
  {
    float scale = 1.0f;
    int pad_x = 0;
    int pad_y = 0;
  };

  LetterboxMeta preprocess(const cv::Mat & bgr_frame);
  std::vector<Detection> postprocess(
    const float * output, size_t output_size, int out_rows, int out_cols,
    int frame_w, int frame_h, const LetterboxMeta & lb);

  EngineConfig cfg_;
  std::unique_ptr<InferenceBackend> backend_;
  int num_classes_ = 0;

  // Pre-allocated buffers to avoid per-frame heap allocations in the hot loop.
  cv::Mat letterbox_buf_;
  int last_frame_w_ = 0;
  int last_frame_h_ = 0;
  std::vector<float> input_nchw_;
  std::vector<float> output_buf_;
  std::vector<int> active_classes_;

  std::vector<cv::Rect> boxes_buf_;
  std::vector<cv::Rect> nms_boxes_buf_;
  std::vector<float> scores_buf_;
  std::vector<int> class_ids_buf_;
  std::vector<int> indices_buf_;
};

}  // namespace patrol_perception
