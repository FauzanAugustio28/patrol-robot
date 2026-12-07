// Copyright 2026 Patrol Robot Workspace
// YOLOv11s C++17 preprocessing, dynamic [1, 4+C, N] decode, class-aware NMS, and multi-backend runtime.

#include "patrol_perception/yolo11_engine.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <thread>

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#ifdef PATROL_USE_TENSORRT
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#ifdef PATROL_USE_TRT_PLUGIN
#include <NvInferPlugin.h>
#endif
#endif

#ifdef PATROL_USE_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

namespace patrol_perception
{
namespace
{

constexpr int kNumCocoClasses = 80;
constexpr int kNmsClassOffset = 8192;  // Separates classes in cv::dnn::NMSBoxes (OpenCV 4.5+ safe)

constexpr std::array<const char *, kNumCocoClasses> kCocoNames = {
  "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
  "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
  "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe",
  "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard",
  "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
  "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl",
  "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza",
  "donut", "cake", "chair", "couch", "potted plant", "bed", "dining table", "toilet",
  "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven",
  "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
  "hair drier", "toothbrush"
};

std::string toLower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
  });
  return s;
}

std::string fileExtLower(const std::string & path)
{
  const auto dot = path.find_last_of('.');
  return (dot == std::string::npos) ? "" : toLower(path.substr(dot));
}

bool extract2dDims(const std::vector<int64_t> & shape, int & rows, int & cols) noexcept
{
  if (shape.size() == 3 && shape[0] == 1 && shape[1] > 0 && shape[2] > 0) {
    rows = static_cast<int>(shape[1]);
    cols = static_cast<int>(shape[2]);
    return true;
  }
  if (shape.size() == 2 && shape[0] > 0 && shape[1] > 0) {
    rows = static_cast<int>(shape[0]);
    cols = static_cast<int>(shape[1]);
    return true;
  }
  return false;
}

// ============================================================================
// Backend 1: TensorRT C++ (Jetson TRT 8.5.2 & Ubuntu 24.04 TRT 10.x)
// ============================================================================
#ifdef PATROL_USE_TENSORRT

class TrtLogger final : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING) {
      std::fprintf(stderr, "[TensorRT] %s\n", msg);
    }
  }
};

class TensorRtBackend final : public InferenceBackend
{
public:
  TensorRtBackend() = default;

  ~TensorRtBackend() override
  {
    context_.reset();
    engine_.reset();
    runtime_.reset();
    if (d_input_ != nullptr) {cudaFree(d_input_);}
    if (d_output_ != nullptr) {cudaFree(d_output_);}
    if (stream_ != nullptr) {cudaStreamDestroy(stream_);}
  }

  bool load(const std::string & engine_path, int imgsz, std::string & err_msg)
  {
    std::ifstream file(engine_path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
      err_msg = "Gagal membuka file TensorRT engine: " + engine_path;
      return false;
    }
    const std::streamsize file_size = file.tellg();
    if (file_size <= 0) {
      err_msg = "File TensorRT engine kosong: " + engine_path;
      return false;
    }
    std::vector<char> blob(static_cast<size_t>(file_size));
    file.seekg(0, std::ios::beg);
    if (!file.read(blob.data(), file_size)) {
      err_msg = "Gagal membaca byte TensorRT engine: " + engine_path;
      return false;
    }

#ifdef PATROL_USE_TRT_PLUGIN
    initLibNvInferPlugins(&logger_, "");
#endif

    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if (!runtime_) {
      err_msg = "nvinfer1::createInferRuntime gagal";
      return false;
    }
    engine_.reset(runtime_->deserializeCudaEngine(blob.data(), blob.size()));
    if (!engine_) {
      err_msg =
        "deserializeCudaEngine gagal (pastikan .engine dikompilasi di GPU & versi TensorRT yang sama)";
      return false;
    }
    context_.reset(engine_->createExecutionContext());
    if (!context_) {
      err_msg = "createExecutionContext gagal";
      return false;
    }

    nvinfer1::Dims in_dims{};
    nvinfer1::Dims out_dims{};
    bool found_in = false;
    bool found_out = false;

#if NV_TENSORRT_MAJOR >= 10
    const int32_t nb_io = engine_->getNbIOTensors();
    for (int32_t i = 0; i < nb_io; ++i) {
      const char * tname = engine_->getIOTensorName(i);
      const auto mode = engine_->getTensorIOMode(tname);
      const auto dims = engine_->getTensorShape(tname);
      const auto dtype = engine_->getTensorDataType(tname);
      if (dtype != nvinfer1::DataType::kFLOAT) {
        err_msg = std::string("Tensor I/O '") + tname +
          "' bukan FP32 (compile trtexec tanpa --inputIOFormats=fp16)";
        return false;
      }
      if (mode == nvinfer1::TensorIOMode::kINPUT && !found_in) {
        input_name_ = tname;
        in_dims = dims;
        found_in = true;
      } else if (mode == nvinfer1::TensorIOMode::kOUTPUT && !found_out) {
        output_name_ = tname;
        out_dims = dims;
        found_out = true;
      }
    }
#else
    const int32_t nb_bindings = engine_->getNbBindings();
    bindings_.assign(static_cast<size_t>(nb_bindings), nullptr);
    for (int32_t i = 0; i < nb_bindings; ++i) {
      const auto dims = engine_->getBindingDimensions(i);
      const auto dtype = engine_->getBindingDataType(i);
      if (dtype != nvinfer1::DataType::kFLOAT) {
        err_msg = "Binding TensorRT bukan FP32 (compile trtexec standar --fp16 dengan I/O FP32)";
        return false;
      }
      if (engine_->bindingIsInput(i) && !found_in) {
        input_idx_ = i;
        in_dims = dims;
        found_in = true;
      } else if (!engine_->bindingIsInput(i) && !found_out) {
        output_idx_ = i;
        out_dims = dims;
        found_out = true;
      }
    }
#endif

    if (!found_in || !found_out) {
      err_msg = "Engine TensorRT tidak memiliki pasangan tensor input/output yang valid";
      return false;
    }

    auto volume = [](const nvinfer1::Dims & d) -> size_t {
        if (d.nbDims <= 0) {return 0;}
        size_t total = 1;
        for (int32_t i = 0; i < d.nbDims; ++i) {
          if (d.d[i] <= 0) {return 0;}
          total *= static_cast<size_t>(d.d[i]);
        }
        return total;
      };

    const size_t expected_in = 3ULL * static_cast<size_t>(imgsz) * static_cast<size_t>(imgsz);
    input_elems_ = volume(in_dims);
    output_elems_ = volume(out_dims);
    if (input_elems_ != expected_in || output_elems_ == 0) {
      std::ostringstream oss;
      oss << "Dimensi engine TensorRT tidak cocok dengan imgsz=" << imgsz
          << " (input_elems=" << input_elems_ << ", expected=" << expected_in << ")";
      err_msg = oss.str();
      return false;
    }

    std::vector<int64_t> out_shape;
    out_shape.reserve(static_cast<size_t>(out_dims.nbDims));
    for (int32_t i = 0; i < out_dims.nbDims; ++i) {
      out_shape.push_back(static_cast<int64_t>(out_dims.d[i]));
    }
    if (!extract2dDims(out_shape, out_rows_, out_cols_)) {
      err_msg = "Format dimensi output TensorRT tidak didukung (harus [1, C, N])";
      return false;
    }

    input_bytes_ = input_elems_ * sizeof(float);
    output_bytes_ = output_elems_ * sizeof(float);

    if (cudaStreamCreate(&stream_) != cudaSuccess ||
      cudaMalloc(&d_input_, input_bytes_) != cudaSuccess ||
      cudaMalloc(&d_output_, output_bytes_) != cudaSuccess)
    {
      err_msg = "Alokasi CUDA stream / device buffer TensorRT gagal";
      return false;
    }

#if NV_TENSORRT_MAJOR >= 10
    if (!context_->setTensorAddress(input_name_.c_str(), d_input_) ||
      !context_->setTensorAddress(output_name_.c_str(), d_output_))
    {
      err_msg = "TensorRT setTensorAddress gagal";
      return false;
    }
#else
    bindings_[static_cast<size_t>(input_idx_)] = d_input_;
    bindings_[static_cast<size_t>(output_idx_)] = d_output_;
#endif

    backend_name_ = "TensorRT " + std::to_string(NV_TENSORRT_MAJOR) + "." +
      std::to_string(NV_TENSORRT_MINOR) + "." + std::to_string(NV_TENSORRT_PATCH) + " (GPU)";
    return true;
  }

  std::string name() const override {return backend_name_;}

  bool infer(
    const float * input_nchw, int /*imgsz*/,
    std::vector<float> & output, int & out_rows, int & out_cols,
    std::string & err_msg) override
  {
    if (cudaMemcpyAsync(d_input_, input_nchw, input_bytes_, cudaMemcpyHostToDevice, stream_) !=
      cudaSuccess)
    {
      err_msg = "cudaMemcpyAsync H2D gagal";
      return false;
    }

#if NV_TENSORRT_MAJOR >= 10
    if (!context_->enqueueV3(stream_)) {
      err_msg = "TensorRT enqueueV3 gagal";
      return false;
    }
#else
    if (!context_->enqueueV2(bindings_.data(), stream_, nullptr)) {
      err_msg = "TensorRT enqueueV2 gagal";
      return false;
    }
#endif

    output.resize(output_elems_);
    if (cudaMemcpyAsync(output.data(), d_output_, output_bytes_, cudaMemcpyDeviceToHost, stream_) !=
      cudaSuccess)
    {
      err_msg = "cudaMemcpyAsync D2H gagal";
      return false;
    }
    if (cudaStreamSynchronize(stream_) != cudaSuccess) {
      err_msg = "cudaStreamSynchronize gagal";
      return false;
    }

    out_rows = out_rows_;
    out_cols = out_cols_;
    return true;
  }

private:
  TrtLogger logger_;
  // Destruction order: context_ -> engine_ -> runtime_ (reverse of declaration order).
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;

  cudaStream_t stream_ = nullptr;
  void * d_input_ = nullptr;
  void * d_output_ = nullptr;
  size_t input_elems_ = 0;
  size_t output_elems_ = 0;
  size_t input_bytes_ = 0;
  size_t output_bytes_ = 0;
  int out_rows_ = 0;
  int out_cols_ = 0;
  std::string backend_name_;

#if NV_TENSORRT_MAJOR >= 10
  std::string input_name_;
  std::string output_name_;
#else
  int32_t input_idx_ = -1;
  int32_t output_idx_ = -1;
  std::vector<void *> bindings_;
#endif
};

#endif  // PATROL_USE_TENSORRT

// ============================================================================
// Backend 2: ONNX Runtime C++ (CUDA EP -> smooth multi-threaded CPU fallback)
// ============================================================================
#ifdef PATROL_USE_ONNXRUNTIME

class OnnxRuntimeBackend final : public InferenceBackend
{
public:
  OnnxRuntimeBackend()
  : env_(ORT_LOGGING_LEVEL_WARNING, "patrol_perception"),
    mem_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
  {}

  bool load(const std::string & onnx_path, int imgsz, int num_threads, std::string & err_msg)
  {
    const int threads = (num_threads > 0) ?
      num_threads : std::max(1, static_cast<int>(std::thread::hardware_concurrency()) / 2);

    auto makeBaseOpts = [threads]() {
        Ort::SessionOptions opts;
        opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        opts.SetIntraOpNumThreads(threads);
        opts.SetInterOpNumThreads(1);
        return opts;
      };

    bool using_cuda = false;
    try {
      auto cuda_session_opts = makeBaseOpts();
      OrtCUDAProviderOptions cuda_opts{};
      cuda_opts.device_id = 0;
      cuda_session_opts.AppendExecutionProvider_CUDA(cuda_opts);
      session_ = std::make_unique<Ort::Session>(env_, onnx_path.c_str(), cuda_session_opts);
      using_cuda = true;
    } catch (const Ort::Exception &) {
      using_cuda = false;
      try {
        auto cpu_session_opts = makeBaseOpts();
        session_ = std::make_unique<Ort::Session>(env_, onnx_path.c_str(), cpu_session_opts);
      } catch (const Ort::Exception & e) {
        err_msg = std::string("ONNX Runtime gagal memuat model: ") + e.what();
        return false;
      }
    }

    try {
      Ort::AllocatorWithDefaultOptions allocator;
      input_name_ = session_->GetInputNameAllocated(0, allocator).get();
      output_name_ = session_->GetOutputNameAllocated(0, allocator).get();
    } catch (const Ort::Exception & e) {
      err_msg = std::string("ONNX Runtime gagal membaca metadata tensor: ") + e.what();
      return false;
    }

    input_shape_ = {1, 3, static_cast<int64_t>(imgsz), static_cast<int64_t>(imgsz)};
    input_elems_ = 3ULL * static_cast<size_t>(imgsz) * static_cast<size_t>(imgsz);
    backend_name_ = using_cuda ?
      "ONNXRuntime CUDA" : ("ONNXRuntime CPU (" + std::to_string(threads) + "T)");
    return true;
  }

  std::string name() const override {return backend_name_;}

  bool infer(
    const float * input_nchw, int /*imgsz*/,
    std::vector<float> & output, int & out_rows, int & out_cols,
    std::string & err_msg) override
  {
    try {
      Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        mem_info_, const_cast<float *>(input_nchw), input_elems_,
        input_shape_.data(), input_shape_.size());

      const char * in_names[] = {input_name_.c_str()};
      const char * out_names[] = {output_name_.c_str()};
      auto outputs = session_->Run(
        Ort::RunOptions{nullptr}, in_names, &input_tensor, 1, out_names, 1);

      if (outputs.empty()) {
        err_msg = "ONNX Runtime mengembalikan output kosong";
        return false;
      }

      const auto shape = outputs[0].GetTensorTypeAndShapeInfo().GetShape();
      if (!extract2dDims(shape, out_rows, out_cols)) {
        err_msg = "Format dimensi output ONNX Runtime tidak didukung (harus [1, C, N])";
        return false;
      }

      const size_t total = static_cast<size_t>(out_rows) * static_cast<size_t>(out_cols);
      output.resize(total);
      const float * out_ptr = outputs[0].GetTensorData<float>();
      std::memcpy(output.data(), out_ptr, total * sizeof(float));
      return true;
    } catch (const Ort::Exception & e) {
      err_msg = std::string("ONNX Runtime inferensi gagal: ") + e.what();
      return false;
    }
  }

private:
  Ort::Env env_;
  Ort::MemoryInfo mem_info_;
  std::unique_ptr<Ort::Session> session_;
  std::string input_name_;
  std::string output_name_;
  std::array<int64_t, 4> input_shape_{1, 3, 640, 640};
  size_t input_elems_ = 0;
  std::string backend_name_;
};

#endif  // PATROL_USE_ONNXRUNTIME

// ============================================================================
// Backend 3: OpenCV DNN (Zero-dependency fallback)
// ============================================================================
class OpenCvDnnBackend final : public InferenceBackend
{
public:
  bool load(const std::string & onnx_path, std::string & err_msg)
  {
    try {
      net_ = cv::dnn::readNetFromONNX(onnx_path);
      net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
      return true;
    } catch (const cv::Exception & e) {
      err_msg = formatOpenCvError(e.what());
      return false;
    }
  }

  std::string name() const override
  {
    return std::string("OpenCV ") + CV_VERSION + " DNN (CPU)";
  }

  bool infer(
    const float * input_nchw, int imgsz,
    std::vector<float> & output, int & out_rows, int & out_cols,
    std::string & err_msg) override
  {
    try {
      int dims[4] = {1, 3, imgsz, imgsz};
      cv::Mat blob(4, dims, CV_32F, const_cast<float *>(input_nchw));
      net_.setInput(blob);
      cv::Mat out = net_.forward();
      if (out.empty() || out.type() != CV_32F) {
        err_msg = "OpenCV DNN mengembalikan tensor output tidak valid";
        return false;
      }
      if (!out.isContinuous()) {
        out = out.clone();
      }
      std::vector<int64_t> shape;
      shape.reserve(static_cast<size_t>(out.dims));
      for (int i = 0; i < out.dims; ++i) {
        shape.push_back(static_cast<int64_t>(out.size[i]));
      }
      if (!extract2dDims(shape, out_rows, out_cols)) {
        err_msg = "Dimensi output OpenCV DNN tidak didukung (harus [1, C, N])";
        return false;
      }
      const size_t total = static_cast<size_t>(out_rows) * static_cast<size_t>(out_cols);
      output.resize(total);
      std::memcpy(output.data(), out.ptr<float>(), total * sizeof(float));
      return true;
    } catch (const cv::Exception & e) {
      err_msg = formatOpenCvError(e.what());
      return false;
    }
  }

private:
  static std::string formatOpenCvError(const std::string & detail)
  {
    std::ostringstream oss;
    oss << "OpenCV " << CV_VERSION << " DNN gagal memuat/menjalankan ONNX YOLOv11s: " << detail;
#if (CV_VERSION_MAJOR < 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR < 10)
    oss << "\n[SOLUSI] OpenCV < 4.10 tidak mendukung penuh operator atensi C2PSA pada YOLOv11s.\n"
        <<
      "  - Di Laptop (x86_64): gunakan TensorRT (.engine via './scripts/export_yolo11s.sh engine') "
        << "atau pasang ONNX Runtime C++ prebuilt ke /opt/onnxruntime lalu rebuild.\n"
        <<
      "  - Di Jetson AGX Xavier (aarch64): kompilasi model dengan './scripts/export_yolo11s.sh engine' "
        << "dan gunakan file models/yolo11s_fp16.engine (TensorRT 8.5.2).";
#endif
    return oss.str();
  }

  cv::dnn::Net net_;
};

}  // namespace

// ============================================================================
// Yolo11Detector
// ============================================================================
Yolo11Detector::Yolo11Detector(const EngineConfig & cfg)
: cfg_(cfg)
{}

std::string Yolo11Detector::classLabel(int class_id)
{
  if (class_id >= 0 && class_id < kNumCocoClasses) {
    return kCocoNames[static_cast<size_t>(class_id)];
  }
  return "class_" + std::to_string(class_id);
}

const char * Yolo11Detector::cocoClassName(int class_id) noexcept
{
  if (class_id >= 0 && class_id < kNumCocoClasses) {
    return kCocoNames[static_cast<size_t>(class_id)];
  }
  return "unknown";
}

bool Yolo11Detector::hasTensorRtSupport() noexcept
{
#ifdef PATROL_USE_TENSORRT
  return true;
#else
  return false;
#endif
}

bool Yolo11Detector::hasOnnxRuntimeSupport() noexcept
{
#ifdef PATROL_USE_ONNXRUNTIME
  return true;
#else
  return false;
#endif
}

std::string Yolo11Detector::compiledBackendsSummary()
{
  return std::string("TRT=") + (hasTensorRtSupport() ? "ON" : "OFF") +
         ", ORT=" + (hasOnnxRuntimeSupport() ? "ON" : "OFF") +
         ", OpenCV_DNN=ON";
}

std::string Yolo11Detector::backendName() const
{
  return backend_ ? backend_->name() : "uninitialized";
}

bool Yolo11Detector::initialize(std::string & err_msg)
{
  if (cfg_.model_path.empty()) {
    err_msg = "Parameter model_path kosong";
    return false;
  }
  if (cfg_.imgsz <= 0 || cfg_.imgsz % 32 != 0) {
    err_msg = "Parameter imgsz harus kelipatan 32 positif (default 640)";
    return false;
  }

  const std::string ext = fileExtLower(cfg_.model_path);
  if (ext == ".pt") {
    err_msg = "Bobot PyTorch (.pt) tidak dijalankan di runtime C++. "
      "Export satu kali di Laptop dengan './scripts/export_yolo11s.sh onnx yolo11s.pt' "
      "menjadi models/yolo11s.onnx (atau compile .engine lokal dengan './scripts/export_yolo11s.sh engine').";
    return false;
  }

  std::string chosen = toLower(cfg_.backend);
  if (chosen.empty() || chosen == "auto") {
    if (ext == ".engine" || ext == ".plan" || ext == ".trt") {
      chosen = "tensorrt";
    } else if (hasOnnxRuntimeSupport()) {
      chosen = "onnxruntime";
    } else {
      chosen = "opencv";
    }
  }

  if (chosen == "tensorrt" || chosen == "trt") {
#ifdef PATROL_USE_TENSORRT
    auto trt = std::make_unique<TensorRtBackend>();
    if (!trt->load(cfg_.model_path, cfg_.imgsz, err_msg)) {
      return false;
    }
    backend_ = std::move(trt);
#else
    err_msg = "Backend TensorRT diminta tetapi binary dikompilasi tanpa TensorRT (" +
      compiledBackendsSummary() + "). Pastikan TensorRT (NvInfer.h / libnvinfer) dan CUDA tersedia "
      "serta PATROL_ENABLE_TENSORRT=ON.";
    return false;
#endif
  } else if (chosen == "onnxruntime" || chosen == "ort") {
#ifdef PATROL_USE_ONNXRUNTIME
    auto ort = std::make_unique<OnnxRuntimeBackend>();
    if (!ort->load(cfg_.model_path, cfg_.imgsz, cfg_.num_threads, err_msg)) {
      return false;
    }
    backend_ = std::move(ort);
#else
    err_msg = "Backend ONNX Runtime diminta tetapi binary dikompilasi tanpa ONNX Runtime (" +
      compiledBackendsSummary() + "). Pasang ONNX Runtime C++ ke /opt/onnxruntime lalu rebuild.";
    return false;
#endif
  } else if (chosen == "opencv" || chosen == "opencv_dnn") {
    auto ocv = std::make_unique<OpenCvDnnBackend>();
    if (!ocv->load(cfg_.model_path, err_msg)) {
      return false;
    }
    backend_ = std::move(ocv);
  } else {
    err_msg = "Nilai parameter backend tidak dikenal: '" + cfg_.backend +
      "' (pilih: auto, tensorrt, onnxruntime, opencv)";
    return false;
  }

  // Pre-allocate all hot-loop buffers once.
  letterbox_buf_.create(cfg_.imgsz, cfg_.imgsz, CV_8UC3);
  letterbox_buf_.setTo(cv::Scalar(114, 114, 114));
  last_frame_w_ = 0;
  last_frame_h_ = 0;
  input_nchw_.assign(3ULL * static_cast<size_t>(cfg_.imgsz) * static_cast<size_t>(cfg_.imgsz),
      0.0f);
  boxes_buf_.reserve(128);
  nms_boxes_buf_.reserve(128);
  scores_buf_.reserve(128);
  class_ids_buf_.reserve(128);
  indices_buf_.reserve(64);

  // Single-frame warmup to avoid initial camera latency spike and verify runtime graph.
  cv::Mat dummy(cfg_.imgsz, cfg_.imgsz, CV_8UC3, cv::Scalar(114, 114, 114));
  preprocess(dummy);
  int out_rows = 0;
  int out_cols = 0;
  if (!backend_->infer(input_nchw_.data(), cfg_.imgsz, output_buf_, out_rows, out_cols, err_msg)) {
    backend_.reset();
    return false;
  }

  const int num_classes = out_rows - 4;
  const size_t required_elems =
    (out_rows > 0 && out_cols > 0) ?
    static_cast<size_t>(out_rows) * static_cast<size_t>(out_cols) : 0ULL;
  if (num_classes <= 0 || out_cols <= 0 || output_buf_.size() < required_elems) {
    backend_.reset();
    err_msg = "Dimensi output model tidak valid (harus [1, 4+C, N] dengan C >= 1)";
    return false;
  }

  num_classes_ = num_classes;
  active_classes_.clear();
  if (cfg_.target_classes.empty()) {
    active_classes_.reserve(static_cast<size_t>(num_classes_));
    for (int c = 0; c < num_classes_; ++c) {
      active_classes_.push_back(c);
    }
  } else {
    for (int c : cfg_.target_classes) {
      if (c >= 0 && c < num_classes_) {
        active_classes_.push_back(c);
      }
    }
    std::sort(active_classes_.begin(), active_classes_.end());
    active_classes_.erase(
      std::unique(active_classes_.begin(), active_classes_.end()), active_classes_.end());
  }

  return true;
}

Yolo11Detector::LetterboxMeta Yolo11Detector::preprocess(const cv::Mat & bgr_frame)
{
  const int frame_w = bgr_frame.cols;
  const int frame_h = bgr_frame.rows;
  const int imgsz = cfg_.imgsz;

  const float scale = std::min(
    static_cast<float>(imgsz) / static_cast<float>(frame_w),
    static_cast<float>(imgsz) / static_cast<float>(frame_h));
  const int new_w = std::clamp(static_cast<int>(std::round(frame_w * scale)), 1, imgsz);
  const int new_h = std::clamp(static_cast<int>(std::round(frame_h * scale)), 1, imgsz);
  const int pad_x = (imgsz - new_w) / 2;
  const int pad_y = (imgsz - new_h) / 2;

  // Refill letterbox border only when input frame resolution changes.
  if (frame_w != last_frame_w_ || frame_h != last_frame_h_) {
    letterbox_buf_.setTo(cv::Scalar(114, 114, 114));
    last_frame_w_ = frame_w;
    last_frame_h_ = frame_h;
  }

  cv::Mat roi = letterbox_buf_(cv::Rect(pad_x, pad_y, new_w, new_h));
  if (new_w == frame_w && new_h == frame_h) {
    bgr_frame.copyTo(roi);
  } else {
    cv::resize(bgr_frame, roi, cv::Size(new_w, new_h), 0.0, 0.0, cv::INTER_LINEAR);
  }

  // BGR -> RGB, normalize /255.0f, HWC -> CHW into pre-allocated input_nchw_.
  constexpr float kInv255 = 1.0f / 255.0f;
  const int area = imgsz * imgsz;
  float * dst_r = input_nchw_.data();
  float * dst_g = dst_r + area;
  float * dst_b = dst_g + area;

  if (letterbox_buf_.isContinuous()) {
    const uint8_t * src = letterbox_buf_.ptr<uint8_t>(0);
    for (int i = 0; i < area; ++i) {
      const int c = i * 3;
      dst_b[i] = static_cast<float>(src[c + 0]) * kInv255;
      dst_g[i] = static_cast<float>(src[c + 1]) * kInv255;
      dst_r[i] = static_cast<float>(src[c + 2]) * kInv255;
    }
  } else {
    for (int y = 0; y < imgsz; ++y) {
      const uint8_t * row = letterbox_buf_.ptr<uint8_t>(y);
      const int row_off = y * imgsz;
      for (int x = 0; x < imgsz; ++x) {
        const int idx = row_off + x;
        const int c = x * 3;
        dst_b[idx] = static_cast<float>(row[c + 0]) * kInv255;
        dst_g[idx] = static_cast<float>(row[c + 1]) * kInv255;
        dst_r[idx] = static_cast<float>(row[c + 2]) * kInv255;
      }
    }
  }

  return {scale, pad_x, pad_y};
}

std::vector<Detection> Yolo11Detector::postprocess(
  const float * output, size_t output_size, int out_rows, int out_cols,
  int frame_w, int frame_h, const LetterboxMeta & lb)
{
  std::vector<Detection> results;
  const int num_classes = out_rows - 4;
  if (output == nullptr || num_classes <= 0 || out_cols <= 0 ||
    frame_w <= 0 || frame_h <= 0 || active_classes_.empty())
  {
    return results;
  }

  const size_t stride = static_cast<size_t>(out_cols);
  const size_t required_elems = static_cast<size_t>(out_rows) * stride;
  if (output_size < required_elems) {
    return results;
  }

  const float * row_cx = output + 0 * stride;
  const float * row_cy = output + 1 * stride;
  const float * row_w = output + 2 * stride;
  const float * row_h = output + 3 * stride;
  const float inv_scale = 1.0f / lb.scale;
  const float pad_xf = static_cast<float>(lb.pad_x);
  const float pad_yf = static_cast<float>(lb.pad_y);

  boxes_buf_.clear();
  nms_boxes_buf_.clear();
  scores_buf_.clear();
  class_ids_buf_.clear();
  indices_buf_.clear();

  // Pre-NMS filtering: dynamically bounded by (output_channels - 4) for COCO 80-cls or 1-cls models.
  for (size_t i = 0; i < stride; ++i) {
    float best_score = -1.0f;
    int best_cls = -1;
    for (int cid : active_classes_) {
      if (cid < 0 || cid >= num_classes) {
        continue;
      }
      const float score = output[static_cast<size_t>(4 + cid) * stride + i];
      if (score > best_score) {
        best_score = score;
        best_cls = cid;
      }
    }
    if (best_cls < 0 || best_score < cfg_.conf_thresh) {
      continue;
    }

    const float cx = row_cx[i];
    const float cy = row_cy[i];
    const float bw = row_w[i];
    const float bh = row_h[i];

    // Inverse letterbox + clamp to [0, frame_w] x [0, frame_h].
    const int x1 = std::clamp(
      static_cast<int>(std::round((cx - 0.5f * bw - pad_xf) * inv_scale)), 0, frame_w);
    const int y1 = std::clamp(
      static_cast<int>(std::round((cy - 0.5f * bh - pad_yf) * inv_scale)), 0, frame_h);
    const int x2 = std::clamp(
      static_cast<int>(std::round((cx + 0.5f * bw - pad_xf) * inv_scale)), 0, frame_w);
    const int y2 = std::clamp(
      static_cast<int>(std::round((cy + 0.5f * bh - pad_yf) * inv_scale)), 0, frame_h);

    if (x2 <= x1 || y2 <= y1) {
      continue;
    }

    const int w = x2 - x1;
    const int h = y2 - y1;
    const int offset = best_cls * kNmsClassOffset;
    boxes_buf_.emplace_back(x1, y1, w, h);
    nms_boxes_buf_.emplace_back(x1 + offset, y1 + offset, w, h);
    scores_buf_.push_back(best_score);
    class_ids_buf_.push_back(best_cls);
  }

  if (boxes_buf_.empty()) {
    return results;
  }

  cv::dnn::NMSBoxes(nms_boxes_buf_, scores_buf_, cfg_.conf_thresh, cfg_.iou_thresh, indices_buf_);
  results.reserve(indices_buf_.size());
  for (int idx : indices_buf_) {
    const size_t u = static_cast<size_t>(idx);
    const int cid = class_ids_buf_[u];
    const cv::Rect & r = boxes_buf_[u];
    const int x1 = r.x;
    const int y1 = r.y;
    const int x2 = r.x + r.width;
    const int y2 = r.y + r.height;
    results.push_back({
        cid,
        classLabel(cid),
        scores_buf_[u],
        x1,
        y1,
        x2,
        y2,
        x1 + r.width / 2,
        y1 + r.height / 2,
        r.width,
        r.height
    });
  }
  return results;
}

std::vector<Detection> Yolo11Detector::detect(const cv::Mat & bgr_frame, double & infer_ms)
{
  infer_ms = 0.0;
  if (!backend_ || bgr_frame.empty()) {
    return {};
  }

  const auto lb = preprocess(bgr_frame);

  int out_rows = 0;
  int out_cols = 0;
  std::string err_msg;
  const auto t0 = std::chrono::steady_clock::now();
  const bool ok = backend_->infer(
    input_nchw_.data(), cfg_.imgsz, output_buf_, out_rows, out_cols, err_msg);
  const auto t1 = std::chrono::steady_clock::now();
  infer_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  if (!ok) {
    return {};
  }

  return postprocess(
    output_buf_.data(), output_buf_.size(), out_rows, out_cols,
    bgr_frame.cols, bgr_frame.rows, lb);
}

}  // namespace patrol_perception
