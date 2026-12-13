// Copyright 2026 Patrol Robot Workspace
// YOLOv11s C++17 rectangular/square letterbox, dynamic [1, 4+C, N] decode, class-aware NMS,
// and zero-copy multi-backend runtime (TensorRT 8.5.2 / 10.x, ONNX Runtime, OpenCV DNN).

#include "patrol_vision/yolo11_engine.hpp"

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
#include <utility>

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

namespace patrol_vision
{
namespace
{

constexpr int kNumCocoClasses = 80;
constexpr int kNmsClassOffset = 8192;  // Separates classes in cv::dnn::NMSBoxes without per-class loops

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
// Backend 1: TensorRT C++ (Jetson AGX Xavier TRT 8.5.2 & x86_64 TRT 10.x)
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
    if (stream_ != nullptr) {cudaStreamSynchronize(stream_);}
    context_.reset();
    engine_.reset();
    runtime_.reset();
    if (h_input_ != nullptr) {cudaFreeHost(h_input_);}
    if (h_output_ != nullptr) {cudaFreeHost(h_output_);}
    if (d_input_ != nullptr) {cudaFree(d_input_);}
    if (d_output_ != nullptr) {cudaFree(d_output_);}
    if (stream_ != nullptr) {cudaStreamDestroy(stream_);}
  }

  bool load(const std::string & engine_path, int & io_w, int & io_h, std::string & err_msg)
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
          "' bukan FP32 (kompilasi trtexec --fp16 tetap mempertahankan I/O FP32 secara default)";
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
        err_msg =
          "Binding TensorRT bukan FP32 (kompilasi trtexec --fp16 tanpa mengubah format I/O)";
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

    if (!found_in || !found_out || in_dims.nbDims != 4 || in_dims.d[1] != 3) {
      err_msg = "Engine TensorRT tidak memiliki tensor input NCHW [1, 3, H, W] & output yang valid";
      return false;
    }

    // Adopt static [1, 3, H, W] directly from serialized engine metadata, or bind dynamic profile.
    if (in_dims.d[2] > 0 && in_dims.d[3] > 0) {
      io_h = static_cast<int>(in_dims.d[2]);
      io_w = static_cast<int>(in_dims.d[3]);
    } else {
      nvinfer1::Dims4 runtime_in{1, 3, io_h, io_w};
#if NV_TENSORRT_MAJOR >= 10
      if (!context_->setInputShape(input_name_.c_str(), runtime_in)) {
        err_msg = "TensorRT setInputShape gagal untuk profil dinamis";
        return false;
      }
      out_dims = context_->getTensorShape(output_name_.c_str());
#else
      if (!context_->setBindingDimensions(input_idx_, runtime_in)) {
        err_msg = "TensorRT setBindingDimensions gagal untuk profil dinamis";
        return false;
      }
      out_dims = context_->getBindingDimensions(output_idx_);
#endif
      in_dims = runtime_in;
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

    input_elems_ = volume(in_dims);
    output_elems_ = volume(out_dims);
    if (input_elems_ == 0 || output_elems_ == 0) {
      err_msg = "Dimensi tensor I/O TensorRT tidak valid (volume = 0)";
      return false;
    }

    std::vector<int64_t> out_shape;
    out_shape.reserve(static_cast<size_t>(out_dims.nbDims));
    for (int32_t i = 0; i < out_dims.nbDims; ++i) {
      out_shape.push_back(static_cast<int64_t>(out_dims.d[i]));
    }
    if (!extract2dDims(out_shape, out_rows_, out_cols_)) {
      err_msg = "Format dimensi output TensorRT tidak didukung (harus [1, 4+C, N])";
      return false;
    }

    input_bytes_ = input_elems_ * sizeof(float);
    output_bytes_ = output_elems_ * sizeof(float);

    if (cudaStreamCreate(&stream_) != cudaSuccess ||
      cudaMalloc(&d_input_, input_bytes_) != cudaSuccess ||
      cudaMalloc(&d_output_, output_bytes_) != cudaSuccess ||
      cudaMallocHost(reinterpret_cast<void **>(&h_output_), output_bytes_) != cudaSuccess)
    {
      err_msg = "Alokasi CUDA stream / device / pinned host buffer TensorRT gagal";
      return false;
    }
    // Optional pinned input buffer for true async DMA without staging copy.
    if (cudaMallocHost(reinterpret_cast<void **>(&h_input_), input_bytes_) != cudaSuccess) {
      h_input_ = nullptr;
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

    const bool is_fp16_named = toLower(engine_path).find("fp16") != std::string::npos;
    backend_name_ = "TensorRT " + std::to_string(NV_TENSORRT_MAJOR) + "." +
      std::to_string(NV_TENSORRT_MINOR) + "." + std::to_string(NV_TENSORRT_PATCH) +
      (is_fp16_named ? " (GPU FP16)" : " (GPU)");
    return true;
  }

  std::string name() const override {return backend_name_;}
  float * hostInputBuffer() noexcept override {return h_input_;}

  bool infer(
    const float * input_nchw, int /*net_w*/, int /*net_h*/,
    const float * & out_data, int & out_rows, int & out_cols,
    std::string & err_msg) override
  {
    const float * src = (h_input_ != nullptr && input_nchw == h_input_) ? h_input_ : input_nchw;
    if (cudaMemcpyAsync(d_input_, src, input_bytes_, cudaMemcpyHostToDevice, stream_) !=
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

    if (cudaMemcpyAsync(h_output_, d_output_, output_bytes_, cudaMemcpyDeviceToHost, stream_) !=
      cudaSuccess)
    {
      err_msg = "cudaMemcpyAsync D2H gagal";
      return false;
    }
    if (cudaStreamSynchronize(stream_) != cudaSuccess) {
      err_msg = "cudaStreamSynchronize gagal";
      return false;
    }

    out_data = h_output_;
    out_rows = out_rows_;
    out_cols = out_cols_;
    return true;
  }

private:
  TrtLogger logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;

  cudaStream_t stream_ = nullptr;
  void * d_input_ = nullptr;
  void * d_output_ = nullptr;
  float * h_input_ = nullptr;
  float * h_output_ = nullptr;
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
// Backend 2: ONNX Runtime C++ (CUDA EP -> multi-threaded CPU fallback)
// ============================================================================
#ifdef PATROL_USE_ONNXRUNTIME

class OnnxRuntimeBackend final : public InferenceBackend
{
public:
  OnnxRuntimeBackend()
  : env_(ORT_LOGGING_LEVEL_WARNING, "patrol_vision"),
    mem_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
  {}

  bool load(
    const std::string & onnx_path, int & io_w, int & io_h, int num_threads,
    std::string & fallback_note, std::string & err_msg)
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
    } catch (const Ort::Exception & cuda_err) {
      using_cuda = false;
      fallback_note = std::string("ONNX Runtime CUDA EP tidak tersedia (") + cuda_err.what() +
        "), fallback ke CPU EP";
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

      const auto in_shape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
      if (in_shape.size() == 4) {
        if (in_shape[2] > 0) {io_h = static_cast<int>(in_shape[2]);}
        if (in_shape[3] > 0) {io_w = static_cast<int>(in_shape[3]);}
      }
    } catch (const Ort::Exception & e) {
      err_msg = std::string("ONNX Runtime gagal membaca metadata tensor: ") + e.what();
      return false;
    }

    input_shape_ = {1, 3, static_cast<int64_t>(io_h), static_cast<int64_t>(io_w)};
    input_elems_ = 3ULL * static_cast<size_t>(io_h) * static_cast<size_t>(io_w);
    backend_name_ = using_cuda ?
      "ONNXRuntime CUDA" : ("ONNXRuntime CPU (" + std::to_string(threads) + "T)");
    return true;
  }

  std::string name() const override {return backend_name_;}

  bool infer(
    const float * input_nchw, int /*net_w*/, int /*net_h*/,
    const float * & out_data, int & out_rows, int & out_cols,
    std::string & err_msg) override
  {
    try {
      Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        mem_info_, const_cast<float *>(input_nchw), input_elems_,
        input_shape_.data(), input_shape_.size());

      const char * in_names[] = {input_name_.c_str()};
      const char * out_names[] = {output_name_.c_str()};
      outputs_ = session_->Run(
        Ort::RunOptions{nullptr}, in_names, &input_tensor, 1, out_names, 1);

      if (outputs_.empty()) {
        err_msg = "ONNX Runtime mengembalikan output kosong";
        return false;
      }

      const auto shape = outputs_[0].GetTensorTypeAndShapeInfo().GetShape();
      if (!extract2dDims(shape, out_rows, out_cols)) {
        err_msg = "Format dimensi output ONNX Runtime tidak didukung (harus [1, 4+C, N])";
        return false;
      }

      out_data = outputs_[0].GetTensorData<float>();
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
  std::vector<Ort::Value> outputs_;
  std::string input_name_;
  std::string output_name_;
  std::array<int64_t, 4> input_shape_{1, 3, 384, 640};
  size_t input_elems_ = 0;
  std::string backend_name_;
};

#endif  // PATROL_USE_ONNXRUNTIME

// ============================================================================
// Backend 3: OpenCV DNN (Zero-dependency CPU fallback)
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
    const float * input_nchw, int net_w, int net_h,
    const float * & out_data, int & out_rows, int & out_cols,
    std::string & err_msg) override
  {
    try {
      int dims[4] = {1, 3, net_h, net_w};
      cv::Mat blob(4, dims, CV_32F, const_cast<float *>(input_nchw));
      net_.setInput(blob);
      out_ = net_.forward();
      if (out_.empty() || out_.type() != CV_32F) {
        err_msg = "OpenCV DNN mengembalikan tensor output tidak valid";
        return false;
      }
      if (!out_.isContinuous()) {
        out_ = out_.clone();
      }
      std::vector<int64_t> shape;
      shape.reserve(static_cast<size_t>(out_.dims));
      for (int i = 0; i < out_.dims; ++i) {
        shape.push_back(static_cast<int64_t>(out_.size[i]));
      }
      if (!extract2dDims(shape, out_rows, out_cols)) {
        err_msg = "Dimensi output OpenCV DNN tidak didukung (harus [1, 4+C, N])";
        return false;
      }
      out_data = out_.ptr<float>();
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
    oss <<
      "\n[SOLUSI] OpenCV < 4.10 belum mendukung Split 2-input (opset >= 13) pada blok C2PSA YOLOv11s.\n"
        <<
      "  - Di Jetson AGX Xavier (aarch64): kompilasi TensorRT 8.5.2 FP16 via './scripts/export_yolo11s.sh engine'.\n"
        <<
      "  - Di Laptop (x86_64): gunakan TensorRT (.engine) atau pasang ONNX Runtime C++ ke /opt/onnxruntime.";
#endif
    return oss.str();
  }

  cv::dnn::Net net_;
  cv::Mat out_;
};

}  // namespace

// ============================================================================
// Yolo11Detector
// ============================================================================
Yolo11Detector::Yolo11Detector(const EngineConfig & cfg)
: cfg_(cfg), net_w_(cfg.input_width), net_h_(cfg.input_height)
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

void Yolo11Detector::appendFallbackReason(const std::string & reason)
{
  if (reason.empty()) {return;}
  if (!fallback_reason_.empty()) {fallback_reason_ += "; ";}
  fallback_reason_ += reason;
}

bool Yolo11Detector::initialize(std::string & err_msg)
{
  if (cfg_.model_path.empty()) {
    err_msg = "Parameter model_path kosong";
    return false;
  }
  if (cfg_.input_width <= 0 || cfg_.input_width % 32 != 0 ||
    cfg_.input_height <= 0 || cfg_.input_height % 32 != 0)
  {
    err_msg =
      "Parameter input_width dan input_height harus kelipatan 32 positif (misal 640x384 atau 640x640)";
    return false;
  }

  const std::string ext = fileExtLower(cfg_.model_path);
  if (ext == ".pt") {
    err_msg = "Bobot PyTorch (.pt) tidak dijalankan di runtime C++. "
      "Export satu kali dengan './scripts/export_yolo11s.sh onnx yolo11s.pt' lalu compile '.engine' lokal.";
    return false;
  }

  const int req_w = cfg_.input_width;
  const int req_h = cfg_.input_height;
  net_w_ = req_w;
  net_h_ = req_h;

  std::string chosen = toLower(cfg_.backend);
  if (chosen.empty() || chosen == "auto") {
    if (ext == ".engine" || ext == ".plan" || ext == ".trt") {
      chosen = "tensorrt";
    } else if (hasOnnxRuntimeSupport()) {
      chosen = "onnxruntime";
      if (hasTensorRtSupport()) {
        appendFallbackReason(
          "Memuat file .onnx di ONNX Runtime karena model .engine TensorRT tidak diberikan");
      }
    } else {
      chosen = "opencv";
      appendFallbackReason(
        "Memuat file .onnx di OpenCV DNN CPU (kompilasi .engine FP16 via './scripts/export_yolo11s.sh engine' untuk akselerasi GPU)");
    }
  }

  if (chosen == "tensorrt" || chosen == "trt") {
#ifdef PATROL_USE_TENSORRT
    auto trt = std::make_unique<TensorRtBackend>();
    if (!trt->load(cfg_.model_path, net_w_, net_h_, err_msg)) {
      return false;
    }
    backend_ = std::move(trt);
#else
    err_msg = "Backend TensorRT diminta tetapi binary dikompilasi tanpa TensorRT (" +
      compiledBackendsSummary() + "). Pastikan NvInfer.h / libnvinfer dan CUDA tersedia.";
    return false;
#endif
  } else if (chosen == "onnxruntime" || chosen == "ort") {
#ifdef PATROL_USE_ONNXRUNTIME
    auto ort = std::make_unique<OnnxRuntimeBackend>();
    std::string ort_fallback;
    if (!ort->load(cfg_.model_path, net_w_, net_h_, cfg_.num_threads, ort_fallback, err_msg)) {
      return false;
    }
    appendFallbackReason(ort_fallback);
    backend_ = std::move(ort);
#else
    err_msg = "Backend ONNX Runtime diminta tetapi binary dikompilasi tanpa ONNX Runtime (" +
      compiledBackendsSummary() + ").";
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

  if (net_w_ <= 0 || net_h_ <= 0) {
    err_msg = "Dimensi input model tidak valid";
    backend_.reset();
    return false;
  }
  if (net_w_ != req_w || net_h_ != req_h) {
    std::ostringstream note;
    note << "Dimensi statis model adalah " << net_w_ << "x" << net_h_
         << " (menggantikan request " << req_w << "x" << req_h << ")";
    appendFallbackReason(note.str());
  }

  auto allocateBuffers = [this]() {
      letterbox_buf_.create(net_h_, net_w_, CV_8UC3);
      letterbox_buf_.setTo(cv::Scalar(114, 114, 114));
      last_frame_w_ = 0;
      last_frame_h_ = 0;
      if (backend_->hostInputBuffer() == nullptr) {
        input_nchw_.assign(
          3ULL * static_cast<size_t>(net_w_) * static_cast<size_t>(net_h_), 0.0f);
      } else {
        input_nchw_.clear();
      }
      boxes_buf_.reserve(128);
      nms_boxes_buf_.reserve(128);
      scores_buf_.reserve(128);
      class_ids_buf_.reserve(128);
      indices_buf_.reserve(64);
      detections_buf_.reserve(64);
    };

  allocateBuffers();

  // Single-frame warmup verifies runtime graph and eliminates first-frame latency spike.
  auto runWarmup = [this](const float * & out_ptr, int & out_rows, int & out_cols,
    std::string & err) {
      cv::Mat dummy(net_h_, net_w_, CV_8UC3, cv::Scalar(114, 114, 114));
      float * in_ptr =
        backend_->hostInputBuffer() ? backend_->hostInputBuffer() : input_nchw_.data();
      preprocess(dummy, in_ptr);
      return backend_->infer(in_ptr, net_w_, net_h_, out_ptr, out_rows, out_cols, err);
    };

  const float * out_ptr = nullptr;
  int out_rows = 0;
  int out_cols = 0;
  if (!runWarmup(out_ptr, out_rows, out_cols, err_msg)) {
    // OpenCV DNN does not expose static ONNX input dims prior to forward(); retry square WxW once.
    if ((chosen == "opencv" || chosen == "opencv_dnn") && net_h_ != net_w_) {
      net_h_ = net_w_;
      allocateBuffers();
      std::string retry_err;
      if (runWarmup(out_ptr, out_rows, out_cols, retry_err)) {
        err_msg.clear();
        appendFallbackReason(
          "Model ONNX statis persegi terdeteksi pada OpenCV DNN (" +
          std::to_string(net_w_) + "x" + std::to_string(net_h_) + ")");
      } else {
        backend_.reset();
        return false;
      }
    } else {
      backend_.reset();
      return false;
    }
  }

  const int num_classes = out_rows - 4;
  if (out_ptr == nullptr || num_classes <= 0 || out_cols <= 0) {
    backend_.reset();
    err_msg = "Dimensi output model tidak valid (harus [1, 4+C, N] dengan C >= 1)";
    return false;
  }

  num_classes_ = num_classes;
  num_proposals_ = out_cols;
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

LetterboxMeta Yolo11Detector::preprocess(const cv::Mat & bgr_frame, float * dst_nchw)
{
  const int frame_w = bgr_frame.cols;
  const int frame_h = bgr_frame.rows;
  const LetterboxMeta lb = computeLetterbox(frame_w, frame_h, net_w_, net_h_);

  // Refill letterbox border only when source resolution changes.
  if (frame_w != last_frame_w_ || frame_h != last_frame_h_) {
    letterbox_buf_.setTo(cv::Scalar(114, 114, 114));
    last_frame_w_ = frame_w;
    last_frame_h_ = frame_h;
  }

  cv::Mat roi = letterbox_buf_(cv::Rect(lb.pad_x, lb.pad_y, lb.new_w, lb.new_h));
  if (lb.new_w == frame_w && lb.new_h == frame_h) {
    bgr_frame.copyTo(roi);
  } else {
    cv::resize(bgr_frame, roi, cv::Size(lb.new_w, lb.new_h), 0.0, 0.0, cv::INTER_LINEAR);
  }

  // Single-pass BGR uint8 -> planar RGB float [0..1] (auto-vectorized on ARM64 NEON / x86 AVX2).
  constexpr float kInv255 = 1.0f / 255.0f;
  const int area = net_w_ * net_h_;
  float * __restrict dst_r = dst_nchw;
  float * __restrict dst_g = dst_r + area;
  float * __restrict dst_b = dst_g + area;

  const uint8_t * __restrict src = letterbox_buf_.ptr<uint8_t>(0);
  for (int i = 0; i < area; ++i) {
    const int c = i * 3;
    dst_b[i] = static_cast<float>(src[c + 0]) * kInv255;
    dst_g[i] = static_cast<float>(src[c + 1]) * kInv255;
    dst_r[i] = static_cast<float>(src[c + 2]) * kInv255;
  }

  return lb;
}

void Yolo11Detector::postprocess(
  const float * output, int out_rows, int out_cols,
  int frame_w, int frame_h, const LetterboxMeta & lb,
  std::vector<Detection> & results)
{
  results.clear();
  const int num_classes = out_rows - 4;
  if (output == nullptr || num_classes <= 0 || out_cols <= 0 ||
    frame_w <= 0 || frame_h <= 0 || active_classes_.empty())
  {
    return;
  }

  const size_t stride = static_cast<size_t>(out_cols);
  const float * __restrict row_cx = output + 0 * stride;
  const float * __restrict row_cy = output + 1 * stride;
  const float * __restrict row_w = output + 2 * stride;
  const float * __restrict row_h = output + 3 * stride;
  const float thresh = cfg_.conf_thresh;

  boxes_buf_.clear();
  nms_boxes_buf_.clear();
  scores_buf_.clear();
  class_ids_buf_.clear();
  indices_buf_.clear();

  auto pushCandidate = [&](size_t i, int best_cls, float best_score) {
      const cv::Rect box = unletterboxRect(
        row_cx[i], row_cy[i], row_w[i], row_h[i], frame_w, frame_h, lb);
      if (box.width <= 0 || box.height <= 0) {
        return;
      }
      const int offset = best_cls * kNmsClassOffset;
      boxes_buf_.push_back(box);
      nms_boxes_buf_.emplace_back(box.x + offset, box.y + offset, box.width, box.height);
      scores_buf_.push_back(best_score);
      class_ids_buf_.push_back(best_cls);
    };

  // Fast contiguous scan for 1-class models (e.g. custom 'person' model).
  if (active_classes_.size() == 1U) {
    const int cid = active_classes_[0];
    const float * __restrict cls_row = output + static_cast<size_t>(4 + cid) * stride;
    for (size_t i = 0; i < stride; ++i) {
      const float score = cls_row[i];
      if (score >= thresh) {
        pushCandidate(i, cid, score);
      }
    }
  } else {
    for (size_t i = 0; i < stride; ++i) {
      float best_score = -1.0f;
      int best_cls = -1;
      for (int cid : active_classes_) {
        const float score = output[static_cast<size_t>(4 + cid) * stride + i];
        if (score >= thresh && score > best_score) {
          best_score = score;
          best_cls = cid;
        }
      }
      if (best_cls >= 0) {
        pushCandidate(i, best_cls, best_score);
      }
    }
  }

  if (boxes_buf_.empty()) {
    return;
  }

  cv::dnn::NMSBoxes(nms_boxes_buf_, scores_buf_, cfg_.conf_thresh, cfg_.iou_thresh, indices_buf_);
  results.reserve(indices_buf_.size());
  for (int idx : indices_buf_) {
    const size_t u = static_cast<size_t>(idx);
    const int cid = class_ids_buf_[u];
    const cv::Rect & r = boxes_buf_[u];
    results.push_back({
        cid,
        classLabel(cid),
        scores_buf_[u],
        r.x,
        r.y,
        r.x + r.width,
        r.y + r.height,
        r.x + r.width / 2,
        r.y + r.height / 2,
        r.width,
        r.height
    });
  }
}

std::vector<Detection> Yolo11Detector::detect(const cv::Mat & bgr_frame, double & infer_ms)
{
  infer_ms = 0.0;
  if (!backend_ || bgr_frame.empty()) {
    return {};
  }

  float * in_ptr = backend_->hostInputBuffer() ? backend_->hostInputBuffer() : input_nchw_.data();
  const LetterboxMeta lb = preprocess(bgr_frame, in_ptr);

  const float * out_ptr = nullptr;
  int out_rows = 0;
  int out_cols = 0;
  std::string err_msg;
  const auto t0 = std::chrono::steady_clock::now();
  const bool ok = backend_->infer(in_ptr, net_w_, net_h_, out_ptr, out_rows, out_cols, err_msg);
  const auto t1 = std::chrono::steady_clock::now();
  infer_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  if (!ok) {
    return {};
  }

  postprocess(
    out_ptr, out_rows, out_cols, bgr_frame.cols, bgr_frame.rows, lb, detections_buf_);
  return detections_buf_;
}

}  // namespace patrol_vision
