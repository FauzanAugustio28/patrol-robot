// Copyright 2026 Patrol Robot Workspace
// Composable ROS 2 C++17 YOLOv11s object detector (ZED 2i/2 zero-copy RGB+Depth & USB UVC V4L2).

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

#include "patrol_vision/depth_fusion.hpp"
#include "patrol_vision/yolo11_engine.hpp"

namespace patrol_vision
{
namespace
{

bool isAllDigits(const std::string & s) noexcept
{
  return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) {
             return std::isdigit(c) != 0;
           });
}

bool startsWith(const std::string & s, const char * prefix) noexcept
{
  return s.rfind(prefix, 0) == 0;
}

cv::Scalar classColor(int class_id) noexcept
{
  switch (class_id) {
    case 0: return cv::Scalar(0, 255, 0);      // person
    case 2: return cv::Scalar(255, 180, 0);    // car
    case 3: return cv::Scalar(0, 200, 255);    // motorcycle
    case 5: return cv::Scalar(255, 100, 100);  // bus
    case 7: return cv::Scalar(200, 100, 255);  // truck
    case 15: return cv::Scalar(255, 200, 200); // cat
    case 16: return cv::Scalar(0, 255, 255);   // dog
    default: return cv::Scalar(0, 220, 180);
  }
}

// Searches ./models and parent workspace directories without hardcoded user paths.
std::filesystem::path locateModelsDir()
{
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::path cur = fs::current_path(ec);
  for (int depth = 0; !ec && !cur.empty() && depth < 5; ++depth) {
    const fs::path candidate = cur / "models";
    if (fs::is_directory(candidate, ec)) {
      return (depth == 0) ? fs::path("models") : candidate;
    }
    const fs::path parent = cur.parent_path();
    if (parent == cur) {break;}
    cur = parent;
  }
  return fs::path("models");
}

std::string resolveAutoModelPath(std::string & fallback_note)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  const fs::path models_dir = locateModelsDir();

  constexpr std::array<const char *, 3> kEngineCandidates = {
    "yolo11s_640x384_fp16.engine",
    "yolo11s_fp16.engine",
    "yolo11s.engine"
  };
  constexpr std::array<const char *, 2> kOnnxCandidates = {
    "yolo11s_640x384.onnx",
    "yolo11s.onnx"
  };

  if (Yolo11Detector::hasTensorRtSupport()) {
    for (const char * name : kEngineCandidates) {
      const fs::path p = models_dir / name;
      if (fs::exists(p, ec)) {
        return p.string();
      }
    }
  }

  for (const char * name : kOnnxCandidates) {
    const fs::path p = models_dir / name;
    if (fs::exists(p, ec)) {
      if (Yolo11Detector::hasTensorRtSupport()) {
        fallback_note = "TensorRT tersedia tetapi file .engine FP16 belum ada di " +
          models_dir.string() + " (jalankan './scripts/export_yolo11s.sh engine'); fallback ke " +
          p.string();
      }
      return p.string();
    }
  }

  return (models_dir / (Yolo11Detector::hasTensorRtSupport() ?
         "yolo11s_640x384_fp16.engine" : "yolo11s_640x384.onnx")).string();
}

struct CaptureSpec
{
  int width = 640;
  int height = 480;
  double fps = 30.0;
};

// Latest-frame reader: zero buffer lag on live UVC/V4L2 cameras, sequential on offline video files.
class DirectCameraReader
{
public:
  DirectCameraReader() = default;
  ~DirectCameraReader() {stop();}

  DirectCameraReader(const DirectCameraReader &) = delete;
  DirectCameraReader & operator=(const DirectCameraReader &) = delete;

  bool open(const std::string & source, const CaptureSpec & spec, std::string & err_msg)
  {
    const bool is_index = isAllDigits(source);
    const bool is_v4l2 = is_index || startsWith(source, "/dev/video");
    is_live_ = is_v4l2 || startsWith(source, "rtsp://") ||
      startsWith(source, "http://") || startsWith(source, "https://");

    auto openApi = [&](int api) {
        return is_index ? cap_.open(std::stoi(source), api) : cap_.open(source, api);
      };
    auto applyV4l2Props = [&](bool request_mjpg) {
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
        if (request_mjpg) {
          cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        }
        if (spec.width > 0) {cap_.set(cv::CAP_PROP_FRAME_WIDTH, spec.width);}
        if (spec.height > 0) {cap_.set(cv::CAP_PROP_FRAME_HEIGHT, spec.height);}
        if (spec.fps > 0.0) {cap_.set(cv::CAP_PROP_FPS, spec.fps);}
      };

    bool opened = false;
    if (is_v4l2) {
      // Try V4L2 + MJPEG first for minimal USB bandwidth/latency; gracefully fall back if rejected.
      if (openApi(cv::CAP_V4L2)) {
        applyV4l2Props(true);
        if (cap_.grab()) {
          opened = true;
        } else {
          cap_.release();
          if (openApi(cv::CAP_V4L2)) {
            applyV4l2Props(false);
            opened = cap_.grab();
          }
        }
      }
      if (!opened) {
        cap_.release();
        if (openApi(cv::CAP_ANY)) {
          applyV4l2Props(false);
          opened = cap_.isOpened();
        }
      }
    } else {
      opened = cap_.open(source);
      if (opened && is_live_) {
        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
      }
    }

    if (!opened || !cap_.isOpened()) {
      err_msg = "Gagal membuka sumber kamera/video: " + source;
      return false;
    }

    stream_info_ = formatStreamInfo();
    running_.store(true);
    if (is_live_) {
      grab_thread_ = std::thread(&DirectCameraReader::grabLoop, this);
    }
    return true;
  }

  const std::string & streamInfo() const noexcept {return stream_info_;}

  bool read(cv::Mat & out_frame, bool & eof)
  {
    eof = false;
    if (!is_live_) {
      if (!cap_.read(out_frame) || out_frame.empty()) {
        eof = true;
        return false;
      }
      return true;
    }

    std::unique_lock<std::mutex> lock(mtx_);
    if (!has_new_frame_) {
      cv_.wait_for(lock, std::chrono::milliseconds(50), [this]() {
          return has_new_frame_ || !running_.load();
        });
    }
    if (!has_new_frame_) {
      eof = !running_.load();
      return false;
    }
    std::swap(out_frame, latest_frame_);
    has_new_frame_ = false;
    return !out_frame.empty();
  }

  void stop()
  {
    running_.store(false);
    cv_.notify_all();
    if (grab_thread_.joinable()) {
      grab_thread_.join();
    }
    if (cap_.isOpened()) {
      cap_.release();
    }
  }

private:
  std::string formatStreamInfo()
  {
    const int w = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
    const int h = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    const double fps = cap_.get(cv::CAP_PROP_FPS);
    const int fourcc = static_cast<int>(cap_.get(cv::CAP_PROP_FOURCC));
    char fc[5] = {
      static_cast<char>(fourcc & 0xFF),
      static_cast<char>((fourcc >> 8) & 0xFF),
      static_cast<char>((fourcc >> 16) & 0xFF),
      static_cast<char>((fourcc >> 24) & 0xFF),
      '\0'
    };
    const bool printable = std::all_of(fc, fc + 4, [](char c) {
          return std::isprint(static_cast<unsigned char>(c)) != 0;
      });
    char buf[64];
    std::snprintf(
      buf, sizeof(buf), "%dx%d@%.1f %s",
      w, h, fps > 0.0 ? fps : 0.0, printable ? fc : "AUTO");
    return buf;
  }

  void grabLoop()
  {
    constexpr int kMaxConsecutiveFailures = 10;
    int fail_count = 0;
    cv::Mat frame;
    while (running_.load()) {
      if (!cap_.read(frame) || frame.empty()) {
        if (++fail_count >= kMaxConsecutiveFailures) {
          running_.store(false);
          cv_.notify_all();
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      fail_count = 0;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        std::swap(latest_frame_, frame);
        has_new_frame_ = true;
      }
      cv_.notify_one();
    }
  }

  cv::VideoCapture cap_;
  bool is_live_ = false;
  std::string stream_info_;
  std::atomic<bool> running_{false};
  std::thread grab_thread_;
  std::mutex mtx_;
  std::condition_variable cv_;
  cv::Mat latest_frame_;
  bool has_new_frame_ = false;
};

void appendDetectionsJson(
  double stamp_sec, const std::string & backend, double infer_ms, double fps,
  int frame_w, int frame_h, bool include_depth,
  const std::map<std::string, int> & counts,
  const std::vector<Detection> & dets,
  const std::vector<DepthEstimate> & depths,
  const ObstacleSummary & obstacle,
  std::string & out)
{
  out.clear();
  char buf[320];
  int n = std::snprintf(
    buf, sizeof(buf),
    "{\"stamp\":%.3f,\"backend\":\"%s\",\"infer_ms\":%.2f,\"fps\":%.1f,"
    "\"frame_width\":%d,\"frame_height\":%d,",
    stamp_sec, backend.c_str(), infer_ms, fps, frame_w, frame_h);
  if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}

  if (include_depth) {
    n = std::snprintf(
      buf, sizeof(buf),
      "\"obstacle\":{\"depth_available\":%s,\"action\":\"%s\",\"min_dist_m\":",
      obstacle.depth_available ? "true" : "false", obstacleActionName(obstacle.action));
    if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}
    if (obstacle.min_dist_m >= 0.0f && std::isfinite(obstacle.min_dist_m)) {
      n = std::snprintf(
        buf, sizeof(buf), "%.2f,\"speed_scale\":%.2f},",
        obstacle.min_dist_m, obstacle.speed_scale);
    } else {
      n = std::snprintf(buf, sizeof(buf), "null,\"speed_scale\":%.2f},", obstacle.speed_scale);
    }
    if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}
  }

  out.append("\"counts\":{");
  bool first = true;
  for (const auto & [label, count] : counts) {
    n = std::snprintf(buf, sizeof(buf), "%s\"%s\":%d", first ? "" : ",", label.c_str(), count);
    if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}
    first = false;
  }
  out.append("},\"detections\":[");

  first = true;
  for (size_t i = 0; i < dets.size(); ++i) {
    const auto & d = dets[i];
    n = std::snprintf(
      buf, sizeof(buf),
      "%s{\"class_id\":%d,\"label\":\"%s\",\"confidence\":%.3f,"
      "\"x1\":%d,\"y1\":%d,\"x2\":%d,\"y2\":%d,"
      "\"x_center\":%d,\"y_center\":%d,\"width\":%d,\"height\":%d",
      first ? "" : ",", d.class_id, d.label.c_str(), d.confidence,
      d.x1, d.y1, d.x2, d.y2, d.x_center, d.y_center, d.width, d.height);
    if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}
    if (include_depth && i < depths.size() && depths[i].valid) {
      if (depths[i].has_3d) {
        n = std::snprintf(
          buf, sizeof(buf),
          ",\"depth_m\":%.2f,\"x_m\":%.2f,\"y_m\":%.2f,\"z_m\":%.2f,\"range_3d_m\":%.2f}",
          depths[i].depth_m, depths[i].x_m, depths[i].y_m, depths[i].z_m, depths[i].range_3d_m);
      } else {
        n = std::snprintf(
          buf, sizeof(buf), ",\"depth_m\":%.2f,\"range_3d_m\":%.2f}",
          depths[i].depth_m, depths[i].range_3d_m);
      }
      if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}
    } else {
      out.push_back('}');
    }
    first = false;
  }
  out.append("]}");
}

}  // namespace

class YoloDetectorNode : public rclcpp::Node
{
public:
  explicit YoloDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("yolo_detector_node", options)
  {
    EngineConfig cfg;
    cfg.model_path = declare_parameter<std::string>("model_path", "");
    cfg.backend = declare_parameter<std::string>("backend", "auto");
    cfg.input_width = declare_parameter<int>("input_width", 640);
    cfg.input_height = declare_parameter<int>("input_height", 384);
    const int legacy_imgsz = declare_parameter<int>("imgsz", 0);
    if (legacy_imgsz > 0) {
      cfg.input_width = legacy_imgsz;
      cfg.input_height = legacy_imgsz;
    }
    cfg.conf_thresh = static_cast<float>(declare_parameter<double>("conf_thresh", 0.45));
    cfg.iou_thresh = static_cast<float>(declare_parameter<double>("iou_thresh", 0.45));
    cfg.num_threads = declare_parameter<int>("num_threads", 0);

    const auto target_param = declare_parameter<std::vector<int64_t>>(
      "target_classes", std::vector<int64_t>{0, 2, 3, 5, 7, 15, 16});
    cfg.target_classes.clear();
    cfg.target_classes.reserve(target_param.size());
    for (int64_t cid : target_param) {
      cfg.target_classes.push_back(static_cast<int>(cid));
    }

    max_fps_ = declare_parameter<double>("max_fps", 30.0);
    use_direct_camera_ = declare_parameter<bool>("use_direct_camera", true);
    camera_source_ = declare_parameter<std::string>("camera_source", "0");
    capture_spec_.width = declare_parameter<int>("camera_width", 640);
    capture_spec_.height = declare_parameter<int>("camera_height", 480);
    capture_spec_.fps = declare_parameter<double>("camera_fps", 30.0);
    stereo_left_ = declare_parameter<bool>("stereo_left", false);
    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
    depth_enabled_ = declare_parameter<bool>("depth_enabled", false);
    depth_topic_ = declare_parameter<std::string>(
      "depth_topic", "/zed/zed_node/depth/depth_registered");
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/zed/zed_node/rgb/color/rect/camera_info");
    depth_timeout_sec_ = declare_parameter<double>("depth_timeout_sec", 0.5);
    depth_cfg_.roi_ratio = declare_parameter<double>("depth_roi_ratio", 0.30);
    depth_cfg_.min_depth_m = declare_parameter<double>("min_depth_m", 0.3);
    depth_cfg_.max_depth_m = declare_parameter<double>("max_depth_m", 20.0);
    depth_cfg_.stop_dist_m = declare_parameter<double>("obstacle_stop_dist_m", 1.2);
    depth_cfg_.slow_dist_m = declare_parameter<double>("obstacle_slow_dist_m", 3.0);
    const auto obs_param = declare_parameter<std::vector<int64_t>>(
      "obstacle_classes", std::vector<int64_t>{0, 2, 3, 5, 7});
    for (int64_t cid : obs_param) {
      obstacle_classes_.insert(static_cast<int>(cid));
    }
    show_gui_ = declare_parameter<bool>("show_gui", false);

    if (depth_enabled_ && (!depth_cfg_.isValid() || depth_timeout_sec_ <= 0.0)) {
      RCLCPP_FATAL(get_logger(), "Parameter konfigurasi depth fusion tidak valid");
      throw std::invalid_argument("Invalid depth fusion parameters");
    }
    depth_scratch_.reserve(1024);
    depths_buf_.reserve(32);
    obstacle_dists_buf_.reserve(32);

    if (max_fps_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "max_fps <= 0 tidak valid; menggunakan default 30.0 Hz");
      max_fps_ = 30.0;
    }
    min_frame_interval_ = std::chrono::duration<double>(1.0 / max_fps_);
    // 10% jitter margin prevents 30 Hz camera callback jitter from dropping every 2nd frame to 15 Hz.
    topic_throttle_interval_ = std::chrono::duration<double>(0.90 / max_fps_);

    // Headless guard: never crash over SSH when $DISPLAY is unset.
    const char * display = std::getenv("DISPLAY");
    if (show_gui_ && (display == nullptr || display[0] == '\0')) {
      RCLCPP_WARN(
        get_logger(),
        "show_gui:=true tetapi $DISPLAY tidak tersedia (mode headless/SSH); GUI dinonaktifkan.");
      show_gui_ = false;
    }

    std::string resolve_fallback;
    if (cfg.model_path.empty()) {
      cfg.model_path = resolveAutoModelPath(resolve_fallback);
    }

    detector_ = std::make_unique<Yolo11Detector>(cfg);
    detector_->appendFallbackReason(resolve_fallback);
    std::string err_msg;
    if (!detector_->initialize(err_msg)) {
      RCLCPP_FATAL(get_logger(), "Inisialisasi YOLOv11s gagal: %s", err_msg.c_str());
      throw std::runtime_error(err_msg);
    }

    // Prune out-of-range COCO obstacle class IDs and explicitly warn on single-class models.
    for (auto it = obstacle_classes_.begin(); it != obstacle_classes_.end(); ) {
      if (*it < 0 || *it >= detector_->numClasses()) {
        it = obstacle_classes_.erase(it);
      } else {
        ++it;
      }
    }
    if (depth_enabled_ && detector_->numClasses() == 1) {
      RCLCPP_WARN(
        get_logger(),
        "Model aktif hanya memiliki 1 kelas ('%s'): /perception/obstacle_speed_scale HANYA "
        "merespons deteksi '%s' dan TIDAK mendeteksi rintangan statis/non-manusia.",
        Yolo11Detector::classLabel(0).c_str(), Yolo11Detector::classLabel(0).c_str());
    }

    if (!detector_->fallbackReason().empty()) {
      RCLCPP_WARN(get_logger(), "Catatan runtime/fallback: %s",
          detector_->fallbackReason().c_str());
    }

    det_pub_ = create_publisher<std_msgs::msg::String>("/perception/detections_json", 10);
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/perception/debug_image", rclcpp::QoS(1));
    if (depth_enabled_) {
      speed_scale_pub_ = create_publisher<std_msgs::msg::Float32>(
        "/perception/obstacle_speed_scale", 10);
      depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        depth_topic_, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onDepthMsg(msg);});
      cam_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic_, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {onCameraInfoMsg(msg);});
    }

    if (use_direct_camera_) {
      if (!camera_.open(camera_source_, capture_spec_, err_msg)) {
        RCLCPP_FATAL(get_logger(), "%s", err_msg.c_str());
        throw std::runtime_error(err_msg);
      }
      const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(min_frame_interval_);
      timer_ = create_wall_timer(period, [this]() {onCameraTick();});
    } else {
      image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onImageMsg(msg);});
    }

    const std::string source_desc = use_direct_camera_ ?
      (camera_source_ + " [" + camera_.streamInfo() + "]" +
      (stereo_left_ ? " stereo_left" : "")) : image_topic_;

    RCLCPP_INFO(
      get_logger(),
      "YOLOv11s Ready | Backend=%s | Model=%s | Input=%dx%d | Output=[1, %d, %d] (%d cls) | "
      "Mode=%s (%s) | Depth=%s | MaxFPS=%.1f | IntraProcess=%s | Fallback=%s | Compiled=[%s]",
      detector_->backendName().c_str(), cfg.model_path.c_str(),
      detector_->inputWidth(), detector_->inputHeight(),
      4 + detector_->numClasses(), detector_->numProposals(), detector_->numClasses(),
      use_direct_camera_ ? "DIRECT_CAMERA" : "ROS_TOPIC",
      source_desc.c_str(), depth_enabled_ ? "ON" : "OFF", max_fps_,
      options.use_intra_process_comms() ? "ON" : "OFF",
      detector_->fallbackReason().empty() ? "NONE" : "ACTIVE",
      Yolo11Detector::compiledBackendsSummary().c_str());
  }

  ~YoloDetectorNode() override
  {
    camera_.stop();
    if (show_gui_) {
      cv::destroyAllWindows();
    }
  }

private:
  void onDepthMsg(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImageConstPtr depth_ptr;
    try {
      // Zero-copy share preserving native CV_32FC1 (meters) or CV_16UC1 (mm) depth map.
      depth_ptr = cv_bridge::toCvShare(msg);
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "cv_bridge depth share gagal: %s", e.what());
      return;
    }
    const auto now_steady = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(depth_mtx_);
    latest_depth_msg_ = std::move(depth_ptr);
    latest_depth_time_ = now_steady;
    has_depth_ = true;
  }

  void onCameraInfoMsg(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
  {
    const double fx = msg->k[0];
    const double fy = msg->k[4];
    const double cx = msg->k[2];
    const double cy = msg->k[5];
    if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0.0 || fy <= 0.0) {return;}
    std::lock_guard<std::mutex> lock(depth_mtx_);
    intrinsics_ = {
      true, fx, fy, cx, cy, static_cast<int>(msg->width), static_cast<int>(msg->height)};
  }

  void onImageMsg(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    const auto now_steady = std::chrono::steady_clock::now();
    if (has_last_frame_ && (now_steady - last_frame_time_) < topic_throttle_interval_) {
      return;
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "cv_bridge konversi gagal: %s", e.what());
      return;
    }

    processFrame(cv_ptr->image, msg->header, now_steady);
  }

  void onCameraTick()
  {
    cv::Mat frame;
    bool eof = false;
    if (!camera_.read(frame, eof)) {
      if (eof) {
        RCLCPP_INFO(get_logger(), "Stream kamera/video selesai (EOF), menghentikan node.");
        rclcpp::shutdown();
      }
      return;
    }

    std_msgs::msg::Header header;
    header.stamp = get_clock()->now();
    header.frame_id = "camera_link";
    processFrame(frame, header, std::chrono::steady_clock::now());
  }

  void processFrame(
    const cv::Mat & raw_frame, const std_msgs::msg::Header & header,
    std::chrono::steady_clock::time_point now_steady)
  {
    if (raw_frame.empty()) {
      return;
    }
    // Zero-copy left-lens ROI view when using raw ZED side-by-side stereo UVC stream.
    const cv::Mat frame = (stereo_left_ && raw_frame.cols >= 2) ?
      raw_frame(cv::Rect(0, 0, raw_frame.cols / 2, raw_frame.rows)) : raw_frame;

    if (has_last_frame_) {
      const double dt = std::chrono::duration<double>(now_steady - last_frame_time_).count();
      const double inst_fps = 1.0 / std::max(dt, 1e-6);
      ema_fps_ = (ema_fps_ == 0.0) ? inst_fps : (0.85 * ema_fps_ + 0.15 * inst_fps);
    }
    last_frame_time_ = now_steady;
    has_last_frame_ = true;

    double infer_ms = 0.0;
    const auto dets = detector_->detect(frame, infer_ms);

    std::map<std::string, int> counts;
    for (const auto & d : dets) {
      counts[d.label]++;
    }

    ObstacleSummary obstacle{};
    depths_buf_.clear();
    if (depth_enabled_) {
      cv_bridge::CvImageConstPtr depth_ptr;
      CameraIntrinsics intr{};
      bool depth_fresh = false;
      {
        std::lock_guard<std::mutex> lock(depth_mtx_);
        if (has_depth_ && latest_depth_msg_ && !latest_depth_msg_->image.empty()) {
          const double age_s =
            std::chrono::duration<double>(now_steady - latest_depth_time_).count();
          if (age_s >= 0.0 && age_s <= depth_timeout_sec_) {
            depth_ptr = latest_depth_msg_;
            intr = intrinsics_;
            depth_fresh = true;
          }
        }
      }

      obstacle_dists_buf_.clear();
      if (depth_fresh) {
        depths_buf_.resize(dets.size());
        for (size_t i = 0; i < dets.size(); ++i) {
          depths_buf_[i] = extractMedianCenterRoiDepth(
            depth_ptr->image, dets[i].rect(), frame.cols, frame.rows,
            depth_cfg_, intr, depth_scratch_);
          if (depths_buf_[i].valid &&
            (obstacle_classes_.empty() || obstacle_classes_.count(dets[i].class_id) > 0U))
          {
            obstacle_dists_buf_.push_back(depths_buf_[i].depth_m);
          }
        }
      }
      obstacle = evaluateObstacleZone(obstacle_dists_buf_, depth_fresh, depth_cfg_);
      auto scale_msg = std::make_unique<std_msgs::msg::Float32>();
      scale_msg->data = obstacle.speed_scale;
      speed_scale_pub_->publish(std::move(scale_msg));
    }

    const rclcpp::Time stamp(header.stamp);
    const double stamp_sec = (stamp.nanoseconds() > 0) ?
      stamp.seconds() : get_clock()->now().seconds();
    const std::string backend = detector_->backendName();

    auto json_msg = std::make_unique<std_msgs::msg::String>();
    json_msg->data.reserve(1024);
    appendDetectionsJson(
      stamp_sec, backend, infer_ms, ema_fps_, frame.cols, frame.rows,
      depth_enabled_, counts, dets, depths_buf_, obstacle, json_msg->data);
    det_pub_->publish(std::move(json_msg));

    std::string summary;
    for (const auto & [label, cnt] : counts) {
      if (!summary.empty()) {summary += ", ";}
      summary += std::to_string(cnt) + " " + label;
    }
    if (summary.empty()) {summary = "None";}

    if (depth_enabled_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "%.1f FPS | %.1f ms | %s (%dx%d) | %s | obs=%s (scale=%.2f)",
        ema_fps_, infer_ms, backend.c_str(),
        detector_->inputWidth(), detector_->inputHeight(),
        summary.c_str(), obstacleActionName(obstacle.action), obstacle.speed_scale);
    } else {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "%.1f FPS | %.1f ms | %s (%dx%d) | %s",
        ema_fps_, infer_ms, backend.c_str(),
        detector_->inputWidth(), detector_->inputHeight(),
        summary.c_str());
    }

    // Lazy visualization: draw and publish debug image only when subscribed or local GUI active.
    const bool need_debug_pub = debug_pub_->get_subscription_count() > 0;
    if (!need_debug_pub && !show_gui_) {
      return;
    }

    cv::Mat vis = frame.clone();
    for (size_t i = 0; i < dets.size(); ++i) {
      const auto & d = dets[i];
      const cv::Scalar color = classColor(d.class_id);
      cv::rectangle(vis, d.rect(), color, 2);
      char tag[96];
      if (i < depths_buf_.size() && depths_buf_[i].valid) {
        std::snprintf(
          tag, sizeof(tag), "%s %.2f | %.2fm",
          d.label.c_str(), d.confidence, depths_buf_[i].depth_m);
      } else {
        std::snprintf(tag, sizeof(tag), "%s %.2f", d.label.c_str(), d.confidence);
      }
      cv::putText(
        vis, tag, cv::Point(d.x1, std::max(d.y1 - 6, 46)),
        cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
    }

    char hud[224];
    if (depth_enabled_) {
      std::snprintf(
        hud, sizeof(hud), "%.1f FPS | %.1f ms | %s | %s | %s",
        ema_fps_, infer_ms, backend.c_str(), summary.c_str(),
        obstacleActionName(obstacle.action));
    } else {
      std::snprintf(
        hud, sizeof(hud), "%.1f FPS | %.1f ms | %s | %s",
        ema_fps_, infer_ms, backend.c_str(), summary.c_str());
    }
    cv::rectangle(vis, cv::Point(0, 0), cv::Point(vis.cols, 34), cv::Scalar(15, 15, 15), -1);
    cv::putText(
      vis, hud, cv::Point(10, 24),
      cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);

    if (need_debug_pub) {
      auto img_msg = std::make_unique<sensor_msgs::msg::Image>();
      cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, vis).toImageMsg(*img_msg);
      debug_pub_->publish(std::move(img_msg));
    }
    if (show_gui_) {
      cv::imshow("YOLOv11s Patrol Vision", vis);
      const int key = cv::waitKey(1) & 0xFF;
      if (key == 'q' || key == 27) {
        rclcpp::shutdown();
      }
    }
  }

  std::unique_ptr<Yolo11Detector> detector_;
  DirectCameraReader camera_;

  double max_fps_ = 30.0;
  std::chrono::duration<double> min_frame_interval_{1.0 / 30.0};
  std::chrono::duration<double> topic_throttle_interval_{0.90 / 30.0};
  bool use_direct_camera_ = true;
  std::string camera_source_;
  CaptureSpec capture_spec_{};
  bool stereo_left_ = false;
  std::string image_topic_;
  bool depth_enabled_ = false;
  std::string depth_topic_;
  std::string camera_info_topic_;
  double depth_timeout_sec_ = 0.5;
  DepthFusionConfig depth_cfg_{};
  std::set<int> obstacle_classes_;
  bool show_gui_ = false;

  std::mutex depth_mtx_;
  cv_bridge::CvImageConstPtr latest_depth_msg_;
  std::chrono::steady_clock::time_point latest_depth_time_{};
  bool has_depth_ = false;
  CameraIntrinsics intrinsics_{};
  std::vector<float> depth_scratch_;
  std::vector<DepthEstimate> depths_buf_;
  std::vector<float> obstacle_dists_buf_;

  bool has_last_frame_ = false;
  std::chrono::steady_clock::time_point last_frame_time_;
  double ema_fps_ = 0.0;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr det_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr speed_scale_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace patrol_vision

RCLCPP_COMPONENTS_REGISTER_NODE(patrol_vision::YoloDetectorNode)
