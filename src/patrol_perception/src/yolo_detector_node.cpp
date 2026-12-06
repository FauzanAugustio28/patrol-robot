// Copyright 2026 Patrol Robot Workspace
// Composable ROS 2 C++17 YOLOv11s object detector with optional ZED depth fusion (zero-copy ready).

#include <algorithm>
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

#include "patrol_perception/depth_fusion.hpp"
#include "patrol_perception/yolo11_engine.hpp"

namespace patrol_perception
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

std::string resolveAutoModelPath()
{
  namespace fs = std::filesystem;
  if (Yolo11Detector::hasTensorRtSupport() &&
    fs::exists("models/yolo11s_fp16.engine"))
  {
    return "models/yolo11s_fp16.engine";
  }
  if (fs::exists("models/yolo11s.onnx")) {
    return "models/yolo11s.onnx";
  }
  return Yolo11Detector::hasTensorRtSupport() ?
         "models/yolo11s_fp16.engine" : "models/yolo11s.onnx";
}

// Latest-frame reader: zero buffer lag on live cameras, sequential on offline video files.
class DirectCameraReader
{
public:
  DirectCameraReader() = default;
  ~DirectCameraReader() {stop();}

  DirectCameraReader(const DirectCameraReader &) = delete;
  DirectCameraReader & operator=(const DirectCameraReader &) = delete;

  bool open(const std::string & source, std::string & err_msg)
  {
    const bool is_index = isAllDigits(source);
    is_live_ = is_index || startsWith(source, "/dev/video") ||
      startsWith(source, "rtsp://") || startsWith(source, "http://") ||
      startsWith(source, "https://");

    const bool opened = is_index ? cap_.open(std::stoi(source)) : cap_.open(source);
    if (!opened || !cap_.isOpened()) {
      err_msg = "Gagal membuka sumber kamera/video: " + source;
      return false;
    }

    if (is_live_) {
      cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
      running_.store(true);
      grab_thread_ = std::thread(&DirectCameraReader::grabLoop, this);
    } else {
      running_.store(true);
    }
    return true;
  }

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
  void grabLoop()
  {
    cv::Mat frame;
    while (running_.load()) {
      if (!cap_.read(frame) || frame.empty()) {
        running_.store(false);
        cv_.notify_all();
        break;
      }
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
  std::atomic<bool> running_{false};
  std::thread grab_thread_;
  std::mutex mtx_;
  std::condition_variable cv_;
  cv::Mat latest_frame_;
  bool has_new_frame_ = false;
};

void appendDetectionsJson(
  double stamp_sec, const std::string & backend, double infer_ms, double fps,
  const std::map<std::string, int> & counts,
  const std::vector<Detection> & dets,
  const std::vector<DepthEstimate> & depths,
  const ObstacleSummary & obstacle,
  std::string & out)
{
  out.clear();
  char buf[256];
  int n = std::snprintf(
    buf, sizeof(buf),
    "{\"stamp\":%.3f,\"backend\":\"%s\",\"infer_ms\":%.2f,\"fps\":%.1f,"
    "\"obstacle\":{\"depth_available\":%s,\"action\":\"%s\",\"min_dist_m\":",
    stamp_sec, backend.c_str(), infer_ms, fps,
    obstacle.depth_available ? "true" : "false",
    obstacleActionName(obstacle.action));
  if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}

  if (obstacle.min_dist_m >= 0.0f && std::isfinite(obstacle.min_dist_m)) {
    n = std::snprintf(
      buf, sizeof(buf), "%.2f,\"speed_scale\":%.2f},\"counts\":{",
      obstacle.min_dist_m, obstacle.speed_scale);
  } else {
    n = std::snprintf(
      buf, sizeof(buf), "null,\"speed_scale\":%.2f},\"counts\":{",
      obstacle.speed_scale);
  }
  if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}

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
    const int x1 = d.box.x;
    const int y1 = d.box.y;
    const int x2 = d.box.x + d.box.width;
    const int y2 = d.box.y + d.box.height;
    n = std::snprintf(
      buf, sizeof(buf),
      "%s{\"label\":\"%s\",\"class_id\":%d,\"conf\":%.3f,\"bbox_xyxy\":[%d,%d,%d,%d]",
      first ? "" : ",", d.label.c_str(), d.class_id, d.confidence, x1, y1, x2, y2);
    if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}

    if (i < depths.size() && depths[i].valid) {
      const auto & est = depths[i];
      if (est.has_3d) {
        n = std::snprintf(
          buf, sizeof(buf), ",\"depth_m\":%.2f,\"pos_3d\":[%.2f,%.2f,%.2f]}",
          est.depth_m, est.x_m, est.y_m, est.z_m);
      } else {
        n = std::snprintf(buf, sizeof(buf), ",\"depth_m\":%.2f,\"pos_3d\":null}", est.depth_m);
      }
    } else {
      n = std::snprintf(buf, sizeof(buf), ",\"depth_m\":null,\"pos_3d\":null}");
    }
    if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}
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
    cfg.imgsz = declare_parameter<int>("imgsz", 640);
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

    max_fps_ = declare_parameter<double>("max_fps", 15.0);
    use_direct_camera_ = declare_parameter<bool>("use_direct_camera", false);
    camera_source_ = declare_parameter<std::string>("camera_source", "0");
    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
    stereo_left_ = declare_parameter<bool>("stereo_left", false);
    show_gui_ = declare_parameter<bool>("show_gui", false);

    // Optional ZED depth map fusion parameters (all overridable from YAML).
    depth_enabled_ = declare_parameter<bool>("depth_enabled", false);
    depth_topic_ = declare_parameter<std::string>(
      "depth_topic", "/zed/zed_node/depth/depth_registered");
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/zed/zed_node/rgb/camera_info");
    depth_timeout_sec_ = declare_parameter<double>("depth_timeout_sec", 0.5);
    depth_cfg_.roi_ratio = declare_parameter<double>("depth_roi_ratio", 0.30);
    depth_cfg_.min_depth_m = declare_parameter<double>("depth_min_m", 0.3);
    depth_cfg_.max_depth_m = declare_parameter<double>("depth_max_m", 20.0);
    depth_cfg_.min_valid_pixels = declare_parameter<int>("depth_min_valid_pixels", 3);
    depth_cfg_.stop_dist_m = declare_parameter<double>("obstacle_stop_dist_m", 1.2);
    depth_cfg_.slow_dist_m = declare_parameter<double>("obstacle_slow_dist_m", 3.0);
    const auto obs_param = declare_parameter<std::vector<int64_t>>(
      "obstacle_classes", std::vector<int64_t>{0, 2, 3, 5, 7, 15, 16});
    for (int64_t cid : obs_param) {
      obstacle_classes_.insert(static_cast<int>(cid));
    }

    if (!depth_cfg_.isValid() || !std::isfinite(depth_timeout_sec_) || depth_timeout_sec_ <= 0.0) {
      RCLCPP_FATAL(get_logger(), "Parameter konfigurasi depth_fusion tidak valid");
      throw std::invalid_argument("Invalid depth_fusion parameters");
    }

    if (max_fps_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "max_fps <= 0 tidak valid; menggunakan default 15.0 Hz");
      max_fps_ = 15.0;
    }
    min_frame_interval_ = std::chrono::duration<double>(1.0 / max_fps_);

    // Headless guard: never crash over SSH when $DISPLAY is unset.
    const char * display = std::getenv("DISPLAY");
    if (show_gui_ && (display == nullptr || display[0] == '\0')) {
      RCLCPP_WARN(
        get_logger(),
        "show_gui:=true tetapi $DISPLAY tidak tersedia (mode headless/SSH); GUI dinonaktifkan.");
      show_gui_ = false;
    }

    if (cfg.model_path.empty()) {
      cfg.model_path = resolveAutoModelPath();
    }

    detector_ = std::make_unique<Yolo11Detector>(cfg);
    std::string err_msg;
    if (!detector_->initialize(err_msg)) {
      RCLCPP_FATAL(get_logger(), "Inisialisasi YOLOv11s gagal: %s", err_msg.c_str());
      throw std::runtime_error(err_msg);
    }

    det_pub_ = create_publisher<std_msgs::msg::String>("/perception/detections_json", 10);
    speed_scale_pub_ = create_publisher<std_msgs::msg::Float32>(
      "/perception/obstacle_speed_scale", 10);
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/perception/debug_image", rclcpp::QoS(1));

    if (depth_enabled_) {
      depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        depth_topic_, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onDepthMsg(msg);});
      cam_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic_, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {onCameraInfoMsg(msg);});
    }

    if (use_direct_camera_) {
      if (!camera_.open(camera_source_, err_msg)) {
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

    RCLCPP_INFO(
      get_logger(),
      "YOLOv11s Ready | Backend=%s | Model=%s | Mode=%s (%s) | MaxFPS=%.1f | Depth=%s | IntraProcess=%s | Compiled=[%s]",
      detector_->backendName().c_str(), cfg.model_path.c_str(),
      use_direct_camera_ ? "DIRECT_CAMERA" : "ROS_TOPIC",
      use_direct_camera_ ? camera_source_.c_str() : image_topic_.c_str(),
      max_fps_, depth_enabled_ ? "ON" : "OFF",
      options.use_intra_process_comms() ? "ON" : "OFF",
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
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg);
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "cv_bridge depth gagal: %s", e.what());
      return;
    }
    const int t = cv_ptr->image.type();
    if (t != CV_32FC1 && t != CV_16UC1) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Format depth map tidak didukung (harus 32FC1 atau 16UC1)");
      return;
    }
    std::lock_guard<std::mutex> lock(depth_mtx_);
    latest_depth_msg_ = cv_ptr;
    latest_depth_time_ = std::chrono::steady_clock::now();
    has_depth_ = true;
  }

  void onCameraInfoMsg(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
  {
    if (msg->k[0] <= 0.0 || msg->k[4] <= 0.0) {return;}
    std::lock_guard<std::mutex> lock(depth_mtx_);
    intrinsics_.valid = true;
    intrinsics_.fx = msg->k[0];
    intrinsics_.fy = msg->k[4];
    intrinsics_.cx = msg->k[2];
    intrinsics_.cy = msg->k[5];
    intrinsics_.width = static_cast<int>(msg->width);
    intrinsics_.height = static_cast<int>(msg->height);
  }

  void onImageMsg(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    const auto now_steady = std::chrono::steady_clock::now();
    if (has_last_frame_ && (now_steady - last_frame_time_) < min_frame_interval_) {
      return;  // Rate throttle before cv_bridge conversion & inference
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
    const cv::Mat & raw_bgr, const std_msgs::msg::Header & header,
    std::chrono::steady_clock::time_point now_steady)
  {
    if (raw_bgr.empty()) {
      return;
    }

    if (has_last_frame_) {
      const double dt = std::chrono::duration<double>(now_steady - last_frame_time_).count();
      const double inst_fps = 1.0 / std::max(dt, 1e-6);
      ema_fps_ = (ema_fps_ == 0.0) ? inst_fps : (0.85 * ema_fps_ + 0.15 * inst_fps);
    }
    last_frame_time_ = now_steady;
    has_last_frame_ = true;

    const cv::Mat frame = (stereo_left_ && raw_bgr.cols >= 2) ?
      raw_bgr(cv::Rect(0, 0, raw_bgr.cols / 2, raw_bgr.rows)) : raw_bgr;

    double infer_ms = 0.0;
    const auto dets = detector_->detect(frame, infer_ms);

    // Optional ZED depth map fusion (30% center ROI median, safe fallback when unavailable/NaN).
    cv_bridge::CvImageConstPtr depth_ptr;
    CameraIntrinsics intr{};
    bool depth_available = false;
    if (depth_enabled_) {
      std::lock_guard<std::mutex> lock(depth_mtx_);
      if (has_depth_ && latest_depth_msg_ &&
        std::chrono::duration<double>(now_steady - latest_depth_time_).count() <=
        depth_timeout_sec_)
      {
        depth_ptr = latest_depth_msg_;
        intr = intrinsics_;
        depth_available = !depth_ptr->image.empty();
      }
    }

    depths_buf_.clear();
    obstacle_dists_buf_.clear();
    if (depth_available && !dets.empty()) {
      depths_buf_.reserve(dets.size());
      for (const auto & d : dets) {
        const auto est = extractMedianCenterRoiDepth(
          depth_ptr->image, d.box, frame.cols, frame.rows, depth_cfg_, intr, depth_scratch_);
        depths_buf_.push_back(est);
        if (est.valid &&
          (obstacle_classes_.empty() || obstacle_classes_.count(d.class_id) > 0U))
        {
          obstacle_dists_buf_.push_back(est.range_3d_m);
        }
      }
    }
    const auto obstacle = evaluateObstacleZone(obstacle_dists_buf_, depth_available, depth_cfg_);

    std::map<std::string, int> counts;
    for (const auto & d : dets) {
      counts[d.label]++;
    }

    const rclcpp::Time stamp(header.stamp);
    const double stamp_sec = (stamp.nanoseconds() > 0) ?
      stamp.seconds() : get_clock()->now().seconds();
    const std::string backend = detector_->backendName();

    auto json_msg = std::make_unique<std_msgs::msg::String>();
    json_msg->data.reserve(1024);
    appendDetectionsJson(
      stamp_sec, backend, infer_ms, ema_fps_, counts, dets, depths_buf_, obstacle, json_msg->data);
    det_pub_->publish(std::move(json_msg));

    auto scale_msg = std::make_unique<std_msgs::msg::Float32>();
    scale_msg->data = obstacle.speed_scale;
    speed_scale_pub_->publish(std::move(scale_msg));

    std::string summary;
    for (const auto & [label, cnt] : counts) {
      if (!summary.empty()) {summary += ", ";}
      summary += std::to_string(cnt) + " " + label;
    }
    if (summary.empty()) {summary = "None";}

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "%.1f FPS | %.1f ms | %s | %s | obs=%s (scale=%.2f)",
      ema_fps_, infer_ms, backend.c_str(), summary.c_str(),
      obstacleActionName(obstacle.action), obstacle.speed_scale);

    // Lazy visualization: draw and publish debug image only when requested.
    const bool need_debug_pub = debug_pub_->get_subscription_count() > 0;
    if (!need_debug_pub && !show_gui_) {
      return;
    }

    cv::Mat vis = frame.clone();
    for (size_t i = 0; i < dets.size(); ++i) {
      const auto & d = dets[i];
      const cv::Scalar color = classColor(d.class_id);
      cv::rectangle(vis, d.box, color, 2);
      char tag[96];
      if (i < depths_buf_.size() && depths_buf_[i].valid) {
        std::snprintf(
          tag, sizeof(tag), "%s %.2f | %.2fm",
          d.label.c_str(), d.confidence, depths_buf_[i].depth_m);
      } else {
        std::snprintf(tag, sizeof(tag), "%s %.2f", d.label.c_str(), d.confidence);
      }
      cv::putText(
        vis, tag, cv::Point(d.box.x, std::max(d.box.y - 6, 46)),
        cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
    }

    char hud[224];
    std::snprintf(
      hud, sizeof(hud), "%.1f FPS | %.1f ms | %s | %s | %s",
      ema_fps_, infer_ms, backend.c_str(), summary.c_str(), obstacleActionName(obstacle.action));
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
      cv::imshow("YOLOv11s Patrol Perception", vis);
      const int key = cv::waitKey(1) & 0xFF;
      if (key == 'q' || key == 27) {
        rclcpp::shutdown();
      }
    }
  }

  std::unique_ptr<Yolo11Detector> detector_;
  DirectCameraReader camera_;

  double max_fps_ = 15.0;
  std::chrono::duration<double> min_frame_interval_{1.0 / 15.0};
  bool use_direct_camera_ = false;
  std::string camera_source_;
  std::string image_topic_;
  bool stereo_left_ = false;
  bool show_gui_ = false;

  bool depth_enabled_ = false;
  std::string depth_topic_;
  std::string camera_info_topic_;
  double depth_timeout_sec_ = 0.5;
  DepthFusionConfig depth_cfg_{};
  std::set<int> obstacle_classes_;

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

}  // namespace patrol_perception

RCLCPP_COMPONENTS_REGISTER_NODE(patrol_perception::YoloDetectorNode)
