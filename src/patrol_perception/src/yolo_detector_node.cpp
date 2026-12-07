// Copyright 2026 Patrol Robot Workspace
// Composable ROS 2 C++17 YOLOv11s 2D RGB object detector for USB UVC cameras & ROS Image topics.

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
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
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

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
    if (is_live_) {
      running_.store(true);
      grab_thread_ = std::thread(&DirectCameraReader::grabLoop, this);
    } else {
      running_.store(true);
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
  int frame_w, int frame_h,
  const std::map<std::string, int> & counts,
  const std::vector<Detection> & dets,
  std::string & out)
{
  out.clear();
  char buf[256];
  int n = std::snprintf(
    buf, sizeof(buf),
    "{\"stamp\":%.3f,\"backend\":\"%s\",\"infer_ms\":%.2f,\"fps\":%.1f,"
    "\"frame_width\":%d,\"frame_height\":%d,\"counts\":{",
    stamp_sec, backend.c_str(), infer_ms, fps, frame_w, frame_h);
  if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}

  bool first = true;
  for (const auto & [label, count] : counts) {
    n = std::snprintf(buf, sizeof(buf), "%s\"%s\":%d", first ? "" : ",", label.c_str(), count);
    if (n > 0) {out.append(buf, static_cast<size_t>(std::min<int>(n, sizeof(buf) - 1)));}
    first = false;
  }
  out.append("},\"detections\":[");

  first = true;
  for (const auto & d : dets) {
    n = std::snprintf(
      buf, sizeof(buf),
      "%s{\"class_id\":%d,\"label\":\"%s\",\"confidence\":%.3f,"
      "\"x1\":%d,\"y1\":%d,\"x2\":%d,\"y2\":%d,"
      "\"x_center\":%d,\"y_center\":%d,\"width\":%d,\"height\":%d}",
      first ? "" : ",", d.class_id, d.label.c_str(), d.confidence,
      d.x1, d.y1, d.x2, d.y2, d.x_center, d.y_center, d.width, d.height);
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
    use_direct_camera_ = declare_parameter<bool>("use_direct_camera", true);
    camera_source_ = declare_parameter<std::string>("camera_source", "0");
    capture_spec_.width = declare_parameter<int>("camera_width", 640);
    capture_spec_.height = declare_parameter<int>("camera_height", 480);
    capture_spec_.fps = declare_parameter<double>("camera_fps", 30.0);
    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
    show_gui_ = declare_parameter<bool>("show_gui", false);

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
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/perception/debug_image", rclcpp::QoS(1));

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
      (camera_source_ + " [" + camera_.streamInfo() + "]") : image_topic_;

    RCLCPP_INFO(
      get_logger(),
      "YOLOv11s Ready | Backend=%s | Model=%s | Classes=%d | Mode=%s (%s) | MaxFPS=%.1f | IntraProcess=%s | Compiled=[%s]",
      detector_->backendName().c_str(), cfg.model_path.c_str(), detector_->numClasses(),
      use_direct_camera_ ? "DIRECT_CAMERA" : "ROS_TOPIC",
      source_desc.c_str(), max_fps_,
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
    const cv::Mat & frame, const std_msgs::msg::Header & header,
    std::chrono::steady_clock::time_point now_steady)
  {
    if (frame.empty()) {
      return;
    }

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

    const rclcpp::Time stamp(header.stamp);
    const double stamp_sec = (stamp.nanoseconds() > 0) ?
      stamp.seconds() : get_clock()->now().seconds();
    const std::string backend = detector_->backendName();

    auto json_msg = std::make_unique<std_msgs::msg::String>();
    json_msg->data.reserve(1024);
    appendDetectionsJson(
      stamp_sec, backend, infer_ms, ema_fps_, frame.cols, frame.rows, counts, dets, json_msg->data);
    det_pub_->publish(std::move(json_msg));

    std::string summary;
    for (const auto & [label, cnt] : counts) {
      if (!summary.empty()) {summary += ", ";}
      summary += std::to_string(cnt) + " " + label;
    }
    if (summary.empty()) {summary = "None";}

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "%.1f FPS | %.1f ms | %s | %s",
      ema_fps_, infer_ms, backend.c_str(), summary.c_str());

    // Lazy visualization: draw and publish debug image only when requested.
    const bool need_debug_pub = debug_pub_->get_subscription_count() > 0;
    if (!need_debug_pub && !show_gui_) {
      return;
    }

    cv::Mat vis = frame.clone();
    for (const auto & d : dets) {
      const cv::Scalar color = classColor(d.class_id);
      cv::rectangle(vis, d.rect(), color, 2);
      char tag[96];
      std::snprintf(tag, sizeof(tag), "%s %.2f", d.label.c_str(), d.confidence);
      cv::putText(
        vis, tag, cv::Point(d.x1, std::max(d.y1 - 6, 46)),
        cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
    }

    char hud[224];
    std::snprintf(
      hud, sizeof(hud), "%.1f FPS | %.1f ms | %s | %s",
      ema_fps_, infer_ms, backend.c_str(), summary.c_str());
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
  bool use_direct_camera_ = true;
  std::string camera_source_;
  CaptureSpec capture_spec_{};
  std::string image_topic_;
  bool show_gui_ = false;

  bool has_last_frame_ = false;
  std::chrono::steady_clock::time_point last_frame_time_;
  double ema_fps_ = 0.0;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr det_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace patrol_perception

RCLCPP_COMPONENTS_REGISTER_NODE(patrol_perception::YoloDetectorNode)
