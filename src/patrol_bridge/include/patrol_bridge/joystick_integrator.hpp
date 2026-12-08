// Copyright 2026 Patrol Robot Workspace
// Direct Linux joystick integrator (USB & Bluetooth /dev/input/js*) + safety-first priority mux.
#pragma once

#include <fcntl.h>
#include <linux/joystick.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

namespace patrol_bridge
{

enum class CommandSource : uint8_t
{
  NONE = 0,
  ROS_CMD_VEL = 1,
  JOYSTICK = 2,
  DISCONNECT_FAILSAFE = 3,
  ESTOP = 4,
};

inline const char * commandSourceName(CommandSource src) noexcept
{
  static constexpr const char * kNames[] = {
    "NONE", "ROS_CMD_VEL", "JOYSTICK", "DISCONNECT_FAILSAFE", "ESTOP"
  };
  const auto idx = static_cast<size_t>(src);
  return idx < (sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "NONE";
}

struct JoystickConfig
{
  bool enabled = true;
  std::string dev = "auto";  // "auto" scans /dev/input/js0..js15, or explicit /dev/input/jsN
  int axis_x = 0;            // steering (left stick X)
  int axis_y = 1;            // throttle (left stick Y)
  int btn_deadman = 4;       // L1: hold-to-enable manual velocity
  int btn_manual = 5;        // R1: switch STM32 to MANUAL
  int btn_turbo = 6;         // L2: hold with deadman for turbo_scale
  int btn_auto = 7;          // R2: switch STM32 to AUTO
  int btn_slow = 0;          // Face button 0 (Square/A): hold with deadman for slow_scale
  int btn_estop = 2;         // Circle/B: latch E-STOP immediately
  int btn_estop_reset = 9;   // Options/Start: clear latched E-STOP (sticks centered)
  bool require_deadman = true;
  float deadzone = 0.12f;
  bool invert_x = true;
  bool invert_y = true;
  float normal_scale = 0.70f;
  float slow_scale = 0.35f;
  float turbo_scale = 1.00f;
  double max_linear_mps = 0.5236;
  double max_angular_rad_s = 3.4907;
  double ros_cmd_timeout_sec = 0.5;
  double disconnect_hold_sec = 1.0;
  double joy_idle_timeout_sec = 0.0;  // 0 = disabled (relies on poll + JSIOCGVERSION probe)
  int64_t retry_ms = 1000;
  int64_t liveness_ms = 200;

  bool isValid() const noexcept
  {
    const auto validScale = [](float s) {return std::isfinite(s) && s > 0.0f && s <= 1.0f;};
    return !dev.empty() && axis_x >= 0 && axis_y >= 0 && axis_x != axis_y &&
           btn_deadman >= 0 && btn_manual >= 0 && btn_auto >= 0 && btn_estop >= 0 &&
           btn_slow >= -1 && btn_turbo >= -1 && btn_estop_reset >= -1 &&
           btn_manual != btn_auto &&
           btn_estop != btn_deadman && btn_estop != btn_auto && btn_estop != btn_estop_reset &&
           std::isfinite(deadzone) && deadzone >= 0.0f && deadzone < 0.95f &&
           validScale(normal_scale) && validScale(slow_scale) && validScale(turbo_scale) &&
           std::isfinite(max_linear_mps) && max_linear_mps > 0.0 &&
           std::isfinite(max_angular_rad_s) && max_angular_rad_s > 0.0 &&
           std::isfinite(ros_cmd_timeout_sec) && ros_cmd_timeout_sec > 0.0 &&
           std::isfinite(disconnect_hold_sec) && disconnect_hold_sec >= 0.0 &&
           std::isfinite(joy_idle_timeout_sec) && joy_idle_timeout_sec >= 0.0 &&
           retry_ms > 0 && liveness_ms > 0;
  }
};

struct ControlOutput
{
  double linear_mps = 0.0;
  double angular_rad_s = 0.0;
  CommandSource source = CommandSource::NONE;
  bool estop_active = false;
  bool disconnect_hold = false;
  bool joy_connected = false;
  bool joy_active = false;
  bool req_manual = false;   // single-tick pulse to STM32 BTN_MANUAL
  bool req_auto = false;     // single-tick pulse to STM32 BTN_AUTO
};

inline float normalizeJoystickAxis(int16_t raw, float deadzone) noexcept
{
  const float n = std::clamp(static_cast<float>(raw) / 32767.0f, -1.0f, 1.0f);
  const float a = std::fabs(n);
  if (a < deadzone) {return 0.0f;}
  const float s = std::min(1.0f, (a - deadzone) / (1.0f - deadzone));
  return (n < 0.0f) ? -s : s;
}

// ============================================================================
// Pure Deterministic Safety & Priority Arbiter (100% unit-testable without HW)
// Priority: E-STOP > Disconnect Failsafe > Active Joystick (Deadman) > ROS /cmd_vel
// ============================================================================
class JoystickArbiter
{
public:
  explicit JoystickArbiter(const JoystickConfig & cfg = JoystickConfig{})
  : cfg_(cfg),
    ros_timeout_ns_(secToNs(cfg.ros_cmd_timeout_sec)),
    disconnect_hold_ns_(secToNs(cfg.disconnect_hold_sec)),
    joy_idle_timeout_ns_(secToNs(cfg.joy_idle_timeout_sec))
  {}

  void onConnected(int64_t now_ns) noexcept
  {
    connected_ = true;
    last_joy_event_ns_ = now_ns;
    resetInputLevels();
  }

  void onDisconnected(int64_t now_ns) noexcept
  {
    const bool was_connected = connected_;
    connected_ = false;
    resetInputLevels();
    if (was_connected) {
      disconnect_hold_until_ns_ = now_ns + disconnect_hold_ns_;
      // Block any /cmd_vel received prior to or during the disconnect holdout window.
      last_joy_active_ns_ = std::max(last_joy_active_ns_, disconnect_hold_until_ns_);
      pending_req_manual_ = true;
    }
  }

  void onAxis(int axis, int16_t value, int64_t now_ns) noexcept
  {
    if (!connected_) {return;}
    last_joy_event_ns_ = now_ns;
    if (axis == cfg_.axis_x) {raw_x_ = value;}
    if (axis == cfg_.axis_y) {raw_y_ = value;}
  }

  void onButton(int button, bool pressed, int64_t now_ns, bool is_init = false) noexcept
  {
    if (!connected_) {return;}
    last_joy_event_ns_ = now_ns;

    if (button == cfg_.btn_deadman) {btn_deadman_ = pressed;}
    if (button == cfg_.btn_slow && cfg_.btn_slow >= 0) {btn_slow_ = pressed;}
    if (button == cfg_.btn_turbo && cfg_.btn_turbo >= 0) {btn_turbo_ = pressed;}

    if (button == cfg_.btn_estop) {
      if (pressed && !btn_estop_) {
        estop_latched_ = true;
        pending_req_manual_ = true;
      }
      btn_estop_ = pressed;
    }

    if (button == cfg_.btn_manual) {
      if (!is_init && pressed && !btn_manual_) {pending_req_manual_ = true;}
      btn_manual_ = pressed;
    }

    if (button == cfg_.btn_auto) {
      if (!is_init && pressed && !btn_auto_ && !isEstopActive()) {pending_req_auto_ = true;}
      btn_auto_ = pressed;
    }

    if (button == cfg_.btn_estop_reset && cfg_.btn_estop_reset >= 0) {
      if (!is_init && pressed && !btn_estop_reset_) {clearEstop();}
      btn_estop_reset_ = pressed;
    }
  }

  void onRosCmdVel(double linear_mps, double angular_rad_s, int64_t now_ns) noexcept
  {
    if (!std::isfinite(linear_mps) || !std::isfinite(angular_rad_s)) {return;}
    ros_lin_mps_ = std::clamp(linear_mps, -cfg_.max_linear_mps, cfg_.max_linear_mps);
    ros_ang_rad_s_ = std::clamp(angular_rad_s, -cfg_.max_angular_rad_s, cfg_.max_angular_rad_s);
    last_ros_cmd_ns_ = now_ns;
    have_ros_cmd_ = true;
  }

  void setExternalEstop(bool active) noexcept
  {
    external_estop_ = active;
    if (active) {
      estop_latched_ = true;
      pending_req_manual_ = true;
    }
  }

  // Returns true only when E-STOP is safely cleared (no button/external E-STOP held & sticks zero).
  bool clearEstop() noexcept
  {
    if (btn_estop_ || external_estop_) {return false;}
    if (connected_ && (axisNormX() != 0.0f || axisNormY() != 0.0f)) {return false;}
    estop_latched_ = false;
    return true;
  }

  bool isEstopActive() const noexcept {return estop_latched_ || btn_estop_ || external_estop_;}
  bool isConnected() const noexcept {return connected_;}

  ControlOutput step(int64_t now_ns) noexcept
  {
    ControlOutput out{};
    out.joy_connected = connected_;
    out.estop_active = isEstopActive();
    out.req_manual = pending_req_manual_;
    out.req_auto = pending_req_auto_ && !out.estop_active;
    pending_req_manual_ = false;
    pending_req_auto_ = false;

    // Priority 1: Latched or active E-STOP overrides everything.
    if (out.estop_active) {
      last_joy_active_ns_ = std::max(last_joy_active_ns_, now_ns);
      out.source = CommandSource::ESTOP;
      return out;
    }

    // Priority 2: Post-disconnect failsafe holdout (prevents runaway into stale /cmd_vel).
    if (!connected_ && now_ns < disconnect_hold_until_ns_) {
      out.disconnect_hold = true;
      out.source = CommandSource::DISCONNECT_FAILSAFE;
      return out;
    }

    // Priority 3: Local Joystick (active when deadman held, or non-zero stick if deadman optional).
    const bool joy_timed_out =
      (joy_idle_timeout_ns_ > 0) && ((now_ns - last_joy_event_ns_) > joy_idle_timeout_ns_);
    if (connected_ && !joy_timed_out) {
      const float ny = axisNormY();
      const float nx = axisNormX();
      const bool deadman_engaged = cfg_.require_deadman ? btn_deadman_ : (ny != 0.0f || nx != 0.0f);
      if (deadman_engaged) {
        const float scale = btn_slow_ ? cfg_.slow_scale :
          (btn_turbo_ ? cfg_.turbo_scale : cfg_.normal_scale);
        const float mv = ((ny != 0.0f && cfg_.invert_y) ? -ny : ny) * scale;
        const float mw = ((nx != 0.0f && cfg_.invert_x) ? -nx : nx) * scale;
        out.linear_mps = static_cast<double>(mv) * cfg_.max_linear_mps;
        out.angular_rad_s = static_cast<double>(mw) * cfg_.max_angular_rad_s;
        out.joy_active = true;
        out.source = CommandSource::JOYSTICK;
        last_joy_active_ns_ = now_ns;
        return out;
      }
    }

    // Priority 4: Fallback ROS /cmd_vel (only fresh commands received AFTER last joystick override).
    if (have_ros_cmd_ &&
      now_ns >= last_ros_cmd_ns_ &&
      (now_ns - last_ros_cmd_ns_) < ros_timeout_ns_ &&
      last_ros_cmd_ns_ > last_joy_active_ns_)
    {
      out.linear_mps = ros_lin_mps_;
      out.angular_rad_s = ros_ang_rad_s_;
      out.source = CommandSource::ROS_CMD_VEL;
      return out;
    }

    out.source = CommandSource::NONE;
    return out;
  }

private:
  static constexpr int64_t secToNs(double s) noexcept
  {
    return static_cast<int64_t>(s * 1e9);
  }

  float axisNormX() const noexcept {return normalizeJoystickAxis(raw_x_, cfg_.deadzone);}
  float axisNormY() const noexcept {return normalizeJoystickAxis(raw_y_, cfg_.deadzone);}

  void resetInputLevels() noexcept
  {
    raw_x_ = 0;
    raw_y_ = 0;
    btn_deadman_ = false;
    btn_manual_ = false;
    btn_auto_ = false;
    btn_slow_ = false;
    btn_turbo_ = false;
    btn_estop_ = false;
    btn_estop_reset_ = false;
  }

  JoystickConfig cfg_;
  int64_t ros_timeout_ns_ = 0;
  int64_t disconnect_hold_ns_ = 0;
  int64_t joy_idle_timeout_ns_ = 0;

  bool connected_ = false;
  int16_t raw_x_ = 0, raw_y_ = 0;
  bool btn_deadman_ = false, btn_manual_ = false, btn_auto_ = false;
  bool btn_slow_ = false, btn_turbo_ = false, btn_estop_ = false, btn_estop_reset_ = false;
  bool estop_latched_ = false, external_estop_ = false;
  bool pending_req_manual_ = false, pending_req_auto_ = false;

  int64_t last_joy_event_ns_ = 0;
  int64_t last_joy_active_ns_ = -1;
  int64_t disconnect_hold_until_ns_ = 0;

  bool have_ros_cmd_ = false;
  double ros_lin_mps_ = 0.0, ros_ang_rad_s_ = 0.0;
  int64_t last_ros_cmd_ns_ = 0;
};

// ============================================================================
// RAII Non-Blocking Linux Joystick Integrator (/dev/input/js*, USB & Bluetooth)
// ============================================================================
class JoystickIntegrator
{
public:
  explicit JoystickIntegrator(const JoystickConfig & cfg = JoystickConfig{})
  : cfg_(cfg), arbiter_(cfg)
  {}

  ~JoystickIntegrator() {shutdown();}

  JoystickIntegrator(const JoystickIntegrator &) = delete;
  JoystickIntegrator & operator=(const JoystickIntegrator &) = delete;
  JoystickIntegrator(JoystickIntegrator &&) = delete;
  JoystickIntegrator & operator=(JoystickIntegrator &&) = delete;

  void shutdown() noexcept {closeDevice(false, 0);}

  void onRosCmdVel(double linear_mps, double angular_rad_s, int64_t now_ns) noexcept
  {
    arbiter_.onRosCmdVel(linear_mps, angular_rad_s, now_ns);
  }

  void setExternalEstop(bool active) noexcept {arbiter_.setExternalEstop(active);}
  bool clearEstop() noexcept {return arbiter_.clearEstop();}
  bool isEstopActive() const noexcept {return arbiter_.isEstopActive();}

  ControlOutput poll(int64_t now_ns)
  {
    if (cfg_.enabled) {
      pollDevice(now_ns);
    }
    return arbiter_.step(now_ns);
  }

  int lastOpenError() const noexcept {return last_open_err_;}
  const std::string & activeDevice() const noexcept {return active_dev_;}
  const std::string & deviceName() const noexcept {return dev_name_;}
  bool isConnected() const noexcept {return fd_ >= 0;}

private:
  static constexpr int kMaxAutoScan = 16;
  static constexpr int kMaxEventsPerPoll = 128;

  static std::string queryDeviceName(int fd)
  {
    char buf[128] = {};
    if (::ioctl(fd, JSIOCGNAME(sizeof(buf)), buf) >= 0 && buf[0] != '\0') {
      buf[sizeof(buf) - 1] = '\0';
      return std::string(buf);
    }
    return "Unknown Joystick";
  }

  bool openCandidate(const std::string & path, int64_t now_ns)
  {
    const int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {return false;}
    fd_ = fd;
    active_dev_ = path;
    dev_name_ = queryDeviceName(fd_);
    last_open_err_ = 0;
    last_liveness_ns_ = now_ns;
    arbiter_.onConnected(now_ns);
    return true;
  }

  void tryOpen(int64_t now_ns)
  {
    tried_ = true;
    last_try_ns_ = now_ns;
    if (cfg_.dev != "auto") {
      if (!openCandidate(cfg_.dev, now_ns)) {
        last_open_err_ = errno;
        active_dev_ = cfg_.dev;
      }
      return;
    }

    int perm_err = 0;
    std::string perm_dev;
    char path[32];
    for (int idx = 0; idx < kMaxAutoScan; ++idx) {
      std::snprintf(path, sizeof(path), "/dev/input/js%d", idx);
      if (openCandidate(path, now_ns)) {return;}
      if (perm_err == 0 && (errno == EACCES || errno == EPERM)) {
        perm_err = errno;
        perm_dev = path;
      }
    }
    last_open_err_ = (perm_err != 0) ? perm_err : ENOENT;
    active_dev_ = !perm_dev.empty() ? perm_dev : "/dev/input/js*";
  }

  void closeDevice(bool lost, int64_t now_ns) noexcept
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    if (lost) {
      tried_ = true;
      last_try_ns_ = now_ns;
      arbiter_.onDisconnected(now_ns);
    }
  }

  void pollDevice(int64_t now_ns)
  {
    const int64_t retry_ns = cfg_.retry_ms * 1000000LL;
    if (fd_ < 0 && (!tried_ || (now_ns - last_try_ns_) >= retry_ns)) {
      tryOpen(now_ns);
    }
    if (fd_ < 0) {return;}

    pollfd pfd{fd_, POLLIN, 0};
    const int pr = ::poll(&pfd, 1, 0);
    if (pr < 0) {
      if (errno != EINTR) {
        last_open_err_ = errno;
        closeDevice(true, now_ns);
      }
      return;
    }
    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      last_open_err_ = ENODEV;
      closeDevice(true, now_ns);
      return;
    }

    // Periodic joydev ioctl liveness check catches silent USB/Bluetooth teardown early.
    const int64_t liveness_ns = cfg_.liveness_ms * 1000000LL;
    if ((now_ns - last_liveness_ns_) >= liveness_ns) {
      last_liveness_ns_ = now_ns;
      uint32_t ver = 0U;
      if (::ioctl(fd_, JSIOCGVERSION, &ver) < 0) {
        last_open_err_ = errno;
        closeDevice(true, now_ns);
        return;
      }
    }

    if (pr == 0 || (pfd.revents & POLLIN) == 0) {return;}

    js_event ev{};
    for (int iter = 0; iter < kMaxEventsPerPoll; ++iter) {
      const ssize_t r = ::read(fd_, &ev, sizeof(ev));
      if (r == static_cast<ssize_t>(sizeof(ev))) {
        const bool is_init = (ev.type & JS_EVENT_INIT) != 0U;
        const int type = ev.type & ~JS_EVENT_INIT;
        if (type == JS_EVENT_AXIS) {
          arbiter_.onAxis(ev.number, ev.value, now_ns);
        } else if (type == JS_EVENT_BUTTON) {
          arbiter_.onButton(ev.number, ev.value != 0, now_ns, is_init);
        }
        continue;
      }
      if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
        last_open_err_ = (r < 0) ? errno : ENODEV;
        closeDevice(true, now_ns);
      }
      break;
    }
  }

  JoystickConfig cfg_;
  JoystickArbiter arbiter_;
  std::string active_dev_;
  std::string dev_name_;
  int fd_ = -1;
  int last_open_err_ = 0;
  bool tried_ = false;
  int64_t last_try_ns_ = 0;
  int64_t last_liveness_ns_ = 0;
};

}  // namespace patrol_bridge
