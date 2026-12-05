#include "input.hpp"

#include <fcntl.h>
#include <linux/joystick.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>

namespace
{

constexpr float kDeadzone = 0.12f;
constexpr int64_t kRetryMs = 1000;

int64_t nowMs() noexcept
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

float axisNorm(int raw) noexcept
{
  const float n = static_cast<float>(raw) / 32767.0f;
  const float a = std::fabs(n);
  if (a < kDeadzone) {return 0.0f;}
  const float s = std::min(1.0f, (a - kDeadzone) / (1.0f - kDeadzone));
  return n < 0.0f ? -s : s;
}

}  // namespace

void Input::closeDevice(bool lost, int64_t now_ms) noexcept
{
  if (fd_ >= 0) {::close(fd_); fd_ = -1;}
  raw_x_ = raw_y_ = 0;
  btn_manual_ = btn_auto_ = false;
  if (lost) {manual_lost_ = true; tried_ = true; last_try_ms_ = now_ms;}
}

void Input::pollManual(int64_t now_ms)
{
  if (fd_ < 0 && !dev_.empty() && (!tried_ || (now_ms - last_try_ms_) >= kRetryMs)) {
    tried_ = true; last_try_ms_ = now_ms;
    fd_ = ::open(dev_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    raw_x_ = raw_y_ = 0; btn_manual_ = btn_auto_ = false;
    last_open_err_ = (fd_ >= 0) ? 0 : errno;
    if (fd_ >= 0) {manual_lost_ = false;}
  }
  if (fd_ < 0) {return;}

  js_event ev{};
  for (int iter = 0; iter < 128; ++iter) {
    const ssize_t r = ::read(fd_, &ev, sizeof(ev));
    if (r == static_cast<ssize_t>(sizeof(ev))) {
      const int type = ev.type & ~JS_EVENT_INIT;
      if (type == JS_EVENT_AXIS) {
        if (ev.number == axis_x_) {raw_x_ = ev.value;}
        if (ev.number == axis_y_) {raw_y_ = ev.value;}
      } else if (type == JS_EVENT_BUTTON) {
        if (ev.number == btn_manual_idx_) {btn_manual_ = (ev.value != 0);}
        if (ev.number == btn_auto_idx_) {btn_auto_ = (ev.value != 0);}
      }
      continue;
    }
    if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
      last_open_err_ = (r < 0) ? errno : ENODEV;
      closeDevice(true, now_ms);  // unplugged: emit one-shot MANUAL pulse & retry later
    }
    break;
  }
}

void Input::configureManual(
  const std::string & dev, int axis_x, int axis_y, int btn_man, int btn_auto)
{
  if (fd_ >= 0 && dev_ != dev) {closeDevice(false, 0); tried_ = false;}
  dev_ = dev; axis_x_ = axis_x; axis_y_ = axis_y;
  btn_manual_idx_ = btn_man; btn_auto_idx_ = btn_auto;
}

void Input::shutdown() noexcept {closeDevice(false, 0);}

InputState Input::poll()
{
  InputState st;
  pollManual(nowMs());
  const bool lost_pulse = manual_lost_;
  manual_lost_ = false;

  st.manualPresent = (fd_ >= 0);
  st.btnManual = btn_manual_ || lost_pulse;
  st.btnAuto = btn_auto_;
  if (st.manualPresent) {
    // Up is negative Y, left is negative X -> invert for ROS (+X forward, +Z CCW).
    const float mv = -axisNorm(raw_y_), mw = -axisNorm(raw_x_);
    if (mv != 0.0f || mw != 0.0f) {st.manualActive = true; st.v = mv; st.w = mw;}
  }
  return st;
}
