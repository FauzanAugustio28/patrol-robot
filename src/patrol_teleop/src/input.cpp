#include "input.hpp"

#include <fcntl.h>
#include <linux/joystick.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>

namespace
{

constexpr int64_t kRetryMs = 1000;
constexpr int kMaxAutoScan = 16;

int64_t nowMs() noexcept
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

float axisNorm(int raw, float deadzone) noexcept
{
  const float n = static_cast<float>(raw) / 32767.0f;
  const float a = std::fabs(n);
  if (a < deadzone) {return 0.0f;}
  const float s = std::min(1.0f, (a - deadzone) / (1.0f - deadzone));
  return n < 0.0f ? -s : s;
}

std::string queryDeviceName(int fd)
{
  char buf[128] = {};
  if (::ioctl(fd, JSIOCGNAME(sizeof(buf)), buf) >= 0 && buf[0] != '\0') {
    buf[sizeof(buf) - 1] = '\0';
    return std::string(buf);
  }
  return "Unknown Joystick";
}

}  // namespace

bool Input::openCandidate(const std::string & path)
{
  const int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {return false;}
  fd_ = fd;
  active_dev_ = path;
  dev_name_ = queryDeviceName(fd_);
  raw_x_ = 0;
  raw_y_ = 0;
  btn_manual_ = false;
  btn_auto_ = false;
  last_open_err_ = 0;
  manual_lost_ = false;
  return true;
}

void Input::tryOpen(int64_t now_ms)
{
  tried_ = true;
  last_try_ms_ = now_ms;
  if (cfg_.dev != "auto") {
    if (!openCandidate(cfg_.dev)) {
      last_open_err_ = errno;
      active_dev_ = cfg_.dev;
    }
    return;
  }

  int perm_err = 0;
  std::string perm_dev;
  for (int idx = 0; idx < kMaxAutoScan; ++idx) {
    const std::string path = "/dev/input/js" + std::to_string(idx);
    if (openCandidate(path)) {return;}
    if (perm_err == 0 && (errno == EACCES || errno == EPERM)) {
      perm_err = errno;
      perm_dev = path;
    }
  }
  last_open_err_ = (perm_err != 0) ? perm_err : ENOENT;
  active_dev_ = !perm_dev.empty() ? perm_dev : "/dev/input/js*";
}

void Input::closeDevice(bool lost, int64_t now_ms) noexcept
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  raw_x_ = 0;
  raw_y_ = 0;
  btn_manual_ = false;
  btn_auto_ = false;
  if (lost) {
    manual_lost_ = true;
    tried_ = true;
    last_try_ms_ = now_ms;
  }
}

void Input::pollManual(int64_t now_ms)
{
  if (fd_ < 0 && !cfg_.dev.empty() && (!tried_ || (now_ms - last_try_ms_) >= kRetryMs)) {
    tryOpen(now_ms);
  }
  if (fd_ < 0) {return;}

  pollfd pfd{fd_, POLLIN, 0};
  const int pr = ::poll(&pfd, 1, 0);
  if (pr < 0) {
    if (errno != EINTR) {
      last_open_err_ = errno;
      closeDevice(true, now_ms);
    }
    return;
  }
  if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
    last_open_err_ = ENODEV;
    closeDevice(true, now_ms);  // USB unplugged or Bluetooth dropped: fail safe immediately
    return;
  }
  if (pr == 0 || (pfd.revents & POLLIN) == 0) {return;}

  js_event ev{};
  for (int iter = 0; iter < 128; ++iter) {
    const ssize_t r = ::read(fd_, &ev, sizeof(ev));
    if (r == static_cast<ssize_t>(sizeof(ev))) {
      const int type = ev.type & ~JS_EVENT_INIT;
      if (type == JS_EVENT_AXIS) {
        if (ev.number == cfg_.axis_x) {raw_x_ = ev.value;}
        if (ev.number == cfg_.axis_y) {raw_y_ = ev.value;}
      } else if (type == JS_EVENT_BUTTON) {
        if (ev.number == cfg_.btn_manual) {btn_manual_ = (ev.value != 0);}
        if (ev.number == cfg_.btn_auto) {btn_auto_ = (ev.value != 0);}
      }
      continue;
    }
    if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
      last_open_err_ = (r < 0) ? errno : ENODEV;
      closeDevice(true, now_ms);
    }
    break;
  }
}

void Input::configureManual(const InputConfig & cfg)
{
  if (fd_ >= 0 && cfg_.dev != cfg.dev) {
    closeDevice(false, 0);
    tried_ = false;
  }
  cfg_ = cfg;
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
    const float ny = axisNorm(raw_y_, cfg_.deadzone);
    const float nx = axisNorm(raw_x_, cfg_.deadzone);
    const float mv = (ny != 0.0f && cfg_.invert_y) ? -ny : ny;
    const float mw = (nx != 0.0f && cfg_.invert_x) ? -nx : nx;
    if (mv != 0.0f || mw != 0.0f) {
      st.manualActive = true;
      st.v = mv;
      st.w = mw;
    }
  }
  return st;
}
