// input.cpp - Linux: pembaca input kontroler manual (/dev/input/jsN)
#include "input.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <linux/joystick.h>
#include <unistd.h>

namespace {

constexpr float   DEADZONE      = 0.12f;
constexpr int64_t RETRY_MS      = 2000;

int64_t nowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

float axisNorm(int raw)           // -32767..32767 -> -1..+1 dengan deadzone
{
    const float n = static_cast<float>(raw) / 32767.0f;
    const float a = std::fabs(n);
    if (a < DEADZONE) { return 0.0f; }
    const float s = std::min(1.0f, (a - DEADZONE) / (1.0f - DEADZONE));
    return n < 0.0f ? -s : s;
}

} // namespace

void Input::closeDevice(bool lost)
{
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
    rawX_ = rawY_ = 0;
    btnManual_ = btnAuto_ = false;
    if (lost) { manualLost_ = true; }
}

void Input::pollManual(int64_t now)
{
    if (fd_ < 0 && !dev_.empty() && (!tried_ || (now - lastTryMs_) >= RETRY_MS)) {
        tried_ = true;
        lastTryMs_ = now;
        fd_ = open(dev_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        rawX_ = rawY_ = 0;
        btnManual_ = btnAuto_ = false;
        if (fd_ >= 0) { manualLost_ = false; }
    }
    if (fd_ < 0) { return; }

    js_event ev;
    for (int iter = 0; iter < 128; iter++) {
        const ssize_t r = read(fd_, &ev, sizeof(ev));
        if (r == static_cast<ssize_t>(sizeof(ev))) {
            const int type = ev.type & ~JS_EVENT_INIT;
            if (type == JS_EVENT_AXIS) {
                if (ev.number == axisX_) { rawX_ = ev.value; }
                if (ev.number == axisY_) { rawY_ = ev.value; }
            } else if (type == JS_EVENT_BUTTON) {
                if (ev.number == btnManualIdx_) { btnManual_ = (ev.value != 0); }
                if (ev.number == btnAutoIdx_)   { btnAuto_   = (ev.value != 0); }
            }
        } else {
            if (r == 0 || (r < 0 && errno != EAGAIN && errno != EINTR)) {
                closeDevice(true);                  // device terputus -> paksa MANUAL (sekali)
            }
            break;
        }
    }
}

void Input::configureManual(const std::string &dev, int axisX, int axisY, int btnManual, int btnAuto)
{
    if (fd_ >= 0 && dev_ != dev) {
        closeDevice(false);
        tried_ = false;
    }
    dev_          = dev;
    axisX_        = axisX;
    axisY_        = axisY;
    btnManualIdx_ = btnManual;
    btnAutoIdx_   = btnAuto;
}

void Input::shutdown()
{
    closeDevice(false);
}

InputState Input::poll()
{
    InputState st;
    pollManual(nowMs());

    const bool lostPulse = manualLost_;
    manualLost_ = false;

    st.manualPresent = (fd_ >= 0);
    st.btnManual     = btnManual_ || lostPulse;
    st.btnAuto       = btnAuto_;

    if (st.manualPresent) {
        // Sumbu X = putar, sumbu Y = maju/mundur (atas = nilai negatif)
        const float mv = -axisNorm(rawY_);
        const float mw = -axisNorm(rawX_);
        if (mv != 0.0f || mw != 0.0f) {
            st.manualActive = true;
            st.v = mv;
            st.w = mw;
        }
    }
    return st;
}
