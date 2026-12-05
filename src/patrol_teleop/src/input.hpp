// input.hpp - Hotplug-safe RAII Linux joystick reader (/dev/input/jsN).
#pragma once

#include <cstdint>
#include <string>

struct InputState
{
  float v = 0.0f, w = 0.0f;  // forward(+)/reverse(-), turn left(+)/right(-), -1..+1
  bool btnManual = false, btnAuto = false, manualActive = false, manualPresent = false;
};

class Input
{
public:
  Input() = default;
  ~Input() {shutdown();}
  Input(const Input &) = delete;
  Input & operator=(const Input &) = delete;
  Input(Input &&) = delete;
  Input & operator=(Input &&) = delete;

  void configureManual(const std::string & dev, int axis_x, int axis_y, int btn_man, int btn_auto);
  InputState poll();
  void shutdown() noexcept;
  int lastOpenError() const noexcept {return last_open_err_;}

private:
  void closeDevice(bool lost, int64_t now_ms) noexcept;
  void pollManual(int64_t now_ms);

  std::string dev_ = "/dev/input/js0";
  int axis_x_ = 0, axis_y_ = 1, btn_manual_idx_ = 5, btn_auto_idx_ = 7;
  int fd_ = -1, last_open_err_ = 0, raw_x_ = 0, raw_y_ = 0;
  int64_t last_try_ms_ = 0;
  bool tried_ = false, btn_manual_ = false, btn_auto_ = false, manual_lost_ = false;
};
