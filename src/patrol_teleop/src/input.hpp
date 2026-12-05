// input.hpp - Hotplug-safe RAII Linux joystick reader (USB & Bluetooth via /dev/input/js*).
#pragma once

#include <cstdint>
#include <string>

struct InputConfig
{
  std::string dev = "auto";  // "auto" scans /dev/input/js0..js15, or explicit device path
  int axis_x = 0;
  int axis_y = 1;
  int btn_manual = 5;
  int btn_auto = 7;
  float deadzone = 0.12f;
  bool invert_x = true;
  bool invert_y = true;
};

struct InputState
{
  float v = 0.0f;
  float w = 0.0f;
  bool btnManual = false;
  bool btnAuto = false;
  bool manualActive = false;
  bool manualPresent = false;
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

  void configureManual(const InputConfig & cfg);
  InputState poll();
  void shutdown() noexcept;

  int lastOpenError() const noexcept {return last_open_err_;}
  const std::string & activeDevice() const noexcept {return active_dev_;}
  const std::string & deviceName() const noexcept {return dev_name_;}

private:
  bool openCandidate(const std::string & path);
  void tryOpen(int64_t now_ms);
  void closeDevice(bool lost, int64_t now_ms) noexcept;
  void pollManual(int64_t now_ms);

  InputConfig cfg_;
  std::string active_dev_;
  std::string dev_name_;
  int fd_ = -1;
  int last_open_err_ = 0;
  int raw_x_ = 0;
  int raw_y_ = 0;
  int64_t last_try_ms_ = 0;
  bool tried_ = false;
  bool btn_manual_ = false;
  bool btn_auto_ = false;
  bool manual_lost_ = false;
};
