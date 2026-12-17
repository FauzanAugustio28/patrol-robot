// Copyright 2026 Patrol Robot Workspace
// Shared low-level MCU hardware status contract between patrol_bridge and patrol_integrator.
#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>

#include "patrol_bridge/protocol.hpp"

namespace patrol_bridge
{

inline constexpr uint16_t kHwFaultEstop = proto::kStatusEstop;
inline constexpr uint16_t kHwFaultBumper = proto::kStatusBumper;
inline constexpr uint16_t kHwFaultStall = proto::kStatusStall;
inline constexpr uint16_t kHwFaultImu = proto::kStatusImuFault;
inline constexpr uint16_t kHwFaultMotor = proto::kStatusMotorFault;

struct LowLevelMcuStatus
{
  uint8_t seq = 0U;
  uint32_t tick_ms = 0U;
  uint8_t mode = proto::kModeManual;
  uint8_t flags = 0U;
  uint16_t status_bits = 0U;
  uint16_t cnt_bumper = 0U;
  uint16_t cnt_stall = 0U;
  int16_t pwm_l = 0;
  int16_t pwm_r = 0;
  double rpm_l = 0.0;
  double rpm_r = 0.0;
  double vx_mps = 0.0;
  int16_t yaw_rate_dps = 0;
  uint8_t batt_0v2 = 0U;
  bool estop_hw = false;
  bool watchdog_tripped = false;
};

inline uint16_t computeHardwareFaultBits(const LowLevelMcuStatus & st) noexcept
{
  uint16_t bits = static_cast<uint16_t>(st.status_bits & proto::kStatusValidMask);
  if (st.estop_hw) {bits |= kHwFaultEstop;}
  if ((st.flags & proto::kFlagImpact) != 0U) {bits |= kHwFaultBumper;}
  if ((st.flags & proto::kFlagImuOk) == 0U) {bits |= kHwFaultImu;}
  if ((st.flags & proto::kFlagTilt) != 0U) {bits |= kHwFaultMotor;}
  return bits;
}

inline void formatLowLevelStatusJson(const LowLevelMcuStatus & st, std::string & out)
{
  const auto bstr = [](bool v) noexcept {return v ? "true" : "false";};
  const bool imu_ok = (st.flags & proto::kFlagImuOk) != 0U;
  const bool cmd_active = (st.flags & proto::kFlagCmdActive) != 0U;
  const bool link_up = (st.flags & proto::kFlagLinkUp) != 0U;
  const bool diag = (st.flags & proto::kFlagDiag) != 0U;
  const bool acs_ok = (st.flags & proto::kFlagAcsOk) != 0U;
  const bool tilt = (st.flags & proto::kFlagTilt) != 0U;
  const bool impact = (st.flags & proto::kFlagImpact) != 0U;
  const bool hold = (st.flags & proto::kFlagHold) != 0U;

  char buf[640];
  const int n = std::snprintf(
    buf, sizeof(buf),
    "{\"seq\":%u,\"tick_ms\":%u,\"mode\":%u,\"flags\":%u,"
    "\"status_bits\":%u,\"cnt_bumper\":%u,\"cnt_stall\":%u,"
    "\"imu_ok\":%s,\"cmd_active\":%s,\"link_up\":%s,\"diag\":%s,"
    "\"acs_ok\":%s,\"tilt\":%s,\"impact\":%s,\"hold\":%s,"
    "\"pwm_l\":%d,\"pwm_r\":%d,\"rpm_l\":%.2f,\"rpm_r\":%.2f,"
    "\"vx\":%.4f,\"yaw_rate_dps\":%d,\"batt_0v2\":%u,"
    "\"estop_hw\":%s,\"watchdog\":%s}",
    static_cast<unsigned>(st.seq),
    static_cast<unsigned>(st.tick_ms),
    static_cast<unsigned>(st.mode),
    static_cast<unsigned>(st.flags),
    static_cast<unsigned>(st.status_bits),
    static_cast<unsigned>(st.cnt_bumper),
    static_cast<unsigned>(st.cnt_stall),
    bstr(imu_ok), bstr(cmd_active), bstr(link_up), bstr(diag),
    bstr(acs_ok), bstr(tilt), bstr(impact), bstr(hold),
    static_cast<int>(st.pwm_l), static_cast<int>(st.pwm_r),
    std::isfinite(st.rpm_l) ? st.rpm_l : 0.0,
    std::isfinite(st.rpm_r) ? st.rpm_r : 0.0,
    std::isfinite(st.vx_mps) ? st.vx_mps : 0.0,
    static_cast<int>(st.yaw_rate_dps),
    static_cast<unsigned>(st.batt_0v2),
    bstr(st.estop_hw), bstr(st.watchdog_tripped));
  if (n > 0) {
    out.assign(buf, static_cast<size_t>(std::min<int>(n, static_cast<int>(sizeof(buf) - 1U))));
  } else {
    out = "{}";
  }
}

namespace low_level_detail
{

inline bool findJsonValue(
  std::string_view json, std::string_view key, std::string_view & out_val) noexcept
{
  const size_t kpos = json.find(key);
  if (kpos == std::string_view::npos) {return false;}
  const size_t colon = json.find(':', kpos + key.size());
  if (colon == std::string_view::npos) {return false;}
  size_t i = colon + 1U;
  while (i < json.size() && std::isspace(static_cast<unsigned char>(json[i])) != 0) {++i;}
  if (i >= json.size()) {return false;}
  size_t j = i;
  while (j < json.size() && json[j] != ',' && json[j] != '}' &&
    std::isspace(static_cast<unsigned char>(json[j])) == 0)
  {
    ++j;
  }
  if (j == i) {return false;}
  out_val = json.substr(i, j - i);
  return true;
}

inline bool parseJsonInt(std::string_view json, std::string_view key, int64_t & out) noexcept
{
  std::string_view sv;
  if (!findJsonValue(json, key, sv) || sv.size() >= 24U) {return false;}
  char buf[24];
  std::memcpy(buf, sv.data(), sv.size());
  buf[sv.size()] = '\0';
  char * end = nullptr;
  const long long v = std::strtoll(buf, &end, 10);
  if (end == buf || *end != '\0') {return false;}
  out = static_cast<int64_t>(v);
  return true;
}

inline bool parseJsonDouble(std::string_view json, std::string_view key, double & out) noexcept
{
  std::string_view sv;
  if (!findJsonValue(json, key, sv) || sv.size() >= 32U) {return false;}
  char buf[32];
  std::memcpy(buf, sv.data(), sv.size());
  buf[sv.size()] = '\0';
  char * end = nullptr;
  const double v = std::strtod(buf, &end);
  if (end == buf || *end != '\0' || !std::isfinite(v)) {return false;}
  out = v;
  return true;
}

inline bool parseJsonBool(std::string_view json, std::string_view key, bool & out) noexcept
{
  std::string_view sv;
  if (!findJsonValue(json, key, sv)) {return false;}
  if (sv == "true") {out = true; return true;}
  if (sv == "false") {out = false; return true;}
  return false;
}

}  // namespace low_level_detail

inline bool parseLowLevelStatusJson(std::string_view json, LowLevelMcuStatus & out) noexcept
{
  int64_t mode = 0, flags = 0;
  if (!low_level_detail::parseJsonInt(json, "\"mode\"", mode) ||
    !low_level_detail::parseJsonInt(json, "\"flags\"", flags))
  {
    return false;
  }

  LowLevelMcuStatus st{};
  st.mode = static_cast<uint8_t>(std::clamp<int64_t>(mode, 0, 255));
  st.flags = static_cast<uint8_t>(std::clamp<int64_t>(flags, 0, 255));

  int64_t iv = 0;
  if (low_level_detail::parseJsonInt(json, "\"seq\"", iv)) {
    st.seq = static_cast<uint8_t>(std::clamp<int64_t>(iv, 0, 255));
  }
  if (low_level_detail::parseJsonInt(json, "\"tick_ms\"", iv) && iv >= 0) {
    st.tick_ms = static_cast<uint32_t>(iv);
  }
  if (low_level_detail::parseJsonInt(json, "\"status_bits\"", iv)) {
    st.status_bits = static_cast<uint16_t>(std::clamp<int64_t>(iv, 0, 65535));
  }
  if (low_level_detail::parseJsonInt(json, "\"cnt_bumper\"", iv)) {
    st.cnt_bumper = static_cast<uint16_t>(std::clamp<int64_t>(iv, 0, 65535));
  }
  if (low_level_detail::parseJsonInt(json, "\"cnt_stall\"", iv)) {
    st.cnt_stall = static_cast<uint16_t>(std::clamp<int64_t>(iv, 0, 65535));
  }
  if (low_level_detail::parseJsonInt(json, "\"pwm_l\"", iv)) {
    st.pwm_l = static_cast<int16_t>(std::clamp<int64_t>(iv, -32768, 32767));
  }
  if (low_level_detail::parseJsonInt(json, "\"pwm_r\"", iv)) {
    st.pwm_r = static_cast<int16_t>(std::clamp<int64_t>(iv, -32768, 32767));
  }
  if (low_level_detail::parseJsonInt(json, "\"yaw_rate_dps\"", iv)) {
    st.yaw_rate_dps = static_cast<int16_t>(std::clamp<int64_t>(iv, -32768, 32767));
  }
  if (low_level_detail::parseJsonInt(json, "\"batt_0v2\"", iv)) {
    st.batt_0v2 = static_cast<uint8_t>(std::clamp<int64_t>(iv, 0, 255));
  }
  low_level_detail::parseJsonDouble(json, "\"rpm_l\"", st.rpm_l);
  low_level_detail::parseJsonDouble(json, "\"rpm_r\"", st.rpm_r);
  low_level_detail::parseJsonDouble(json, "\"vx\"", st.vx_mps);
  low_level_detail::parseJsonBool(json, "\"estop_hw\"", st.estop_hw);
  low_level_detail::parseJsonBool(json, "\"watchdog\"", st.watchdog_tripped);

  out = st;
  return true;
}

}  // namespace patrol_bridge
