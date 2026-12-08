// Copyright 2026 Patrol Robot Workspace
// Compact binary low-level telemetry codec (CRC-16/CCITT-FALSE, little-endian) and aggregator.
#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string_view>
#include <type_traits>

#include "patrol_bridge/low_level_status.hpp"
#include "patrol_bridge/protocol.hpp"

namespace patrol_bridge
{

inline constexpr uint8_t kTelemSof0 = 0x50U;  // 'P'
inline constexpr uint8_t kTelemSof1 = 0x54U;  // 'T'
inline constexpr uint8_t kTelemProtoVersion = 1U;
inline constexpr uint16_t kHaccUnknownCm = 0xFFFFU;

// 16-bit status bitmask (Bits 0..10 active; Bits 11..15 reserved = 0).
inline constexpr uint16_t kStatusEstop = 1U << 0;
inline constexpr uint16_t kStatusBumper = 1U << 1;
inline constexpr uint16_t kStatusStall = 1U << 2;
inline constexpr uint16_t kStatusBattLow = 1U << 3;
inline constexpr uint16_t kStatusBattCritical = 1U << 4;
inline constexpr uint16_t kStatusImuFault = 1U << 5;
inline constexpr uint16_t kStatusGpsFault = 1U << 6;
inline constexpr uint16_t kStatusCamFault = 1U << 7;
inline constexpr uint16_t kStatusMotorFault = 1U << 8;
inline constexpr uint16_t kStatusPersonAlarm = 1U << 9;
inline constexpr uint16_t kStatusGeofence = 1U << 10;
inline constexpr uint16_t kStatusValidMask = 0x07FFU;

static_assert(kStatusEstop == kHwFaultEstop, "Hardware ESTOP bit mismatch");
static_assert(kStatusBumper == kHwFaultBumper, "Hardware BUMPER bit mismatch");
static_assert(kStatusImuFault == kHwFaultImu, "Hardware IMU_FAULT bit mismatch");
static_assert(kStatusMotorFault == kHwFaultMotor, "Hardware MOTOR_FAULT bit mismatch");

enum class FsmState : uint8_t
{
  INIT = 0,
  IDLE = 1,
  MANUAL = 2,
  AUTO = 3,
  FAULT = 4,
  ESTOP = 5,
};

enum class FsmReason : uint8_t
{
  NONE = 0,
  ESTOP_ACTIVE = 1,
  JOY_DISCONNECT = 2,
  BATT_CRITICAL = 3,
  TILT_SAFETY = 4,
  IMPACT_BUMPER = 5,
  MOTOR_STALL = 6,
  MCU_TIMEOUT = 7,
  IMU_FAULT = 8,
  GPS_FAULT = 9,
  CAM_FAULT = 10,
  GEOFENCE_BREACH = 11,
  PERSON_ALERT = 12,
};

inline const char * fsmStateName(FsmState s) noexcept
{
  static constexpr const char * kNames[] = {"INIT", "IDLE", "MANUAL", "AUTO", "FAULT", "ESTOP"};
  const auto idx = static_cast<size_t>(s);
  return idx < (sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "INIT";
}

inline const char * fsmReasonName(FsmReason r) noexcept
{
  static constexpr const char * kNames[] = {
    "NONE", "ESTOP_ACTIVE", "JOY_DISCONNECT", "BATT_CRITICAL", "TILT_SAFETY",
    "IMPACT_BUMPER", "MOTOR_STALL", "MCU_TIMEOUT", "IMU_FAULT", "GPS_FAULT",
    "CAM_FAULT", "GEOFENCE_BREACH", "PERSON_ALERT"
  };
  const auto idx = static_cast<size_t>(r);
  return idx < (sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "NONE";
}

#pragma pack(push, 1)

// Compact 35-byte telemetry payload (little-endian POD).
struct TelemetryPayload
{
  uint8_t ver_id = 0;         // [7:4] protocol version (0..15), [3:0] robot_id (0..15)
  uint8_t seq = 0;            // rolling sequence counter 0..255 (wrap-around)
  uint8_t fsm_state = 0;      // active FsmState
  uint8_t fsm_reason = 0;     // FsmReason transition/fault code
  uint16_t status_bits = 0;   // 16-bit bitmask (bits 0..10 active, 11..15 reserved=0)
  uint16_t cnt_bumper = 0;    // cumulative bumper/impact triggers (saturating)
  uint16_t cnt_stall = 0;     // cumulative motor stall events (saturating)
  uint16_t cnt_person = 0;    // cumulative person detection events (edge + cooldown)
  uint8_t persons_now = 0;    // current persons detected in latest frame
  int32_t dlat = 0;           // (lat - ref_lat) in 1e-6 deg
  int32_t dlon = 0;           // (lon - ref_lon) in 1e-6 deg
  uint16_t hacc = kHaccUnknownCm;  // horizontal accuracy (1-sigma) in cm (0.01 m/LSB)
  uint8_t sat_fix = 0;        // [7:5] fix_type (0..7), [4:0] num_sats (0..31)
  int16_t vx = 0;             // linear velocity in cm/s
  int16_t yaw_rate = 0;       // yaw rate in deg/s
  uint16_t heading = 0;       // compass/fused heading in 0.01 deg [0..35999]
  int16_t pitch = 0;          // pitch angle in 0.01 deg (cdeg, matches STM32 IMU)
  int16_t roll = 0;           // roll angle in 0.01 deg (cdeg, matches STM32 IMU)
  uint8_t batt_0v2 = 0;       // battery voltage in 0.2 V/LSB (0.0..51.0 V)
};

// Framed 40-byte binary telemetry packet: SOF(2) + LEN(1) + PAYLOAD(35) + CRC16(2).
struct TelemetryFrame
{
  uint8_t sof0 = kTelemSof0;
  uint8_t sof1 = kTelemSof1;
  uint8_t length = sizeof(TelemetryPayload);
  TelemetryPayload payload{};
  uint16_t crc16 = 0;
};

#pragma pack(pop)

inline constexpr size_t kTelemetryPayloadBytes = 35U;
inline constexpr size_t kTelemetryHeaderBytes = 3U;
inline constexpr size_t kTelemetryCrcBytes = 2U;
inline constexpr size_t kTelemetryFrameBytes =
  kTelemetryHeaderBytes + kTelemetryPayloadBytes + kTelemetryCrcBytes;

static_assert(sizeof(TelemetryPayload) == kTelemetryPayloadBytes, "TelemetryPayload must be 35 B");
static_assert(sizeof(TelemetryFrame) == kTelemetryFrameBytes, "TelemetryFrame must be 40 B");
static_assert(std::is_trivially_copyable_v<TelemetryPayload>);
static_assert(std::is_trivially_copyable_v<TelemetryFrame>);

// ============================================================================
// Bit-Packing, Clamping Unit Converters & CRC-16/CCITT-FALSE
// ============================================================================
inline constexpr uint8_t packVerId(uint8_t version, uint8_t robot_id) noexcept
{
  return static_cast<uint8_t>(((version & 0x0FU) << 4U) | (robot_id & 0x0FU));
}

inline constexpr uint8_t unpackVersion(uint8_t ver_id) noexcept
{
  return static_cast<uint8_t>((ver_id >> 4U) & 0x0FU);
}

inline constexpr uint8_t unpackRobotId(uint8_t ver_id) noexcept
{
  return static_cast<uint8_t>(ver_id & 0x0FU);
}

inline constexpr uint8_t packSatFix(uint8_t fix_type, uint8_t num_sats) noexcept
{
  const uint8_t f = (fix_type > 7U) ? 7U : fix_type;
  const uint8_t s = (num_sats > 31U) ? 31U : num_sats;
  return static_cast<uint8_t>((f << 5U) | s);
}

inline constexpr uint8_t unpackFixType(uint8_t sat_fix) noexcept
{
  return static_cast<uint8_t>((sat_fix >> 5U) & 0x07U);
}

inline constexpr uint8_t unpackNumSats(uint8_t sat_fix) noexcept
{
  return static_cast<uint8_t>(sat_fix & 0x1FU);
}

inline long long clampRound(double val, long long lo, long long hi) noexcept
{
  if (!std::isfinite(val)) {return 0LL;}
  const double clamped = std::clamp(val, static_cast<double>(lo), static_cast<double>(hi));
  return std::clamp<long long>(static_cast<long long>(std::round(clamped)), lo, hi);
}

inline uint8_t encodeBattery0v2(double voltage_v) noexcept
{
  if (!std::isfinite(voltage_v) || voltage_v <= 0.0) {return 0U;}
  return static_cast<uint8_t>(clampRound(voltage_v / 0.2, 0LL, 255LL));
}

inline double decodeBattery0v2(uint8_t raw) noexcept
{
  return static_cast<double>(raw) * 0.2;
}

inline int32_t encodeDeltaDeg1e6(double deg, double ref_deg) noexcept
{
  if (!std::isfinite(deg) || !std::isfinite(ref_deg)) {return 0;}
  return static_cast<int32_t>(
    clampRound(
      (deg - ref_deg) * 1e6,
      static_cast<long long>(std::numeric_limits<int32_t>::min()),
      static_cast<long long>(std::numeric_limits<int32_t>::max())));
}

inline uint16_t encodeHaccCm(double hacc_m) noexcept
{
  if (!std::isfinite(hacc_m) || hacc_m < 0.0) {return kHaccUnknownCm;}
  return static_cast<uint16_t>(clampRound(hacc_m * 100.0, 0LL, 65534LL));
}

inline int16_t encodeVxCmps(double vx_mps) noexcept
{
  return static_cast<int16_t>(clampRound(vx_mps * 100.0, -32768LL, 32767LL));
}

inline int16_t encodeYawRateDps(double yaw_rate_dps) noexcept
{
  return static_cast<int16_t>(clampRound(yaw_rate_dps, -32768LL, 32767LL));
}

inline uint16_t encodeHeadingCdeg(double heading_deg) noexcept
{
  if (!std::isfinite(heading_deg)) {return 0U;}
  double d = std::fmod(heading_deg, 360.0);
  if (d < 0.0) {d += 360.0;}
  const long long cdeg = clampRound(d * 100.0, 0LL, 36000LL);
  return (cdeg >= 36000LL || cdeg <= 0LL) ? 0U : static_cast<uint16_t>(cdeg);
}

inline int16_t encodeAngleCdeg(double angle_deg) noexcept
{
  return static_cast<int16_t>(clampRound(angle_deg * 100.0, -18000LL, 18000LL));
}

inline uint16_t crc16Ccitt(const uint8_t * data, size_t len) noexcept
{
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8U;
    for (int bit = 0; bit < 8; ++bit) {
      crc = ((crc & 0x8000U) != 0U) ?
        static_cast<uint16_t>((crc << 1U) ^ 0x1021U) :
        static_cast<uint16_t>(crc << 1U);
    }
  }
  return crc;
}

namespace codec_detail
{

inline void putU16Le(uint8_t * dst, uint16_t v) noexcept
{
  dst[0] = static_cast<uint8_t>(v & 0xFFU);
  dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

inline void putI16Le(uint8_t * dst, int16_t v) noexcept
{
  putU16Le(dst, static_cast<uint16_t>(v));
}

inline void putI32Le(uint8_t * dst, int32_t v) noexcept
{
  const auto u = static_cast<uint32_t>(v);
  dst[0] = static_cast<uint8_t>(u & 0xFFU);
  dst[1] = static_cast<uint8_t>((u >> 8U) & 0xFFU);
  dst[2] = static_cast<uint8_t>((u >> 16U) & 0xFFU);
  dst[3] = static_cast<uint8_t>((u >> 24U) & 0xFFU);
}

inline uint16_t getU16Le(const uint8_t * src) noexcept
{
  return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8U);
}

inline int16_t getI16Le(const uint8_t * src) noexcept
{
  return static_cast<int16_t>(getU16Le(src));
}

inline int32_t getI32Le(const uint8_t * src) noexcept
{
  const uint32_t u =
    static_cast<uint32_t>(src[0]) |
    (static_cast<uint32_t>(src[1]) << 8U) |
    (static_cast<uint32_t>(src[2]) << 16U) |
    (static_cast<uint32_t>(src[3]) << 24U);
  return static_cast<int32_t>(u);
}

}  // namespace codec_detail

// Symmetric little-endian frame encoder (strict-aliasing & alignment safe on x86_64 and aarch64).
// Returns encoded byte count (40), or 0 if buffer is null or too small.
inline size_t encodeTelemetry(
  const TelemetryPayload & p, uint8_t * out, size_t cap) noexcept
{
  if (out == nullptr || cap < kTelemetryFrameBytes) {return 0U;}

  out[0] = kTelemSof0;
  out[1] = kTelemSof1;
  out[2] = static_cast<uint8_t>(kTelemetryPayloadBytes);

  uint8_t * b = out + kTelemetryHeaderBytes;
  b[0] = p.ver_id;
  b[1] = p.seq;
  b[2] = p.fsm_state;
  b[3] = p.fsm_reason;
  codec_detail::putU16Le(b + 4, static_cast<uint16_t>(p.status_bits & kStatusValidMask));
  codec_detail::putU16Le(b + 6, p.cnt_bumper);
  codec_detail::putU16Le(b + 8, p.cnt_stall);
  codec_detail::putU16Le(b + 10, p.cnt_person);
  b[12] = p.persons_now;
  codec_detail::putI32Le(b + 13, p.dlat);
  codec_detail::putI32Le(b + 17, p.dlon);
  codec_detail::putU16Le(b + 21, p.hacc);
  b[23] = p.sat_fix;
  codec_detail::putI16Le(b + 24, p.vx);
  codec_detail::putI16Le(b + 26, p.yaw_rate);
  codec_detail::putU16Le(b + 28, (p.heading < 36000U) ? p.heading : 0U);
  codec_detail::putI16Le(b + 30, std::clamp<int16_t>(p.pitch, -18000, 18000));
  codec_detail::putI16Le(b + 32, std::clamp<int16_t>(p.roll, -18000, 18000));
  b[34] = p.batt_0v2;

  const uint16_t crc = crc16Ccitt(out, kTelemetryHeaderBytes + kTelemetryPayloadBytes);
  codec_detail::putU16Le(out + kTelemetryHeaderBytes + kTelemetryPayloadBytes, crc);
  return kTelemetryFrameBytes;
}

// Symmetric frame decoder with SOF, length, reserved-bit, and CRC-16 validation.
inline bool decodeTelemetry(
  const uint8_t * buf, size_t len, TelemetryPayload & out) noexcept
{
  if (buf == nullptr || len < kTelemetryFrameBytes) {return false;}
  if (buf[0] != kTelemSof0 || buf[1] != kTelemSof1) {return false;}
  if (buf[2] != static_cast<uint8_t>(kTelemetryPayloadBytes)) {return false;}

  const uint16_t expected_crc = crc16Ccitt(buf, kTelemetryHeaderBytes + kTelemetryPayloadBytes);
  const uint16_t got_crc = codec_detail::getU16Le(
    buf + kTelemetryHeaderBytes + kTelemetryPayloadBytes);
  if (got_crc != expected_crc) {return false;}

  const uint8_t * b = buf + kTelemetryHeaderBytes;
  out.ver_id = b[0];
  out.seq = b[1];
  out.fsm_state = b[2];
  out.fsm_reason = b[3];
  out.status_bits = static_cast<uint16_t>(codec_detail::getU16Le(b + 4) & kStatusValidMask);
  out.cnt_bumper = codec_detail::getU16Le(b + 6);
  out.cnt_stall = codec_detail::getU16Le(b + 8);
  out.cnt_person = codec_detail::getU16Le(b + 10);
  out.persons_now = b[12];
  out.dlat = codec_detail::getI32Le(b + 13);
  out.dlon = codec_detail::getI32Le(b + 17);
  out.hacc = codec_detail::getU16Le(b + 21);
  out.sat_fix = b[23];
  out.vx = codec_detail::getI16Le(b + 24);
  out.yaw_rate = codec_detail::getI16Le(b + 26);
  out.heading = codec_detail::getU16Le(b + 28);
  out.pitch = codec_detail::getI16Le(b + 30);
  out.roll = codec_detail::getI16Le(b + 32);
  out.batt_0v2 = b[34];
  return true;
}

// Zero-allocation streaming frame decoder for byte-oriented links (UART/radio/TCP).
// Resynchronizes automatically after noise, corrupt CRC, or truncated partial frames.
class TelemetryStreamDecoder
{
public:
  template<typename Callback>
  void feed(const uint8_t * data, size_t len, Callback && on_frame)
  {
    if (data == nullptr || len == 0U) {return;}
    for (size_t i = 0; i < len; ++i) {
      pushByte(data[i], on_frame);
    }
  }

  void reset() noexcept {pos_ = 0U;}
  uint64_t decodedCount() const noexcept {return decoded_;}
  uint64_t rejectedCount() const noexcept {return rejected_;}

private:
  template<typename Callback>
  void pushByte(uint8_t b, Callback && on_frame)
  {
    if (pos_ == 0U) {
      if (b == kTelemSof0) {buf_[pos_++] = b;}
      return;
    }
    if (pos_ == 1U) {
      if (b == kTelemSof1) {
        buf_[pos_++] = b;
      } else {
        pos_ = (b == kTelemSof0) ? 1U : 0U;
      }
      return;
    }
    if (pos_ == 2U && b != static_cast<uint8_t>(kTelemetryPayloadBytes)) {
      ++rejected_;
      resyncFrom(1U);
      pushByte(b, on_frame);
      return;
    }

    buf_[pos_++] = b;
    if (pos_ < kTelemetryFrameBytes) {return;}

    TelemetryPayload payload{};
    if (decodeTelemetry(buf_.data(), kTelemetryFrameBytes, payload)) {
      ++decoded_;
      pos_ = 0U;
      on_frame(payload);
    } else {
      ++rejected_;
      resyncFrom(1U);
    }
  }

  void resyncFrom(size_t start) noexcept
  {
    for (size_t i = start; i < pos_; ++i) {
      if (buf_[i] != kTelemSof0) {continue;}
      if (i + 1U < pos_ && buf_[i + 1U] != kTelemSof1) {continue;}
      if (i + 2U < pos_ && buf_[i + 2U] != static_cast<uint8_t>(kTelemetryPayloadBytes)) {
        continue;
      }
      const size_t rem = pos_ - i;
      std::memmove(buf_.data(), buf_.data() + i, rem);
      pos_ = rem;
      return;
    }
    pos_ = 0U;
  }

  std::array<uint8_t, kTelemetryFrameBytes> buf_{};
  size_t pos_ = 0U;
  uint64_t decoded_ = 0U;
  uint64_t rejected_ = 0U;
};

// Minimal zero-allocation extractor for patrol_perception /perception/detections_json 2D payload.
// Reads "counts":{"person":N} first; falls back to counting "label":"person" entries.
inline int extractPersonCountJson(std::string_view json) noexcept
{
  const size_t counts_pos = json.find("\"counts\"");
  if (counts_pos != std::string_view::npos) {
    const size_t open_brace = json.find('{', counts_pos);
    const size_t close_brace =
      (open_brace != std::string_view::npos) ? json.find('}', open_brace) : std::string_view::npos;
    if (open_brace != std::string_view::npos && close_brace != std::string_view::npos) {
      const std::string_view counts_obj = json.substr(open_brace, close_brace - open_brace + 1U);
      const size_t key_pos = counts_obj.find("\"person\"");
      if (key_pos == std::string_view::npos) {return 0;}
      const size_t colon = counts_obj.find(':', key_pos + 8U);
      if (colon != std::string_view::npos) {
        size_t i = colon + 1U;
        while (i < counts_obj.size() &&
          std::isspace(static_cast<unsigned char>(counts_obj[i])) != 0) {++i;}
        int val = 0;
        bool has_digit = false;
        while (i < counts_obj.size() &&
          std::isdigit(static_cast<unsigned char>(counts_obj[i])) != 0)
        {
          has_digit = true;
          val = std::min(255, val * 10 + (counts_obj[i] - '0'));
          ++i;
        }
        return has_digit ? val : 0;
      }
    }
  }

  int count = 0;
  size_t pos = 0;
  constexpr std::string_view kNeedle = "\"label\":\"person\"";
  while ((pos = json.find(kNeedle, pos)) != std::string_view::npos) {
    if (count < 255) {++count;}
    pos += kNeedle.size();
  }
  return count;
}

// ============================================================================
// PerceptionSubIntegrator: /perception/detections_json -> person counts & CAM_FAULT
// ============================================================================
struct PerceptionConfig
{
  double cam_timeout_sec = 3.0;
  double person_cooldown_sec = 5.0;

  bool isValid() const noexcept
  {
    return std::isfinite(cam_timeout_sec) && cam_timeout_sec > 0.0 &&
           std::isfinite(person_cooldown_sec) && person_cooldown_sec >= 0.0;
  }
};

struct PerceptionState
{
  bool cam_fresh = false;
  bool cam_fault = true;
  bool person_alarm = false;
  uint8_t persons_now = 0U;
  uint16_t cnt_person = 0U;
};

class PerceptionSubIntegrator
{
public:
  explicit PerceptionSubIntegrator(const PerceptionConfig & cfg = PerceptionConfig{})
  : cam_timeout_ns_(static_cast<int64_t>(cfg.cam_timeout_sec * 1e9)),
    person_cooldown_ns_(static_cast<int64_t>(cfg.person_cooldown_sec * 1e9))
  {}

  void onDetectionsJson(std::string_view json, int64_t now_ns) noexcept
  {
    onPersonCount(extractPersonCountJson(json), now_ns);
  }

  void onPersonCount(int persons_now, int64_t now_ns) noexcept
  {
    has_cam_ = true;
    last_cam_ns_ = now_ns;
    const uint8_t cur = static_cast<uint8_t>(std::clamp(persons_now, 0, 255));
    if (cur > 0U && prev_persons_now_ == 0U &&
      (!has_person_evt_ || (now_ns - last_person_evt_ns_) >= person_cooldown_ns_))
    {
      if (cnt_person_ < 65535U) {++cnt_person_;}
      has_person_evt_ = true;
      last_person_evt_ns_ = now_ns;
    }
    prev_persons_now_ = cur;
    persons_now_ = cur;
  }

  PerceptionState evaluate(int64_t now_ns) noexcept
  {
    const bool fresh = has_cam_ && (now_ns - last_cam_ns_) <= cam_timeout_ns_;
    const uint8_t cur = fresh ? persons_now_ : 0U;
    if (!fresh) {prev_persons_now_ = 0U;}
    return {fresh, !fresh, cur > 0U, cur, cnt_person_};
  }

  void resetCounter() noexcept {cnt_person_ = 0U;}

private:
  int64_t cam_timeout_ns_ = 3000000000LL;
  int64_t person_cooldown_ns_ = 5000000000LL;
  bool has_cam_ = false, has_person_evt_ = false;
  uint8_t persons_now_ = 0U, prev_persons_now_ = 0U;
  uint16_t cnt_person_ = 0U;
  int64_t last_cam_ns_ = 0, last_person_evt_ns_ = 0;
};

// ============================================================================
// LowLevelIntegrator: Health, FSM & Compact Binary Telemetry Sub-Integrator
// ============================================================================
struct LowLevelConfig
{
  uint8_t protocol_version = kTelemProtoVersion;
  uint8_t robot_id = 1U;
  double mcu_timeout_sec = 0.5;
  double gps_timeout_sec = 2.5;
  double cam_timeout_sec = 3.0;
  double batt_timeout_sec = 5.0;
  double person_cooldown_sec = 5.0;
  double bumper_cooldown_sec = 1.0;
  double stall_duration_sec = 0.5;
  int stall_pwm_thresh = 800;       // STM32 PWM (|pwm| out of 4080)
  double stall_rpm_thresh = 3.0;    // wheel RPM considered stalled under PWM drive
  double batt_low_v = 21.6;         // 6S LiPo low threshold (3.6 V/cell)
  double batt_critical_v = 19.8;    // 6S LiPo critical threshold (3.3 V/cell)
  double gps_hdop_scale_m = 1.5;
  double gps_min_std_m = 1.5;
  double geofence_radius_m = 0.0;   // 0 = disabled
  bool has_ref_latlon = false;
  double ref_lat_deg = 0.0;
  double ref_lon_deg = 0.0;

  bool isValid() const noexcept
  {
    const auto pos = [](double v) {return std::isfinite(v) && v > 0.0;};
    return protocol_version <= 15U && robot_id <= 15U &&
           pos(mcu_timeout_sec) && pos(gps_timeout_sec) && pos(cam_timeout_sec) &&
           pos(batt_timeout_sec) &&
           std::isfinite(person_cooldown_sec) && person_cooldown_sec >= 0.0 &&
           std::isfinite(bumper_cooldown_sec) && bumper_cooldown_sec >= 0.0 &&
           pos(stall_duration_sec) && stall_pwm_thresh > 0 &&
           std::isfinite(stall_rpm_thresh) && stall_rpm_thresh >= 0.0 &&
           pos(batt_low_v) && pos(batt_critical_v) && batt_low_v > batt_critical_v &&
           pos(gps_hdop_scale_m) && pos(gps_min_std_m) &&
           std::isfinite(geofence_radius_m) && geofence_radius_m >= 0.0 &&
           (!has_ref_latlon ||
           (std::isfinite(ref_lat_deg) && std::isfinite(ref_lon_deg) &&
           ref_lat_deg >= -90.0 && ref_lat_deg <= 90.0 &&
           ref_lon_deg >= -180.0 && ref_lon_deg <= 180.0));
  }
};

class LowLevelIntegrator
{
public:
  explicit LowLevelIntegrator(const LowLevelConfig & cfg = LowLevelConfig{})
  : cfg_(cfg),
    mcu_timeout_ns_(secToNs(cfg.mcu_timeout_sec)),
    gps_timeout_ns_(secToNs(cfg.gps_timeout_sec)),
    batt_timeout_ns_(secToNs(cfg.batt_timeout_sec)),
    bumper_cooldown_ns_(secToNs(cfg.bumper_cooldown_sec)),
    stall_duration_ns_(secToNs(cfg.stall_duration_sec)),
    perception_({cfg.cam_timeout_sec, cfg.person_cooldown_sec})
  {
    if (cfg_.has_ref_latlon) {
      has_ref_ = true;
      ref_lat_ = cfg_.ref_lat_deg;
      ref_lon_ = cfg_.ref_lon_deg;
    }
  }

  void onMcuStatus(const LowLevelMcuStatus & st, int64_t now_ns) noexcept
  {
    has_mcu_ = true;
    last_mcu_ns_ = now_ns;
    mcu_flags_ = st.flags;
    mcu_mode_ = st.mode;

    imu_ok_ = (st.flags & proto::kFlagImuOk) != 0U;
    tilt_active_ = (st.flags & proto::kFlagTilt) != 0U;
    const bool impact_now = (st.flags & proto::kFlagImpact) != 0U;
    if (impact_now && !prev_impact_ &&
      (!has_bumper_evt_ || (now_ns - last_bumper_ns_) >= bumper_cooldown_ns_))
    {
      if (cnt_bumper_ < 65535U) {++cnt_bumper_;}
      has_bumper_evt_ = true;
      last_bumper_ns_ = now_ns;
    }
    prev_impact_ = impact_now;
    bumper_active_ = impact_now;

    // Motor stall detection: significant PWM drive with near-zero wheel RPM on either side.
    const bool side_stalling =
      (std::abs(static_cast<int>(st.pwm_l)) >= cfg_.stall_pwm_thresh &&
      std::abs(st.rpm_l) <= cfg_.stall_rpm_thresh) ||
      (std::abs(static_cast<int>(st.pwm_r)) >= cfg_.stall_pwm_thresh &&
      std::abs(st.rpm_r) <= cfg_.stall_rpm_thresh);

    if (side_stalling) {
      if (!stall_timing_) {
        stall_timing_ = true;
        stall_start_ns_ = now_ns;
      } else if (!stall_active_ && (now_ns - stall_start_ns_) >= stall_duration_ns_) {
        stall_active_ = true;
        if (cnt_stall_ < 65535U) {++cnt_stall_;}
      }
    } else {
      stall_timing_ = false;
      stall_active_ = false;
    }

    if (std::isfinite(st.vx_mps)) {
      vx_mps_ = st.vx_mps;
    }
  }

  void onMotionState(
    double vx_mps, double yaw_rate_dps, double heading_deg,
    double pitch_deg, double roll_deg, bool imu_valid) noexcept
  {
    has_ext_motion_ = true;
    ext_imu_valid_ = imu_valid;
    if (std::isfinite(vx_mps)) {vx_mps_ = vx_mps;}
    if (imu_valid) {
      yaw_rate_dps_ = std::isfinite(yaw_rate_dps) ? yaw_rate_dps : 0.0;
      heading_cdeg_ = encodeHeadingCdeg(heading_deg);
      pitch_cdeg_ = encodeAngleCdeg(pitch_deg);
      roll_cdeg_ = encodeAngleCdeg(roll_deg);
    }
  }

  void onStmTelem(const proto::TelemPacket & t, double odom_vx_mps, int64_t now_ns) noexcept
  {
    LowLevelMcuStatus st{};
    st.seq = t.seq;
    st.tick_ms = t.tick_ms;
    st.mode = t.mode;
    st.flags = t.flags;
    st.pwm_l = t.pwmL;
    st.pwm_r = t.pwmR;
    st.rpm_l =
      0.5 * (std::abs(static_cast<double>(t.rpm10[0])) +
      std::abs(static_cast<double>(t.rpm10[1]))) * 0.1;
    st.rpm_r =
      0.5 * (std::abs(static_cast<double>(t.rpm10[2])) +
      std::abs(static_cast<double>(t.rpm10[3]))) * 0.1;
    st.vx_mps = std::isfinite(odom_vx_mps) ? odom_vx_mps : 0.0;
    onMcuStatus(st, now_ns);

    has_ext_motion_ = false;
    if (imu_ok_) {
      heading_cdeg_ = (t.heading_cdeg < 36000U) ? t.heading_cdeg : 0U;
      yaw_rate_dps_ = static_cast<double>(t.gz_dps10) * 0.1;
      roll_cdeg_ = std::clamp<int16_t>(t.roll_cdeg, -18000, 18000);
      pitch_cdeg_ = std::clamp<int16_t>(t.pitch_cdeg, -18000, 18000);
    }
  }

  void onGpsFix(
    double lat_deg, double lon_deg, int fix_type, double hacc_m, int64_t now_ns) noexcept
  {
    const bool valid =
      std::isfinite(lat_deg) && std::isfinite(lon_deg) &&
      lat_deg >= -90.0 && lat_deg <= 90.0 && lon_deg >= -180.0 && lon_deg <= 180.0 &&
      !(std::abs(lat_deg) < 1e-6 && std::abs(lon_deg) < 1e-6) && fix_type > 0;
    if (!valid) {
      gps_fix_type_ = 0U;
      return;
    }
    if (!has_ref_) {
      has_ref_ = true;
      ref_lat_ = lat_deg;
      ref_lon_ = lon_deg;
    }
    has_gps_ = true;
    last_gps_ns_ = now_ns;
    lat_deg_ = lat_deg;
    lon_deg_ = lon_deg;
    gps_fix_type_ = static_cast<uint8_t>(std::clamp(fix_type, 0, 7));
    if (std::isfinite(hacc_m) && hacc_m >= 0.0) {
      gps_hacc_m_ = hacc_m;
    }
  }

  void onGpsHdop(double hdop, int64_t now_ns) noexcept
  {
    if (!std::isfinite(hdop) || hdop <= 0.0) {return;}
    last_hdop_ns_ = now_ns;
    gps_hdop_ = hdop;
  }

  void onGpsSatellites(int sats, int64_t now_ns) noexcept
  {
    if (sats < 0) {return;}
    last_sat_ns_ = now_ns;
    gps_sats_ = static_cast<uint8_t>(std::clamp(sats, 0, 31));
  }

  void onPerceptionPersons(int persons_now, int64_t now_ns) noexcept
  {
    use_ext_perception_ = false;
    perception_.onPersonCount(persons_now, now_ns);
  }

  void onPerceptionState(const PerceptionState & state) noexcept
  {
    use_ext_perception_ = true;
    ext_perception_ = state;
  }

  void setRefLatLon(double ref_lat_deg, double ref_lon_deg) noexcept
  {
    if (cfg_.has_ref_latlon) {return;}  // preserve explicit fixed ref_lat/ref_lon
    if (!std::isfinite(ref_lat_deg) || !std::isfinite(ref_lon_deg) ||
      ref_lat_deg < -90.0 || ref_lat_deg > 90.0 ||
      ref_lon_deg < -180.0 || ref_lon_deg > 180.0 ||
      (std::abs(ref_lat_deg) < 1e-6 && std::abs(ref_lon_deg) < 1e-6))
    {
      return;
    }
    has_ref_ = true;
    ref_lat_ = ref_lat_deg;
    ref_lon_ = ref_lon_deg;
  }

  void resetCounters() noexcept
  {
    cnt_bumper_ = 0U;
    cnt_stall_ = 0U;
    perception_.resetCounter();
    ext_perception_.cnt_person = 0U;
  }

  void onBatteryVoltage(double voltage_v, int64_t now_ns) noexcept
  {
    if (!std::isfinite(voltage_v) || voltage_v < 0.0) {return;}
    has_batt_ = true;
    last_batt_ns_ = now_ns;
    batt_v_ = voltage_v;
  }

  void onSafetyInput(bool estop_active, bool joy_disconnect_hold) noexcept
  {
    estop_active_ = estop_active;
    joy_disconnect_hold_ = joy_disconnect_hold;
  }

  TelemetryPayload buildTelemetry(int64_t now_ns) noexcept
  {
    TelemetryPayload p{};
    p.ver_id = packVerId(cfg_.protocol_version, cfg_.robot_id);
    p.seq = seq_++;

    const bool mcu_fresh = has_mcu_ && (now_ns - last_mcu_ns_) <= mcu_timeout_ns_;
    const bool gps_fresh =
      has_gps_ && gps_fix_type_ > 0U && (now_ns - last_gps_ns_) <= gps_timeout_ns_;
    const PerceptionState perc =
      use_ext_perception_ ? ext_perception_ : perception_.evaluate(now_ns);
    const bool cam_fresh = perc.cam_fresh;
    const bool batt_fresh = has_batt_ && (now_ns - last_batt_ns_) <= batt_timeout_ns_;
    const bool imu_healthy = has_ext_motion_ ? (imu_ok_ && ext_imu_valid_) : imu_ok_;

    uint16_t bits = 0U;
    if (estop_active_) {bits |= kStatusEstop;}
    if (mcu_fresh && bumper_active_) {bits |= kStatusBumper;}
    if (mcu_fresh && stall_active_) {bits |= kStatusStall;}
    if (batt_fresh && batt_v_ > 0.0) {
      if (batt_v_ <= cfg_.batt_low_v) {bits |= kStatusBattLow;}
      if (batt_v_ <= cfg_.batt_critical_v) {bits |= kStatusBattCritical;}
    }
    if (!mcu_fresh || !imu_healthy) {bits |= kStatusImuFault;}
    if (!gps_fresh) {bits |= kStatusGpsFault;}
    if (!cam_fresh) {bits |= kStatusCamFault;}
    if (!mcu_fresh || tilt_active_ || stall_active_) {bits |= kStatusMotorFault;}

    const uint8_t cur_persons = perc.persons_now;
    if (perc.person_alarm) {bits |= kStatusPersonAlarm;}

    bool geofence_breach = false;
    if (gps_fresh && has_ref_ && cfg_.geofence_radius_m > 0.0) {
      const double dlat_m = (lat_deg_ - ref_lat_) * 111132.92;
      const double cos_lat = std::cos(ref_lat_ * (3.14159265358979323846 / 180.0));
      const double dlon_m = (lon_deg_ - ref_lon_) * 111319.49 * cos_lat;
      if (std::hypot(dlat_m, dlon_m) > cfg_.geofence_radius_m) {
        geofence_breach = true;
        bits |= kStatusGeofence;
      }
    }

    // Deterministic FSM state & primary reason resolution.
    FsmState state = FsmState::INIT;
    FsmReason reason = FsmReason::NONE;
    if (estop_active_) {
      state = FsmState::ESTOP;
      reason = FsmReason::ESTOP_ACTIVE;
    } else if (batt_fresh && batt_v_ > 0.0 && batt_v_ <= cfg_.batt_critical_v) {
      state = FsmState::FAULT;
      reason = FsmReason::BATT_CRITICAL;
    } else if (mcu_fresh && tilt_active_) {
      state = FsmState::FAULT;
      reason = FsmReason::TILT_SAFETY;
    } else if (mcu_fresh && stall_active_) {
      state = FsmState::FAULT;
      reason = FsmReason::MOTOR_STALL;
    } else if (joy_disconnect_hold_) {
      state = FsmState::IDLE;
      reason = FsmReason::JOY_DISCONNECT;
    } else if (!mcu_fresh) {
      state = has_mcu_ ? FsmState::FAULT : FsmState::IDLE;
      reason = FsmReason::MCU_TIMEOUT;
    } else {
      state = (mcu_mode_ == proto::kModeAuto) ? FsmState::AUTO : FsmState::MANUAL;
      if (bumper_active_) {reason = FsmReason::IMPACT_BUMPER;} else if (geofence_breach) {
        reason = FsmReason::GEOFENCE_BREACH;
      } else if (cur_persons > 0U) {reason = FsmReason::PERSON_ALERT;} else if (!imu_healthy) {
        reason = FsmReason::IMU_FAULT;
      } else if (!gps_fresh) {reason = FsmReason::GPS_FAULT;} else if (!cam_fresh) {
        reason = FsmReason::CAM_FAULT;
      }
    }

    p.fsm_state = static_cast<uint8_t>(state);
    p.fsm_reason = static_cast<uint8_t>(reason);
    p.status_bits = static_cast<uint16_t>(bits & kStatusValidMask);
    p.cnt_bumper = cnt_bumper_;
    p.cnt_stall = cnt_stall_;
    p.cnt_person = perc.cnt_person;
    p.persons_now = cur_persons;

    if (gps_fresh && has_ref_) {
      p.dlat = encodeDeltaDeg1e6(lat_deg_, ref_lat_);
      p.dlon = encodeDeltaDeg1e6(lon_deg_, ref_lon_);
      double hacc_m = gps_hacc_m_;
      if (hacc_m < 0.0 && gps_hdop_ > 0.0 && (now_ns - last_hdop_ns_) <= gps_timeout_ns_) {
        hacc_m = std::max(cfg_.gps_min_std_m, gps_hdop_ * cfg_.gps_hdop_scale_m);
      }
      p.hacc = encodeHaccCm(hacc_m);
      const uint8_t sats = ((now_ns - last_sat_ns_) <= gps_timeout_ns_) ? gps_sats_ : 0U;
      p.sat_fix = packSatFix(gps_fix_type_, sats);
    } else {
      p.dlat = 0;
      p.dlon = 0;
      p.hacc = kHaccUnknownCm;
      p.sat_fix = packSatFix(0U, 0U);
    }

    if (mcu_fresh) {
      p.vx = encodeVxCmps(vx_mps_);
      p.yaw_rate = imu_healthy ? encodeYawRateDps(yaw_rate_dps_) : 0;
      p.heading = imu_healthy ? heading_cdeg_ : 0U;
      p.pitch = imu_healthy ? pitch_cdeg_ : 0;
      p.roll = imu_healthy ? roll_cdeg_ : 0;
    }

    p.batt_0v2 = batt_fresh ? encodeBattery0v2(batt_v_) : 0U;
    last_payload_ = p;
    return p;
  }

  const TelemetryPayload & lastPayload() const noexcept {return last_payload_;}
  bool isMcuFresh(int64_t now_ns) const noexcept
  {
    return has_mcu_ && (now_ns - last_mcu_ns_) <= mcu_timeout_ns_;
  }
  bool hasRefLatLon() const noexcept {return has_ref_;}
  double refLatDeg() const noexcept {return ref_lat_;}
  double refLonDeg() const noexcept {return ref_lon_;}

private:
  static constexpr int64_t secToNs(double s) noexcept
  {
    return static_cast<int64_t>(s * 1e9);
  }

  LowLevelConfig cfg_;
  int64_t mcu_timeout_ns_ = 0;
  int64_t gps_timeout_ns_ = 0;
  int64_t batt_timeout_ns_ = 0;
  int64_t bumper_cooldown_ns_ = 0;
  int64_t stall_duration_ns_ = 0;
  PerceptionSubIntegrator perception_;

  uint8_t seq_ = 0U;
  bool has_mcu_ = false, imu_ok_ = false, tilt_active_ = false;
  bool has_ext_motion_ = false, ext_imu_valid_ = false;
  bool bumper_active_ = false, prev_impact_ = false, has_bumper_evt_ = false;
  bool stall_timing_ = false, stall_active_ = false;
  uint8_t mcu_flags_ = 0U, mcu_mode_ = proto::kModeManual;
  int64_t last_mcu_ns_ = 0, last_bumper_ns_ = 0, stall_start_ns_ = 0;
  uint16_t cnt_bumper_ = 0U, cnt_stall_ = 0U;
  double vx_mps_ = 0.0, yaw_rate_dps_ = 0.0;
  uint16_t heading_cdeg_ = 0U;
  int16_t pitch_cdeg_ = 0, roll_cdeg_ = 0;

  bool has_ref_ = false, has_gps_ = false;
  double ref_lat_ = 0.0, ref_lon_ = 0.0, lat_deg_ = 0.0, lon_deg_ = 0.0;
  double gps_hacc_m_ = -1.0, gps_hdop_ = -1.0;
  uint8_t gps_fix_type_ = 0U, gps_sats_ = 0U;
  int64_t last_gps_ns_ = 0, last_hdop_ns_ = 0, last_sat_ns_ = 0;

  bool use_ext_perception_ = false;
  PerceptionState ext_perception_{};

  bool has_batt_ = false;
  double batt_v_ = 0.0;
  int64_t last_batt_ns_ = 0;

  bool estop_active_ = false, joy_disconnect_hold_ = false;
  TelemetryPayload last_payload_{};
};

}  // namespace patrol_bridge
