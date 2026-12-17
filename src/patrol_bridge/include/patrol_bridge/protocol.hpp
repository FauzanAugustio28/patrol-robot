// protocol.hpp - Shared binary UDP packet format with STM32F407 + W5500 firmware.
// Must remain byte-for-byte identical to firmware/PatrolSTM/Core/Inc/protocol.h.
#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace patrol_bridge::proto
{

inline constexpr char kDefaultStmIp[] = "192.168.0.50";
inline constexpr uint16_t kDefaultCmdPort = 5000U, kDefaultTelemPort = 5001U;
inline constexpr uint8_t kCmdMagic0 = 0xAAU, kCmdMagic1 = 0x55U;
inline constexpr uint8_t kTelemMagic0 = 0xBBU, kTelemMagic1 = 0x66U;

inline constexpr uint8_t kFlagImuOk = 0x01U, kFlagCmdActive = 0x02U, kFlagLinkUp = 0x04U;
inline constexpr uint8_t kFlagDiag = 0x08U, kFlagAcsOk = 0x10U, kFlagTilt = 0x20U;
inline constexpr uint8_t kFlagImpact = 0x40U, kFlagHold = 0x80U;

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

inline constexpr uint8_t kBtnManual = 0x01U, kBtnAuto = 0x02U, kBtnEstop = 0x04U;
inline constexpr uint8_t kModeManual = 0U, kModeAuto = 1U;

#pragma pack(push, 1)

struct CmdPacket
{
  uint8_t magic0, magic1, seq;
  int16_t v;        // forward(+)/reverse(-) -1000..+1000
  int16_t w;        // turn left(+)/right(-) -1000..+1000
  uint8_t diag;     // 0 = normal, 1..8 = single PWM channel test
  uint8_t btn;      // level bits: kBtnManual | kBtnAuto | kBtnEstop
  uint16_t crc16;   // CRC-16/CCITT-FALSE of preceding bytes
};

struct TelemPacket
{
  uint8_t magic0, magic1, seq, flags;
  uint32_t tick_ms;
  uint16_t status_bits;
  uint16_t cnt_bumper;
  uint16_t cnt_stall;
  int16_t pwmL, pwmR;
  int32_t enc[4];         // FL, RL, FR, RR
  int16_t rpm10[4];       // RPM x10 (FL, RL, FR, RR)
  int16_t vx_cms;         // linear velocity (cm/s)
  int16_t yaw_rate_dps;   // yaw rate (deg/s)
  int16_t acs_cA[2];      // ACS758 current x100 A
  uint16_t heading_cdeg;  // compass heading x100 deg [0..35999]
  int16_t gz_dps10;       // gyro Z x10 deg/s
  int16_t ax_cmps2, ay_cmps2;
  int16_t roll_cdeg, pitch_cdeg;
  uint8_t batt_0v2;       // battery voltage in 0.2 V/LSB (0 = unmeasured)
  uint8_t mode;
  uint16_t crc16;         // CRC-16/CCITT-FALSE of preceding bytes
};

#pragma pack(pop)

static_assert(sizeof(CmdPacket) == 11, "CmdPacket must be 11 bytes");
static_assert(sizeof(TelemPacket) == 66, "TelemPacket must be 66 bytes");
static_assert(std::is_trivially_copyable_v<CmdPacket>);
static_assert(std::is_trivially_copyable_v<TelemPacket>);

inline uint16_t crc16Ccitt(const void * data, size_t len) noexcept
{
  const auto * b = static_cast<const uint8_t *>(data);
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(static_cast<uint16_t>(b[i]) << 8U);
    for (int bit = 0; bit < 8; ++bit) {
      crc = ((crc & 0x8000U) != 0U) ?
        static_cast<uint16_t>((crc << 1U) ^ 0x1021U) :
        static_cast<uint16_t>(crc << 1U);
    }
  }
  return crc;
}

}  // namespace patrol_bridge::proto
