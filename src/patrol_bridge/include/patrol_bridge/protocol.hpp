// protocol.hpp - Binary UDP packet format shared with STM32F407 + W5500 firmware.
// Must remain byte-for-byte identical to firmware/PatrolSTM/Core/Inc/protocol.h.
#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace patrol_bridge::proto
{

inline constexpr char kDefaultStmIp[] = "192.168.0.50";
inline constexpr uint16_t kDefaultCmdPort = 5000, kDefaultTelemPort = 5001;
inline constexpr uint8_t kCmdMagic0 = 0xAA, kCmdMagic1 = 0x55;
inline constexpr uint8_t kTelemMagic0 = 0xBB, kTelemMagic1 = 0x66;
inline constexpr uint8_t kFlagImuOk = 0x01, kFlagCmdActive = 0x02, kFlagLinkUp = 0x04;
inline constexpr uint8_t kFlagDiag = 0x08, kFlagAcsOk = 0x10, kFlagTilt = 0x20;
inline constexpr uint8_t kFlagImpact = 0x40, kFlagHold = 0x80;
inline constexpr uint8_t kBtnManual = 0x01, kBtnAuto = 0x02;
inline constexpr uint8_t kModeManual = 0, kModeAuto = 1;

#pragma pack(push, 1)

struct CmdPacket
{
  uint8_t magic0, magic1, seq;
  int16_t v;       // forward(+)/reverse(-) -1000..+1000
  int16_t w;       // turn left(+)/right(-) -1000..+1000
  uint8_t diag;    // 0 = normal, 1..8 = single PWM channel test
  uint8_t btn;     // level bits: kBtnManual | kBtnAuto
  uint8_t chk;     // XOR of all preceding bytes
};

struct TelemPacket
{
  uint8_t magic0, magic1, seq, flags;
  uint32_t tick_ms;
  int16_t pwmL, pwmR;
  int32_t enc[4];         // FL, RL, FR, RR
  int16_t rpm10[4];       // RPM x10 (FL, RL, FR, RR)
  int16_t acs_cA[2];      // ACS758 current x100 A
  uint16_t heading_cdeg;  // compass heading x100 deg [0..35999]
  int16_t gz_dps10;       // gyro Z x10 deg/s
  int16_t ax_cmps2, ay_cmps2;
  int16_t roll_cdeg, pitch_cdeg;
  uint8_t mode, chk;
};

#pragma pack(pop)

static_assert(sizeof(CmdPacket) == 10, "CmdPacket must be 10 bytes");
static_assert(sizeof(TelemPacket) == 54, "TelemPacket must be 54 bytes");
static_assert(std::is_trivially_copyable_v<CmdPacket>);
static_assert(std::is_trivially_copyable_v<TelemPacket>);

inline uint8_t xorChecksum(const void * data, size_t len) noexcept
{
  const auto * b = static_cast<const uint8_t *>(data);
  uint8_t acc = 0;
  for (size_t i = 0; i < len; ++i) {
    acc ^= b[i];
  }
  return acc;
}

}  // namespace patrol_bridge::proto
