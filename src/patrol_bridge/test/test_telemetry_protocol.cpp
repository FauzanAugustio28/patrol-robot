// Copyright 2026 Patrol Robot Workspace
// Unit tests for compact binary telemetry codec (CRC-16) and LowLevelIntegrator.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "patrol_bridge/telemetry_protocol.hpp"

namespace
{

using patrol_bridge::FsmReason;
using patrol_bridge::FsmState;
using patrol_bridge::LowLevelConfig;
using patrol_bridge::LowLevelIntegrator;
using patrol_bridge::TelemetryFrame;
using patrol_bridge::TelemetryPayload;
using patrol_bridge::TelemetryStreamDecoder;
using patrol_bridge::decodeBattery0v2;
using patrol_bridge::decodeTelemetry;
using patrol_bridge::encodeAngleCdeg;
using patrol_bridge::encodeBattery0v2;
using patrol_bridge::encodeDeltaDeg1e6;
using patrol_bridge::encodeHaccCm;
using patrol_bridge::encodeHeadingCdeg;
using patrol_bridge::encodeTelemetry;
using patrol_bridge::encodeVxCmps;
using patrol_bridge::encodeYawRateDps;
using patrol_bridge::extractPersonCountJson;
using patrol_bridge::packSatFix;
using patrol_bridge::packVerId;
using patrol_bridge::unpackFixType;
using patrol_bridge::unpackNumSats;
using patrol_bridge::unpackRobotId;
using patrol_bridge::unpackVersion;

constexpr int64_t kSec = 1000000000LL;

TEST(TelemetryProtocolTest, BitPackingAndUnitClampingHandleExtremes)
{
  EXPECT_EQ(sizeof(TelemetryPayload), 35U);
  EXPECT_EQ(sizeof(TelemetryFrame), 40U);

  const uint8_t vid = packVerId(1U, 14U);
  EXPECT_EQ(unpackVersion(vid), 1U);
  EXPECT_EQ(unpackRobotId(vid), 14U);
  EXPECT_EQ(packVerId(0xFFU, 0xFFU), 0xFFU);

  const uint8_t sf = packSatFix(3U, 12U);
  EXPECT_EQ(unpackFixType(sf), 3U);
  EXPECT_EQ(unpackNumSats(sf), 12U);
  const uint8_t sf_clamped = packSatFix(99U, 99U);
  EXPECT_EQ(unpackFixType(sf_clamped), 7U);
  EXPECT_EQ(unpackNumSats(sf_clamped), 31U);

  EXPECT_EQ(encodeDeltaDeg1e6(-6.199500, -6.200000), 500);
  EXPECT_EQ(encodeDeltaDeg1e6(-6.201234, -6.200000), -1234);
  EXPECT_EQ(encodeDeltaDeg1e6(1e30, 0.0), std::numeric_limits<int32_t>::max());
  EXPECT_EQ(encodeDeltaDeg1e6(-1e30, 0.0), std::numeric_limits<int32_t>::min());
  EXPECT_EQ(encodeDeltaDeg1e6(std::numeric_limits<double>::quiet_NaN(), 0.0), 0);

  EXPECT_EQ(encodeHaccCm(2.35), 235U);
  EXPECT_EQ(encodeHaccCm(-1.0), patrol_bridge::kHaccUnknownCm);
  EXPECT_EQ(encodeHaccCm(std::numeric_limits<double>::quiet_NaN()), patrol_bridge::kHaccUnknownCm);
  EXPECT_EQ(encodeHaccCm(1e9), 65534U);

  EXPECT_EQ(encodeVxCmps(1.25), 125);
  EXPECT_EQ(encodeVxCmps(-0.50), -50);
  EXPECT_EQ(encodeVxCmps(1e30), 32767);
  EXPECT_EQ(encodeVxCmps(-1e30), -32768);

  EXPECT_EQ(encodeYawRateDps(-45.6), -46);
  EXPECT_EQ(encodeYawRateDps(1e30), 32767);
  EXPECT_EQ(encodeYawRateDps(-1e30), -32768);

  EXPECT_EQ(encodeHeadingCdeg(0.0), 0U);
  EXPECT_EQ(encodeHeadingCdeg(360.0), 0U);
  EXPECT_EQ(encodeHeadingCdeg(-0.01), 35999U);
  EXPECT_EQ(encodeHeadingCdeg(450.25), 9025U);

  EXPECT_EQ(encodeAngleCdeg(-12.34), -1234);
  EXPECT_EQ(encodeAngleCdeg(250.0), 18000);
  EXPECT_EQ(encodeAngleCdeg(-250.0), -18000);

  EXPECT_EQ(encodeBattery0v2(22.2), 111U);
  EXPECT_NEAR(decodeBattery0v2(111U), 22.2, 1e-6);
  EXPECT_EQ(encodeBattery0v2(-5.0), 0U);
  EXPECT_EQ(encodeBattery0v2(100.0), 255U);
  EXPECT_EQ(encodeBattery0v2(std::numeric_limits<double>::quiet_NaN()), 0U);
}

TEST(TelemetryProtocolTest, RoundTripEncodeDecodeAndCrcRejection)
{
  TelemetryPayload in{};
  in.ver_id = packVerId(1U, 3U);
  in.seq = 255U;
  in.fsm_state = static_cast<uint8_t>(FsmState::AUTO);
  in.fsm_reason = static_cast<uint8_t>(FsmReason::PERSON_ALERT);
  in.status_bits = static_cast<uint16_t>(
    patrol_bridge::kStatusPersonAlarm | patrol_bridge::kStatusGeofence | 0xF800U);
  in.cnt_bumper = 4U;
  in.cnt_stall = 2U;
  in.cnt_person = 17U;
  in.persons_now = 3U;
  in.dlat = -123456;
  in.dlon = 654321;
  in.hacc = 320U;
  in.sat_fix = packSatFix(3U, 11U);
  in.vx = -85;
  in.yaw_rate = 32;
  in.heading = 27145U;
  in.pitch = -350;
  in.roll = 425;
  in.batt_0v2 = encodeBattery0v2(23.4);

  std::array<uint8_t, patrol_bridge::kTelemetryFrameBytes> buf{};
  EXPECT_EQ(encodeTelemetry(in, buf.data(), 10U), 0U);
  ASSERT_EQ(encodeTelemetry(in, buf.data(), buf.size()), patrol_bridge::kTelemetryFrameBytes);

  TelemetryPayload out{};
  ASSERT_TRUE(decodeTelemetry(buf.data(), buf.size(), out));
  EXPECT_EQ(out.ver_id, in.ver_id);
  EXPECT_EQ(out.seq, in.seq);
  EXPECT_EQ(out.fsm_state, in.fsm_state);
  EXPECT_EQ(out.fsm_reason, in.fsm_reason);
  // Reserved bits 11..15 must always be masked to 0.
  EXPECT_EQ(out.status_bits, patrol_bridge::kStatusPersonAlarm | patrol_bridge::kStatusGeofence);
  EXPECT_EQ(out.cnt_bumper, in.cnt_bumper);
  EXPECT_EQ(out.cnt_stall, in.cnt_stall);
  EXPECT_EQ(out.cnt_person, in.cnt_person);
  EXPECT_EQ(out.persons_now, in.persons_now);
  EXPECT_EQ(out.dlat, in.dlat);
  EXPECT_EQ(out.dlon, in.dlon);
  EXPECT_EQ(out.hacc, in.hacc);
  EXPECT_EQ(out.sat_fix, in.sat_fix);
  EXPECT_EQ(out.vx, in.vx);
  EXPECT_EQ(out.yaw_rate, in.yaw_rate);
  EXPECT_EQ(out.heading, in.heading);
  EXPECT_EQ(out.pitch, in.pitch);
  EXPECT_EQ(out.roll, in.roll);
  EXPECT_EQ(out.batt_0v2, in.batt_0v2);

  // Corrupt CRC / payload bit flip / truncated length must fail.
  auto bad = buf;
  bad[12] ^= 0x01U;
  EXPECT_FALSE(decodeTelemetry(bad.data(), bad.size(), out));
  EXPECT_FALSE(decodeTelemetry(buf.data(), buf.size() - 1U, out));
  bad = buf;
  bad[0] = 0x00U;
  EXPECT_FALSE(decodeTelemetry(bad.data(), bad.size(), out));
}

TEST(TelemetryProtocolTest, StreamDecoderRecoversFromNoiseTruncationAndBadCrc)
{
  TelemetryPayload valid{};
  valid.ver_id = packVerId(1U, 2U);
  valid.seq = 42U;
  valid.vx = 110;
  valid.batt_0v2 = 120U;

  std::array<uint8_t, patrol_bridge::kTelemetryFrameBytes> frame{};
  ASSERT_EQ(encodeTelemetry(valid, frame.data(), frame.size()), frame.size());

  auto bad_crc = frame;
  bad_crc[39] ^= 0xFFU;

  std::vector<uint8_t> stream = {0x00, 0xFF, patrol_bridge::kTelemSof0, 0x11};
  // Truncated frame (first 10 bytes), then corrupt CRC frame, then valid frame.
  stream.insert(stream.end(), frame.begin(), frame.begin() + 10);
  stream.insert(stream.end(), bad_crc.begin(), bad_crc.end());
  stream.insert(stream.end(), frame.begin(), frame.end());

  TelemetryStreamDecoder dec;
  std::vector<TelemetryPayload> decoded;
  dec.feed(stream.data(), stream.size(), [&](const TelemetryPayload & p) {decoded.push_back(p);});

  ASSERT_EQ(decoded.size(), 1U);
  EXPECT_EQ(decoded[0].seq, 42U);
  EXPECT_EQ(decoded[0].vx, 110);
  EXPECT_EQ(decoded[0].batt_0v2, 120U);
  EXPECT_GE(dec.rejectedCount(), 1U);
}

TEST(TelemetryProtocolTest, LowLevelIntegratorTracksFaultsCooldownsAndSeqWrap)
{
  LowLevelConfig cfg;
  cfg.robot_id = 5U;
  cfg.geofence_radius_m = 50.0;
  cfg.person_cooldown_sec = 5.0;
  cfg.stall_duration_sec = 0.5;
  ASSERT_TRUE(cfg.isValid());

  LowLevelIntegrator ll(cfg);

  // 1) Laptop no-hardware state: IDLE + MCU_TIMEOUT + sensor fault bits (no false battery alarm).
  const auto p0 = ll.buildTelemetry(1 * kSec);
  EXPECT_EQ(unpackRobotId(p0.ver_id), 5U);
  EXPECT_EQ(p0.seq, 0U);
  EXPECT_EQ(p0.fsm_state, static_cast<uint8_t>(FsmState::IDLE));
  EXPECT_EQ(p0.fsm_reason, static_cast<uint8_t>(FsmReason::MCU_TIMEOUT));
  EXPECT_NE(p0.status_bits & patrol_bridge::kStatusImuFault, 0U);
  EXPECT_NE(p0.status_bits & patrol_bridge::kStatusGpsFault, 0U);
  EXPECT_NE(p0.status_bits & patrol_bridge::kStatusCamFault, 0U);
  EXPECT_EQ(p0.status_bits & patrol_bridge::kStatusBattLow, 0U);

  // 2) Healthy STM32 + GPS + Perception JSON + Battery.
  patrol_bridge::proto::TelemPacket stm{};
  stm.flags = patrol_bridge::proto::kFlagImuOk | patrol_bridge::proto::kFlagImpact;
  stm.mode = patrol_bridge::proto::kModeAuto;
  stm.heading_cdeg = 18050U;
  stm.gz_dps10 = -150;
  stm.pitch_cdeg = 210;
  stm.roll_cdeg = -140;
  stm.pwmL = 1200;
  stm.rpm10[0] = 0;
  stm.rpm10[1] = 0;

  ll.onStmTelem(stm, 0.85, 2 * kSec);
  ll.onGpsFix(-6.200000, 106.800000, 1, 2.0, 2 * kSec);
  ll.onGpsSatellites(9, 2 * kSec);
  const int persons = extractPersonCountJson(
    "{\"stamp\":1.0,\"counts\":{\"car\":1,\"person\":2},\"detections\":[]}");
  EXPECT_EQ(persons, 2);
  ll.onPerceptionPersons(persons, 2 * kSec);
  ll.onBatteryVoltage(21.4, 2 * kSec);  // below BATT_LOW (21.6), above CRITICAL (19.8)

  const auto p1 = ll.buildTelemetry(2 * kSec);
  EXPECT_EQ(p1.seq, 1U);
  EXPECT_EQ(p1.fsm_state, static_cast<uint8_t>(FsmState::AUTO));
  EXPECT_EQ(p1.cnt_bumper, 1U);
  EXPECT_EQ(p1.cnt_person, 1U);
  EXPECT_EQ(p1.persons_now, 2U);
  EXPECT_NE(p1.status_bits & patrol_bridge::kStatusBumper, 0U);
  EXPECT_NE(p1.status_bits & patrol_bridge::kStatusPersonAlarm, 0U);
  EXPECT_NE(p1.status_bits & patrol_bridge::kStatusBattLow, 0U);
  EXPECT_EQ(p1.status_bits & patrol_bridge::kStatusBattCritical, 0U);
  EXPECT_EQ(p1.vx, 85);
  EXPECT_EQ(p1.yaw_rate, -15);
  EXPECT_EQ(p1.heading, 18050U);
  EXPECT_EQ(p1.pitch, 210);
  EXPECT_EQ(p1.roll, -140);
  EXPECT_EQ(p1.batt_0v2, encodeBattery0v2(21.4));

  // 3) Person flicker inside 5s cooldown must NOT increment cnt_person.
  ll.onPerceptionPersons(0, 3 * kSec);
  ll.onPerceptionPersons(1, 4 * kSec);
  // Stall sustained >= 0.5s triggers STALL + cnt_stall.
  ll.onStmTelem(stm, 0.0, 3 * kSec);
  // Move > 50m north (~0.001 deg ~ 111 m) to trigger GEOFENCE.
  ll.onGpsFix(-6.199000, 106.800000, 1, 2.5, 3 * kSec);
  const auto p2 = ll.buildTelemetry(3 * kSec);
  EXPECT_EQ(p2.cnt_person, 1U);
  EXPECT_EQ(p2.cnt_stall, 1U);
  EXPECT_NE(p2.status_bits & patrol_bridge::kStatusStall, 0U);
  EXPECT_NE(p2.status_bits & patrol_bridge::kStatusGeofence, 0U);
  EXPECT_EQ(p2.dlat, 1000);

  // 4) After person cooldown expires, new rising edge increments cnt_person to 2.
  ll.onPerceptionPersons(0, 7 * kSec);
  ll.onPerceptionPersons(1, 8 * kSec);
  ll.onSafetyInput(true, false);  // E-STOP overrides everything.
  const auto p3 = ll.buildTelemetry(8 * kSec);
  EXPECT_EQ(p3.cnt_person, 2U);
  EXPECT_EQ(p3.fsm_state, static_cast<uint8_t>(FsmState::ESTOP));
  EXPECT_NE(p3.status_bits & patrol_bridge::kStatusEstop, 0U);

  // 5) Verify seq wraps cleanly 255 -> 0.
  TelemetryPayload last{};
  for (int i = 0; i < 253; ++i) {
    last = ll.buildTelemetry(8 * kSec);
  }
  EXPECT_EQ(last.seq, 0U);
}

}  // namespace
