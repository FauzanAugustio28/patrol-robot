// Copyright 2026 Patrol Robot Workspace
// Unit tests for compact binary telemetry codec (CRC-16) and LowLevelIntegrator.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <limits>
#include <vector>

#if __has_include("../../../../firmware/PatrolSTM/Core/Inc/protocol.h")
#include "../../../../firmware/PatrolSTM/Core/Inc/protocol.h"
#define PATROL_HAS_FW_PROTOCOL_H 1
#endif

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

TEST(TelemetryProtocolTest, LowLevelStatusJsonRoundTripAndHardwareFaultBits)
{
  patrol_bridge::LowLevelMcuStatus in{};
  in.seq = 77U;
  in.tick_ms = 123456U;
  in.mode = patrol_bridge::proto::kModeAuto;
  in.flags = patrol_bridge::proto::kFlagImpact | patrol_bridge::proto::kFlagTilt;
  in.pwm_l = -1450;
  in.pwm_r = 1320;
  in.rpm_l = 12.5;
  in.rpm_r = 0.0;
  in.vx_mps = -0.325;
  in.estop_hw = true;
  in.watchdog_tripped = true;

  std::string json;
  patrol_bridge::formatLowLevelStatusJson(in, json);

  patrol_bridge::LowLevelMcuStatus out{};
  ASSERT_TRUE(patrol_bridge::parseLowLevelStatusJson(json, out));
  EXPECT_EQ(out.seq, in.seq);
  EXPECT_EQ(out.tick_ms, in.tick_ms);
  EXPECT_EQ(out.mode, in.mode);
  EXPECT_EQ(out.flags, in.flags);
  EXPECT_EQ(out.pwm_l, in.pwm_l);
  EXPECT_EQ(out.pwm_r, in.pwm_r);
  EXPECT_NEAR(out.rpm_l, in.rpm_l, 0.01);
  EXPECT_NEAR(out.rpm_r, in.rpm_r, 0.01);
  EXPECT_NEAR(out.vx_mps, in.vx_mps, 1e-3);
  EXPECT_EQ(out.estop_hw, in.estop_hw);
  EXPECT_EQ(out.watchdog_tripped, in.watchdog_tripped);

  const uint16_t hw_bits = patrol_bridge::computeHardwareFaultBits(out);
  EXPECT_NE(hw_bits & patrol_bridge::kStatusEstop, 0U);
  EXPECT_NE(hw_bits & patrol_bridge::kStatusBumper, 0U);
  EXPECT_NE(hw_bits & patrol_bridge::kStatusImuFault, 0U);
  EXPECT_NE(hw_bits & patrol_bridge::kStatusMotorFault, 0U);

  // Malformed payload without required keys must be rejected.
  EXPECT_FALSE(patrol_bridge::parseLowLevelStatusJson("{\"seq\":1}", out));
}

TEST(TelemetryProtocolTest, ModularPerceptionAndDecoupledMcuStatusPath)
{
  patrol_bridge::PerceptionConfig pcfg;
  pcfg.cam_timeout_sec = 2.0;
  pcfg.person_cooldown_sec = 5.0;
  ASSERT_TRUE(pcfg.isValid());
  patrol_bridge::PerceptionSubIntegrator perc(pcfg);

  LowLevelConfig cfg;
  cfg.robot_id = 4U;
  cfg.geofence_radius_m = 30.0;
  ASSERT_TRUE(cfg.isValid());
  LowLevelIntegrator ll(cfg);

  // Camera healthy with 2 persons detected -> PERSON_ALARM=1, CAM_FAULT=0, cnt_person=1.
  perc.onDetectionsJson(
    "{\"counts\":{\"person\":2},\"detections\":[{\"label\":\"person\"}]}", 1 * kSec);
  auto ps = perc.evaluate(1 * kSec);
  EXPECT_TRUE(ps.cam_fresh);
  EXPECT_FALSE(ps.cam_fault);
  EXPECT_TRUE(ps.person_alarm);
  EXPECT_EQ(ps.persons_now, 2U);
  EXPECT_EQ(ps.cnt_person, 1U);

  patrol_bridge::LowLevelMcuStatus mcu{};
  mcu.mode = patrol_bridge::proto::kModeAuto;
  mcu.flags = patrol_bridge::proto::kFlagImuOk | patrol_bridge::proto::kFlagLinkUp;
  mcu.vx_mps = 0.5;
  ll.onMcuStatus(mcu, 1 * kSec);
  ll.onMotionState(0.75, -12.0, 270.25, -3.5, 4.2, true);
  ll.onPerceptionState(ps);
  ll.setRefLatLon(-6.200000, 106.800000);
  ll.onGpsFix(-6.199500, 106.800000, 1, 1.8, 1 * kSec);
  ll.onGpsSatellites(10, 1 * kSec);
  ll.onBatteryVoltage(22.4, 1 * kSec);

  const auto p = ll.buildTelemetry(1 * kSec);
  EXPECT_EQ(p.fsm_state, static_cast<uint8_t>(FsmState::AUTO));
  EXPECT_EQ(p.vx, 75);
  EXPECT_EQ(p.yaw_rate, -12);
  EXPECT_EQ(p.heading, 27025U);
  EXPECT_EQ(p.pitch, -350);
  EXPECT_EQ(p.roll, 420);
  EXPECT_EQ(p.persons_now, 2U);
  EXPECT_EQ(p.cnt_person, 1U);
  EXPECT_EQ(p.dlat, 500);
  EXPECT_NE(p.status_bits & patrol_bridge::kStatusGeofence, 0U);
  EXPECT_NE(p.status_bits & patrol_bridge::kStatusPersonAlarm, 0U);
  EXPECT_EQ(p.status_bits & patrol_bridge::kStatusCamFault, 0U);
  EXPECT_EQ(p.status_bits & patrol_bridge::kStatusImuFault, 0U);

  // After camera timeout (> 2.0 s) -> CAM_FAULT=1, PERSON_ALARM=0, persons_now=0.
  ps = perc.evaluate(4 * kSec);
  EXPECT_FALSE(ps.cam_fresh);
  EXPECT_TRUE(ps.cam_fault);
  EXPECT_FALSE(ps.person_alarm);
  EXPECT_EQ(ps.persons_now, 0U);

  // Reset counters clears bumper, stall, and person counters cleanly.
  perc.resetCounter();
  ll.resetCounters();
  ll.onPerceptionState(perc.evaluate(4 * kSec));
  const auto p_reset = ll.buildTelemetry(4 * kSec);
  EXPECT_EQ(p_reset.cnt_person, 0U);
  EXPECT_NE(p_reset.status_bits & patrol_bridge::kStatusCamFault, 0U);
}

#ifdef PATROL_HAS_FW_PROTOCOL_H
TEST(TelemetryProtocolTest, FirmwareAndPcProtocolByteLayoutsAreIdentical)
{
  namespace p = patrol_bridge::proto;
  static_assert(sizeof(::CmdPacket) == sizeof(p::CmdPacket));
  static_assert(sizeof(::TelemPacket) == sizeof(p::TelemPacket));
  static_assert(offsetof(::CmdPacket, v) == offsetof(p::CmdPacket, v));
  static_assert(offsetof(::CmdPacket, btn) == offsetof(p::CmdPacket, btn));
  static_assert(offsetof(::CmdPacket, crc16) == offsetof(p::CmdPacket, crc16));
  static_assert(offsetof(::TelemPacket, status_bits) == offsetof(p::TelemPacket, status_bits));
  static_assert(offsetof(::TelemPacket, cnt_bumper) == offsetof(p::TelemPacket, cnt_bumper));
  static_assert(offsetof(::TelemPacket, cnt_stall) == offsetof(p::TelemPacket, cnt_stall));
  static_assert(offsetof(::TelemPacket, enc) == offsetof(p::TelemPacket, enc));
  static_assert(offsetof(::TelemPacket, vx_cms) == offsetof(p::TelemPacket, vx_cms));
  static_assert(offsetof(::TelemPacket, yaw_rate_dps) == offsetof(p::TelemPacket, yaw_rate_dps));
  static_assert(offsetof(::TelemPacket, heading_cdeg) == offsetof(p::TelemPacket, heading_cdeg));
  static_assert(offsetof(::TelemPacket, batt_0v2) == offsetof(p::TelemPacket, batt_0v2));
  static_assert(offsetof(::TelemPacket, crc16) == offsetof(p::TelemPacket, crc16));
  static_assert(STATUS_VALID_MASK == p::kStatusValidMask);

  const std::array<uint8_t, 9> sample = {0xAA, 0x55, 0x07, 0xE8, 0x03, 0x00, 0x00, 0x00, 0x02};
  EXPECT_EQ(::proto_crc16(sample.data(), sample.size()),
      p::crc16Ccitt(sample.data(), sample.size()));
}
#endif

TEST(TelemetryProtocolTest, UnifiedIntegratorSingleStepFusesStateAndUpdatesFsm)
{
  patrol_bridge::UnifiedIntegratorConfig cfg;
  cfg.joystick.enabled = false;
  cfg.pose.datum_avg_samples = 1;
  cfg.telemetry.robot_id = 2U;
  cfg.telemetry.geofence_radius_m = 100.0;
  ASSERT_TRUE(cfg.isValid());

  patrol_bridge::Integrator integ(cfg);
  const int64_t t1 = 1 * kSec;

  // Step 1: No sensors yet -> IDLE + MCU_TIMEOUT, not running, fault bits set.
  const auto & s0 = integ.integrate(t1, t1);
  EXPECT_FALSE(s0.running);
  EXPECT_EQ(s0.data.seq, 0U);
  EXPECT_EQ(s0.data.fsm_state, static_cast<uint8_t>(FsmState::IDLE));
  EXPECT_EQ(s0.data.fsm_reason, static_cast<uint8_t>(FsmReason::MCU_TIMEOUT));
  EXPECT_NE(s0.data.status_bits & patrol_bridge::kStatusImuFault, 0U);
  EXPECT_NE(s0.data.status_bits & patrol_bridge::kStatusGpsFault, 0U);
  EXPECT_NE(s0.data.status_bits & patrol_bridge::kStatusCamFault, 0U);

  // Step 2: Feed healthy IMU (facing North: ENU yaw = +pi/2 -> compass = 0 deg), Odom, GPS, Camera, MCU.
  const int64_t t2 = t1 + 50000000LL;
  const double half_yaw = 0.25 * patrol_bridge::kPi;
  ASSERT_TRUE(integ.onImu(0.0, 0.0, std::sin(half_yaw), std::cos(half_yaw), 0.1, 0.0, 0.0, t2));
  ASSERT_TRUE(integ.onOdom(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.60, 0.1, t2));
  ASSERT_TRUE(integ.onGpsFix(1.118500, 104.048500, 0, 0, 2, 0, 2.25, 2.25, 1, t2, t2, 12.0));
  ASSERT_TRUE(integ.onGpsHdop(1.2, t2, t2));
  integ.onGpsSatellites(10, t2, t2);
  integ.onDetectionsJson("{\"counts\":{\"person\":3}}", t2);

  patrol_bridge::LowLevelMcuStatus mcu{};
  mcu.mode = patrol_bridge::proto::kModeAuto;
  mcu.flags = patrol_bridge::proto::kFlagLinkUp | patrol_bridge::proto::kFlagCmdActive;
  mcu.batt_0v2 = encodeBattery0v2(24.0);
  integ.onMcuStatus(mcu, t2);

  const auto & s1 = integ.integrate(t2, t2);
  EXPECT_TRUE(s1.running);
  EXPECT_EQ(s1.data.seq, 1U);
  EXPECT_EQ(s1.data.fsm_state, static_cast<uint8_t>(FsmState::AUTO));
  EXPECT_EQ(s1.data.fsm_reason, static_cast<uint8_t>(FsmReason::PERSON_ALERT));
  EXPECT_EQ(s1.data.status_bits & patrol_bridge::kStatusImuFault, 0U);
  EXPECT_EQ(s1.data.status_bits & patrol_bridge::kStatusGpsFault, 0U);
  EXPECT_EQ(s1.data.status_bits & patrol_bridge::kStatusCamFault, 0U);
  EXPECT_NE(s1.data.status_bits & patrol_bridge::kStatusPersonAlarm, 0U);
  EXPECT_EQ(s1.data.persons_now, 3U);
  EXPECT_EQ(s1.data.cnt_person, 1U);
  EXPECT_EQ(s1.data.batt_0v2, 120U);
  EXPECT_NEAR(s1.data.vx, 60, 15);

  // Step 3: Trigger external E-STOP -> running becomes false, FSM = ESTOP.
  integ.setExternalEstop(true);
  const auto & s2 = integ.integrate(t2 + 50000000LL, t2 + 50000000LL);
  EXPECT_FALSE(s2.running);
  EXPECT_EQ(s2.data.seq, 2U);
  EXPECT_EQ(s2.data.fsm_state, static_cast<uint8_t>(FsmState::ESTOP));
  EXPECT_NE(s2.data.status_bits & patrol_bridge::kStatusEstop, 0U);
}

}  // namespace
