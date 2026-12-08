// Copyright 2026 Patrol Robot Workspace
// Unit tests for JoystickArbiter: deadzone, deadman, speed scales, E-STOP & disconnect failsafe.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "patrol_bridge/joystick_integrator.hpp"

namespace
{

using patrol_bridge::CommandSource;
using patrol_bridge::JoystickArbiter;
using patrol_bridge::JoystickConfig;
using patrol_bridge::normalizeJoystickAxis;

constexpr int64_t kSec = 1000000000LL;
constexpr int64_t kMs = 1000000LL;

TEST(JoystickIntegratorTest, AxisDeadzoneNormalizationAndConfigValidation)
{
  JoystickConfig cfg;
  EXPECT_TRUE(cfg.isValid());

  EXPECT_FLOAT_EQ(normalizeJoystickAxis(0, 0.12f), 0.0f);
  EXPECT_FLOAT_EQ(normalizeJoystickAxis(3500, 0.12f), 0.0f);   // ~0.107 < 0.12
  EXPECT_FLOAT_EQ(normalizeJoystickAxis(-3500, 0.12f), 0.0f);
  EXPECT_FLOAT_EQ(normalizeJoystickAxis(32767, 0.12f), 1.0f);
  EXPECT_FLOAT_EQ(normalizeJoystickAxis(-32768, 0.12f), -1.0f);

  const float mid = normalizeJoystickAxis(18350, 0.12f);  // ~0.56 -> (0.56-0.12)/0.88 = 0.50
  EXPECT_NEAR(mid, 0.5f, 0.01f);

  // Conflicting E-STOP and deadman button must be rejected.
  cfg.btn_estop = cfg.btn_deadman;
  EXPECT_FALSE(cfg.isValid());
}

TEST(JoystickIntegratorTest, DeadmanSpeedScalesAndImmediateStopOnRelease)
{
  JoystickConfig cfg;
  cfg.max_linear_mps = 1.0;
  cfg.max_angular_rad_s = 2.0;
  cfg.normal_scale = 0.70f;
  cfg.slow_scale = 0.35f;
  cfg.turbo_scale = 1.00f;
  cfg.require_deadman = true;

  JoystickArbiter arb(cfg);
  arb.onConnected(1 * kSec);
  // Stick pushed full forward (raw_y = -32767, invert_y = true -> +1.0) without deadman.
  arb.onAxis(cfg.axis_y, -32767, 1 * kSec);
  auto out = arb.step(1 * kSec);
  EXPECT_EQ(out.source, CommandSource::NONE);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);

  // Hold deadman -> normal_scale (0.70 m/s).
  arb.onButton(cfg.btn_deadman, true, 1 * kSec + 20 * kMs);
  out = arb.step(1 * kSec + 20 * kMs);
  EXPECT_EQ(out.source, CommandSource::JOYSTICK);
  EXPECT_TRUE(out.joy_active);
  EXPECT_NEAR(out.linear_mps, 0.70, 1e-4);

  // Hold turbo + deadman -> turbo_scale (1.00 m/s).
  arb.onButton(cfg.btn_turbo, true, 1 * kSec + 40 * kMs);
  out = arb.step(1 * kSec + 40 * kMs);
  EXPECT_NEAR(out.linear_mps, 1.00, 1e-4);

  // Hold slow + turbo + deadman -> slow wins for safety (0.35 m/s).
  arb.onButton(cfg.btn_slow, true, 1 * kSec + 60 * kMs);
  out = arb.step(1 * kSec + 60 * kMs);
  EXPECT_NEAR(out.linear_mps, 0.35, 1e-4);

  // Release deadman -> immediate zero on the very next tick.
  arb.onButton(cfg.btn_deadman, false, 1 * kSec + 80 * kMs);
  out = arb.step(1 * kSec + 80 * kMs);
  EXPECT_EQ(out.source, CommandSource::NONE);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);
  EXPECT_DOUBLE_EQ(out.angular_rad_s, 0.0);
}

TEST(JoystickIntegratorTest, LatchedEstopOverridesAllAndRequiresCenteredReset)
{
  JoystickConfig cfg;
  cfg.max_linear_mps = 1.0;
  JoystickArbiter arb(cfg);
  arb.onConnected(1 * kSec);
  arb.onButton(cfg.btn_deadman, true, 1 * kSec);
  arb.onAxis(cfg.axis_y, -32767, 1 * kSec);
  arb.onRosCmdVel(0.5, 0.0, 1 * kSec);

  // Press E-STOP -> latched, velocity 0, req_manual pulse.
  arb.onButton(cfg.btn_estop, true, 1 * kSec + 20 * kMs);
  auto out = arb.step(1 * kSec + 20 * kMs);
  EXPECT_EQ(out.source, CommandSource::ESTOP);
  EXPECT_TRUE(out.estop_active);
  EXPECT_TRUE(out.req_manual);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);

  // Release E-STOP button -> remains latched! AUTO press must be blocked.
  arb.onButton(cfg.btn_estop, false, 1 * kSec + 40 * kMs);
  arb.onButton(cfg.btn_auto, true, 1 * kSec + 40 * kMs);
  out = arb.step(1 * kSec + 40 * kMs);
  EXPECT_TRUE(out.estop_active);
  EXPECT_FALSE(out.req_auto);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);

  // Attempt reset while stick is still pushed -> rejected!
  arb.onButton(cfg.btn_estop_reset, true, 1 * kSec + 60 * kMs);
  EXPECT_TRUE(arb.isEstopActive());
  arb.onButton(cfg.btn_estop_reset, false, 1 * kSec + 80 * kMs);

  // Center stick & press reset -> E-STOP clears cleanly.
  arb.onAxis(cfg.axis_y, 0, 1 * kSec + 100 * kMs);
  arb.onButton(cfg.btn_estop_reset, true, 1 * kSec + 120 * kMs);
  EXPECT_FALSE(arb.isEstopActive());

  // External E-STOP via ROS service stays latched even on joystick disconnect.
  arb.setExternalEstop(true);
  arb.onDisconnected(2 * kSec);
  out = arb.step(2 * kSec);
  EXPECT_EQ(out.source, CommandSource::ESTOP);
  EXPECT_TRUE(out.estop_active);
}

TEST(JoystickIntegratorTest, DisconnectFailsafeZeroesVelocityAndBlocksStaleCmdVel)
{
  JoystickConfig cfg;
  cfg.max_linear_mps = 1.0;
  cfg.disconnect_hold_sec = 1.0;
  cfg.ros_cmd_timeout_sec = 0.5;

  JoystickArbiter arb(cfg);
  arb.onConnected(1 * kSec);
  arb.onButton(cfg.btn_deadman, true, 1 * kSec);
  arb.onAxis(cfg.axis_y, -32767, 1 * kSec);
  // Concurrent /cmd_vel from autonomy/remote Laptop while joystick is active.
  arb.onRosCmdVel(0.6, 0.2, 1 * kSec + 20 * kMs);
  auto out = arb.step(1 * kSec + 20 * kMs);
  EXPECT_EQ(out.source, CommandSource::JOYSTICK);

  // Sudden Bluetooth/USB disconnect! Must zero immediately and block /cmd_vel during hold.
  arb.onDisconnected(1 * kSec + 40 * kMs);
  out = arb.step(1 * kSec + 40 * kMs);
  EXPECT_EQ(out.source, CommandSource::DISCONNECT_FAILSAFE);
  EXPECT_TRUE(out.disconnect_hold);
  EXPECT_TRUE(out.req_manual);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);
  EXPECT_DOUBLE_EQ(out.angular_rad_s, 0.0);

  // Fresh /cmd_vel during disconnect hold is still blocked.
  arb.onRosCmdVel(0.6, 0.0, 1 * kSec + 500 * kMs);
  out = arb.step(1 * kSec + 500 * kMs);
  EXPECT_EQ(out.source, CommandSource::DISCONNECT_FAILSAFE);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);

  // After hold expires, fresh /cmd_vel received post-disconnect may resume cleanly.
  arb.onRosCmdVel(0.4, -0.1, 2 * kSec + 100 * kMs);
  out = arb.step(2 * kSec + 100 * kMs);
  EXPECT_EQ(out.source, CommandSource::ROS_CMD_VEL);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.4);
  EXPECT_DOUBLE_EQ(out.angular_rad_s, -0.1);

  // Watchdog timeout on /cmd_vel returns cleanly to zero.
  out = arb.step(3 * kSec);
  EXPECT_EQ(out.source, CommandSource::NONE);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);
}

TEST(JoystickIntegratorTest, InitEventsDoNotTriggerGhostModeSwitches)
{
  JoystickConfig cfg;
  JoystickArbiter arb(cfg);
  arb.onConnected(1 * kSec);
  // Synthetic JS_EVENT_INIT button events on device open must not fire mode pulses.
  arb.onButton(cfg.btn_auto, true, 1 * kSec, true);
  arb.onButton(cfg.btn_manual, true, 1 * kSec, true);
  auto out = arb.step(1 * kSec);
  EXPECT_FALSE(out.req_auto);
  EXPECT_FALSE(out.req_manual);
}

TEST(JoystickIntegratorTest, DisconnectHoldAndEstopBlockPreExistingStaleCmdVel)
{
  JoystickConfig cfg;
  cfg.max_linear_mps = 1.0;
  cfg.disconnect_hold_sec = 1.0;
  cfg.ros_cmd_timeout_sec = 0.5;
  JoystickArbiter arb(cfg);

  // 1) /cmd_vel received DURING disconnect hold must NOT leak when hold expires.
  arb.onConnected(1 * kSec);
  arb.onDisconnected(1 * kSec + 100 * kMs);  // hold until 2.1 s
  arb.onRosCmdVel(0.7, 0.0, 1 * kSec + 900 * kMs);  // during hold (within 0.5 s of 2.15 s)
  auto out = arb.step(2 * kSec + 150 * kMs);  // after hold expires
  EXPECT_EQ(out.source, CommandSource::NONE);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);

  // Fresh /cmd_vel strictly after hold expiry is accepted.
  arb.onRosCmdVel(0.5, 0.0, 2 * kSec + 200 * kMs);
  out = arb.step(2 * kSec + 220 * kMs);
  EXPECT_EQ(out.source, CommandSource::ROS_CMD_VEL);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.5);

  // 2) /cmd_vel received BEFORE E-STOP clear must NOT jolt robot on clearEstop().
  arb.setExternalEstop(true);
  arb.onRosCmdVel(0.8, 0.0, 2 * kSec + 300 * kMs);
  out = arb.step(2 * kSec + 320 * kMs);
  EXPECT_EQ(out.source, CommandSource::ESTOP);
  arb.setExternalEstop(false);
  ASSERT_TRUE(arb.clearEstop());
  out = arb.step(2 * kSec + 340 * kMs);
  EXPECT_EQ(out.source, CommandSource::NONE);
  EXPECT_DOUBLE_EQ(out.linear_mps, 0.0);
}

}  // namespace
