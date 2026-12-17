# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- **Unified PC Patrol Integrator (`patrol_bridge::Integrator`)**: Consolidated localization (Dual 2D EKF + GPS ENU), perception (ZED 2i person detection), joystick priority arbiter, and Patrol FSM into a single `Integrator` class with one periodic `integrate()` step and unified `IntegratorState`.
- **STM32F407 Low-Level Integrator (`integrateLowLevelPacket`)**: Added low-level aggregation of 4-wheel encoders/RPM, kinematics (`vx_cms`, `yaw_rate_dps`), IMU BNO08x attitude/heading, motor stall detection (`cnt_stall`), bumper/impact counter (`cnt_bumper`), remote/hardware E-STOP (`BTN_ESTOP` / optional GPIO), and optional ADC battery monitoring (`batt_0v2`) in `firmware/PatrolSTM`.
- **Compile-Time Firmware–PC Packet Layout Verification**: Added GoogleTest `static_assert` suite verifying byte-for-byte identity (`sizeof`, `offsetof`, bitmasks, and CRC-16) between `firmware/PatrolSTM/Core/Inc/protocol.h` and `src/patrol_bridge/include/patrol_bridge/protocol.hpp`.
- **Documentation**: Added [docs/integrator.md](docs/integrator.md) (Quick Start, data flow, byte-layout tables, `status_bits`, FSM tables, and design notes) and `CHANGELOG.md`.

### Changed
- **STM32 <-> PC UDP Framing Upgraded to CRC-16/CCITT-FALSE**: Replaced 1-byte XOR checksum on `CmdPacket` (11 bytes) and `TelemPacket` (66 bytes) with 16-bit CRC-16/CCITT-FALSE (`0x1021`, init `0xFFFF`).
- **Periodic STM32 Telemetry Transmission**: `PatrolSTM` now transmits `TelemPacket` periodically whenever the W5500 Ethernet link is up, without requiring prior `CmdPacket` activity.
- **Simplified `/integrator/state` JSON**: Aligned `/integrator/state` directly with the unified Patrol Integrator state fields and `running` readiness flag.

### Fixed
- **Decoupled Motion & `IMU_FAULT` Validation**: Fixed bug in `LowLevelIntegrator` where `vx`, `yaw_rate`, `heading`, `pitch`, and `roll` were forced to zero when `mcu_fresh` was false despite valid `/odom`, `/imu/data`, or EKF data, and decoupled `IMU_FAULT` from STM32 `IMU_ENABLE=0` when external ROS 2 IMU data is active.
- **Firmware Preprocessor Warnings**: Guarded `imuSafety` and `holdCorrRpm` under `IMU_ENABLE` / `HEADING_HOLD_ENABLE` so `Patrol.elf` compiles with zero warnings in all configurations.

## [1.0.0] - 2026-12-15

### Added
- ROS 2 C++17 `patrol_vision` package for YOLOv11s object detection supporting Stereolabs ZED 2i/2 zero-copy RGB+Depth ROI fusion and USB UVC V4L2 cameras (`TensorRT`, `ONNX Runtime`, `OpenCV DNN`).
- Hardware I/O bridge (`patrol_bridge_node`), Dual 2D EKF (`ekf2d.hpp`, `integrator.hpp`), Linux hotplug joystick arbiter (`joystick_integrator.hpp`), NMEA/UBX non-RTK GPS serial driver (`patrol_gps_driver_node`), and 40-byte CRC-16 compact telemetry codec.
- STM32F407VGT6 + W5500 UDP firmware (`firmware/PatrolSTM`) with 4-wheel PG45 quadrature encoder feedback, per-wheel PI+FF RPM control, BNO08x gyro+magnetometer heading fusion, and ACS758 current sensing.
