# Patrol Robot (`patrol_ws`)

Workspace ROS 2 C++17 dan firmware STM32F407VGT6 (`PatrolSTM`) untuk robot patroli keamanan *differential-drive* 4 roda Politeknik Negeri Batam. Sistem memisahkan kendali kecepatan *real-time* dan pengaman *low-level* di STM32 dari koordinator lokalisasi Dual 2D EKF, arbitrase perintah gerak, dan deteksi objek YOLOv11s di PC/Jetson melalui komunikasi Ethernet UDP W5500 ber-CRC16.

| Komponen | Spesifikasi Inti |
| --- | --- |
| Compute | NVIDIA Jetson AGX Xavier (`aarch64`, Docker ROS 2 Humble) & Laptop Linux (`x86_64`, ROS 2 Jazzy / Humble) |
| MCU | STM32F407VGT6 (`168 MHz`, proyek STM32CubeIDE `firmware/PatrolSTM`, timestamp DWT `1 µs`, watchdog `IWDG`) |
| Driver & Motor | 4x driver H-bridge BTS7960 (`RPWM`/`LPWM`, PWM `20,6 kHz`, `ARR=4079` / `4080` langkah) + motor DC PG45 |
| Sensor | 4x encoder kuadratur (`537,6 count/rev`), IMU GY-BNO08x (`I2C2`), sensor arus ACS758 (`ADC1`), GPS non-RTK (`NMEA`/`UBX`), kamera Stereolabs ZED 2i / USB UVC |
| Komunikasi | Ethernet W5500 (`SPI1`) UDP statis: Host `192.168.0.28/24` ↔ STM32 `192.168.0.50/24` (cmd `5000`, telemetri `5001`) |

## Arsitektur & Cara Kerja

```mermaid
flowchart LR
    IN["Joystick (/dev/input/js*)<br/>& /cmd_vel"] --> BR["patrol_bridge<br/>(50 Hz, prioritas: E-STOP > failsafe ><br/>joystick > /cmd_vel)"]
    BR -->|"UDP 5000 (CmdPacket 11 B)"| STM["STM32F407 + W5500<br/>(PID RPM 20 ms, PWM 20,6 kHz / 12-bit<br/>4080 langkah, BTS7960)"]
    STM -->|"Telemetri UDP 5001 (66 B, 20 Hz)"| TOPICS["/odom, /imu/data,<br/>/wheel_rpm, /low_level/status"]
    TOPICS --> EKF["Integrator (Dual 2D EKF,<br/>GPS, YOLO, Patrol FSM)"]
```

- **Arbitrase & Joystick (`/dev/input/js*`):** `JoystickIntegrator` memindai hotplug USB/Bluetooth (`manual_dev:=auto`), mewajibkan *deadman* **L1 (`4`)**, mendukung **R1 (`5` MANUAL)**, **R2 (`7` AUTO)**, **Circle/B (`2` latched E-STOP)**, **Start (`9` reset E-STOP)**, serta langsung mengunci `v=0, w=0` saat joystick terputus.
- **Lokalisasi Dual 2D EKF & Kontrak GPS Non-RTK:** `ekf_odom` memfusi encoder (`/odom`) + `gyro_z` (`/imu/data`), sedangkan `ekf_map` memfusi `/gps/fix` + `/gps/hdop` + `/gps/satellites` dengan *Mahalanobis gate*, *Zero-Velocity GPS Freeze* (ZUPT), *multi-fix datum averaging*, dan koreksi bias heading GPS COG (termasuk driver serial bawaan `use_gps_driver:=true`).
- **Persepsi YOLOv11s (`patrol_vision`):** detektor C++17 *zero-copy* untuk ZED 2i/2 (`640×384` TensorRT FP16 + jarak 3D median center-ROI) dan kamera USB UVC V4L2, menerbitkan `/perception/detections_json` serta `/perception/obstacle_speed_scale`.
- Detail lengkap kontrak topik/service, GPS non-RTK, mapping joystick, dan YOLOv11s tersedia di **[docs/REFERENCE.md](docs/REFERENCE.md)**, spesifikasi paket & FSM integrator di **[docs/integrator.md](docs/integrator.md)**, serta remote access Jetson di **[docs/nomachine_setup.md](docs/nomachine_setup.md)**.

## Protokol UDP

Layout paket biner *little-endian* (`#pragma pack(push, 1)`) identik antara `firmware/PatrolSTM/Core/Inc/protocol.h` dan `src/patrol_bridge/include/patrol_bridge/protocol.hpp`:

| Paket | Arah & Laju | Port UDP | Ukuran | Header | Checksum |
| --- | --- | --- | --- | --- | --- |
| `CmdPacket` | PC → STM32 (`50 Hz`) | `5000` | `11 byte` | `0xAA 0x55` | `CRC-16/CCITT-FALSE` (`0x1021`, init `0xFFFF`) |
| `TelemPacket` | STM32 → PC (`20 Hz`) | `5001` | `66 byte` | `0xBB 0x66` | `CRC-16/CCITT-FALSE` (`0x1021`, init `0xFFFF`) |
| `TelemetryFrame` *(opsional)* | Robot → GCS (`20 Hz`) | `5010` *(cmd `5011`)* | `40 byte` | `0x50 0x54` (`"PT"`) | `CRC-16/CCITT-FALSE` (`0x1021`, init `0xFFFF`) |

- **Mode & Keselamatan:** boot selalu di **`MANUAL` (`0`)**; **`AUTO` (`1`)** diaktifkan lewat *rising-edge* `BTN_AUTO` / `/patrol/set_auto` hanya jika motor sehat (`ARR+1 == PWM_MAX`), tidak miring (`!TILT`), `diag == 0`, dan IMU siap (saat `IMU_ENABLE=1`); **`E-STOP`** (`BTN_ESTOP` / `/patrol/set_estop`) mengunci motor `0` dan memaksa kembali ke `MANUAL`.
- **Timeout `500 ms`:** jika tidak ada `CmdPacket` valid selama > `500 ms` (`CMD_TIMEOUT_MS` di STM32 & `cmd_vel_timeout:=0.5` di bridge), link W5500 putus ≥ `100 ms`, atau MCU *hang* (`IWDG`), motor berhenti otomatis.

## Struktur Direktori

```text
patrol_ws/
├── docker/                 # Dockerfile ROS 2 Humble ringan & ZED SDK 5.2 (Jetson ARM64 & Laptop x86_64)
├── docs/                   # Dokumentasi lanjutan: REFERENCE.md, integrator.md, nomachine_setup.md
├── firmware/PatrolSTM/     # Proyek STM32CubeIDE STM32F407VGT6 + W5500 (kode aplikasi C++ di Core/Src & Core/Inc)
├── models/                 # Direktori lokal bobot model YOLOv11s (.pt/.onnx/.engine, diabaikan Git)
├── scripts/                # Skrip IP statis STM32, peluncur Docker runtime/ZED, & export TensorRT YOLOv11s
├── src/patrol_bridge/      # Hardware bridge UDP, unified integrator (Dual 2D EKF, joystick, FSM), & driver GPS
└── src/patrol_vision/      # Detektor objek YOLOv11s C++17 (ZED 2i/2 zero-copy RGB+Depth & USB UVC)
```

## Build & Jalankan

```bash
# 0. Set IP statis Ethernet ke STM32 (192.168.0.28/24, sekali per interface di Laptop / Jetson)
sudo ./scripts/setup_stm32_net.sh <iface>                 # mis. eth0 di Jetson

# 1. Laptop (Native ROS 2 Jazzy / Humble)
cd ~/patrol_ws && source /opt/ros/jazzy/setup.bash        # ganti 'humble' di Ubuntu 22.04
colcon build --symlink-install
colcon test && colcon test-result --verbose
source install/setup.bash
ros2 launch patrol_bridge patrol.launch.py

# 2. Jetson AGX Xavier (Docker ROS 2 Humble)
cd ~/patrol_ws
./scripts/run_docker.sh build                             # sekali saat setup awal
./scripts/run_docker.sh colcon build --symlink-install
./scripts/run_docker.sh ros2 launch patrol_bridge patrol.launch.py
# Opsional persepsi ZED 2i + YOLOv11s:
./scripts/run_zed_docker.sh ros2 launch patrol_vision perception_zed2.launch.py

# 3. Build & Flash Firmware STM32 (via STM32CubeIDE Run/Debug atau CLI st-flash)
arm-none-eabi-objcopy -O binary firmware/PatrolSTM/Debug/Patrol.elf Patrol.bin
st-flash write Patrol.bin 0x08000000
```

## Parameter Penting & Tuning

- **Target RPM & Kinematika ROS 2 (`rpm_target`, `wheel_radius`, `track_width`, `cmd_vel_timeout`):** diatur di `src/patrol_bridge/launch/patrol.launch.py` (selaraskan `rpm_target` launch dengan `RPM_TARGET` firmware bila memakai skala `/cmd_vel` m/s proporsional).
- **PID + Feedforward RPM & Mode Kendali MCU (`RPM_TARGET`, `PID_KP_LIST`, `PID_KI_LIST`, `PID_FF_LIST`, `MANUAL_FIXED_SPEED`, `IMU_ENABLE`):** diatur per roda (`FL, RL, FR, RR`) di `firmware/PatrolSTM/Core/Inc/config.h`.
- **Skala PWM & Validasi Timer (`PWM_MAX`, `PID_OUT_MAX`, `DIAG_PWM`, `STALL_PWM_THRESH`):** diturunkan sebagai rasio dari `PWM_MAX` di `firmware/PatrolSTM/Core/Inc/config.h` dan diverifikasi terhadap `ARR + 1` pada `Motor::init()` di `firmware/PatrolSTM/Core/Src/motor.cpp`.
- **Parameter EKF, GPS, Joystick, & YOLOv11s:** argumen launch di `src/patrol_bridge/launch/patrol.launch.py`, `src/patrol_vision/launch/perception_zed2.launch.py`, dan `src/patrol_vision/config/zed2_patrol.yaml`.

## Troubleshooting

- **Internet/NoMachine putus saat kabel LAN STM32 tercolok:** jalankan ulang `sudo ./scripts/setup_stm32_net.sh <iface>` agar menerapkan `ipv4.never-default yes`.
- **Telemetri `/odom` atau `/wheel_rpm` tidak muncul:** cek IP host `192.168.0.28/24`, uji `ping 192.168.0.50`, dan pastikan tidak ada dua `patrol_bridge_node` berebut UDP `5001`.
- **Motor terkunci mati & `STATUS_MOTOR_FAULT` (`0x0100`) aktif:** pastikan `PWM_MAX == ARR + 1` pada `TIM2/3/4/12` di `config.h` serta E-STOP tidak aktif (`/low_level/status`).
- **Joystick tidak terbaca / `permission denied`:** cek `ls -l /dev/input/js*`, tambahkan user ke grup `input` (`sudo usermod -aG input "$USER"`), atau luncurkan Docker via `./scripts/run_docker.sh`.
- **Mode `AUTO` ditolak (`/patrol/mode` tetap `0`):** pastikan E-STOP bersih, `diag == 0`, robot tidak miring (`!TILT`), dan BNO08x berstatus `IMU_OK` bila `IMU_ENABLE=1`.
