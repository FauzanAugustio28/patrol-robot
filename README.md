# Patrol Robot (`patrol_ws`) — Politeknik Negeri Batam

Workspace ROS 2 (C++17) dan firmware STM32F407VGT6 (`PatrolSTM`) untuk robot *security patrol* keliling kampus **Politeknik Negeri Batam** (*differential-drive* 4 roda, encoder PG45, IMU GY-BNO08x, GPS non-RTK, dan kamera Stereolabs ZED 2i). Dirancang ringan, modular, dan lintas distro (**ROS 2 Jazzy / Humble** native maupun Docker di **NVIDIA Jetson AGX Xavier** & Laptop).

* **Dokumentasi Integrator & Format Paket Biner:** [docs/integrator.md](docs/integrator.md)
* **Riwayat Perubahan:** [CHANGELOG.md](CHANGELOG.md)

---

## Quick Start (Untuk Pemula)

```bash
# 1. Build workspace ROS 2 (Ubuntu 24.04 Jazzy / Ubuntu 22.04 Humble)
cd ~/patrol_ws
source /opt/ros/jazzy/setup.bash          # ganti 'jazzy' -> 'humble' bila memakai ROS 2 Humble
colcon build --symlink-install

# 2. Jalankan unit test (CRC-16, kesamaan paket STM32<->PC, EKF, Joystick, FSM)
colcon test --packages-select patrol_bridge patrol_vision && colcon test-result --verbose

# 3. Jalankan hardware bridge + unified integrator
source install/setup.bash
ros2 launch patrol_bridge patrol.launch.py

# 4. Pantau state tunggal integrator di terminal baru
ros2 topic echo /integrator/state --once
```

*(Untuk build & flash firmware STM32F407 via STM32CubeIDE / `st-flash`, lihat **Bagian 4B.3** dan **Bagian 6C.4**.)*

---

## 1. Ringkasan & Spesifikasi Sistem

### Perangkat Keras & Jaringan

| Komponen | Spesifikasi / Nilai Default |
| --- | --- |
| Compute Runtime | NVIDIA Jetson AGX Xavier (ROS 2 Jazzy / Humble, native atau Docker) |
| Compute Dev (Laptop) | Linux Ubuntu 24.04 (ROS 2 Jazzy) atau 22.04 (ROS 2 Humble) native / Docker |
| Kontroler Low-Level | STM32F407VGT6 + Ethernet W5500 (SPI1), 4x Motor PG45 + BTS7960 + Quadrature Encoder, IMU GY-BNO08x (I2C2), ACS758 (ADC1) |
| Persepsi & Navigasi | Stereolabs ZED 2i (YOLOv11s RGB+Depth ROI), GPS Non-RTK (NMEA/UBX), Dual 2D EKF |
| Kontrol Manual | Joystick Linux Wired USB & Wireless Bluetooth (`/dev/input/js*`, default `auto`, *hotplug* & *auto-reconnect*) |
| Daya (Robot) | Baterai LiPo 6S via buck converter 19V (satuan telemetri `0,2 V/LSB`) |
| IP Host (Jetson / Laptop) | `192.168.0.28/24` (`PC_IP` di `config.h`, `ipv4.never-default yes`) |
| IP STM32 (W5500) | `192.168.0.50/24` (`NET_IP` di `config.h`, parameter `stm_ip`) |
| Port & Paket UDP | Perintah `PC -> STM32`: UDP `5000` (`CmdPacket`, **11 byte**); Telemetri `STM32 -> PC`: UDP `5001` (`TelemPacket`, **66 byte**); little-endian + **CRC-16/CCITT-FALSE** |

### Peta Kontrak Topik ROS 2, Service, & Argumen Launch

#### 1. Topik Low-Level (`patrol_bridge_node` ↔ `patrol_integrator_node`)

| Topik | Tipe Pesan | Publisher | Subscriber | Frekuensi & Peran |
| --- | --- | --- | --- | --- |
| `/odom` | `nav_msgs/msg/Odometry` | `patrol_bridge` | `patrol_integrator` | ~20 Hz — Odometri murni encoder (`dt` dari `tick_ms` STM32; TF `odom -> base_link` diterbitkan bridge saat `use_integrator:=false` atau `use_ekf:=false`) |
| `/imu/data` | `sensor_msgs/msg/Imu` | `patrol_bridge` | `patrol_integrator` | ~20 Hz — Orientasi & gyro/akselerasi BNO08x + TF statis `base_link -> imu_link` |
| `/low_level/status` | `std_msgs/msg/String` (JSON) | `patrol_bridge` | `patrol_integrator` | ~20 Hz — Status hardware MCU (`seq`, `tick_ms`, `mode`, `flags`, `pwm_l/r`, `rpm_l/r`, `vx`, `estop_hw`, `watchdog`) |
| `/low_level/fault_bits` | `std_msgs/msg/UInt16` | `patrol_bridge` | Monitor / diagnostik | ~20 Hz — Bitmask fault hardware MCU (`ESTOP`, `BUMPER`, `IMU_FAULT`, `MOTOR_FAULT`) |
| `/low_level/battery_v` | `std_msgs/msg/Float32` | BMS / ADC opsional | `patrol_integrator` | Opsional — Tegangan baterai (V) untuk `batt_0v2` & ambang `BATT_LOW` / `BATT_CRITICAL` |
| `/low_level/cmd_vel` | `geometry_msgs/msg/Twist` | `patrol_integrator` | `patrol_bridge` *(saat `use_integrator:=true`)* | 50 Hz — Perintah kecepatan akhir hasil *priority arbiter* menuju hardware watchdog & STM32 |
| `/low_level/estop` | `std_msgs/msg/Bool` | `patrol_integrator` | `patrol_bridge` | On-change + 10 Hz — Sinyal E-STOP *latched* agar bridge mengunci `v=0, w=0` & menolak `AUTO`/`DIAG` |
| `/low_level/cmd` | `std_msgs/msg/String` | `patrol_integrator` | `patrol_bridge` | On-event — Perintah diskrit MCU (`MANUAL`, `AUTO`, `DIAG:<0..8>`, `RESET`) |
| `/wheel_rpm`, `/patrol/current`, `/patrol/flags`, `/patrol/mode` | `Float32MultiArray`, `UInt8` | `patrol_bridge` | Monitor / diagnostik | ~20 Hz — Telemetri diagnostik kanal roda, arus ACS758, flag bitmask, & mode firmware |
| `/patrol/diag` | `std_msgs/msg/UInt8` | Operator / uji | `patrol_bridge` | On-event — Uji satu kanal PWM (`1..8`, ditolak bila E-STOP aktif) |

#### 2. Topik Integrator (Lokalisasi, Persepsi, & Masukan Kendali)

| Topik | Tipe Pesan | Publisher | Subscriber | Frekuensi & Peran |
| --- | --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Autonomy / Remote Laptop | `patrol_integrator` *(atau `patrol_bridge` saat `use_integrator:=false`)* | Masukan kecepatan remote/otonom; **bebas *topic loop*** karena jalur output arbiter selalu lewat `/low_level/cmd_vel` |
| `/gps/fix`, `/gps/hdop`, `/gps/satellites` | `NavSatFix`, `Float32`, `Int32` | `patrol_gps_driver` / eksternal | `patrol_integrator` | 1–10 Hz — Plug-and-play GPS non-RTK (fusi EKF + `dlat`/`dlon`/`hacc`/`sat_fix` + geofence) |
| `/robot/heading` | `std_msgs/msg/Float64` | Sumber eksternal opsional | `patrol_integrator` | Opsional — Heading langsung cadangan saat IMU tidak aktif |
| `/perception/detections_json` | `std_msgs/msg/String` | `patrol_vision` (ZED 2i/2 / UVC) | `patrol_integrator` | ≤30 Hz — Deteksi YOLOv11s -> `persons_now`, `cnt_person`, `PERSON_ALARM`, `CAM_FAULT` |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `patrol_integrator` *(saat `use_ekf:=true`)* | Nav2 / Monitor | 20 Hz — Pose & kecepatan Dual 2D EKF + TF `map -> odom -> base_link` |
| `/odometry/gps` | `nav_msgs/msg/Odometry` | `patrol_integrator` | Monitor | On GPS fix — Posisi GPS ENU setelah datum terkunci |
| `/integrator/state` | `std_msgs/msg/String` (JSON) | `patrol_integrator` | Monitor | 20 Hz — State terpadu (`ekf_enabled`, `fsm`, `control`, `perception`, `gps`, `imu`, `ekf`, `odom`) |
| `/integrator/heading_deg` | `std_msgs/msg/Float64` | `patrol_integrator` | Monitor | 20 Hz — Heading fusi `[0, 360)` derajat (EKF -> heading langsung -> IMU) |

#### 3. Topik Komunikasi (`patrol_integrator_node` ↔ `patrol_bridge_node` / GCS) & Service

| Interface | Nama | Tipe | Kepemilikan & Peran |
| --- | --- | --- | --- |
| Pub (`integrator`) -> Sub (`bridge`) | `/comm/telemetry_raw` | `std_msgs/msg/UInt8MultiArray` (40 B) | 10 Hz — Frame biner kompak ber-CRC16 siap kirim; diteruskan `patrol_bridge` ke GCS UDP jika `comm_enabled:=true` |
| Pub (`integrator`) | `/comm/telemetry_json` | `std_msgs/msg/String` (*lazy*) | 10 Hz — Representasi JSON seluruh field paket telemetri untuk inspeksi cepat Laptop/Jetson |
| Pub (`bridge` / operator) -> Sub (`integrator`) | `/comm/cmd` | `std_msgs/msg/String` | On-event — Perintah GCS/operator (`ESTOP`, `CLEAR_ESTOP`, `MANUAL`, `AUTO`, `DIAG:<n>`, `RESET`, `RESET_COUNTERS`) |
| Service (`bridge`) | `/patrol/set_manual`, `/patrol/set_auto` | `std_srvs/srv/Trigger` | Pindah mode STM32 (`BTN_MANUAL` / `BTN_AUTO`; `AUTO` ditolak saat E-STOP aktif) |
| Service (`integrator`) | `/patrol/set_estop`, `/patrol/clear_estop` | `std_srvs/srv/Trigger` | Aktivasi & reset aman *latched* E-STOP (reset mensyaratkan tombol E-STOP lepas & stik tengah) |

**Argumen `patrol.launch.py`:**
- **Bridge (Hardware & Transport):** `stm_ip:=192.168.0.50`, `cmd_vel_timeout:=0.5`, `wheel_radius:=0.05`, `track_width:=0.30`, `rpm_target:=100.0`, `imu_yaw_offset_deg:=0.0`, `comm_enabled:=false`, `gcs_ip:=""`, `gcs_telem_port:=5010`, `gcs_cmd_port:=5011`.
- **Integrator (Koordinator Pusat):** `use_integrator:=true`, `use_ekf:=true`, `joystick_enabled:=true`, `manual_dev:=auto`, `manual_x:=0`, `manual_y:=1`, `btn_deadman:=4`, `btn_manual:=5`, `btn_turbo:=6`, `btn_auto:=7`, `btn_slow:=0`, `btn_estop:=2`, `btn_estop_reset:=9`, `require_deadman:=true`, `deadzone:=0.12`, `invert_x:=true`, `invert_y:=true`, `joy_disconnect_hold_sec:=1.0`, `protocol_version:=1`, `robot_id:=1`, `telemetry_hz:=10.0`, `mcu_timeout_sec:=0.5`, `cam_timeout_sec:=3.0`, `person_cooldown_sec:=5.0`, `batt_low_v:=21.6`, `batt_critical_v:=19.8`, `geofence_radius_m:=0.0`, `ref_lat:=""`, `ref_lon:=""`, `max_hdop:=5.0`.
- **GPS Serial Opsional:** `use_gps_driver:=false`, `gps_port:=/dev/ttyACM0`, `gps_baudrate:=9600`, `gps_min_satellites:=6`.

---

## 2. Diagram Arsitektur, Protokol Telemetri Kompak, & Kontrak GPS Non-RTK

```mermaid
flowchart LR
    JS["/dev/input/js*<br/>(USB / Bluetooth Hotplug)"] --> INT
    CMD["/cmd_vel<br/>(Autonomy / Remote)"] --> INT
    GPS["GPS Non-RTK / Driver"] -.->|"/gps/fix, /gps/hdop, /gps/satellites"| INT
    PERC["patrol_vision<br/>(ZED 2i/2 & USB UVC YOLOv11s)"] -.->|"/perception/detections_json"| INT
    BATT["BMS / ADC (opsional)"] -.->|"/low_level/battery_v"| INT

    INT["patrol_integrator_node<br/>(Unified Integrator::integrate() @ 20 Hz:<br/>Pose EKF + Perception + Joystick Mux + Patrol FSM)"]
    BRIDGE["patrol_bridge_node<br/>(Murni Hardware I/O + Watchdog + GCS Transport)"]

    INT -->|"/low_level/cmd_vel, /low_level/estop, /low_level/cmd"| BRIDGE
    BRIDGE -->|"/odom, /imu/data, /low_level/status, /low_level/battery_v"| INT
    BRIDGE -->|"UDP 5000 CmdPacket (11 B CRC16)"| STM["STM32F407 + W5500<br/>192.168.0.50"]
    STM -->|"UDP 5001 TelemPacket (66 B CRC16)"| BRIDGE

    INT -->|"/comm/telemetry_raw (40 B CRC16)"| BRIDGE
    BRIDGE -.->|"/comm/cmd"| INT
    BRIDGE <-.->|"UDP 5010/5011 (opsional)"| GCS["Ground Control Station"]

    INT --> OUT["/odometry/filtered, /odometry/gps, TF map->odom->base_link<br/>/integrator/state, /integrator/heading_deg, /comm/telemetry_json"]
```

### Architecture / Design Notes (Untuk Profesional)
- **Pemisahan Tanggung Jawab (*Separation of Concerns*):**
  - `patrol_bridge_node` **murni** lapisan I/O hardware STM32F4 & transport komunikasi UDP GCS dengan *hardware safety watchdog* (`cmd_vel_timeout`). Jika `patrol_integrator_node` mati paksa saat robot bergerak, watchdog langsung mengirim `v=0, w=0` ke STM32F4 secara deterministik. Saat `use_integrator:=false`, `patrol_bridge_node` langsung menerima `/cmd_vel` dan menerbitkan TF `odom -> base_link`.
  - `patrol_integrator_node` menjalankan satu kelas `patrol_bridge::Integrator` dengan satu siklus periodik `integrate()` (**20 Hz**): mengumpulkan input mentah, memfusi pose lewat Dual 2D EKF (`PatrolIntegrator`), menghitung orang terdeteksi ZED 2i (`PerceptionSubIntegrator`), memilih perintah gerak aman (`JoystickIntegrator`), menulis ke satu struct `IntegratorState` (`TelemetryPayload` 35 B + flag `running`), dan memetakan sinyal ke Patrol FSM (`updateFsmState()`). Detail lengkap tersedia di [docs/integrator.md](docs/integrator.md).
- **Single Source of Truth Protokol Biner:** `firmware/PatrolSTM/Core/Inc/protocol.h` dan `src/patrol_bridge/include/patrol_bridge/protocol.hpp` berbagi layout byte-per-byte identik (`CmdPacket` 11 B, `TelemPacket` 66 B, bitmask 16-bit `STATUS_*`, dan `CRC-16/CCITT-FALSE`), diverifikasi saat kompilasi oleh `static_assert` pada unit test GoogleTest.
- **Dual 2D EKF Bebas *Double-Counting* IMU (C++17 murni):** `ekf_odom` hanya memfusi kecepatan encoder (`/odom.twist`) + `gyro_z` IMU (`/imu/data.angular_velocity.z`) setelah penyelarasan awal yaw satu kali sehingga bebas *double-counting* yaw IMU dan menjaga kontinuitas lokal `odom -> base_link` sesuai REP-105; `ekf_map` memfusi yaw absolut IMU terdekorrelasi (`imu_yaw_decorr_scale = 2.5`, digerbang terhadap `ekf_map_.yaw()`) + posisi GPS ENU + GPS COG untuk `/odometry/filtered` dan TF `map -> odom`.

### Format Byte-Level Protokol Telemetri Kompak (40 Byte, Little-Endian, CRC-16/CCITT-FALSE)

Frame wire total **40 byte** (`SOF[2] + LEN[1] + PAYLOAD[35] + CRC16[2]`):

| Offset Frame | Offset Payload | Field | Tipe | Ukuran | Satuan / Skala & Sumber di `patrol_integrator_node` |
| --- | --- | --- | --- | --- | --- |
| `0..1` | — | `sof0`, `sof1` | `uint8_t[2]` | 2 B | Header sinkronisasi `0x50 ('P')`, `0x54 ('T')` |
| `2` | — | `length` | `uint8_t` | 1 B | Panjang payload tetap `35` (`0x23`) |
| `3` | `0` | `ver_id` | `uint8_t` | 1 B | `[7:4]` `protocol_version` (`0..15`), `[3:0]` `robot_id` (`0..15`) |
| `4` | `1` | `seq` | `uint8_t` | 1 B | *Rolling sequence counter* `0..255` (*wrap-around*) |
| `5` | `2` | `fsm_state` | `uint8_t` | 1 B | `0=INIT, 1=IDLE, 2=MANUAL, 3=AUTO, 4=FAULT, 5=ESTOP` |
| `6` | `3` | `fsm_reason` | `uint8_t` | 1 B | Kode alasan transisi/fault (`0=NONE` .. `12=PERSON_ALERT`) |
| `7..8` | `4..5` | `status_bits` | `uint16_t` | 2 B | Bitmask 16-bit kesehatan subsistem (Bit `0..10` aktif, `11..15` reserved `0`) |
| `9..10` | `6..7` | `cnt_bumper` | `uint16_t` | 2 B | Penghitung kumulatif benturan (`kFlagImpact`, *cooldown* & saturasi) |
| `11..12` | `8..9` | `cnt_stall` | `uint16_t` | 2 B | Penghitung kumulatif *motor stall* (`|pwm| >= thresh` & `rpm <= thresh`) |
| `13..14` | `10..11` | `cnt_person` | `uint16_t` | 2 B | Penghitung kumulatif deteksi orang (*rising-edge* + *cooldown*) |
| `15` | `12` | `persons_now` | `uint8_t` | 1 B | Jumlah orang pada frame `/perception/detections_json` terbaru (`0..255`) |
| `16..19` | `13..16` | `dlat` | `int32_t` | 4 B | `(lat - ref_lat) × 10⁶` (satuan `1e-6°`, *bounds-clamped*) |
| `20..23` | `17..20` | `dlon` | `int32_t` | 4 B | `(lon - ref_lon) × 10⁶` (satuan `1e-6°`, *bounds-clamped*) |
| `24..25` | `21..22` | `hacc` | `uint16_t` | 2 B | Akurasi horizontal 1-sigma dalam **cm** (`0.01 m/LSB`; `0xFFFF` = tidak diketahui) |
| `26` | `23` | `sat_fix` | `uint8_t` | 1 B | `[7:5]` `fix_type` (`0..7`), `[4:0]` jumlah satelit (`0..31`) |
| `27..28` | `24..25` | `vx` | `int16_t` | 2 B | Kecepatan linear dalam **cm/s** (EKF `vx` jika `use_ekf:=true`, else `/odom`) |
| `29..30` | `26..27` | `yaw_rate` | `int16_t` | 2 B | Laju yaw dalam **°/s** (`/imu/data` gyro Z, fallback EKF `wz`) |
| `31..32` | `28..29` | `heading` | `uint16_t` | 2 B | Heading kompas terfusi dalam **0,01°** `[0..35999]` (`0`=Utara, CW) |
| `33..34` | `30..31` | `pitch` | `int16_t` | 2 B | Sudut pitch dalam **0,01°** `[-18000..18000]` (dari `/imu/data`) |
| `35..36` | `32..33` | `roll` | `int16_t` | 2 B | Sudut roll dalam **0,01°** `[-18000..18000]` (dari `/imu/data`) |
| `37` | `34` | `batt_0v2` | `uint8_t` | 1 B | Tegangan baterai dalam **0,2 V/LSB** (`0,0..51,0 V`, dari `/low_level/battery_v`) |
| `38..39` | — | `crc16` | `uint16_t` | 2 B | CRC-16/CCITT-FALSE (`poly=0x1021`, `init=0xFFFF`) atas byte `0..37`, little-endian |

**Peta 16-bit `status_bits`:** `bit0=ESTOP`, `bit1=BUMPER`, `bit2=STALL`, `bit3=BATT_LOW`, `bit4=BATT_CRITICAL`, `bit5=IMU_FAULT`, `bit6=GPS_FAULT`, `bit7=CAM_FAULT`, `bit8=MOTOR_FAULT`, `bit9=PERSON_ALARM`, `bit10=GEOFENCE`, `bit11..15=Reserved (0)`.

- **Kontrak Integrasi GPS Non-RTK Plug-and-Play** (siap dipakai tanpa ubah kode Integrator; disesuaikan untuk GPS non-RTK berakurasi nominal **2–5 meter** yang rentan *multipath* dan *drift* saat diam):
  - `/gps/fix` (`sensor_msgs/msg/NavSatFix`): `status.status >= 0` (`STATUS_FIX`), `latitude` & `longitude` WGS84 derajat desimal valid (bukan `NaN`/Null Island `(0,0)`), `position_covariance_type = 0` jika memakai `/gps/hdop` (atau `1`/`2` dengan variansi Timur `[0]` & Utara `[4]` dalam $\text{m}^2$ sebagai *fallback*).
  - `/gps/hdop` (`std_msgs/msg/Float32`): `data` nilai HDOP tanpa satuan (`> 0.0` dan `<= max_hdop`, default `5.0`), otomatis dipetakan ke kovariansi EKF $\sigma = \max(1.5,\; \text{HDOP} \times 1.5)\text{ m}$ (`gps_min_std_m = 1.5` m sebagai batas bawah realistis non-RTK agar EKF tidak terlalu percaya pada jitter meter-level).
  - **Proteksi *Multipath* & *Blackout*:** Menggunakan *2-DOF Mahalanobis $\chi^2$ gate* (`gps_mahalanobis_gate = 16.0`, $\approx 4\sigma$) untuk menolak lonjakan *multipath* tunggal, serta mekanisme *clustered blackout resync* (`gps_resync_rejects = 5`) agar pemulihan posisi setelah kehilangan sinyal tetap aman tanpa lonjakan acak.
  - **Zero-Velocity GPS Freeze (ZUPT Anti *Stationary Drift*):** Saat robot diam (`|vx| < zupt_enter_vx_mps` dan `|wz| < zupt_enter_wz_rad_s` selama `zupt_enter_debounce_sec`), fusi posisi GPS dibekukan dan *process noise* posisi stasioner (`q_xy`) dinolkan sehingga `map -> odom` tidak bergeser oleh *drift* GPS non-RTK; aktif kembali mulus setelah melewati ambang histeresis (`zupt_exit_vx_mps`, `zupt_exit_wz_rad_s`) selama `zupt_exit_debounce_sec`. Seluruh ambang dapat diubah via YAML parameter ROS 2 (`zupt_enabled`, `zupt_enter_vx_mps=0.03`, `zupt_enter_wz_rad_s=0.03`, `zupt_exit_vx_mps=0.06`, `zupt_exit_wz_rad_s=0.06`, `zupt_enter_debounce_sec=0.8`, `zupt_exit_debounce_sec=0.2`).
  - **Multi-Fix Datum Averaging:** Auto-datum mengumpulkan `datum_avg_samples` (default `8`) *fix* awal yang lolos filter kualitas `datum_max_hdop` (default `3.0`) dan `datum_min_satellites` (default `6`, dari `/gps/satellites` bila tersedia; wajib bila `datum_require_satellites=true`), lalu merata-ratakan `lat`, `lon`, `alt` sebelum mengunci origin ENU tanpa lonjakan. Jika waktu tunggu melebihi `datum_avg_timeout_sec` (default `15.0` s), integrator otomatis memakai *fallback* rata-rata dari sampel valid yang sudah terkumpul dan mencatat peringatan pada log.
  - **Adaptive GPS Covariance Inflation:** Saat residual inovasi Mahalanobis 2-DOF $d^2$ melampaui referensi `gps_adaptive_d2_ref` (default `2.0`) namun masih di bawah *hard gate*, variansi GPS diinflasikan secara adaptif dan dibatasi pada rentang `[gps_adaptive_scale_min, gps_adaptive_scale_max]` (default `[1.0, 25.0]`, slope `gps_adaptive_gain=1.0`) agar *multipath* semi-urban tidak menarik pose EKF secara agresif.
  - **Fusi Heading GPS COG (Koreksi Bias Magnetometer BNO08x):** Course-Over-Ground (`atan2(dy, dx)` ENU) hanya difusikan saat robot melaju lurus ke depan (`vx > cog_min_vx_mps=0.6`, `|wz| < cog_max_wz_rad_s=0.1`), kondisi *fix* baik (`hdop <= cog_max_hdop=2.5`, satelit `>= cog_min_satellites=6`), dan perpindahan `>= cog_min_disp_m=1.5` m. COG tidak pernah dipakai saat diam/mundur/berputar; estimator *low-pass* (`cog_bias_alpha=0.2`, batas `cog_max_bias_rad=0.52`) secara bertahap mengoreksi bias *hard/soft-iron* magnetometer BNO08x dan mempertahankannya saat robot melambat atau berhenti.
  - **Driver Serial GPS Non-RTK Bawaan (`patrol_gps_driver_node`):** Parser C++17 murni tanpa dependensi eksternal untuk **NMEA-0183 (`GGA`/`GSA`)** dan **u-blox `UBX-NAV-PVT`** lewat POSIX `termios` (auto-reconnect). Membuang kalimat dengan *checksum* rusak, terpotong, `fix_quality < min_fix_quality` (default `1`), `satellites < min_satellites` (default `6`), atau `hdop > max_hdop` (default `5.0`). Diaktifkan opsional via `ros2 launch patrol_bridge patrol.launch.py use_gps_driver:=true gps_port:=/dev/ttyACM0 gps_baudrate:=9600` (default `false` sehingga tidak mengganggu alur GPS eksternal yang sudah ada). Seluruh ambang (`port`, `baudrate`, `frame_id`, `min_fix_quality`, `min_satellites`, `max_hdop`, `hdop_scale_m`, `min_std_m`, `reconnect_sec`) berupa parameter ROS 2 yang dapat ditimpa dari YAML.

---

## 3. Struktur Direktori

```text
patrol_ws/
├── .vscode/                             # Konfigurasi portabel VS Code (ekstensi, IntelliSense, task build)
├── docker/
│   ├── .dockerignore                    # Jaga build context docker/ seminimal mungkin
│   ├── Dockerfile                       # Image ringan ros:humble-ros-base (bridge/integrator/UVC)
│   ├── Dockerfile.zed.jetson            # ZED SDK 5.2 (L4T 35.4) + zed-ros2-wrapper v5.2.2 + ROS 2 Humble (ARM64)
│   └── Dockerfile.zed.x86               # ZED SDK 5.2 (CUDA 12.8) + zed-ros2-wrapper v5.2.2 + ROS 2 Humble (Laptop x86_64)
├── docs/
│   ├── integrator.md                    # Arsitektur Integrator, tabel field byte-level, status_bits, & Patrol FSM
│   └── nomachine_setup.md               # Panduan Remote Access NoMachine (headless) & alur kerja patrol_ws
├── CHANGELOG.md                         # Catatan rilis & perubahan (Keep a Changelog)
├── models/
│   └── .gitkeep                         # Penyimpanan lokal model YOLOv11s (.pt/.onnx/.engine, git-ignored)
├── scripts/
│   ├── export_yolo11s.sh                # Export ONNX 640x384 / 640x640 (opset 13/12) & compile TensorRT FP16 lokal
│   ├── run_docker.sh                    # Container ringan lintas arsitektur (bridge/integrator/UVC)
│   ├── run_zed_docker.sh                # Container ZED 2i/2 isolated (.zed_resources, USB 3.0 check, MAXN, eMMC clean)
│   └── setup_stm32_net.sh               # Set IP statis 192.168.0.28/24 (never-default yes)
├── src/
│   ├── patrol_bridge/                   # Bridge UDP <-> STM32, Central Integrator Coordinator (EKF, Joystick, Perception, Telemetry), GPS NMEA/UBX
│   └── patrol_vision/                   # Package YOLOv11s C++17 (ZED 2i/2 zero-copy + depth ROI & USB UVC V4L2, TRT/ORT/OpenCV)
│       ├── CMakeLists.txt
│       ├── package.xml
│       ├── README.md                    # Dokumentasi ringkas arsitektur, topik, & quick-start patrol_vision
│       ├── config/
│       │   └── zed2_patrol.yaml         # Profil hemat GPU ZED 2i/2 (HD720->640x360 BGR8, NEURAL_LIGHT, tanpa TF/pointcloud)
│       ├── include/patrol_vision/
│       │   ├── depth_fusion.hpp         # Ekstraksi median depth center-ROI 30% + zona STOP/SLOW/CLEAR (<0.1 ms)
│       │   └── yolo11_engine.hpp        # Letterbox 640x384/640x640, antarmuka backend zero-copy, & deklarasi detektor
│       ├── src/
│       │   ├── yolo11_engine.cpp        # Preprocess, decode dinamis [1, 4+C, N], NMS, & backend (TRT 8.5+/10.x, ORT, OpenCV)
│       │   └── yolo_detector_node.cpp   # Komponen ROS 2 (ZED 2i/2 RGB+Depth, USB UVC, stereo_left fallback, JSON & lazy debug)
│       ├── launch/
│       │   ├── perception_standby.launch.py  # Peluncuran USB UVC RGB / fallback UVC stereo_left
│       │   └── perception_zed2.launch.py     # Komposisi zero-copy zed_wrapper + YOLOv11s satu container (30 Hz)
│       └── test/
│           └── test_depth_fusion.cpp    # Unit test gtest ekstraksi median depth, zona obstacle, & letterbox scaling
├── firmware/
│   ├── COLCON_IGNORE                    # Agar colcon build selalu mengabaikan folder firmware
│   └── PatrolSTM/                       # Proyek STM32CubeIDE (STM32F407VGTX + W5500)
├── requirements-yolo.txt                # Khusus export offline satu kali .pt -> .onnx di virtualenv Laptop (numpy<2)
├── .dockerignore                        # Cegah build/models/.zed_resources masuk build context Docker
├── .gitattributes                       # Tandai Drivers/ & Middlewares/ STM32 sebagai vendored
└── .gitignore                           # Abaikan build/, .zed_resources/, *.engine, *.onnx, *.svo*, dll.
```

---

## 4. Panduan Setup Awal (Satu Kali)

### A. Setup Awal di Jetson AGX Xavier (Docker Hemat eMMC)

Ubuntu 20.04 (L4T 35.4.1) tidak memiliki paket `apt` resmi untuk ROS 2 Humble/Jazzy, sehingga runtime memakai image minimal `patrol-ros2:humble` (berbasis `ros:humble-ros-base` `arm64`) dengan workspace di-mount langsung dari host.

1. **Prasyarat di Jetson:**
   - Docker aktif dan user masuk grup `docker` (cukup sekali, lalu login ulang):
     ```bash
     sudo usermod -aG docker "$USER"
     ```
   - Clone repositori:
     ```bash
     git clone https://github.com/FauzanAugustio28/patrol-robot.git ~/patrol_ws
     cd ~/patrol_ws
     ```

2. **Atur IP statis Ethernet untuk STM32 (tanpa mengganggu Wi-Fi/internet/NoMachine):**
   ```bash
   # Cek nama port Ethernet (biasanya eth0 di Jetson)
   nmcli device status
   sudo ./scripts/setup_stm32_net.sh eth0
   ```
   Skrip membuat profil NetworkManager `stm32-eth` dengan IP `192.168.0.28/24`, `ipv4.never-default yes`, dan `connection.autoconnect yes`, sehingga rute internet/NoMachine tetap utuh dan koneksi aktif otomatis setelah reboot.

3. **Build image Docker minimal (`patrol-ros2:humble`) & kompilasi awal workspace:**
   ```bash
   ./scripts/run_docker.sh build
   ./scripts/run_docker.sh colcon build --symlink-install
   ```
   > **Tips hemat eMMC (~20 GB):** `docker/Dockerfile` tidak memasang GUI/RViz dan membersihkan cache `apt`. Bila ruang menipis setelah rebuild, jalankan `docker image prune -f`.

Setelah ketiga langkah di atas selesai, Jetson siap dioperasikan secara **offline** setiap hari tanpa rebuild (lihat **Bagian 6B**).

---

### B. Setup Awal di Laptop (Development)

Laptop (`amd64`) berfungsi sebagai mesin pengembangan utama (**VS Code** untuk ROS 2 C++17 di `src/`, **STM32CubeIDE** untuk firmware di `firmware/PatrolSTM`), sekaligus dapat langsung menguji robot tanpa Jetson lewat port LAN/USB-Ethernet.

#### 1. Prasyarat Laptop (`amd64`)

- **OS & ROS 2:** Ubuntu 22.04 (**ROS 2 Humble**) atau Ubuntu 24.04 (**ROS 2 Jazzy**) dengan `colcon` (`python3-colcon-common-extensions`) dan `rosdep`, atau gunakan Docker (`./scripts/run_docker.sh`).
- **IDE:** **VS Code** dan **STM32CubeIDE** (versi Linux `x86_64` — installer resmi STM32CubeIDE otomatis memasang *udev rules* ST-Link).
- **Hak akses perangkat Linux (cukup sekali, lalu logout/login):**
  ```bash
  sudo usermod -aG input "$USER"              # baca /dev/input/js* (joystick)
  sudo usermod -aG dialout,plugdev "$USER"    # akses USB/serial & ST-Link
  ```
  *(Jika ST-Link belum terdeteksi di Linux, pastikan paket `stlink-tools` atau udev rules bawaan STM32CubeIDE di `/etc/udev/rules.d/49-stlinkv*.rules` aktif, lalu jalankan `sudo udevadm control --reload-rules && sudo udevadm trigger`.)*

#### 2. Setup VS Code untuk ROS 2 (`src/`)

1. Clone repositori dan buka di VS Code:
   ```bash
   git clone https://github.com/FauzanAugustio28/patrol-robot.git ~/patrol_ws
   cd ~/patrol_ws
   code .
   ```
2. Saat VS Code membuka folder, klik **Install All** pada notifikasi ekstensi rekomendasi (`.vscode/extensions.json`: **C/C++**, **CMake Tools**, dan **ROS 2**).
3. Pasang dependensi ROS 2 (cukup sekali), lalu build awal dengan ekspor `compile_commands.json` agar IntelliSense C++17 & header `rclcpp` terbaca bersih tanpa error merah:
   ```bash
   source /opt/ros/humble/setup.bash           # ganti 'humble' -> 'jazzy' di Ubuntu 24.04
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
   ```
   > **Shortcut VS Code:** Tekan **`Ctrl+Shift+B`** untuk menjalankan task `colcon: build` di `.vscode/tasks.json` (otomatis men-source ROS 2 dan memperbarui `build/compile_commands.json` yang dirujuk `.vscode/settings.json`). Jika berpindah antara build native (Jazzy) dan Docker (Humble), bersihkan dulu dengan `rm -rf build install log` (atau task `colcon: clean build`).

Untuk menjalankan dan menguji langsung dari laptop ke STM32, lanjut ke **Bagian 6A**.

#### 3. Setup STM32CubeIDE untuk Firmware (`firmware/PatrolSTM`)

> **Peringatan Penting:** **Jangan** menjadikan root `patrol_ws` (atau `firmware/PatrolSTM`) sebagai *workspace* STM32CubeIDE agar folder `.metadata/` tidak mengotori repositori. Gunakan direktori workspace terpisah, misalnya `~/STM32CubeIDE/workspace_patrol`.

1. Buka **STM32CubeIDE** dan pilih workspace terpisah (mis. `~/STM32CubeIDE/workspace_patrol`).
2. Import proyek firmware: pilih **File -> Open Projects from File System...** (atau **File -> Import -> General -> Existing Projects into Workspace** dengan opsi *Copy projects into workspace* **tidak** dicentang), lalu arahkan ke `~/patrol_ws/firmware/PatrolSTM`. Proyek bernama **`Patrol`** akan muncul di Project Explorer.
3. **Konfigurasi jaringan firmware:** buka `firmware/PatrolSTM/Core/Inc/config.h` bila perlu memeriksa/mengubah:
   - `NET_IP` (`192.168.0.50` — IP STM32/W5500, dipasangkan dengan argumen `stm_ip` di ROS 2)
   - `PC_IP` (`192.168.0.28` — IP tujuan telemetri ke Jetson/laptop)
   - `CMD_PORT` (`5000`) & `TELEM_PORT` (`5001`)
4. **Build & Flash via ST-Link:**
   - Hubungkan ST-Link ke board STM32F407VGTX.
   - Klik **Project -> Build Project** (ikon palu) untuk kompilasi `Debug/Patrol.elf`.
   - Klik **Run -> Debug** (ikon serangga) atau **Run -> Run** untuk mem-flash firmware ke MCU (konfigurasi `Patrol Debug` sudah mengaktifkan *Live Expressions*).

> **Mengapa VS Code & STM32CubeIDE hanya dipasang di laptop?** STM32CubeIDE hanya tersedia resmi untuk arsitektur `amd64`/`x86_64` (tidak mendukung `arm64` Jetson), dan menjaga Jetson tetap *headless* murni menghemat RAM, daya baterai, serta sisa eMMC ~20 GB untuk runtime robot.

---

### C. Remote Access ke Jetson (NoMachine)

Untuk mengakses desktop dan terminal NVIDIA Jetson secara *headless* (tanpa monitor HDMI) dari Laptop Linux melalui **USB Device Mode (`192.168.55.1`)** maupun **LAN/Wi-Fi**, lengkap dengan alur `git pull`, build/launch Docker `patrol_ws`, serta pemantauan GUI (`rviz2` / `rqt_graph`), lihat panduan terpisah di [docs/nomachine_setup.md](docs/nomachine_setup.md).

---

## 5. Konfigurasi Kontroler (Wired USB & Wireless Bluetooth)

Baik kontroler **Wired (USB)** maupun **Wireless (Bluetooth via BlueZ di OS host)** diekspos oleh kernel Linux sebagai perangkat `/dev/input/js*`. Integrator joystick (`patrol_bridge::JoystickIntegrator`) berjalan di dalam koordinator pusat `patrol_integrator_node` (50 Hz non-blocking, menerbitkan perintah hasil arbiter ke `/low_level/cmd_vel` dan `/low_level/estop`) dengan default `manual_dev:=auto` (memindai `/dev/input/js0..js15`, atau path eksplisit `manual_dev:=/dev/input/js0`).

### A. Mode Wired (USB)

1. Colokkan kabel USB kontroler ke laptop atau Jetson (boleh sebelum maupun sesudah node ROS 2 dijalankan).
2. Verifikasi perangkat terdeteksi dan baca respon stik/tombol:
   ```bash
   ls -l /dev/input/js*
   jstest /dev/input/js0
   ```
   *(Di kontainer Docker Jetson, `scripts/run_docker.sh` sudah me-mount `/dev/input:/dev/input` dengan `--device-cgroup-rule='c 13:* rmw'`, sehingga perangkat langsung muncul tanpa restart kontainer.)*

### B. Mode Wireless (Bluetooth)

> **Catatan Hardware & Host:** Proses pairing Bluetooth selalu dilakukan di **OS host** (Ubuntu Laptop atau Jetson), **bukan** di dalam kontainer Docker. Khusus **Jetson AGX Xavier** (tanpa Bluetooth onboard pada carrier board standar), pasang modul M.2 Wi-Fi/BT atau USB Bluetooth dongle terlebih dahulu.

1. Aktifkan mode *pairing* pada gamepad (mis. tahan tombol **Share + PS** pada DualShock 4, atau tombol *Pair* pada gamepad Bluetooth Anda).
2. Lakukan pairing melalui `bluetoothctl` di terminal **OS host**:
   ```bash
   bluetoothctl
   power on
   agent on
   default-agent
   scan on
   # Tunggu hingga alamat MAC kontroler muncul, lalu ganti <MAC> di bawah:
   pair <MAC>
   trust <MAC>
   connect <MAC>
   scan off
   quit
   ```
   > **Penting:** Langkah `trust <MAC>` wajib dijalankan agar kontroler otomatis tersambung kembali setiap kali dinyalakan ulang atau bangun dari *sleep* tanpa perlu pairing ulang.
3. Pastikan kernel membuat node joystick di `/dev/input/js*` (bisa muncul di `js0` atau `js1`):
   ```bash
   ls -l /dev/input/js*
   jstest /dev/input/js0   # atau /dev/input/js1 jika js0 sudah terpakai
   ```

### C. Verifikasi Mapping & Penyesuaian Parameter

Sebagian gamepad memiliki nomor *axis* atau tombol (`R1`/`R2`) berbeda antara mode USB dan mode Bluetooth. Cek indeks aktualnya dengan `jstest /dev/input/js*` (gerakkan stik kiri maju/mundur & kiri/kanan, lalu tekan tombol untuk `MANUAL` dan `AUTO`), kemudian timpa langsung lewat argumen `ros2 launch` tanpa mengedit kode:

```bash
# Default (PS / DualShock / F710 DirectInput):
# manual_dev:=auto  manual_x:=0  manual_y:=1
# btn_deadman:=4 (L1)  btn_manual:=5 (R1)  btn_turbo:=6 (L2)  btn_auto:=7 (R2)
# btn_slow:=0 (Square/A)  btn_estop:=2 (Circle/B)  btn_estop_reset:=9 (Start)
# require_deadman:=true  deadzone:=0.12  invert_x:=true  invert_y:=true

# Contoh jika mode Bluetooth memetakan R1=4, R2=5 dan perangkat muncul di js1 (tanpa EKF):
ros2 launch patrol_bridge patrol.launch.py \
  use_ekf:=false \
  manual_dev:=auto \
  btn_deadman:=6 btn_manual:=4 btn_auto:=5

# Contoh mengunci path eksplisit dan mengubah arah axis / deadzone:
ros2 launch patrol_bridge patrol.launch.py \
  use_ekf:=false \
  manual_dev:=/dev/input/js0 \
  manual_x:=0 manual_y:=1 deadzone:=0.15 invert_x:=true invert_y:=true
```

### D. Perilaku Failsafe, E-STOP & Priority Arbiter

- **Priority Mux Deterministik:** `E-STOP` > `Disconnect Failsafe Hold` > `Joystick Lokal (Deadman)` > `Fallback ROS /cmd_vel` (remote Laptop / otonom).
- **Deadman & Skala Kecepatan:** Tahan **L1 (`btn_deadman:=4`)** untuk menggerakkan robot (skala normal `0.70`), tambah **L2 (`btn_turbo:=6`)** untuk `1.00`, atau tambah **Square/A (`btn_slow:=0`)** untuk presisi `0.35`. Melepas deadman menghentikan kecepatan ke `0.0` pada tick 20 ms yang sama.
- **Latched E-STOP:** Tekan **Circle/B (`btn_estop:=2`)** atau panggil `/patrol/set_estop` untuk mengunci `v=0, w=0`, men-set bit `ESTOP` pada telemetri, dan mengirim `BTN_MANUAL`. Reset hanya diterima bila tombol E-STOP dilepas & stik di tengah melalui **Start (`btn_estop_reset:=9`)** atau `/patrol/clear_estop`.
- **Auto-Stop Seketika (*Anti-Runaway*) & Auto-Reconnect:** Saat kabel USB dicabut atau koneksi Bluetooth terputus, `JoystickIntegrator` langsung mendeteksi `POLLHUP`/`ENODEV` dan probe `JSIOCGVERSION`, mengunci kecepatan `0.0` selama `joy_disconnect_hold_sec` (`1.0` s) sambil memicu `BTN_MANUAL`, serta memindai ulang setiap 1 detik tanpa *busy-wait* dan tanpa restart node maupun kontainer Docker.

---

## 6. Panduan Operasional (Menjalankan Sistem)

### A. Cara Menjalankan di Laptop (Mode Development / Uji Langsung ke STM32)

Gunakan alur berikut untuk menguji robot langsung dari laptop ke STM32 (tanpa Jetson):

1. **Persiapan Koneksi & Perangkat:**
   - Hubungkan kabel Ethernet / USB-LAN dari laptop ke modul W5500 STM32, lalu aktifkan profil IP statis `192.168.0.28/24` (cukup sekali per interface; setelah tersimpan, profil `stm32-eth` otomatis aktif setiap kabel tercolok):
     ```bash
     cd ~/patrol_ws
     nmcli device status                                  # cek nama interface (mis. enp3s0 / enx...)
     sudo ./scripts/setup_stm32_net.sh <NAMA_INTERFACE>
     ```
   - Hubungkan kontroler (**Wired USB** atau **Wireless Bluetooth** yang sudah ter-pair & ter-`trust`, lihat **Bagian 5**).

2. **Build & Source Workspace:**
   ```bash
   cd ~/patrol_ws
   source /opt/ros/humble/setup.bash                      # ganti 'humble' -> 'jazzy' di Ubuntu 24.04
   colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
   source install/setup.bash
   ```
   *(Jika kode C++ tidak berubah sejak build terakhir, cukup `source /opt/ros/humble/setup.bash && source install/setup.bash`.)*

3. **Verifikasi Cepat Hardware:**
   ```bash
   ping -c 3 192.168.0.50
   ls -l /dev/input/js*
   ```

4. **Menjalankan Node ROS 2:**
   ```bash
   # Mode penuh (Bridge + Integrator: Dual EKF + Joystick + Perception + Telemetry):
   ros2 launch patrol_bridge patrol.launch.py

   # Mode kontrol manual + telemetri tanpa EKF (Joystick, Perception, FSM & Telemetry tetap aktif):
   ros2 launch patrol_bridge patrol.launch.py use_ekf:=false

   # Mode bridge murni (tanpa patrol_integrator_node; menerima /cmd_vel langsung & terbitkan TF odom->base_link):
   ros2 launch patrol_bridge patrol.launch.py use_integrator:=false

   # Contoh override argumen kontroler (lihat Bagian 5C untuk remapping penuh):
   ros2 launch patrol_bridge patrol.launch.py \
     use_ekf:=false \
     manual_dev:=/dev/input/js0 \
     btn_manual:=5 btn_auto:=7 deadzone:=0.12
   ```

5. **Monitoring Telemetri (Terminal Kedua):**
   ```bash
   cd ~/patrol_ws
   source /opt/ros/humble/setup.bash                      # ganti 'humble' -> 'jazzy' di Ubuntu 24.04
   source install/setup.bash

   ros2 topic list
   ros2 topic hz /imu/data
   ros2 topic hz /odom
   ros2 topic echo /low_level/status --once
   ros2 topic echo /comm/telemetry_json --once            # aktif saat use_integrator:=true
   ros2 topic echo /integrator/state --once               # aktif saat use_integrator:=true
   ```

6. **Berhenti Aman:**
   Tekan **`Ctrl+C`** pada terminal `ros2 launch` untuk menghentikan seluruh node dengan bersih.

---

### B. Cara Menjalankan di Jetson AGX Xavier (Mode Runtime / Operasional Harian)

Bagian ini khusus untuk **operasional harian setelah reboot** bagi Jetson yang telah menyelesaikan setup awal (**Bagian 4A**). Seluruh proses berjalan **100% offline** (tanpa internet) dan **tanpa `colcon build` ulang** selama kode C++ tidak berubah.

#### 1. Menjalankan Ulang Harian (Offline, Tanpa Internet & Tanpa Rebuild)

1. Colokkan kabel LAN STM32 ke port `eth0` Jetson (profil `stm32-eth` otomatis aktif di `192.168.0.28/24` berkat `connection.autoconnect yes`) dan hubungkan kontroler (USB atau Bluetooth yang sudah di-`trust`), lalu nyalakan sistem.
2. Buka shell kontainer Docker `patrol-ros2:humble`:
   ```bash
   cd ~/patrol_ws
   ./scripts/run_docker.sh
   ```
   *Entrypoint* kontainer (`/usr/local/bin/patrol_entrypoint.sh`) otomatis me-`source` `/opt/ros/humble/setup.bash` dan `/patrol_ws/install/setup.bash` dari workspace host yang di-mount ke `/patrol_ws`, sehingga Anda tidak perlu menjalankan `colcon build` ulang selama kode tidak berubah.
3. Di dalam shell kontainer, lakukan verifikasi singkat lalu luncurkan node ROS 2:
   ```bash
   # Verifikasi singkat koneksi STM32 & perangkat joystick
   ping -c 2 192.168.0.50
   ls -l /dev/input/js*

   # Mode penuh (Bridge + Integrator: Dual EKF + Joystick + Perception + Telemetry):
   ros2 launch patrol_bridge patrol.launch.py

   # Mode manual + telemetri hemat CPU (EKF bypass, Joystick & Telemetry tetap aktif):
   ros2 launch patrol_bridge patrol.launch.py use_ekf:=false

   # Mode bridge murni (tanpa integrator, langsung /cmd_vel -> STM32):
   ros2 launch patrol_bridge patrol.launch.py use_integrator:=false
   ```
   *(Opsional satu baris langsung dari host Jetson tanpa masuk shell interaktif: `./scripts/run_docker.sh ros2 launch patrol_bridge patrol.launch.py use_ekf:=false`.)*

#### 2. Monitoring Telemetri di Terminal Kedua Jetson

Karena `scripts/run_docker.sh` tidak menetapkan nama kontainer statis (`--name`), buka tab terminal kedua di **host Jetson**, cek kontainer `patrol-ros2:humble` yang sedang berjalan, lalu masuk ke sesi tersebut:

```bash
# Di terminal kedua host Jetson:
docker ps
docker exec -it <CONTAINER_ID_ATAU_NAMA> bash
```

`/root/.bashrc` di dalam kontainer otomatis me-`source` ROS 2 Humble dan `/patrol_ws/install/setup.bash`, sehingga Anda dapat langsung memantau telemetri:

```bash
ros2 topic list
ros2 topic hz /imu/data
ros2 topic hz /odom
ros2 topic echo /low_level/status --once
ros2 topic echo /comm/telemetry_json --once                 # aktif saat use_integrator:=true
ros2 topic echo /integrator/state --once                    # aktif saat use_integrator:=true
```

#### 3. Prosedur Mematikan Jetson dengan Aman

1. Tekan **`Ctrl+C`** pada terminal `ros2 launch` untuk menghentikan seluruh node ROS 2.
2. Ketik **`exit`** untuk keluar dari kontainer Docker (kontainer otomatis dibersihkan oleh flag `--rm` di `scripts/run_docker.sh`).
3. Matikan sistem operasi Jetson sebelum mencabut adaptor atau baterai LiPo:
   ```bash
   sudo shutdown now
   ```
   Tunggu hingga indikator daya Jetson padam sepenuhnya sebelum memutus suplai daya.

---

### C. Alur Update Kode, Tuning Parameter, dan Flash STM32

Referensi cepat untuk pembaruan di laboratorium maupun di lapangan:

| Skenario | Lokasi | Ringkasan Langkah | Perlu Rebuild? |
| --- | --- | --- | --- |
| **Tuning parameter cepat** | Jetson / Laptop | Override argumen `ros2 launch` (sementara) atau edit `src/patrol_bridge/launch/patrol.launch.py` dengan `nano` (persisten) | **Tidak** (berkat `--symlink-install`) |
| **Update kode C++ (Online)** | Laptop -> GitHub -> Jetson | `git push` di laptop -> `git pull origin main` di host Jetson -> rebuild paket di Docker | **Ya** (`--packages-select`) |
| **Update kode C++ (Offline USB-C)** | Laptop -> Jetson (`192.168.55.1`) | `rsync` folder `src/` via kabel USB-C -> rebuild paket di Docker Jetson | **Ya** (`--packages-select`) |
| **Update & Flash Firmware STM32** | Laptop (+ ST-Link) / Jetson | Build & flash lewat STM32CubeIDE di laptop, atau kirim `.bin` via `scp` + `st-flash` di Jetson | Firmware di STM32 saja |

1. **Tuning parameter cepat di Jetson (tanpa rebuild):**
   ```bash
   # Sementara (override langsung saat launch):
   ros2 launch patrol_bridge patrol.launch.py use_integrator:=false rpm_target:=80.0 deadzone:=0.15

   # Persisten (edit file launch dari host Jetson; langsung berlaku pada peluncuran berikutnya):
   nano ~/patrol_ws/src/patrol_bridge/launch/patrol.launch.py
   ```

2. **Update kode C++ (Online via GitHub):**
   - Di laptop: ubah kode di VS Code, verifikasi build (`Ctrl+Shift+B`), lalu `git add`, `git commit`, dan `git push origin main` (artefak build ROS 2 & STM32CubeIDE otomatis diabaikan `.gitignore`).
   - Di host Jetson:
     ```bash
     cd ~/patrol_ws
     git pull origin main
     ./scripts/run_docker.sh colcon build --symlink-install --packages-select <nama_paket>
     ```
     *(Ganti `<nama_paket>` dengan `patrol_bridge` atau `patrol_vision`; hilangkan `--packages-select ...` bila keduanya berubah.)*

3. **Update kode C++ (Offline di lapangan via USB-C `192.168.55.1`):**
   ```bash
   # 1. Dari laptop (terhubung ke port USB-C Jetson; sesuaikan <jetson_user>):
   rsync -avz ~/patrol_ws/src/ <jetson_user>@192.168.55.1:~/patrol_ws/src/

   # 2. Di host Jetson (lokal atau via ssh <jetson_user>@192.168.55.1):
   cd ~/patrol_ws
   ./scripts/run_docker.sh colcon build --symlink-install --packages-select <nama_paket>
   ```

4. **Update & Flash Firmware STM32 (`firmware/PatrolSTM`):**
   - **Cara utama (Laptop + ST-Link):** Edit, build, dan flash langsung melalui **STM32CubeIDE** di laptop (lihat **Bagian 4B.3**). Selama IP tetap `192.168.0.28` <-> `192.168.0.50` dan format paket UDP tidak berubah, Jetson langsung dapat berkomunikasi tanpa perubahan tambahan.
   - **Opsi *headless* di lapangan (via Jetson + ST-Link):** Hasilkan file `.bin` di laptop (aktifkan *Convert to binary file* pada *MCU Post build outputs* STM32CubeIDE atau konversi dari `Debug/Patrol.elf` dengan `arm-none-eabi-objcopy -O binary ~/patrol_ws/firmware/PatrolSTM/Debug/Patrol.elf Patrol.bin`), lalu kirim dan flash dari host Jetson:
     ```bash
     # Dari laptop (mis. via USB-C 192.168.55.1):
     scp Patrol.bin <jetson_user>@192.168.55.1:~/

     # Di host Jetson (membutuhkan paket sekali pasang: sudo apt install stlink-tools):
     st-flash write ~/Patrol.bin 0x08000000
     ```

---

## 7. Uji Diagnostik & Troubleshooting

### Pemeriksaan Telemetri Detail & Uji Service

Jalankan di terminal kedua (Laptop atau `docker exec` di Jetson) saat node aktif untuk memeriksa isi paket telemetri dan perpindahan mode:

```bash
# Cek status low-level hardware, fault bits, telemetri kompak, & sampel odometri/IMU
ros2 topic echo /low_level/status --once
ros2 topic echo /low_level/fault_bits --once
ros2 topic echo /comm/telemetry_json --once
ros2 topic echo /wheel_rpm --once
ros2 topic echo /odom --once
ros2 topic echo /imu/data --once

# Uji pindah mode & E-STOP lewat ROS 2 service atau /comm/cmd
ros2 service call /patrol/set_manual  std_srvs/srv/Trigger {}
ros2 service call /patrol/set_auto    std_srvs/srv/Trigger {}
ros2 service call /patrol/set_estop   std_srvs/srv/Trigger {}
ros2 service call /patrol/clear_estop std_srvs/srv/Trigger {}
```

### Troubleshooting

| Gejala | Penyebab Umum | Solusi |
| --- | --- | --- |
| Internet / NoMachine putus setelah set IP STM32 | Interface Ethernet mengambil default route | Jalankan ulang `sudo ./scripts/setup_stm32_net.sh <iface>` (memasang `ipv4.never-default yes` dan mengosongkan gateway) |
| Telemetri kosong (`/odom`, `/patrol/flags` tidak muncul) | IP host bukan `192.168.0.28`, kabel LAN putus, atau port UDP `5001` sedang dipakai proses lain | Cek `ip -4 addr`, `ping 192.168.0.50`, dan pastikan hanya ada satu instance `patrol_bridge_node` |
| Joystick tidak terbaca atau log `Akses ditolak` | Belum tercolok, user belum masuk grup `input` (native), atau kontainer tanpa cgroup rule | Cek `ls -l /dev/input/js*`; di native tambahkan `usermod -aG input $USER`; di Docker jalankan via `./scripts/run_docker.sh` (`--device-cgroup-rule='c 13:* rmw'`); cabut-pasang akan otomatis tersambung ulang |
| `patrol/set_auto` berhasil dipanggil tapi `/patrol/mode` tetap `0` | Firmware menolak `AUTO` jika IMU belum `OK`, robot miring (`TILT`), atau mode `diag` aktif | Pantau `/patrol/flags` (`bit0=IMU_OK`, `bit5=TILT`, `bit3=DIAG`) |
| `/integrator/state` berstatus `NO_DATA` atau `DEGRADED` | Normal saat GPS belum terpasang: `NO_DATA` bila belum ada sensor masuk; `DEGRADED` (`LOCAL_EKF`) bila IMU + encoder aktif dan menunggu fix GPS | Biarkan `LOCAL_EKF` aktif (EKF + TF `map->odom->base_link` sudah berjalan penuh), atau gunakan `use_integrator:=false` untuk mode manual paling ringan |

---

## 8. Object Detection (`patrol_vision` — YOLOv11s, Stereolabs ZED 2i/2 & USB UVC, ROS 2 C++17)

Modul deteksi objek adalah **package ROS 2 C++17 native (`src/patrol_vision`)** (lihat [src/patrol_vision/README.md](src/patrol_vision/README.md)) yang mendukung **Stereolabs ZED 2i / ZED 2** (komposisi *zero-copy* `rclcpp_components` dengan `zed-ros2-wrapper v5.2.2` + fusi kedalaman *median center-ROI* `< 0,1 ms` tanpa point cloud, maupun *fallback* UVC `stereo_left:=true`) serta **kamera USB UVC RGB standar** (`/dev/video*` via V4L2/MJPEG, `CAP_PROP_BUFFERSIZE=1`). Modul ini berstatus *on-demand* sehingga lokomosi inti (`patrol_bridge`) tetap terisolasi.

### A. Arsitektur C++17 & Dukungan Dual-Target (`x86_64` ↔ `aarch64`)

- **100% *Single Codebase* C++17 & Persegi Panjang `640×384`:** Preprocessing *letterbox* pre-alokasi dengan *pinned host memory* TensorRT, pembacaan dimensi input dinamis langsung dari metadata model (`640×384` untuk 16:9 ZED `640×360` — **hemat ~40% komputasi GPU** — sekaligus tetap kompatibel penuh dengan model persegi `640×640`), parser tensor dinamis `[1, 4+C, N]` (mendukung COCO 80 kelas maupun model custom 1 kelas `person`), *class-aware* NMS, *lazy debug rendering*, dan log diagnostik *fallback* eksplisit saat startup.
- **Capture V4L2/UVC Optimal:** Memilih backend V4L2 + format MJPEG + `BUFFERSIZE=1` secara otomatis dengan *graceful fallback* ke `CAP_ANY`/format bawaan bila kamera tidak mendukung MJPEG.
- **Deteksi Otomatis Arsitektur & Backend:** `CMakeLists.txt`, `scripts/run_docker.sh`, `scripts/run_zed_docker.sh`, dan `scripts/export_yolo11s.sh` otomatis mendeteksi `uname -m` (`x86_64` vs `aarch64`) untuk memilih runtime GPU (`--gpus all` vs `--runtime nvidia`), path TensorRT/CUDA, serta penerusan `/dev/video*` dan X11 GUI (`show_gui:=true`).

| Lingkungan | Format Model Utama | Backend Inferensi | Target *Latency* (`640×384` / `640×640`) |
| --- | --- | --- | --- |
| **Laptop (`x86_64`, Ubuntu 22.04/24.04 + GPU NVIDIA)** | `models/yolo11s_640x384_fp16.engine` atau `.onnx` | **TensorRT C++** (FP16) → **ONNX Runtime C++** (CUDA/CPU) → OpenCV DNN | ~2–6 ms / ~3–10 ms (dGPU) |
| **Jetson AGX Xavier (`aarch64`, Docker `ROS 2 Humble`)** | `models/yolo11s_640x384_fp16.engine` | **TensorRT 8.5.2 FP16** (pustaka *host* di-mount *read-only*) | **~5–8 ms** (`640×384`) / **8–13 ms** (`640×640`) @ **25–30 FPS** |

> **Catatan Model & Git:** Seluruh bobot model biner (`*.pt`, `*.onnx`, `*.engine`, `*.plan`, `*.trt`, `*.cache`) dan direktori dataset otomatis diabaikan `.gitignore` dan disimpan lokal di `models/`.

---

### B. Tahap 0 — Export Model `.onnx` di Laptop (`640×384`, `opset=13` / `12`)

Export `.pt -> .onnx` dijalankan sekali secara *offline* di Laptop menggunakan *virtualenv* (default `--res 640x384 --opset 13` agar bebas isu parser `Reshape(allowzero)` opset 17 di TensorRT 8.5.2 Jetson):

```bash
cd ~/patrol_ws

# 1. Buat & aktifkan virtualenv export (cukup sekali; sudah di-gitignore)
python3 -m venv .venv-yolo
source .venv-yolo/bin/activate
pip install --upgrade pip
pip install -r requirements-yolo.txt

# 2. Export statis persegi panjang 640x384 (16:9 ZED 2i/2), opset=13, nms=False, simplify=True
./scripts/export_yolo11s.sh onnx yolo11s.pt --res 640x384 --opset 13

# (Opsi opset=12 untuk parser lama, atau persegi 640x640:)
# ./scripts/export_yolo11s.sh onnx yolo11s.pt --res 640x384 --opset 12
# ./scripts/export_yolo11s.sh onnx yolo11s.pt models/yolo11s.onnx --res 640x640

deactivate
```

---

### C. Menjalankan di Laptop (`x86_64`, Ubuntu 22.04 / 24.04)

#### 1. Cek Perangkat Kamera `/dev/video*` (Webcam Internal vs USB Eksternal)

```bash
# Lihat daftar kamera dan node /dev/video* milik masing-masing perangkat
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id/

# Pastikan user memiliki akses grup 'video' (cukup sekali, lalu login ulang)
sudo usermod -aG video "$USER"
```

Umumnya webcam bawaan Laptop berada di `/dev/video0` (`camera_source:=0`), sedangkan kamera USB eksternal (misalnya Logitech BRIO) berada di `/dev/video2` (`camera_source:=/dev/video2`).

#### 2. Build Workspace di Laptop

- **Jalur Native (ROS 2 Jazzy / Humble + TensorRT atau ONNX Runtime C++):**
  *(Jika belum memasang TensorRT di Laptop, pasang ONNX Runtime C++ prebuilt ke `/opt/onnxruntime` agar YOLOv11s berjalan optimal.)*
  ```bash
  cd ~/patrol_ws
  source /opt/ros/jazzy/setup.bash          # ganti 'jazzy' -> 'humble' di Ubuntu 22.04
  colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
  source install/setup.bash
  ```
- **Jalur Docker (`patrol-ros2:humble`, otomatis memakai `--gpus all`, `/dev/video*`, dan X11 GUI):**
  ```bash
  cd ~/patrol_ws
  ./scripts/run_docker.sh build
  ./scripts/run_docker.sh colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
  ```

#### 3. Kompilasi TensorRT FP16 `.engine` Lokal (Opsional jika `trtexec` Tersedia di GPU Laptop)

```bash
cd ~/patrol_ws
./scripts/export_yolo11s.sh engine
./scripts/export_yolo11s.sh benchmark
```

#### 4. Perintah `ros2 launch` di Laptop (GUI & Headless)

Mode default langsung menggunakan kamera USB UVC (`use_direct_camera:=true`, `camera_source:=0`, `640×480 @ 30 FPS`):

```bash
# Mode GUI (webcam bawaan Laptop /dev/video0)
ros2 launch patrol_vision perception_standby.launch.py show_gui:=true

# Mode GUI dengan kamera USB eksternal & resolusi 720p
ros2 launch patrol_vision perception_standby.launch.py \
  camera_source:=/dev/video2 camera_width:=1280 camera_height:=720 show_gui:=true

# Mode Headless (tanpa jendela GUI, output JSON + topik /perception/debug_image lazy)
ros2 launch patrol_vision perception_standby.launch.py \
  camera_source:=0 max_fps:=30.0 show_gui:=false

# (Via Docker di Laptop — cukup awali perintah di atas dengan ./scripts/run_docker.sh)
./scripts/run_docker.sh ros2 launch patrol_vision perception_standby.launch.py show_gui:=true
```

Tekan **`q`** / **`ESC`** (pada mode GUI) atau **`Ctrl+C`** untuk berhenti dengan bersih.

---

### D. Menjalankan di Jetson AGX Xavier (`aarch64`, Docker `patrol-ros2:humble`)

**Prasyarat *Host* Jetson (L4T R35.4.1 / JetPack 5.1.2):**
- *Runtime* host terpasang: `cuda-cudart-11-4`, `libcublas-11-4`, `libcudnn8`, `libnvinfer8`, `libnvinfer-plugin8`, `libnvinfer-dev`, `libnvinfer-bin`, `libcudla-11-4`, dan `nvidia-docker2`.
- `scripts/run_docker.sh` otomatis mendeteksi `aarch64`, mengaktifkan `--runtime nvidia`, me-mount `/usr/local/cuda-11.4`, `/opt/trt-include`, `/opt/trt-lib`, `/dev/video*`, serta X11 socket saat `$DISPLAY` aktif.

#### 1. Aktivasi Mode Performa Maksimum

```bash
sudo nvpmodel -m 0 && sudo jetson_clocks
```

#### 2. Cek Kamera USB UVC (`/dev/video0`)

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext | grep -E "MJPG|Size|Interval" | head -n 20
```

#### 3. Build Workspace di Dalam Docker & Verifikasi TensorRT

```bash
cd ~/patrol_ws
./scripts/run_docker.sh build

# Verifikasi library TensorRT host di dalam container
./scripts/run_docker.sh bash -c \
  "ls /dev/nvhost-gpu /opt/trt-include/NvInfer.h /opt/trt-lib/libnvinfer.so.8 && \
   (ldd /opt/trt-lib/libnvinfer.so.8 | grep 'not found' || echo 'OK: TensorRT siap')"

# Kompilasi Release seluruh workspace
./scripts/run_docker.sh colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Pastikan log konfigurasi CMake mencetak:
`-- [patrol_vision] Arch=aarch64 | Backends: TRT=ON, ORT=OFF, OpenCV_DNN=ON`

#### 4. Kompilasi TensorRT 8.5.2 FP16 `.engine` Lokal & Benchmark

Jalankan di **host Jetson** (memakai `models/yolo11s_640x384.onnx` atau `models/yolo11s.onnx` yang ditransfer dari Laptop):

```bash
cd ~/patrol_ws
./scripts/export_yolo11s.sh engine
./scripts/export_yolo11s.sh benchmark
```

Target median **GPU Compute Time**: **5–8 ms** pada `640×384` (**8–13 ms** pada `640×640`), mampu mengawal stream kamera penuh di **25–30 FPS** (`max_fps:=30.0`).

#### 5. Perintah `ros2 launch` Standby UVC di Jetson (Headless & NoMachine GUI)

```bash
# Mode Headless (operasional lapangan / SSH, kamera UVC di /dev/video0)
./scripts/run_docker.sh ros2 launch patrol_vision perception_standby.launch.py \
  camera_source:=/dev/video0 max_fps:=30.0 show_gui:=false

# Mode NoMachine GUI (jalankan di terminal desktop NoMachine; DISPLAY & X11 diteruskan otomatis)
./scripts/run_docker.sh ros2 launch patrol_vision perception_standby.launch.py \
  camera_source:=/dev/video0 max_fps:=30.0 show_gui:=true
```

---

### E. Alur Sinkronisasi & Update GitHub (Laptop ↔ Jetson)

File `.engine` TensorRT terikat pada arsitektur GPU dan versi TensorRT masing-masing mesin sehingga **tidak pernah di-commit ke Git** dan selalu dibangun lokal dari `.onnx`.

1. **Di Laptop (`x86_64`) — Update kode & export `.onnx`:**
   ```bash
   cd ~/patrol_ws
   git pull origin main
   # (Setelah edit kode & lolos colcon build Release:)
   git push origin main

   # Export ONNX bila model berubah, lalu transfer ke Jetson (192.168.55.1 untuk USB-C)
   scp ~/patrol_ws/models/yolo11s_640x384.onnx <jetson_user>@192.168.55.1:~/patrol_ws/models/
   ```
2. **Di Jetson (`aarch64`) — Tarik update, rebuild, & kompilasi `.engine` lokal:**
   ```bash
   cd ~/patrol_ws
   git pull origin main
   ./scripts/run_docker.sh colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

   # Jalankan ulang hanya bila file models/*.onnx baru saja diperbarui
   sudo nvpmodel -m 0 && sudo jetson_clocks
   ./scripts/export_yolo11s.sh engine
   ```

---

### F. Daftar Topik ROS 2, Parameter, & Format Payload JSON 2D

#### Topik ROS 2 (`patrol_vision`)

| Arah | Topik | Tipe Pesan | QoS / Keterangan |
| --- | --- | --- | --- |
| Sub opsional | `/zed/zed_node/rgb/color/rect/image` *(atau `/camera/image_raw`)* | `sensor_msgs/msg/Image` | Aktif saat `use_direct_camera:=false`; `SensorDataQoS().keep_last(1)` (*zero-copy* di *component container*) |
| Sub opsional (ZED 2i/2) | `/zed/zed_node/depth/depth_registered`, `/zed/zed_node/rgb/color/rect/camera_info` | `Image` (`32FC1`/`16UC1`), `CameraInfo` | Aktif saat `depth_enabled:=true`; *zero-copy share* `cv_bridge::toCvShare`, drop frame lama |
| Pub | `/perception/detections_json` | `std_msgs/msg/String` | JSON deteksi (`counts` + `detections`; menyertakan `obstacle` & `depth_m`/`x_m`/`y_m`/`z_m` saat `depth_enabled:=true`) |
| Pub opsional (ZED 2i/2) | `/perception/obstacle_speed_scale` | `std_msgs/msg/Float32` | Skala kecepatan aman `0.0` (STOP) .. `1.0` (CLEAR) dari jarak minimum obstacle (`depth_enabled:=true`) |
| Pub | `/perception/debug_image` | `sensor_msgs/msg/Image` | ***Lazy rendering***: hanya dirender dan dipublikasikan bila ada subscriber aktif |

#### Parameter Penting (`perception_zed2.launch.py` / `perception_standby.launch.py`)

| Parameter | Default | Keterangan |
| --- | --- | --- |
| `model_path` | `""` *(otomatis)* | Otomatis memilih `models/yolo11s_640x384_fp16.engine` → `yolo11s_fp16.engine` → `.onnx` |
| `backend` | `auto` | Pilihan backend: `auto`, `tensorrt`, `onnxruntime`, atau `opencv` |
| `input_width` / `input_height` | `640` / `384` | Dimensi input kelipatan 32; otomatis mengikuti dimensi statis metadata `.engine`/`.onnx` |
| `imgsz` | `0` *(nonaktif)* | Override persegi *legacy*: bila `> 0`, mengatur `input_width = input_height = imgsz` |
| `conf_thresh` / `iou_thresh` | `0.45` / `0.45` | Ambang *confidence* dan IoU untuk NMS (*class-aware*) |
| `max_fps` | `30.0` | Pembatas *frame rate* inferensi (dilengkapi toleransi jitter 10% pada mode topik 30 Hz) |
| `camera_model` *(zed2)* | `zed2i` | Model kamera Stereolabs (`zed2i`, `zed2`, `zed`) |
| `use_direct_camera` | `true` *(standby)* / `false` *(zed2)* | `true`: capture langsung USB UVC via V4L2; `false`: subscribe topik ROS 2 / ZED |
| `camera_source` | `"0"` | Indeks kamera (`0`), `/dev/videoX`, URL RTSP, atau path video `.mp4` |
| `stereo_left` | `false` | `true`: potong separuh kiri (*zero-copy* ROI) untuk *fallback* UVC ZED 2i/2 tanpa ZED SDK |
| `depth_enabled` | `false` *(standby)* / `true` *(zed2)* | Ekstraksi jarak 3D *median center-ROI 30%* dari depth map ZED tanpa point cloud |
| `depth_mode` *(zed2)* | `NEURAL_LIGHT` | Mode kedalaman ZED SDK 5.2 (`NEURAL_LIGHT` seimbang di Xavier, `NONE` untuk RGB murni) |
| `obstacle_stop_dist_m` / `obstacle_slow_dist_m` | `1.2` / `3.0` | Ambang zona STOP (`speed_scale=0.0`) dan SLOW (ramp linear) |
| `show_gui` | `false` | Tampilkan jendela OpenCV lokal (otomatis nonaktif jika `$DISPLAY` kosong / SSH) |
| `target_classes` / `obstacle_classes` | `[0,2,3,5,7,15,16]` / `[0,2,3,5,7]` | Filter ID kelas target & kelas rintangan *(catatan: pada model custom 1 kelas `person`, `obstacle_speed_scale` hanya merespons manusia)* |

---

### G. Integrasi Kamera Stereolabs ZED 2i / ZED 2 (Docker Terisolasi di `patrol_ws` — Jetson & Laptop)

Seluruh setup ZED SDK **5.2**, `zed-ros2-wrapper v5.2.2`, cache TensorRT ZED (`.zed_resources/`), dan profil parameter (`config/zed2_patrol.yaml`) terisolasi penuh di dalam `patrol_ws`.

#### Optimasi Performa & Hemat eMMC 28 GB
- **Zero-Copy Intra-Process (`perception_zed2.launch.py`):** `stereolabs::ZedCamera` dan `patrol_vision::YoloDetectorNode` dimuat ke dalam satu `component_container_isolated` (`use_intra_process_comms: true`) sehingga frame dikirim lewat pointer RAM tanpa serialisasi DDS.
- **Profil ZED 2i/2 Hemat GPU (`config/zed2_patrol.yaml`):** Grab `HD720 @ 30 FPS` → *downscale* 2× ke **`640×360`** (cocok langsung dengan input persegi panjang `640×384` tanpa *resize* bilinear), aktifkan **`enable_24bit_output: true`** (BGR8 24-bit langsung dari ZED SDK ≥ 5.1 → hemat 25% bandwidth & *zero-copy* `cv_bridge::toCvShare`), gunakan `depth_mode: NEURAL_LIGHT`, serta matikan *point cloud*, *positional tracking*/TF ZED (bebas konflik TF dengan `patrol_integrator_node`), dan OD internal ZED.
- **Perlindungan Dependency & eMMC:** Menggunakan `cython3`, mengunci `numpy<2` agar ABI `cv_bridge` ROS 2 Humble aman, menginstal `ultralytics --no-deps` tanpa menimpa PyTorch CUDA bawaan Jetson, me-mount persisten `patrol_ws/.zed_resources:/usr/local/zed/resources`, membersihkan `/opt/zed_ws/{build,src}` di layer yang sama, serta menyediakan `.dockerignore` + `./scripts/run_zed_docker.sh clean`.

#### 1. Menjalankan ZED 2i / ZED 2 + YOLOv11s di Jetson AGX Xavier (`aarch64`, L4T R35.4.1 / JetPack 5.1.2)
```bash
cd ~/patrol_ws
./scripts/run_zed_docker.sh check     # Verifikasi USB 3.0 SuperSpeed (2b03:f880 ZED 2i / 2b03:f780 ZED 2) + ruang eMMC
./scripts/run_zed_docker.sh perf      # Aktifkan MAXN (nvpmodel -m 0 + jetson_clocks)
./scripts/run_zed_docker.sh build     # Build patrol-zed:humble-jetson (ZED SDK 5.2 L4T 35.4 + zed-ros2-wrapper v5.2.2)
./scripts/run_zed_docker.sh clean     # Bersihkan build cache Docker agar eMMC 28 GB tetap lega

# Build patrol_ws (Release) & compile TensorRT FP16 lokal (sekali setelah model .onnx berubah)
./scripts/run_zed_docker.sh colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
./scripts/export_yolo11s.sh engine

# Jalankan ZED 2i + YOLOv11s (zero-copy RGB + Depth NEURAL_LIGHT, 30 FPS, headless)
./scripts/run_zed_docker.sh ros2 launch patrol_vision perception_zed2.launch.py \
  camera_model:=zed2i max_fps:=30.0 show_gui:=false

# Mode RGB murni FPS lebih tinggi (tanpa depth) atau fallback UVC langsung tanpa ZED SDK:
# ./scripts/run_zed_docker.sh ros2 launch patrol_vision perception_zed2.launch.py depth_enabled:=false
# ./scripts/run_docker.sh ros2 launch patrol_vision perception_standby.launch.py \
#   camera_source:=/dev/video0 camera_width:=2560 camera_height:=720 stereo_left:=true
```
*(Default Jetson memakai ulang `ros:humble-ros-base` ~723 MB yang sudah ada di eMMC + ZED SDK 5.2 ~85 MB + host CUDA 11.4/TensorRT 8.5.2 sehingga total tambahan hanya **~1,2–1,5 GB**, aman untuk eMMC 28 GB. Jika ruang eMMC >16 GB dan butuh PyTorch Python, bisa override `PATROL_ZED_BASE_IMAGE=dustynv/ros:humble-desktop-pytorch-l4t-r35.4.1 ./scripts/run_zed_docker.sh build`.)*

#### 2. Menjalankan ZED 2i / ZED 2 + YOLOv11s di Laptop (`x86_64`, Ubuntu + GPU NVIDIA)
```bash
cd ~/patrol_ws
./scripts/run_zed_docker.sh check     # Pastikan ZED 2i/2 terdeteksi pada port USB 3.0 (5000M/10000M)
./scripts/run_zed_docker.sh build     # Build patrol-zed:humble-x86 (stereolabs/zed:5.2-devel-cuda12.8-ubuntu22.04 + Humble)
./scripts/run_zed_docker.sh colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# Jalankan ZED 2i + YOLOv11s dengan GUI lokal (X11 diteruskan otomatis)
./scripts/run_zed_docker.sh ros2 launch patrol_vision perception_zed2.launch.py \
  camera_model:=zed2i show_gui:=true

# (Fallback uji cepat di Laptop tanpa ZED SDK memakai lensa kiri ZED via V4L2:)
# ros2 launch patrol_vision perception_standby.launch.py \
#   camera_source:=/dev/video2 camera_width:=2560 camera_height:=720 stereo_left:=true show_gui:=true
```

#### Troubleshooting Singkat ZED 2i/2 & eMMC
| Gejala | Penyebab Umum | Solusi |
| --- | --- | --- |
| ZED 2i/2 tidak terdeteksi / FPS drop parah | Terhubung ke port/kabel USB 2.0 (`480M`), bukan USB 3.0 (`5000M`/`10000M`) | Jalankan `./scripts/run_zed_docker.sh check`; pastikan `2b03:f880` / `2b03:f780` tampil pada Bus USB 3.0 (`5000M`) |
| Startup ZED pertama kali lambat (3–5 menit) | ZED SDK sedang mengompilasi engine TensorRT `NEURAL_LIGHT` pertama kali | Normal satu kali saja; hasil disimpan permanen di `patrol_ws/.zed_resources/` |
| Ruang eMMC Jetson menipis saat rebuild | Cache layer Docker atau `.engine` lama menumpuk | Jalankan `./scripts/run_zed_docker.sh clean` dan cek `df -h /` |
| `cv_bridge` error `AttributeError: _ARRAY_API` | NumPy ter-upgrade ke `>= 2.0` oleh pip | Pastikan `numpy<2` terkunci (sudah di-pin di Dockerfile ZED & `requirements-yolo.txt`) |

#### Verifikasi Output Deteksi 2D

```bash
ros2 topic echo /perception/detections_json
```

Contoh payload JSON 2D murni:

```json
{"stamp":1733500123.456,"backend":"TensorRT 8.5.2 (GPU FP16)","infer_ms":6.12,"fps":30.0,"frame_width":640,"frame_height":360,"counts":{"person":1},"detections":[{"class_id":0,"label":"person","confidence":0.892,"x1":142,"y1":76,"x2":318,"y2":352,"x_center":230,"y_center":214,"width":176,"height":276}]}
```

Untuk memeriksa visualisasi *bounding box* jarak jauh dari Laptop tanpa mengaktifkan jendela GUI di Jetson:

```bash
ros2 run rqt_image_view rqt_image_view /perception/debug_image
```
