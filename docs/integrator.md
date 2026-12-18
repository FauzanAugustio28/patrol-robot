# Patrol Robot Integrator (`patrol_bridge` & `PatrolSTM`)

Dokumentasi teknis modul **Integrator** pada robot *security patrol* Politeknik Negeri Batam (sisi PC/Jetson ROS 2 C++17 dan sisi *low-level* firmware STM32F407VGT6).

---

## 1. Quick Start (Untuk Pemula)

Jalankan 4 perintah berikut di Laptop/Jetson untuk mem-build, menguji unit test protokol, menjalankan integrator, dan melihat state tunggal robot:

```bash
# 1. Build paket bridge & integrator
cd ~/patrol_ws
source /opt/ros/jazzy/setup.bash          # gunakan 'humble' pada Ubuntu 22.04 / Docker Jetson
colcon build --packages-select patrol_bridge

# 2. Jalankan unit test (codec CRC-16, kesamaan byte-layout STM32<->PC, EKF, FSM, Joystick)
colcon test --packages-select patrol_bridge && colcon test-result --verbose

# 3. Jalankan node hardware bridge + unified integrator
source install/setup.bash
ros2 launch patrol_bridge patrol.launch.py

# 4. (Terminal baru) Pantau state tunggal integrator & paket telemetri
source /opt/ros/jazzy/setup.bash && source ~/patrol_ws/install/setup.bash
ros2 topic echo /integrator/state --once
ros2 topic echo /low_level/status --once
```

---

## 2. Cara Kerja Integrator (Alur Data $\rightarrow$ Fusi $\rightarrow$ State Tunggal $\rightarrow$ FSM)

Modul `patrol_bridge::Integrator` ([telemetry_protocol.hpp](../src/patrol_bridge/include/patrol_bridge/telemetry_protocol.hpp)) dijalankan secara periodik oleh satu *timer callback* `onIntegrateTimer()` (default **20 Hz**) di [patrol_integrator_node.cpp](../src/patrol_bridge/src/patrol_integrator_node.cpp):

```mermaid
flowchart LR
    subgraph RAW["1. Sumber Data Mentah"]
        STM["STM32F407 Low-Level<br/>(Encoder PG45, BNO08x, Stall, Bumper, Batt)"]
        GPS["GPS Non-RTK<br/>(/gps/fix, /gps/hdop, /gps/satellites)"]
        IMU["IMU & Odometry<br/>(/imu/data, /odom)"]
        ZED["Kamera ZED 2i YOLOv11s<br/>(/perception/detections_json)"]
        CTRL["Joystick /dev/input/js*<br/>& ROS /cmd_vel"]
    end

    subgraph FUSE["2. Sub-Integrator & Validasi"]
        ARB["JoystickIntegrator<br/>(Safety Priority Mux)"]
        POSE["PatrolIntegrator<br/>(Dual 2D EKF Pose & ENU)"]
        PERC["PerceptionSubIntegrator<br/>(persons_now, cnt_person, CAM_FAULT)"]
    end

    subgraph STATE["3. Unified State & FSM"]
        U["Integrator::integrate()<br/>IntegratorState + TelemetryPayload (35 B)"]
        FSM["updateFsmState()<br/>(INIT/IDLE/MANUAL/AUTO/FAULT/ESTOP)"]
    end

    STM -->|"/low_level/status, /low_level/battery_v"| U
    GPS --> POSE
    IMU --> POSE
    ZED --> PERC
    CTRL --> ARB

    ARB --> U
    POSE --> U
    PERC --> U
    U --> FSM

    FSM --> OUT1["/integrator/state (JSON)<br/>/comm/telemetry_raw (40 B CRC-16)"]
    FSM --> OUT2["/odometry/filtered + TF<br/>/low_level/cmd_vel & /low_level/estop"]
```

1. **Ambil & Validasi Data Mentah**: Callback subscriber hanya menyimpan sampel terbaru beserta timestamp; data kedaluwarsa (melebihi *timeout*) atau tidak valid (`NaN`/Null Island) ditolak dan memicu bit *fault* (`IMU_FAULT`, `GPS_FAULT`, `CAM_FAULT`, `MOTOR_FAULT`).
2. **Fusi per Sub-Integrator**:
   - `JoystickIntegrator`: memilih sumber gerak berdasarkan prioritas keselamatan (`ESTOP > DISCONNECT_FAILSAFE > JOYSTICK > ROS_CMD_VEL`).
   - `PatrolIntegrator` (`Ekf2D`): menggabungkan encoder (`/odom`), gyro + heading magnetometer (`/imu/data`), dan GPS ENU menjadi pose & kecepatan terfusi.
   - `PerceptionSubIntegrator`: mengekstrak jumlah orang (`persons_now`) dari ZED 2i dengan *rising-edge cooldown* untuk `cnt_person`.
3. **Tulis ke Satu State Tunggal (`IntegratorState`)**: Mengonversi seluruh besaran ke satuan baku `TelemetryPayload` (35 byte) dan menaikkan `seq` (`0..255` *wrap-around*).
4. **Update Patrol FSM (`updateFsmState()`) & Flag `running`**: Memetakan kondisi E-STOP, baterai, kemiringan, *stall*, koneksi MCU, dan mode kendali ke `fsm_state` + `fsm_reason`, lalu menetapkan flag `running = true` hanya jika robot berada di mode operasional (`MANUAL`/`AUTO`) dengan data sensor valid.

---

## 3. Tabel Field `DATA INTEGRATOR` (PC `TelemetryPayload` 35 B / Frame 40 B)

Frame biner pada `/comm/telemetry_raw` berukuran **40 byte** (`SOF "PT" [2 B] + LEN=35 [1 B] + Payload [35 B] + CRC-16/CCITT-FALSE [2 B]`, *little-endian*):

| Offset Frame | Offset Payload | Nama Field | Tipe | Ukuran | Satuan / Skala | Sumber Data |
| :---: | :---: | :--- | :--- | :---: | :--- | :--- |
| `0..1` | — | `sof0`, `sof1` | `uint8_t[2]` | 2 B | `'P'` (`0x50`), `'T'` (`0x54`) | Konstanta framing |
| `2` | — | `length` | `uint8_t` | 1 B | `35` byte | Ukuran `TelemetryPayload` |
| `3` | `0` | `ver_id` | `uint8_t` | 1 B | `[7:4]` versi (`1`), `[3:0]` `robot_id` (`0..15`) | Parameter `protocol_version`, `robot_id` |
| `4` | `1` | `seq` | `uint8_t` | 1 B | Counter `0..255` (*wrap-around*) | `Integrator::integrate()` |
| `5` | `2` | `fsm_state` | `uint8_t` | 1 B | Enum `FsmState` (`0..5`) | `updateFsmState()` |
| `6` | `3` | `fsm_reason` | `uint8_t` | 1 B | Enum `FsmReason` (`0..12`) | `updateFsmState()` |
| `7..8` | `4..5` | `status_bits` | `uint16_t` | 2 B | Bitmask 16-bit (`bit 0..10` aktif) | Validator timeout & fault hardware |
| `9..10` | `6..7` | `cnt_bumper` | `uint16_t` | 2 B | Kejadian kumulatif | STM32 `cnt_bumper` / `IMPACT` + cooldown |
| `11..12` | `8..9` | `cnt_stall` | `uint16_t` | 2 B | Kejadian kumulatif | STM32 `cnt_stall` (`\|PWM\|` tinggi, `\|RPM\|` rendah) |
| `13..14` | `10..11` | `cnt_person` | `uint16_t` | 2 B | Kejadian kumulatif | ZED 2i `/perception/detections_json` (cooldown) |
| `15` | `12` | `persons_now` | `uint8_t` | 1 B | Orang (`0..255`) | ZED 2i frame terbaru |
| `16..19` | `13..16` | `dlat` | `int32_t` | 4 B | `1e-6` derajat (`(lat - ref_lat) * 1e6`) | GPS `/gps/fix` terhadap datum acuan |
| `20..23` | `17..20` | `dlon` | `int32_t` | 4 B | `1e-6` derajat (`(lon - ref_lon) * 1e6`) | GPS `/gps/fix` terhadap datum acuan |
| `24..25` | `21..22` | `hacc` | `uint16_t` | 2 B | `cm` (`0,01 m`; `0xFFFF` = unknown) | Kovariansi `/gps/fix` atau `/gps/hdop` |
| `26` | `23` | `sat_fix` | `uint8_t` | 1 B | `[7:5]` `fix_type` (`0..7`), `[4:0]` `sats` (`0..31`) | `/gps/fix` status & `/gps/satellites` |
| `27..28` | `24..25` | `vx` | `int16_t` | 2 B | `cm/s` | EKF `vx` $\rightarrow$ `/odom` $\rightarrow$ STM32 |
| `29..30` | `26..27` | `yaw_rate` | `int16_t` | 2 B | `deg/s` | IMU `gyro_z` $\rightarrow$ EKF `wz` $\rightarrow$ `/odom` |
| `31..32` | `28..29` | `heading` | `uint16_t` | 2 B | `0,01 deg` (`0..35999`, `0` = Utara CW) | Heading fusi (EKF $\rightarrow$ direct $\rightarrow$ IMU mag) |
| `33..34` | `30..31` | `pitch` | `int16_t` | 2 B | `0,01 deg` (`-18000..18000`) | IMU BNO08x `/imu/data` |
| `35..36` | `32..33` | `roll` | `int16_t` | 2 B | `0,01 deg` (`-18000..18000`) | IMU BNO08x `/imu/data` |
| `37` | `34` | `batt_0v2` | `uint8_t` | 1 B | `0,2 V/LSB` (`0,0..51,0 V`) | `/low_level/battery_v` atau ADC STM32 |
| `38..39` | — | `crc16` | `uint16_t` | 2 B | CRC-16/CCITT-FALSE (`0x1021`, init `0xFFFF`) | Byte `0..37` |

---

## 4. Tabel Bitmask 16-Bit `status_bits`

Bitmask ini **identik 1:1** antara firmware STM32 ([protocol.h](../firmware/PatrolSTM/Core/Inc/protocol.h)) dan PC ([protocol.hpp](../src/patrol_bridge/include/patrol_bridge/protocol.hpp)):

| Bit | Mask Hex | Konstanta | Kondisi Aktif (`1`) |
| :-: | :---: | :--- | :--- |
| `0` | `0x0001` | `STATUS_ESTOP` | Tombol E-STOP joystick, service `/patrol/set_estop`, `/comm/cmd ESTOP`, atau pin E-STOP STM32 aktif |
| `1` | `0x0002` | `STATUS_BUMPER` | Lonjakan impak akselerometer (`\|a_xy\| > IMPACT_MPS2`) atau pin GPIO bumper STM32 aktif |
| `2` | `0x0004` | `STATUS_STALL` | `\|PWM\| >= STALL_PWM_THRESH` namun `\|RPM\| <= STALL_RPM_THRESH` bertahan $\ge$ `0,5 s` |
| `3` | `0x0008` | `STATUS_BATT_LOW` | Tegangan baterai terukur $\le$ `batt_low_v` (default `21,6 V` untuk LiPo 6S) |
| `4` | `0x0010` | `STATUS_BATT_CRITICAL` | Tegangan baterai terukur $\le$ `batt_critical_v` (default `19,8 V`) |
| `5` | `0x0020` | `STATUS_IMU_FAULT` | Data IMU tidak valid / timeout (`> imu_timeout_sec`) |
| `6` | `0x0040` | `STATUS_GPS_FAULT` | Tidak ada fix GPS valid atau timeout (`> gps_timeout_sec`) |
| `7` | `0x0080` | `STATUS_CAM_FAULT` | Topik deteksi kamera ZED 2i belum diterima atau timeout (`> cam_timeout_sec`) |
| `8` | `0x0100` | `STATUS_MOTOR_FAULT` | Ketidakcocokan `ARR + 1 != PWM_MAX` pada `Motor::init()`, timeout komunikasi STM32, kemiringan berlebih (`TILT`), atau motor *stall* |
| `9` | `0x0200` | `STATUS_PERSON_ALARM` | Kamera mendeteksi `persons_now > 0` pada frame aktif |
| `10` | `0x0400` | `STATUS_GEOFENCE` | Jarak robot dari koordinat referensi melampaui `geofence_radius_m` (`> 0`) |
| `11..15` | `0xF800` | *Reserved* | Selalu `0` |

---

## 5. Tabel Patrol FSM (`fsm_state` & `fsm_reason`)

### Daftar `FsmState`
| Kode | State | Arti Operasional |
| :-: | :--- | :--- |
| `0` | `INIT` | Nilai awal sebelum evaluasi pertama |
| `1` | `IDLE` | Standby aman (belum terhubung ke STM32 saat boot atau masa tahan *joystick disconnect*) |
| `2` | `MANUAL` | STM32 aktif pada mode `MANUAL` (kendali joystick / operator) |
| `3` | `AUTO` | STM32 aktif pada mode `AUTO` (patroli otonom) |
| `4` | `FAULT` | Kondisi bahaya/gangguan kritis (`BATT_CRITICAL`, `TILT_SAFETY`, `MOTOR_STALL`, atau `MCU_TIMEOUT` setelah terhubung) |
| `5` | `ESTOP` | Penghentian darurat *latched* aktif (prioritas tertinggi) |

### Daftar `FsmReason` (Urutan Prioritas Evaluasi)
| Kode | Reason | Pemicu |
| :-: | :--- | :--- |
| `0` | `NONE` | Seluruh subsistem sehat, tidak ada alarm |
| `1` | `ESTOP_ACTIVE` | E-STOP aktif $\rightarrow$ memaksa `fsm_state = ESTOP` |
| `2` | `JOY_DISCONNECT` | Joystick terputus dalam jendela *failsafe hold* $\rightarrow$ `IDLE` |
| `3` | `BATT_CRITICAL` | Baterai kritis $\rightarrow$ `FAULT` |
| `4` | `TILT_SAFETY` | Kemiringan robot melebihi `TILT_LIMIT_DEG` (`35°`) $\rightarrow$ `FAULT` |
| `5` | `IMPACT_BUMPER` | Benturan/bumper terdeteksi saat jalan |
| `6` | `MOTOR_STALL` | Roda tertahan di bawah dorongan PWM $\rightarrow$ `FAULT` |
| `7` | `MCU_TIMEOUT` | Paket UDP STM32 terputus `> mcu_timeout_sec` (`IDLE` jika belum pernah konek, `FAULT` jika putus di tengah jalan) |
| `8` | `IMU_FAULT` | Peringatan degradasi sensor IMU saat `MANUAL`/`AUTO` |
| `9` | `GPS_FAULT` | Peringatan degradasi sinyal GPS saat `MANUAL`/`AUTO` |
| `10` | `CAM_FAULT` | Peringatan kamera ZED 2i belum aktif/timeout saat `MANUAL`/`AUTO` |
| `11` | `GEOFENCE_BREACH` | Peringatan keluar batas radius patroli saat `MANUAL`/`AUTO` |
| `12` | `PERSON_ALERT` | Informasi deteksi manusia (`persons_now > 0`) saat patroli |

---

## 6. Paket Low-Level STM32F407 $\leftrightarrow$ PC (`protocol.h` / `protocol.hpp`)

Firmware `PatrolSTM` menjalankan fungsi integrator *low-level* `integrateLowLevelPacket()` setiap `50 ms` (**20 Hz**) di [app.cpp](../firmware/PatrolSTM/Core/Src/app.cpp):

* **`CmdPacket` (PC $\rightarrow$ STM32, UDP port `5000`, 11 byte packed)**:
  `magic0(0xAA), magic1(0x55), seq(1B), v(int16), w(int16), diag(1B), btn(1B: MANUAL|AUTO|ESTOP), crc16(2B)`.
* **`TelemPacket` (STM32 $\rightarrow$ PC, UDP port `5001`, 66 byte packed)**:
  `magic0(0xBB), magic1(0x66), seq(1B), flags(1B), tick_ms(4B), status_bits(2B), cnt_bumper(2B), cnt_stall(2B), pwmL(2B), pwmR(2B), enc[4](16B), rpm10[4](8B), vx_cms(2B), yaw_rate_dps(2B), acs_cA[2](4B), heading_cdeg(2B), gz_dps10(2B), ax_cmps2(2B), ay_cmps2(2B), roll_cdeg(2B), pitch_cdeg(2B), batt_0v2(1B), mode(1B), crc16(2B)`.

---

## 7. Architecture / Design Notes (Untuk Profesional)

* **Single Source of Truth & Compile-Time Verification**: Struktur `CmdPacket`, `TelemPacket`, bitmask `STATUS_*`, dan polinomial `CRC-16/CCITT-FALSE` dijaga identik antara `protocol.h` (C/C++ STM32) dan `protocol.hpp` (C++17 ROS 2) serta diverifikasi otomatis lewat `static_assert(sizeof(...))` dan `static_assert(offsetof(...))` pada unit test `FirmwareAndPcProtocolByteLayoutsAreIdentical`.
* **Zero-Allocation Hot Loop**: Siklus `Integrator::integrate()`, parser JSON `/low_level/status` & `/perception/detections_json`, serta encoder/decoder frame biner tidak melakukan alokasi heap (`new`/`malloc`) di jalur periodik.
* **Dual 2D EKF Bebas *Double-Counting* (`REP-105`)**: `ekf_odom` memfusi kecepatan linear encoder + `gyro_z` IMU untuk menjaga kontinuitas lokal `odom -> base_link`, sedangkan `ekf_map` memfusi yaw absolut magnetometer (terkoreksi bias GPS *Course-Over-Ground*) dan posisi GPS ENU (dilengkapi *Mahalanobis gate* dan *Zero-Velocity Update / ZUPT* saat berhenti).
* **Isolasi Watchdog Keselamatan**: `patrol_bridge_node` tetap dipisah dari `patrol_integrator_node` agar kegagalan/restart pada layer tinggi tetap ditahan oleh *hardware safety watchdog* 50 Hz menuju STM32 + `IWDG` internal MCU.
