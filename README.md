# Patrol Robot (`patrol_ws`)

Workspace ROS 2 (C++17) dan firmware bare-metal/HAL STM32F407 (`PatrolSTM`) untuk robot patroli differential-drive 4 roda dengan komunikasi UDP melalui modul Ethernet W5500.

> **Catatan arsitektur:** Sistem ini telah bermigrasi penuh ke arsitektur ROS 2 (`patrol_teleop` + `patrol_bridge`) dan `firmware/PatrolSTM` dengan kontrol **mode `manual`** berbasis kontroler hardware Linux (`/dev/input/js*`). Seluruh fitur kontrol keyboard/WASD serta penamaan lama (`Patrol/` + `Patrol_PC/` + `Joystick`) telah dihapus.

---

## 1. Gambaran Sistem & Alur Kerja

```text
[/dev/input/js0 (Kontroler Manual)]
        │  axis X/Y + tombol R1 (MANUAL) / R2 (AUTO)
        ▼
  patrol_teleop  ──( /cmd_vel, service set_auto / set_manual )──▶  patrol_bridge
                                                                       │       ▲
                                         UDP CmdPacket (10 B, 50 Hz)   │       │  UDP TelemPacket (54 B, 20 Hz)
                                         ke 192.168.0.50:5000          ▼       │  ke port lokal 5001
                                                                   [STM32F407 + W5500]
                                                                    ├─ PID RPM 4 roda (50 Hz)
                                                                    ├─ Motor BTS7960 (TIM2/3/4/12)
                                                                    ├─ Encoder x4 (TIM1/TIM8 + EXTI)
                                                                    ├─ IMU BNO08x (I2C2, 50 Hz)
                                                                    └─ Sensor Arus ACS758 (ADC1)
```

### Komponen Utama
- **`patrol_teleop`** ([patrol_teleop_node.cpp](src/patrol_teleop/src/patrol_teleop_node.cpp), [input.cpp](src/patrol_teleop/src/input.cpp)):
  - Membaca perangkat kontroler manual `/dev/input/jsN` secara non-blocking pada **50 Hz** (`20 ms`), menerapkan deadzone (`0.12`), lalu menerbitkan `geometry_msgs/msg/Twist` pada topik `cmd_vel`.
  - Mendeteksi sisi naik tombol `btn_manual` (R1) dan `btn_auto` (R2) untuk memanggil service `patrol/set_manual` dan `patrol/set_auto`.
  - Saat kontroler dilepas ke posisi netral, node mengirim `Twist` nol selama `200 ms` agar robot langsung berhenti tanpa menunggu `cmd_vel_timeout`.
- **`patrol_bridge`** ([patrol_bridge_node.cpp](src/patrol_bridge/src/patrol_bridge_node.cpp), [udp.h](src/patrol_bridge/include/patrol_bridge/udp.h)):
  - Mengonversi `cmd_vel` menjadi `CmdPacket` (`10 byte`, magic `0xAA 0x55`, checksum XOR) dan mengirimkannya via UDP non-blocking ke STM32 pada **50 Hz** (`20 ms`).
  - Mem-polling `TelemPacket` (`54 byte`, magic `0xBB 0x66`, checksum XOR) pada **200 Hz** (`5 ms`), menghitung odometri dari encoder serta `tick_ms` STM32 (tahan packet burst dan reset STM32), mengonversi heading kompas ke konvensi ROS REP-103 (`yaw = 90° - heading`), lalu mempublikasikan topik sensor, status, dan TF `odom -> base_link`.
- **Firmware `PatrolSTM`** (`STM32F407VGT6`, `168 MHz`):
  - **Aktuator (`diffdrive`, `motor`, `pwm_arduino`):** 4 driver BTS7960 (`PWM_MAX = 4080`, `~20.59 kHz`) dikendalikan loop PID RPM tertutup setiap `20 ms` (`RPM_TARGET = 100.0`, `PID_OUT_MAX = 2400`, anti-windup).
  - **Encoder (`encoder`):** Pembacaan kuadratur x4 (`537.6` count/rev = `7 PPR × 4 × 19.2`), gabungan hardware timer (`TIM1` FL, `TIM8` FR) dan interrupt `EXTI` (`PE13/PE14` RL, `PC8/PC9` RR).
  - **Sensor (`bno08x`, `acs`):** BNO08x pada `I2C2` (`0x4A`/`0x4B`, `50 Hz`) dengan fusi gyro + magnetometer, heading hold, pemulihan bus I2C 9-clock, serta re-inisialisasi non-blocking; dua sensor arus ACS758LCB-050B pada `ADC1` (`PC2`/`PC3`, kalibrasi nol saat boot).
  - **Komunikasi (`net`):** Driver W5500 SPI1 dengan TX/RX non-blocking dan validasi panjang datagram utuh (`SO_REMAINSIZE`).

### Mekanisme Failsafe
1. **Kontroler manual terputus (`ENODEV`):** `patrol_teleop` langsung menghentikan keluaran kecepatan (`Twist` nol `200 ms`) dan memanggil service `patrol/set_manual` sekali.
2. **Node ROS 2 dihentikan (`Ctrl+C` / `SIGINT` / `SIGTERM`):** `patrol_teleop` mengirim `Twist` nol sebelum shutdown; `patrol_bridge` mengirim `CmdPacket` nol (`v=0, w=0, diag=0, btn=0`) sebelum menutup socket UDP.
3. **Timeout `cmd_vel`:** Jika `patrol_bridge` tidak menerima `cmd_vel` selama `cmd_vel_timeout` (`0.5 s`), paket perintah otomatis mengirim `v = 0, w = 0`.
4. **Failsafe di STM32:**
   - Kehilangan link Ethernet fisik terkonfirmasi (`100 ms` debounce) atau chip W5500 tidak merespons → motor langsung berhenti dan kembali ke `MODE_MANUAL`.
   - Tanpa `CmdPacket` valid > `CMD_TIMEOUT_MS` (`500 ms`) → motor berhenti dan kembali ke `MODE_MANUAL`.
   - Pengaman IMU: kemiringan `> 35°` (clear `< 25°`) menahan motor; benturan `> 8.0 m/s²` saat `AUTO` menghentikan robot ke `MANUAL`.
   - Watchdog hardware `IWDG` (~`1.0–1.5 s`) mereset MCU jika loop utama hang.

---

## 2. Konfigurasi Jaringan, Protokol, Topik & Parameter

### Jaringan & UDP ([config.h](firmware/PatrolSTM/Core/Inc/config.h), [protocol.h](src/patrol_bridge/include/patrol_bridge/protocol.h))
| Parameter | Nilai Default | Keterangan |
|---|---|---|
| IP STM32 (`NET_IP`) | `192.168.0.50` | Subnet `255.255.255.0`, Gateway `192.168.0.1` |
| IP PC (`PC_IP`) | `192.168.0.28` | Tujuan paket `TelemPacket` dari STM32 |
| MAC W5500 (`NET_MAC`) | `02:08:DC:00:00:01` | Antarmuka SPI1 (`PB3/PB4/PB5`, CS `PA15`, RST `PB7`) |
| Port Perintah (`CMD_PORT`) | `5000` | `PC -> STM32` (`CmdPacket`, 10 byte, 50 Hz) |
| Port Telemetri (`TELEM_PORT`) | `5001` | `STM32 -> PC` (`TelemPacket`, 54 byte, 20 Hz) |

### Topik, Service, TF & Parameter ROS 2

#### Node `patrol_teleop`
- **Publish:** `cmd_vel` (`geometry_msgs/msg/Twist`, QoS 10)
- **Service Client:** `patrol/set_auto`, `patrol/set_manual` (`std_srvs/srv/Trigger`)
- **Parameter:**
  - `wheel_radius` (`0.05`), `track_width` (`0.30`), `rpm_target` (`100.0`) — **harus sama** dengan parameter `patrol_bridge`
  - `manual_dev` (`"/dev/input/js0"`), `manual_x` (`0`), `manual_y` (`1`), `btn_manual` (`5`), `btn_auto` (`7`)

#### Node `patrol_bridge`
- **Subscribe:** `cmd_vel` (`geometry_msgs/msg/Twist`, QoS 10), `patrol/diag` (`std_msgs/msg/UInt8`, QoS 10 — `1..8` untuk uji 1 kanal PWM `DIAG_PWM`)
- **Publish:**
  - `imu/data` (`sensor_msgs/msg/Imu`, QoS 20, frame `imu_link`, aktif saat bit `TELEM_FLAG_IMU_OK` = `0x01`)
  - `odom` (`nav_msgs/msg/Odometry`, QoS 20, frame `odom` → `base_link`)
  - `wheel_rpm` (`std_msgs/msg/Float32MultiArray`, QoS 20, urutan `[FL, RL, FR, RR]`)
  - `patrol/current` (`std_msgs/msg/Float32MultiArray`, QoS 20, 2 kanal Ampere saat `TELEM_FLAG_ACS_OK` = `0x10`)
  - `patrol/flags` (`std_msgs/msg/UInt8`, QoS 20, bitmask status firmware)
  - `patrol/mode` (`std_msgs/msg/UInt8`, QoS 20, `0 = MANUAL`, `1 = AUTO`)
- **TF Broadcaster:** `/tf` (`odom` → `base_link`)
- **Service Server:** `patrol/set_auto`, `patrol/set_manual` (`std_srvs/srv/Trigger`)
- **Parameter:** `stm_ip` (`"192.168.0.50"`), `cmd_port` (`5000`), `telem_port` (`5001`), `wheel_radius` (`0.05`), `track_width` (`0.30`), `counts_per_rev` (`537.6`), `rpm_target` (`100.0`), `cmd_vel_timeout` (`0.5`), `use_imu_yaw` (`true`)

---

## 3. Struktur Repository

```text
patrol_ws/
├── .gitignore
├── README.md
├── src/
│   ├── patrol_teleop/                  # Node ROS 2 input kontroler manual (/dev/input/jsN)
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   └── src/
│   │       ├── input.h
│   │       ├── input.cpp
│   │       └── patrol_teleop_node.cpp
│   └── patrol_bridge/                  # Node ROS 2 bridge UDP <-> STM32
│       ├── CMakeLists.txt
│       ├── package.xml
│       ├── include/patrol_bridge/
│       │   ├── protocol.h              # Wire protocol (identik dengan firmware)
│       │   └── udp.h                   # Socket UDP non-blocking POSIX
│       └── src/
│           └── patrol_bridge_node.cpp
└── firmware/
    └── PatrolSTM/                      # Proyek STM32CubeIDE (STM32F407VGTx)
        ├── Patrol.ioc
        ├── STM32F407VGTX_FLASH.ld
        ├── Core/
        │   ├── Inc/                    # app.h, config.h, protocol.h, driver headers
        │   ├── Src/                    # main.c (CubeMX), app.cpp, net.cpp, bno08x.cpp, dll.
        │   └── Startup/
        ├── Drivers/                    # CMSIS & STM32F4xx HAL Driver
        └── Middlewares/                # WIZnet ioLibrary_Driver (W5500)
```

---

## 4. Prasyarat & Cara Build

### ROS 2 (`patrol_teleop` & `patrol_bridge`)
- Ubuntu 24.04 + **ROS 2 Jazzy** (`rclcpp`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `std_msgs`, `std_srvs`, `tf2_ros`, `colcon`).
- Build workspace:
  ```bash
  source /opt/ros/jazzy/setup.bash
  cd ~/patrol_ws
  colcon build --cmake-args -DCMAKE_CXX_FLAGS="-Wall -Wextra -Wpedantic"
  source install/setup.bash
  ```

### Firmware STM32 (`firmware/PatrolSTM`)
- Buka **STM32CubeIDE** (`File > Open Projects from File System...` atau `Import > Existing Projects into Workspace`) dan pilih folder `firmware/PatrolSTM`.
- Build project (`Ctrl+B`) untuk menghasilkan biner di `Debug/`, lalu flash ke board STM32F407 melalui **ST-LINK**.
- Catatan CubeMX: seluruh logika aplikasi berada di file `Core/Src/*.cpp` & `Core/Inc/*.h`, sedangkan pemanggilan di [main.c](firmware/PatrolSTM/Core/Src/main.c) berada di dalam blok `/* USER CODE BEGIN ... */`.

---

## 5. Cara Menjalankan

1. **Konfigurasi IP Ethernet PC:** atur interface LAN PC ke IP statis `192.168.0.28/24` (sesuai `PC_IP` pada [config.h](firmware/PatrolSTM/Core/Inc/config.h)) dan sambungkan kabel LAN ke modul W5500.
2. **Jalankan `patrol_bridge` (Terminal 1):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/patrol_ws/install/setup.bash
   ros2 run patrol_bridge patrol_bridge_node
   ```
3. **Jalankan `patrol_teleop` (Terminal 2):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/patrol_ws/install/setup.bash
   ros2 run patrol_teleop patrol_teleop_node
   ```
   *(Opsional ganti device/axis kontroler: `--ros-args -p manual_dev:=/dev/input/js0 -p manual_x:=0 -p manual_y:=1`)*
4. **Pantau data & uji mode (Terminal 3, opsional):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/patrol_ws/install/setup.bash
   ros2 topic echo /wheel_rpm
   ros2 topic echo /odom
   ros2 topic echo /imu/data
   ros2 topic echo /patrol/flags
   ros2 topic echo /patrol/mode
   ros2 service call /patrol/set_auto std_srvs/srv/Trigger {}
   ros2 service call /patrol/set_manual std_srvs/srv/Trigger {}
   ```
5. **Menghentikan program dengan aman:** tekan **`Ctrl+C`** pada terminal `patrol_teleop` lalu `patrol_bridge`. Kedua node otomatis mengirim perintah kecepatan nol ke STM32 sebelum menutup proses.
