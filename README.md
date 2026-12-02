# Patrol Robot (`patrol_ws`)

`patrol_ws` adalah workspace ROS 2 (C++17) dan firmware STM32F407VGTX (`PatrolSTM`) untuk mengendalikan robot patroli *differential-drive* 4 roda melalui komunikasi UDP/Ethernet (W5500), sekaligus menyediakan node integrator untuk memfusikan telemetri IMU/heading dengan data GPS dan keluaran EKF eksternal.

---

## Arsitektur Sistem

```text
[/dev/input/js0 (Kontroler)]
        │ axis X/Y + tombol R1/R2
        ▼
  patrol_teleop_node ──(/cmd_vel, srv: patrol/set_manual, patrol/set_auto)──▶ patrol_bridge_node
                                                                                   │        ▲
                                              UDP CmdPacket (10 B, port 5000)      │        │ UDP TelemPacket (54 B, port 5001)
                                              ke stm_ip:cmd_port                   ▼        │ ke PC_IP:telem_port
                                                                           [STM32F407 + W5500]
                                                                            ├─ Motor BTS7960 + PID RPM 4 roda
                                                                            ├─ Encoder x4 (TIM1/TIM8 + EXTI)
                                                                            ├─ IMU BNO08x (I2C2)
                                                                            └─ Sensor Arus ACS758 (ADC1)

  patrol_bridge_node (/imu/data) ─┐
  GPS (/gps/fix, /gps/hdop)      ─┼──▶ patrol_integrator_node ──▶ /integrator/state (JSON)
  EKF (/odometry/filtered)       ─┤                                /integrator/heading_deg
  Heading opsional (/robot/heading)┘
```

### Alur Data & Topik ROS 2
- **`patrol_teleop_node`** (package `patrol_teleop`):
  - Membaca joystick Linux (`/dev/input/js0` secara default), menerapkan deadzone (`0.12`), lalu menerbitkan `cmd_vel` (`geometry_msgs/msg/Twist`).
  - Memanggil service `patrol/set_manual` (tombol `btn_manual`, default `5`) dan `patrol/set_auto` (tombol `btn_auto`, default `7`) bertipe `std_srvs/srv/Trigger`.
- **`patrol_bridge_node`** (package `patrol_bridge`):
  - **Subscribe:** `cmd_vel` (`geometry_msgs/msg/Twist`), `patrol/diag` (`std_msgs/msg/UInt8`, nilai `1..8` untuk uji satu kanal PWM).
  - **Service Server:** `patrol/set_manual`, `patrol/set_auto` (`std_srvs/srv/Trigger`).
  - **Publish:** `imu/data` (`sensor_msgs/msg/Imu`), `odom` (`nav_msgs/msg/Odometry`), `wheel_rpm` (`std_msgs/msg/Float32MultiArray`, urutan `[FL, RL, FR, RR]`), `patrol/current` (`std_msgs/msg/Float32MultiArray`), `patrol/flags` (`std_msgs/msg/UInt8`), `patrol/mode` (`std_msgs/msg/UInt8`), dan TF `odom -> base_link`.
- **`patrol_integrator_node`** (package `patrol_bridge`):
  - **Subscribe:** `/gps/fix` (`sensor_msgs/msg/NavSatFix`), `/gps/hdop` (`std_msgs/msg/Float32`), `/imu/data` (`sensor_msgs/msg/Imu`), `/robot/heading` (`std_msgs/msg/Float64`, opsional), dan `/odometry/filtered` (`nav_msgs/msg/Odometry`, keluaran EKF eksternal).
  - **Publish:** `/integrator/state` (`std_msgs/msg/String`, JSON status kesehatan `OK`/`DEGRADED`/`NO_DATA`, GPS, IMU, EKF, dan heading terfusi) serta `/integrator/heading_deg` (`std_msgs/msg/Float64`, derajat `[0, 360)`).

### Protokol UDP (`protocol.h`, `udp.h`, `net.cpp`)
Semua paket memakai struct packed *little-endian* dengan checksum `chk` berupa XOR seluruh byte sebelumnya:
- **`CmdPacket` (10 byte, PC $\rightarrow$ STM32, default port `5000`):** `magic0` (`0xAA`), `magic1` (`0x55`), `seq`, `v` (`-1000..1000`), `w` (`-1000..1000`), `diag` (`0` atau `1..8`), `btn` (`BTN_MANUAL=0x01`, `BTN_AUTO=0x02`), `chk`.
- **`TelemPacket` (54 byte, STM32 $\rightarrow$ PC, default port `5001`):** `magic0` (`0xBB`), `magic1` (`0x66`), `seq`, `flags` (`IMU_OK=0x01`, `CMD_ACTIVE=0x02`, `LINK_UP=0x04`, `DIAG=0x08`, `ACS_OK=0x10`, `TILT=0x20`, `IMPACT=0x40`, `HOLD=0x80`), `tick_ms`, `pwmL`, `pwmR`, `enc[4]`, `rpm10[4]`, `acs_cA[2]`, `heading_cdeg`, `gz_dps10`, `ax_cmps2`, `ay_cmps2`, `roll_cdeg`, `pitch_cdeg`, `mode` (`MODE_MANUAL=0`, `MODE_AUTO=1`), `chk`.
- **Konfigurasi jaringan default di kode:** IP STM32 `192.168.0.50` (`NET_IP` di `config.h`, `stm_ip` di `patrol_bridge_node`), IP PC tujuan telemetri `192.168.0.28` (`PC_IP` di `config.h`), port perintah `5000`, port telemetri `5001`. Sesuaikan `NET_IP`/`PC_IP`/`stm_ip` dengan topologi jaringan hardware Anda.

---

## Kebutuhan Sistem

- **OS & Middleware:** Ubuntu 24.04 LTS + ROS 2 Jazzy (`colcon`, `ament_cmake`, `rosdep`).
- **Dependensi ROS 2 (sesuai `package.xml` & `CMakeLists.txt`):**
  - `rclcpp`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `std_msgs`, `std_srvs`, `tf2_ros`.
  - Test/lint: `ament_lint_auto`, `ament_lint_common`.
- **Firmware:** STM32CubeIDE (untuk mem-build dan mem-flash proyek `firmware/PatrolSTM` ke board STM32F407VGTX melalui ST-LINK).

---

## Cara Menjalankan

1. **Clone repositori dan pasang dependensi ROS 2:**
   ```bash
   git clone https://github.com/FauzanAugustio28/patrol-robot.git patrol_ws
   cd patrol_ws
   source /opt/ros/jazzy/setup.bash
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   ```

2. **Build workspace dan source environment:**
   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ```

3. **Sesuaikan konfigurasi hardware & flash firmware STM32:**
   - Buka `firmware/PatrolSTM/Core/Inc/config.h` lalu sesuaikan `NET_IP`, `NET_SUBNET`, `NET_GATEWAY`, dan `PC_IP` (default kode: `192.168.0.50` untuk STM32 dan `192.168.0.28` untuk PC), serta parameter fisik/sensor bila berbeda.
   - Buka folder `firmware/PatrolSTM` di **STM32CubeIDE**, build proyek, lalu flash ke board STM32F407 melalui ST-LINK.

4. **Atur IP antarmuka Ethernet PC agar satu subnet dengan STM32:**
   Ganti `<INTERFACE_LAN>` dan `<IP_PC>/<PREFIX>` sesuai konfigurasi `PC_IP` di `config.h` (misalnya `192.168.0.28/24`).
   ```bash
   sudo ip addr add <IP_PC>/<PREFIX> dev <INTERFACE_LAN>
   ```

5. **Jalankan node ROS 2 (buka terminal terpisah untuk tiap node, pastikan sudah `source install/setup.bash`):**
   ```bash
   # Terminal 1 - Bridge UDP <-> STM32 (ganti <IP_STM32> jika berbeda dari 192.168.0.50)
   ros2 run patrol_bridge patrol_bridge_node --ros-args -p stm_ip:=<IP_STM32>
   ```
   ```bash
   # Terminal 2 - Teleop kontroler manual (ganti <DEV_JOYSTICK> jika bukan /dev/input/js0)
   ros2 run patrol_teleop patrol_teleop_node --ros-args -p manual_dev:=<DEV_JOYSTICK>
   ```
   ```bash
   # Terminal 3 (opsional) - Integrator GPS + IMU/Heading + EKF
   ros2 run patrol_bridge patrol_integrator_node
   ```
   *(Jika ukuran roda/lebar lintasan berbeda dari default `0.05` m dan `0.30` m, berikan parameter `-p wheel_radius:=<R> -p track_width:=<W>` yang sama pada `patrol_bridge_node` dan `patrol_teleop_node`.)*

---

## Struktur Folder

```text
patrol_ws/
├── .gitignore
├── README.md
├── src/
│   ├── patrol_teleop/
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── include/patrol_teleop/
│   │   └── src/
│   │       ├── input.h
│   │       ├── input.cpp
│   │       └── patrol_teleop_node.cpp
│   └── patrol_bridge/
│       ├── CMakeLists.txt
│       ├── package.xml
│       ├── include/patrol_bridge/
│       │   ├── integrator.hpp
│       │   ├── protocol.h
│       │   └── udp.h
│       └── src/
│           ├── patrol_bridge_node.cpp
│           └── patrol_integrator_node.cpp
└── firmware/
    └── PatrolSTM/
        ├── Patrol.ioc
        ├── STM32F407VGTX_FLASH.ld
        ├── Core/
        │   ├── Inc/          # acs.h, app.h, bno08x.h, config.h, diffdrive.h, encoder.h, motor.h, net.h, protocol.h, pwm_arduino.h, main.h
        │   ├── Src/          # acs.cpp, app.cpp, bno08x.cpp, diffdrive.cpp, encoder.cpp, motor.cpp, net.cpp, main.c
        │   └── Startup/
        ├── Drivers/
        └── Middlewares/
```

---

## Troubleshooting

- **Tidak ada data telemetri dari STM32 (`patrol/flags`, `odom`, `imu/data` kosong):** Pastikan kabel LAN terhubung, antarmuka PC berada satu subnet dengan `NET_IP` (`192.168.0.50`), `PC_IP` di `config.h` sesuai IP PC Anda, dan port UDP `5000`/`5001` tidak diblokir firewall atau proses lain (`Gagal membuka UDP port 5001`).
- **Kontroler manual tidak merespons:** Periksa perangkat di `/dev/input/js*` dan hak akses membacanya (`ls -l /dev/input/js*`), lalu verifikasi indeks sumbu/tombol menggunakan `jstest` dan samakan parameter `manual_x`, `manual_y`, `btn_manual`, `btn_auto`.
- **Mode `AUTO` gagal aktif saat `patrol/set_auto` dipanggil:** Firmware hanya mengizinkan `MODE_AUTO` saat `IMU_OK` aktif (`TELEM_FLAG_IMU_OK`), robot tidak miring (`TELEM_FLAG_TILT` mati), dan tidak sedang mode tes `patrol/diag`.
- **Status `patrol_integrator` bertahan di `NO_DATA` atau `DEGRADED`:** Periksa dengan `ros2 topic echo /integrator/state`; `OK` memerlukan `/gps/fix` valid dengan `hdop <= max_hdop` (`5.0`), `/imu/data` (atau `/robot/heading`), dan `/odometry/filtered` aktif sekaligus dalam batas timeout masing-masing.
