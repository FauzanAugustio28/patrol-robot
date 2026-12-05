# Patrol Robot (`patrol_ws`)

Workspace ROS 2 (C++17) dan firmware STM32F407VGTX (`PatrolSTM`) untuk robot patroli *differential-drive* 4 roda berbasis komunikasi UDP/Ethernet (W5500). Dirancang ringan dan lintas distro (**ROS 2 Humble** via Docker di Jetson AGX Xavier maupun **ROS 2 Humble/Jazzy** native/Docker di laptop).

---

## 1. Ringkasan & Spesifikasi Sistem

### Perangkat Keras & Jaringan

| Komponen | Spesifikasi / Nilai Default |
| --- | --- |
| Compute Runtime | NVIDIA Jetson AGX Xavier (L4T 35.4.1 / Ubuntu 20.04 `arm64`, Docker `ros:humble-ros-base`) |
| Compute Dev (Laptop) | Linux Ubuntu 22.04 (ROS 2 Humble) atau 24.04 (ROS 2 Jazzy) native / Docker |
| Kontroler Low-Level | STM32F407VGTX + Ethernet W5500 (SPI1), BTS7960 + 4x Encoder, IMU BNO08x (I2C2), ACS758 (ADC1) |
| Kontrol Manual | Joystick Linux (`/dev/input/js0`, mendukung *hotplug* otomatis) |
| Daya (Robot) | Baterai LiPo 6S via buck converter 19V |
| IP Host (Jetson / Laptop) | `192.168.0.28/24` (`PC_IP` di `config.h`, `ipv4.never-default yes`) |
| IP STM32 (W5500) | `192.168.0.50/24` (`NET_IP` di `config.h`, parameter `stm_ip`) |
| Port & Paket UDP | Perintah `PC -> STM32`: UDP `5000` (`CmdPacket`, 10 byte); Telemetri `STM32 -> PC`: UDP `5001` (`TelemPacket`, 54 byte); little-endian + checksum XOR |

### Topik, Service, dan Argumen Launch

| Interface | Nama | Tipe | Keterangan |
| --- | --- | --- | --- |
| Sub (`bridge`) | `/cmd_vel` | `geometry_msgs/msg/Twist` | Perintah kecepatan linear/angular (timeout default `0.5` s) |
| Sub (`bridge`) | `/patrol/diag` | `std_msgs/msg/UInt8` | Uji satu kanal PWM (`1..8`), `0` normal |
| Pub (`bridge`) | `/imu/data` | `sensor_msgs/msg/Imu` | Orientasi & gyro/akselerasi BNO08x (heading kompas -> yaw ROS REP-103) |
| Pub (`bridge`) | `/odom` + TF `odom -> base_link` | `nav_msgs/msg/Odometry` | Odometri encoder (`dt` dari `tick_ms` STM32) |
| Pub (`bridge`) | `/wheel_rpm` | `std_msgs/msg/Float32MultiArray` | RPM 4 roda `[FL, RL, FR, RR]` |
| Pub (`bridge`) | `/patrol/current` | `std_msgs/msg/Float32MultiArray` | Arus 2 kanal ACS758 (saat flag `ACS_OK` aktif) |
| Pub (`bridge`) | `/patrol/flags`, `/patrol/mode` | `std_msgs/msg/UInt8` | Bitmask status firmware & mode (`0=MANUAL`, `1=AUTO`) |
| Service (`bridge`) | `/patrol/set_manual`, `/patrol/set_auto` | `std_srvs/srv/Trigger` | Pindah mode robot (tombol R1=`btn 5`, R2=`btn 7` di joystick) |
| Pub (`integrator`) | `/integrator/state`, `/integrator/heading_deg` | `std_msgs/msg/String` (JSON), `Float64` | Status kesehatan (`NO_DATA`/`DEGRADED`/`OK`) & heading fusi `[0, 360)` |
| Sub opsional (`integrator`) | `/gps/fix`, `/gps/hdop`, `/odometry/filtered`, `/robot/heading` | `NavSatFix`, `Float32`, `Odometry`, `Float64` | Aman bila belum tersedia (tanpa error/spam log) |

**Argumen `patrol.launch.py`:** `stm_ip:=192.168.0.50`, `manual_dev:=/dev/input/js0`, `wheel_radius:=0.05`, `track_width:=0.30`, `rpm_target:=100.0`, `use_integrator:=true`.

---

## 2. Diagram Arsitektur

```mermaid
flowchart LR
    JS["/dev/input/js0<br/>(Joystick Hotplug)"] --> TELEOP["patrol_teleop_node"]
    TELEOP -->|"/cmd_vel<br/>srv: set_manual / set_auto"| BRIDGE["patrol_bridge_node<br/>(50 Hz loop)"]
    BRIDGE -->|"UDP 5000<br/>CmdPacket (10 B)"| STM["STM32F407 + W5500<br/>192.168.0.50"]
    STM -->|"UDP 5001<br/>TelemPacket (54 B)"| BRIDGE

    BRIDGE -->|"/imu/data, /odom, /tf<br/>/wheel_rpm, /patrol/*"| INT["patrol_integrator_node<br/>(opsional)"]
    OPT["GPS / EKF Eksternal<br/>(opsional)"] -.->|"/gps/*, /odometry/filtered"| INT
    INT --> OUT["/integrator/state (JSON)<br/>/integrator/heading_deg"]
```

---

## 3. Struktur Direktori

```text
patrol_ws/
├── docker/
│   └── Dockerfile            # Image minimal ros:humble-ros-base (arm64 & amd64)
├── scripts/
│   ├── run_docker.sh         # Build & jalankan kontainer (host net + hotplug /dev/input)
│   └── setup_stm32_net.sh    # Set IP statis 192.168.0.28/24 (never-default yes)
├── src/
│   ├── patrol_bridge/        # Node bridge UDP <-> ROS 2, integrator, & launch file
│   └── patrol_teleop/        # Node pembaca joystick Linux hotplug-safe -> /cmd_vel
├── firmware/
│   ├── COLCON_IGNORE         # Agar colcon build selalu mengabaikan folder firmware
│   └── PatrolSTM/            # Proyek STM32CubeIDE (STM32F407VGTX + W5500)
├── .gitattributes            # Tandai Drivers/ & Middlewares/ STM32 sebagai vendored
└── .gitignore
```

---

## 4. Panduan Setup dari Awal

### A. Setup di Jetson AGX Xavier (Docker Hemat eMMC)

Ubuntu 20.04 (L4T 35.4.1) tidak memiliki paket `apt` resmi untuk ROS 2 Humble/Jazzy, sehingga runtime memakai image minimal `ros:humble-ros-base` (`arm64`) dengan workspace di-mount langsung dari host.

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
   Skrip mengatur `192.168.0.28/24` dengan `ipv4.never-default yes` sehingga rute internet/NoMachine tetap utuh.

3. **Build image Docker minimal & kompilasi workspace:**
   ```bash
   ./scripts/run_docker.sh build
   ./scripts/run_docker.sh colcon build --symlink-install
   ```
   > **Tips hemat eMMC (~20 GB):** `docker/Dockerfile` tidak memasang GUI/RViz dan membersihkan cache `apt`. Bila ruang menipis setelah rebuild, jalankan `docker image prune -f`.

4. **Perintah jalan harian di Jetson:**
   ```bash
   cd ~/patrol_ws
   # Mode operasional saat ini (tanpa GPS/EKF, paling hemat CPU/RAM):
   ./scripts/run_docker.sh ros2 launch patrol_bridge patrol.launch.py use_integrator:=false

   # Atau masuk shell interaktif di dalam kontainer:
   ./scripts/run_docker.sh
   ```

---

### B. Setup di Laptop Saja (Tanpa Jetson)

Cocok untuk pengembangan harian, simulasi/uji langsung ke STM32 lewat port LAN/USB-Ethernet laptop, serta kompilasi native di Ubuntu 22.04/24.04.

1. **Prasyarat (pilih salah satu):**
   - **Native ROS 2** (Ubuntu 22.04 Humble atau Ubuntu 24.04 Jazzy):
     ```bash
     # Ganti $ROS_DISTRO dengan humble atau jazzy
     source /opt/ros/$ROS_DISTRO/setup.bash
     sudo usermod -aG input "$USER"   # akses /dev/input/js0 (logout/login agar aktif)
     ```
   - **Docker:** cukup pastikan Docker terpasang, lalu ikuti langkah `./scripts/run_docker.sh` sama seperti di Jetson.

2. **Clone & atur IP statis Ethernet / USB-LAN laptop ke STM32:**
   ```bash
   git clone https://github.com/FauzanAugustio28/patrol-robot.git ~/patrol_ws
   cd ~/patrol_ws
   nmcli device status                  # cari nama port LAN, mis. enp3s0 atau enx...
   sudo ./scripts/setup_stm32_net.sh <NAMA_INTERFACE>
   ```

3. **Pasang dependensi (native) & kompilasi:**
   ```bash
   source /opt/ros/$ROS_DISTRO/setup.bash
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install
   source install/setup.bash
   ```
   > **Catatan:** Jika berpindah antara build native (Jazzy) dan Docker (Humble) pada folder yang sama, hapus artefak build terlebih dahulu: `rm -rf build install log`.

4. **Jalankan secara lokal (native):**
   ```bash
   source /opt/ros/$ROS_DISTRO/setup.bash
   source ~/patrol_ws/install/setup.bash
   ros2 launch patrol_bridge patrol.launch.py use_integrator:=false
   ```

---

### Catatan Workflow Hybrid (Firmware STM32)

Flashing dan modifikasi `firmware/PatrolSTM` tetap dilakukan dari **STM32CubeIDE** (ST-LINK) di laptop. Selama IP host tetap `192.168.0.28` dan IP STM32 `192.168.0.50` (`firmware/PatrolSTM/Core/Inc/config.h`), Jetson dan laptop dapat bergantian mengendalikan robot lewat kabel Ethernet tanpa perlu flash ulang firmware.

---

## 5. Cara Menjalankan & Pengujian Hardware Seadanya

### Mode Peluncuran

```bash
# 1. Mode ringan saat ini (STM32 + Joystick, tanpa GPS/EKF):
ros2 launch patrol_bridge patrol.launch.py use_integrator:=false

# 2. Mode penuh (dengan patrol_integrator_node untuk memantau /imu/data & /odom):
ros2 launch patrol_bridge patrol.launch.py
```
*(Di Jetson via Docker, cukup awali perintah di atas dengan `./scripts/run_docker.sh`.)*

### Checklist Verifikasi Cepat

```bash
# 1. Cek koneksi Ethernet ke W5500 STM32
ping -c 3 192.168.0.50

# 2. Cek joystick Linux & mapping tombol (uji cabut-pasang aman)
ls -l /dev/input/js*
jstest /dev/input/js0

# 3. Cek topik telemetri dari STM32 (buka terminal/shell kedua)
ros2 topic echo /patrol/flags
ros2 topic echo /patrol/mode
ros2 topic echo /wheel_rpm
ros2 topic echo /odom --once
ros2 topic echo /imu/data --once

# 4. Uji pindah mode lewat ROS 2 service
ros2 service call /patrol/set_manual std_srvs/srv/Trigger {}
ros2 service call /patrol/set_auto   std_srvs/srv/Trigger {}
```

### Troubleshooting

| Gejala | Penyebab Umum | Solusi |
| --- | --- | --- |
| Internet / NoMachine putus setelah set IP STM32 | Interface Ethernet mengambil default route | Jalankan ulang `sudo ./scripts/setup_stm32_net.sh <iface>` (memasang `ipv4.never-default yes` dan mengosongkan gateway) |
| Telemetri kosong (`/odom`, `/patrol/flags` tidak muncul) | IP host bukan `192.168.0.28`, kabel LAN putus, atau port UDP `5001` sedang dipakai proses lain | Cek `ip -4 addr`, `ping 192.168.0.50`, dan pastikan hanya ada satu instance `patrol_bridge_node` |
| Joystick tidak terbaca atau log `Akses ditolak` | Belum tercolok, user belum masuk grup `input` (native), atau kontainer tanpa cgroup rule | Cek `ls -l /dev/input/js*`; di native tambahkan `usermod -aG input $USER`; di Docker jalankan via `./scripts/run_docker.sh` (`--device-cgroup-rule='c 13:* rmw'`); cabut-pasang akan otomatis tersambung ulang |
| `patrol/set_auto` berhasil dipanggil tapi `/patrol/mode` tetap `0` | Firmware menolak `AUTO` jika IMU belum `OK`, robot miring (`TILT`), atau mode `diag` aktif | Pantau `/patrol/flags` (`bit0=IMU_OK`, `bit5=TILT`, `bit3=DIAG`) |
| `/integrator/state` berstatus `NO_DATA` atau `DEGRADED` | Normal saat GPS/EKF belum terpasang: `NO_DATA` bila belum ada input sama sekali; `DEGRADED` bila hanya `/imu/data` + `/odom` aktif | Jalankan dengan `use_integrator:=false` bila belum memakai GPS/EKF, atau biarkan `DEGRADED` (heading tetap aktif dari `IMU`) |
