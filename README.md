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
| Kontrol Manual | Joystick Linux Wired USB & Wireless Bluetooth (`/dev/input/js*`, default `auto`, *hotplug* & *auto-reconnect*) |
| Daya (Robot) | Baterai LiPo 6S via buck converter 19V |
| IP Host (Jetson / Laptop) | `192.168.0.28/24` (`PC_IP` di `config.h`, `ipv4.never-default yes`) |
| IP STM32 (W5500) | `192.168.0.50/24` (`NET_IP` di `config.h`, parameter `stm_ip`) |
| Port & Paket UDP | Perintah `PC -> STM32`: UDP `5000` (`CmdPacket`, 10 byte); Telemetri `STM32 -> PC`: UDP `5001` (`TelemPacket`, 54 byte); little-endian + checksum XOR |

### Topik, Service, dan Argumen Launch

| Interface | Nama | Tipe | Keterangan |
| --- | --- | --- | --- |
| Sub (`bridge`) | `/cmd_vel` | `geometry_msgs/msg/Twist` | Perintah kecepatan linear/angular (timeout default `0.5` s) |
| Sub (`bridge`) | `/patrol/diag` | `std_msgs/msg/UInt8` | Uji satu kanal PWM (`1..8`), `0` normal |
| Pub (`bridge`) | `/imu/data` + TF statis `base_link -> imu_link` | `sensor_msgs/msg/Imu` | Orientasi & gyro/akselerasi BNO08x (heading kompas -> yaw ROS REP-103 ENU) |
| Pub (`bridge`) | `/odom` (+ TF `odom -> base_link` saat `use_integrator:=false`) | `nav_msgs/msg/Odometry` | Odometri murni encoder (`dt` dari `tick_ms` STM32, tanpa double-counting IMU) |
| Pub (`bridge`) | `/wheel_rpm` | `std_msgs/msg/Float32MultiArray` | RPM 4 roda `[FL, RL, FR, RR]` |
| Pub (`bridge`) | `/patrol/current` | `std_msgs/msg/Float32MultiArray` | Arus 2 kanal ACS758 (saat flag `ACS_OK` aktif) |
| Pub (`bridge`) | `/patrol/flags`, `/patrol/mode` | `std_msgs/msg/UInt8` | Bitmask status firmware & mode (`0=MANUAL`, `1=AUTO`) |
| Service (`bridge`) | `/patrol/set_manual`, `/patrol/set_auto` | `std_srvs/srv/Trigger` | Pindah mode robot (tombol R1=`btn 5`, R2=`btn 7` di joystick) |
| Pub (`integrator`) | `/odometry/filtered` + TF `map -> odom -> base_link` | `nav_msgs/msg/Odometry` | Estimasi Dual 2D EKF (`LOCAL_EKF` IMU+Encoder; otomatis `GLOBAL_EKF` saat GPS valid) |
| Pub (`integrator`) | `/odometry/gps`, `/integrator/state`, `/integrator/heading_deg` | `Odometry`, `String` (JSON), `Float64` | Posisi ENU GPS (saat fix valid), status kesehatan & mode lokalisasi, heading fusi `[0, 360)` |
| Sub opsional (`integrator`) | `/gps/fix`, `/gps/hdop`, `/gps/satellites`, `/robot/heading` | `NavSatFix`, `Float32`, `Int32`, `Float64` | Plug-and-play GPS non-RTK (aman bila belum tersedia, tanpa error/spam log) |
| Pub opsional (`gps_driver`) | `/gps/fix`, `/gps/hdop`, `/gps/satellites` | `NavSatFix`, `Float32`, `Int32` | Driver serial GPS non-RTK NMEA/UBX (`use_gps_driver:=true`, default `false`) |
| Standby (`perception`) | `/perception/detections_json`, `/perception/obstacle_speed_scale`, `/perception/debug_image` | `String` (JSON), `Float32`, `Image` (*lazy*) | Deteksi objek YOLOv11s C++17 (`rclcpp_components`, *zero-copy* ZED depth fusion opsional, *on-demand*) |

**Argumen `patrol.launch.py`:** `stm_ip:=192.168.0.50`, `manual_dev:=auto` (atau `/dev/input/js0`), `manual_x:=0`, `manual_y:=1`, `btn_manual:=5`, `btn_auto:=7`, `deadzone:=0.12`, `invert_x:=true`, `invert_y:=true`, `wheel_radius:=0.05`, `track_width:=0.30`, `rpm_target:=100.0`, `use_integrator:=true`, `imu_yaw_offset_deg:=0.0`, `max_hdop:=5.0`, `use_gps_driver:=false`, `gps_port:=/dev/ttyACM0`, `gps_baudrate:=9600`, `gps_min_satellites:=6`.

---

## 2. Diagram Arsitektur & Kontrak GPS Non-RTK Plug-and-Play

```mermaid
flowchart LR
    JS["/dev/input/js*<br/>(USB / Bluetooth Hotplug)"] --> TELEOP["patrol_teleop_node"]
    TELEOP -->|"/cmd_vel<br/>srv: set_manual / set_auto"| BRIDGE["patrol_bridge_node<br/>(50 Hz loop)"]
    BRIDGE -->|"UDP 5000<br/>CmdPacket (10 B)"| STM["STM32F407 + W5500<br/>192.168.0.50"]
    STM -->|"UDP 5001<br/>TelemPacket (54 B)"| BRIDGE

    BRIDGE -->|"/imu/data, /odom<br/>TF statis base_link->imu_link"| INT["patrol_integrator_node<br/>(Dual 2D EKF: Local + Global)"]
    GPS["GPS Non-RTK / Bridge<br/>(plug-and-play, akurasi 2-5 m)"] -.->|"/gps/fix, /gps/hdop"| INT
    INT --> OUT["/odometry/filtered, /odometry/gps<br/>TF map->odom->base_link<br/>/integrator/state, /integrator/heading_deg"]
```

- **Dual 2D EKF (C++17 murni tanpa dependensi eksternal):** `ekf_odom` memfusi kecepatan encoder (`/odom.twist`) + gyro Z & yaw magnetometer (`/imu/data`) untuk TF `odom -> base_link` yang halus; `ekf_map` menambahkan fusi posisi GPS ENU untuk `/odometry/filtered` dan TF `map -> odom`. Tanpa GPS, `map -> odom` bernilai identitas (`LOCAL_EKF`). Saat GPS valid pertama masuk, datum ENU terkunci otomatis di pose EKF saat itu (*zero-jump*) dan berpindah ke `GLOBAL_EKF` (`OK`).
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
│   └── Dockerfile                       # Image minimal ros:humble-ros-base + OpenCV/cv_bridge (tanpa PyTorch)
├── docs/
│   └── nomachine_setup.md               # Panduan Remote Access NoMachine (headless) & alur kerja patrol_ws
├── models/
│   └── .gitkeep                         # Penyimpanan lokal model YOLOv11s (.pt/.onnx/.engine, git-ignored)
├── scripts/
│   ├── export_yolo11s.sh                # Export ONNX satu kali (Laptop) & compile/benchmark TensorRT (Jetson)
│   ├── run_docker.sh                    # Build & jalankan container (host net, /dev/input, /dev/video*, bridge GPU)
│   └── setup_stm32_net.sh               # Set IP statis 192.168.0.28/24 (never-default yes)
├── src/
│   ├── patrol_bridge/                   # Bridge UDP <-> ROS 2, Dual 2D EKF integrator, driver GPS NMEA/UBX, unit test, & launch
│   ├── patrol_perception/               # Package standby YOLOv11s C++17 (rclcpp_components, TRT/ORT/OpenCV, ZED depth)
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── include/patrol_perception/
│   │   │   ├── depth_fusion.hpp         # Ekstraksi jarak 3D median ROI 30% + zona obstacle SLOW/STOP
│   │   │   └── yolo11_engine.hpp        # Antarmuka backend inferensi & deklarasi detektor
│   │   ├── src/
│   │   │   ├── yolo11_engine.cpp        # Letterbox, decode [1,84,8400], NMS, & backend (TRT/ORT/OpenCV DNN)
│   │   │   └── yolo_detector_node.cpp   # Komponen ROS 2 (zero-copy, dual input, & fusi depth map ZED)
│   │   ├── launch/
│   │   │   ├── perception_standby.launch.py       # Peluncuran standalone standby
│   │   │   └── perception_zed_composed.launch.py  # Component container zero-copy satu proses dengan kamera ZED
│   │   └── test/
│   │       └── test_depth_fusion.cpp    # Unit test ROI 30% median, fallback NaN/Inf, & zona SLOW/STOP
│   └── patrol_teleop/                   # Node pembaca joystick Linux hotplug-safe -> /cmd_vel
├── firmware/
│   ├── COLCON_IGNORE                    # Agar colcon build selalu mengabaikan folder firmware
│   └── PatrolSTM/                       # Proyek STM32CubeIDE (STM32F407VGTX + W5500)
├── requirements-yolo.txt                # Khusus export offline satu kali .pt -> .onnx di virtualenv Laptop
├── .gitattributes                       # Tandai Drivers/ & Middlewares/ STM32 sebagai vendored
└── .gitignore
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

Baik kontroler **Wired (USB)** maupun **Wireless (Bluetooth via BlueZ di OS host)** diekspos oleh kernel Linux sebagai perangkat `/dev/input/js*`. `patrol_teleop_node` tidak memerlukan pustaka Bluetooth tambahan dan secara default memakai `manual_dev:=auto` (memindai `/dev/input/js0..js15` secara berurutan, sekaligus mendukung path eksplisit seperti `manual_dev:=/dev/input/js0`).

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
# Default (kompatibel penuh dengan mapping awal):
# manual_dev:=auto  manual_x:=0  manual_y:=1  btn_manual:=5  btn_auto:=7
# deadzone:=0.12    invert_x:=true  invert_y:=true

# Contoh jika mode Bluetooth memetakan R1=4, R2=5 dan perangkat muncul di js1:
ros2 launch patrol_bridge patrol.launch.py \
  use_integrator:=false \
  manual_dev:=auto \
  btn_manual:=4 btn_auto:=5

# Contoh mengunci path eksplisit dan mengubah arah axis / deadzone:
ros2 launch patrol_bridge patrol.launch.py \
  use_integrator:=false \
  manual_dev:=/dev/input/js0 \
  manual_x:=0 manual_y:=1 deadzone:=0.15 invert_x:=true invert_y:=true
```

### D. Perilaku Failsafe & Hotplug

- **Auto-Stop Seketika (*Anti-Runaway*):** Saat kabel USB dicabut atau koneksi Bluetooth terputus (baterai habis, keluar jangkauan, atau *auto-sleep*), `patrol_teleop_node` langsung mendeteksi `POLLHUP`/`ENODEV`, menerbitkan burst perintah nol (`linear.x = 0`, `angular.z = 0` ke `/cmd_vel`), serta memicu `/patrol/set_manual` agar robot berhenti aman.
- **Auto-Reconnect Tanpa Restart:** Saat terputus, node memindai ulang setiap 1 detik tanpa *busy-wait* dan tanpa *spam* log (cukup 1 log saat `terhubung` lengkap dengan nama perangkat dari `JSIOCGNAME`, dan 1 log saat `terputus`).
- **Transisi Mulus USB <-> Bluetooth:** Dengan `manual_dev:=auto`, mencabut kabel USB lalu menyambungkan Bluetooth (meski berpindah antara `/dev/input/js0` dan `/dev/input/js1`) langsung tersambung ulang otomatis tanpa restart node maupun kontainer Docker.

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
   # Mode kontrol manual (tanpa GPS/EKF):
   ros2 launch patrol_bridge patrol.launch.py use_integrator:=false

   # Mode penuh (dengan patrol_integrator_node):
   ros2 launch patrol_bridge patrol.launch.py

   # Contoh override argumen kontroler (sesuai argumen aktual patrol.launch.py; lihat Bagian 5C untuk remapping penuh):
   ros2 launch patrol_bridge patrol.launch.py \
     use_integrator:=false \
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
   ros2 topic echo /integrator/state                      # aktif saat use_integrator:=true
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

   # Mode kontrol manual (tanpa GPS/EKF, paling hemat CPU/RAM):
   ros2 launch patrol_bridge patrol.launch.py use_integrator:=false

   # Atau mode penuh (dengan patrol_integrator_node):
   ros2 launch patrol_bridge patrol.launch.py
   ```
   *(Opsional satu baris langsung dari host Jetson tanpa masuk shell interaktif: `./scripts/run_docker.sh ros2 launch patrol_bridge patrol.launch.py use_integrator:=false`.)*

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
ros2 topic echo /integrator/state                         # aktif saat use_integrator:=true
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
     *(Ganti `<nama_paket>` dengan `patrol_bridge`, `patrol_teleop`, atau `patrol_perception`; hilangkan `--packages-select ...` bila lebih dari satu paket berubah.)*

3. **Update kode C++ (Offline di lapangan via USB-C `192.168.55.1`):**
   ```bash
   # 1. Dari laptop (terhubung ke port USB-C Jetson; sesuaikan user 'patrol' bila berbeda):
   rsync -avz ~/patrol_ws/src/ patrol@192.168.55.1:~/patrol_ws/src/

   # 2. Di host Jetson (lokal atau via ssh patrol@192.168.55.1):
   cd ~/patrol_ws
   ./scripts/run_docker.sh colcon build --symlink-install --packages-select <nama_paket>
   ```

4. **Update & Flash Firmware STM32 (`firmware/PatrolSTM`):**
   - **Cara utama (Laptop + ST-Link):** Edit, build, dan flash langsung melalui **STM32CubeIDE** di laptop (lihat **Bagian 4B.3**). Selama IP tetap `192.168.0.28` <-> `192.168.0.50` dan format paket UDP tidak berubah, Jetson langsung dapat berkomunikasi tanpa perubahan tambahan.
   - **Opsi *headless* di lapangan (via Jetson + ST-Link):** Hasilkan file `.bin` di laptop (aktifkan *Convert to binary file* pada *MCU Post build outputs* STM32CubeIDE atau konversi dari `Debug/Patrol.elf` dengan `arm-none-eabi-objcopy -O binary ~/patrol_ws/firmware/PatrolSTM/Debug/Patrol.elf Patrol.bin`), lalu kirim dan flash dari host Jetson:
     ```bash
     # Dari laptop (mis. via USB-C 192.168.55.1):
     scp Patrol.bin patrol@192.168.55.1:~/

     # Di host Jetson (membutuhkan paket sekali pasang: sudo apt install stlink-tools):
     st-flash write ~/Patrol.bin 0x08000000
     ```

---

## 7. Uji Diagnostik & Troubleshooting

### Pemeriksaan Telemetri Detail & Uji Service

Jalankan di terminal kedua (Laptop atau `docker exec` di Jetson) saat node aktif untuk memeriksa isi paket telemetri dan perpindahan mode:

```bash
# Cek status firmware, mode, RPM roda, serta sampel odometri & IMU
ros2 topic echo /patrol/flags
ros2 topic echo /patrol/mode
ros2 topic echo /wheel_rpm
ros2 topic echo /odom --once
ros2 topic echo /imu/data --once

# Uji pindah mode lewat ROS 2 service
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
| `/integrator/state` berstatus `NO_DATA` atau `DEGRADED` | Normal saat GPS belum terpasang: `NO_DATA` bila belum ada sensor masuk; `DEGRADED` (`LOCAL_EKF`) bila IMU + encoder aktif dan menunggu fix GPS | Biarkan `LOCAL_EKF` aktif (EKF + TF `map->odom->base_link` sudah berjalan penuh), atau gunakan `use_integrator:=false` untuk mode manual paling ringan |

---

## 8. Object Detection (YOLOv11s — ROS 2 C++17)

Modul deteksi objek dirancang sebagai **package ROS 2 C++17 native (`src/patrol_perception`) berstatus *standby / on-demand*** — tidak pernah dijalankan otomatis oleh `patrol.launch.py`, sehingga lokomosi inti (`patrol_bridge`, `patrol_teleop`) tetap terisolasi dan ruang eMMC 28 GB di Jetson tetap lega.

### A. Mengapa Memilih C++17 Dibanding Python (di Jetson maupun Laptop)?

1. **Deterministik & Bebas *GIL/GC Jitter*:** Tidak ada *Global Interpreter Lock* maupun jeda *Garbage Collector* yang dapat memicu lonjakan *latency* saat deteksi berjalan paralel bersama kontrol aktuator dan navigasi ROS 2.
2. **Integrasi Native TensorRT 8.5.2 & Hemat eMMC 28 GB (Jetson):** API inti TensorRT dan CUDA adalah C++; dengan node C++17 native, *container* Docker Jetson tidak membutuhkan PyTorch maupun Ultralytics (~4–6 GB) sekaligus memangkas *overhead* *Python binding*.
3. **Paritas 100% Laptop ↔ Jetson (*Single Codebase*):** Pengujian di Laptop memakai node C++17 ROS 2 yang identik dengan Jetson (algoritma *letterbox*, decoding `[1, 84, 8400]`, NMS, QoS, dan skema topik sama persis) — menghilangkan risiko bug klasik saat porting dari prototipe Python ke kode produksi C++.
4. **Efisiensi Maksimal ("Barang Seadanya, Hasil Maksimal"):** Seluruh buffer *preprocessing* dan inferensi di-pre-alokasi (nol alokasi memori *heap* di *hot-loop*), mendukung *lazy debug rendering* (gambar anotasi hanya dirender bila ada subscriber atau GUI aktif), *rate throttling* (`max_fps`), serta siap untuk *ROS 2 Intra-Process Communication* (*zero-copy*) selaras dengan `patrol_bridge` dan `patrol_teleop`.

#### Perbandingan Ringkas: C++17 ROS 2 vs Python

| Aspek | ROS 2 C++17 (`patrol_perception`) | Skrip Python (`ultralytics`) |
| --- | --- | --- |
| **Determinisme & *Latency Jitter*** | Deterministik, bebas *GIL* & *GC pause* | Rentan jitter *GIL* & jeda *GC* saat beban CPU tinggi |
| **Ukuran *Container* Jetson (eMMC 28 GB)** | Minimalis (`libopencv-dev` + `cv_bridge`, **0 GB PyTorch**) | Membengkak +4–6 GB (PyTorch + Ultralytics + wheel CUDA) |
| **Integrasi TensorRT 8.5.2 (`trtexec`)** | Native C++ (`IRuntime`, `enqueueV2`/`enqueueV3`, *pre-allocated buffers*) | Wrapper Python tidak cocok menjalankan raw `trtexec` `.engine` |
| **Paritas Laptop ↔ Jetson** | **100% *single codebase*** (preprocessing, decode, NMS, QoS identik) | Rawan perbedaan hasil saat migrasi prototipe ke C++ |
| **Integrasi Ekosistem ROS 2** | Native `rclcpp`, `SensorDataQoS`, siap *zero-copy* | *Overhead* serialisasi `rclpy` & `cv_bridge` Python |

#### Arsitektur Deployment (Laptop Ubuntu 24.04 vs Jetson AGX Xavier)

| Lingkungan | Format Model | Backend Inferensi | Target *Latency* (640×640) | Peran & Kegunaan |
| --- | --- | --- | --- | --- |
| **Laptop Ubuntu 24.04 (Docker Humble / Native Jazzy)** | `models/yolo11s.onnx` | **ONNX Runtime C++** (CUDA EP → *fallback* CPU multi-thread) *(atau TensorRT 10.x bila tersedia)* | ~4–12 ms (dGPU) / ~40–90 ms (CPU) | Pengembangan, uji webcam/video, verifikasi topik & QoS |
| **Jetson AGX Xavier (Docker `patrol-ros2:humble`)** | `models/yolo11s_fp16.engine` | **TensorRT 8.5.2 FP16** (pustaka *host* di-mount *read-only*) | **8–13 ms** (`MAXN` / `30W ALL`) | Produksi patroli real-time tanpa *overhead* PyTorch |
| ***Fallback* Mesin Bersih (Tanpa TRT/ORT)** | `models/yolo11s.onnx` | **OpenCV DNN** (*zero-dependency fallback*) | Bergantung versi OpenCV | Menjamin `colcon build` selalu sukses di mesin baru *(Catatan: OpenCV < 4.10 tidak mendukung penuh operator `C2PSA` YOLOv11s saat runtime; gunakan ORT/TRT)* |

> **Kompatibilitas Lintas Versi:** `patrol_perception` mendukung *include guard* `cv_bridge` lintas ROS 2 Humble & Jazzy, pemilihan backend otomatis di CMake (Prioritas: TensorRT → ONNX Runtime → OpenCV DNN), serta proteksi API TensorRT 8.5.2 (`enqueueV2`) dan TensorRT 10.x (`enqueueV3`). Seluruh bobot model (`*.pt`, `*.onnx`, `*.engine`, `*.cache`) otomatis diabaikan Git dan disimpan lokal di direktori `models/`.

---

### B. Tahap 0 — Export Satu Kali Model `.onnx` di Laptop

Export `.pt -> .onnx` adalah **satu-satunya tahap** yang memakai Python/Ultralytics secara *offline* di Laptop. Pada **Ubuntu 24.04**, instalasi `pip` **wajib dijalankan di dalam *virtualenv*** karena pembatasan **PEP 668** (*externally-managed-environment*).

```bash
cd ~/patrol_ws

# 1. Buat & aktifkan virtualenv khusus export (cukup sekali; sudah di-gitignore)
python3 -m venv .venv-yolo
source .venv-yolo/bin/activate
pip install --upgrade pip
pip install -r requirements-yolo.txt

# 2. Export satu kali yolo11s.pt -> models/yolo11s.onnx (opset=12, statis batch=1, imgsz=640, nms=False)
./scripts/export_yolo11s.sh onnx yolo11s.pt

# 3. Keluar dari virtualenv setelah export selesai
deactivate
```

File `models/yolo11s.onnx` yang dihasilkan memiliki bentuk output `[1, 84, 8400]` (`opset=12`) dan siap dipakai langsung oleh ONNX Runtime C++ di Laptop maupun dikompilasi ke TensorRT FP16 di Jetson AGX Xavier.

---

### C. Opsi A — Build & Pengujian di Laptop (Ubuntu 24.04)

#### 1. Pemasangan ONNX Runtime C++ Prebuilt (Ringan, Cukup Sekali)

Paket OpenCV bawaan `apt` di Ubuntu 22.04 (4.5.x) dan Ubuntu 24.04 (4.6.0) belum mendukung penuh operator atensi `C2PSA` pada YOLOv11s. Pasang pustaka **ONNX Runtime C++ prebuilt** ke `/opt/onnxruntime` agar baik build native Jazzy maupun Docker Humble otomatis mendeteksinya:

```bash
# Unduh rilis ONNX Runtime C++ Linux x64 (ganti versi sesuai rilis terbaru bila perlu;
# gunakan paket 'onnxruntime-linux-x64-gpu-*.tgz' jika ingin akselerasi CUDA di Laptop)
ORT_VER="1.20.1"
curl -LO "https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VER}/onnxruntime-linux-x64-${ORT_VER}.tgz"
tar -xzf "onnxruntime-linux-x64-${ORT_VER}.tgz"
sudo rm -rf /opt/onnxruntime
sudo mv "onnxruntime-linux-x64-${ORT_VER}" /opt/onnxruntime
rm -f "onnxruntime-linux-x64-${ORT_VER}.tgz"
```

*(Anda juga dapat menaruhnya di direktori lain lalu menetapkan variabel lingkungan `export ONNXRUNTIME_DIR=/path/ke/onnxruntime` atau argumen CMake `-DONNXRUNTIME_DIR=/path/ke/onnxruntime`.)*

#### 2. Pilih Jalur Build di Laptop

**Jalur A1 — Lewat Docker (`./scripts/run_docker.sh`, ROS 2 Humble Seragam dengan Jetson):**
`scripts/run_docker.sh` otomatis me-mount `/opt/onnxruntime` (*read-only*) dan perangkat `/dev/video*` bila tersedia di *host*.

```bash
cd ~/patrol_ws
# Rebuild image sekali jika belum menyertakan libopencv-dev & ros-humble-cv-bridge
./scripts/run_docker.sh build

# Build package patrol_perception di dalam container Humble
./scripts/run_docker.sh colcon build --symlink-install --packages-select patrol_perception \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

**Jalur A2 — Native Ubuntu 24.04 (ROS 2 Jazzy + ONNX Runtime C++):**
Gunakan `-DPATROL_ENABLE_TENSORRT=OFF` bila ingin memaksa pemakaian ONNX Runtime C++ saja secara bersih di Laptop:

```bash
cd ~/patrol_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select patrol_perception \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPATROL_ENABLE_TENSORRT=OFF -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```

> **Verifikasi Output CMake:** Pastikan baris log konfigurasi menampilkan:
> `-- [patrol_perception] Backends: TRT=OFF, ORT=ON, OpenCV_DNN=ON`

#### 3. Menjalankan Node Standby di Laptop

```bash
# 1. Mode webcam USB langsung (indeks 0) dengan jendela pratinjau GUI lokal
ros2 launch patrol_perception perception_standby.launch.py \
  model_path:=models/yolo11s.onnx \
  use_direct_camera:=true camera_source:=0 show_gui:=true

# 2. Mode kamera ZED lewat USB UVC (memotong separuh kiri stereo tanpa ZED SDK)
ros2 launch patrol_perception perception_standby.launch.py \
  model_path:=models/yolo11s.onnx \
  use_direct_camera:=true camera_source:=0 stereo_left:=true show_gui:=true

# 3. Mode pengujian video offline (berhenti otomatis saat EOF)
ros2 launch patrol_perception perception_standby.launch.py \
  model_path:=models/yolo11s.onnx \
  use_direct_camera:=true camera_source:=/path/ke/sample.mp4 show_gui:=true

# 4. Mode topik ROS 2 (standby menerima stream dari node kamera eksternal, mode headless)
ros2 launch patrol_perception perception_standby.launch.py \
  model_path:=models/yolo11s.onnx \
  use_direct_camera:=false image_topic:=/camera/image_raw
```

Tekan **`q`** / **`ESC`** (saat `show_gui:=true`) atau **`Ctrl+C`** untuk menghentikan node dengan bersih.

---

### D. Opsi B — Build & Deployment di Jetson AGX Xavier (TensorRT 8.5.2 FP16 + Docker)

**Prasyarat *Host* Jetson (L4T R35.4.1 / JetPack 5.1.2):**
- *Runtime* minimal di *host* sudah terpasang: `cuda-cudart-11-4`, `libcublas-11-4`, `libcudnn8`, `libnvinfer8`, `libnvinfer-plugin8`, `libnvinfer-dev`, `libnvinfer-bin`, `libcudla-11-4`, dan `nvidia-docker2`.
- *Bridge* GPU *host* di-mount otomatis (*read-only*) oleh `scripts/run_docker.sh` (`/usr/local/cuda-11.4`, `/opt/trt-include`, `/opt/trt-lib`), beserta passthrough opsional `/dev/video*` ketika kamera terpasang.

**1. Salin `models/yolo11s.onnx` dari Laptop ke Jetson:**
```bash
# Jalankan di Laptop (sesuaikan user/IP Jetson; 192.168.55.1 untuk USB-C)
scp ~/patrol_ws/models/yolo11s.onnx patrol@192.168.55.1:~/patrol_ws/models/
```

**2. Kompilasi TensorRT FP16 `.engine` di *Host* Jetson (satu kali, ~2–5 menit):**
```bash
cd ~/patrol_ws
# Kunci profil daya & frekuensi clock agar TensorRT memilih kernel tercepat
sudo nvpmodel -m 0
sudo jetson_clocks

./scripts/export_yolo11s.sh engine
```

**3. *Benchmark* Latensi GPU Tanpa Kamera:**
```bash
./scripts/export_yolo11s.sh benchmark
```
Target median **GPU Compute Time**: **8–13 ms** (~75–120 FPS puncak). Saat operasional patroli, node membatasi laju inferensi ke `max_fps:=15.0` agar **>75% *headroom* GPU** tetap tersedia untuk ZED depth dan navigasi.

**4. Verifikasi Mount TensorRT & CUDA di Dalam Container `patrol-ros2:humble`:**
```bash
./scripts/run_docker.sh bash -c \
  "ls /dev/nvhost-gpu /opt/trt-include/NvInfer.h /opt/trt-lib/libnvinfer.so.8 && \
   (ldd /opt/trt-lib/libnvinfer.so.8 | grep 'not found' || echo 'OK: TensorRT siap di dalam Docker')"
```

**5. Rebuild Image Docker (sekali) & Build `patrol_perception` di Jetson:**
```bash
cd ~/patrol_ws
./scripts/run_docker.sh build
./scripts/run_docker.sh colcon build --symlink-install --packages-select patrol_perception \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```
Pastikan log CMake di dalam container mencetak:
`-- [patrol_perception] Backends: TRT=ON, ORT=OFF, OpenCV_DNN=ON`

**6. Menjalankan Node Standby di Jetson (Saat Kamera Sudah Terpasang):**
```bash
# Mode topik ROS 2 (misal dari driver kamera ZED/USB ROS 2, headless-safe)
./scripts/run_docker.sh ros2 launch patrol_perception perception_standby.launch.py \
  model_path:=models/yolo11s_fp16.engine \
  use_direct_camera:=false image_topic:=/camera/image_raw max_fps:=15.0

# Atau mode direct kamera ZED lewat USB UVC (tanpa ZED SDK, potong sisi kiri, headless-safe)
./scripts/run_docker.sh ros2 launch patrol_perception perception_standby.launch.py \
  model_path:=models/yolo11s_fp16.engine \
  use_direct_camera:=true camera_source:=/dev/video0 stereo_left:=true max_fps:=15.0

# Atau mode komposisi zero-copy (rclcpp_components + ZED depth fusion dalam satu proses):
./scripts/run_docker.sh ros2 launch patrol_perception perception_zed_composed.launch.py \
  model_path:=models/yolo11s_fp16.engine \
  depth_enabled:=true load_zed_component:=true max_fps:=15.0
```

> **Catatan Portabilitas `.engine`:** File `.engine` TensorRT terikat pada arsitektur GPU dan versi TensorRT spesifik. Selalu kompilasi `models/yolo11s_fp16.engine` langsung di Jetson AGX Xavier target menggunakan `./scripts/export_yolo11s.sh engine`.

---

### E. Daftar Topik ROS 2, Parameter, dan Verifikasi Output

#### Topik ROS 2 (`patrol_perception`)

| Arah | Topik | Tipe Pesan | QoS / Keterangan |
| --- | --- | --- | --- |
| Sub | `/camera/image_raw` *(dapat diubah via `image_topic`)* | `sensor_msgs/msg/Image` | `SensorDataQoS().keep_last(1)` (BestEffort, *zero-copy* saat dijalankan di *component container*) |
| Sub opsional | `/zed/zed_node/depth/depth_registered` & `.../camera_info` | `Image` (`32FC1`/`16UC1`), `CameraInfo` | Aktif saat `depth_enabled:=true`; ekstraksi jarak 3D median ROI 30% tengah *bounding box* tanpa *point cloud* penuh |
| Pub | `/perception/detections_json` | `std_msgs/msg/String` | Payload JSON ringan (`stamp`, `backend`, `infer_ms`, `fps`, `obstacle`, `counts`, `detections` + `depth_m`/`pos_3d`) |
| Pub | `/perception/obstacle_speed_scale` | `std_msgs/msg/Float32` | Faktor kecepatan patroli (`1.0` = `CLEAR`, `0.0..1.0` = `SLOW`, `0.0` = `STOP`; *fallback* aman `1.0` bila depth tidak tersedia/NaN) |
| Pub | `/perception/debug_image` | `sensor_msgs/msg/Image` | ***Lazy rendering***: hanya digambar dan dipublikasikan bila ada minimal 1 subscriber aktif |

#### Parameter Penting (`perception_standby.launch.py` / `yolo_detector_node`)

| Parameter | Default | Keterangan |
| --- | --- | --- |
| `model_path` | `""` *(otomatis)* | Path ke `.engine` (TensorRT) atau `.onnx` (ORT/OpenCV); kosong otomatis memilih `models/yolo11s_fp16.engine` (bila TRT aktif) lalu `models/yolo11s.onnx` |
| `backend` | `auto` | Pilihan backend: `auto`, `tensorrt`, `onnxruntime`, atau `opencv` |
| `imgsz` | `640` | Resolusi input inferensi (kelipatan 32, *letterbox* menjaga rasio aspek) |
| `conf_thresh` / `iou_thresh` | `0.45` / `0.45` | Ambang *confidence* dan IoU untuk NMS (*class-aware*) |
| `max_fps` | `15.0` | Pembatas *frame rate* (*rate throttling*) untuk menjaga *headroom* GPU/CPU |
| `use_direct_camera` | `false` | `false`: subscribe topik ROS 2; `true`: baca langsung via `cv::VideoCapture` |
| `camera_source` | `"0"` | Indeks kamera (`0`), `/dev/videoX`, URL RTSP, atau path video `.mp4` |
| `image_topic` | `"/camera/image_raw"` | Topik gambar input saat `use_direct_camera:=false` |
| `stereo_left` | `false` | Potong separuh kiri frame (`width / 2`) untuk stream UVC stereo kamera ZED |
| `show_gui` | `false` | Tampilkan jendela OpenCV lokal (otomatis nonaktif jika `$DISPLAY` kosong / SSH) |
| `target_classes` | `[0, 2, 3, 5, 7, 15, 16]` | Daftar ID kelas COCO target (*pre-NMS filtering*: `person`, `car`, `motorcycle`, `bus`, `truck`, `cat`, `dog`; kosongkan `[]` untuk seluruh 80 kelas) |
| `depth_enabled` | `false` *(standalone)* / `true` *(composed)* | Aktifkan ekstraksi jarak 3D dari depth map ZED; aman dimatikan atau *fallback* `CLEAR` bila depth tidak tersedia / `NaN`/`Inf` |
| `depth_topic` / `camera_info_topic` | `/zed/zed_node/depth/depth_registered` / `.../rgb/camera_info` | Topik depth map (`32FC1` meter / `16UC1` mm) dan intrinsik kamera |
| `depth_roi_ratio` / `depth_min_m` / `depth_max_m` | `0.30` / `0.3` / `20.0` | Rasio ROI tengah *bounding box* (30%) dan rentang jarak depth valid |
| `obstacle_stop_dist_m` / `obstacle_slow_dist_m` | `1.2` / `3.0` | Jarak ambang `STOP` (`speed_scale=0.0`) dan mulai melambat `SLOW` (meter) |
| `obstacle_classes` / `depth_timeout_sec` | `[0, 2, 3, 5, 7, 15, 16]` / `0.5` | Kelas target pemicu *slowing/stop* dan batas basi frame depth (detik) |

#### Contoh Cek Output Deteksi

Di terminal kedua (Laptop atau sesi `docker exec` di Jetson), pantau hasil deteksi secara langsung:

```bash
ros2 topic echo /perception/detections_json
```

Contoh format payload JSON yang diterbitkan:

```json
{"stamp":1733500123.456,"backend":"TensorRT 8.5.2 (GPU)","infer_ms":9.84,"fps":15.0,"obstacle":{"depth_available":true,"action":"SLOW","min_dist_m":2.10,"speed_scale":0.50},"counts":{"car":1,"person":1},"detections":[{"label":"person","class_id":0,"conf":0.892,"bbox_xyxy":[142,96,318,472],"depth_m":2.10,"pos_3d":[-0.42,0.11,2.10]},{"label":"car","class_id":2,"conf":0.831,"bbox_xyxy":[620,210,1180,590],"depth_m":6.45,"pos_3d":[1.85,0.20,6.45]}]}
```

Untuk memeriksa visualisasi *bounding box* jarak jauh dari Laptop tanpa mengaktifkan jendela GUI di Jetson:

```bash
ros2 run rqt_image_view rqt_image_view /perception/debug_image
```
