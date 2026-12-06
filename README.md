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
| Sub opsional (`integrator`) | `/gps/fix`, `/gps/hdop`, `/robot/heading` | `NavSatFix`, `Float32`, `Float64` | Plug-and-play GPS (aman bila belum tersedia, tanpa error/spam log) |

**Argumen `patrol.launch.py`:** `stm_ip:=192.168.0.50`, `manual_dev:=auto` (atau `/dev/input/js0`), `manual_x:=0`, `manual_y:=1`, `btn_manual:=5`, `btn_auto:=7`, `deadzone:=0.12`, `invert_x:=true`, `invert_y:=true`, `wheel_radius:=0.05`, `track_width:=0.30`, `rpm_target:=100.0`, `use_integrator:=true`, `imu_yaw_offset_deg:=0.0`, `max_hdop:=5.0`.

---

## 2. Diagram Arsitektur & Kontrak GPS Plug-and-Play

```mermaid
flowchart LR
    JS["/dev/input/js*<br/>(USB / Bluetooth Hotplug)"] --> TELEOP["patrol_teleop_node"]
    TELEOP -->|"/cmd_vel<br/>srv: set_manual / set_auto"| BRIDGE["patrol_bridge_node<br/>(50 Hz loop)"]
    BRIDGE -->|"UDP 5000<br/>CmdPacket (10 B)"| STM["STM32F407 + W5500<br/>192.168.0.50"]
    STM -->|"UDP 5001<br/>TelemPacket (54 B)"| BRIDGE

    BRIDGE -->|"/imu/data, /odom<br/>TF statis base_link->imu_link"| INT["patrol_integrator_node<br/>(Dual 2D EKF: Local + Global)"]
    GPS["GPS Firmware / Bridge<br/>(plug-and-play)"] -.->|"/gps/fix, /gps/hdop"| INT
    INT --> OUT["/odometry/filtered, /odometry/gps<br/>TF map->odom->base_link<br/>/integrator/state, /integrator/heading_deg"]
```

- **Dual 2D EKF (C++17 murni tanpa dependensi eksternal):** `ekf_odom` memfusi kecepatan encoder (`/odom.twist`) + gyro Z & yaw magnetometer (`/imu/data`) untuk TF `odom -> base_link` yang halus; `ekf_map` menambahkan fusi posisi GPS ENU untuk `/odometry/filtered` dan TF `map -> odom`. Tanpa GPS, `map -> odom` bernilai identitas (`LOCAL_EKF`). Saat GPS valid pertama masuk, datum ENU terkunci otomatis di pose EKF saat itu (*zero-jump*) dan berpindah ke `GLOBAL_EKF` (`OK`).
- **Kontrak Integrasi GPS Plug-and-Play** (siap dipakai tanpa ubah kode Integrator):
  - `/gps/fix` (`sensor_msgs/msg/NavSatFix`): `status.status >= 0` (`STATUS_FIX`), `latitude` & `longitude` WGS84 derajat desimal valid (bukan `NaN`/Null Island `(0,0)`), `position_covariance_type = 0` jika memakai `/gps/hdop` (atau `1`/`2` dengan variansi Timur `[0]` & Utara `[4]` dalam $\text{m}^2$ sebagai *fallback*).
  - `/gps/hdop` (`std_msgs/msg/Float32`): `data` nilai HDOP tanpa satuan (`> 0.0` dan `<= max_hdop`, default `5.0`), otomatis dipetakan ke kovariansi EKF $\sigma = \max(0.5,\; \text{HDOP} \times 1.5)\text{ m}$.

---

## 3. Struktur Direktori

```text
patrol_ws/
├── .vscode/                  # Konfigurasi portabel VS Code (ekstensi, IntelliSense, task build)
├── docker/
│   └── Dockerfile            # Image minimal ros:humble-ros-base (arm64 & amd64)
├── docs/
│   └── nomachine_setup.md    # Panduan Remote Access NoMachine (headless) & alur kerja patrol_ws
├── models/
│   └── .gitkeep              # Penyimpanan lokal bobot YOLOv11s (.pt / .onnx / .engine, git-ignored)
├── scripts/
│   ├── export_yolo11s.sh     # Export ONNX (Laptop) & compile/benchmark TensorRT FP16 (Jetson)
│   ├── run_docker.sh         # Build & jalankan kontainer (host net, hotplug /dev/input, bridge GPU Jetson)
│   ├── setup_stm32_net.sh    # Set IP statis 192.168.0.28/24 (never-default yes)
│   └── yolo11s_detect.py     # Detektor objek standby YOLOv11s (on-demand, auto CUDA FP16 / CPU)
├── src/
│   ├── patrol_bridge/        # Node bridge UDP <-> ROS 2, integrator, & launch file
│   └── patrol_teleop/        # Node pembaca joystick Linux hotplug-safe -> /cmd_vel
├── firmware/
│   ├── COLCON_IGNORE         # Agar colcon build selalu mengabaikan folder firmware
│   └── PatrolSTM/            # Proyek STM32CubeIDE (STM32F407VGTX + W5500)
├── requirements-yolo.txt     # Dependensi Python minimal YOLOv11s (khusus Laptop)
├── .gitattributes            # Tandai Drivers/ & Middlewares/ STM32 sebagai vendored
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
     *(Ganti `<nama_paket>` dengan `patrol_bridge` atau `patrol_teleop`; hilangkan `--packages-select ...` bila keduanya berubah.)*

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

## 8. Object Detection (YOLOv11s)

Object detection is designed as a **standby, on-demand module** that activates only when a camera is attached, keeping core locomotion (`patrol_bridge`, `patrol_teleop`) decoupled and the Jetson's 28 GB eMMC lean.

### Deployment Architecture

| Environment | Model Format | Inference Backend | Target Latency (640×640) | Use Case |
| :--- | :--- | :--- | :--- | :--- |
| **Laptop / Workstation** | `yolo11s.pt` / `.onnx` | PyTorch (CUDA FP16 / CPU) via `ultralytics` | ~4–15 ms (dGPU) / ~60–120 ms (CPU) | Rapid prototyping, training, webcam / video validation |
| **Jetson AGX Xavier** | `yolo11s_fp16.engine` | TensorRT 8.5.2 FP16 (native host libs mounted into Docker) | **8–13 ms** (`30W ALL` / `MAXN`) | Production robot perception without PyTorch overhead |

> **Why no PyTorch inside Jetson Docker?**
> Installing PyTorch + Ultralytics inside `patrol-ros2:humble` consumes ~4–6 GB of eMMC and adds Python runtime overhead. Instead, the Jetson host provides minimal CUDA 11.4, cuDNN 8.6, and TensorRT 8.5.2 libraries mounted read-only (`/usr/local/cuda-11.4`, `/opt/trt-lib`, `/opt/trt-include`) via `scripts/run_docker.sh`. Model weights (`*.pt`, `*.onnx`, `*.engine`) are git-ignored and stored locally under `models/`.

---

### Option A — Setup & Run on Laptop (Quick Test / Development)

**1. Install minimal Python dependencies** (use a virtual environment):
```bash
python3 -m venv .venv-yolo && source .venv-yolo/bin/activate
pip install --upgrade pip
pip install -r requirements-yolo.txt
```

**2. Run standby detection** (auto-selects CUDA FP16 if available, falls back to CPU):
```bash
# Default USB webcam (index 0)
python3 scripts/yolo11s_detect.py --source 0

# Stereolabs ZED camera via raw UVC (crops left stereo frame, no ZED SDK needed)
python3 scripts/yolo11s_detect.py --source 0 --stereo-left

# Headless mode (SSH / no display — logs detections at 1 Hz)
python3 scripts/yolo11s_detect.py --source 0 --headless

# Offline test with a video file
python3 scripts/yolo11s_detect.py --source /path/to/sample.mp4
```

**Key CLI Options:**

| Flag | Default | Description |
| :--- | :--- | :--- |
| `--model` | `yolo11s.pt` | Path to `.pt` or `.onnx` weights (auto-downloads `yolo11s.pt` on first run) |
| `--source` | `0` | Camera index (`0`), `/dev/videoX`, RTSP URL, or video path |
| `--imgsz` | `640` | Inference input size |
| `--conf` / `--iou` | `0.45` / `0.45` | Confidence and NMS IoU thresholds |
| `--device` | auto | Force `0` (CUDA GPU) or `cpu` |
| `--stereo-left` | off | Crop left half of side-by-side stereo UVC streams (ZED cameras) |
| `--headless` | auto | Disable OpenCV GUI (auto-enabled if `$DISPLAY` is unset) |

Press `q` (GUI mode) or `Ctrl+C` (headless mode) to stop cleanly.

---

### Option B — Setup & Compile on Jetson AGX Xavier (TensorRT 8.5.2 FP16)

**Host Prerequisites (L4T R35.4.1 / JetPack 5.1.2):**
* Minimal host runtime installed: `cuda-cudart-11-4`, `libcublas-11-4`, `libcudnn8`, `libnvinfer8`, `libnvinfer-plugin8`, `libnvinfer-dev`, `libnvinfer-bin`, `libcudla-11-4`, and `nvidia-docker2`.
* Isolated host GPU bridge mounted automatically by `scripts/run_docker.sh` (`/usr/local/cuda-11.4`, `/opt/trt-include`, `/opt/trt-lib`).

**1. Export static ONNX on Laptop** (`opset=12` for TensorRT 8.5.2 compatibility):
```bash
./scripts/export_yolo11s.sh onnx yolo11s.pt
scp models/yolo11s.onnx patrol@192.168.55.1:~/patrol_ws/models/
```

**2. Build TensorRT FP16 engine on Jetson host** (one-time build, ~2–5 min):
```bash
# Lock power mode & clocks so TensorRT profiles peak kernels
sudo nvpmodel -m 0
sudo jetson_clocks

./scripts/export_yolo11s.sh engine
```

**3. Verify GPU inference latency (no camera required):**
```bash
./scripts/export_yolo11s.sh benchmark
```
Expected median **GPU Compute Time**: **8–13 ms** (~75–120 FPS peak). During patrol operation, throttle perception to **15–20 Hz** so >75% GPU headroom remains available for ZED depth and navigation.

**4. Verify Docker GPU & TensorRT access inside `patrol-ros2:humble`:**
```bash
./scripts/run_docker.sh bash -c \
  "ls /dev/nvhost-gpu /opt/trt-include/NvInfer.h /opt/trt-lib/libnvinfer.so.8 && \
   (ldd /opt/trt-lib/libnvinfer.so.8 | grep 'not found' || echo 'OK: TensorRT ready in Docker')"
```

> **Note on `.engine` portability:** TensorRT engines are hardware- and version-specific. Always compile `yolo11s_fp16.engine` directly on the target Jetson AGX Xavier, and never run raw `trtexec` engines through the `ultralytics` Python wrapper (use a C++ TensorRT / ROS 2 perception node for `trtexec` engines).
