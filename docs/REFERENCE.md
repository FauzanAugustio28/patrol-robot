# Referensi Teknis Lengkap (`patrol_ws`)

Dokumen referensi lengkap untuk kontrak topik/service/argumen ROS 2, integrasi GPS non-RTK & Dual 2D EKF, konfigurasi & mapping kontroler joystick, alur operasional detail Laptop/Jetson, serta pipeline deteksi objek `patrol_vision` (YOLOv11s + Stereolabs ZED 2i/2 & USB UVC).

- Ringkasan utama & quick start: [README.md](../README.md)
- Spesifikasi byte-level Integrator, `status_bits`, & Patrol FSM: [docs/integrator.md](integrator.md)
- Remote access headless Jetson via NoMachine: [docs/nomachine_setup.md](nomachine_setup.md)

---

## 1. Kontrak Topik ROS 2, Service, & Argumen `patrol.launch.py`

### A. Topik Low-Level (`patrol_bridge_node` ↔ `patrol_integrator_node`)

| Topik | Tipe Pesan | Publisher | Subscriber | Frekuensi & Peran |
| --- | --- | --- | --- | --- |
| `/odom` | `nav_msgs/msg/Odometry` | `patrol_bridge` | `patrol_integrator` | ~20 Hz — Odometri murni encoder (`dt` dari `tick_ms` STM32; TF `odom -> base_link` diterbitkan bridge hanya saat `use_integrator:=false` atau `use_ekf:=false`) |
| `/imu/data` | `sensor_msgs/msg/Imu` | `patrol_bridge` | `patrol_integrator` | ~20 Hz (saat `IMU_OK`) — Orientasi & gyro/akselerasi BNO08x + TF statis `base_link -> imu_link` |
| `/low_level/status` | `std_msgs/msg/String` (JSON) | `patrol_bridge` | `patrol_integrator` | ~20 Hz — Status hardware MCU (`seq`, `tick_ms`, `mode`, `flags`, `status_bits`, `cnt_bumper`, `cnt_stall`, `imu_ok`, `cmd_active`, `link_up`, `diag`, `acs_ok`, `tilt`, `impact`, `hold`, `pwm_l`, `pwm_r`, `rpm_l`, `rpm_r`, `vx`, `yaw_rate_dps`, `batt_0v2`, `estop_hw`, `watchdog`) |
| `/low_level/fault_bits` | `std_msgs/msg/UInt16` | `patrol_bridge` | Monitor / diagnostik | ~20 Hz — Bitmask 16-bit fault hardware MCU (`STATUS_ESTOP`, `STATUS_BUMPER`, `STATUS_STALL`, `STATUS_BATT_LOW`, `STATUS_BATT_CRITICAL`, `STATUS_IMU_FAULT`, `STATUS_MOTOR_FAULT`) |
| `/low_level/battery_v` | `std_msgs/msg/Float32` | `patrol_bridge` (bila `batt_0v2 > 0`) / BMS eksternal | `patrol_integrator` | ~20 Hz / opsional — Tegangan baterai (V) untuk `batt_0v2`, `BATT_LOW`, & `BATT_CRITICAL` |
| `/low_level/cmd_vel` | `geometry_msgs/msg/Twist` | `patrol_integrator` | `patrol_bridge` *(saat `use_integrator:=true`)* | 20 Hz (`loop_hz` integrator), diteruskan bridge ke STM32 pada 50 Hz |
| `/low_level/estop` | `std_msgs/msg/Bool` | `patrol_integrator` | `patrol_bridge` | On-change + refresh 10 Hz — Sinyal E-STOP *latched* untuk mengunci `v=0, w=0` & `BTN_ESTOP` |
| `/low_level/cmd` | `std_msgs/msg/String` | `patrol_integrator` | `patrol_bridge` | On-event — Perintah diskrit MCU (`MANUAL`, `AUTO`, `DIAG:<0..8>`, `RESET`) |
| `/wheel_rpm`, `/patrol/current`, `/patrol/flags`, `/patrol/mode` | `Float32MultiArray`, `UInt8` | `patrol_bridge` | Monitor / diagnostik | ~20 Hz — RPM 4 roda (`FL, RL, FR, RR`), arus ACS758 (saat `ACS_OK`), flag 8-bit, & mode firmware (`0=MANUAL`, `1=AUTO`) |
| `/patrol/diag` | `std_msgs/msg/UInt8` | Operator / uji | `patrol_bridge` | On-event — Uji satu kanal PWM fisik (`1..8` selama pulsa 300 ms; ditolak saat E-STOP aktif atau `ARR+1 != PWM_MAX`) |

### B. Topik Integrator, Komunikasi GCS, & Service

| Interface | Nama | Tipe | Peran |
| --- | --- | --- | --- |
| Sub (`integrator` / `bridge`) | `/cmd_vel` | `geometry_msgs/msg/Twist` | Masukan kecepatan otonom/remote (bebas *topic loop* karena arbiter menulis ke `/low_level/cmd_vel`) |
| Sub (`integrator`) | `/gps/fix`, `/gps/hdop`, `/gps/satellites` | `NavSatFix`, `Float32`, `Int32` | Masukan GPS non-RTK (1–10 Hz) untuk fusi Dual 2D EKF, offset `dlat`/`dlon`, `hacc`, `sat_fix`, & geofence |
| Sub (`integrator`) | `/robot/heading` | `std_msgs/msg/Float64` | Heading eksternal opsional saat IMU tidak tersedia |
| Sub (`integrator`) | `/perception/detections_json` | `std_msgs/msg/String` | Payload JSON deteksi YOLOv11s (`patrol_vision`) untuk `persons_now`, `cnt_person`, `PERSON_ALARM`, & `CAM_FAULT` |
| Pub (`integrator`) | `/odometry/filtered`, `/odometry/gps` | `nav_msgs/msg/Odometry` | Pose & twist Dual 2D EKF (20 Hz + TF `map -> odom -> base_link`) serta posisi GPS ENU saat fix masuk |
| Pub (`integrator`) | `/integrator/state` | `std_msgs/msg/String` (JSON) | 20 Hz — State tunggal terpadu (`timestamp`, `running`, `ver`, `robot_id`, `seq`, `fsm_state`, `fsm_reason`, `status_bits`, `cnt_*`, `persons_now`, `dlat`, `dlon`, `hacc_cm`, `sats`, `fix_type`, `vx_cms`, `yaw_rate_dps`, `heading_cdeg`, `pitch_cdeg`, `roll_cdeg`, `batt_0v2`, `batt_v`, `cmd_source`, `estop`, `mcu_fresh`, `localization_mode`, `pose_x`, `pose_y`) |
| Pub (`integrator`) | `/integrator/heading_deg` | `std_msgs/msg/Float64` | 20 Hz — Heading kompas terfusi `[0, 360)` derajat (0° = Utara CW) |
| Pub (`integrator`) -> Sub (`bridge`) | `/comm/telemetry_raw` | `std_msgs/msg/UInt8MultiArray` | 20 Hz — Frame biner kompak **40 byte** ber-CRC16; diteruskan bridge ke GCS UDP `gcs_telem_port` bila `comm_enabled:=true` |
| Pub (`integrator`) | `/comm/telemetry_json` | `std_msgs/msg/String` (*lazy*) | 20 Hz (hanya saat ada subscriber) — Salinan JSON state telemetri |
| Pub (`bridge` / operator) -> Sub (`integrator`) | `/comm/cmd` | `std_msgs/msg/String` | Perintah teks (`ESTOP`, `CLEAR_ESTOP`/`RESET_ESTOP`, `MANUAL`, `AUTO`, `DIAG:<0..8>`, `RESET`, `RESET_COUNTERS`) |
| Service (`bridge`) | `/patrol/set_manual`, `/patrol/set_auto` | `std_srvs/srv/Trigger` | Mengirim pulsa `BTN_MANUAL` / `BTN_AUTO` (300 ms) ke STM32 |
| Service (`integrator`) | `/patrol/set_estop`, `/patrol/clear_estop` | `std_srvs/srv/Trigger` | Mengaktifkan atau mereset *latched* E-STOP (reset wajib tombol E-STOP lepas & stik di tengah) |

### C. Argumen Default `patrol.launch.py`

- **Bridge & Jaringan:** `stm_ip:=192.168.0.50`, `cmd_vel_timeout:=0.5`, `wheel_radius:=0.05`, `track_width:=0.30`, `rpm_target:=100.0`, `imu_yaw_offset_deg:=0.0`, `comm_enabled:=false`, `gcs_ip:=""`, `gcs_telem_port:=5010`, `gcs_cmd_port:=5011`.
- **Integrator & Joystick:** `use_integrator:=true`, `use_ekf:=true`, `joystick_enabled:=true`, `manual_dev:=auto`, `manual_x:=0`, `manual_y:=1`, `btn_deadman:=4`, `btn_manual:=5`, `btn_turbo:=6`, `btn_auto:=7`, `btn_slow:=0`, `btn_estop:=2`, `btn_estop_reset:=9`, `require_deadman:=true`, `deadzone:=0.12`, `invert_x:=true`, `invert_y:=true`, `joy_disconnect_hold_sec:=1.0`, `protocol_version:=1`, `robot_id:=1`, `telemetry_hz:=10.0`, `mcu_timeout_sec:=0.5`, `cam_timeout_sec:=3.0`, `person_cooldown_sec:=5.0`, `batt_low_v:=21.6`, `batt_critical_v:=19.8`, `geofence_radius_m:=0.0`, `ref_lat:=""`, `ref_lon:=""`, `max_hdop:=5.0`.
- **Driver Serial GPS Opsional:** `use_gps_driver:=false`, `gps_port:=/dev/ttyACM0`, `gps_baudrate:=9600`, `gps_min_satellites:=6`.

---

## 2. Kontrak Integrasi GPS Non-RTK & Dual 2D EKF

Dirancang untuk modul GPS non-RTK berakurasi nominal **2–5 m** yang rentan *multipath* dan *drift* stasioner:

- **`/gps/fix` (`sensor_msgs/msg/NavSatFix`):** `status.status >= 0` (`STATUS_FIX`), koordinat WGS84 valid (bukan `NaN`/Null Island `(0,0)`), `position_covariance_type = 0` bila memakai `/gps/hdop` atau `1`/`2` dengan variansi Timur `[0]` & Utara `[4]` ($\text{m}^2$).
- **`/gps/hdop` (`std_msgs/msg/Float32`):** nilai HDOP `> 0.0` dan `<= max_hdop` (default `5.0`), dipetakan ke deviasi standar EKF $\sigma = \max(\text{gps\_min\_std\_m}, \text{HDOP} \times \text{gps\_hdop\_scale\_m})$ dengan default `gps_min_std_m = 1.5` m dan `gps_hdop_scale_m = 1.5` m.
- **Dual 2D EKF Bebas *Double-Counting* (`REP-105`):** `ekf_odom` hanya memfusi twist encoder (`/odom`) + `gyro_z` IMU (`/imu/data`) untuk kontinuitas lokal `odom -> base_link`; `ekf_map` memfusi yaw absolut magnetometer terdekorrelasi (`imu_yaw_decorr_scale = 2.5`), posisi GPS ENU, dan bias GPS COG untuk `map -> odom` & `/odometry/filtered`.
- **Proteksi *Multipath* & *Blackout*:** *2-DOF Mahalanobis $\chi^2$ gate* (`gps_mahalanobis_gate = 16.0`, $\approx 4\sigma$) menolak lonjakan tunggal; *clustered blackout resync* (`gps_resync_rejects = 5`) memulihkan posisi setelah sinyal hilang.
- **Adaptive GPS Covariance Inflation:** saat inovasi $d^2 > \text{gps\_adaptive\_d2\_ref}$ (`2.0`) namun di bawah *hard gate*, variansi GPS diinflasikan pada rentang `[1.0, 25.0]` (`gps_adaptive_gain = 1.0`).
- **Zero-Velocity GPS Freeze (ZUPT):** saat diam (`|vx| < 0.03` m/s dan `|wz| < 0.03` rad/s selama `0.8` s), fusi GPS dibekukan dan `q_xy` dinolkan agar `map -> odom` tidak bergeser; aktif kembali setelah melewati ambang keluar (`0.06` m/s atau `0.06` rad/s selama `0.2` s).
- **Multi-Fix Datum Averaging:** mengumpulkan `datum_avg_samples = 8` sampel awal (`hdop <= 3.0`, `satellites >= 6`) untuk mengunci origin ENU, dengan fallback rata-rata sampel valid setelah `datum_avg_timeout_sec = 15.0` s.
- **Fusi Heading GPS COG:** *Course-Over-Ground* (`atan2(dy, dx)`) hanya dipakai saat maju lurus (`vx > 0.6` m/s, `|wz| < 0.1` rad/s, `hdop <= 2.5`, `sats >= 6`, perpindahan `>= 1.5` m) untuk mengestimasi & mengoreksi bias *hard/soft-iron* magnetometer BNO08x (`cog_bias_alpha = 0.2`, maks `0.52` rad).
- **Driver Serial GPS Bawaan (`patrol_gps_driver_node`):** parser C++17 tanpa dependensi eksternal untuk **NMEA-0183 (`GGA`/`GSA`)** dan **u-blox `UBX-NAV-PVT`** via POSIX `termios` dengan auto-reconnect (`use_gps_driver:=true gps_port:=/dev/ttyACM0 gps_baudrate:=9600`).

---

## 3. Konfigurasi & Mapping Kontroler Joystick (USB & Bluetooth)

`patrol_bridge::JoystickIntegrator` membaca `/dev/input/js*` secara non-blocking (`manual_dev:=auto` memindai `js0..js15` dengan hotplug & auto-reconnect 1 Hz).

### A. Setup Koneksi Wired USB & Wireless Bluetooth
- **Hak akses perangkat (sekali di host Linux):** `sudo usermod -aG input,dialout,plugdev "$USER"` lalu login ulang. Di Docker, `./scripts/run_docker.sh` sudah meneruskan `/dev/input` beserta `--device-cgroup-rule='c 13:* rmw'`.
- **Verifikasi indeks axis & tombol:** `ls -l /dev/input/js*` dan `jstest /dev/input/js0`.
- **Pairing Bluetooth (di OS host, bukan di dalam Docker):**
  ```bash
  bluetoothctl
  power on
  agent on
  default-agent
  scan on
  pair <MAC>
  trust <MAC>     # wajib agar auto-reconnect saat kontroler menyala kembali
  connect <MAC>
  scan off
  quit
  ```

### B. Mapping Default & Contoh Override Launch
- **Default (DualShock / F710 DirectInput):**
  - Axis: `manual_x:=0` (steering, `invert_x:=true`), `manual_y:=1` (throttle, `invert_y:=true`), `deadzone:=0.12`.
  - Tombol: `btn_deadman:=4` (**L1**, wajib ditahan bila `require_deadman:=true`), `btn_manual:=5` (**R1**), `btn_turbo:=6` (**L2**), `btn_auto:=7` (**R2**), `btn_slow:=0` (**Square/A**), `btn_estop:=2` (**Circle/B**), `btn_estop_reset:=9` (**Options/Start**).
  - Skala kecepatan di sisi ROS (`JoystickIntegrator`): slow `0.35`, normal `0.70`, turbo `1.00`. *(Catatan: bila `MANUAL_FIXED_SPEED = 1` pada `config.h` firmware STM32, input di atas `MANUAL_DEADZONE` pada firmware dinormalisasi sehingga roda tercepat selalu berputar pada `RPM_TARGET`; ubah `MANUAL_FIXED_SPEED` ke `0` bila ingin respons kecepatan proporsional penuh terhadap stik & skala slow/normal/turbo).*
- **Contoh override saat nomor tombol mode Bluetooth berbeda:**
  ```bash
  ros2 launch patrol_bridge patrol.launch.py \
    manual_dev:=auto btn_deadman:=6 btn_manual:=4 btn_auto:=5 deadzone:=0.15
  ```

### C. Priority Arbiter, Latched E-STOP, & Anti-Runaway
- **Urutan prioritas:** `E-STOP` > `Disconnect Failsafe Hold (1,0 s)` > `Joystick Lokal (Deadman)` > `ROS /cmd_vel`.
- **Latched E-STOP:** tombol `btn_estop` (`2`), service `/patrol/set_estop`, atau `/comm/cmd ESTOP` mengunci kecepatan `0`, menyalakan `BTN_ESTOP`/`STATUS_ESTOP`, dan meminta mode `MANUAL`. Reset via `btn_estop_reset` (`9`) atau `/patrol/clear_estop` hanya berhasil jika tombol E-STOP sudah dilepas dan stik berada di zona tengah.
- **Disconnect Failsafe:** saat `POLLHUP`/`ENODEV` terdeteksi, kecepatan dikunci `0.0` selama `joy_disconnect_hold_sec` (`1.0` s) sambil mengirim `BTN_MANUAL`.

---

## 4. Panduan Operasional Lengkap: Laptop, Jetson Docker, & Firmware STM32

### A. Jaringan Host ↔ STM32 W5500
- Host wajib memakai IP `192.168.0.28/24` (`PC_IP` di `firmware/PatrolSTM/Core/Inc/config.h`) dan STM32 di `192.168.0.50/24` (`NET_IP`).
- Gunakan skrip NetworkManager agar tidak mengambil *default route* Wi-Fi/internet/NoMachine:
  ```bash
  nmcli device status
  sudo ./scripts/setup_stm32_net.sh <iface>   # mis. eth0 di Jetson atau enp3s0 di Laptop
  ping -c 2 192.168.0.50
  ```

### B. Mode Peluncuran `patrol_bridge`
```bash
# 1. Mode penuh (Bridge 50 Hz + Unified Integrator 20 Hz: Dual EKF + Joystick + Perception + FSM):
ros2 launch patrol_bridge patrol.launch.py

# 2. Mode manual + telemetri ringan tanpa EKF:
ros2 launch patrol_bridge patrol.launch.py use_ekf:=false

# 3. Mode bridge murni (tanpa patrol_integrator_node; langsung membaca /cmd_vel & terbitkan TF odom->base_link):
ros2 launch patrol_bridge patrol.launch.py use_integrator:=false
```

### C. Operasional Harian & Sinkronisasi Jetson AGX Xavier
- **Masuk kontainer runtime ringan (`patrol-ros2:humble`):** `./scripts/run_docker.sh` (otomatis me-`source` ROS 2 Humble & `/patrol_ws/install/setup.bash`).
- **Terminal monitoring kedua di Jetson:** `docker ps` lalu `docker exec -it <CONTAINER_ID> bash`.
- **Sinkronisasi kode offline via USB-C (`192.168.55.1`):**
  ```bash
  rsync -avz ~/patrol_ws/src/ <jetson_user>@192.168.55.1:~/patrol_ws/src/
  # Di host Jetson:
  cd ~/patrol_ws && ./scripts/run_docker.sh colcon build --symlink-install --packages-select patrol_bridge
  ```
- **Prosedur mematikan Jetson dengan aman:** `Ctrl+C` pada `ros2 launch` -> `exit` dari Docker -> `sudo shutdown now` (tunggu lampu daya mati sebelum melepas baterai LiPo).

### D. Build & Flash Firmware STM32 (`firmware/PatrolSTM`)
- **STM32CubeIDE (Laptop `x86_64`):** gunakan direktori *workspace* di luar repositori (mis. `~/STM32CubeIDE/workspace_patrol`) agar `.metadata/` tidak mengotori repo, lalu **File -> Open Projects from File System... -> `~/patrol_ws/firmware/PatrolSTM`**, klik **Build Project** (`Debug/Patrol.elf`), dan **Run / Debug** lewat ST-Link.
- **Headless CLI (`st-flash` di Laptop / Jetson):**
  ```bash
  arm-none-eabi-objcopy -O binary ~/patrol_ws/firmware/PatrolSTM/Debug/Patrol.elf ~/Patrol.bin
  st-flash write ~/Patrol.bin 0x08000000
  ```

---

## 5. Deteksi Objek `patrol_vision` (YOLOv11s, Stereolabs ZED 2i/2 & USB UVC)

Package C++17 native (`src/patrol_vision`, lihat juga [src/patrol_vision/README.md](../src/patrol_vision/README.md)) dengan backend otomatis **TensorRT FP16 → ONNX Runtime → OpenCV DNN**, input persegi panjang **`640×384`** (16:9, cocok dengan ZED `640×360` BGR8 tanpa resize berlebih, hemat ~40% komputasi GPU dibanding `640×640`), serta ekstraksi jarak 3D *median center-ROI 30%* (`< 0,1 ms`) tanpa point cloud.

### A. Export Model `.onnx` (Sekali di Laptop) & Compile `.engine` TensorRT Lokal
File bobot (`*.pt`, `*.onnx`, `*.engine`) diabaikan `.gitignore` dan disimpan lokal di `models/`. Engine TensorRT wajib dikompilasi lokal pada GPU target masing-masing:
```bash
# 1. Di Laptop (offline export .pt -> .onnx, opset 13 kompatibel TensorRT 8.5.2 Jetson):
cd ~/patrol_ws
python3 -m venv .venv-yolo && source .venv-yolo/bin/activate
pip install --upgrade pip && pip install -r requirements-yolo.txt
./scripts/export_yolo11s.sh onnx yolo11s.pt --res 640x384 --opset 13
deactivate

# 2. Di mesin target (Laptop dGPU atau host Jetson setelah scp models/yolo11s_640x384.onnx):
sudo nvpmodel -m 0 && sudo jetson_clocks    # khusus Jetson AGX Xavier
./scripts/export_yolo11s.sh engine
./scripts/export_yolo11s.sh benchmark
```

### B. Menjalankan Kamera Stereolabs ZED 2i / ZED 2 (Zero-Copy Intra-Process)
`perception_zed2.launch.py` memuat `zed_wrapper` dan `patrol_vision::YoloDetectorNode` dalam satu `component_container_isolated` (`use_intra_process_comms: true`) memakai profil hemat GPU `src/patrol_vision/config/zed2_patrol.yaml` (`HD720 -> 640×360`, `enable_24bit_output: true`, `NEURAL_LIGHT`, TF & point cloud ZED dimatikan):
```bash
cd ~/patrol_ws
./scripts/run_zed_docker.sh check           # pastikan ZED 2i (2b03:f880) / ZED 2 (2b03:f780) di USB 3.0 (5000M)
./scripts/run_zed_docker.sh build           # sekali saat setup awal
./scripts/run_zed_docker.sh clean           # opsional: bersihkan cache build Docker di eMMC 28 GB
./scripts/run_zed_docker.sh colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
./scripts/run_zed_docker.sh ros2 launch patrol_vision perception_zed2.launch.py \
  camera_model:=zed2i max_fps:=30.0 show_gui:=false
```

### C. Menjalankan Kamera USB UVC / Fallback Stereo Left (`perception_standby.launch.py`)
```bash
# Kamera USB UVC standar (/dev/video0) — native Laptop atau via ./scripts/run_docker.sh di Jetson:
ros2 launch patrol_vision perception_standby.launch.py camera_source:=/dev/video0 max_fps:=30.0 show_gui:=false

# Fallback UVC lensa kiri ZED 2i/2 tanpa ZED SDK:
ros2 launch patrol_vision perception_standby.launch.py \
  camera_source:=/dev/video0 camera_width:=2560 camera_height:=720 stereo_left:=true
```

### D. Topik & Parameter Kunci `patrol_vision`
- **Topik:**
  - Input (saat `use_direct_camera:=false`): `/zed/zed_node/rgb/color/rect/image`, serta `/zed/zed_node/depth/depth_registered` & `.../camera_info` bila `depth_enabled:=true`.
  - Output: `/perception/detections_json` (`std_msgs/msg/String`), `/perception/obstacle_speed_scale` (`std_msgs/msg/Float32`, `0.0` STOP pada `<= 1.2 m` .. `1.0` CLEAR pada `>= 3.0 m`), dan `/perception/debug_image` (`sensor_msgs/msg/Image`, *lazy rendering* hanya bila ada subscriber).
- **Parameter utama:** `model_path` (`""` auto), `backend` (`auto`/`tensorrt`/`onnxruntime`/`opencv`), `input_width:=640`, `input_height:=384`, `conf_thresh:=0.45`, `iou_thresh:=0.45`, `max_fps:=30.0`, `camera_model:=zed2i`, `depth_enabled` (`true` di ZED, `false` di standby), `obstacle_stop_dist_m:=1.2`, `obstacle_slow_dist_m:=3.0`, `target_classes:=[0,2,3,5,7,15,16]`, `obstacle_classes:=[0,2,3,5,7]`.
- **Contoh payload `/perception/detections_json`:**
  ```json
  {"stamp":1733500123.456,"backend":"TensorRT 8.5.2 (GPU FP16)","infer_ms":6.12,"fps":30.0,"frame_width":640,"frame_height":360,"counts":{"person":1},"detections":[{"class_id":0,"label":"person","confidence":0.892,"x1":142,"y1":76,"x2":318,"y2":352,"x_center":230,"y_center":214,"width":176,"height":276}]}
  ```
