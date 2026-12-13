# `patrol_vision`

Package ROS 2 C++17 native untuk deteksi objek **YOLOv11s** dan fusi jarak 3D ringan (**Stereolabs ZED 2i / ZED 2** *zero-copy intra-process* maupun kamera **USB UVC** standar). Dirancang khusus untuk throughput tinggi (30 FPS) di **NVIDIA Jetson AGX Xavier** (Volta GPU, TensorRT 8.5.2 FP16) serta Laptop pengembang (`x86_64`, TensorRT 10.x / ONNX Runtime / OpenCV DNN).

---

## 1. Arsitektur Alur Data

```mermaid
flowchart LR
    ZED["ZED 2i / ZED 2 (640x360 BGR8 + Depth)<br/>atau USB UVC V4L2 (/dev/video*)"] --> PRE["Letterbox Pre-allocated<br/>640x384 (16:9) / 640x640 (1:1)<br/>+ Pinned Host Buffer"]
    PRE --> TRT["Inferensi YOLOv11s<br/>TensorRT FP16 -> ORT -> OpenCV DNN"]
    TRT --> NMS["Dynamic [1, 4+C, N] Decode<br/>+ Class-Aware NMS"]
    NMS --> DEPTH["30% Center-ROI Median Depth<br/>+ Zona STOP / SLOW / CLEAR"]
    DEPTH --> JSON["/perception/detections_json<br/>(std_msgs/String -> patrol_integrator)"]
    DEPTH --> SCALE["/perception/obstacle_speed_scale<br/>(std_msgs/Float32, 0.0..1.0)"]
    NMS -. "Lazy (jika ada subscriber)" .-> DBG["/perception/debug_image<br/>(sensor_msgs/Image)"]
```

- **Zero-Copy Intra-Process (`perception_zed2.launch.py`):** `zed_wrapper` dan `patrol_vision::YoloDetectorNode` berjalan dalam satu `component_container_isolated` (`use_intra_process_comms: true`).
- **Input Persegi Panjang `640x384` (16:9):** Mencocokkan resolusi ZED `640x360` dengan padding hanya 12 piksel atas/bawah (**hemat ~40% komputasi GPU & jumlah proposal `5040` vs `8400`** dibanding `640x640`), sekaligus tetap kompatibel otomatis dengan model statis `640x640`.
- **Fusi Kedalaman Tanpa Point Cloud (`< 0,1 ms`):** Mengambil median kedalaman pada 30% ROI tengah *bounding box* (tahan terhadap outlier latar belakang dan `NaN`/`Inf`).

---

## 2. Kontrak Topik ROS 2 & Parameter Utama

### Topik ROS 2

| Arah | Topik | Tipe Pesan | Keterangan |
| --- | --- | --- | --- |
| Sub *(mode ROS)* | `/zed/zed_node/rgb/color/rect/image` *(atau `/camera/image_raw`)* | `sensor_msgs/msg/Image` | Aktif saat `use_direct_camera:=false` (`SensorDataQoS`, `keep_last(1)`) |
| Sub *(mode Depth)* | `/zed/zed_node/depth/depth_registered`, `/zed/zed_node/rgb/color/rect/camera_info` | `Image` (`32FC1`/`16UC1`), `CameraInfo` | Aktif saat `depth_enabled:=true` (*zero-copy* `cv_bridge::toCvShare`) |
| **Pub** | `/perception/detections_json` | `std_msgs/msg/String` | Payload JSON deteksi 2D/3D + ringkasan `counts` & `obstacle` (dikonsumsi `patrol_integrator_node`) |
| **Pub** *(mode Depth)* | `/perception/obstacle_speed_scale` | `std_msgs/msg/Float32` | Skala kecepatan `0.0` (`STOP`) .. `1.0` (`CLEAR`) berdasarkan objek terdekat |
| **Pub** | `/perception/debug_image` | `sensor_msgs/msg/Image` | **Lazy rendering**: hanya digambar & dipublikasikan saat ada subscriber aktif |

### Parameter Penting

| Parameter | Default | Keterangan |
| --- | --- | --- |
| `model_path` | `""` *(auto)* | Otomatis mencari `models/yolo11s_640x384_fp16.engine` -> `yolo11s_fp16.engine` -> `.onnx` |
| `backend` | `auto` | `auto`, `tensorrt`, `onnxruntime`, atau `opencv` |
| `input_width` / `input_height` | `640` / `384` | Resolusi input (kelipatan 32); otomatis mengikuti dimensi statis metadata `.engine`/`.onnx` |
| `max_fps` | `30.0` | Batas laju inferensi maksimum (Hz), dilengkapi margin anti-aliasing jitter 30 Hz |
| `conf_thresh` / `iou_thresh` | `0.45` / `0.45` | Ambang *confidence* dan IoU NMS |
| `camera_model` *(zed2 launch)* | `zed2i` | Model kamera Stereolabs (`zed2i`, `zed2`, `zed`) |
| `use_direct_camera` | `false` *(zed2)* / `true` *(standby)* | `false`: topik ROS 2 zero-copy; `true`: V4L2/MJPEG langsung (`/dev/video*`) |
| `depth_enabled` | `true` *(zed2)* / `false` *(standby)* | Aktifkan ekstraksi jarak 3D median 30% center-ROI |
| `obstacle_stop_dist_m` / `obstacle_slow_dist_m` | `1.2` / `3.0` | Jarak `<= 1.2 m` -> `STOP` (`0.0`); `1.2..3.0 m` -> ramp linear `SLOW`; `>= 3.0 m` -> `CLEAR` (`1.0`) |
| `target_classes` / `obstacle_classes` | `[0,2,3,5,7,15,16]` / `[0,2,3,5,7]` | Filter ID kelas COCO (otomatis disesuaikan dengan jumlah kelas model) |

> **Catatan Penting Model 1 Kelas (`person`):** Jika menggunakan model custom yang hanya dilatih untuk 1 kelas (`{0: 'person'}`), node akan mencatat peringatan eksplisit saat startup karena `/perception/obstacle_speed_scale` **hanya merespons manusia** dan tidak mendeteksi rintangan statis/non-manusia (dinding, tiang, kendaraan). Gunakan model multi-kelas atau sensor jarak tambahan untuk penghindaran rintangan umum.

---

## 3. Panduan Cepat: Export, Build, & Run

### A. Export ONNX (`640x384`, `opset=13`) di Laptop
```bash
cd ~/patrol_ws
python3 -m venv .venv-yolo && source .venv-yolo/bin/activate
pip install -r requirements-yolo.txt

# Export persegi panjang 640x384 (16:9, optimal ZED 2i/2) dengan opset=13 (kompatibel TensorRT 8.5.2)
./scripts/export_yolo11s.sh onnx yolo11s.pt --res 640x384 --opset 13
# (Opsi opset=12 jika diperlukan: --opset 12 | Opsi persegi: --res 640x640)
deactivate
```

### B. Build & Compile TensorRT FP16 `.engine` di Jetson AGX Xavier
```bash
cd ~/patrol_ws
./scripts/run_zed_docker.sh check     # Verifikasi USB 3.0 SuperSpeed ZED 2i/2 & ruang disk
./scripts/run_zed_docker.sh perf      # Aktifkan MAXN (nvpmodel -m 0 + jetson_clocks)

# Compile engine FP16 lokal di host Jetson (otomatis memilih yolo11s_640x384.onnx)
./scripts/export_yolo11s.sh engine
./scripts/export_yolo11s.sh benchmark

# Build package patrol_vision (Release)
./scripts/run_zed_docker.sh colcon build --symlink-install \
  --packages-select patrol_vision --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### C. Menjalankan Node
```bash
# 1. Mode Utama: Stereolabs ZED 2i + TensorRT FP16 + Depth Fusion (Zero-Copy, 30 FPS)
./scripts/run_zed_docker.sh ros2 launch patrol_vision perception_zed2.launch.py \
  camera_model:=zed2i max_fps:=30.0 show_gui:=false

# (Untuk ZED 2 standar, tambahkan camera_model:=zed2)

# 2. Mode Standby: Kamera USB UVC (/dev/video0) atau Fallback UVC Lensa Kiri ZED
./scripts/run_docker.sh ros2 launch patrol_vision perception_standby.launch.py \
  camera_source:=/dev/video0 max_fps:=30.0 show_gui:=false
```

---

## 4. Target Performa & Dependensi

| Platform | Spesifikasi & Runtime | Resolusi Model | Waktu Inferensi GPU | Throughput Pipeline |
| --- | --- | --- | --- | --- |
| **Jetson AGX Xavier 32GB** | Volta GPU (`MAXN`), JetPack 5.1.x (L4T R35.4.1), CUDA 11.4, **TensorRT 8.5.2 FP16**, ZED SDK 5.2 (`NEURAL_LIGHT`) | **`640x384` FP16** | **~5–8 ms** (~8–13 ms pada `640x640`) | **25–30 FPS** stabil (terkunci laju kamera 30 Hz) |
| **Laptop (`x86_64` dGPU)** | Ubuntu 22.04/24.04, TensorRT 10.x FP16 / ONNX Runtime CUDA | `640x384` / `640x640` | **~2–6 ms** (dGPU) | **30 FPS** |

**Dependensi Build:** ROS 2 Humble / Jazzy (`rclcpp`, `rclcpp_components`, `sensor_msgs`, `std_msgs`, `cv_bridge`), OpenCV >= 4.5, serta opsional TensorRT (`libnvinfer-dev` + CUDA) dan/atau ONNX Runtime C++ (`/opt/onnxruntime`).
