# Panduan Remote Access NVIDIA Jetson dengan NoMachine & Alur Kerja `patrol_ws`

Panduan menghubungkan Laptop Linux (`amd64`) ke **NVIDIA Jetson AGX Xavier** (L4T 35.4.1 / Ubuntu 20.04 `arm64`) menggunakan **NoMachine**, lengkap dengan konfigurasi *headless* (tanpa monitor HDMI) serta alur kerja sinkronisasi, build, eksekusi, dan pemantauan GUI ROS 2 untuk workspace `patrol_ws`.

> **Referensi Terkait:** Untuk setup awal Docker, jaringan STM32 (`192.168.0.28/24` <-> `192.168.0.50`), kontroler joystick, dan spesifikasi topik ROS 2, lihat [README.md](../README.md).

---

## 1. Prasyarat & Topologi Koneksi

Pilih salah satu jalur koneksi antara Laptop Linux dan NVIDIA Jetson:

| Mode Koneksi | Media Fisik | Alamat Host Jetson | Keunggulan & Catatan |
| --- | --- | --- | --- |
| **USB Device Mode** | Kabel USB-C ke port USB-C Device/Flashing Jetson | `192.168.55.1` (default L4T `l4tbr0`) | *Plug-and-play* tanpa router/Wi-Fi; Laptop otomatis mendapat IP `192.168.55.100`; ideal di lapangan |
| **LAN / Wi-Fi** | Satu router / hotspot / switch yang sama | `<jetson_ip>` (cek via `hostname -I`) | Bebas kabel saat uji gerak robot; pastikan Laptop dan Jetson berada di subnet yang sama |

```mermaid
flowchart LR
    LAP["Laptop Linux (amd64)<br/>NoMachine Client"] -->|"NX / TCP 4000<br/>USB: 192.168.55.1<br/>atau LAN/Wi-Fi: &lt;jetson_ip&gt;"| JET["NVIDIA Jetson (arm64)<br/>NoMachine Server + Docker<br/>patrol-ros2:humble"]
    JET -->|"eth0: 192.168.0.28/24<br/>UDP 5000 / 5001"| STM["STM32F407 + W5500<br/>192.168.0.50"]
```

### Prasyarat Awal

1. **Akses SSH aktif** di Jetson untuk instalasi awal dan konfigurasi *headless*:
   ```bash
   # Uji koneksi dari Laptop (ganti 192.168.55.1 dengan <jetson_ip> jika lewat Wi-Fi/LAN)
   ssh <jetson_user>@192.168.55.1
   ```
2. **Port NoMachine (NX / TCP `4000`) terbuka** di firewall Jetson (jika `ufw` aktif):
   ```bash
   # Jalankan di Jetson hanya jika ufw berstatus active
   sudo ufw status
   sudo ufw allow 4000/tcp
   ```
3. **Koneksi STM32 tidak mengambil *default route*:** Jika Ethernet `eth0` Jetson terhubung ke STM32, pastikan profil jaringan dibuat via `sudo ./scripts/setup_stm32_net.sh eth0` (`ipv4.never-default yes`) agar koneksi Wi-Fi/USB dan sesi NoMachine tidak terputus.
4. **Setup awal `patrol_ws` di Jetson:** Repositori sudah di-clone ke `~/patrol_ws` dan image Docker `patrol-ros2:humble` sudah dibuild (lihat [README.md — Bagian 4A](../README.md#a-setup-awal-di-jetson-agx-xavier-docker-hemat-emmc)).

---

## 2. Instalasi di NVIDIA Jetson (`arm64` / Ubuntu 20.04)

Unduh paket resmi **NoMachine for ARM — DEB arm64** dari situs resmi NoMachine (`https://downloads.nomachine.com/`).

1. **Siapkan paket `.deb` di Jetson:**
   - Jika Jetson tidak terhubung ke internet, unduh `nomachine_*_arm64.deb` di Laptop lalu salin ke direktori home Jetson via `scp`:
     ```bash
     # Jalankan di Laptop
     scp ~/Downloads/nomachine_*_arm64.deb <jetson_user>@192.168.55.1:~/
     ```
2. **Instal paket `.deb` di Jetson (melalui SSH):**
   ```bash
   cd ~   # atau direktori tempat file .deb disimpan
   sudo dpkg -i nomachine_*_arm64.deb
   sudo apt-get install -f -y   # jalankan jika terdapat dependensi yang belum terpenuhi
   ```
3. **Verifikasi status service NoMachine:**
   ```bash
   sudo /usr/NX/bin/nxserver --status
   ```
   Pastikan output menampilkan status `NX> 111 New connections to NoMachine server are enabled.` dan service `nxserver`, `nxnode`, serta `nxd` (port `4000`) berstatus `running`.

---

## 3. Konfigurasi Headless (Tanpa Monitor HDMI di Jetson)

Tanpa monitor HDMI terpasang, display manager fisik (`gdm3`/`lightdm`) pada Jetson umumnya gagal menginisialisasi output video sehingga sesi NoMachine menampilkan **layar hitam (*black screen*)**.

### Opsi A — Virtual Display NoMachine + XFCE Ringan (Direkomendasikan)

Pendekatan ini membuat NoMachine menciptakan *virtual framebuffer* sendiri dengan desktop **XFCE** yang hemat RAM/CPU tanpa membutuhkan *HDMI dummy plug*.

1. **Pasang desktop environment XFCE ringan:**
   ```bash
   sudo apt-get update
   sudo apt-get install -y xfce4 xfce4-terminal dbus-x11
   ```
2. **Nonaktifkan display manager fisik** agar NoMachine tidak menempel ke Xorg HDMI yang kosong:
   ```bash
   # Cek display manager yang aktif (umumnya /usr/sbin/gdm3 atau /usr/sbin/lightdm)
   cat /etc/X11/default-display-manager

   # Hentikan & nonaktifkan (ganti gdm3 dengan lightdm jika sesuai output di atas)
   sudo systemctl stop gdm3
   sudo systemctl disable gdm3
   sudo systemctl set-default multi-user.target
   ```
3. **Arahkan display virtual NoMachine ke XFCE** dan aktifkan pembuatan display virtual otomatis:
   ```bash
   sudo sed -i 's|^#\?[[:space:]]*DefaultDesktopCommand .*|DefaultDesktopCommand "/usr/bin/dbus-launch --exit-with-session startxfce4"|' /usr/NX/etc/node.cfg
   sudo sed -i 's|^#\?[[:space:]]*CreateDisplay .*|CreateDisplay 1|' /usr/NX/etc/server.cfg

   # Verifikasi konfigurasi
   grep -E "^DefaultDesktopCommand" /usr/NX/etc/node.cfg
   grep -E "^CreateDisplay" /usr/NX/etc/server.cfg
   ```
4. **Restart service NoMachine:**
   ```bash
   sudo /usr/NX/bin/nxserver --restart
   ```

> **Mengembalikan ke monitor HDMI fisik:** Jika suatu saat Jetson kembali memakai monitor HDMI, aktifkan lagi display manager dengan `sudo systemctl set-default graphical.target && sudo systemctl enable --now gdm3` (atau `lightdm`), lalu restart `nxserver`.

### Opsi B — Alternatif Headless Xorg / HDMI Dummy Plug

Jika ingin tetap mempertahankan sesi desktop bawaan (`gdm3`/`lightdm`) tanpa menonaktifkannya:
- Pasang **HDMI Dummy Plug** fisik pada port HDMI Jetson, **atau**
- Tambahkan `Option "AllowEmptyInitialConfiguration" "true"` pada `Section "Device"` di `/etc/X11/xorg.conf` agar driver NVIDIA Jetson tetap membuat layar virtual tanpa monitor fisik, lalu reboot Jetson.

---

## 4. Instalasi & Koneksi di Laptop (`amd64` Linux)

1. **Unduh & instal paket NoMachine untuk Linux `x86_64`/`amd64`:**
   ```bash
   cd ~/Downloads
   sudo dpkg -i nomachine_*_amd64.deb
   sudo apt-get install -f -y   # jalankan jika terdapat dependensi yang belum terpenuhi
   ```
2. **Buat profil koneksi baru di aplikasi NoMachine Client:**
   - Buka aplikasi **NoMachine** -> klik **Add** (New Connection).
   - Isi parameter koneksi:
     - **Name:** `Jetson Patrol (USB)` atau `Jetson Patrol (Wi-Fi)`
     - **Host:** `192.168.55.1` (USB Device Mode) atau `<jetson_ip>` (Wi-Fi/LAN)
     - **Port:** `4000`
     - **Protocol:** `NX`
   - Simpan profil, lalu klik dua kali untuk terhubung.
3. **Autentikasi & sesi pertama:**
   - Setujui *host authenticity fingerprint* saat koneksi pertama.
   - Login menggunakan username (`<jetson_user>`) dan password akun Ubuntu di Jetson.
   - Pada mode *headless* (Opsi A), jika muncul dialog *"Cannot detect any display running. Do you want NoMachine to create a new display?"*, pilih **Yes** untuk meluncurkan desktop XFCE virtual.

---

## 5. Menjalankan & Memantau `patrol_ws` di Sesi NoMachine

Seluruh langkah di bawah dijalankan di **terminal di dalam sesi desktop NoMachine Jetson** (kecuali jika disebutkan khusus untuk Laptop).

### A. Sinkronisasi Repositori (`git pull`)

Tarik pembaruan terbaru dari Laptop/GitHub sebelum build atau menjalankan sistem:

```bash
cd ~/patrol_ws
git pull origin main
```

> **Mode Offline (di lapangan tanpa internet):** Sinkronkan folder `src/` langsung dari Laptop via kabel USB-C menggunakan `rsync -avz ~/patrol_ws/src/ <jetson_user>@192.168.55.1:~/patrol_ws/src/` (lihat [README.md — Bagian 6C](../README.md#c-alur-update-kode-tuning-parameter-dan-flash-stm32)).

### B. Masuk Environment ROS 2 / Docker & Izin X11 GUI

Runtime ROS 2 Humble di Jetson berjalan di dalam kontainer minimal `patrol-ros2:humble` via `./scripts/run_docker.sh` (memakai `--network host`, mount `~/patrol_ws` ke `/patrol_ws`, mount `/dev/input` untuk joystick hotplug, serta otomatis me-`source` `/opt/ros/humble/setup.bash` dan `/patrol_ws/install/setup.bash`).

1. **Masuk ke shell kontainer `patrol-ros2:humble` (Terminal 1 di NoMachine):**
   ```bash
   cd ~/patrol_ws
   ./scripts/run_docker.sh
   ```
2. **Aktifkan izin X11 GUI di host Jetson (hanya jika akan membuka aplikasi GUI dari dalam kontainer Docker):**
   ```bash
   # Jalankan di terminal host Jetson (di dalam sesi desktop NoMachine, di luar kontainer)
   echo "$DISPLAY"           # pastikan terisi (mis. :0 atau :1001)
   xhost +local:docker
   ```
   > **Catatan Arsitektur Repo:** Image `patrol-ros2:humble` (`docker/Dockerfile`) menggunakan `ros:humble-ros-base` tanpa paket `rviz2`/`rqt` untuk menghemat eMMC (~20 GB), sementara `./scripts/run_docker.sh` otomatis meneruskan `DISPLAY` dan `/tmp/.X11-unix` saat sesi desktop aktif (misalnya untuk `show_gui:=true` pada `patrol_perception`). Untuk membuka `rviz2` / `rqt_graph` di layar NoMachine, lihat **Bagian 5D**.

### C. Build, Launch, dan Verifikasi Cepat `patrol_ws`

1. **Build & launch di dalam shell kontainer (Terminal 1):**
   ```bash
   # Jalankan colcon build hanya jika kode C++/paket berubah setelah git pull
   colcon build --symlink-install
   source install/setup.bash

   # Jalankan seluruh node (patrol_bridge + joystick/telemetry terintegrasi & patrol_integrator)
   ros2 launch patrol_bridge patrol.launch.py use_integrator:=true
   ```
   *(Jika kode tidak berubah sejak build terakhir, Anda bisa langsung menjalankan `ros2 launch` karena entrypoint kontainer otomatis me-`source` `/patrol_ws/install/setup.bash`.)*

2. **Verifikasi cepat telemetri & state (Terminal 2 di NoMachine):**
   ```bash
   # Dari terminal baru di host Jetson, cari ID kontainer yang sedang berjalan
   docker ps
   docker exec -it <container_id> bash
   ```
   Di dalam sesi `docker exec` (ROS 2 & workspace otomatis ter-`source` oleh `/root/.bashrc`):
   ```bash
   # Verifikasi state Dual 2D EKF / Integrator (JSON)
   ros2 topic echo /integrator/state

   # Verifikasi cepat frekuensi sensor & rantai TF
   ros2 topic hz /imu/data
   ros2 topic hz /odom
   ros2 run tf2_ros tf2_echo map base_link
   ros2 run tf2_ros tf2_echo base_link imu_link
   ```

### D. Monitoring GUI (`rviz2` & `rqt_graph`)

Tersedia dua opsi pemantauan visual untuk memeriksa pohon TF (`map -> odom -> base_link -> imu_link`) dan topik sensor:

#### Opsi 1 — Membuka `rviz2` / `rqt_graph` Langsung di Layar Desktop NoMachine (via Kontainer GUI + X11)

Gunakan opsi ini jika seluruh pemantauan ingin ditampilkan langsung di desktop Jetson melalui NoMachine (pastikan ruang disk eMMC mencukupi terlebih dahulu dengan `df -h` karena image desktop ROS 2 berukuran beberapa GB):

```bash
# 1. Di terminal host Jetson (sesi NoMachine), aktifkan akses X11 untuk Docker
echo "$DISPLAY"
xhost +local:docker

# 2. Jalankan kontainer ROS 2 Humble Desktop dengan X11 forwarding & host network
docker run --rm -it --network host \
  -e DISPLAY="$DISPLAY" \
  -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  osrf/ros:humble-desktop bash
```

Di dalam kontainer GUI tersebut, jalankan tools visual:
```bash
source /opt/ros/humble/setup.bash
rviz2 &
rqt_graph &
```

Setelah selesai memantau, cabut kembali izin akses X11 di host Jetson:
```bash
xhost -local:docker
```

#### Opsi 2 — Menjalankan `rviz2` / `rqt_graph` di Laptop Linux (Paling Hemat eMMC & CPU Jetson)

Karena `./scripts/run_docker.sh` menggunakan `--network host` dan `ROS_DOMAIN_ID=0`, Laptop yang sudah memasang ROS 2 Humble/Jazzy native dapat langsung men-subscribe topik dari Jetson selama berada pada jaringan yang sama (Wi-Fi/LAN atau USB `192.168.55.x`) dengan `ROS_DOMAIN_ID` identik:

```bash
# Jalankan di terminal Laptop Linux
source /opt/ros/humble/setup.bash    # ganti 'humble' -> 'jazzy' di Ubuntu 24.04
export ROS_DOMAIN_ID=0
rviz2                                # atau: rqt_graph
```

#### Checklist Tampilan Cepat di RViz2

1. Set **Global Options -> Fixed Frame** ke `map` (atau `odom` jika meluncurkan dengan `use_integrator:=false`).
2. Tambahkan display **TF** -> pastikan seluruh frame tersambung bersih: `map -> odom -> base_link -> imu_link`.
3. Tambahkan display **Odometry** pada `/odometry/filtered` (fusi Dual 2D EKF) dan `/odom` (odometri encoder murni).
4. Buka **`rqt_graph`** untuk memverifikasi alur node dan topik (`/cmd_vel`, `/imu/data`, `/odom`, `/odometry/filtered`, `/integrator/state`).

---

## 6. Quick Troubleshooting

| Gejala / Masalah | Penyebab Umum | Solusi Cepat |
| --- | --- | --- |
| **Black screen** atau *No available desktops* saat connect | Jetson *headless* tanpa monitor HDMI sehingga Xorg fisik kosong | Hentikan `gdm3`/`lightdm` (`sudo systemctl disable --now gdm3 && sudo systemctl set-default multi-user.target`), set `DefaultDesktopCommand "/usr/bin/dbus-launch --exit-with-session startxfce4"` di `/usr/NX/etc/node.cfg` & `CreateDisplay 1` di `/usr/NX/etc/server.cfg`, lalu restart `nxserver` (lihat **Bagian 3**) |
| **Connection refused** / *Timeout* pada port `4000` | Service NoMachine mati, firewall memblokir TCP `4000`, atau IP/subnet salah | Cek `ping <jetson_ip>`, jalankan `sudo /usr/NX/bin/nxserver --status`, buka port dengan `sudo ufw allow 4000/tcp`, dan restart service (`sudo /usr/NX/bin/nxserver --restart`) |
| **Lag / bandwidth tinggi** atau tampilan patah-patah | Resolusi/kualitas terlalu tinggi atau jaringan Wi-Fi padat | Di jendela NoMachine tekan **`Ctrl+Alt+0`** -> **Display** -> **Change settings**: turunkan kualitas (*Quality*) ke menengah, aktifkan *Disable client side image post-processing* / sesuaikan *frame rate*, atau beralih ke koneksi kabel **USB (`192.168.55.1`)** |
| **GUI ROS 2 / RViz tidak muncul dari Docker** (`cannot connect to X server` / `QXcbConnection`) | Akses X11 belum dibuka, `DISPLAY` kosong/berbeda, atau kontainer tidak me-mount `/tmp/.X11-unix` / tidak berisi `rviz2` | Jalankan `xhost +local:docker` di terminal desktop NoMachine (host), pastikan `echo "$DISPLAY"` tidak kosong, luncurkan kontainer GUI dengan `-e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw` (ingat: image minimal `patrol-ros2:humble` tidak menyertakan `rviz2`), atau jalankan `rviz2` di Laptop |
| **Koneksi NoMachine putus** setelah colok kabel LAN STM32 | Interface Ethernet mengambil *default route* jaringan | Jalankan ulang `sudo ./scripts/setup_stm32_net.sh eth0` di Jetson agar profil `stm32-eth` memakai `ipv4.never-default yes` |
| **Service NoMachine *hang* atau konfigurasi tidak diterapkan** | Perubahan di `/usr/NX/etc/*.cfg` belum dimuat ulang | Restart seluruh service NoMachine di Jetson: `sudo /usr/NX/bin/nxserver --restart` |
