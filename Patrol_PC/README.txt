PC CONTROLLER (C++) - Joystick PS3/PS4 + WASD -> UDP -> STM32F4 (W5500)
Hanya untuk Ubuntu 24 (Linux). Tampilan RPM 4 roda + IMU + mode di terminal.

BUILD DAN JALAN
1. Paket:      sudo apt update && sudo apt install -y build-essential joystick
2. Build:      cd Patrol_PC && make clean && make          (atau ./build_linux.sh)
3. IP laptop 192.168.0.28 / 255.255.255.0 (jika STM32 disambung langsung dengan kabel LAN):
       nmcli con show                                   # catat NAMA koneksi kabel
       sudo nmcli con mod "NAMA" ipv4.method manual ipv4.addresses 192.168.0.28/24
       sudo nmcli con up "NAMA"
4. Tes jaringan:  ping 192.168.0.50
5. Firewall:      sudo ufw status   ->  jika "active":  sudo ufw allow 5001/udp
6. Jalankan:      ./pc_controller
   Di VSCode: Ctrl+Shift+B (build), Terminal > Run Task > Run PC Controller.

MODE MANUAL / AUTO
   Saat robot menyala selalu MANUAL. Auto baru bisa setelah R2 ditekan (harus berupa tekanan baru,
   bukan R2 yang tertahan). Mode auto: robot maju lurus 100 RPM, arah dijaga oleh IMU.
   R1 = kembali MANUAL (robot berhenti dulu).     R2 = AUTO.
   Keyboard: M = manual, N = auto, SPASI / X = berhenti + manual.
   Robot otomatis kembali MANUAL jika: perintah dari PC putus, robot miring berlebihan, benturan
   terdeteksi, IMU hilang, atau joystick tercabut. Setelah itu R2 harus ditekan lagi.

JOYSTICK PS3 / PS4 (KABEL USB)
   Cek:     ls /dev/input/js*      lalu      jstest /dev/input/js0
   Bawaan: sumbu 0 = stick kiri X, sumbu 1 = stick kiri Y, tombol 5 = R1, tombol 7 = R2.
   Tekan R1 dan R2 di jstest, lihat nomor "Button" yang menyala. Jika berbeda:
       ./pc_controller --btn-manual 5 --btn-auto 7 --joy-x 0 --joy-y 1 --joy-dev /dev/input/js0
   Jika "Permission denied":  sudo usermod -aG input $USER   lalu logout/login.

KEYBOARD
   Terminal tidak mengirim "tombol dilepas", jadi tombol dianggap ditahan seperti ini:
   - tekan sebentar (tap)  : robot bergerak ~0,65 detik
   - tahan                 : bergerak terus (auto-repeat OS), berhenti ~0,15 detik setelah dilepas
   Jika jeda auto-repeat awal OS lebih lama dari 0,65 detik, naikkan FIRST_HOLD_MS di src/input.cpp.

KONTROL
   W maju, S mundur, A belok kiri, D belok kanan. Joystick: stick kiri. ESC / q / Ctrl+C = keluar.
   Kecepatan: semua roda 100 RPM (diatur di firmware, RPM_TARGET di config.h).

TES KANAL MOTOR
   Tahan tombol angka 1-8: hanya SATU kanal PWM yang aktif.
     1 = FL RPWM   2 = FL LPWM   3 = RL RPWM   4 = RL LPWM
     5 = FR RPWM   6 = FR LPWM   7 = RR RPWM   8 = RR LPWM

OPSI
   --ip 192.168.0.50  --cmd-port 5000  --telem-port 5001
   --joy-dev /dev/input/js0  --joy-x 0  --joy-y 1  --btn-manual 5  --btn-auto 7
   --test-v 0.3 --test-w 0   (kirim perintah tetap, untuk uji)

File src/protocol.h SAMA dengan Core/Inc/protocol.h di firmware (jaga identik).
