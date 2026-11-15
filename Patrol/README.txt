FIRMWARE STM32F4 DISCOVERY - Differential Drive via UDP (W5500) + Encoder + IMU
STM32CubeIDE 1.19, C++, setup CubeMX (.ioc)

CARA PAKAI
1. STM32CubeIDE: File > Import > General > Existing Projects into Workspace
   > pilih folder Patrol > Finish.
2. Buka Patrol.ioc untuk melihat/ubah setup CubeMX. Generate Code aman:
   logika Anda ada di app.cpp, net.cpp, motor.cpp, dll dan blok USER CODE main.c.
3. Build (Ctrl+B), Run/Debug (kabel USB mini ST-LINK), lalu Resume.
4. Jalankan program PC (folder Patrol_PC) untuk mengontrol & melihat data.
Tidak ada lagi urutan otomatis / tombol B1 / ITM: motor HANYA dari joystick & WASD via UDP.
Jika paket perintah berhenti > 0,5 detik motor berhenti sendiri (failsafe).

JARINGAN (Core/Inc/config.h)
Laptop : 192.168.0.28  / 255.255.255.0
STM32  : 192.168.0.50  / 255.255.255.0  (harus belum dipakai perangkat lain), gateway 192.168.0.1
UDP    : STM32 mendengar perintah di port 5000, kirim telemetri ke laptop port 5001 (10 Hz).
MAC    : 02:08:DC:00:00:01

WIRING W5500 (fungsi pin disimpulkan dari pin yang Anda berikan)
PB3  -> SCK     (SPI1_SCK,  AF5)
PB4  -> MISO    (SPI1_MISO, AF5)
PB5  -> MOSI    (SPI1_MOSI, AF5)
PA15 -> CS / SCS (GPIO software)
PB7  -> RST     (INT tidak dipakai)
3V3 -> VCC, GND -> GND (sambungkan GND bersama).  SPI 10.5 MHz.
Jika fungsi pin Anda berbeda, ubah di .ioc (SPI1 / label W5500_CS, W5500_RST) dan main.h.
Catatan: PB3 tidak lagi dipakai sebagai SWO, jadi printf/ITM sudah dihapus.

TES KANAL MOTOR (diagnosa)
Di program PC, tahan tombol angka 1-8: hanya satu kanal PWM yang aktif (PWM 60/255, DIAG_PWM di config.h).
  1 FL-RPWM  2 FL-LPWM  3 RL-RPWM  4 RL-LPWM  5 FR-RPWM  6 FR-LPWM  7 RR-RPWM  8 RR-LPWM
"Maju" memakai RPWM semua roda, "mundur" memakai LPWM semua roda. Roda yang diam saat kanalnya
dites berarti sinyal kanal itu tidak sampai ke BTS7960 (cek kabel/pin) atau driver bermasalah.

PWM ALA ARDUINO (0-255)
analogWrite(&htim3, TIM_CHANNEL_1, 128);  -> Core/Inc/pwm_arduino.h
Prescaler 0, Period 4079 (ARR+1 = 4080 = 255 x 16) -> 20.59 kHz, nilai 0..255 tepat.
Batas kecepatan: DRIVE_MAX_LINEAR_PWM (120) dan DRIVE_MAX_TURN_PWM (100) di config.h.
Joystick/keyboard mengirim -1000..+1000 yang dipetakan ke batas tersebut.

SETUP CUBEMX (sudah ada di .ioc)
Clock : HSE 8 MHz, PLL 168 MHz, APB1 /4 (timer 84 MHz), APB2 /2.
SYS   : Debug Serial Wire.
PWM   : TIM3 CH1/CH2 = PA6/PA7 | TIM2 CH1/CH4 = PA5/PA3 | TIM4 CH1/CH2 = PD12/PD13
        | TIM12 CH1/CH2 = PB14/PB15  (Prescaler 0, Period 4079, auto-reload preload)
Encoder: TIM1 (PE9/PE11) dan TIM8 (PC6/PC7) = Encoder Mode TI1&TI2, Period 65535, filter 6.
        RL (PE13/PE14) dan RR (PC8/PC9) = EXTI rising+falling, pull-up (decode software x4).
I2C2  : PB10 SCL, PB11 SDA, 400 kHz (BNO08x / GY-BNO08x, 0x4A atau 0x4B).
SPI1  : Master, mode 0, prescaler 8, NSS software (W5500).

PEMASANGAN RODA (config.h)
MOTOR_xx_GROUP 0..3 = TIM3 / TIM2 / TIM4 / TIM12. Sisi kiri = FL+RL, kanan = FR+RR.
MOTOR_xx_REVERSE = 1 jika roda berputar terbalik saat "maju". ENC_xx_INVERT = 1 jika hitungan
encoder negatif saat maju. PD12/PD13 juga terhubung ke LED LD4/LD3 board; jika roda di grup 2
bermasalah, tukar grup-nya dengan grup lain di config.h. BTS7960: R_EN dan L_EN ke VCC.

CATATAN
.ioc dibuat manual (tidak divalidasi di CubeMX). Jika ada peringatan saat dibuka, project tetap
bisa di-build apa adanya tanpa generate ulang.
