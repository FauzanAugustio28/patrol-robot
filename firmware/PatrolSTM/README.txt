FIRMWARE STM32F4 DISCOVERY (PatrolSTM) - Differential Drive via UDP (W5500) + Encoder + IMU + ACS758
STM32CubeIDE 1.19, C++, setup CubeMX (.ioc)

CARA PAKAI
1. STM32CubeIDE: File > Import > General > Existing Projects into Workspace
   > pilih folder firmware/PatrolSTM > Finish.
2. Buka Patrol.ioc untuk melihat/ubah setup CubeMX. Generate Code aman:
   logika aplikasi ada di Core/Src/*.cpp, Core/Inc/*.h, dan blok USER CODE main.c.
3. Build (Ctrl+B), Run/Debug (kabel USB mini ST-LINK), lalu Resume.
4. Jalankan node ROS 2 (ros2 launch patrol_bridge patrol.launch.py) di PC untuk kontrol manual/auto & telemetri.
   Motor HANYA dikontrol dari PC lewat UDP; tanpa perintah > 0,5 s, link putus >= 100 ms,
   atau hang (IWDG) motor berhenti otomatis (failsafe).

JARINGAN (Core/Inc/config.h)
Laptop : 192.168.0.28  / 255.255.255.0
STM32  : 192.168.0.50  / 255.255.255.0 (gateway 192.168.0.1)
UDP    : STM32 mendengar CmdPacket (11 B, CRC-16) di port 5000 (50 Hz), kirim TelemPacket (66 B, CRC-16) ke port 5001 (20 Hz).
MAC    : 02:08:DC:00:00:01

WIRING W5500 (SPI1, 10.5 MHz)
PB3 -> SCK (AF5), PB4 -> MISO (AF5), PB5 -> MOSI (AF5), PA15 -> CS (software), PB7 -> RST

PWM & PID (Core/Inc/config.h, Core/Inc/pwm_arduino.h)
Prescaler 0, Period 4079 (ARR+1 = 4080 = PWM_MAX, dicek di Motor::init()) -> ~20.59 kHz.
Loop PID RPM 4 roda berjalan pada 50 Hz (PID_PERIOD_MS = 20, timestamp DWT mikrodetik, RPM_TARGET = 80.0, PID_OUT_MAX = PWM_MAX*10/17 = 2400).
Tes kanal diagnosa (1..8 via topik ROS 2 /patrol/diag) memakai DIAG_PWM = PWM_MAX*4/17 = 960.

SETUP CUBEMX (Patrol.ioc)
Clock   : HSE 8 MHz, PLL 168 MHz, APB1 /4 (timer 84 MHz), APB2 /2 (timer 168 MHz).
PWM     : TIM3 CH1/CH2 (PA6/PA7), TIM2 CH1/CH4 (PA5/PA3), TIM4 CH1/CH2 (PD12/PD13), TIM12 CH1/CH2 (PB14/PB15).
Encoder : TIM1 (PE9/PE11) & TIM8 (PC6/PC7) hardware x4; RL (PE13/PE14) & RR (PC8/PC9) EXTI software x4.
IMU     : I2C2 (PB10 SCL, PB11 SDA, 400 kHz) -> BNO08x (0x4A / 0x4B).
ACS758  : ADC1 (PC2 = IN12, PC3 = IN13).
