/**
 * config.h - pengaturan firmware (STM32F4 Discovery + W5500 UDP).
 * Kontrol motor HANYA dari kontrol manual / auto di PC lewat UDP.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ===================== JARINGAN (W5500, UDP) =====================
 */
#define NET_MAC          { 0x02, 0x08, 0xDC, 0x00, 0x00, 0x01 }
#define NET_IP           { 192, 168, 0, 50 }
#define NET_SUBNET       { 255, 255, 255, 0 }
#define NET_GATEWAY      { 192, 168, 0, 1 }      /* IP router (tidak dipakai jika kabel langsung) */
#define NET_DNS          { 8, 8, 8, 8 }

#define PC_IP            { 192, 168, 0, 28 }     /* IP laptop */
#define CMD_PORT         5000U                   /* STM32 mendengar perintah di port ini */
#define TELEM_PORT       5001U                   /* PC menerima telemetri di port ini    */

/* ===================== KEAMANAN ===================== */
#define CMD_TIMEOUT_MS   500U    /* tidak ada perintah selama ini -> motor STOP otomatis */

/* ===================== KECEPATAN (PWM resolusi asli timer STM32) =====================*/
#define PWM_MAX                 4080                 /* wajib == ARR + 1 timer PWM CubeMX */
#define DIAG_PWM                (PWM_MAX * 4 / 17)   /* ~23,5% skala PWM (uji satu kanal) */

/* ===================== TARGET RPM & PID RPM (4 roda) =====================*/
#define RPM_TARGET              80.0f   /* RPM roda untuk manual dan auto */
#define MANUAL_FIXED_SPEED      1        /* 1 = input manual digerakkan -> sisi tercepat tepat RPM_TARGET (rasio belok dijaga)
                                          * 0 = proporsional (input penuh = RPM_TARGET) */
#define MANUAL_DEADZONE         0.15f    /* gerak input manual (0..1) di bawah ini dianggap diam */
#define AUTO_STOP_ON_IMPACT     1        /* 1 = benturan saat AUTO -> berhenti dan kembali MANUAL */
#define PID_PERIOD_MS           20U
#define RPM_WINDOW_SAMPLES      4U       /* jendela sampel encoder untuk perataan RPM */
#define PID_KP_LIST             { 3.0f,  6.0f,  4.0f,  6.0f  }   /* PWM per RPM galat        (FL, RL, FR, RR) */
#define PID_KI_LIST             { 0.0f, 4.0f, 4.0f, 4.0f }   /* PWM per (RPM x detik)    (FL, RL, FR, RR) */
#define PID_FF_LIST             { 14.0f, 8.0f, 8.0f, 8.0f }   /* feedforward: PWM per RPM (FL, RL, FR, RR) */
#define PID_OUT_MAX             (PWM_MAX * 10 / 17)  /* batas PWM keluaran PID (~58,8% PWM_MAX) */
#define PID_I_MAX               1200.0f  /* batas kontribusi integrator (PWM), anti-windup */
#define TUNE_WHEEL_MASK         0x0F     /* bit0 FL, bit1 RL, bit2 FR, bit3 RR*/

/* ===================== PEMASANGAN MOTOR =====================*/
#define MOTOR_FL_GROUP          0
#define MOTOR_RL_GROUP          1
#define MOTOR_FR_GROUP          2
#define MOTOR_RR_GROUP          3

/* Set 1 jika roda berputar mundur saat "maju" (menukar RPWM <-> LPWM) */
#define MOTOR_FL_REVERSE        0
#define MOTOR_RL_REVERSE        0
#define MOTOR_FR_REVERSE        1
#define MOTOR_RR_REVERSE        1

/* ===================== ENCODER ===================== */
#define ENC_PPR                 7.0f
#define GEAR_RATIO              19.2f
#define ENC_DECODE_X            4.0f
#define ENC_COUNTS_PER_REV      (ENC_PPR * ENC_DECODE_X * GEAR_RATIO)

/* Set 1 jika hitungan negatif saat motor maju (atau tukar kabel A/B) */
#define ENC_FL_INVERT           1
#define ENC_RL_INVERT           1
#define ENC_FR_INVERT           0
#define ENC_RR_INVERT           0
/* ===================== SENSOR ARUS ACS758LCB-050B =====================*/
#define ACS_VREF_MV             3000.0f   /* tegangan referensi ADC (VDDA)*/
#define ACS_VCC_MV              3000.0f   /* tegangan catu VCC modul ACS (3.3 V atau 5 V) */
#define ACS_SENS_MV_PER_A       (40.0f * ACS_VCC_MV / 5000.0f)   /* 40 mV/A pada 5 V, ratiometrik */
#define ACS_DIV_RATIO           1.0f      /* rasio pembagi tegangan di OUT (Vsensor/Vadc); 1.0 jika tanpa pembagi */
#define ACS_SAMPLES             32U       /* sampel ADC dirata-rata per pembacaan */
#define ACS_CAL_SAMPLES         512U      /* sampel untuk kalibrasi arus nol saat boot */
#define ACS_PERIOD_MS           10U
#define ACS_FILTER_ALPHA        0.25f     /* filter eksponensial 0..1 (kecil = lebih halus) */
#define ACS1_INVERT             0         /* set 1 jika arus maju terbaca negatif */
#define ACS2_INVERT             0

/* ===================== / TELEMETRI ===================== */
#define IMU_ENABLE              0        /* 0 = nonaktif (tuning RPM), 1 = aktifkan BNO08x */
#define IMU_I2C_ADDR_7BIT       0x4A     /* BNO08x: 0x4A (DI/SA0 LOW), 0x4B (HIGH) */
#define IMU_POLL_MS             5U
#define IMU_REPORT_US           20000UL
#define TELEM_PERIOD_MS         50U

/* ===================== FUSI YAW: GYRO + MAGNETOMETER =====================*/
#define MAG_MIN_STATUS          2        /* status akurasi SH-2 minimum 0..3 agar mag dipercaya (2 = medium) */
#define MAG_MAX_ACC_DEG         15.0f    /* perkiraan galat heading dari sensor; lebih besar -> mag diabaikan */
#define MAG_MAX_GZ_DPS          45.0f    /* koreksi hanya saat robot berputar lebih lambat dari ini */
#define MAG_GAIN                0.004f   /* koreksi per laporan*/
#define MAG_REJECT_DEG          20.0f    /* selisih lebih besar dari ini = gangguan magnet -> ditolak */
#define MAG_RESYNC_SAMPLES      250U     /* ditolak berturut-turut selama ini -> sinkron ulang */
#define HEADING_NORTH_OFFSET_DEG 0.0f    /* kalibrasi arah*/
#define HEADING_CLOCKWISE       1        /* 1 = heading kompas (searah jarum jam, 0 = utara); 0 = berlawanan */

/* ===================== HEADING HOLD (jaga arah lurus pakai yaw gyro + gyro Z) =====================*/
#define HEADING_HOLD_ENABLE     0
#define HEADING_SIGN            1.0f     /* ganti -1.0f jika koreksi malah memperbesar simpangan */
#define HEADING_KP              1.0f     /* RPM per derajat error yaw */
#define HEADING_KD              0.10f    /* RPM per dps kecepatan putar (peredam) */
#define HEADING_MAX_RPM         25.0f    /* batas koreksi per sisi (target sisi bisa RPM_TARGET +- ini) */
#define HEADING_W_DEADBAND      0.10f    /* manual: gerak putar (0..1) di bawah ini dianggap lurus */
#define HEADING_MIN_V           0.10f    /* manual: aktif hanya jika gerak maju (0..1) di atas ini */

/* ===================== PENGAMAN IMU ===================== */
#define TILT_LIMIT_DEG          35.0f    /* lebih miring dari ini -> motor berhenti */
#define TILT_CLEAR_DEG          25.0f    /* kembali di bawah ini -> boleh jalan lagi (histeresis) */
#define IMPACT_MPS2             8.0f     /* |a| bidang datar (X,Y) di atas ini dianggap benturan */
#define IMPACT_HOLD_MS          1000U    /* flag benturan ditahan selama ini */


/* ===================== LOW-LEVEL INTEGRATOR ===================== */
#define WHEEL_RADIUS_M          0.05f    /* wheel radius (m) for vx_cms kinematics */
#define TRACK_WIDTH_M           0.30f    /* wheel track width (m) for yaw_rate_dps */
#define BUMPER_COOLDOWN_MS      1000U    /* minimum interval between cnt_bumper increments */
#define STALL_PWM_THRESH        (PWM_MAX * 10 / 51)  /* ambang |PWM| aktif deteksi stall (~19,6% PWM_MAX) */
#define STALL_RPM_THRESH        3.0f     /* |RPM| threshold considered stalled under drive */
#define STALL_HOLD_MS           500U     /* duration before latching STALL fault & cnt_stall */

/* Optional battery divider on ADC1 (set BATT_ADC_ENABLE=1 when wired) */
#define BATT_ADC_ENABLE         0
#define BATT_ADC_CHANNEL        10U      /* PC0 = ADC1_IN10 */
#define BATT_DIV_RATIO          11.0f    /* (R_top + R_bot) / R_bot */
#define BATT_FILTER_ALPHA       0.10f
#define BATT_LOW_V              21.6f
#define BATT_CRITICAL_V         19.8f

/* Optional active-low bumper & E-STOP GPIO inputs (set *_ENABLE=1 when wired) */
#define BUMPER_GPIO_ENABLE      0
#define BUMPER_GPIO_PORT        GPIOC
#define BUMPER_GPIO_PIN         GPIO_PIN_0
#define ESTOP_GPIO_ENABLE       0
#define ESTOP_GPIO_PORT         GPIOC
#define ESTOP_GPIO_PIN          GPIO_PIN_1

#endif /* CONFIG_H */
