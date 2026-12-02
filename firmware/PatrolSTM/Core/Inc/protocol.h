/**
 * protocol.h - format paket UDP STM32 <-> PC (SAMA PERSIS di firmware dan program PC).
 * Semua integer little-endian, struct packed.
 *
 *  PC  -> STM32 : CmdPacket   (UDP port CMD_PORT   di STM32), 50 Hz
 *  STM32 -> PC  : TelemPacket (UDP port TELEM_PORT di PC)   , 20 Hz
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define CMD_MAGIC0      0xAA
#define CMD_MAGIC1      0x55
#define TELEM_MAGIC0    0xBB
#define TELEM_MAGIC1    0x66

/* flags telemetri */
#define TELEM_FLAG_IMU_OK      0x01
#define TELEM_FLAG_CMD_ACTIVE  0x02    /* perintah dari PC masih segar (belum timeout) */
#define TELEM_FLAG_LINK_UP     0x04    /* kabel Ethernet terdeteksi */
#define TELEM_FLAG_DIAG        0x08    /* firmware sedang dalam mode tes kanal */
#define TELEM_FLAG_ACS_OK      0x10    /* sensor arus ACS758 (PC2/PC3) siap dibaca */
#define TELEM_FLAG_TILT        0x20    /* robot miring melebihi batas -> motor ditahan berhenti */
#define TELEM_FLAG_IMPACT      0x40    /* lonjakan percepatan (benturan) baru saja terdeteksi */
#define TELEM_FLAG_HOLD        0x80    /* heading hold aktif (robot menjaga arah lurus) */

#pragma pack(push, 1)

typedef struct {
    uint8_t  magic0;     /* 0xAA */
    uint8_t  magic1;     /* 0x55 */
    uint8_t  seq;
    int16_t  v;          /* maju(+)/mundur(-)      -1000..+1000 */
    int16_t  w;          /* putar kiri(+)/kanan(-) -1000..+1000 */
    uint8_t  diag;       /* 0 = normal. 1..8 = tes SATU kanal PWM saja:
                            1=FL RPWM 2=FL LPWM 3=RL RPWM 4=RL LPWM
                            5=FR RPWM 6=FR LPWM 7=RR RPWM 8=RR LPWM */
    uint8_t  btn;        /* bit0 BTN_MANUAL (R1), bit1 BTN_AUTO (R2): level tombol, firmware yang mendeteksi tekan */
    uint8_t  chk;        /* XOR semua byte sebelumnya */
} CmdPacket;             /* 10 byte */

#define BTN_MANUAL   0x01
#define BTN_AUTO     0x02
#define MODE_MANUAL  0
#define MODE_AUTO    1

typedef struct {
    uint8_t  magic0;     /* 0xBB */
    uint8_t  magic1;     /* 0x66 */
    uint8_t  seq;
    uint8_t  flags;
    uint32_t tick_ms;
    int16_t  pwmL;       /* PWM sisi kiri  -4080..4080 */
    int16_t  pwmR;       /* PWM sisi kanan -4080..4080 */
    int32_t  enc[4];     /* hitungan encoder  FL, RL, FR, RR */
    int16_t  rpm10[4];   /* RPM roda x10      FL, RL, FR, RR */
    int16_t  acs_cA[2];  /* arus ACS758 x100 (centi-ampere): OUT1 = PC2, OUT2 = PC3 */
    uint16_t heading_cdeg;  /* Heading x100 derajat, 0..35999 (fusi gyro + magnetometer) */
    int16_t  gz_dps10;      /* Gyroscope Z   x10  deg/s  */
    int16_t  ax_cmps2;      /* Acceleration X x100 m/s^2 */
    int16_t  ay_cmps2;      /* Acceleration Y x100 m/s^2 */
    int16_t  roll_cdeg;     /* Roll  x100 derajat */
    int16_t  pitch_cdeg;    /* Pitch x100 derajat */
                            /* IMU gagal (flag IMU_OK = 0): kolom di atas dipakai diagnosa:
                               heading_cdeg=versi SW, gz_dps10=HAL err, ax_cmps2=alamat I2C, ay_cmps2=jumlah gagal */
    uint8_t  mode;          /* MODE_MANUAL / MODE_AUTO (mode yang sedang aktif di robot) */
    uint8_t  chk;
} TelemPacket;           /* 54 byte */

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(CmdPacket) == 10, "CmdPacket size must be 10 bytes");
static_assert(sizeof(TelemPacket) == 54, "TelemPacket size must be 54 bytes");
#else
_Static_assert(sizeof(CmdPacket) == 10, "CmdPacket size must be 10 bytes");
_Static_assert(sizeof(TelemPacket) == 54, "TelemPacket size must be 54 bytes");
#endif

static inline uint8_t proto_xor(const void *p, unsigned len)
{
    const uint8_t *b = (const uint8_t *)p;
    uint8_t x = 0;
    for (unsigned i = 0; i < len; i++) { x ^= b[i]; }
    return x;
}

#endif /* PROTOCOL_H */
