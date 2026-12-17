/**
 * protocol.h - Shared binary UDP packet layout between STM32F407 firmware and ROS 2 PC.
 * All multi-byte fields are little-endian in packed structs protected by CRC-16/CCITT-FALSE.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define CMD_MAGIC0      0xAAU
#define CMD_MAGIC1      0x55U
#define TELEM_MAGIC0    0xBBU
#define TELEM_MAGIC1    0x66U

/* Low-level hardware flags (8-bit diagnostic summary) */
#define TELEM_FLAG_IMU_OK      0x01U
#define TELEM_FLAG_CMD_ACTIVE  0x02U
#define TELEM_FLAG_LINK_UP     0x04U
#define TELEM_FLAG_DIAG        0x08U
#define TELEM_FLAG_ACS_OK      0x10U
#define TELEM_FLAG_TILT        0x20U
#define TELEM_FLAG_IMPACT      0x40U
#define TELEM_FLAG_HOLD        0x80U

/* Unified 16-bit status_bits shared across STM32 and PC Integrator */
#define STATUS_ESTOP           (1U << 0)
#define STATUS_BUMPER          (1U << 1)
#define STATUS_STALL           (1U << 2)
#define STATUS_BATT_LOW        (1U << 3)
#define STATUS_BATT_CRITICAL   (1U << 4)
#define STATUS_IMU_FAULT       (1U << 5)
#define STATUS_GPS_FAULT       (1U << 6)
#define STATUS_CAM_FAULT       (1U << 7)
#define STATUS_MOTOR_FAULT     (1U << 8)
#define STATUS_PERSON_ALARM    (1U << 9)
#define STATUS_GEOFENCE        (1U << 10)
#define STATUS_VALID_MASK      0x07FFU

/* Command buttons & robot drive modes */
#define BTN_MANUAL   0x01U
#define BTN_AUTO     0x02U
#define BTN_ESTOP    0x04U
#define MODE_MANUAL  0U
#define MODE_AUTO    1U

#pragma pack(push, 1)

typedef struct {
    uint8_t  magic0;
    uint8_t  magic1;
    uint8_t  seq;
    int16_t  v;          /* linear command  -1000..+1000 */
    int16_t  w;          /* angular command -1000..+1000 */
    uint8_t  diag;       /* 0 = normal, 1..8 = single PWM channel test */
    uint8_t  btn;        /* BTN_MANUAL | BTN_AUTO | BTN_ESTOP */
    uint16_t crc16;      /* CRC-16/CCITT-FALSE over preceding bytes */
} CmdPacket;

typedef struct {
    uint8_t  magic0;
    uint8_t  magic1;
    uint8_t  seq;
    uint8_t  flags;
    uint32_t tick_ms;
    uint16_t status_bits;   /* 16-bit STATUS_* low-level fault/event mask */
    uint16_t cnt_bumper;    /* cumulative bumper/impact triggers */
    uint16_t cnt_stall;     /* cumulative motor stall events */
    int16_t  pwmL;          /* left PWM  -4080..4080 */
    int16_t  pwmR;          /* right PWM -4080..4080 */
    int32_t  enc[4];        /* encoder counts FL, RL, FR, RR */
    int16_t  rpm10[4];      /* wheel RPM x10  FL, RL, FR, RR */
    int16_t  vx_cms;        /* linear velocity (cm/s) */
    int16_t  yaw_rate_dps;  /* yaw rate (deg/s) */
    int16_t  acs_cA[2];     /* ACS758 current x100 A */
    uint16_t heading_cdeg;  /* compass heading in 0.01 deg [0..35999] */
    int16_t  gz_dps10;      /* gyro Z x10 deg/s */
    int16_t  ax_cmps2;      /* accel X x100 m/s^2 */
    int16_t  ay_cmps2;      /* accel Y x100 m/s^2 */
    int16_t  roll_cdeg;     /* roll in 0.01 deg */
    int16_t  pitch_cdeg;    /* pitch in 0.01 deg */
    uint8_t  batt_0v2;      /* battery voltage in 0.2 V/LSB (0 = unmeasured) */
    uint8_t  mode;          /* MODE_MANUAL / MODE_AUTO */
    uint16_t crc16;         /* CRC-16/CCITT-FALSE over preceding bytes */
} TelemPacket;

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(CmdPacket) == 11, "CmdPacket size must be 11 bytes");
static_assert(sizeof(TelemPacket) == 66, "TelemPacket size must be 66 bytes");
#else
_Static_assert(sizeof(CmdPacket) == 11, "CmdPacket size must be 11 bytes");
_Static_assert(sizeof(TelemPacket) == 66, "TelemPacket size must be 66 bytes");
#endif

static inline uint16_t proto_crc16(const void *data, size_t len)
{
    const uint8_t *b = (const uint8_t *)data;
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)b[i] << 8U);
        for (int bit = 0; bit < 8; bit++) {
            crc = ((crc & 0x8000U) != 0U)
                ? (uint16_t)((crc << 1U) ^ 0x1021U)
                : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

#endif /* PROTOCOL_H */
