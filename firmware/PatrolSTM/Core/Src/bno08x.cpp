#include "bno08x.h"
#include "config.h"
#include <math.h>
#include <string.h>

extern I2C_HandleTypeDef hi2c2;          /* dibuat CubeMX di main.c (PB10=SCL, PB11=SDA) */

/* SHTP channel */
#define CH_EXEC             1
#define CH_CTRL             2
#define CH_REPORTS          3

/* SH-2 report ID */
#define RID_ACCEL           0x01
#define RID_GYRO            0x02
#define RID_ROT_VEC         0x05     /* Rotation Vector: accel + gyro + MAGNETOMETER (acuan utara) */
#define RID_GAME_RV         0x08
#define RID_SET_FEATURE     0xFD
#define RID_PROD_ID_REQ     0xF9
#define RID_PROD_ID_RESP    0xF8

#define RAD2DEG             57.29578f

static inline int16_t s16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }

static void i2cHalfCycleDelay(void)
{
    for (volatile int d = 0; d < 200; d++) { }
}

static float wrap180f(float a)
{
    while (a >  180.0f) { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

/* yaw (deg, CCW positif) dari quaternion {i, j, k, real} */
static float yawFromQ(const float q[4])
{
    return atan2f(2.0f * (q[3] * q[2] + q[0] * q[1]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) * RAD2DEG;
}

void Bno08x::recoverBus()
{
    HAL_I2C_DeInit(&hi2c2);

    /* Lepaskan slave jika masih menahan SDA LOW: 9 pulsa SCL + kondisi STOP pada PB10/PB11 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef g{};
    g.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);
    i2cHalfCycleDelay();
    for (int i = 0; i < 9; i++) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET) { break; }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        i2cHalfCycleDelay();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        i2cHalfCycleDelay();
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    i2cHalfCycleDelay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    i2cHalfCycleDelay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    i2cHalfCycleDelay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    i2cHalfCycleDelay();

    __HAL_RCC_I2C2_FORCE_RESET();
    __HAL_RCC_I2C2_RELEASE_RESET();
    HAL_I2C_Init(&hi2c2);                /* parameter & MSP tetap dari CubeMX */
}

bool Bno08x::sendPacket(uint8_t ch, const uint8_t *payload, uint8_t n)
{
    uint8_t b[24];
    if (ch >= 6U || !payload || n > (sizeof(b) - 4U)) { return false; }
    const uint16_t len = (uint16_t)(n + 4U);
    b[0] = (uint8_t)(len & 0xFF);
    b[1] = (uint8_t)(len >> 8);
    b[2] = ch;
    b[3] = txSeq_[ch]++;
    memcpy(&b[4], payload, n);
    const HAL_StatusTypeDef s = HAL_I2C_Master_Transmit(&hi2c2, (uint16_t)(addr7_ << 1), b, len, 20);
    if (s != HAL_OK) { halErr_ = HAL_I2C_GetError(&hi2c2); }
    return s == HAL_OK;
}

/* Return: panjang paket (termasuk header 4 byte), 0 = tidak ada data, -1 = error I2C */
int Bno08x::readPacket(uint8_t *buf, uint16_t cap)
{
    if (!buf || cap < 4U) { return -1; }
    uint8_t h[4];
    if (HAL_I2C_Master_Receive(&hi2c2, (uint16_t)(addr7_ << 1), h, 4, 10) != HAL_OK) {
        halErr_ = HAL_I2C_GetError(&hi2c2);
        return -1;
    }
    uint16_t len = (uint16_t)((h[0] | (h[1] << 8)) & 0x7FFF);
    if (len <= 4U || len == 0x7FFFU) { return 0; }
    if (len > cap) { len = cap; }
    if (HAL_I2C_Master_Receive(&hi2c2, (uint16_t)(addr7_ << 1), buf, len, 20) != HAL_OK) {
        halErr_ = HAL_I2C_GetError(&hi2c2);
        return -1;
    }
    return (int)len;
}

bool Bno08x::enableReport(uint8_t id, uint32_t periodUs)
{
    uint8_t p[17] = { RID_SET_FEATURE, id, 0, 0, 0,
                      (uint8_t)(periodUs), (uint8_t)(periodUs >> 8),
                      (uint8_t)(periodUs >> 16), (uint8_t)(periodUs >> 24),
                      0, 0, 0, 0, 0, 0, 0, 0 };
    return sendPacket(CH_CTRL, p, sizeof(p));
}

void Bno08x::parseReports(const uint8_t *d, int n)
{
    int i = 0;
    while (i < n) {
        int sz;
        switch (d[i]) {
        case 0xFB: case 0xFA:   sz = 5;  break;     /* base timestamp / rebase */
        case RID_ACCEL:         sz = 10; break;
        case RID_GYRO:          sz = 10; break;
        case RID_GAME_RV:       sz = 12; break;
        case RID_ROT_VEC:       sz = 14; break;     /* + akurasi heading (Q12 rad) */
        default:                return;
        }
        if (i + sz > n) { return; }
        const uint8_t *r = &d[i];
        if (r[0] == RID_ACCEL) {
            for (int k = 0; k < 3; k++) { acc_[k] = s16(&r[4 + 2 * k]) / 256.0f; }     /* Q8 */
            haveAcc_ = true;
        } else if (r[0] == RID_GYRO) {
            for (int k = 0; k < 3; k++) { gyr_[k] = s16(&r[4 + 2 * k]) / 512.0f; }     /* Q9 */
            haveGyr_ = true;
        } else if (r[0] == RID_GAME_RV) {
            for (int k = 0; k < 4; k++) { q_[k] = s16(&r[4 + 2 * k]) / 16384.0f; }     /* Q14 */
            haveRot_ = true;
        } else if (r[0] == RID_ROT_VEC) {
            float qm[4];
            for (int k = 0; k < 4; k++) { qm[k] = s16(&r[4 + 2 * k]) / 16384.0f; }     /* Q14 */
            fuseMag(qm, (uint8_t)(r[2] & 0x03), s16(&r[12]) / 4096.0f * RAD2DEG);      /* status akurasi, galat heading */
        }
        i += sz;
    }
}

/* Fusi yaw: yaw gyro (halus) + offset yang ditarik pelan ke yaw magnetometer, dengan gerbang:
 *  - status akurasi & perkiraan galat dari sensor harus baik,
 *  - hanya saat robot tidak berputar cepat,
 *  - selisih besar (gangguan magnet: motor, besi, kabel arus) ditolak; baru sinkron ulang bila bertahan lama. */
void Bno08x::fuseMag(const float qm[4], uint8_t status, float accDeg)
{
    if (!haveRot_) { return; }
    if (status < MAG_MIN_STATUS || accDeg > MAG_MAX_ACC_DEG) { return; }
    if (fabsf(gyr_[2] * RAD2DEG) > MAG_MAX_GZ_DPS) { return; }

    float yawG = yawFromQ(q_);
    float yawM = yawFromQ(qm);
    if (!magLocked_) {                                   /* sampel tepercaya pertama: ambil acuan utara */
        yawOff_ = wrap180f(yawM - yawG);
        magLocked_ = true;
        rejectCnt_ = 0;
        return;
    }
    float err = wrap180f(yawM - (yawG + yawOff_));
    if (fabsf(err) <= MAG_REJECT_DEG) {
        yawOff_ = wrap180f(yawOff_ + MAG_GAIN * err);
        rejectCnt_ = 0;
    } else if (++rejectCnt_ >= MAG_RESYNC_SAMPLES) {     /* bertahan lama: kemungkinan acuan memang bergeser */
        yawOff_ = wrap180f(yawM - yawG);
        rejectCnt_ = 0;
    }
}

void Bno08x::handlePacket(const uint8_t *p, int len)
{
    uint8_t ch = p[2];
    const uint8_t *d = &p[4];
    int n = len - 4;
    if (ch == CH_REPORTS) {
        lastRx_ = HAL_GetTick();
        parseReports(d, n);
    } else if (ch == CH_CTRL && n >= 4 && d[0] == RID_PROD_ID_RESP) {
        who_ = d[2];                     /* SW version major */
    }
}

bool Bno08x::drainBatch(int maxPkts, bool trackErrors)
{
    for (int n = 0; n < maxPkts; n++) {
        const int len = readPacket(rx_, sizeof(rx_));
        if (len < 0) {
            err_++;
            recoverBus();
            if (trackErrors && ++consecErr_ >= 5U) {
                ready_ = false;
                state_ = ST_IDLE;
            }
            return false;
        }
        if (len == 0) { break; }
        consecErr_ = 0;
        handlePacket(rx_, len);
    }
    return true;
}

void Bno08x::poll()
{
    const uint32_t now = HAL_GetTick();
    switch (state_) {
    case ST_IDLE:
        return;

    case ST_RESET_WAIT:
        if ((now - stateTick_) >= 300U) {
            state_     = ST_DRAIN_RESET;
            stateTick_ = now;
        }
        return;

    case ST_DRAIN_RESET:
        drainBatch(8, false);
        if ((now - stateTick_) >= 200U) {
            const uint8_t pid[2] = { RID_PROD_ID_REQ, 0x00 };
            bool ok = sendPacket(CH_CTRL, pid, 2);
            ok &= enableReport(RID_ACCEL,   IMU_REPORT_US);
            ok &= enableReport(RID_GYRO,    IMU_REPORT_US);
            ok &= enableReport(RID_GAME_RV, IMU_REPORT_US);
            ok &= enableReport(RID_ROT_VEC, IMU_REPORT_US);
            if (ok) {
                state_     = ST_CFG_DRAIN;
                stateTick_ = now;
            } else {
                err_++;
                recoverBus();
                state_ = ST_IDLE;
            }
        }
        return;

    case ST_CFG_DRAIN:
        drainBatch(8, false);
        if ((now - stateTick_) >= 100U) {
            ready_     = true;
            lastRx_    = now;
            stateTick_ = now;
            consecErr_ = 0;
            state_     = ST_READY;
        }
        return;

    case ST_READY:
        if (!drainBatch(8, true)) { return; }
        if ((now - lastRx_) > 1000U ||
            (!(haveAcc_ && haveGyr_ && haveRot_) && (now - stateTick_) > 1500U)) {
            /* Sensor diam/reset mendadak atau report tidak lengkap -> re-init otomatis */
            ready_ = false;
            state_ = ST_IDLE;
        }
        return;
    }
}

bool Bno08x::beginStart()
{
    ready_ = false;
    state_ = ST_IDLE;
    halErr_ = 0;
    who_ = 0;
    consecErr_ = 0;
    haveAcc_ = haveGyr_ = haveRot_ = false;
    yawOff_ = 0.0f; magLocked_ = false; rejectCnt_ = 0;

    if (__HAL_I2C_GET_FLAG(&hi2c2, I2C_FLAG_BUSY)) {
        recoverBus();
    }

    /* Coba alamat dari config dulu (0x4A), lalu alternatifnya (0x4B jika DI/SA0 = HIGH) */
    const uint8_t cand[2] = { (uint8_t)IMU_I2C_ADDR_7BIT, (uint8_t)(IMU_I2C_ADDR_7BIT ^ 0x01) };
    bool found = false;
    for (int i = 0; i < 2 && !found; i++) {
        addr7_ = cand[i];
        if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(addr7_ << 1), 1, 5) == HAL_OK) {
            found = true;
        } else {
            halErr_ = HAL_I2C_GetError(&hi2c2);
            if (halErr_ != HAL_I2C_ERROR_AF) { recoverBus(); }
        }
    }
    if (!found) { addr7_ = 0; return false; }

    for (int i = 0; i < 6; i++) { txSeq_[i] = 0; }
    const uint8_t rst = 0x01;
    if (!sendPacket(CH_EXEC, &rst, 1)) {
        err_++;
        recoverBus();
        return false;
    }

    state_     = ST_RESET_WAIT;
    stateTick_ = HAL_GetTick();
    return true;
}

bool Bno08x::begin()
{
    if (!beginStart()) { return false; }
    const uint32_t t0 = HAL_GetTick();
    while (isBusy() && (HAL_GetTick() - t0) < 800U) {
        poll();
        HAL_Delay(5);
    }
    return ready_;
}

bool Bno08x::read(ImuData &o)
{
    if (!ready_ || !(haveAcc_ && haveGyr_ && haveRot_)) { return false; }
    if ((HAL_GetTick() - lastRx_) > 500U)               { return false; }   /* data basi: sensor berhenti */

    o.ax = acc_[0];  o.ay = acc_[1];                    /* m/s^2 */
    o.gz = gyr_[2] * RAD2DEG;                           /* deg/s */

    const float qx = q_[0], qy = q_[1], qz = q_[2], qw = q_[3];
    float s = 2.0f * (qw * qy - qz * qx);
    if (s >  1.0f) { s =  1.0f; }
    if (s < -1.0f) { s = -1.0f; }
    o.rollDeg  = atan2f(2.0f * (qw * qx + qy * qz), 1.0f - 2.0f * (qx * qx + qy * qy)) * RAD2DEG;
    o.pitchDeg = asinf(s) * RAD2DEG;
    o.yawDeg   = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz)) * RAD2DEG;

    /* Heading kompas 0..360: yaw gyro + offset magnetometer, lalu diubah ke searah jarum jam */
    float h = o.yawDeg + yawOff_;
#if HEADING_CLOCKWISE
    h = -h;
#endif
    h += HEADING_NORTH_OFFSET_DEG;
    h = fmodf(h, 360.0f);
    if (h < 0.0f) { h += 360.0f; }
    if (h >= 360.0f) { h = 0.0f; }
    o.headingDeg = h;
    return true;
}
