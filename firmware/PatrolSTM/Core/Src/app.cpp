/**
 * app.cpp - aplikasi test (dipanggil dari main.c buatan CubeMX)
 *
 * Motor HANYA dikontrol dari PC (kontrol manual / auto) lewat UDP + W5500.
 *  - PC -> STM32 : CmdPacket (v, w)           port CMD_PORT
 *  - STM32 -> PC : TelemPacket (RPM 4 roda + IMU + arus ACS) port TELEM_PORT
 * Failsafe: tanpa perintah > CMD_TIMEOUT_MS, link putus, atau MCU hang (IWDG) -> motor berhenti.
 */
#include <math.h>
#include "app.h"
#include "main.h"
#include "config.h"
#include "motor.h"
#include "encoder.h"
#include "acs.h"
#include "bno08x.h"
#include "diffdrive.h"
#include "net.h"
#include "protocol.h"

extern TIM_HandleTypeDef htim1, htim2, htim3, htim4, htim8, htim12;

#define LINK_LOSS_STOP_MS   100U

/* ---------- Objek ---------- */
enum { FL = 0, RL, FR, RR, NUM_WHEEL };

struct PwmGroup { TIM_HandleTypeDef *htim; uint32_t chR; uint32_t chL; };
static const PwmGroup kGroup[4] = {
    { &htim3,  TIM_CHANNEL_1, TIM_CHANNEL_2 },   /* 0: PA6  / PA7  */
    { &htim2,  TIM_CHANNEL_1, TIM_CHANNEL_4 },   /* 1: PA5  / PA3  */
    { &htim4,  TIM_CHANNEL_1, TIM_CHANNEL_2 },   /* 2: PD12 / PD13 */
    { &htim12, TIM_CHANNEL_1, TIM_CHANNEL_2 },   /* 3: PB14 / PB15 */
};

static Motor g_motor[NUM_WHEEL] = {
    Motor(kGroup[MOTOR_FL_GROUP].htim, kGroup[MOTOR_FL_GROUP].chR, kGroup[MOTOR_FL_GROUP].chL, MOTOR_FL_REVERSE),
    Motor(kGroup[MOTOR_RL_GROUP].htim, kGroup[MOTOR_RL_GROUP].chR, kGroup[MOTOR_RL_GROUP].chL, MOTOR_RL_REVERSE),
    Motor(kGroup[MOTOR_FR_GROUP].htim, kGroup[MOTOR_FR_GROUP].chR, kGroup[MOTOR_FR_GROUP].chL, MOTOR_FR_REVERSE),
    Motor(kGroup[MOTOR_RR_GROUP].htim, kGroup[MOTOR_RR_GROUP].chR, kGroup[MOTOR_RR_GROUP].chL, MOTOR_RR_REVERSE),
};
static DiffDrive g_drive(&g_motor[FL], &g_motor[RL], &g_motor[FR], &g_motor[RR]);
static Encoder   g_enc[NUM_WHEEL];
static Bno08x    g_imu;
static Acs       g_acs;

/* ---------- Status ---------- */
static bool     g_motorOk      = false;
static bool     g_netOk        = false;
static bool     g_everCmd      = false;
static bool     g_cmdActive    = false;
static bool     g_linkDown     = false;
static uint32_t g_linkDownAt   = 0;
static uint32_t g_lastCmd      = 0;
static uint32_t g_tTelem       = 0;
static uint32_t g_tNetRetry    = 0;
static uint32_t g_tImuRetry    = 0;
static uint32_t g_tImuPoll     = 0;
static uint8_t  g_txSeq        = 0;
static uint8_t  g_diag         = 0;      /* 0 = normal, 1..8 = tes satu kanal */
static ImuData  g_im;
static bool     g_imOk         = false;
static bool     g_tilt         = false;
static bool     g_holdActive   = false;
static bool     g_impactActive = false;
static uint32_t g_impactAt     = 0;

/* ---------- Low-Level Integrator State ---------- */
static constexpr float kPiF        = 3.14159265f;
static constexpr float kRadToDegF  = 57.2957795f;
static constexpr float kBattLsbV   = 0.2f;
static constexpr uint16_t kMaxCnt  = 65535U;
static bool     g_cmdEstop         = false;
static bool     g_estopActive      = false;
static bool     g_bumperPrev       = false;
static bool     g_hasBumperEvt     = false;
static uint32_t g_lastBumperMs     = 0;
static bool     g_stallTiming      = false;
static bool     g_stallActive      = false;
static uint32_t g_stallStartMs     = 0;
static uint16_t g_cntBumper        = 0;
static uint16_t g_cntStall         = 0;
static float    g_battFiltV        = 0.0f;
static bool     g_battInit         = false;

/* ---------- Mode, RPM, PID ---------- */
static uint8_t  g_mode       = MODE_MANUAL;   /* selalu MANUAL saat menyala */
static bool     g_r2Armed    = false;         /* R2 baru diterima setelah terlihat lepas */
static float    g_cmdV       = 0.0f;          /* perintah manual terakhir, -1..+1 */
static float    g_cmdW       = 0.0f;
static float    g_autoYaw    = 0.0f;          /* yaw (gyro) yang dijaga saat AUTO */
static bool     g_mHold      = false;         /* heading hold manual: target sudah diambil */
static float    g_mTarget    = 0.0f;
static uint32_t g_tPid       = 0;
static int32_t  g_cnt[NUM_WHEEL]  = {0, 0, 0, 0};
static float    g_rpm[NUM_WHEEL]  = {0, 0, 0, 0};
static float    g_tgt[NUM_WHEEL]  = {0, 0, 0, 0};
static float    g_pidI[NUM_WHEEL] = {0, 0, 0, 0};
static int8_t   g_sgn[NUM_WHEEL]  = {0, 0, 0, 0};
static int16_t  g_pwm[NUM_WHEEL]  = {0, 0, 0, 0};
static int32_t  g_hCnt[NUM_WHEEL][RPM_WINDOW_SAMPLES + 1];
static uint32_t g_hCyc[RPM_WINDOW_SAMPLES + 1];
static uint8_t  g_hIdx = 0, g_hFill = 0;

static void iwdgStart(void)
{
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;    /* jeda watchdog saat halt di debugger */
    IWDG->KR = 0x0000CCCCU;                            /* aktifkan IWDG + LSI */
    IWDG->KR = 0x00005555U;
    IWDG->PR = 3U;                                     /* LSI / 32 */
    IWDG->RLR = 1500U;                                 /* timeout ~1..1.5 detik tergantung toleransi LSI */
    for (uint32_t g = 0; g < 100000U && (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U; g++) { }
    IWDG->KR = 0x0000AAAAU;
}

static inline void iwdgKick(void)
{
    IWDG->KR = 0x0000AAAAU;
}

static int16_t clamp16(int32_t x, int32_t lo, int32_t hi)
{
    if (x < lo) { x = lo; }
    if (x > hi) { x = hi; }
    return (int16_t)x;
}

static int16_t scale16(float v, float k)
{
    float x = v * k;
    return clamp16((int32_t)(x + (x >= 0.0f ? 0.5f : -0.5f)), -32768, 32767);
}

static float wrap180(float a)
{
    while (a >  180.0f) { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

/* ---------- Konstanta PID per roda (urutan FL, RL, FR, RR) ---------- */
static const float kKp[NUM_WHEEL] = PID_KP_LIST;
static const float kKi[NUM_WHEEL] = PID_KI_LIST;
static const float kFf[NUM_WHEEL] = PID_FF_LIST;

#if HEADING_HOLD_ENABLE
/* Koreksi arah dalam RPM: positif = sisi kanan lebih cepat dari kiri = belok kiri (CCW). */
static float holdCorrRpm(float target)
{
    float err  = wrap180(target - g_im.yawDeg);
    float corr = HEADING_SIGN * (HEADING_KP * err - HEADING_KD * g_im.gz);
    if (corr >  HEADING_MAX_RPM) { corr =  HEADING_MAX_RPM; }
    if (corr < -HEADING_MAX_RPM) { corr = -HEADING_MAX_RPM; }
    return corr;
}
#else
static inline void unusedHoldState(void) { (void)g_mTarget; (void)&wrap180; }
#endif

/* Perintah manual (g_cmdV, g_cmdW) atau mode AUTO -> target RPM sisi kiri (tL) dan kanan (tR). Tanpa ramp. */
static void computeTargets(float &tL, float &tR)
{
    tL = 0.0f; tR = 0.0f;
    g_holdActive = false;

    if (g_mode == MODE_AUTO) {                       /* AUTO: hanya maju lurus, arah dijaga heading hold */
        g_mHold = false;
        tL = RPM_TARGET; tR = RPM_TARGET;
#if HEADING_HOLD_ENABLE
        float c = holdCorrRpm(g_autoYaw);
        tL -= c; tR += c;
        g_holdActive = true;
#endif
        return;
    }

    float l = g_cmdV - g_cmdW;                       /* MANUAL: campuran diferensial */
    float r = g_cmdV + g_cmdW;
    float m = fabsf(l) > fabsf(r) ? fabsf(l) : fabsf(r);
    if (m < MANUAL_DEADZONE) { g_mHold = false; return; }

    bool straight = (fabsf(g_cmdW) < HEADING_W_DEADBAND) && (fabsf(g_cmdV) > HEADING_MIN_V);
    if (straight) {
#if MANUAL_FIXED_SPEED
        l = r = (g_cmdV > 0.0f) ? 1.0f : -1.0f;
#else
        l = r = (g_cmdV > 1.0f) ? 1.0f : ((g_cmdV < -1.0f) ? -1.0f : g_cmdV);
#endif
    } else {
#if MANUAL_FIXED_SPEED
        l /= m; r /= m;                              /* sisi tercepat tepat 1.0, rasio belok tetap */
#else
        if (m > 1.0f) { l /= m; r /= m; }
#endif
    }
    tL = l * RPM_TARGET;
    tR = r * RPM_TARGET;
#if !HEADING_HOLD_ENABLE
    unusedHoldState();
#endif

#if HEADING_HOLD_ENABLE
    if (straight && g_imOk) {
        if (!g_mHold) { g_mHold = true; g_mTarget = g_im.yawDeg; }
        float c = holdCorrRpm(g_mTarget);
        tL -= c; tR += c;
        g_holdActive = true;
    } else {
        g_mHold = false;
    }
#endif
}

/* RPM tiap roda dari selisih encoder dalam jendela mikrodetik (DWT cycle counter) */
static void rpmUpdate(void)
{
    const uint8_t  N   = RPM_WINDOW_SAMPLES + 1;
    const uint8_t  cur = g_hIdx;
    const uint32_t cyc = DWT->CYCCNT;
    for (int i = 0; i < NUM_WHEEL; i++) {
        g_cnt[i] = g_enc[i].count();
        g_hCnt[i][cur] = g_cnt[i];
    }
    g_hCyc[cur] = cyc;
    if (g_hFill < N) { g_hFill++; }
    if (g_hFill >= 2) {
        const uint8_t  old     = (g_hFill < N) ? 0 : (uint8_t)((cur + 1) % N);
        const uint32_t dCyc    = cyc - g_hCyc[old];   /* selisih unsigned aman terhadap wrap 32-bit */
        const float    cycPerUs = (float)SystemCoreClock / 1.0e6f;
        const float    span_us  = (cycPerUs > 0.0f) ? ((float)dCyc / cycPerUs) : 0.0f;
        if (span_us > 0.0f) {
            for (int i = 0; i < NUM_WHEEL; i++) {
                const int32_t dc = (int32_t)((uint32_t)g_hCnt[i][cur] - (uint32_t)g_hCnt[i][old]);
                g_rpm[i] = ((float)dc / ENC_COUNTS_PER_REV) * (60.0e6f / span_us);
            }
        }
    }
    g_hIdx = (uint8_t)((cur + 1) % N);
}

/* Satu langkah PID RPM untuk keempat roda: PWM = feedforward + P + I */
static void pidStep(float dt)
{
    float tL = 0.0f, tR = 0.0f;
    computeTargets(tL, tR);
    const float tgt[NUM_WHEEL] = { tL, tL, tR, tR };          /* FL, RL, FR, RR */

    for (int i = 0; i < NUM_WHEEL; i++) {
        float t = (((TUNE_WHEEL_MASK) >> i) & 1) ? tgt[i] : 0.0f;
        g_tgt[i] = t;
        if (t == 0.0f) {
            g_pidI[i] = 0.0f; g_sgn[i] = 0; g_pwm[i] = 0;
            g_motor[i].stop();
            continue;
        }
        int8_t s = (t > 0.0f) ? 1 : -1;
        if (s != g_sgn[i]) { g_pidI[i] = 0.0f; g_sgn[i] = s; }     /* arah berganti: integrator mulai dari nol */

        float err  = t - g_rpm[i];
        float iNew = g_pidI[i] + kKi[i] * err * dt;
        if (iNew >  PID_I_MAX) { iNew =  PID_I_MAX; }
        if (iNew < -PID_I_MAX) { iNew = -PID_I_MAX; }
        float out = kFf[i] * t + kKp[i] * err + iNew;

        float lo = (s > 0) ? 0.0f : -(float)PID_OUT_MAX;           /* PWM tidak boleh berlawanan arah target */
        float hi = (s > 0) ? (float)PID_OUT_MAX : 0.0f;
        float sat = out;
        if (sat > hi) { sat = hi; }
        if (sat < lo) { sat = lo; }
        if (sat == out || (out > sat && err < 0.0f) || (out < sat && err > 0.0f)) { g_pidI[i] = iNew; }   /* anti-windup */

        g_pwm[i] = (int16_t)sat;
        g_motor[i].drive(g_pwm[i]);
    }
}

/* PID tidak aktif (tidak ada perintah, mode tes kanal, atau robot miring): bersihkan state, tidak menyentuh motor */
static void pidIdle(void)
{
    for (int i = 0; i < NUM_WHEEL; i++) {
        g_pidI[i] = 0.0f; g_sgn[i] = 0; g_pwm[i] = 0; g_tgt[i] = 0.0f;
    }
    g_mHold = false;
    g_holdActive = false;
}

static void failsafeStop(void)
{
    g_cmdActive = false;
    g_linkDown  = false;
    g_diag      = 0;
    g_mode      = MODE_MANUAL;
    g_r2Armed   = false;
    g_cmdV      = 0.0f;
    g_cmdW      = 0.0f;
    g_drive.stopNow();
    pidIdle();
}

/* R1 (btn MANUAL) -> MANUAL. R2 (btn AUTO) -> AUTO hanya jika: sedang MANUAL, R2 baru ditekan
 * (sebelumnya terlihat lepas), IMU OK dan robot tidak miring. R1 menang jika keduanya ditekan. */
static void modeUpdate(const CmdPacket &cmd)
{
    bool r1 = (cmd.btn & BTN_MANUAL) != 0;
    bool r2 = (cmd.btn & BTN_AUTO)   != 0;
    if (!r2) { g_r2Armed = true; }
    if (r1) {
        if (g_mode == MODE_AUTO) { g_mode = MODE_MANUAL; g_drive.stopNow(); }
        g_r2Armed = false;
    } else if (r2 && g_r2Armed) {
        g_r2Armed = false;
        if (g_mode == MODE_MANUAL && g_motorOk && (!IMU_ENABLE || g_imOk) && !g_tilt && g_diag == 0) {
            g_mode    = MODE_AUTO;
            g_autoYaw = g_imOk ? g_im.yawDeg : 0.0f; /* arah lurus = arah robot saat R2 ditekan */
        }
    }
}

#if IMU_ENABLE
/* Pengaman: miring berlebihan -> stop + MANUAL; lonjakan percepatan -> tandai benturan (AUTO ikut berhenti) */
static void imuSafety(uint32_t now)
{
    if (!g_imOk) { g_tilt = false; return; }

    float tilt = fabsf(g_im.rollDeg) > fabsf(g_im.pitchDeg) ? fabsf(g_im.rollDeg) : fabsf(g_im.pitchDeg);
    bool tiltNow = g_tilt;
    if (tilt > TILT_LIMIT_DEG)      { tiltNow = true;  }
    else if (tilt < TILT_CLEAR_DEG) { tiltNow = false; }
    if (tiltNow && !g_tilt) { g_drive.stopNow(); g_mode = MODE_MANUAL; }
    g_tilt = tiltNow;

    float mag = sqrtf(g_im.ax * g_im.ax + g_im.ay * g_im.ay);      /* m/s^2, bidang datar */
    if (mag > IMPACT_MPS2) {
        g_impactActive = true;
        g_impactAt = now;
#if AUTO_STOP_ON_IMPACT
        if (g_mode == MODE_AUTO) { g_mode = MODE_MANUAL; g_drive.stopNow(); }
#endif
    }
}
#endif

/* ---------- Low-Level Integrator (status_bits, counters, motion, power, CRC-16) ---------- */
static bool isHwPinActiveLow(bool enabled, GPIO_TypeDef *port, uint16_t pin)
{
    return enabled && (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET);
}

static uint8_t readBattery0v2(void)
{
#if BATT_ADC_ENABLE
    ADC1->SQR3 = BATT_ADC_CHANNEL;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t guard = 100000U;
    while (((ADC1->SR & ADC_SR_EOC) == 0U) && (--guard > 0U)) { }
    const uint16_t raw = (uint16_t)(ADC1->DR & 0x0FFFU);
    const float vAdc = ((float)raw / 4095.0f) * (ACS_VREF_MV * 0.001f);
    const float vBatt = vAdc * BATT_DIV_RATIO;
    g_battFiltV = g_battInit ? (g_battFiltV + BATT_FILTER_ALPHA * (vBatt - g_battFiltV)) : vBatt;
    g_battInit = true;
    int32_t scaled = (int32_t)(g_battFiltV / kBattLsbV + 0.5f);
    if (scaled < 0)   { scaled = 0; }
    if (scaled > 255) { scaled = 255; }
    return (uint8_t)scaled;
#else
    (void)g_battFiltV;
    (void)g_battInit;
    (void)kBattLsbV;
    return 0U;
#endif
}

static void updateLowLevelFaults(uint32_t now, int16_t pwmL, int16_t pwmR, float rpmL, float rpmR)
{
    if (g_impactActive && (now - g_impactAt) >= IMPACT_HOLD_MS) {
        g_impactActive = false;
    }
    const bool hwBumper = isHwPinActiveLow(BUMPER_GPIO_ENABLE != 0, BUMPER_GPIO_PORT, BUMPER_GPIO_PIN);
    const bool bumperNow = g_impactActive || hwBumper;
    if (bumperNow && !g_bumperPrev &&
        (!g_hasBumperEvt || (now - g_lastBumperMs) >= BUMPER_COOLDOWN_MS))
    {
        if (g_cntBumper < kMaxCnt) { g_cntBumper++; }
        g_hasBumperEvt = true;
        g_lastBumperMs = now;
    }
    g_bumperPrev = bumperNow;

    const int32_t absPwmL = (pwmL < 0) ? -pwmL : pwmL;
    const int32_t absPwmR = (pwmR < 0) ? -pwmR : pwmR;
    const bool stalling = !g_estopActive &&
        ((absPwmL >= STALL_PWM_THRESH && fabsf(rpmL) <= STALL_RPM_THRESH) ||
         (absPwmR >= STALL_PWM_THRESH && fabsf(rpmR) <= STALL_RPM_THRESH));
    if (stalling) {
        if (!g_stallTiming) {
            g_stallTiming = true;
            g_stallStartMs = now;
        } else if (!g_stallActive && (now - g_stallStartMs) >= STALL_HOLD_MS) {
            g_stallActive = true;
            if (g_cntStall < kMaxCnt) { g_cntStall++; }
        }
    } else {
        g_stallTiming = false;
        g_stallActive = false;
    }
}

static void integrateLowLevelPacket(uint32_t now, bool linkUp, TelemPacket &t)
{
    t = {};
    t.magic0  = TELEM_MAGIC0;
    t.magic1  = TELEM_MAGIC1;
    t.seq     = g_txSeq++;
    t.tick_ms = now;
    t.pwmL    = (int16_t)((g_pwm[FL] + g_pwm[RL]) / 2);
    t.pwmR    = (int16_t)((g_pwm[FR] + g_pwm[RR]) / 2);
    t.mode    = g_mode;

    for (int i = 0; i < NUM_WHEEL; i++) {
        t.enc[i]   = g_cnt[i];
        t.rpm10[i] = scale16(g_rpm[i], 10.0f);
    }

    const float rpmL = 0.5f * (g_rpm[FL] + g_rpm[RL]);
    const float rpmR = 0.5f * (g_rpm[FR] + g_rpm[RR]);
    const float kRpmToMps = (2.0f * kPiF * WHEEL_RADIUS_M) / 60.0f;
    const float vL = rpmL * kRpmToMps;
    const float vR = rpmR * kRpmToMps;
    const float vxMps = 0.5f * (vL + vR);
    const float wzDps = g_imOk ? g_im.gz : (((vR - vL) / TRACK_WIDTH_M) * kRadToDegF);

    t.vx_cms       = scale16(vxMps, 100.0f);
    t.yaw_rate_dps = scale16(wzDps, 1.0f);
    t.batt_0v2     = readBattery0v2();

    updateLowLevelFaults(now, t.pwmL, t.pwmR, rpmL, rpmR);

    if (g_acs.isReady()) {
        t.flags |= TELEM_FLAG_ACS_OK;
        t.acs_cA[0] = g_acs.centiAmps(0);
        t.acs_cA[1] = g_acs.centiAmps(1);
    }

    if (g_imOk) {
        t.flags |= TELEM_FLAG_IMU_OK;
        const uint16_t hd = (uint16_t)(g_im.headingDeg * 100.0f + 0.5f);
        t.heading_cdeg = (hd >= 36000U) ? 0U : hd;
        t.gz_dps10     = scale16(g_im.gz,       10.0f);
        t.ax_cmps2     = scale16(g_im.ax,      100.0f);
        t.ay_cmps2     = scale16(g_im.ay,      100.0f);
        t.roll_cdeg    = scale16(g_im.rollDeg, 100.0f);
        t.pitch_cdeg   = scale16(g_im.pitchDeg, 100.0f);
    } else {
        t.heading_cdeg = (uint16_t)g_imu.whoAmI();
        t.gz_dps10     = (int16_t)g_imu.halError();
        t.ax_cmps2     = (int16_t)g_imu.addr7();
        t.ay_cmps2     = (int16_t)g_imu.errors();
    }

    if (g_tilt)       { t.flags |= TELEM_FLAG_TILT; }
    if (g_bumperPrev) { t.flags |= TELEM_FLAG_IMPACT; }
    if (g_holdActive) { t.flags |= TELEM_FLAG_HOLD; }
    if (linkUp)       { t.flags |= TELEM_FLAG_LINK_UP; }
    if (g_cmdActive)  { t.flags |= TELEM_FLAG_CMD_ACTIVE; }
    if (g_diag != 0U) { t.flags |= TELEM_FLAG_DIAG; }

    uint16_t status = 0U;
    if (g_estopActive)              { status |= STATUS_ESTOP; }
    if (g_bumperPrev)               { status |= STATUS_BUMPER; }
    if (g_stallActive)              { status |= STATUS_STALL; }
#if BATT_ADC_ENABLE
    if (t.batt_0v2 > 0U) {
        const float battV = (float)t.batt_0v2 * 0.2f;
        if (battV <= BATT_LOW_V)      { status |= STATUS_BATT_LOW; }
        if (battV <= BATT_CRITICAL_V) { status |= STATUS_BATT_CRITICAL; }
    }
#endif
    if (!g_imOk)                    { status |= STATUS_IMU_FAULT; }
    if (!g_motorOk || g_tilt || g_stallActive) { status |= STATUS_MOTOR_FAULT; }

    t.status_bits = status;
    t.cnt_bumper  = g_cntBumper;
    t.cnt_stall   = g_cntStall;
    t.crc16       = proto_crc16(&t, sizeof(TelemPacket) - sizeof(uint16_t));
}

/* ====================== API untuk main.c ====================== */
extern "C" void app_init(void)
{
    /* Aktifkan DWT cycle counter sekali untuk timestamp RPM mikrodetik */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    g_motorOk = true;
    for (int i = 0; i < NUM_WHEEL; i++) {
        if (!g_motor[i].init()) { g_motorOk = false; }
    }

    g_enc[FL].initHw(&htim1, ENC_FL_INVERT);
    g_enc[RL].initSw(ENC_RL_A_GPIO_Port, ENC_RL_A_Pin, ENC_RL_B_Pin, ENC_RL_INVERT);
    g_enc[FR].initHw(&htim8, ENC_FR_INVERT);
    g_enc[RR].initSw(ENC_RR_A_GPIO_Port, ENC_RR_A_Pin, ENC_RR_B_Pin, ENC_RR_INVERT);

	#if IMU_ENABLE
        g_imu.begin();
    #endif
    g_netOk = Net_Init();

    g_drive.stopNow();

    /* Sensor arus: motor sedang diam, jadi baca offset arus nol sekarang */
    g_acs.init();
    HAL_Delay(100);
    g_acs.calibrateZero();

    const uint32_t now = HAL_GetTick();
    g_tTelem    = now;
    g_tNetRetry = now;
    g_tImuRetry = now;
    g_tImuPoll  = now;
    g_tPid      = now;

    iwdgStart();
}

extern "C" void app_loop(void)
{
    const uint32_t now = HAL_GetTick();

    /* --- Jaringan: recovery non-blocking jika W5500 absen atau SPI putus --- */
    if (!g_netOk) {
        if (Net_InitBusy() || (now - g_tNetRetry) >= 2000U) {
            g_netOk = Net_StepInit(now);
            if (!g_netOk && !Net_InitBusy()) { g_tNetRetry = now; }
        }
    } else if (!Net_IsHealthy()) {
        g_netOk = false;
        g_tNetRetry = now;
        failsafeStop();
    }

    const bool linkUp = g_netOk && Net_LinkUp();

    /* --- Perintah dari PC (kontrol manual; R1 = MANUAL, R2 = AUTO) --- */
    CmdPacket cmd;
    if (g_netOk && Net_PollCommand(&cmd)) {
        g_lastCmd   = now;
        g_everCmd   = true;
        g_cmdActive = true;
        g_linkDown  = false;
        g_cmdEstop  = (cmd.btn & BTN_ESTOP) != 0U;
        if (g_cmdEstop) {
            g_mode = MODE_MANUAL;
            g_diag = 0;
            g_cmdV = 0.0f;
            g_cmdW = 0.0f;
            g_drive.stopNow();
            pidIdle();
        } else {
            modeUpdate(cmd);
        }
        if (!g_cmdEstop && g_motorOk && cmd.diag >= 1 && cmd.diag <= 8) {
            /* Mode tes: pastikan keluar AUTO dan aktifkan hanya satu kanal PWM */
            g_mode = MODE_MANUAL;
            if (g_diag != cmd.diag) {
                g_drive.stopNow();
                g_diag = cmd.diag;
                g_motor[(cmd.diag - 1) / 2].testChannel(((cmd.diag - 1) % 2) == 0, DIAG_PWM);
            }
        } else if (!g_cmdEstop) {
            if (g_diag != 0) {
                g_diag = 0;
                g_drive.stopNow();
            }
            g_cmdV = (float)clamp16(cmd.v, -1000, 1000) / 1000.0f;
            g_cmdW = (float)clamp16(cmd.w, -1000, 1000) / 1000.0f;
        }
    }

    /* --- Failsafe: link putus terkonfirmasi atau perintah timeout -> stop + MANUAL --- */
    if (g_cmdActive) {
        if (!linkUp) {
            if (!g_linkDown) { g_linkDown = true; g_linkDownAt = now; }
            else if ((now - g_linkDownAt) >= LINK_LOSS_STOP_MS) { failsafeStop(); }
        } else {
            g_linkDown = false;
        }
    }
    if (g_cmdActive && (now - g_lastCmd) > CMD_TIMEOUT_MS) {
        failsafeStop();
    }

	#if IMU_ENABLE
        /* --- IMU BNO08x: init/recovery non-blocking + kuras paket sensor + pengaman --- */
        if (!g_imu.isReady() && !g_imu.isBusy() && (now - g_tImuRetry) >= 1000U) {
            g_tImuRetry = now;
            g_imu.beginStart();
        }
        if ((now - g_tImuPoll) >= IMU_POLL_MS) {
            g_tImuPoll = now;
            if (g_imu.isReady() || g_imu.isBusy()) {
                g_imu.poll();
            }
            if (g_imu.isReady()) {
                g_imOk = g_imu.read(g_im);
                imuSafety(now);
            } else {
                g_imOk = false;
                g_tilt = false;
            }
        }
        if (g_mode == MODE_AUTO && !g_imOk) {            /* AUTO butuh IMU: hilang -> berhenti, kembali MANUAL */
            g_mode = MODE_MANUAL;
            g_drive.stopNow();
        }
    #else
        g_imOk = false;
        g_tilt = false;
    #endif


    const bool hwEstop = isHwPinActiveLow(ESTOP_GPIO_ENABLE != 0, ESTOP_GPIO_PORT, ESTOP_GPIO_PIN);
    g_estopActive = g_cmdEstop || hwEstop;
    if (g_estopActive) {
        g_mode = MODE_MANUAL;
        g_drive.stopNow();
    }

    /* --- Measure 4-wheel RPM and step RPM PID every PID_PERIOD_MS --- */
    if ((now - g_tPid) >= PID_PERIOD_MS) {
        float dtPid = (float)(now - g_tPid) * 0.001f;
        if (dtPid > 0.1f) { dtPid = 0.1f; }
        g_tPid = now;
        rpmUpdate();
        if (g_motorOk && g_cmdActive && g_diag == 0 && !g_tilt && !g_estopActive) { pidStep(dtPid); }
        else                                                                      { pidIdle(); }
    }

    /* --- Update ACS758 current sensor (PC2, PC3) --- */
    g_acs.update(now);

    /* --- Periodic Low-Level Integrator telemetry packet to PC --- */
    if ((now - g_tTelem) >= TELEM_PERIOD_MS) {
        g_tTelem = now;
        TelemPacket t;
        integrateLowLevelPacket(now, linkUp, t);
        (void)g_everCmd;
        if (linkUp) {
            Net_SendTelemetry(&t);
        }
    }

    iwdgKick();
}
