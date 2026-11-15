/**
 * app.cpp - aplikasi test (dipanggil dari main.c buatan CubeMX)
 *
 * Motor HANYA dikontrol dari PC (joystick / keyboard WASD) lewat UDP + W5500.
 *  - PC -> STM32 : CmdPacket (v, w)           port CMD_PORT
 *  - STM32 -> PC : TelemPacket (RPM 4 roda + IMU + arus ACS) port TELEM_PORT, 10 Hz
 * Failsafe: tanpa perintah > CMD_TIMEOUT_MS motor berhenti.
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
static bool     g_netOk      = false;
static bool     g_cmdActive  = false;
static uint32_t g_lastCmd    = 0;      /* tick perintah terakhir (0 = belum pernah) */
static uint32_t g_tTelem     = 0;
static uint32_t g_tNetRetry  = 0;
static uint32_t g_tImuRetry  = 0;
static uint32_t g_tImuPoll   = 0;
static uint8_t  g_txSeq      = 0;
static uint8_t  g_diag       = 0;      /* 0 = normal, 1..8 = tes satu kanal */
static ImuData  g_im;                  /* sampel IMU terbaru (diperbarui tiap IMU_POLL_MS) */
static bool     g_imOk       = false;
static bool     g_tilt       = false;
static bool     g_holdActive = false;
static uint32_t g_impactUntil = 0;

/* ---------- Mode, RPM, PID ---------- */
static uint8_t  g_mode       = MODE_MANUAL;   /* selalu MANUAL saat menyala */
static bool     g_r2Armed    = false;         /* R2 baru diterima setelah terlihat lepas */
static float    g_cmdV       = 0.0f;          /* perintah stick terakhir, -1..+1 */
static float    g_cmdW       = 0.0f;
static float    g_autoYaw    = 0.0f;          /* yaw (gyro) yang dijaga saat AUTO */
static bool     g_mHold      = false;         /* heading hold manual: target sudah diambil */
static float    g_mTarget    = 0.0f;
static uint32_t g_tPid       = 0;
static int32_t  g_cnt[NUM_WHEEL]  = {0, 0, 0, 0};     /* hitungan encoder terbaru */
static float    g_rpm[NUM_WHEEL]  = {0, 0, 0, 0};     /* RPM terukur (jendela RPM_WINDOW_SAMPLES) */
static float    g_tgt[NUM_WHEEL]  = {0, 0, 0, 0};     /* target RPM */
static float    g_pidI[NUM_WHEEL] = {0, 0, 0, 0};     /* integrator PID (PWM) */
static int8_t   g_sgn[NUM_WHEEL]  = {0, 0, 0, 0};     /* arah target terakhir */
static int16_t  g_pwm[NUM_WHEEL]  = {0, 0, 0, 0};     /* PWM keluaran PID */
static int32_t  g_hCnt[NUM_WHEEL][RPM_WINDOW_SAMPLES + 1];
static uint32_t g_hT[RPM_WINDOW_SAMPLES + 1];
static uint8_t  g_hIdx = 0, g_hFill = 0;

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

/* Koreksi arah dalam RPM: positif = sisi kanan lebih cepat dari kiri = belok kiri (CCW). */
static float holdCorrRpm(float target)
{
    float err  = wrap180(target - g_im.yawDeg);
    float corr = HEADING_SIGN * (HEADING_KP * err - HEADING_KD * g_im.gz);
    if (corr >  HEADING_MAX_RPM) { corr =  HEADING_MAX_RPM; }
    if (corr < -HEADING_MAX_RPM) { corr = -HEADING_MAX_RPM; }
    return corr;
}

/* Perintah stick (g_cmdV, g_cmdW) atau mode AUTO -> target RPM sisi kiri (tL) dan kanan (tR). Tanpa ramp. */
static void computeTargets(float &tL, float &tR)
{
    tL = 0.0f; tR = 0.0f;
    g_holdActive = false;

    if (g_mode == MODE_AUTO) {                       /* AUTO: hanya maju lurus, arah dijaga heading hold */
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

/* RPM tiap roda dari selisih encoder dalam jendela RPM_WINDOW_SAMPLES x PID_PERIOD_MS */
static void rpmUpdate(uint32_t now)
{
    const uint8_t N = RPM_WINDOW_SAMPLES + 1;
    uint8_t cur = g_hIdx;
    for (int i = 0; i < NUM_WHEEL; i++) {
        g_cnt[i] = g_enc[i].count();
        g_hCnt[i][cur] = g_cnt[i];
    }
    g_hT[cur] = now;
    if (g_hFill < N) { g_hFill++; }
    if (g_hFill >= 2) {
        uint8_t  old  = (g_hFill < N) ? 0 : (uint8_t)((cur + 1) % N);
        uint32_t span = now - g_hT[old];
        if (span > 0U) {
            for (int i = 0; i < NUM_WHEEL; i++) {
                g_rpm[i] = ((float)(g_hCnt[i][cur] - g_hCnt[i][old]) / ENC_COUNTS_PER_REV) * (60000.0f / (float)span);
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
        if (g_mode == MODE_MANUAL && g_imOk && !g_tilt && g_diag == 0) {
            g_mode    = MODE_AUTO;
            g_autoYaw = g_im.yawDeg;                 /* arah lurus = arah robot saat R2 ditekan */
        }
    }
}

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
        g_impactUntil = now + IMPACT_HOLD_MS;
#if AUTO_STOP_ON_IMPACT
        if (g_mode == MODE_AUTO) { g_mode = MODE_MANUAL; g_drive.stopNow(); }
#endif
    }
}

/* ====================== API untuk main.c ====================== */
extern "C" void app_init(void)
{
    for (int i = 0; i < NUM_WHEEL; i++) { g_motor[i].init(); }

    g_enc[FL].initHw(&htim1, ENC_FL_INVERT);
    g_enc[RL].initSw(ENC_RL_A_GPIO_Port, ENC_RL_A_Pin, ENC_RL_B_Pin, ENC_RL_INVERT);
    g_enc[FR].initHw(&htim8, ENC_FR_INVERT);
    g_enc[RR].initSw(ENC_RR_A_GPIO_Port, ENC_RR_A_Pin, ENC_RR_B_Pin, ENC_RR_INVERT);

    g_imu.begin();
    g_netOk = Net_Init();

    uint32_t now = HAL_GetTick();
    g_tTelem = now;
    g_tNetRetry = now;
    g_drive.stopNow();

    /* Sensor arus: motor sedang diam, jadi baca offset arus nol sekarang */
    g_acs.init();
    HAL_Delay(100);
    g_acs.calibrateZero();
}

extern "C" void app_loop(void)
{
    uint32_t now = HAL_GetTick();

    /* --- Jaringan: coba lagi jika W5500 belum terdeteksi --- */
    if (!g_netOk) {
        if ((now - g_tNetRetry) >= 2000U) {
            g_tNetRetry = now;
            g_netOk = Net_Init();
        }
    }

    /* --- Perintah dari PC (joystick / WASD; R1 = MANUAL, R2 = AUTO) --- */
    CmdPacket cmd;
    if (g_netOk && Net_PollCommand(&cmd)) {
        g_lastCmd   = now;
        g_cmdActive = true;
        modeUpdate(cmd);
        if (cmd.diag >= 1 && cmd.diag <= 8) {
            /* Mode tes: hanya satu kanal PWM (RPWM/LPWM) satu roda yang aktif */
            if (g_diag != cmd.diag) {
                g_drive.stopNow();
                g_diag = cmd.diag;
                g_motor[(cmd.diag - 1) / 2].testChannel(((cmd.diag - 1) % 2) == 0, DIAG_PWM);
            }
        } else {
            if (g_diag != 0) {
                g_diag = 0;
                g_drive.stopNow();
            }
            g_cmdV = (float)clamp16(cmd.v, -1000, 1000) / 1000.0f;
            g_cmdW = (float)clamp16(cmd.w, -1000, 1000) / 1000.0f;
        }
    }

    /* --- Failsafe: perintah hilang -> berhenti dan kembali MANUAL (AUTO harus ditekan R2 lagi) --- */
    if (g_cmdActive && (now - g_lastCmd) > CMD_TIMEOUT_MS) {
        g_cmdActive = false;
        g_diag      = 0;
        g_mode      = MODE_MANUAL;
        g_r2Armed   = false;
        g_cmdV = 0.0f; g_cmdW = 0.0f;
        g_drive.stopNow();
    }

    /* --- IMU BNO08x: kuras paket sensor, simpan sampel terbaru, jalankan pengaman --- */
    if (g_imu.isReady() && (now - g_tImuPoll) >= IMU_POLL_MS) {
        g_tImuPoll = now;
        g_imu.poll();
        g_imOk = g_imu.read(g_im);
        imuSafety(now);
    } else if (!g_imu.isReady()) {
        g_imOk = false;
        g_tilt = false;
    }
    if (g_mode == MODE_AUTO && !g_imOk) {            /* AUTO butuh IMU: hilang -> berhenti, kembali MANUAL */
        g_mode = MODE_MANUAL;
        g_drive.stopNow();
    }

    /* --- Ukur RPM 4 roda dan jalankan PID RPM (tiap PID_PERIOD_MS) --- */
    if ((now - g_tPid) >= PID_PERIOD_MS) {
        float dtPid = (float)(now - g_tPid) * 0.001f;
        if (dtPid > 0.1f) { dtPid = 0.1f; }
        g_tPid = now;
        rpmUpdate(now);
        if (g_cmdActive && g_diag == 0 && !g_tilt) { pidStep(dtPid); }
        else                                       { pidIdle(); }
    }

    /* --- Sensor arus ACS758 (PC2, PC3) --- */
    g_acs.update(now);

    /* --- Telemetri ke PC (hanya jika PC aktif mengirim perintah) --- */
    if ((now - g_tTelem) >= TELEM_PERIOD_MS) {
        g_tTelem = now;

        TelemPacket t = {};
        t.magic0  = TELEM_MAGIC0;
        t.magic1  = TELEM_MAGIC1;
        t.seq     = g_txSeq++;
        t.tick_ms = now;
        t.pwmL    = (int16_t)((g_pwm[FL] + g_pwm[RL]) / 2);      /* rata-rata roda kiri  */
        t.pwmR    = (int16_t)((g_pwm[FR] + g_pwm[RR]) / 2);      /* rata-rata roda kanan */
        t.mode    = g_mode;

        for (int i = 0; i < NUM_WHEEL; i++) {
            t.enc[i]   = g_cnt[i];
            t.rpm10[i] = clamp16((int32_t)(g_rpm[i] * 10.0f + (g_rpm[i] >= 0.0f ? 0.5f : -0.5f)), -32000, 32000);
        }

        if (g_acs.isReady()) {
            t.flags |= TELEM_FLAG_ACS_OK;
            t.acs_cA[0] = g_acs.centiAmps(0);
            t.acs_cA[1] = g_acs.centiAmps(1);
        }

        if (!g_imu.isReady() && (now - g_tImuRetry) >= 1000U) {
            g_tImuRetry = now;
            g_imu.begin();
        }
        if (g_imOk) {
            const ImuData &im = g_im;
            t.flags |= TELEM_FLAG_IMU_OK;
            uint16_t hd = (uint16_t)(im.headingDeg * 100.0f + 0.5f);
            t.heading_cdeg = (hd >= 36000U) ? 0U : hd;
            t.gz_dps10     = scale16(im.gz,        10.0f);
            t.ax_cmps2     = scale16(im.ax,       100.0f);
            t.ay_cmps2     = scale16(im.ay,       100.0f);
            t.roll_cdeg    = scale16(im.rollDeg,  100.0f);
            t.pitch_cdeg   = scale16(im.pitchDeg, 100.0f);
        } else {
            /* IMU gagal: kolom IMU dipakai untuk info diagnosa (flag IMU_OK = 0) */
            t.heading_cdeg = (uint16_t)g_imu.whoAmI();
            t.gz_dps10     = (int16_t)g_imu.halError();
            t.ax_cmps2     = (int16_t)g_imu.addr7();
            t.ay_cmps2     = (int16_t)g_imu.errors();
        }
        if (g_tilt)                              { t.flags |= TELEM_FLAG_TILT; }
        if ((int32_t)(g_impactUntil - now) > 0)  { t.flags |= TELEM_FLAG_IMPACT; }
        if (g_holdActive)                        { t.flags |= TELEM_FLAG_HOLD; }

        bool link = g_netOk && Net_LinkUp();
        if (link)        { t.flags |= TELEM_FLAG_LINK_UP; }
        if (g_cmdActive) { t.flags |= TELEM_FLAG_CMD_ACTIVE; }
        if (g_diag)      { t.flags |= TELEM_FLAG_DIAG; }
        t.chk = proto_xor(&t, sizeof(TelemPacket) - 1U);

        bool pcAlive = (g_lastCmd != 0U) && ((now - g_lastCmd) < 2000U);
        if (link && pcAlive) {
            Net_SendTelemetry(&t);
        }
    }
}
