#ifndef BNO08X_H
#define BNO08X_H

#include "main.h"

struct ImuData {
    float headingDeg;                    /* deg 0..360, arah kompas (fusi gyro + magnetometer) */
    float gz;                            /* deg/s  Gyroscope Z */
    float ax, ay;                        /* m/s^2  Acceleration X, Y */
    float rollDeg, pitchDeg;             /* deg    dari Game Rotation Vector */
    float yawDeg;                        /* deg    yaw RELATIF (gyro saja), hanya untuk heading hold, tidak ditampilkan */
};

class Bno08x {
public:
    Bno08x() : state_(ST_IDLE), ready_(false), who_(0), err_(0), consecErr_(0), halErr_(0),
               addr7_(0), stateTick_(0), lastRx_(0), haveAcc_(false), haveGyr_(false), haveRot_(false),
               yawOff_(0), magLocked_(false), rejectCnt_(0)
    {
        for (int i = 0; i < 6; i++) { txSeq_[i] = 0; }
        for (int i = 0; i < 3; i++) { acc_[i] = 0; gyr_[i] = 0; }
        q_[0] = 0; q_[1] = 0; q_[2] = 0; q_[3] = 1.0f;
    }

    bool     begin();                  /* init sinkron saat boot (pakai hi2c2, auto-detect 0x4A/0x4B) */
    bool     beginStart();             /* mulai init non-blocking (aman dipanggil dari app_loop) */
    void     poll();                   /* majukan state init / kuras paket SHTP tiap IMU_POLL_MS */
    bool     read(ImuData &out);       /* ambil sampel terbaru (false jika belum/lama tidak ada data) */
    bool     isReady() const { return ready_; }
    bool     isBusy()  const { return state_ != ST_IDLE && state_ != ST_READY; }
    uint8_t  whoAmI()  const { return who_; }       /* versi SW SH-2 dari Product ID (0 = belum menjawab) */
    uint32_t errors()  const { return err_; }
    uint32_t halError() const { return halErr_; }   /* HAL_I2C_ERROR_* terakhir saat gagal */
    uint8_t  addr7()   const { return addr7_; }     /* 0 = tidak ada yang menjawab */

private:
    enum InitState : uint8_t {
        ST_IDLE = 0,
        ST_RESET_WAIT,
        ST_DRAIN_RESET,
        ST_CFG_DRAIN,
        ST_READY
    };

    void recoverBus();
    bool sendPacket(uint8_t ch, const uint8_t *payload, uint8_t n);
    int  readPacket(uint8_t *buf, uint16_t cap);
    bool enableReport(uint8_t id, uint32_t periodUs);
    bool drainBatch(int maxPkts, bool trackErrors);
    void handlePacket(const uint8_t *p, int len);
    void parseReports(const uint8_t *d, int n);
    void fuseMag(const float qm[4], uint8_t status, float accDeg);

    InitState state_;
    bool      ready_;
    uint8_t   who_;
    uint32_t  err_;
    uint8_t   consecErr_;
    uint32_t  halErr_;
    uint8_t   addr7_;
    uint32_t  stateTick_;
    uint32_t  lastRx_;                  /* tick paket sensor terakhir */
    bool      haveAcc_, haveGyr_, haveRot_;
    uint8_t   txSeq_[6];
    float     acc_[3];                  /* m/s^2 */
    float     gyr_[3];                  /* rad/s */
    float     q_[4];                    /* i, j, k, real  (Game Rotation Vector) */
    float     yawOff_;                  /* deg, offset gyro-yaw -> arah utara magnet */
    bool      magLocked_;               /* offset awal sudah diambil dari magnetometer */
    uint16_t  rejectCnt_;               /* laporan mag berturut-turut yang ditolak */
    uint8_t   rx_[320];
};

#endif
