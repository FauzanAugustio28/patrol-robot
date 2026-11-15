// main.cpp - PC controller: joystick + WASD -> UDP -> STM32F4 (W5500), tampilkan RPM & IMU di terminal.
//
// Pakai:  pc_controller [--ip 192.168.0.50] [--cmd-port 5000] [--telem-port 5001]
//                        [--test-v 0.3 --test-w 0.0]
//                        [--joy-dev /dev/input/js0 --joy-x 0 --joy-y 1 --btn-manual 5 --btn-auto 7]
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "protocol.h"
#include "udp.h"
#include "input.h"

static_assert(sizeof(CmdPacket) == 10, "CmdPacket harus 10 byte");
static_assert(sizeof(TelemPacket) == 54, "TelemPacket harus 54 byte");

using Clock = std::chrono::steady_clock;

static volatile std::sig_atomic_t g_quit = 0;
static void onSignal(int) { g_quit = 1; }

static int64_t msSince(Clock::time_point t0)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
}

static int16_t toWire(float x)
{
    if (x > 1.0f)  { x = 1.0f; }
    if (x < -1.0f) { x = -1.0f; }
    return (int16_t)std::lround(x * 1000.0f);
}

int main(int argc, char **argv)
{
    std::string stmIp = "192.168.0.50";
    uint16_t cmdPort = 5000, telemPort = 5001;
    bool testMode = false;
    float testV = 0.0f, testW = 0.0f;
    std::string joyDev = "/dev/input/js0";
    int joyX = 0, joyY = 1;
    int btnManual = 5, btnAuto = 7;      // R1 dan R2 pada PS3/PS4 (cek dengan jstest)

    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--ip" && i + 1 < argc)              { stmIp = argv[++i]; }
        else if (a == "--cmd-port" && i + 1 < argc)   { cmdPort = (uint16_t)std::atoi(argv[++i]); }
        else if (a == "--telem-port" && i + 1 < argc) { telemPort = (uint16_t)std::atoi(argv[++i]); }
        else if (a == "--joy-dev" && i + 1 < argc)    { joyDev = argv[++i]; }
        else if (a == "--joy-x" && i + 1 < argc)      { joyX = std::atoi(argv[++i]); }
        else if (a == "--joy-y" && i + 1 < argc)      { joyY = std::atoi(argv[++i]); }
        else if (a == "--btn-manual" && i + 1 < argc) { btnManual = std::atoi(argv[++i]); }
        else if (a == "--btn-auto" && i + 1 < argc)   { btnAuto = std::atoi(argv[++i]); }
        else if (a == "--test-v" && i + 1 < argc)     { testV = (float)std::atof(argv[++i]); testMode = true; }
        else if (a == "--test-w" && i + 1 < argc)     { testW = (float)std::atof(argv[++i]); testMode = true; }
        else { std::printf("Argumen tidak dikenal: %s\n", a.c_str()); return 1; }
    }

    UdpSocket sock;
    if (!sock.open(telemPort)) {
        std::printf("Gagal membuka UDP port %u (port dipakai program lain? firewall?)\n", telemPort);
        return 1;
    }

    Input input;
    input.configureJoystick(joyDev.c_str(), joyX, joyY, btnManual, btnAuto);
    input.init();

    std::signal(SIGINT, onSignal);
    std::printf("\x1b[2J\x1b[?25l");     // bersihkan layar, sembunyikan kursor

    TelemPacket tel = {};
    bool haveTel = false;
    Clock::time_point tLastTel = Clock::now();
    uint32_t telCount = 0, telRate = 0;
    Clock::time_point tRate = Clock::now();

    uint8_t seq = 0;
    InputState in;
    float curV = 0.0f, curW = 0.0f;

    Clock::time_point tNextSend = Clock::now();
    Clock::time_point tNextDraw = Clock::now();

    while (!g_quit) {
        in = input.poll();
        if (in.quit) { break; }

        curV = in.diag ? 0.0f : in.v;
        curW = in.diag ? 0.0f : in.w;
        if (testMode) { curV = testV; curW = testW; }

        // ---- kirim perintah 50 Hz ----
        Clock::time_point now = Clock::now();
        if (now >= tNextSend) {
            tNextSend += std::chrono::milliseconds(20);
            if (tNextSend < now) { tNextSend = now + std::chrono::milliseconds(20); }

            CmdPacket c;
            c.magic0 = CMD_MAGIC0;
            c.magic1 = CMD_MAGIC1;
            c.seq    = seq++;
            c.v      = toWire(curV);
            c.w      = toWire(curW);
            c.diag   = testMode ? 0 : (uint8_t)in.diag;
            c.btn    = (uint8_t)((in.btnManual ? BTN_MANUAL : 0) | (in.btnAuto ? BTN_AUTO : 0));
            c.chk    = proto_xor(&c, sizeof c - 1);
            sock.sendTo(stmIp.c_str(), cmdPort, &c, (int)sizeof c);
        }

        // ---- terima telemetri ----
        uint8_t buf[128];
        int n;
        while ((n = sock.recv(buf, sizeof buf)) > 0) {
            if (n == (int)sizeof(TelemPacket)) {
                TelemPacket t;
                std::memcpy(&t, buf, sizeof t);
                if (t.magic0 == TELEM_MAGIC0 && t.magic1 == TELEM_MAGIC1 &&
                    t.chk == proto_xor(&t, sizeof t - 1)) {
                    tel = t;
                    haveTel = true;
                    tLastTel = Clock::now();
                    telCount++;
                }
            }
        }
        if (msSince(tRate) >= 1000) { telRate = telCount; telCount = 0; tRate = Clock::now(); }

        // ---- tampilan 10 Hz ----
        if (Clock::now() >= tNextDraw) {
            tNextDraw += std::chrono::milliseconds(100);
            if (tNextDraw < Clock::now()) { tNextDraw = Clock::now() + std::chrono::milliseconds(100); }

            int64_t age = haveTel ? msSince(tLastTel) : -1;
            bool linkOk = haveTel && age < 1000;
            const char *src = testMode ? "TEST" : (in.diag ? "TES-KANAL" : (in.kbActive ? "KEYBOARD" : (in.joyActive ? "JOYSTICK" : "-")));
            static const char *kWheel[4] = { "FL", "RL", "FR", "RR" };
            char diagTxt[48] = "tidak aktif";
            if (in.diag) {
                std::snprintf(diagTxt, sizeof diagTxt, "roda %s kanal %s SAJA",
                              kWheel[(in.diag - 1) / 2], ((in.diag - 1) % 2) == 0 ? "RPWM" : "LPWM");
            }

            std::printf("\x1b[H");
            std::printf("=== STM32F4 + W5500 UDP | Stick PS3/PS4: R1 = MANUAL, R2 = AUTO maju | ESC/q = keluar ===\x1b[K\n");
            std::printf("STM32 %s:%u   Laptop :%u\x1b[K\n", stmIp.c_str(), cmdPort, telemPort);
            std::printf("Link telemetri: %s (%u pkt/s, umur %lld ms)\x1b[K\n",
                        linkOk ? "OK     " : "TERPUTUS", telRate, (long long)age);
            std::printf("Input : %-8s  v=%+.2f  w=%+.2f   | Joystick: %s | keyboard: WASD, M = manual, N = auto, SPASI = stop\x1b[K\n",
                        src, curV, curW,
                        in.joyPresent ? "terdeteksi" : "tidak ada");
            std::printf("Tes    : %s   (tahan tombol 1-8: 1=FL-R 2=FL-L 3=RL-R 4=RL-L 5=FR-R 6=FR-L 7=RR-R 8=RR-L)\x1b[K\n", diagTxt);
            std::printf("\x1b[K\n");

            if (haveTel) {
                std::printf("STM32 : Ethernet %s | perintah %s%s | IMU %s | uptime %.1f s\x1b[K\n",
                            (tel.flags & TELEM_FLAG_LINK_UP) ? "UP" : "DOWN",
                            (tel.flags & TELEM_FLAG_CMD_ACTIVE) ? "AKTIF" : "timeout (motor stop)",
                            (tel.flags & TELEM_FLAG_DIAG) ? " [MODE TES KANAL]" : "",
                            (tel.flags & TELEM_FLAG_IMU_OK) ? "OK" : "GAGAL",
                            tel.tick_ms / 1000.0);
                std::printf("MODE  : %s\x1b[K\n", (tel.mode == MODE_AUTO) ? "AUTO (maju lurus, tekan R1 untuk manual)" : "MANUAL (tekan R2 untuk auto)");
                std::printf("PWM   : kiri(FL,RL)=%+4d  kanan(FR,RR)=%+4d   (0-4080)\x1b[K\n", tel.pwmL, tel.pwmR);
                std::printf("RPM   : FL=%+7.1f  RL=%+7.1f  FR=%+7.1f  RR=%+7.1f\x1b[K\n",
                            tel.rpm10[0] / 10.0, tel.rpm10[1] / 10.0, tel.rpm10[2] / 10.0, tel.rpm10[3] / 10.0);
                std::printf("ENC   : FL=%-8ld RL=%-8ld FR=%-8ld RR=%-8ld\x1b[K\n",
                            (long)tel.enc[0], (long)tel.enc[1], (long)tel.enc[2], (long)tel.enc[3]);
                if (tel.flags & TELEM_FLAG_ACS_OK) {
                    std::printf("ARUS  : OUT1(PC2)=%+7.2f A   OUT2(PC3)=%+7.2f A\x1b[K\n",
                                tel.acs_cA[0] / 100.0, tel.acs_cA[1] / 100.0);
                } else {
                    std::printf("ARUS  : sensor ACS belum siap\x1b[K\n");
                }

                if (tel.flags & TELEM_FLAG_IMU_OK) {
                    const char *hold = (tel.flags & TELEM_FLAG_HOLD)   ? "HEADING-HOLD " : "";
                    const char *tilt = (tel.flags & TELEM_FLAG_TILT)   ? "MIRING-MOTOR-STOP " : "";
                    const char *hit  = (tel.flags & TELEM_FLAG_IMPACT) ? "BENTURAN" : "";
                    std::printf("IMU   : Heading        = %7.2f deg   | %s%s%s\x1b[K\n",
                                tel.heading_cdeg / 100.0, hold, tilt, hit);
                    std::printf("        Gyroscope Z    = %+8.1f deg/s\x1b[K\n", tel.gz_dps10 / 10.0);
                    std::printf("        Acceleration X = %+7.2f m/s^2\x1b[K\n", tel.ax_cmps2 / 100.0);
                    std::printf("        Acceleration Y = %+7.2f m/s^2\x1b[K\n", tel.ay_cmps2 / 100.0);
                    std::printf("        Roll           = %+7.2f deg\x1b[K\n", tel.roll_cdeg / 100.0);
                    std::printf("        Pitch          = %+7.2f deg\x1b[K\n", tel.pitch_cdeg / 100.0);
                } else {
                    std::printf("IMU   : tidak terbaca (cek SDA=PB11, SCL=PB10, VCC, GND)\x1b[K\n");
                    std::printf("        alamat=0x%02X  WHO_AM_I=0x%02X  I2C_err=0x%02X  gagal baca=%u\x1b[K\n",
                                (unsigned)(tel.ax_cmps2 & 0xFF), (unsigned)(tel.heading_cdeg & 0xFF),
                                (unsigned)(tel.gz_dps10 & 0xFF), (unsigned)(uint16_t)tel.ay_cmps2);
                    std::printf("\x1b[K\n");
                }
            } else {
                std::printf("Menunggu telemetri dari STM32 ... (cek kabel, IP, firewall)\x1b[K\n");
                for (int i = 0; i < 7; i++) { std::printf("\x1b[K\n"); }
            }
            std::printf("\x1b[J");     // hapus sisa baris lama di bawah
            std::fflush(stdout);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    // Berhenti: kirim beberapa paket nol agar motor stop
    for (int i = 0; i < 5; i++) {
        CmdPacket c;
        c.magic0 = CMD_MAGIC0; c.magic1 = CMD_MAGIC1; c.seq = seq++; c.v = 0; c.w = 0; c.diag = 0; c.btn = BTN_MANUAL;
        c.chk = proto_xor(&c, sizeof c - 1);
        sock.sendTo(stmIp.c_str(), cmdPort, &c, (int)sizeof c);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    input.shutdown();
    std::printf("\x1b[?25h\n\nBerhenti. Motor distop.\n");
    return 0;
}
