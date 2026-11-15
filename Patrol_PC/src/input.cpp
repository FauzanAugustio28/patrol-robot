// input.cpp - Linux (Ubuntu): keyboard terminal (WASD) + joystick PS3/PS4 (/dev/input/jsN)
#include "input.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <linux/joystick.h>

namespace {

const float   DEADZONE        = 0.12f;
const float   KB_SPEED       = 0.65f;   // kecepatan keyboard relatif terhadap batas firmware
// Terminal tidak mengirim "tombol dilepas", jadi tombol dianggap ditahan selama:
const int64_t FIRST_HOLD_MS   = 650;     // setelah tekan pertama (menjembatani jeda auto-repeat awal OS)
const int64_t REPEAT_HOLD_MS  = 150;     // saat auto-repeat sudah berjalan (tombol dilepas -> berhenti cepat)
const int64_t REPEAT_GAP_MS   = 150;     // dua event lebih rapat dari ini = auto-repeat

struct KeyHold {
    int64_t last = -100000;
    bool    repeating = false;
    void hit(int64_t now) { repeating = (now - last) < REPEAT_GAP_MS; last = now; }
    bool active(int64_t now) const { return (now - last) < (repeating ? REPEAT_HOLD_MS : FIRST_HOLD_MS); }
    void clear() { last = -100000; repeating = false; }
};

KeyHold g_key[4];      // w a s d
KeyHold g_diagKey[8];  // 1..8
KeyHold g_modeKey[2];  // [0] = M (manual), [1] = N (auto)
bool    g_btnManual = false, g_btnAuto = false;   // tombol R1 / R2 pada joystick
bool    g_joyLost   = false;                      // joystick yang tadinya terpasang terputus -> paksa MANUAL
bool    g_quit = false;

termios g_saved;
bool    g_rawOn = false;
int     g_joyFd = -1;
int64_t g_joyTry = -100000;
int     g_rawX = 0, g_rawY = 0;

int64_t nowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

void restoreTerminal()
{
    if (g_rawOn) { tcsetattr(STDIN_FILENO, TCSANOW, &g_saved); g_rawOn = false; }
}

float axisNorm(int raw)           // -32767..32767 -> -1..+1 dengan deadzone
{
    float n = (float)raw / 32767.0f;
    float a = std::fabs(n);
    if (a < DEADZONE) { return 0.0f; }
    float s = (a - DEADZONE) / (1.0f - DEADZONE);
    if (s > 1.0f) { s = 1.0f; }
    return n < 0 ? -s : s;
}

void readKeys(int64_t now)
{
    unsigned char buf[64];
    ssize_t n = read(STDIN_FILENO, buf, sizeof buf);
    for (ssize_t i = 0; i < n; i++) {
        unsigned char c = buf[i];
        switch (c) {
        case 'w': case 'W': g_key[0].hit(now); break;
        case 'a': case 'A': g_key[1].hit(now); break;
        case 's': case 'S': g_key[2].hit(now); break;
        case 'd': case 'D': g_key[3].hit(now); break;
        case ' ': case 'x': case 'X':           // stop segera
            for (auto &k : g_key) { k.clear(); }
            for (auto &k : g_diagKey) { k.clear(); }
            g_modeKey[1].clear();
            g_modeKey[0].hit(now);                  // spasi / X juga meminta mode MANUAL
            break;
        case 'm': case 'M': g_modeKey[0].hit(now); break;
        case 'n': case 'N': g_modeKey[1].hit(now); break;
        case 'q': case 'Q': g_quit = true; break;
        case 0x1b:                              // ESC sendiri = keluar; urutan panah dilewati
            if (i + 1 < n && (buf[i + 1] == '[' || buf[i + 1] == 'O')) { i += 2; }
            else { g_quit = true; }
            break;
        default:
            if (c >= '1' && c <= '8') { g_diagKey[c - '1'].hit(now); }
            break;
        }
    }
}

void pollJoystick(int64_t now, const std::string &dev, int ax, int ay, int btnManual, int btnAuto)
{
    if (g_joyFd < 0 && (now - g_joyTry) > 2000) {      // coba buka tiap 2 detik
        g_joyTry = now;
        g_joyFd = open(dev.c_str(), O_RDONLY | O_NONBLOCK);
        g_rawX = g_rawY = 0;
        g_btnManual = g_btnAuto = false;
        if (g_joyFd >= 0) { g_joyLost = false; }
    }
    if (g_joyFd < 0) { return; }

    js_event ev;
    for (;;) {
        ssize_t r = read(g_joyFd, &ev, sizeof ev);
        if (r == (ssize_t)sizeof ev) {
            int type = ev.type & ~JS_EVENT_INIT;
            if (type == JS_EVENT_AXIS) {
                if (ev.number == ax) { g_rawX = ev.value; }
                if (ev.number == ay) { g_rawY = ev.value; }
            } else if (type == JS_EVENT_BUTTON) {
                if (ev.number == btnManual) { g_btnManual = (ev.value != 0); }
                if (ev.number == btnAuto)   { g_btnAuto   = (ev.value != 0); }
            }
        } else {
            if (r < 0 && errno != EAGAIN && errno != EINTR) {   // mis. ENODEV: joystick dicabut
                close(g_joyFd); g_joyFd = -1; g_rawX = g_rawY = 0;
                g_btnManual = g_btnAuto = false;
                g_joyLost = true;                               // robot diminta kembali ke MANUAL
            }
            break;
        }
    }
}

} // namespace

void Input::init()
{
    if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &g_saved) == 0) {
        termios raw = g_saved;
        raw.c_lflag &= ~(ICANON | ECHO);          // ISIG tetap aktif: Ctrl+C tetap bekerja
        raw.c_cc[VMIN]  = 0;
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        g_rawOn = true;
        std::atexit(restoreTerminal);
    }
}

void Input::configureJoystick(const char *dev, int axisX, int axisY, int btnManual, int btnAuto)
{
    joyDev_ = dev;
    joyAxisX_ = axisX;
    joyAxisY_ = axisY;
    joyBtnManual_ = btnManual;
    joyBtnAuto_   = btnAuto;
}

void Input::shutdown()
{
    restoreTerminal();
    if (g_joyFd >= 0) { close(g_joyFd); g_joyFd = -1; }
}

InputState Input::poll()
{
    InputState st;
    int64_t now = nowMs();

    if (g_rawOn) { readKeys(now); }
    st.quit = g_quit;
    st.btnManual = g_modeKey[0].active(now);
    st.btnAuto   = g_modeKey[1].active(now);

    // tes kanal 1..8
    for (int i = 0; i < 8; i++) {
        if (g_diagKey[i].active(now)) { st.diag = i + 1; }
    }

    // WASD
    float v = 0.0f, w = 0.0f;
    if (g_key[0].active(now)) { v += 1.0f; }
    if (g_key[2].active(now)) { v -= 1.0f; }
    if (g_key[1].active(now)) { w += 1.0f; }    // A = kiri  = +
    if (g_key[3].active(now)) { w -= 1.0f; }    // D = kanan = -
    if (st.diag) {
        st.kbActive = true;
    } else if (v != 0.0f || w != 0.0f) {
        st.kbActive = true;
        st.v = v * KB_SPEED;
        st.w = w * KB_SPEED;
    }

    // Joystick: sumbu X = putar, sumbu Y = maju/mundur (stick atas = nilai negatif)
    pollJoystick(now, joyDev_, joyAxisX_, joyAxisY_, joyBtnManual_, joyBtnAuto_);
    st.joyPresent = (g_joyFd >= 0);
    st.btnManual = st.btnManual || g_btnManual || g_joyLost;
    st.btnAuto   = st.btnAuto   || g_btnAuto;
    if (st.joyPresent) {
        float jv = -axisNorm(g_rawY);
        float jw = -axisNorm(g_rawX);
        if (jv != 0.0f || jw != 0.0f) {
            st.joyActive = true;
            if (!st.kbActive) { st.v = jv; st.w = jw; }
        }
    }
    return st;
}

