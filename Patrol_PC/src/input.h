// input.h - membaca keyboard WASD dan joystick PS3/PS4 (Linux, /dev/input/jsN)
#pragma once
#include <string>

struct InputState {
    float v = 0.0f;            // maju(+) / mundur(-)       -1..+1
    float w = 0.0f;            // putar kiri(+) / kanan(-)  -1..+1
    int   diag = 0;            // tes kanal: tahan tombol 1..8 (0 = normal)
    bool  btnManual  = false;  // R1 (atau M / SPASI / X): minta mode MANUAL
    bool  btnAuto    = false;  // R2 (atau N): minta mode AUTO
    bool  kbActive   = false;
    bool  joyActive  = false;
    bool  joyPresent = false;
    bool  quit       = false;
};

class Input {
public:
    void init();
    void configureJoystick(const char *dev, int axisX, int axisY, int btnManual, int btnAuto);
    InputState poll();
    void shutdown();

private:
    std::string joyDev_ = "/dev/input/js0";
    int joyAxisX_ = 0, joyAxisY_ = 1;
    int joyBtnManual_ = 5, joyBtnAuto_ = 7;     // R1, R2 pada PS3/PS4 (cek dengan jstest)
};
