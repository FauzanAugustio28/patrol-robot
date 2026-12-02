// input.h - membaca kontroler manual (Linux, /dev/input/jsN)
#pragma once
#include <cstdint>
#include <string>

struct InputState {
    float v = 0.0f;               // maju(+) / mundur(-)       -1..+1
    float w = 0.0f;               // putar kiri(+) / kanan(-)  -1..+1
    bool  btnManual     = false;  // R1: minta mode MANUAL
    bool  btnAuto       = false;  // R2: minta mode AUTO
    bool  manualActive  = false;
    bool  manualPresent = false;
};

class Input {
public:
    Input() = default;
    ~Input() { shutdown(); }
    Input(const Input &) = delete;
    Input &operator=(const Input &) = delete;

    void configureManual(const std::string &dev, int axisX, int axisY, int btnManual, int btnAuto);
    InputState poll();
    void shutdown();

private:
    void closeDevice(bool lost);
    void pollManual(int64_t now);

    std::string dev_ = "/dev/input/js0";
    int axisX_ = 0, axisY_ = 1;
    int btnManualIdx_ = 5, btnAutoIdx_ = 7;     // R1, R2 pada PS3/PS4 (cek dengan jstest)

    int     fd_ = -1;
    bool    tried_ = false;
    int64_t lastTryMs_ = 0;
    int     rawX_ = 0, rawY_ = 0;
    bool    btnManual_ = false, btnAuto_ = false;
    bool    manualLost_ = false;
};
