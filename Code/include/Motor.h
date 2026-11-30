#pragma once
#include <Arduino.h>

class BTS7960Motor {
public:
    void begin();
    void enable(bool on);
    void setSignedPwm(float pwm);
    void stop();
private:
    bool _enabled = false;
};
