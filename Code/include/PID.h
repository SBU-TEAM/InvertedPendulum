#pragma once
#include <Arduino.h>

class PID {
public:
    PID(float kp, float ki, float kd, float outMin, float outMax,
        float integralMin, float integralMax);
    float compute(float setpoint, float measurement, float dt);
    void reset();
    void setTunings(float kp, float ki, float kd);
private:
    float _kp, _ki, _kd;
    float _outMin, _outMax, _iMin, _iMax;
    float _integral = 0.0f;
    float _previousError = 0.0f;
    bool _first = true;
};
