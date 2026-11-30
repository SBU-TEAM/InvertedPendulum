#pragma once
#include <Arduino.h>

struct SystemState {
    float wagonPositionM = 0.0f;
    float wagonVelocityMps = 0.0f;
    float pendulumAngleDeg = 0.0f;
    float pendulumAngularVelocityDps = 0.0f;
    float targetVelocityMps = 0.0f;
    float motorPwm = 0.0f;
    bool homed = false;
    bool fault = false;
};
