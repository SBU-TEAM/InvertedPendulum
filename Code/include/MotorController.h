#pragma once
#include "PID.h"
#include "Motor.h"

class MotorController {
public:
    MotorController(BTS7960Motor& motor);
    float update(float targetVelocityMps, float measuredVelocityMps, float dt);
    float feedforward(float targetSpeed);
    void reset();
    void stop();
private:
    BTS7960Motor& _motor;
    PID _pid;
};
