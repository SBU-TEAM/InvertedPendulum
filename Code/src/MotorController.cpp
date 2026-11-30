#include "MotorController.h"
#include "Config.h"
#include <math.h>

MotorController::MotorController(BTS7960Motor& motor)
    : _motor(motor),
      _pid(ControlConfig::MOTOR_KP, ControlConfig::MOTOR_KI,
           ControlConfig::MOTOR_KD, -ControlConfig::MAX_MOTOR_PWM,
           ControlConfig::MAX_MOTOR_PWM, -2.0f, 2.0f) {}

float MotorController::update(float target, float measured, float dt) {
    target = constrain(target, -ControlConfig::MAX_WAGON_SPEED_MPS,
                       ControlConfig::MAX_WAGON_SPEED_MPS);
    float ff = 0.0f;
    if (fabsf(target) > 0.005f) {
        ff = MotorController::feedforward(target);
    }
    float pwm = ff + _pid.compute(target, measured, dt);

    pwm = constrain(pwm, -ControlConfig::MAX_MOTOR_PWM,
                     ControlConfig::MAX_MOTOR_PWM);
    _motor.setSignedPwm(pwm);
    return pwm;
}

float MotorController::feedforward(float targetSpeed) {
    if (targetSpeed > 0) {
        return 460.07f * targetSpeed + 541.65f;
    }

    else if (targetSpeed < 0) {
        return 481.81f * targetSpeed - 540.09F;
    }

    return 0.0f;
}

void MotorController::reset() { _pid.reset(); }
void MotorController::stop() { _motor.stop(); _pid.reset(); }
