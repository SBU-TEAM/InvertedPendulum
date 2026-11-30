#include "PID.h"

PID::PID(float kp, float ki, float kd, float outMin, float outMax,
         float integralMin, float integralMax)
    : _kp(kp), _ki(ki), _kd(kd), _outMin(outMin), _outMax(outMax),
      _iMin(integralMin), _iMax(integralMax) {}

float PID::compute(float setpoint, float measurement, float dt) {
    if (dt <= 0.0f) return 0.0f;
    const float error = setpoint - measurement;
    _integral = constrain(_integral + error * dt, _iMin, _iMax);
    const float derivative = _first ? 0.0f : (error - _previousError) / dt;
    
    _first = false;
    _previousError = error;

    return constrain(_kp * error + _ki * _integral + _kd * derivative,
                     _outMin, _outMax);
}
void PID::reset() {
    _integral = 0.0f; _previousError = 0.0f; _first = true;
}
void PID::setTunings(float kp, float ki, float kd) {
    _kp = kp; _ki = ki; _kd = kd; reset();
}
