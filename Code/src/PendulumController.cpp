#include "PendulumController.h"
#include "Config.h"
#include <Arduino.h>
#include <cmath>

void PendulumPIDController::begin() { reset(); }

float PendulumPIDController::compute(float wagonPositionM,
                                     float wagonVelocityMps,
                                     float angleDeg,
                                     float angularVelocityDps,
                                     float dt) {
    if (dt <= 0.0f) return 0.0f;

    // Angle PID generates desired cart velocity. Verify sign on the real rig:
    // a small positive angle must command motion that moves the pivot under the COM.
    _integral = constrain(_integral + angleDeg * dt, -20.0f, 20.0f);
    float derivative = _first ? angularVelocityDps
                              : (angleDeg - _previousAngle) / dt;
    _first = false;
    _previousAngle = angleDeg;
    
    float normalized_angle = fmod(angleDeg, 360);
    float error = 0;
    if(normalized_angle >= 0){
        error = 180 - normalized_angle;
    }
    else{
        error = 180 - (360 - fabs(normalized_angle));
    }
    

    float targetVelocity = wagonVelocityMps + (ControlConfig::PENDULUM_KP * error * dt);

    return constrain(targetVelocity, -ControlConfig::MAX_WAGON_SPEED_MPS,
                     ControlConfig::MAX_WAGON_SPEED_MPS);
}
void PendulumPIDController::reset() {
    _integral = 0.0f; _previousAngle = 0.0f; _first = true;
}
