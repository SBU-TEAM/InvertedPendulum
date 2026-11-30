#include "Motor.h"
#include "Config.h"

void BTS7960Motor::begin() {
    pinMode(Pins::MOTOR_R_DIR, OUTPUT);
    pinMode(Pins::MOTOR_L_DIR, OUTPUT);
    ledcSetup(Runtime::MOTOR_PWM_CHANNEL, Runtime::MOTOR_PWM_FREQ,
              Runtime::MOTOR_PWM_RESOLUTION);
    ledcAttachPin(Pins::MOTOR_PWM, Runtime::MOTOR_PWM_CHANNEL);
    stop();
    enable(true);
}
void BTS7960Motor::enable(bool on) {
    _enabled = on;
    digitalWrite(Pins::MOTOR_R_DIR, on ? HIGH : LOW);
    digitalWrite(Pins::MOTOR_L_DIR, on ? HIGH : LOW);
    if (!on) stop();
}
void BTS7960Motor::setSignedPwm(float pwm) {
    if (!_enabled) { stop(); return; }
    pwm = constrain(pwm, -ControlConfig::MAX_MOTOR_PWM,
                     ControlConfig::MAX_MOTOR_PWM);
    uint32_t duty = (uint32_t)fabsf(pwm);
    if (pwm > 0.0f) {
        digitalWrite(Pins::MOTOR_R_DIR, LOW);
        digitalWrite(Pins::MOTOR_L_DIR, HIGH);
        ledcWrite(Runtime::MOTOR_PWM_CHANNEL, duty);
    } else if (pwm < 0.0f) {
        digitalWrite(Pins::MOTOR_R_DIR, HIGH);
        digitalWrite(Pins::MOTOR_L_DIR, LOW);
        ledcWrite(Runtime::MOTOR_PWM_CHANNEL, duty);
    } else stop();
}
void BTS7960Motor::stop() {
    digitalWrite(Pins::MOTOR_R_DIR, LOW);
    digitalWrite(Pins::MOTOR_L_DIR, LOW);
    ledcWrite(Runtime::MOTOR_PWM_CHANNEL, 0);
}
