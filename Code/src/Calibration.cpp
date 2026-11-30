#include "Calibration.h"
#include "Config.h"
#include <Arduino.h>
#include <math.h>

HomingCalibration::HomingCalibration(MotorController& motorController,
                                     QuadratureEncoder& encoder)
    : _motorController(motorController), _encoder(encoder) {}

bool HomingCalibration::switchActive() const {
    // NO switch wired between GPIO and GND, with INPUT_PULLUP.
    return digitalRead(Pins::HOME_SWITCH) == LOW;
}

bool HomingCalibration::run() {
    pinMode(Pins::HOME_SWITCH, INPUT_PULLUP);
    _motorController.reset();

    const int32_t startCount = _encoder.read();
    int32_t previousCount = startCount;
    uint32_t previousUs = micros();

    // If already on the switch, stop and confirm the contact is stable.
    if (switchActive()) {
        _motorController.stop();
        delay(30);
        if (switchActive()) {
            _encoder.write(0);
            return true;
        }
        _motorController.reset();
        previousCount = _encoder.read();
        previousUs = micros();
    }

    while (true) {
        if (switchActive()) {
            // Stop during debounce so the carriage does not keep pushing
            // against the mechanical switch while its state is confirmed.
            _motorController.stop();
            delay(30);
            if (switchActive()) {
                _encoder.write(0);
                return true;
            }

            // Contact bounced: restart the speed controller cleanly.
            _motorController.reset();
            previousCount = _encoder.read();
            previousUs = micros();
            continue;
        }

        const int32_t currentCount = _encoder.read();

        const uint32_t nowUs = micros();
        float dt = (uint32_t)(nowUs - previousUs) * 1.0e-6f;
        if (dt <= 0.0f || dt > 0.05f) {
            dt = 0.005f;
        }

        const float measuredVelocity =
            ((currentCount - previousCount) * Mechanics::WAGON_ENCODER_COEFF *
             Mechanics::WAGON_DIRECTION_SIGN) / dt;
        // Move toward home at a fixed target velocity using the same
        // closed-loop motor speed controller used during normal operation.
        Serial.printf("wagon speed: %.5f \n", measuredVelocity);
        _motorController.update(-ControlConfig::HOMING_SPEED_MPS,
                                measuredVelocity, dt);

        previousCount = currentCount;
        previousUs = nowUs;

        delay(5); // approximately 200 Hz homing speed-control loop
    }

    _motorController.stop();
    return false;
}
