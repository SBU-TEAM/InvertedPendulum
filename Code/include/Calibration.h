#pragma once
#include "MotorController.h"
#include "Encoder.h"

class HomingCalibration {
public:
    HomingCalibration(MotorController& motorController,
                      QuadratureEncoder& wagonEncoder);
    bool run();

private:
    MotorController& _motorController;
    QuadratureEncoder& _encoder;
    bool switchActive() const;
};
