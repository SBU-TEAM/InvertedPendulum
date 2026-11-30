#pragma once

// Interface deliberately independent of the motor speed controller.
// Every implementation must return a desired wagon velocity in m/s.
class IPendulumController {
public:
    virtual ~IPendulumController() = default;
    virtual void begin() = 0;
    virtual float compute(float wagonPositionM,
                          float wagonVelocityMps,
                          float pendulumAngleDeg,
                          float pendulumAngularVelocityDps,
                          float dt) = 0;
    virtual void reset() = 0;
};

class PendulumPIDController : public IPendulumController {
public:
    void begin() override;
    float compute(float wagonPositionM, float wagonVelocityMps,
                  float pendulumAngleDeg,
                  float pendulumAngularVelocityDps,
                  float dt) override;
    void reset() override;
private:
    float _integral = 0.0f;
    float _previousAngle = 0.0f;
    bool _first = true;
};
