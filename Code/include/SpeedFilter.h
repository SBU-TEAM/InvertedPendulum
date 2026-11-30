
#pragma once

class SpeedFilter {
private:
    float previousPosition = 0.0f;
    float filteredVelocity = 0.0f;
    bool initialized = false;

public:
    float update(float position, float dt) {

        if (dt <= 0.0f) {
            return filteredVelocity;
        }

        // First sample
        if (!initialized) {
            previousPosition = position;
            filteredVelocity = 0.0f;
            initialized = true;
            return filteredVelocity;
        }

        // Raw velocity from encoder position
        float rawVelocity =
            (position - previousPosition) / dt;

        previousPosition = position;

        // Low-pass filter
        constexpr float TAU = 0.02f;

        float alpha = dt / (TAU + dt);

        filteredVelocity +=
            alpha * (rawVelocity - filteredVelocity);

        return filteredVelocity;
    }

    void reset(float position = 0.0f) {
        previousPosition = position;
        filteredVelocity = 0.0f;
        initialized = true;
    }

    float getVelocity() const {
        return filteredVelocity;
    }
};
