#pragma once

#include <Arduino.h>
#include <stdint.h>
#include "Config.h"

// Estimates pendulum angular velocity from encoder-count displacement over a
// fixed time window, then applies a first-order low-pass filter.
class PendulumVelocityFilter {
public:
    static constexpr uint8_t WINDOW_SAMPLES = 6; // 6 samples at 5 ms = 25 ms span
    static constexpr float FILTER_TAU_S = 0.020f;

    void reset(int32_t initialCount, uint32_t initialTimeUs) {
        for (uint8_t i = 0; i < WINDOW_SAMPLES; ++i) {
            _counts[i] = 0;
            _timesUs[i] = 0;
        }

        _counts[0] = initialCount;
        _timesUs[0] = initialTimeUs;
        _nextIndex = 1;
        _sampleCount = 1;
        _rawVelocityDps = 0.0f;
        _filteredVelocityDps = 0.0f;
        _filterInitialized = false;
    }

    float update(int32_t currentCount, uint32_t currentTimeUs, float dt) {
        _counts[_nextIndex] = currentCount;
        _timesUs[_nextIndex] = currentTimeUs;

        _nextIndex = (_nextIndex + 1U) % WINDOW_SAMPLES;
        if (_sampleCount < WINDOW_SAMPLES) {
            ++_sampleCount;
        }

        // Wait until the complete measurement window has elapsed.
        if (_sampleCount < WINDOW_SAMPLES) {
            _rawVelocityDps = 0.0f;
            _filteredVelocityDps = 0.0f;
            return _filteredVelocityDps;
        }

        // After advancing _nextIndex, it points to the oldest sample.
        const uint8_t oldestIndex = _nextIndex;
        const uint8_t newestIndex = (_nextIndex + WINDOW_SAMPLES - 1U) % WINDOW_SAMPLES;
        const uint32_t elapsedUs = _timesUs[newestIndex] - _timesUs[oldestIndex];

        if (elapsedUs == 0U) {
            return _filteredVelocityDps;
        }

        const int32_t deltaCount = _counts[newestIndex] - _counts[oldestIndex];
        const float deltaAngleDeg =
            ((float)deltaCount * 360.0f / Mechanics::PENDULUM_COUNTS_PER_REV) *
            Mechanics::PENDULUM_DIRECTION_SIGN;
        const float elapsedSeconds = (float)elapsedUs * 1.0e-6f;
        _rawVelocityDps = deltaAngleDeg / elapsedSeconds;

        if (!_filterInitialized) {
            _filteredVelocityDps = _rawVelocityDps;
            _filterInitialized = true;
        } else if (dt > 0.0f) {
            const float alpha = dt / (FILTER_TAU_S + dt);
            _filteredVelocityDps += alpha * (_rawVelocityDps - _filteredVelocityDps);
        }

        return _filteredVelocityDps;
    }

    float rawVelocityDps() const { return _rawVelocityDps; }
    float filteredVelocityDps() const { return _filteredVelocityDps; }
    bool ready() const { return _sampleCount >= WINDOW_SAMPLES; }

private:
    int32_t _counts[WINDOW_SAMPLES] = {};
    uint32_t _timesUs[WINDOW_SAMPLES] = {};
    uint8_t _nextIndex = 0;
    uint8_t _sampleCount = 0;
    float _rawVelocityDps = 0.0f;
    float _filteredVelocityDps = 0.0f;
    bool _filterInitialized = false;
};
