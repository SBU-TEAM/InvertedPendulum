#pragma once
#include "State.h"

class Telemetry {
public:
    void begin();
    void send(const SystemState& state);
};
