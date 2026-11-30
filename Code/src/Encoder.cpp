#include "Encoder.h"

QuadratureEncoder* QuadratureEncoder::_instances[2] = {nullptr, nullptr};

QuadratureEncoder::QuadratureEncoder(uint8_t pinA, uint8_t pinB)
    : _pinA(pinA), _pinB(pinB) {
    if (!_instances[0]) { _slot = 0; _instances[0] = this; }
    else { _slot = 1; _instances[1] = this; }
}

void QuadratureEncoder::begin() {
    pinMode(_pinA, INPUT);
    pinMode(_pinB, INPUT);
    if (_slot == 0) {
        attachInterrupt(digitalPinToInterrupt(_pinA), isrA0, CHANGE);
        attachInterrupt(digitalPinToInterrupt(_pinB), isrB0, CHANGE);
    } else {
        attachInterrupt(digitalPinToInterrupt(_pinA), isrA1, CHANGE);
        attachInterrupt(digitalPinToInterrupt(_pinB), isrB1, CHANGE);
    }
}
int32_t QuadratureEncoder::read() const {
    noInterrupts(); int32_t v = _count; interrupts(); return v;
}
void QuadratureEncoder::write(int32_t value) {
    noInterrupts(); _count = value; interrupts();
}
void IRAM_ATTR QuadratureEncoder::handleA() {
    bool a = digitalRead(_pinA), b = digitalRead(_pinB);
    _count += (a == b) ? 1 : -1;
}
void IRAM_ATTR QuadratureEncoder::handleB() {
    bool a = digitalRead(_pinA), b = digitalRead(_pinB);
    _count += (a != b) ? 1 : -1;
}
void IRAM_ATTR QuadratureEncoder::isrA0() { if (_instances[0]) _instances[0]->handleA(); }
void IRAM_ATTR QuadratureEncoder::isrB0() { if (_instances[0]) _instances[0]->handleB(); }
void IRAM_ATTR QuadratureEncoder::isrA1() { if (_instances[1]) _instances[1]->handleA(); }
void IRAM_ATTR QuadratureEncoder::isrB1() { if (_instances[1]) _instances[1]->handleB(); }
