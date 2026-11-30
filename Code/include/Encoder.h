#pragma once
#include <Arduino.h>

class QuadratureEncoder {
public:
    QuadratureEncoder(uint8_t pinA, uint8_t pinB);
    void begin();
    int32_t read() const;
    void write(int32_t value);
private:
    uint8_t _pinA, _pinB;
    volatile int32_t _count = 0;
    static void IRAM_ATTR isrA0();
    static void IRAM_ATTR isrB0();
    static void IRAM_ATTR isrA1();
    static void IRAM_ATTR isrB1();
    static QuadratureEncoder* _instances[2];
    uint8_t _slot = 0;
    void IRAM_ATTR handleA();
    void IRAM_ATTR handleB();
};
