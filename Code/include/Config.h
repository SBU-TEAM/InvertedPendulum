#pragma once
#include <Arduino.h>

// ---------------- Pin map ----------------
// ESP32 classic. GPIO34-39 are input-only and have no internal pullups.
// Add external pullups for encoder A/B signals if required by the encoder.
namespace Pins {
    constexpr uint8_t WAGON_ENC_A = 36;
    constexpr uint8_t WAGON_ENC_B = 39;
    constexpr uint8_t PENDULUM_ENC_A = 35;
    constexpr uint8_t PENDULUM_ENC_B = 34;

    // BTS7960: RPWM/LPWM are PWM inputs; R_EN/L_EN are enable inputs.
    constexpr uint8_t MOTOR_PWM = 27;
    constexpr uint8_t MOTOR_R_DIR  = 25;
    constexpr uint8_t MOTOR_L_DIR  = 26;

    constexpr uint8_t HOME_SWITCH = 32; // NO switch to GND; INPUT_PULLUP

    // UART2 connection to the host PC (ESP32 classic default pins).
    // Connect ESP32 TX to USB-UART RX, ESP32 RX to USB-UART TX, and share GND.
    constexpr uint8_t UART2_RX = 16;
    constexpr uint8_t UART2_TX = 17;
}

// ---------------- Mechanical calibration ----------------
namespace Mechanics {
    // Wagon encoder assumed 200 PPR, x4 decoding.
    // constexpr float MOTOR_ENCODER_PPR = 200.0f; // pulses/channel/revolution
    // constexpr float QUADRATURE_FACTOR = 4.0f;
    constexpr float WAGON_ENCODER_COEFF = 0.00004985f; //Encoder count to Meter

    // Pendulum encoder assumed 200 PPR, x4 decoding.
    constexpr float PENDULUM_ENCODER_PPR = 200.0f;
    constexpr float PENDULUM_QUADRATURE_FACTOR = 4.0f;
    constexpr float PENDULUM_COUNTS_PER_REV =
        PENDULUM_ENCODER_PPR * PENDULUM_QUADRATURE_FACTOR;

    // Adjust sign and zero offset after checking the physical installation.
    constexpr float WAGON_DIRECTION_SIGN = -1.0f;
    constexpr float PENDULUM_DIRECTION_SIGN = 1.0f;
    constexpr float PENDULUM_ZERO_OFFSET_DEG = 0.0f;
}

// ---------------- Control and safety ----------------
namespace ControlConfig {
    // Select the active control source here. This is fixed in firmware;
    // the host computer cannot change it over UART.
    enum class Mode : uint8_t {
        UART,   // Receive a numeric wagon-speed setpoint from the host
        MANUAL  // Run the local pendulum controller below
    };

    // Change this one line to Mode::MANUAL to use the local pendulum controller.
    constexpr Mode ACTIVE_MODE = Mode::UART;

    constexpr uint32_t CONTROL_PERIOD_US = 5000; // 200 Hz
    constexpr uint32_t TELEMETRY_PERIOD_MS = 50; // 20 Hz
    constexpr uint32_t SERIAL_BAUD = 115200;

    // UART watchdog: the host must periodically send a numeric speed setpoint.
    constexpr uint32_t UART_COMMAND_TIMEOUT_MS = 500;

    constexpr float MAX_WAGON_SPEED_MPS = 1.5f; // 150 cm/s
    constexpr float MAX_MOTOR_PWM = 1023.0f;

    // Homing: low-speed open-loop movement toward the NO switch.
    constexpr float HOMING_SPEED_MPS = 0.06f;

    // Startup calibration assumes the pendulum encoder's zero is configured
    // mechanically/electronically. The homing switch only establishes wagon x=0.
    constexpr bool STOP_IF_HOME_NOT_FOUND = true;

    constexpr float MOTOR_KP = 300.0f;
    constexpr float MOTOR_KI = 1050.0f;
    constexpr float MOTOR_KD = 0.0f;

    constexpr float PENDULUM_KP = 0.5f;
    constexpr float PENDULUM_KI = 0.0f;
    constexpr float PENDULUM_KD = 0.0f;

    constexpr float MAX_WAGON_POSITION_M = 0.88f; // software travel limit from home
}

// ---------------- Runtime ----------------
namespace Runtime {
constexpr uint8_t MOTOR_PWM_CHANNEL = 0;
constexpr uint32_t MOTOR_PWM_FREQ = 10000;
constexpr uint8_t MOTOR_PWM_RESOLUTION = 10;
}
