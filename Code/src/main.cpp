#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include "Config.h"
#include "Encoder.h"
#include "State.h"
#include "Motor.h"
#include "MotorController.h"
#include "PendulumController.h"
#include "Calibration.h"
#include "Telemetry.h"
#include "SpeedFilter.h"
#include "PendulumVelocityFilter.h"

QuadratureEncoder wagonEncoder(Pins::WAGON_ENC_A, Pins::WAGON_ENC_B);
QuadratureEncoder pendulumEncoder(Pins::PENDULUM_ENC_A, Pins::PENDULUM_ENC_B);
BTS7960Motor motor;
MotorController motorController(motor);
PendulumPIDController pendulumController;
HomingCalibration homing(motorController, wagonEncoder);
Telemetry telemetry;
SpeedFilter wagonSpeedFilter;
PendulumVelocityFilter pendulumVelocityFilter;

SystemState state;
SemaphoreHandle_t stateMutex = nullptr;

static int32_t previousWagonCount = 0;
static int32_t previousPendulumCount = 0;
static float previousWagonPosition = 0.0f;
static float previousPendulumAngle = 0.0f;
static int32_t pendulumZeroCount = 0;

// UART speed-command state. Used only when ACTIVE_MODE == Mode::UART.
// The host sends one numeric value per line, e.g. 0.25\n or -0.10\n.
static float uartTargetVelocityMps = 0.0f;
static uint32_t lastVelocityCommandMs = 0;
static char uartRxBuffer[48];
static size_t uartRxLength = 0;
static bool uartRxOverflow = false;

// Startup sequence states: 0 = initial wagon motion, 1 = 7 s pause, 2 = normal control.
int status = 0;
static uint32_t startupPauseStartMs = 0;

static void processUartLine(const char* line) {
    // In UART mode, accept only a plain numeric velocity in m/s.
    // Examples: 0.25, -0.10, 0
    char* endPtr = nullptr;
    const float requestedVelocity = strtof(line, &endPtr);

    if (endPtr == line || *endPtr != '\0' || !isfinite(requestedVelocity)) {
        Serial.println("UART: expected a numeric velocity (m/s)");
        return;
    }

    uartTargetVelocityMps = constrain(
        requestedVelocity,
        -ControlConfig::MAX_WAGON_SPEED_MPS,
         ControlConfig::MAX_WAGON_SPEED_MPS);

    lastVelocityCommandMs = millis();
}

static void pollUartCommands() {
    // Do not consume UART input in local-controller mode.
    if (ControlConfig::ACTIVE_MODE != ControlConfig::Mode::UART) {
        return;
    }

    while (Serial2.available() > 0) {
        const char c = (char)Serial2.read();

        if (c == '\r') {
            continue;
        }

        if (c == '\n') {
            if (!uartRxOverflow && uartRxLength > 0) {
                uartRxBuffer[uartRxLength] = '\0';
                processUartLine(uartRxBuffer);
            }
            uartRxLength = 0;
            uartRxOverflow = false;
            continue;
        }

        if (uartRxLength < sizeof(uartRxBuffer) - 1) {
            uartRxBuffer[uartRxLength++] = c;
        } else {
            uartRxOverflow = true;
        }
    }

    // Fail-safe: if the host stops refreshing the setpoint, command zero speed.
    if ((uint32_t)(millis() - lastVelocityCommandMs) >
        ControlConfig::UART_COMMAND_TIMEOUT_MS) {
        uartTargetVelocityMps = 0.0f;
    }
}

static void updateMeasurements(float dt, uint32_t nowUs) {
    const int32_t wc = wagonEncoder.read();
    const int32_t pc = pendulumEncoder.read();
    
    const float x = (float)wc * Mechanics::WAGON_ENCODER_COEFF *
                    Mechanics::WAGON_DIRECTION_SIGN;

    const float angle = ((float)(pc - pendulumZeroCount) /
        Mechanics::PENDULUM_COUNTS_PER_REV) * 360.0f *
        Mechanics::PENDULUM_DIRECTION_SIGN +
        Mechanics::PENDULUM_ZERO_OFFSET_DEG;

    state.wagonPositionM = x;
    state.wagonVelocityMps = wagonSpeedFilter.update(x, dt);
    state.pendulumAngleDeg = angle;
    state.pendulumAngularVelocityDps =
        pendulumVelocityFilter.update(pc, nowUs, dt);
    
    Serial.printf("ang Velocity: %0.5f \n", state.pendulumAngularVelocityDps);
}

static void controlTask(void* parameter) {
    (void)parameter;
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(
        (ControlConfig::CONTROL_PERIOD_US + 999U) / 1000U);
    uint32_t lastUs = micros();

    for (;;) {
        vTaskDelayUntil(&lastWake, periodTicks);
        const uint32_t nowUs = micros();
        float dt = (nowUs - lastUs) * 1e-6f;
        lastUs = nowUs;
        if (dt <= 0.0f || dt > 0.03f) dt = 0.005f;

        pollUartCommands();

        xSemaphoreTake(stateMutex, portMAX_DELAY);
        updateMeasurements(dt, nowUs);

        if (!state.homed || state.fault) {
            motorController.stop();
            state.targetVelocityMps = 0.0f;
            state.motorPwm = 0.0f;
            xSemaphoreGive(stateMutex);
            continue;
        }

        if (((fabsf(state.wagonPositionM) > ControlConfig::MAX_WAGON_POSITION_M - 0.05) && state.targetVelocityMps > 0) || ((fabsf(state.wagonPositionM) <= 0.05) && state.targetVelocityMps < 0)) {
            state.fault = true;
            state.motorPwm = 0.0f;
            state.targetVelocityMps = 0.0f;
            motorController.stop();
            xSemaphoreGive(stateMutex);
            continue;
        }
        if (status == 0) {
            if (state.wagonPositionM <
                ControlConfig::MAX_WAGON_POSITION_M / 2.0f) {
                state.targetVelocityMps = 0.15f;
                state.motorPwm = motorController.update(
                    state.targetVelocityMps, state.wagonVelocityMps, dt);
            } 
            else {
                status = 1;
                startupPauseStartMs = millis();
                motorController.stop();
                state.targetVelocityMps = 0.0f;
                state.motorPwm = 0.0f;
            }
        }
        else if (status == 1) {
            // Non-blocking 7-second pause. Do not block ControlTask or hold
            // stateMutex during the pause.
            motorController.stop();
            state.targetVelocityMps = 0.0f;
            state.motorPwm = 0.0f;

            if ((uint32_t)(millis() - startupPauseStartMs) >= 7000U) {
                status = 2;
                pendulumController.reset();
                motorController.reset();
            }
        }
        else {
            float target = 0.0f;

            if (ControlConfig::ACTIVE_MODE == ControlConfig::Mode::UART) {
                // UART mode: the host supplies only the wagon velocity setpoint.
                // The ESP32 still closes the motor-speed loop locally.
                target = uartTargetVelocityMps;
            } else {
                // MANUAL mode: run the locally implemented pendulum controller.
                target = pendulumController.compute(
                    state.wagonPositionM, state.wagonVelocityMps,
                    state.pendulumAngleDeg,
                    state.pendulumAngularVelocityDps, dt);
            }

            state.targetVelocityMps = target;
            state.motorPwm = motorController.update(
                target, state.wagonVelocityMps, dt);
        }
        xSemaphoreGive(stateMutex);
    }
}

static void telemetryTask(void* parameter) {
    (void)parameter;
    const TickType_t delayTicks = pdMS_TO_TICKS(ControlConfig::TELEMETRY_PERIOD_MS);
    for (;;) {
        SystemState snapshot;
        xSemaphoreTake(stateMutex, portMAX_DELAY);
        snapshot = state;
        xSemaphoreGive(stateMutex);
        telemetry.send(snapshot);
        vTaskDelay(delayTicks);
    }
}

void setup() {
    Serial.begin(115200);
    wagonEncoder.begin();
    pendulumEncoder.begin();
    motor.begin();
    telemetry.begin();
    stateMutex = xSemaphoreCreateMutex();
    if (stateMutex == nullptr) {
        Serial.println("ERROR: Could not create state mutex.");
        motor.enable(false);
        while (true) delay(1000);
    }

    Serial.println("Starting wagon homing...");
    bool homed = homing.run();
    state.homed = homed;

    if (!homed && ControlConfig::STOP_IF_HOME_NOT_FOUND) {
        state.fault = true;
        motor.enable(false);
        Serial.println("ERROR: Homing failed. Check switch, wiring and homing direction.");
    } else {
        delay(10000);
        pendulumZeroCount = 0; // configure physical pendulum zero in Config.h
        previousWagonPosition = 0.0f;
        previousPendulumAngle = 0.0f;
        pendulumEncoder.write(0);
        previousWagonCount = wagonEncoder.read();
        previousPendulumCount = pendulumEncoder.read();
        pendulumController.begin();
        motorController.reset();
        Serial.println("Homing complete. Control is armed.");
        delay(5000);
    }

    // Start the estimator clock immediately before the control task so the
    // initial 25 ms window is not contaminated by the startup delay.
    pendulumVelocityFilter.reset(pendulumEncoder.read(), micros());

    xTaskCreatePinnedToCore(controlTask, "ControlTask", 4096, nullptr, 3, nullptr, 1);
    xTaskCreatePinnedToCore(telemetryTask, "TelemetryTask", 3072, nullptr, 1, nullptr, 0);
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
