# ESP32-Based Linear Inverted Pendulum

This repository contains the firmware and supporting design files for a linear inverted pendulum (cart-pole) system. An ESP32 controls a DC motor through a BTS7960 motor driver. Incremental quadrature encoders measure the cart position and pendulum angle.

This document is intended to help a new user understand the hardware, navigate the firmware, bring up the system, run experiments, and extend the control architecture with a custom pendulum controller.

> **Documentation note:** This guide describes the project structure and operating sequence. The board photograph and mechanical CAD files should be added to the repository in the locations specified below. Their folders are prepared, but the image and CAD assets were not included in the archive supplied for this documentation update.

---

## Table of Contents

- [1. Project Overview](#1-project-overview)
- [2. Control Board and I/O Headers](#2-control-board-and-io-headers)
- [3. Mechanical Design Files](#3-mechanical-design-files)
- [4. Repository Structure](#4-repository-structure)
- [5. Hardware Overview and Connections](#5-hardware-overview-and-connections)
- [6. Configuration Parameters](#6-configuration-parameters)
- [7. Firmware Architecture](#7-firmware-architecture)
- [8. Startup Sequence and Homing](#8-startup-sequence-and-homing)
- [9. Sensor Measurements and Velocity Filtering](#9-sensor-measurements-and-velocity-filtering)
- [10. Motor Driver and Velocity Controller](#10-motor-driver-and-velocity-controller)
- [11. Pendulum Controller Interface and Inheritance](#11-pendulum-controller-interface-and-inheritance)
- [12. Operating Modes: UART and MANUAL](#12-operating-modes-uart-and-manual)
- [13. UART Telemetry](#13-uart-telemetry)
- [14. FreeRTOS Tasks](#14-freertos-tasks)
- [15. Safety Considerations](#15-safety-considerations)
- [16. Building, Flashing, and Running Experiments](#16-building-flashing-and-running-experiments)
- [17. Troubleshooting](#17-troubleshooting)

---

## 1. Project Overview

The plant consists of a cart that moves along a linear rail and a pendulum attached to the cart. A DC motor drives the cart. One incremental encoder measures cart displacement, while a second encoder measures the pendulum angle.

The ESP32 performs the following tasks:

1. Reads the cart and pendulum encoders.
2. Calculates cart position, cart velocity, pendulum angle, and pendulum angular velocity.
3. Filters the measured cart velocity.
4. Runs the cart velocity controller.
5. Runs the local pendulum controller when `MANUAL` mode is selected.
6. Receives a numeric cart-velocity setpoint from a host computer when `UART` mode is selected.
7. Streams system telemetry to the host computer over UART.
8. Executes the startup sequence, including homing and moving the cart to its initial operating position.

The control architecture separates the pendulum controller from the motor velocity controller:

- **Pendulum controller:** Uses the measured system state to calculate a desired cart velocity.
- **Motor velocity controller:** Tracks the desired cart velocity and generates the signed PWM command for the motor driver.

This separation makes it possible to replace the pendulum control algorithm without redesigning the motor velocity loop.

### High-level signal flow

```mermaid
flowchart TD
    A[Cart Encoder] --> C[Measurement Update]
    B[Pendulum Encoder] --> C
    C --> D[Cart Position and Pendulum Angle]
    C --> E[Raw Cart Velocity]
    E --> F[Low-Pass Speed Filter]
    D --> G{Selected Control Mode}
    F --> G
    H[Host Numeric Setpoint] --> G
    G --> I[Desired Cart Velocity]
    I --> J[Motor Velocity Controller]
    F --> J
    J --> K[Feedforward + PID]
    K --> L[BTS7960 Driver]
    L --> M[DC Motor and Cart]
    C --> N[System State]
    I --> N
    J --> N
    N --> O[UART Telemetry]
```

---

## 2. Control Board and I/O Headers

Add a photograph of the assembled controller board with every input and output header identified. The image should clearly show connector names, signal names, ESP32 GPIO numbers, supply pins, and ground connections.


![Control board with labeled input and output headers](Images/control-board-pinout.jpg)

### Firmware pin map

The following table lists the GPIO assignments defined in `include/Config.h`.

| Function | Firmware identifier | ESP32 GPIO | Description |
|---|---|---:|---|
| Cart encoder channel A | `WAGON_ENC_A` | GPIO36 | Encoder input |
| Cart encoder channel B | `WAGON_ENC_B` | GPIO39 | Encoder input |
| Pendulum encoder channel A | `PENDULUM_ENC_A` | GPIO35 | Encoder input |
| Pendulum encoder channel B | `PENDULUM_ENC_B` | GPIO34 | Encoder input |
| Motor PWM | `MOTOR_PWM` | GPIO27 | PWM output |
| Motor direction 1 | `MOTOR_R_DIR` | GPIO25 | Direction control |
| Motor direction 2 | `MOTOR_L_DIR` | GPIO26 | Direction control |
| Home switch | `HOME_SWITCH` | GPIO32 | Normally-open switch input |
| UART2 RX | `UART2_RX` | GPIO16 | Receives data from the USB-to-UART adapter |
| UART2 TX | `UART2_TX` | GPIO17 | Transmits data to the USB-to-UART adapter |

> Verify the motor-driver header labels against the actual PCB schematic and wiring. The firmware currently uses one PWM signal and two direction signals. Do not assume that the software pin names alone describe every connection on the BTS7960 module.

---

## 3. Mechanical Design Files

The mechanical parts designed for this project should be stored in the repository alongside the firmware. Keeping the editable CAD files and manufacturing exports together makes it easier to reproduce, inspect, and modify the mechanical assembly. All 3D models and related files are located in the  `/3D Parts` directory.

---

## 4. Repository Structure

The firmware and supporting project files are organized as follows:

```text
InvertedPendulum/
├── include/
│   ├── Calibration.h
│   ├── Config.h
│   ├── Encoder.h
│   ├── Motor.h
│   ├── MotorController.h
│   ├── PendulumController.h
│   ├── PID.h
│   ├── SpeedFilter.h
│   ├── State.h
│   ├── Telemetry.h
│   └── README
├── src/
│   ├── Calibration.cpp
│   ├── Encoder.cpp
│   ├── main.cpp
│   ├── Motor.cpp
│   ├── MotorController.cpp
│   ├── PendulumController.cpp
│   ├── PID.cpp
│   └── Telemetry.cpp
├── docs/
│   └── images/
│       └── control-board-pinout.jpg
├── mechanical/
│   ├── CAD/
│   ├── STEP/
│   ├── STL/
│   └── renders/
├── platformio.ini
└── README.md
```

### Source file responsibilities

| File | Responsibility |
|---|---|
| `Config.h` | GPIO assignments, mechanical scaling, operating mode, control gains, and safety limits |
| `State.h` | Shared structure containing the current system state |
| `Encoder.h/.cpp` | Quadrature encoder counting using GPIO interrupts |
| `Motor.h/.cpp` | Low-level motor and PWM control |
| `PID.h/.cpp` | Generic PID controller implementation |
| `MotorController.h/.cpp` | Cart velocity loop, including feedforward and PID correction |
| `PendulumController.h/.cpp` | Abstract pendulum-controller interface and the example controller |
| `SpeedFilter.h` | First-order low-pass filter for cart velocity |
| `Calibration.h/.cpp` | Homing procedure using the home switch |
| `Telemetry.h/.cpp` | UART telemetry transmission |
| `main.cpp` | Object creation, startup sequence, control task, UART command handling, and telemetry task |
| `platformio.ini` | PlatformIO build and upload configuration |

---

## 5. Hardware Overview and Connections

### 5.1 Microcontroller

The firmware targets a classic ESP32 development board and uses the Arduino framework.

The current PlatformIO configuration is:

```ini
[env:esp32doit-devkit-v1]
platform = espressif32
board = esp32doit-devkit-v1
framework = arduino
monitor_speed = 115200
```

### 5.2 Incremental encoders

Two quadrature encoders are used:

- **Cart encoder:** Measures cart displacement and is used to calculate cart velocity.
- **Pendulum encoder:** Measures the pendulum's angular displacement.

The `QuadratureEncoder` class counts transitions on both A and B channels using GPIO interrupts. The counter can be accessed using `read()` and reset or assigned using `write()`.

The current implementation uses a static `_instances[2]` array to route interrupt callbacks to encoder objects. This implementation is designed for two encoder instances.

### 5.3 Home switch

The home switch is configured as a normally-open (NO) switch connected between GPIO32 and GND. The firmware enables the internal pull-up resistor with `INPUT_PULLUP`.

The expected logic is:

| Switch condition | GPIO32 level |
|---|---|
| Not pressed | HIGH |
| Pressed | LOW |

The `switchActive()` method therefore treats a LOW input as an active switch.

### 5.4 Motor driver

The cart motor is driven through a BTS7960 driver module. The `BTS7960Motor` class handles the low-level PWM and direction signals.

Current PWM configuration:

| Parameter | Value |
|---|---:|
| PWM frequency | 10 kHz |
| PWM resolution | 10 bits |
| PWM range | 0–1023 |
| LEDC channel | 0 |

The motor command is signed:

- The sign selects the direction.
- The absolute value sets the PWM duty command.
- A zero command stops the motor output.

The motor supply and logic ground must be wired according to the driver and board design. Do not power the motor from the ESP32 3.3 V rail.

---

## 6. Configuration Parameters

Most hardware and control parameters are centralized in `include/Config.h`. Review this file before using the firmware with a different mechanical assembly or encoder.

### 6.1 Mechanical parameters

| Parameter | Current value | Purpose |
|---|---:|---|
| `WAGON_ENCODER_COEFF` | `0.00004985` | Converts one cart encoder count to meters |
| `PENDULUM_ENCODER_PPR` | `200` | Encoder pulses per channel per revolution |
| `PENDULUM_QUADRATURE_FACTOR` | `4` | Quadrature decoding multiplier |
| `PENDULUM_COUNTS_PER_REV` | `800` | Counts per pendulum revolution |
| `WAGON_DIRECTION_SIGN` | `-1` | Corrects the cart encoder direction |
| `PENDULUM_DIRECTION_SIGN` | `+1` | Corrects the pendulum encoder direction |
| `PENDULUM_ZERO_OFFSET_DEG` | `0` | Pendulum angle offset |

The cart encoder coefficient depends on the encoder resolution, decoding method, gearbox ratio, and pulley circumference. Verify it experimentally against a known cart displacement before relying on position or velocity measurements.

The pendulum count conversion currently assumes a 200 PPR encoder with x4 quadrature decoding:

\[
N_{\text{counts/rev}} = 200 \times 4 = 800
\]

### 6.2 Control and runtime parameters

| Parameter | Current value | Purpose |
|---|---:|---|
| `ACTIVE_MODE` | `Mode::UART` | Selects the active source of the cart velocity command |
| `CONTROL_PERIOD_US` | `5000` µs | Nominal control period (200 Hz) |
| `TELEMETRY_PERIOD_MS` | `50` ms | Telemetry period (20 Hz) |
| `SERIAL_BAUD` | `115200` | UART baud rate |
| `UART_COMMAND_TIMEOUT_MS` | `500` ms | Maximum age of a UART velocity command |
| `MAX_WAGON_SPEED_MPS` | `1.5` m/s | Maximum commanded cart speed |
| `MAX_MOTOR_PWM` | `1023` | Maximum absolute PWM command |
| `HOMING_SPEED_MPS` | `0.06` m/s | Cart speed target during homing |
| `STOP_IF_HOME_NOT_FOUND` | `true` | Enables a fault state if homing fails |
| `MAX_WAGON_POSITION_M` | `0.88` m | Software travel-limit parameter measured from home |

### 6.3 Controller gains

The motor velocity PID gains currently defined in the firmware are:

```cpp
MOTOR_KP = 300.0f;
MOTOR_KI = 1050.0f;
MOTOR_KD = 0.0f;
```

The example pendulum-controller gains are:

```cpp
PENDULUM_KP = 0.5f;
PENDULUM_KI = 0.0f;
PENDULUM_KD = 0.0f;
```

These are the values currently present in the project configuration. They are not universal tuning values. Re-tune and validate them when the motor, driver, power supply, cart mass, pulley, or mechanical friction changes.

---

## 7. Firmware Architecture

The main runtime data structure is `SystemState`, declared in `State.h`. It contains the latest measurements, command, motor output, and system flags.

| Field | Meaning |
|---|---|
| `wagonPositionM` | Cart position in meters |
| `wagonVelocityMps` | Filtered cart velocity in meters per second |
| `pendulumAngleDeg` | Pendulum angle in degrees |
| `pendulumAngularVelocityDps` | Pendulum angular velocity in degrees per second |
| `targetVelocityMps` | Desired cart velocity |
| `motorPwm` | Signed PWM command |
| `homed` | Indicates whether homing completed successfully |
| `fault` | Indicates whether a fault has been raised |

`SystemState` is shared between the control and telemetry tasks. A FreeRTOS mutex named `stateMutex` protects access to this shared structure.

The main software layers are:

1. **Measurement layer:** Reads encoder counts and calculates position, angle, and velocities.
2. **Pendulum-control layer:** Calculates a desired cart velocity in local mode.
3. **Motor-control layer:** Tracks the desired cart velocity and calculates PWM.
4. **Hardware layer:** Applies the signed PWM command to the BTS7960 driver.
5. **Communication layer:** Receives host setpoints and transmits telemetry.

---

## 8. Startup Sequence and Homing

The startup procedure begins in `setup()` in `src/main.cpp`.

### 8.1 Initial hardware setup

The setup routine performs the following operations:

1. Starts the USB serial interface at 115200 baud.
2. Initializes the cart encoder.
3. Initializes the pendulum encoder.
4. Initializes the motor driver.
5. Starts the UART telemetry interface.
6. Creates the mutex used to protect `SystemState`.

If mutex creation fails, the motor is disabled and the program remains in a safe halted state.

### 8.2 Homing procedure

The `HomingCalibration` class receives references to:

- A `MotorController` instance.
- The cart `QuadratureEncoder` instance.

Homing therefore uses the same closed-loop motor velocity controller as normal operation, rather than applying an unregulated fixed PWM value.

The `HomingCalibration::run()` procedure works as follows:

1. Configures the home-switch pin as `INPUT_PULLUP`.
2. Resets the motor velocity controller.
3. Reads the initial cart encoder count.
4. Checks whether the switch is already active.
5. If the switch is active, stops the motor and waits 30 ms to confirm that the contact is stable.
6. If the switch is not active, repeatedly measures cart velocity and commands motion toward the home switch.
7. The target homing velocity is `-HOMING_SPEED_MPS`.
8. When the switch becomes active, the motor is stopped during a 30 ms debounce interval.
9. If the switch remains active, the cart encoder counter is set to zero and homing succeeds.
10. If the switch contact bounces, the speed controller is reset and the homing loop continues.

The measured cart velocity during homing is calculated from encoder-count change:

\[
v =
\frac{\Delta count \cdot K_{\text{encoder}} \cdot S}
{\Delta t}
\]

where:

- \(K_{\text{encoder}}\) is the cart encoder conversion coefficient in meters per count;
- \(S\) is the configured direction sign;
- \(\Delta t\) is the elapsed time between measurements.

The homing loop runs with an approximately 5 ms delay between iterations.

**Important:** The current homing implementation does not include a timeout or an independent maximum-travel counter inside `HomingCalibration::run()`. A failed switch, incorrect wiring, or incorrect motor direction could therefore allow the cart to keep moving. Use a physical emergency stop and mechanical travel protection. Adding a homing timeout and a maximum encoder-count limit is strongly recommended before unattended operation.

### 8.3 Pendulum zero reference and post-homing delay

After successful homing, `setup()` waits for 10 seconds. It then:

1. Sets the pendulum encoder zero reference.
2. Resets the previous measurement variables.
3. Resets the pendulum encoder counter.
4. Calls `pendulumController.begin()`.
5. Resets the motor velocity controller.
6. Prints the startup-complete message.
7. Waits an additional 5 seconds before the normal FreeRTOS tasks are created.

The home switch establishes the cart's zero position only. It does not establish the pendulum's angular zero. In the current firmware, the pendulum encoder is zeroed after the 10-second delay. The pendulum must therefore be placed at the intended reference position before this zeroing operation occurs.

### 8.4 Initial cart movement toward the middle of the rail

After the tasks start, the control task begins with `status == 0`.

During this stage:

- The desired cart velocity is set to `+0.2 m/s`.
- The motor velocity controller tracks this speed.
- The cart continues moving until its measured position reaches half of `MAX_WAGON_POSITION_M`.

With the current configuration:

\[
x_{\text{middle}} = \frac{0.88}{2} = 0.44\text{ m}
\]

This stage is a constant-velocity movement with a position threshold. It is not a separate position-control loop.

When the cart reaches the threshold, the firmware changes `status` to 1, stops the motor, and records the start time of the pause.

### 8.5 Seven-second pause

When `status == 1`:

- The motor is stopped.
- The desired velocity is set to zero.
- A non-blocking timer is used to measure the pause.
- The control task continues to run; it is not blocked by a seven-second delay.

After 7000 ms, the firmware changes `status` to 2 and resets the pendulum and motor controllers.

### 8.6 Normal control operation

When `status == 2`, the firmware selects the desired cart-velocity source according to `ACTIVE_MODE`:

- `Mode::UART`: use the latest numeric velocity command received from the host computer.
- `Mode::MANUAL`: call the local pendulum controller's `compute()` method.

In both modes, the selected velocity target is passed to `MotorController`, which runs the cart velocity loop and generates the motor PWM command.

---

## 9. Sensor Measurements and Velocity Filtering

The `updateMeasurements()` function in `main.cpp` reads the cart and pendulum encoder counters and updates the system measurements.

### 9.1 Cart position

Cart position is calculated from the encoder count:

\[
x = count \times WAGON\_ENCODER\_COEFF
\times WAGON\_DIRECTION\_SIGN
\]

The result is stored in `state.wagonPositionM`.

### 9.2 Cart velocity

The `SpeedFilter` class estimates velocity by differentiating consecutive cart-position measurements:

\[
v_{\text{raw}}[k] =
\frac{x[k]-x[k-1]}{\Delta t}
\]

A first-order low-pass filter is then applied:

\[
v_f[k] = v_f[k-1] +
\alpha\left(v_{\text{raw}}[k]-v_f[k-1]\right)
\]

with:

\[
\alpha = \frac{\Delta t}{\tau+\Delta t}
\]

The filter time constant in `SpeedFilter.h` is:

\[
\tau = 0.02\text{ s}
\]

The filtered value is stored in `state.wagonVelocityMps` and is used as the measured velocity input to the motor velocity controller.

Increasing the time constant provides stronger noise attenuation but also increases delay. The filter should be tuned by comparing raw and filtered velocity data while checking the effect on closed-loop response.

### 9.3 Pendulum angle

The pendulum angle is calculated from the encoder count relative to the zero reference:

\[
\theta =
\frac{count-count_0}{PENDULUM\_COUNTS\_PER\_REV}
\times 360
\times PENDULUM\_DIRECTION\_SIGN
+\theta_0
\]

With the current configuration, one revolution corresponds to 800 counts.

### 9.4 Pendulum angular velocity

The current implementation calculates angular velocity using a discrete difference of consecutive angle samples:

\[
\omega[k] =
\frac{\theta[k]-\theta[k-1]}{\Delta t}
\]

The result is stored in degrees per second.

If the angle representation wraps at a revolution boundary, a direct difference can produce a large apparent velocity spike. For high-quality measurements, consider unwrapping the angle or calculating angular velocity directly from encoder-count differences.

---

## 10. Motor Driver and Velocity Controller

### 10.1 `BTS7960Motor`

This class is the low-level hardware interface to the motor driver. It does not implement a control algorithm.

Its main methods are:

| Method | Function |
|---|---|
| `begin()` | Configures motor GPIOs and PWM, then enables the driver |
| `enable(bool)` | Enables or disables the motor output |
| `setSignedPwm(float)` | Applies a signed PWM command |
| `stop()` | Sets the direction outputs and PWM to the stop state |

A positive or negative command selects the corresponding motor direction. The magnitude of the command is limited to `MAX_MOTOR_PWM`.

### 10.2 Generic `PID` class

The `PID` class provides a reusable proportional-integral-derivative controller.

For each `compute()` call, it:

1. Calculates the error between setpoint and measurement.
2. Updates the integral term and clamps it to configured bounds.
3. Calculates the derivative of the error.
4. Calculates the weighted sum of the P, I, and D terms.
5. Limits the output to the configured minimum and maximum.

The `reset()` method clears the internal controller state. `setTunings()` updates the gains and resets the controller.

### 10.3 `MotorController`

`MotorController` closes the cart velocity loop. Its `update()` method receives:

- Desired cart velocity in m/s.
- Measured cart velocity in m/s.
- The elapsed sample time in seconds.

The motor command is the sum of feedforward and PID correction:

\[
PWM = FF(v_{\text{target}}) +
PID(v_{\text{target}},v_{\text{measured}})
\]

The feedforward model in the current source uses separate linear fits for positive and negative motion.

For positive velocity:

\[
FF(v)=460.07v+541.65
\]

For negative velocity:

\[
FF(v)=481.81v-540.09
\]

If the absolute target velocity is no greater than `0.005 m/s`, the feedforward term is set to zero. The final PWM command is clamped to the configured PWM range before it is sent to the motor driver.

The feedforward coefficients are empirical and depend on the actual motor, driver, supply voltage, gearbox, and mechanical load. Re-measure them if the hardware changes.

---

## 11. Pendulum Controller Interface and Inheritance

A key design feature is that the pendulum-control algorithm is independent of the motor velocity controller. This makes it possible to implement and compare different pendulum-control strategies while keeping the motor speed loop unchanged.

### 11.1 Abstract interface: `IPendulumController`

`PendulumController.h` defines an abstract base class named `IPendulumController`:

```cpp
class IPendulumController {
public:
    virtual ~IPendulumController() = default;

    virtual void begin() = 0;

    virtual float compute(
        float wagonPositionM,
        float wagonVelocityMps,
        float pendulumAngleDeg,
        float pendulumAngularVelocityDps,
        float dt
    ) = 0;

    virtual void reset() = 0;
};
```

This is an interface rather than a complete controller implementation. It defines the functions that every pendulum controller must provide.

| Method | Responsibility |
|---|---|
| `begin()` | Initializes the controller |
| `compute(...)` | Receives the system state and returns a desired cart velocity |
| `reset()` | Clears the controller's internal state |

**Important interface contract:** `compute()` must return a desired cart velocity in meters per second. It must not return a PWM value. The conversion from velocity target to motor PWM belongs to `MotorController`.

### 11.2 Example implementation: `PendulumPIDController`

The project includes `PendulumPIDController`, which inherits from `IPendulumController`:

```cpp
class PendulumPIDController : public IPendulumController {
    // ...
};
```

The example class maintains internal variables such as an integral accumulator, previous angle, and a first-sample flag. Its `compute()` method calculates a cart-velocity target from the measured system state.

The current implementation should be treated as an example scaffold rather than a validated full PID controller: although integral and derivative-related variables are maintained, the current output expression does not combine all three PID terms. Review and complete the control law before using it as a final stabilization controller.

### 11.3 Adding a new controller through inheritance

For example, to implement an LQR controller, create:

`include/PendulumLQRController.h`

```cpp
#pragma once
#include "PendulumController.h"

class PendulumLQRController : public IPendulumController {
public:
    void begin() override;

    float compute(
        float wagonPositionM,
        float wagonVelocityMps,
        float pendulumAngleDeg,
        float pendulumAngularVelocityDps,
        float dt
    ) override;

    void reset() override;

private:
    // Add LQR gains and any internal variables here.
};
```

Then create:

`src/PendulumLQRController.cpp`

```cpp
#include "PendulumLQRController.h"

void PendulumLQRController::begin() {
    reset();
}

float PendulumLQRController::compute(
    float wagonPositionM,
    float wagonVelocityMps,
    float pendulumAngleDeg,
    float pendulumAngularVelocityDps,
    float dt
) {
    // Implement the LQR algorithm here.
    // The return value must be the desired cart velocity in m/s.

    return 0.0f;
}

void PendulumLQRController::reset() {
    // Reset any internal controller state here.
}
```

To use the new controller:

1. Include `PendulumLQRController.h` in `main.cpp`.
2. Replace the existing `PendulumPIDController` object with an instance of `PendulumLQRController`.

For example:

```cpp
#include "PendulumLQRController.h"

PendulumLQRController pendulumController;
```

The rest of the application can continue calling `begin()`, `reset()`, and `compute()` through the same interface. The motor controller does not need to know which pendulum-control algorithm is being used.

### 11.4 Why this architecture is useful

- Different control algorithms can be compared using the same motor velocity loop.
- New controllers can be added without modifying the motor-driver implementation.
- The control algorithm is separated from hardware-specific PWM logic.
- The same interface can be used for model-based controllers or an external reinforcement-learning agent.

---

## 12. Operating Modes: UART and MANUAL

The active operating mode is selected in firmware through `ACTIVE_MODE` in `Config.h`. The host computer does not change the operating mode.

The available modes are:

```cpp
enum class Mode : uint8_t {
    UART,
    MANUAL
};
```

The current configuration selects UART mode:

```cpp
constexpr Mode ACTIVE_MODE = Mode::UART;
```

To use the local pendulum controller, change it to:

```cpp
constexpr Mode ACTIVE_MODE = Mode::MANUAL;
```

### 12.1 MANUAL mode

In `MANUAL` mode, the local pendulum controller runs during normal control operation.

The control task calls:

```cpp
target = pendulumController.compute(
    state.wagonPositionM,
    state.wagonVelocityMps,
    state.pendulumAngleDeg,
    state.pendulumAngularVelocityDps,
    dt
);
```

The returned value is the desired cart velocity in m/s. It is then passed to `MotorController`, which calculates the motor PWM command.

No host velocity command is used in this mode.

### 12.2 UART mode

In `UART` mode, the host computer supplies a numeric cart-velocity setpoint. The ESP32 remains responsible for the motor velocity loop.

Example commands are plain numeric values, one per line:

```text
0.25
-0.10
0
```

Each line represents a desired cart velocity in meters per second. Terminate each command with a newline character (`\n`).

The UART receive routine:

1. Reads available characters from `Serial2`.
2. Collects characters until a newline is received.
3. Parses the completed line as a floating-point number.
4. Rejects invalid or non-finite input.
5. Limits the requested velocity to `±MAX_WAGON_SPEED_MPS`.
6. Updates the timestamp of the most recent valid command.

A watchdog is used as a communication failsafe. If no new valid command is received within `UART_COMMAND_TIMEOUT_MS` (currently 500 ms), the target velocity is set to zero.

The operating mode remains fixed in the ESP32 firmware. The host sends only a numeric velocity command; it does not send mode-selection commands.

### 12.3 UART wiring

| USB-to-UART adapter | ESP32 |
|---|---|
| TX | GPIO16 (UART2 RX) |
| RX | GPIO17 (UART2 TX) |
| GND | GND |

Use a USB-to-UART adapter with 3.3 V logic levels. Connect the grounds together.

UART settings:

- Baud rate: `115200`
- Data bits: `8`
- Parity: `None`
- Stop bits: `1`
- Line ending: `Newline` (`\n`)

**Operating note:** UART mode controls the cart velocity only. The local pendulum controller is not active in this mode, so UART mode does not by itself stabilize the pendulum. Secure the pendulum or provide suitable mechanical protection during initial tests.

---

## 13. UART Telemetry

The `Telemetry` class transmits system measurements over `Serial2`. The configured telemetry period is 50 ms, corresponding to approximately 20 samples per second.

The transmitted CSV header is:

```text
wagon_pos_m,wagon_vel_mps,pend_angle_deg,pend_rate_dps,target_vel_mps,motor_pwm,homed,fault
```

Each line contains the following fields in the same order:

| Field | Unit / type |
|---|---|
| `wagon_pos_m` | meters |
| `wagon_vel_mps` | meters per second |
| `pend_angle_deg` | degrees |
| `pend_rate_dps` | degrees per second |
| `target_vel_mps` | meters per second |
| `motor_pwm` | signed PWM command |
| `homed` | 0 or 1 |
| `fault` | 0 or 1 |

A host application can read this stream and save it for plotting, system identification, controller tuning, or experiment analysis.

When using UART for both telemetry and incoming setpoints, the host program should keep the two directions separate: parse the ESP32's CSV output while sending one numeric setpoint per input line.

---

## 14. FreeRTOS Tasks

After the startup and homing sequence is complete, the firmware creates two FreeRTOS tasks.

### 14.1 `controlTask`

- Runs on Core 1.
- Uses priority 3.
- Has a nominal 5 ms period (200 Hz).
- Updates encoder measurements.
- Filters cart velocity.
- Checks software travel limits and fault conditions.
- Selects the desired cart velocity based on `ACTIVE_MODE`.
- Runs the motor velocity controller.

The task uses `vTaskDelayUntil()` for periodic scheduling and measures the actual elapsed time using `micros()`. The measured `dt` is passed to the measurement and control calculations.

### 14.2 `telemetryTask`

- Runs on Core 0.
- Uses priority 1.
- Takes a protected snapshot of `SystemState` using `stateMutex`.
- Sends the snapshot through `Telemetry::send()`.
- Repeats at the configured 50 ms interval.

The Arduino `loop()` function does not perform the main control work. It simply delays while the FreeRTOS tasks handle control and telemetry.

---

## 15. Safety Considerations

This is an experimental electromechanical system. Review the following points before running the cart with the pendulum installed:

1. **Use a physical emergency stop.** A software stop command is not a substitute for a hardware method of removing motor power.
2. **Protect the rail ends.** Software travel limits do not replace physical end stops or independent limit switches.
3. **Check the home-switch direction at low speed.** The homing target is negative. Verify that this moves the cart toward the physical home switch before allowing a full homing run.
4. **Homing has no internal timeout in the current implementation.** A failed switch or incorrect wiring can allow the homing loop to continue. Add a timeout and maximum travel/count limit before unattended operation.
5. **Verify the pendulum zero reference.** The home switch establishes cart position only. The pendulum encoder is zeroed separately during startup.
6. **UART mode does not stabilize the pendulum.** It only controls the cart's velocity setpoint.
7. **Validate controller signs and gains.** Incorrect angle sign, motor direction, or gains can drive the cart in an unsafe direction.
8. **Check encoder electrical levels.** GPIO34–GPIO39 do not have internal pull-ups and are not 5 V tolerant.
9. **Validate the power stage.** Confirm motor supply polarity, current capability, grounding, driver cooling, and wiring before applying high PWM.
10. **Recalibrate after mechanical changes.** Changing the pulley, gearbox, encoder, cart mass, or motor supply affects the position conversion and controller behavior.

The software fault flag stops normal motor commands when a fault condition is detected. A hardware emergency stop should remain available regardless of firmware state.

---

## 16. Building, Flashing, and Running Experiments

### 16.1 Prerequisites

- Visual Studio Code.
- PlatformIO IDE extension.
- A compatible ESP32 development board.
- USB cable for programming and serial monitoring.
- USB-to-UART adapter for the host communication interface, if separate from the programming interface.
- Suitable motor power supply and a means of disconnecting motor power quickly.
- Correctly wired encoders, home switch, and BTS7960 driver.

### 16.2 Build and upload

1. Clone or download this repository.
2. Open the project directory in VS Code.
3. Confirm that the selected PlatformIO board matches the actual ESP32 board.
4. Build the firmware before connecting the motor.
5. Check the pin map and the physical wiring.
6. Upload the firmware to the ESP32.
7. Open the USB serial monitor at 115200 baud to view startup messages.

The project uses the Arduino ESP32 LEDC API (`ledcSetup`, `ledcAttachPin`, and `ledcWrite` with a channel argument). Ensure that the installed Arduino-ESP32 core version supports these APIs. If using a newer core with a changed LEDC API, update the motor driver implementation or use a compatible core version.

### 16.3 Pre-power checklist

- [ ] Cart encoder counts change when the cart is moved by hand.
- [ ] Pendulum encoder counts change when the pendulum is rotated.
- [ ] Encoder directions match the configured direction signs.
- [ ] The home switch reads HIGH when released and LOW when pressed.
- [ ] The motor direction is correct at a very low test command.
- [ ] Homing motion is directed toward the physical home switch.
- [ ] The emergency stop can remove motor power.
- [ ] Mechanical end stops and the usable rail range are known.
- [ ] The cart encoder conversion coefficient has been checked against a measured displacement.
- [ ] The pendulum is at the intended reference angle when its encoder is zeroed.

### 16.4 Suggested experiment sequence

1. Test encoder readings with the motor power disconnected.
2. Verify the home-switch logic independently.
3. Test motor direction with a small command and a clear path.
4. Run homing at the configured low speed while keeping the emergency stop ready.
5. Verify the cart's initial movement toward the middle of the rail.
6. Record telemetry and plot cart position, cart velocity, pendulum angle, and angular velocity.
7. Validate the motor velocity loop using small setpoints.
8. Test the local pendulum controller in `MANUAL` mode only after verifying its signs and gains.
9. Test `UART` mode by sending numeric setpoints and confirming the measured response.
10. Save experiment data and document the configuration and controller gains used for each run.

---

## 17. Troubleshooting

| Symptom | Items to check |
|---|---|
| Encoder count does not change | Encoder power, A/B wiring, common ground, GPIO assignment, and interrupt setup |
| Cart position changes in the wrong direction | `WAGON_DIRECTION_SIGN` or the encoder channel order |
| Pendulum angle changes in the wrong direction | `PENDULUM_DIRECTION_SIGN` or the encoder channel order |
| One full rotation is correct but intermediate angles are inaccurate | Actual counts per revolution, quadrature decoding, signal quality, and electrical noise |
| Motor moves away from the home switch | Motor direction, homing target sign, and cart encoder direction |
| Motor does not track the velocity target | PID gains, feedforward model, PWM limit, supply voltage, driver wiring, and mechanical friction |
| Cart velocity is noisy | Encoder scaling, sample interval, wiring, grounding, and `SpeedFilter` time constant |
| UART setpoint is not applied | UART wiring, baud rate, newline termination, selected firmware mode, and host serial-port settings |
| UART target returns to zero | Host command refresh interval and `UART_COMMAND_TIMEOUT_MS` |
| System enters a fault state | Cart position, commanded direction, software travel-limit conditions, and homing status |

---

## Contributing and Licensing

If this project is published for reuse, add a `LICENSE` file describing the terms under which the firmware, documentation, and mechanical designs may be used.

When contributing changes, keep controller implementations, mechanical revisions, and hardware configuration changes clearly separated. Record relevant encoder scaling, controller gains, supply voltage, and mechanical configuration with experimental results so that tests can be reproduced.
