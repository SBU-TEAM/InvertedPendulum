#include "Telemetry.h"
#include "Config.h"

void Telemetry::begin() {
    Serial2.begin(ControlConfig::SERIAL_BAUD);
    Serial2.println("wagon_pos_m,wagon_vel_mps,pend_angle_deg,pend_rate_dps,target_vel_mps,motor_pwm,homed,fault");
}
void Telemetry::send(const SystemState& s) {
    Serial2.printf("%.5f,%.5f,%.3f,%.3f,%.5f,%.1f,%u,%u\n",
        s.wagonPositionM, s.wagonVelocityMps,
        s.pendulumAngleDeg, s.pendulumAngularVelocityDps,
        s.targetVelocityMps, s.motorPwm,
        s.homed ? 1 : 0, s.fault ? 1 : 0);
}
