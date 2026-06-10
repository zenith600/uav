#include "pid.h"
#include <Arduino.h>

PID::PID(float kp, float ki, float kd, float deadband, float outMin, float outMax)
    : kp(kp), ki(ki), kd(kd), deadband(deadband), outMin(outMin), outMax(outMax) {}

float PID::compute(float setpoint, float measured, float dt) {
    float error = setpoint - measured;

    if (fabsf(error) < deadband) {
        integral  = 0.0f;
        prevError = error; // track actual error so derivative is smooth on deadband exit
        return 0.0f;
    }

    float deriv = (dt > 0.0f) ? (error - prevError) / dt : 0.0f;
    prevError = error;

    // Evaluate output with the current (pre-update) integral to detect saturation.
    float candidate = kp * error + ki * integral + kd * deriv;

    // Anti-windup — conditional integration:
    // Only accumulate when the output is not saturated, OR when the new error
    // would actively unwind the integral (prevents integral from growing without
    // bound when the drone is physically stuck or the mixing was wrong).
    bool hiSat = (candidate >= outMax);
    bool loSat = (candidate <= outMin);
    bool helpingHi = hiSat && (error < 0.0f);  // error pulling output down
    bool helpingLo = loSat && (error > 0.0f);  // error pulling output up

    if (!hiSat && !loSat) {
        integral += error * dt;
    } else if (helpingHi || helpingLo) {
        integral += error * dt;  // allow de-winding when error reverses
    }

    return constrain(candidate, outMin, outMax);
}

void PID::reset() {
    integral  = 0.0f;
    prevError = 0.0f;
}

void PID::setGains(float p, float i, float d) {
    kp = p;
    ki = i;
    kd = d;
    reset();
}
