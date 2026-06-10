#pragma once

class PID {
public:
    PID(float kp, float ki, float kd, float deadband, float outMin, float outMax);

    float compute(float setpoint, float measured, float dt);
    void  reset();
    void  setGains(float kp, float ki, float kd);

    float kp, ki, kd;
    float deadband;
    float outMin, outMax;

private:
    float integral  = 0.0f;
    float prevError = 0.0f;
};
