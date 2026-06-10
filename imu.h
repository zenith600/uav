#pragma once
#include <Arduino.h>
#include <Wire.h>

struct IMUData {
    float roll  = 0.0f;   // degrees
    float pitch = 0.0f;   // degrees
    float gyroZ = 0.0f;   // deg/s
};

class IMU {
public:
    bool begin();
    void update(float dt);
    void calibrateLevel();
    void loadCalibration();

    IMUData data;

private:
    void readRaw();

    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;

    // Complementary filter accumulators — kept separate from data.roll/pitch
    // so that subtracting the offset on output does not corrupt the integrator.
    float _rollState  = 0.0f;
    float _pitchState = 0.0f;
    float _gyroZFilt  = 0.0f;  // EMA-smoothed yaw rate

    float   rollOffset  = 0.0f;
    float   pitchOffset = 0.0f;
    int16_t gyroXOff    = 0;
    int16_t gyroYOff    = 0;
    int16_t gyroZOff    = 0;
};
