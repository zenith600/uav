#include "imu.h"
#include <Preferences.h>
#include "user_config.h"

#define MPU_ADDR      0x68
#define REG_CONFIG    0x1A   // DLPF config
#define REG_PWR_MGMT  0x6B
#define REG_GYRO_CFG  0x1B
#define REG_ACCEL_CFG 0x1C
#define REG_ACCEL_OUT 0x3B

// Gyro Z EMA alpha — higher = smoother but more lag (0.85 works well for yaw rate)
#define GYRO_Z_EMA    0.85f

// Gyro ±500 deg/s -> 65.5 LSB/(deg/s)
#define GYRO_SCALE    65.5f

static Preferences prefs;

bool IMU::begin() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(800000); // Fast I2C for 400Hz+ loops

    // Wake MPU6050
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_PWR_MGMT);
    Wire.write(0x00);
    if (Wire.endTransmission() != 0) return false;

    // DLPF 98 Hz (mode 2) — cuts motor/prop vibration above ~100 Hz
    // Without this the MPU defaults to 256 Hz and passes all vibration noise.
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_CONFIG);
    Wire.write(0x02);
    Wire.endTransmission();

    // Gyro ±500 deg/s
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_GYRO_CFG);
    Wire.write(0x08);
    Wire.endTransmission();

    // Accel ±4g
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_ACCEL_CFG);
    Wire.write(0x08);
    Wire.endTransmission();

    loadCalibration();
    return true;
}

void IMU::readRaw() {
    // Check if data is ready (INT_STATUS bit 0)
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3A);
    Wire.endTransmission(false);
    Wire.requestFrom((int)MPU_ADDR, (int)1, (int)true);
    if (Wire.available() && !(Wire.read() & 0x01)) return; // Not ready yet

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_ACCEL_OUT);
    Wire.endTransmission(false);
    Wire.requestFrom((int)MPU_ADDR, (int)14, (int)true);

    ax = (int16_t)((Wire.read() << 8) | Wire.read());
    ay = (int16_t)((Wire.read() << 8) | Wire.read());
    az = (int16_t)((Wire.read() << 8) | Wire.read());
    Wire.read(); Wire.read(); // temperature (unused)
    gx = (int16_t)((Wire.read() << 8) | Wire.read());
    gy = (int16_t)((Wire.read() << 8) | Wire.read());
    gz = (int16_t)((Wire.read() << 8) | Wire.read());
}

void IMU::update(float dt) {
    readRaw();

    float gxDeg = (float)(gx - gyroXOff) / GYRO_SCALE;
    float gyDeg = (float)(gy - gyroYOff) / GYRO_SCALE;
    float gzDeg = (float)(gz - gyroZOff) / GYRO_SCALE;

    float accelRoll  = atan2f((float)ay, (float)az) * (180.0f / M_PI);
    float accelPitch = atan2f(-(float)ax,
                              sqrtf((float)ay * ay + (float)az * az)) * (180.0f / M_PI);

    // Complementary filter — integrate into private state so that the
    // offset subtraction on the output does not corrupt the accumulator.
    _rollState  = COMP_ALPHA * (_rollState  + gxDeg * dt) + (1.0f - COMP_ALPHA) * accelRoll;
    _pitchState = COMP_ALPHA * (_pitchState + gyDeg * dt) + (1.0f - COMP_ALPHA) * accelPitch;

    // Subtract calibration offsets only on the output path.
    data.roll  = _rollState  - rollOffset;
    data.pitch = _pitchState - pitchOffset;

    // EMA on yaw rate — smooths vibration-induced spikes without adding lag
    // to roll/pitch (which need tighter bandwidth for attitude control).
    _gyroZFilt = GYRO_Z_EMA * _gyroZFilt + (1.0f - GYRO_Z_EMA) * gzDeg;
    data.gyroZ = _gyroZFilt;
}

void IMU::calibrateLevel() {
    const int N = 500;
    float rSum = 0.0f, pSum = 0.0f;
    int32_t gxSum = 0, gySum = 0, gzSum = 0;

    for (int i = 0; i < N; i++) {
        readRaw();
        rSum += atan2f((float)ay, (float)az) * (180.0f / M_PI);
        pSum += atan2f(-(float)ax,
                       sqrtf((float)ay * ay + (float)az * az)) * (180.0f / M_PI);
        gxSum += gx;
        gySum += gy;
        gzSum += gz;
        delay(4);
    }

    rollOffset  = rSum  / N;
    pitchOffset = pSum  / N;
    gyroXOff    = (int16_t)(gxSum / N);
    gyroYOff    = (int16_t)(gySum / N);
    gyroZOff    = (int16_t)(gzSum / N);

    // Seed the filter state to the measured level so that on the very next
    // update() call: _rollState - rollOffset == 0.  Without this the
    // integrator carries its old accumulated value and the output only
    // drifts to zero over many filter time-constants.
    _rollState  = rollOffset;
    _pitchState = pitchOffset;
    _gyroZFilt  = 0.0f;
    data.roll   = 0.0f;
    data.pitch  = 0.0f;
    data.gyroZ  = 0.0f;

    prefs.begin("imu_cal", false);
    prefs.putFloat("rOff",  rollOffset);
    prefs.putFloat("pOff",  pitchOffset);
    prefs.putShort("gxOff", gyroXOff);
    prefs.putShort("gyOff", gyroYOff);
    prefs.putShort("gzOff", gyroZOff);
    prefs.end();
}

void IMU::loadCalibration() {
    prefs.begin("imu_cal", true);
    rollOffset  = prefs.getFloat("rOff",  0.0f);
    pitchOffset = prefs.getFloat("pOff",  0.0f);
    gyroXOff    = prefs.getShort("gxOff", 0);
    gyroYOff    = prefs.getShort("gyOff", 0);
    gyroZOff    = prefs.getShort("gzOff", 0);
    prefs.end();
}
