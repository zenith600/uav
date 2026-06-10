/*
 * ESP32 Quad-X Drone Flight Controller
 *
 * Core 0: WiFi Access Point + Web Dashboard (DroneWebServer)
 * Core 1: 400 Hz stabilisation loop (flightTask)
 *
 * Connect to WiFi "dron" / "admin123" then open http://10.0.0.1
 */


#include <Arduino.h>
#include <Preferences.h>
#include <LittleFS.h>
#include "user_config.h"
#include "shared_state.h"
#include "imu.h"
#include "pid.h"
#include "motors.h"
#include "altitude.h"
#include "wifi_server.h"
#include "gps_nav.h"

// ── Hardware objects ──────────────────────────────────────────────────────────
static IMU      imu;
static Motors   motors;
static Altitude altSensor;

// ── PID controllers ───────────────────────────────────────────────────────────
static PID pidRoll (PID_ROLL_KP,  PID_ROLL_KI,  PID_ROLL_KD,  PID_ROLL_DEADBAND,  -300.0f, 300.0f);
static PID pidPitch(PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, PID_PITCH_DEADBAND, -300.0f, 300.0f);
static PID pidYaw  (PID_YAW_KP,   PID_YAW_KI,   PID_YAW_KD,   PID_YAW_DEADBAND,   -300.0f, 300.0f);
static PID pidAlt  (PID_ALT_KP,   PID_ALT_KI,   PID_ALT_KD,   PID_ALT_DEADBAND,   -200.0f, 200.0f);

enum FlightMode : uint8_t { DISARMED, ARMED, HOVER, LANDING };
static volatile FlightMode flightMode = DISARMED;

// ── Task prototypes ───────────────────────────────────────────────────────────
static void flightTask (void* param);
static void wifiTask   (void* param);
static void loggerTask (void* param);
static void gpsTask    (void* param);

// ── Helpers ───────────────────────────────────────────────────────────────────
static void loadPIDFromNVS() {
    Preferences p;
    p.begin("pid", true);
    pidRoll.setGains(
        p.getFloat("rKp", PID_ROLL_KP),
        p.getFloat("rKi", PID_ROLL_KI),
        p.getFloat("rKd", PID_ROLL_KD));
    pidPitch.setGains(
        p.getFloat("pKp", PID_PITCH_KP),
        p.getFloat("pKi", PID_PITCH_KI),
        p.getFloat("pKd", PID_PITCH_KD));
    pidYaw.setGains(
        p.getFloat("yKp", PID_YAW_KP),
        p.getFloat("yKi", PID_YAW_KI),
        p.getFloat("yKd", PID_YAW_KD));
    pidAlt.setGains(
        p.getFloat("aKp", PID_ALT_KP),
        p.getFloat("aKi", PID_ALT_KI),
        p.getFloat("aKd", PID_ALT_KD));
    p.end();
}

static void savePIDToNVS() {
    Preferences p;
    p.begin("pid", false);
    p.putFloat("rKp", pidRoll.kp);  p.putFloat("rKi", pidRoll.ki);  p.putFloat("rKd", pidRoll.kd);
    p.putFloat("pKp", pidPitch.kp); p.putFloat("pKi", pidPitch.ki); p.putFloat("pKd", pidPitch.kd);
    p.putFloat("yKp", pidYaw.kp);   p.putFloat("yKi", pidYaw.ki);   p.putFloat("yKd", pidYaw.kd);
    p.putFloat("aKp", pidAlt.kp);   p.putFloat("aKi", pidAlt.ki);   p.putFloat("aKd", pidAlt.kd);
    p.end();
}

static void resetPIDs() {
    pidRoll.reset(); pidPitch.reset(); pidYaw.reset(); pidAlt.reset();
}

// ── setup / loop ──────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    Wire.setClock(400000);

    gMutex    = xSemaphoreCreateMutex();
    gCmdMutex = xSemaphoreCreateMutex();

    if (!imu.begin()) {
        Serial.println("[IMU] init failed — check I2C wiring!");
        while (true) delay(500);
    }
    

    altSensor.begin();
    motors.begin();
    Gps.begin();
    loadPIDFromNVS();

    if (!LittleFS.begin(true)) {
        Serial.println("[LittleFS] mount failed!");
    }

    logQueue = xQueueCreate(250, sizeof(LogEntry));
    if (logQueue == nullptr) {
        Serial.println("[Queue] creation failed!");
    }

    // Core 1: flight control (priority 2)
    xTaskCreatePinnedToCore(flightTask,  "flight",  8192, nullptr, 2, nullptr, 1);
    // Core 0: WiFi + web server (priority 1)
    xTaskCreatePinnedToCore(wifiTask,    "wifi",    8192, nullptr, 1, nullptr, 0);
    // Core 0: CSV file writer (priority 1, behind WiFi)
    xTaskCreatePinnedToCore(loggerTask,  "logger",  8192, nullptr, 1, nullptr, 0);
    // Core 0: GPS UART reader
    xTaskCreatePinnedToCore(gpsTask,     "gps",     4096, nullptr, 1, nullptr, 0);
}

void loop() {
    vTaskDelete(nullptr); // main task not needed
}

// ── Mixer desaturation ────────────────────────────────────────────────────────
// Preserve the relative differences between motors (attitude control) by
// shifting the whole mix before clamping individual values.
static void desaturate(int& fl, int& fr, int& br, int& bl) {
    // Shift up if any motor is below the minimum
    int lo = min(min(fl, fr), min(br, bl));
    if (lo < MOTOR_MIN_US) {
        int d = MOTOR_MIN_US - lo;
        fl += d; fr += d; br += d; bl += d;
    }
    // Shift down if any motor is above the maximum
    int hi = max(max(fl, fr), max(br, bl));
    if (hi > MOTOR_MAX_US) {
        int d = hi - MOTOR_MAX_US;
        fl -= d; fr -= d; br -= d; bl -= d;
    }
    // Hard clamp handles the edge case where the spread > 1000 µs
    fl = constrain(fl, MOTOR_MIN_US, MOTOR_MAX_US);
    fr = constrain(fr, MOTOR_MIN_US, MOTOR_MAX_US);
    br = constrain(br, MOTOR_MIN_US, MOTOR_MAX_US);
    bl = constrain(bl, MOTOR_MIN_US, MOTOR_MAX_US);
}

static void computeGpsSetpoints(const DroneCommand& cmd, float& rollSp, float& pitchSp) {
    GpsFix fix;
    GpsWaypoint target;
    bool targetOk = false;

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        fix = gGpsFix;
        if (cmd.gpsTarget >= 0 && cmd.gpsTarget < MAX_GPS_WAYPOINTS && gWaypoints[cmd.gpsTarget].used) {
            target = gWaypoints[cmd.gpsTarget];
            targetOk = true;
        }
        xSemaphoreGive(gMutex);
    }

    GpsNavState nav;
    nav.follow = cmd.gpsFollow;
    nav.target = cmd.gpsTarget;
    nav.hasTarget = false;
    rollSp = 0.0f;
    pitchSp = 0.0f;

    bool fixFresh = fix.valid && ((millis() - fix.lastFixMs) <= GPS_FIX_TIMEOUT_MS);
    if (cmd.gpsFollow && fixFresh && targetOk) {
        float distance = gpsDistanceM(fix.lat, fix.lon, target.lat, target.lon);
        float bearing = gpsBearingDeg(fix.lat, fix.lon, target.lat, target.lon);

        nav.hasTarget = true;
        nav.distanceM = distance;
        nav.bearingDeg = bearing;

        if (distance > GPS_ARRIVAL_RADIUS_M) {
            double latScale = 111320.0;
            double lonScale = 111320.0 * cos(fix.lat * 0.017453292519943295);
            float northErrM = (float)((target.lat - fix.lat) * latScale);
            float eastErrM = (float)((target.lon - fix.lon) * lonScale);

            pitchSp = constrain(northErrM * GPS_NAV_KP * GPS_NORTH_PITCH_SIGN,
                                -GPS_MAX_NAV_ANGLE, GPS_MAX_NAV_ANGLE);
            rollSp = constrain(eastErrM * GPS_NAV_KP * GPS_EAST_ROLL_SIGN,
                               -GPS_MAX_NAV_ANGLE, GPS_MAX_NAV_ANGLE);
        } else {
            rollSp = 0.0f;
            pitchSp = 0.0f;
        }

        nav.rollSp = rollSp;
        nav.pitchSp = pitchSp;
    }

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        gGpsNav = nav;
        xSemaphoreGive(gMutex);
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
// Flight Task — Core 1, 400 Hz
// ═══════════════════════════════════════════════════════════════════════════════
static void flightTask(void* param) {
    uint64_t      lastUs    = esp_timer_get_time();
    float         altSp     = 0.0f;
    float         failsafeThrottle = 0.0f;
    int           lastFL    = MOTOR_MIN_US;
    int           lastFR    = MOTOR_MIN_US;
    int           lastBR    = MOTOR_MIN_US;
    int           lastBL    = MOTOR_MIN_US;
    // Persistent cmd snapshot
    DroneCommand  cmd;
    unsigned long lastCmdMs = 0;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(2); // 500Hz, gives headroom

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        uint64_t loopStart = esp_timer_get_time();
        float dt = (float)(loopStart - lastUs) * 1e-6f;
        lastUs = loopStart;
        if (dt <= 0.0f || dt > 0.05f) dt = 1.0f / LOOP_RATE_HZ;

        // ── Sensor reads ──────────────────────────────────────────────────────
        imu.update(dt);
        float altitude = altSensor.read();  // rate-limited to 40 Hz internally

        // ── Non-blocking command snapshot ─────────────────────────────────────
        cmd       = *gCmd.load();
        lastCmdMs = gLastCmdMs.load();

        // ── Failsafe ──────────────────────────────────────────────────────────
        if (flightMode != DISARMED && flightMode != LANDING && (millis() - lastCmdMs) > FAILSAFE_TIMEOUT_MS) {
            flightMode = LANDING;
            failsafeThrottle = cmd.throttle;
            if (failsafeThrottle < 0.3f) failsafeThrottle = 0.3f; // Ensure enough lift to descend slowly
        }

        // ── Level calibration ─────────────────────────────────────────────────
        if (cmd.calibrateLevel && flightMode == DISARMED) {
            if (xSemaphoreTake(gCmdMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                gCmd.load()->calibrateLevel = false;
                xSemaphoreGive(gCmdMutex);
            }
            imu.calibrateLevel();
            altSensor.setBaseline();
        }

        // ── PID update from dashboard ─────────────────────────────────────────
        if (cmd.pidUpdate.pending) {
            if (xSemaphoreTake(gCmdMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
                gCmd.load()->pidUpdate.pending = false;
                xSemaphoreGive(gCmdMutex);
            }
            pidRoll.setGains(cmd.pidUpdate.rKp, cmd.pidUpdate.rKi, cmd.pidUpdate.rKd);
            pidPitch.setGains(cmd.pidUpdate.pKp, cmd.pidUpdate.pKi, cmd.pidUpdate.pKd);
            pidYaw.setGains(cmd.pidUpdate.yKp, cmd.pidUpdate.yKi, cmd.pidUpdate.yKd);
            pidAlt.setGains(cmd.pidUpdate.aKp, cmd.pidUpdate.aKi, cmd.pidUpdate.aKd);
            savePIDToNVS();
        }

        // ── ESC calibration mode (bypasses all flight logic) ──────────────────
        if (cmd.escCalMode) {
            if      (cmd.escHigh) motors.writeAll(MOTOR_MAX_US);
            else if (cmd.escLow)  motors.writeAll(MOTOR_MIN_US);
        } else {
            // ── Arm / Disarm ──────────────────────────────────────────────────
            if (cmd.arm && flightMode == DISARMED) {
                flightMode = ARMED;
                motors.arm();
                resetPIDs();
                altSp = altitude;
            } else if (!cmd.arm && flightMode != DISARMED) {
                flightMode = DISARMED;
                motors.disarm();
                resetPIDs();
            }

            // ── Hover toggle ──────────────────────────────────────────────────
            if (flightMode == ARMED && cmd.hover) {
                flightMode = HOVER;
                if (cmd.hoverAltCm > 0.01f) {
                    altSp = cmd.hoverAltCm;
                } else {
                    altSp = altitude;
                }
                pidAlt.reset();
            } else if (flightMode == HOVER && !cmd.hover) {
                flightMode = ARMED;
            }

            // ── Flight computation ────────────────────────────────────────────
            if (flightMode != DISARMED) {
                float rollSp, pitchSp, yawSp;
                float throttle;

                if (flightMode == LANDING) {
                    rollSp = 0.0f;
                    pitchSp = 0.0f;
                    yawSp = 0.0f;
                    // Slowly decrease throttle
                    failsafeThrottle -= 0.05f * dt; // Decrease by 5% per second
                    throttle = failsafeThrottle;
                    
                    if (throttle < 0.1f || altitude < -20.0f) { // Disarm if throttle is very low or we hit ground
                        flightMode = DISARMED;
                        motors.disarm();
                        resetPIDs();
                        continue;
                    }
                } else {
                    rollSp  = constrain(cmd.roll,  -MAX_ROLL_ANGLE,  MAX_ROLL_ANGLE);
                    pitchSp = constrain(cmd.pitch, -MAX_PITCH_ANGLE, MAX_PITCH_ANGLE);
                    yawSp = cmd.yaw;
                    throttle = cmd.throttle;
                }

                if (cmd.gpsFollow && flightMode != LANDING) {
                    computeGpsSetpoints(cmd, rollSp, pitchSp);
                } else {
                    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
                        gGpsNav.follow = false;
                        gGpsNav.rollSp = 0.0f;
                        gGpsNav.pitchSp = 0.0f;
                        xSemaphoreGive(gMutex);
                    }
                }

                float rOut = pidRoll.compute(rollSp,   imu.data.roll,   dt);
                float pOut = pidPitch.compute(pitchSp, imu.data.pitch,  dt);
                float yOut = pidYaw.compute(yawSp,   imu.data.gyroZ,  dt);

                int base;
                if (flightMode == HOVER && !cmd.gpsFollow) {
                    float clampedSp = constrain(altSp, -50.0f, MAX_ALTITUDE_CM);
                    float aOut = pidAlt.compute(clampedSp, altitude, dt);
                    base = MOTOR_IDLE_US + 300 + (int)aOut;
                } else {
                    base = MOTOR_IDLE_US + (int)(throttle * (float)(MOTOR_MAX_US - MOTOR_IDLE_US));
                }

                // Quad-X corrected mixing (verified sign by sign):
                //
                //   Roll right (+roll, rOut<0): FR↑ BR↑ FL↓ BL↓  →  -rOut on right, +rOut on left
                //   Pitch fwd  (+nose up sp, pOut>0): FL↑ FR↑ BR↓ BL↓  →  +pOut front, -pOut back
                //   Yaw CW     (+gyroZ, yOut<0): FR↑ BL↑ FL↓ BR↓  →  -yOut on CW motors (FR,BL)
                //
                //   FL (CCW): base + pOut + rOut + yOut
                //   FR (CW) : base + pOut - rOut - yOut
                //   BR (CCW): base - pOut - rOut + yOut
                //   BL (CW) : base - pOut + rOut - yOut
                lastFL = base + (int)pOut + (int)rOut + (int)yOut;
                lastFR = base + (int)pOut - (int)rOut - (int)yOut;
                lastBR = base - (int)pOut - (int)rOut + (int)yOut;
                lastBL = base - (int)pOut + (int)rOut - (int)yOut;

                // Desaturate: shift the whole mix to stay in range before clamping,
                // so relative motor differences (attitude) are preserved.
                desaturate(lastFL, lastFR, lastBR, lastBL);

                motors.write(lastFL, lastFR, lastBR, lastBL);

                // ── Blackbox logger — no String objects, timeout=0 (never block) ──
                if (isLogging.load()) {
                    LogEntry e;
                    e.timestamp     = (uint32_t)millis();
                    e.roll          = imu.data.roll;
                    e.pitch         = imu.data.pitch;
                    e.yaw           = imu.data.gyroZ;
                    e.setpointRoll  = rollSp;
                    e.setpointPitch = pitchSp;
                    e.setpointYaw   = cmd.yaw;
                    e.throttle      = (uint16_t)base;
                    e.mFL           = (uint16_t)lastFL;
                    e.mFR           = (uint16_t)lastFR;
                    e.mBR           = (uint16_t)lastBR;
                    e.mBL           = (uint16_t)lastBL;
                    e.dt            = dt;
                    xQueueSend(logQueue, &e, 0);  // drop entry if queue full; never block
                }
            }
        }

        // ── Non-blocking telemetry push ───────────────────────────────────────
        Telemetry* currentT = gTelem.load();
        Telemetry* nextT = (currentT == &gTelemBuffer[0]) ? &gTelemBuffer[1] : &gTelemBuffer[0];
        nextT->roll  = imu.data.roll;
        nextT->pitch = imu.data.pitch;
        nextT->alt   = altitude;
        nextT->gyroZ = imu.data.gyroZ;
        nextT->armed = (flightMode != DISARMED);
        nextT->hover = (flightMode == HOVER);
        nextT->landing = (flightMode == LANDING);
        nextT->mFL   = lastFL;
        nextT->mFR   = lastFR;
        nextT->mBR   = lastBR;
        nextT->mBL   = lastBL;
        nextT->rKp   = pidRoll.kp;  nextT->rKi = pidRoll.ki;  nextT->rKd = pidRoll.kd;
        nextT->pKp   = pidPitch.kp; nextT->pKi = pidPitch.ki; nextT->pKd = pidPitch.kd;
        nextT->yKp   = pidYaw.kp;   nextT->yKi = pidYaw.ki;   nextT->yKd = pidYaw.kd;
        nextT->aKp   = pidAlt.kp;   nextT->aKi = pidAlt.ki;   nextT->aKd = pidAlt.kd;
        gTelem.store(nextT);
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
// WiFi Task — Core 0
// ═══════════════════════════════════════════════════════════════════════════════
static void wifiTask(void* param) {
    DroneSrv.begin();
    for (;;) {
        DroneSrv.handle();
        vTaskDelay(1); // yield to IDLE — keeps watchdog fed
    }
}

static void gpsTask(void* param) {
    for (;;) {
        Gps.update();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ═══════════════════════════════════════════════════════════════════════════════
// Logger Task — Core 0
// Dequeues LogEntry structs and writes them to LittleFS as CSV rows.
// Flushes every 100 entries and auto-stops when flash free < 100 KB.
// ═══════════════════════════════════════════════════════════════════════════════
static void loggerTask(void* param) {
    LogEntry e;
    uint16_t flushCounter = 0;

    for (;;) {
        if (xQueueReceive(logQueue, &e, portMAX_DELAY) != pdTRUE) continue;

        // Take mutex before accessing the shared logFile object
        if (xSemaphoreTake(gMutex, portMAX_DELAY) == pdTRUE) {
            if (!logFile) {
                xSemaphoreGive(gMutex);
                continue;
            }

            logFile.printf("%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%u,%u,%u,%u,%u,%.6f\n",
                e.timestamp,
                e.roll, e.pitch, e.yaw,
                e.setpointRoll, e.setpointPitch, e.setpointYaw,
                (unsigned)e.throttle,
                (unsigned)e.mFL, (unsigned)e.mFR, (unsigned)e.mBR, (unsigned)e.mBL,
                e.dt);

            // Periodic flush — balances write performance against data-loss risk
            if (++flushCounter >= 100) {
                logFile.flush();
                flushCounter = 0;

                // Flash safety: stop recording automatically before the partition fills up
                if (LittleFS.totalBytes() - LittleFS.usedBytes() < 102400) {
                    isLogging.store(false);
                    logFile.close();
                }
            }
            xSemaphoreGive(gMutex);
        }
    }
}
