#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>
#include <LittleFS.h>
#include <atomic>
#include "user_config.h"

extern SemaphoreHandle_t gMutex;
extern SemaphoreHandle_t gCmdMutex;  // guards gCmd double-buffer swaps across cores

struct DroneCommand {
    float roll      = 0.0f;
    float pitch     = 0.0f;
    float yaw       = 0.0f;
    float throttle  = 0.0f;   // 0.0 – 1.0
    float hoverAltCm = 0.0f;   // 0 = use current altitude on hover engage
    bool  arm       = false;
    bool  hover     = false;
    bool  gpsFollow = false;
    int   gpsTarget = -1;
    bool  calibrateLevel = false;
    bool  escCalMode     = false;
    bool  escHigh        = false;
    bool  escLow         = false;

    struct PIDUpdate {
        bool  pending = false;
        float rKp, rKi, rKd;
        float pKp, pKi, pKd;
        float yKp, yKi, yKd;
        float aKp, aKi, aKd;
    } pidUpdate;
};

struct Telemetry {
    float roll  = 0.0f;
    float pitch = 0.0f;
    float alt   = 0.0f;
    float gyroZ = 0.0f;
    bool  armed = false;
    bool  hover = false;
    bool  landing = false;
    int   mFL = 1000, mFR = 1000, mBR = 1000, mBL = 1000;
    // current PID gains (for dashboard display)
    float rKp, rKi, rKd;
    float pKp, pKi, pKd;
    float yKp, yKi, yKd;
    float aKp, aKi, aKd;
};

struct GpsFix {
    bool valid = false;
    double lat = 0.0;
    double lon = 0.0;
    double altM = 0.0;
    double geoidM = 0.0;
    bool altValid = false;
    float speedMps = 0.0f;
    float courseDeg = 0.0f;
    unsigned long lastFixMs = 0;
};

struct GpsWaypoint {
    bool used = false;
    char name[16] = "";
    double lat = 0.0;
    double lon = 0.0;
};

struct GpsNavState {
    bool follow = false;
    bool hasTarget = false;
    int target = -1;
    float distanceM = 0.0f;
    float bearingDeg = 0.0f;
    float rollSp = 0.0f;
    float pitchSp = 0.0f;
};

extern DroneCommand gCmdBuffer[2];
extern Telemetry    gTelemBuffer[2];
extern GpsFix       gGpsFix;
extern GpsWaypoint  gWaypoints[MAX_GPS_WAYPOINTS];
extern GpsNavState  gGpsNav;

extern std::atomic<DroneCommand*> gCmd;
extern std::atomic<Telemetry*>    gTelem;
extern std::atomic<unsigned long> gLastCmdMs;

// ── Blackbox logger ───────────────────────────────────────────────────────────
struct LogEntry {
    uint32_t timestamp;
    float    roll, pitch, yaw;
    float    setpointRoll, setpointPitch, setpointYaw;
    uint16_t throttle;
    uint16_t mFL, mFR, mBR, mBL;
    float    dt;
};

extern QueueHandle_t     logQueue;   // 250-entry ring between flight task and logger
extern std::atomic<bool> isLogging;  // atomic flag — written by HTTP, read by flight task
extern File              logFile;    // owned by loggerTask; HTTP handlers use gMutex
