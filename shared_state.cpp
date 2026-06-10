#include "shared_state.h"

SemaphoreHandle_t gMutex    = nullptr;
SemaphoreHandle_t gCmdMutex = nullptr;
DroneCommand gCmdBuffer[2];
Telemetry    gTelemBuffer[2];
GpsFix       gGpsFix;
GpsWaypoint  gWaypoints[MAX_GPS_WAYPOINTS];
GpsNavState  gGpsNav;

std::atomic<DroneCommand*> gCmd{&gCmdBuffer[0]};
std::atomic<Telemetry*>    gTelem{&gTelemBuffer[0]};
std::atomic<unsigned long> gLastCmdMs{0};

// ── Blackbox logger ───────────────────────────────────────────────────────────
QueueHandle_t     logQueue   = nullptr;
std::atomic<bool> isLogging{false};
File              logFile;
