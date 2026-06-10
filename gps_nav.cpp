#include "gps_nav.h"
#include "shared_state.h"
#include "user_config.h"
#include <Preferences.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

GpsNav Gps;

static HardwareSerial gpsSerial(2);
static Preferences gpsPrefs;
static char nmeaLine[120];
static uint8_t nmeaLen = 0;

static double degToRad(double deg) {
    return deg * (M_PI / 180.0);
}

static double radToDeg(double rad) {
    return rad * (180.0 / M_PI);
}

static double parseNmeaCoord(const char* value, const char* hemi) {
    if (value == nullptr || hemi == nullptr || value[0] == '\0') return 0.0;
    double raw = atof(value);
    int deg = (int)(raw / 100.0);
    double minutes = raw - ((double)deg * 100.0);
    double out = (double)deg + minutes / 60.0;
    if (hemi[0] == 'S' || hemi[0] == 'W') out = -out;
    return out;
}

static bool parseGga(char* line) {
    char* fields[16] = {};
    uint8_t count = 0;
    // strtok can be tricky with empty fields (,,), but for GGA we mostly care about specific indices
    // A better way is to manually split or use a more robust parser, but keeping with the current style:
    char* p = line;
    while (p && count < 16) {
        fields[count++] = p;
        p = strchr(p, ',');
        if (p) *p++ = '\0';
    }

    if (count < 12) return false;
    // Handle both $GPGGA and $GNGGA
    if (strstr(fields[0], "GGA") == nullptr) return false;
    
    int fixQuality = atoi(fields[6]);
    if (fixQuality == 0) return false; // Invalid fix

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        gGpsFix.valid = true;
        gGpsFix.lat = parseNmeaCoord(fields[2], fields[3]);
        gGpsFix.lon = parseNmeaCoord(fields[4], fields[5]);
        gGpsFix.altM = atof(fields[9]);
        gGpsFix.geoidM = atof(fields[11]);
        gGpsFix.altValid = true;
        gGpsFix.lastFixMs = millis();
        xSemaphoreGive(gMutex);
    }
    return true;
}

static bool parseRmc(char* line) {
    char* fields[13] = {};
    uint8_t count = 0;
    char* p = line;
    while (p && count < 13) {
        fields[count++] = p;
        p = strchr(p, ',');
        if (p) *p++ = '\0';
    }

    if (count < 10) return false;
    if (strstr(fields[0], "RMC") == nullptr) return false;
    if (fields[2][0] != 'A') return false;

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        gGpsFix.valid = true;
        gGpsFix.lat = parseNmeaCoord(fields[3], fields[4]);
        gGpsFix.lon = parseNmeaCoord(fields[5], fields[6]);
        gGpsFix.speedMps = atof(fields[7]) * 0.514444f;
        gGpsFix.courseDeg = atof(fields[8]);
        gGpsFix.lastFixMs = millis();
        xSemaphoreGive(gMutex);
    }
    return true;
}

void GpsNav::begin() {
    gpsSerial.begin(GPS_BAUD_RATE, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    loadWaypoints();
}

void GpsNav::update() {
    while (gpsSerial.available()) {
        char c = (char)gpsSerial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            nmeaLine[nmeaLen] = '\0';
            if (nmeaLen > 6 && nmeaLine[0] == '$') {
                char lineCopy[sizeof(nmeaLine)];
                strncpy(lineCopy, nmeaLine, sizeof(lineCopy));
                lineCopy[sizeof(lineCopy) - 1] = '\0';
                
                if (strstr(lineCopy, "RMC")) {
                    parseRmc(lineCopy);
                } else if (strstr(lineCopy, "GGA")) {
                    parseGga(lineCopy);
                }
            }
            nmeaLen = 0;
        } else if (nmeaLen < sizeof(nmeaLine) - 1) {
            nmeaLine[nmeaLen++] = c;
        } else {
            nmeaLen = 0;
        }
    }
}

void GpsNav::loadWaypoints() {
    gpsPrefs.begin("gps_wp", true);
    for (int i = 0; i < MAX_GPS_WAYPOINTS; i++) {
        char key[12];
        snprintf(key, sizeof(key), "u%d", i);
        gWaypoints[i].used = gpsPrefs.getBool(key, false);
        snprintf(key, sizeof(key), "lat%d", i);
        gWaypoints[i].lat = gpsPrefs.getDouble(key, 0.0);
        snprintf(key, sizeof(key), "lon%d", i);
        gWaypoints[i].lon = gpsPrefs.getDouble(key, 0.0);
        snprintf(key, sizeof(key), "name%d", i);
        String name = gpsPrefs.getString(key, "");
        strncpy(gWaypoints[i].name, name.c_str(), sizeof(gWaypoints[i].name) - 1);
        gWaypoints[i].name[sizeof(gWaypoints[i].name) - 1] = '\0';
    }
    gpsPrefs.end();
}

void GpsNav::saveWaypoints() {
    gpsPrefs.begin("gps_wp", false);
    for (int i = 0; i < MAX_GPS_WAYPOINTS; i++) {
        char key[12];
        snprintf(key, sizeof(key), "u%d", i);
        gpsPrefs.putBool(key, gWaypoints[i].used);
        snprintf(key, sizeof(key), "lat%d", i);
        gpsPrefs.putDouble(key, gWaypoints[i].lat);
        snprintf(key, sizeof(key), "lon%d", i);
        gpsPrefs.putDouble(key, gWaypoints[i].lon);
        snprintf(key, sizeof(key), "name%d", i);
        gpsPrefs.putString(key, gWaypoints[i].name);
    }
    gpsPrefs.end();
}

bool GpsNav::addWaypoint(const char* name, double lat, double lon) {
    if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    int slot = -1;
    for (int i = 0; i < MAX_GPS_WAYPOINTS; i++) {
        if (!gWaypoints[i].used) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        xSemaphoreGive(gMutex);
        return false;
    }

    char cleanName[16];
    strncpy(cleanName, name && name[0] ? name : "POINT", sizeof(cleanName) - 1);
    cleanName[sizeof(cleanName) - 1] = '\0';
    for (uint8_t i = 0; cleanName[i] != '\0'; i++) {
        char c = cleanName[i];
        if (c == '"' || c == '\\' || c < 32 || c > 126) cleanName[i] = '_';
    }

    gWaypoints[slot].used = true;
    gWaypoints[slot].lat = lat;
    gWaypoints[slot].lon = lon;
    strncpy(gWaypoints[slot].name, cleanName, sizeof(gWaypoints[slot].name) - 1);
    gWaypoints[slot].name[sizeof(gWaypoints[slot].name) - 1] = '\0';
    saveWaypoints();
    xSemaphoreGive(gMutex);
    return true;
}

bool GpsNav::deleteWaypoint(int index) {
    if (index < 0 || index >= MAX_GPS_WAYPOINTS) return false;
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    gWaypoints[index] = GpsWaypoint();
    if (gGpsNav.target == index) {
        gGpsNav.follow = false;
        gGpsNav.hasTarget = false;
        gGpsNav.target = -1;
    }
    saveWaypoints();
    xSemaphoreGive(gMutex);
    return true;
}

int GpsNav::waypointCount() const {
    int count = 0;
    for (int i = 0; i < MAX_GPS_WAYPOINTS; i++) {
        if (gWaypoints[i].used) count++;
    }
    return count;
}

float gpsDistanceM(double lat1, double lon1, double lat2, double lon2) {
    const double r = 6371000.0;
    double p1 = degToRad(lat1);
    double p2 = degToRad(lat2);
    double dp = degToRad(lat2 - lat1);
    double dl = degToRad(lon2 - lon1);
    double a = sin(dp / 2.0) * sin(dp / 2.0) +
               cos(p1) * cos(p2) * sin(dl / 2.0) * sin(dl / 2.0);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    return (float)(r * c);
}

float gpsBearingDeg(double lat1, double lon1, double lat2, double lon2) {
    double p1 = degToRad(lat1);
    double p2 = degToRad(lat2);
    double dl = degToRad(lon2 - lon1);
    double y = sin(dl) * cos(p2);
    double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
    double brg = fmod(radToDeg(atan2(y, x)) + 360.0, 360.0);
    return (float)brg;
}
