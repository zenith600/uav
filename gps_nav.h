#pragma once
#include <Arduino.h>

class GpsNav {
public:
    void begin();
    void update();
    void loadWaypoints();
    void saveWaypoints();
    bool addWaypoint(const char* name, double lat, double lon);
    bool deleteWaypoint(int index);
    int waypointCount() const;
};

float gpsDistanceM(double lat1, double lon1, double lat2, double lon2);
float gpsBearingDeg(double lat1, double lon1, double lat2, double lon2);

extern GpsNav Gps;
