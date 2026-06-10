#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

class DroneWebServer {
public:
    void begin();
    void handle();

private:
    WebServer _srv{80};

    void serveRoot();
    void serveTelemetry();
    void handleCmd();
    void handlePID();
    void handleCalibrate();
    void handleEsc();
    void serveGps();
    void handleGpsAdd();
    void handleGpsDelete();
};

extern DroneWebServer DroneSrv;
