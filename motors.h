#pragma once
#include <Arduino.h>
#include <ESP32Servo.h>
#include "user_config.h"

class Motors {
public:
    void begin();
    void arm();
    void disarm();
    void write(int fl, int fr, int br, int bl);
    void writeAll(int us);

private:
    Servo _fl, _fr, _br, _bl;
};
