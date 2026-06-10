#pragma once
#include <Arduino.h>
#include "user_config.h"

class Altitude {
public:
    void  begin();
    float read();         // returns cm relative to baseline; holds last value on timeout
    void  setBaseline();  // average 10 readings and treat that distance as 0 cm

private:
    float    _lastCm     = 0.0f;
    float    _offsetM    = 0.0f;
    uint64_t _lastReadUs = 0;    // esp_timer timestamp of last hardware read
};
