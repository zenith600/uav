#include "altitude.h"
#include "shared_state.h"

void Altitude::begin() {
    // Ultrasonic pins no longer needed
}

float Altitude::read() {
    // GPS usually updates at 1-10Hz. We can read it every loop, 
    // but we only update _lastCm when we have a fresh fix.
    
    GpsFix fix;
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(1)) == pdTRUE) {
        fix = gGpsFix;
        xSemaphoreGive(gMutex);
    }

    bool fresh = fix.valid && fix.altValid && (millis() - fix.lastFixMs < GPS_FIX_TIMEOUT_MS);
    
    if (fresh) {
        float measuredM = (float)fix.altM - _offsetM;
        float measuredCm = measuredM * 100.0f;
        
        // GPS altitude is noisy. Use a stronger EMA filter than ultrasonic.
        // 0.95 old + 0.05 new
        _lastCm = 0.95f * _lastCm + 0.05f * measuredCm;
    }

    return _lastCm;
}

void Altitude::setBaseline() {
    // Use current cached GPS altitude immediately — no blocking.
    // GPS altitude is noisy, but the EMA in read() converges within seconds.
    // Blocking with delay() inside flightTask stalls motor updates for seconds.
    GpsFix fix;
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        fix = gGpsFix;
        xSemaphoreGive(gMutex);
    }
    if (fix.valid && fix.altValid) {
        _offsetM = (float)fix.altM;
        _lastCm  = 0.0f;
    }
    // If no fix yet, leave existing baseline — better than blocking.
}
