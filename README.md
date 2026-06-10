# ESP32 Quad-X Drone Flight Controller

A from-scratch flight controller firmware for a quad-X multirotor, built on the
**ESP32** with the Arduino framework and FreeRTOS. It runs a 500 Hz inner
stabilisation loop on one core while serving a live web dashboard and REST API
from the other — no phone app or RC receiver required. Connect to the drone's
own WiFi access point and fly it from any browser.

> ⚠️ **Safety first.** This is experimental hobby firmware that drives real
> brushless motors. **Always remove the propellers** while testing on the bench.
> Read [Safety & Failsafe](#safety--failsafe) before arming. You fly at your own
> risk.

---

## Features

- **Dual-core architecture** — flight control isolated on Core 1, networking and
  I/O on Core 0, so a slow HTTP request can never stall the motors.
- **500 Hz stabilisation loop** with a complementary filter fusing MPU6050
  accelerometer + gyro into roll/pitch, plus an EMA-filtered yaw rate.
- **Cascaded PID control** for roll, pitch, yaw rate, and altitude, with
  conditional-integration anti-windup and a deadband on each axis.
- **Motor mixer with desaturation** — preserves relative attitude differences
  between motors when the mix would otherwise clip the ESC range.
- **Live web dashboard** served from the ESP32 over its own WiFi AP — telemetry,
  motor bars, sliders, PID tuning, and GPS, all over plain HTTP.
- **GPS "follow waypoint" navigation** — parses NMEA `GGA`/`RMC`, stores up to 6
  waypoints in flash, and steers toward a target with haversine distance/bearing.
- **Blackbox logging** — flight data streamed to LittleFS as CSV via a
  non-blocking queue, downloadable from the dashboard.
- **Persistent config** — PID gains, IMU calibration, and GPS waypoints survive
  reboot in ESP32 NVS (`Preferences`).
- **Failsafe auto-land** — loss of dashboard contact triggers a controlled
  descent and disarm.

---

## Hardware

| Component        | Notes                                                        |
|------------------|-------------------------------------------------------------|
| MCU              | ESP32 (dual-core, e.g. DevKitC / WROOM-32)                   |
| IMU              | MPU6050 over I²C (±500 °/s gyro, ±4 g accel, 98 Hz DLPF)     |
| ESCs / Motors    | 4× brushless via standard 1000–2000 µs servo PWM @ 50 Hz    |
| GPS              | Any NMEA module over UART (default 9600 baud) — optional     |
| Power            | LiPo + ESC BEC / regulator appropriate to your build        |

### Pin mapping

Defined in [`user_config.h`](user_config.h). Defaults:

| Function       | GPIO |
|----------------|------|
| I²C SDA        | 21   |
| I²C SCL        | 22   |
| Motor FL       | 26   |
| Motor FR       | 27   |
| Motor BR       | 14   |
| Motor BL       | 25   |
| GPS RX (← TX)  | 23   |
| GPS TX (→ RX)  | 18   |
| Ultrasonic TRIG| 4    |
| Ultrasonic ECHO| 5    |

> The ultrasonic pins are reserved in config but the altitude source is currently
> GPS — see [Altitude](#altitude).

### Motor layout (quad-X, viewed from above, nose up)

```
   FL (CCW)        FR (CW)
        \          /
         \        /
          [ ESP32 ]      ← nose / +pitch forward
         /        \
        /          \
   BL (CW)         BR (CCW)
```

Mixer (from [`uav.ino`](uav.ino)):

```
FL = base + pitch + roll + yaw
FR = base + pitch - roll - yaw
BR = base - pitch - roll + yaw
BL = base - pitch + roll - yaw
```

---

## Architecture

The firmware is a set of FreeRTOS tasks pinned across the two ESP32 cores. They
communicate through lock-free double buffers (`std::atomic` pointer swaps) for
hot telemetry/command paths and a mutex (`gMutex`) for everything else.

```
 Core 1                         Core 0
 ──────                         ──────
 flightTask  (prio 2, 500 Hz)   wifiTask    (prio 1)  → web dashboard + REST
   sensors → filter → PID         loggerTask (prio 1)  → drains queue → CSV
   → mixer → motors               gpsTask    (prio 1)  → reads NMEA UART
   → telemetry / log queue
```

| File                                     | Responsibility                                  |
|------------------------------------------|-------------------------------------------------|
| [`uav.ino`](uav.ino)                     | Tasks, flight loop, mixer, failsafe, NVS glue   |
| [`imu.cpp`](imu.cpp) / `.h`              | MPU6050 driver + complementary filter + cal     |
| [`pid.cpp`](pid.cpp) / `.h`              | PID controller with anti-windup + deadband      |
| [`motors.cpp`](motors.cpp) / `.h`        | ESC servo-PWM output (ESP32Servo)               |
| [`altitude.cpp`](altitude.cpp) / `.h`    | Altitude estimate (GPS-derived, EMA-filtered)   |
| [`gps_nav.cpp`](gps_nav.cpp) / `.h`      | NMEA parsing, waypoints, distance/bearing       |
| [`wifi_server.cpp`](wifi_server.cpp) / `.h` | SoftAP, dashboard HTML, REST handlers        |
| [`shared_state.cpp`](shared_state.cpp) / `.h` | Cross-task buffers, command/telemetry structs |
| [`user_config.h`](user_config.h)         | Pins, gains, limits, WiFi credentials           |
| [`dshot.h`](dshot.h)                      | Optional DShot300 RMT driver (not wired into the loop) |

---

## Building & Flashing

Use the **Arduino IDE** (or `arduino-cli`) with the ESP32 board package.

1. Install the [ESP32 Arduino core](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html).
2. Install these libraries via the Library Manager:
   - **ESP32Servo**
   - **ArduinoJson**
   - `Preferences`, `LittleFS`, `Wire`, `WiFi`, `WebServer` ship with the ESP32 core.
3. Open `uav.ino` (the `.ino` and all `.cpp/.h` in this folder form one sketch).
4. Select your ESP32 board and a partition scheme that includes a filesystem
   (e.g. *Default 4MB with spiffs/LittleFS*) so blackbox logging has space.
5. Compile and upload at 115200 baud.

`arduino-cli` equivalent:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 .
arduino-cli upload  --fqbn esp32:esp32:esp32 -p COM5 .
```

---

## Usage

1. Power the drone. It boots an open-config WiFi access point:
   - **SSID:** `dron`  **Password:** `admin123`  (change in `user_config.h`)
2. Join that network and open **http://10.0.0.1** in a browser.
3. With **props off**, press **CALIBRATE** while the drone sits level and still.
4. Set throttle to zero, press **ARM**, then nudge throttle / sliders.
5. **HOVER** engages altitude hold at the target altitude (0 = hold current).

The dashboard polls `/telemetry` continuously and pushes control changes to
`/cmd`. If the browser stops talking to the drone for `FAILSAFE_TIMEOUT_MS`
(3 s) while armed, the [failsafe](#safety--failsafe) auto-land kicks in.

### Flight modes

| Mode      | Behaviour                                                         |
|-----------|------------------------------------------------------------------|
| `DISARMED`| Motors at minimum; arming and calibration allowed.               |
| `ARMED`   | Manual angle/throttle control via sliders.                       |
| `HOVER`   | Altitude-hold PID drives throttle; attitude still controllable.  |
| `LANDING` | Failsafe: setpoints zeroed, throttle ramped down, then disarm.   |

---

## REST API

All endpoints are served from the ESP32 on port 80. Bodies are JSON.

| Method | Path            | Purpose                                       |
|--------|-----------------|-----------------------------------------------|
| GET    | `/`             | Web dashboard (HTML).                         |
| GET    | `/telemetry`    | Live attitude, altitude, motors, PID gains.   |
| POST   | `/cmd`          | Roll/pitch/yaw/throttle, arm, hover, GPS flags.|
| POST   | `/pid`          | Update + persist PID gains.                   |
| POST   | `/calibrate`    | Capture level + gyro offsets (disarmed only). |
| POST   | `/esc`          | ESC calibration (max/min pulse passthrough).  |
| GET    | `/gps`          | Fix status + waypoint list + nav state.       |
| POST   | `/gps/add`      | Add a named waypoint (lat/lon).               |
| POST   | `/gps/delete`   | Delete a waypoint by index.                   |
| POST   | `/log/start`    | Begin blackbox CSV recording.                 |
| POST   | `/log/stop`     | Stop recording and flush.                     |
| GET    | `/log/download` | Download the CSV log.                         |
| POST   | `/log/clear`    | Delete the log file.                          |
| GET    | `/log/status`   | Logging state + free flash bytes.             |

---

## PID tuning

Defaults live in [`user_config.h`](user_config.h); per-axis gains can be tuned
live from the dashboard and are saved to NVS. The controller features:

- **Deadband** per axis — suppresses jitter near the setpoint.
- **Conditional-integration anti-windup** — the integral only accumulates when
  the output is unsaturated, or when the error is actively unwinding it.
- **Output clamping** — ±300 µs for attitude axes, ±200 µs for altitude.

Tune roll/pitch first (P, then D, then a little I), then yaw rate, then
altitude hold.

---

## Altitude

`Altitude::read()` currently derives height from **GPS altitude**, offset to a
baseline captured at calibration and smoothed with a strong EMA (it does *not*
drive the ultrasonic pins, despite them being defined in config). Expect
metre-level noise — adequate for loose hover, not precision landing. Swapping in
a barometer or the ultrasonic sensor is a natural extension point.

---

## GPS waypoint follow

With a fix, add waypoints from the dashboard (stored in NVS, max
`MAX_GPS_WAYPOINTS` = 6). Selecting a target and enabling **GPS FOLLOW** makes
the controller compute north/east error to the waypoint and translate it into
bounded roll/pitch setpoints (`GPS_MAX_NAV_ANGLE` = 10°). Within
`GPS_ARRIVAL_RADIUS_M` (3 m) it stops correcting. Distance/bearing use the
haversine formula in [`gps_nav.cpp`](gps_nav.cpp).

---

## Blackbox logging

When recording, the flight task pushes a fixed-size `LogEntry` to a 250-slot
queue (never blocking — entries drop if the queue is full). `loggerTask` drains
it to LittleFS as CSV, flushing every 100 rows and auto-stopping when free flash
drops below 100 KB. Columns:

```
timestamp,roll,pitch,yaw,spRoll,spPitch,spYaw,throttle,mFL,mFR,mBR,mBL,dt
```

A sample is in [`docs/sample_flight_log.csv`](docs/sample_flight_log.csv).

---

## Configuration reference

Everything tunable is in [`user_config.h`](user_config.h): WiFi credentials and
AP IP, pin map, ESC pulse limits, default PID gains and deadbands, failsafe
timeout, max angles/altitude, GPS nav constants, and loop rate.

---

## Project status & roadmap

This is a working hobby project, not a certified flight stack. Known rough edges
and ideas:

- Altitude is GPS-only and noisy — add a barometer (BMP280) or wire the
  ultrasonic sensor back in.
- The DShot300 driver (`dshot.h`) is implemented but not connected to the mixer;
  the active output path is 50 Hz servo PWM.
- WiFi credentials are hard-coded — change them before flying anywhere public.

---

## License

Released under the [MIT License](LICENSE).
