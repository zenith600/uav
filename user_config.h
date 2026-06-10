#pragma once

// --- WiFi AP ---
#define WIFI_SSID          "dron"
#define WIFI_PASSWORD      "admin123"
#define DRONE_AP_IP        "10.0.0.1"
#define WIFI_CHANNEL       6

// --- Pin Mapping ---
#define PIN_I2C_SDA        21
#define PIN_I2C_SCL        22


#define PIN_MOTOR_FL       26
#define PIN_MOTOR_FR       27
#define PIN_MOTOR_BR       14
#define PIN_MOTOR_BL       25

#define PIN_ULTRA_TRIG     4
#define PIN_ULTRA_ECHO     5

#define PIN_GPS_RX         23
#define PIN_GPS_TX         18
#define GPS_BAUD_RATE      9600

// --- ESC / Motor Limits ---
#define MOTOR_MIN_US       1000
#define MOTOR_MAX_US       2000
#define MOTOR_IDLE_US      1050

// --- Default PID Gains ---
#define PID_ROLL_KP        1.5f
#define PID_ROLL_KI        0.02f
#define PID_ROLL_KD        0.8f

#define PID_PITCH_KP       1.5f
#define PID_PITCH_KI       0.02f
#define PID_PITCH_KD       0.8f

#define PID_YAW_KP         2.0f
#define PID_YAW_KI         0.05f
#define PID_YAW_KD         0.0f

#define PID_ALT_KP         2.0f
#define PID_ALT_KI         0.1f
#define PID_ALT_KD         1.0f

// --- PID Deadbands ---
#define PID_ROLL_DEADBAND  2.0f   // degrees
#define PID_PITCH_DEADBAND 2.0f   // degrees
#define PID_YAW_DEADBAND   1.0f   // deg/s
#define PID_ALT_DEADBAND   2.0f   // cm

// --- Safety ---
#define FAILSAFE_TIMEOUT_MS  3000
#define MAX_ROLL_ANGLE       30.0f
#define MAX_PITCH_ANGLE      30.0f
#define MAX_ALTITUDE_CM      300.0f

// --- GPS follow ---
#define MAX_GPS_WAYPOINTS     6
#define GPS_FIX_TIMEOUT_MS    3000
#define GPS_ARRIVAL_RADIUS_M  3.0f
#define GPS_MAX_NAV_ANGLE     10.0f
#define GPS_NAV_KP            0.35f
#define GPS_NORTH_PITCH_SIGN  1.0f
#define GPS_EAST_ROLL_SIGN    1.0f

// --- Loop rate ---
#define LOOP_RATE_HZ         500
#define LOOP_PERIOD_US       (1000000 / LOOP_RATE_HZ)

// --- Complementary filter weight for gyro ---
#define COMP_ALPHA           0.98f
