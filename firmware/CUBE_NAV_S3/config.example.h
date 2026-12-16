#pragma once
#include <stdint.h>
// Motor interlocks. Disable ENABLE_MOTORS for a bench test without motion.
constexpr bool ENABLE_MOTORS = true;
constexpr bool CALIBRATION_CONFIRMED = true;
const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char* LINK_KEY = "REPLACE_WITH_PRIVATE_LINK_KEY"; // same as hub/config.json; private LAN only
constexpr int NAV_PORT = 5016, HUB_PORT = 5017;
constexpr uint32_t LINK_TIMEOUT_MS = 2500, EDGE_TIMEOUT_MS = 30000;
// PWM is 8-bit (0–255); timings are in milliseconds. Calibrate on the actual floor.
constexpr int ALIGN_PWM = 190, TURN_PWM = 190, STRAIGHT_PWM = 190;
constexpr uint32_t ALIGN_MS = 500, PAD_PAUSE_MS = 200;
constexpr uint32_t TURN_MIN_MS = 260, TURN_MAX_MS = 3200, STRAIGHT_MAX_MS = 3200;
constexpr int PAD_CONFIRM_FRAMES = 3, CLEAR_FRAMES = 4;
// Retained for compatibility with earlier RAW-mode configurations; unused in binary mode.
constexpr float PAD_BLACK_LEVEL = 0.65f;
constexpr int NARROW_MAX = 3;
// Both labels currently share the same PD profile.
// U-turn completion is timed and sensor-based, not measured heading.
constexpr int UTURN_PWM = 190;
constexpr uint32_t UTURN_MIN_MS = 700, UTURN_MAX_MS = 4200;
constexpr uint32_t STRAIGHT_MIN_MS = 250, MARKER_WAIT_MS = 8000;
