#pragma once
#include <stdint.h>

// Copy this file to include/secrets.h and fill in your real Wi-Fi & VPS MQTT credentials.
// include/secrets.h is gitignored and will NOT be committed to Git.
constexpr char WIFI_SSID[] = "YOUR_WIFI_SSID";
constexpr char WIFI_PASSWORD[] = "YOUR_WIFI_PASSWORD";
constexpr char MQTT_HOST[] = "34.87.11.123"; // Google Cloud VPS (shrimpmate-prod)
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_USERNAME[] = "shrimpmate_iot";
constexpr char MQTT_PASSWORD[] = ""; // Fill MQTT_ESP32_PASS from VPS .env.prod
