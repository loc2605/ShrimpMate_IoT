#include <Arduino.h>
#include <Adafruit_ADS1X15.h>
#include <RTClib.h>
#include <DallasTemperature.h>
#include <ESP32Servo.h>
#include <OneWire.h>
#include <Wire.h>
#include <PubSubClient.h>
#include <WiFi.h>

// ShrimpMate - demo đúng với phần cứng đã mua.
// ADS1115 và DS3231 dùng chung bus I2C: SDA=21, SCL=22.
constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;
constexpr uint8_t ADS1115_ADDRESS = 0x48;
constexpr uint8_t DS18B20_PIN = 4;
constexpr uint8_t SERVO_PIN = 18;

// Bốn biến trở 3590S nối vào ADS1115 A0..A3.
constexpr uint8_t POT_PH = 0;
constexpr uint8_t POT_DO = 1;
constexpr uint8_t POT_SALINITY = 2;
constexpr uint8_t POT_TURBIDITY = 3;
// Biến trở 3590S thứ năm và WH148 nối vào ADC1 của ESP32.
constexpr uint8_t POT_TAN_PIN = 34;
constexpr uint8_t POT_SERVO_PIN = 35;

constexpr uint32_t SENSOR_INTERVAL_MS = 2000;
constexpr uint32_t SERVO_INTERVAL_MS = 20;
constexpr uint8_t RTC_RAM_MAGIC = 0x53;
constexpr uint8_t RTC_RAM_BASE = 0x14; // SRAM DS3231, giữ được sau reset ESP32

// ===== MQTT: SUA 4 DONG NAY TRUOC KHI NAP =====
constexpr char WIFI_SSID[] = "THE MOODS";
constexpr char WIFI_PASSWORD[] = "xincamon";
constexpr char MQTT_HOST[] = "192.168.1.43"; // IP Wi-Fi cua may chay Mosquitto
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_DEVICE_ID[] = "shrimp-mate-01";
constexpr char MQTT_POND_ID[] = "208cf3b7-a60f-4c83-83b0-54d06fee3d97";
constexpr char MQTT_TOPIC[] = "shrimpmate/ponds/208cf3b7-a60f-4c83-83b0-54d06fee3d97/telemetry";

Adafruit_ADS1115 ads;
RTC_DS3231 rtc;
OneWire oneWire(DS18B20_PIN);
DallasTemperature temperatureSensor(&oneWire);
Servo feederServo;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

uint32_t feedCount = 0;
uint32_t lastSensorRead = 0;
uint32_t lastServoUpdate = 0;
int servoAngle = 90;
int sweepDirection = 1;
bool sweeping = false;
bool adsReady = false;
bool rtcReady = false;
uint32_t lastWifiAttempt = 0;
uint32_t lastMqttAttempt = 0;
uint32_t lastMqttPublish = 0;

int16_t readAds(uint8_t channel);
float percentFromAds(int16_t raw);
float percentFromEsp32(int raw);

void scanI2cBus() {
  Serial.println("[I2C] Dang quet bus SDA=21, SCL=22...");
  uint8_t found = 0;
  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.printf("[I2C] Tim thay thiet bi tai 0x%02X\n", address);
      ++found;
    }
  }
  if (found == 0) Serial.println("[I2C] Khong tim thay thiet bi nao.");
}

void connectWifi() {
  if (WiFi.status() == WL_CONNECTED || millis() - lastWifiAttempt < 10000) return;
  lastWifiAttempt = millis();
  Serial.printf("[WiFi] Dang ket noi %s...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void connectMqtt() {
  if (WiFi.status() != WL_CONNECTED || mqtt.connected() ||
      millis() - lastMqttAttempt < 5000) return;
  lastMqttAttempt = millis();
  const String clientId = String(MQTT_DEVICE_ID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  Serial.printf("[MQTT] Dang ket noi %s:%u...\n", MQTT_HOST, MQTT_PORT);
  if (mqtt.connect(clientId.c_str())) {
    Serial.println("[MQTT] Da ket noi.");
  } else {
    Serial.printf("[MQTT] That bai, ma loi=%d.\n", mqtt.state());
  }
}

void publishMqttData() {
  if (!mqtt.connected() || millis() - lastMqttPublish < SENSOR_INTERVAL_MS) return;
  lastMqttPublish = millis();

  const int16_t phRaw = readAds(POT_PH);
  const int16_t doRaw = readAds(POT_DO);
  const int16_t salinityRaw = readAds(POT_SALINITY);
  const int16_t turbidityRaw = readAds(POT_TURBIDITY);
  const int tanRaw = analogRead(POT_TAN_PIN);
  const int wh148Raw = analogRead(POT_SERVO_PIN);
  temperatureSensor.requestTemperatures();
  const float temperature = temperatureSensor.getTempCByIndex(0);
  const DateTime now = rtcReady ? rtc.now() : DateTime(2000, 1, 1, 0, 0, 0);

  char payload[768];
  const float ph = 6.0f + percentFromAds(phRaw) * 2.0f / 100.0f;
  const float dissolvedOxygen = percentFromAds(doRaw) * 10.0f / 100.0f;
  const float salinity = percentFromAds(salinityRaw) * 40.0f / 100.0f;
  const float turbidity = percentFromAds(turbidityRaw) * 70.0f / 100.0f;
  const float tan = percentFromEsp32(tanRaw) / 100.0f;

  snprintf(payload, sizeof(payload),
           "{\"deviceUid\":\"%s\",\"pondId\":\"%s\","
           "\"measuredAt\":\"%04d-%02d-%02dT%02d:%02d:%02dZ\","
           "\"ph\":%.2f,\"dissolvedOxygenMgL\":%.2f,\"temperatureC\":%.2f,"
           "\"salinityPpt\":%.2f,\"tanMgL\":%.2f,\"turbidityNtu\":%.0f,"
           "\"rawData\":{\"phRaw\":%d,\"doRaw\":%d,\"salinityRaw\":%d,"
           "\"turbidityRaw\":%d,\"tanRaw\":%d,\"wh148Raw\":%d,"
           "\"servoAngle\":%d,\"feedCount\":%lu}}",
           MQTT_DEVICE_ID, MQTT_POND_ID, now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second(),
           ph, dissolvedOxygen, temperature, salinity, tan, turbidity,
           phRaw, doRaw, salinityRaw, turbidityRaw, tanRaw, wh148Raw, servoAngle,
           static_cast<unsigned long>(feedCount));
  if (mqtt.publish(MQTT_TOPIC, payload)) {
    Serial.printf("[MQTT] Da gui: %s\n", payload);
  } else {
    Serial.println("[MQTT] Loi publish telemetry.");
  }
}

int16_t readAds(uint8_t channel) {
  return adsReady ? ads.readADC_SingleEnded(channel) : 0;
}
float adsVolts(int16_t raw) { return ads.computeVolts(raw); }
float percentFromAds(int16_t raw) {
  return constrain((raw + 32768.0f) * 100.0f / 65535.0f, 0.0f, 100.0f);
}
float percentFromEsp32(int raw) {
  return constrain(raw * 100.0f / 4095.0f, 0.0f, 100.0f);
}

void writeRtcRam(uint8_t address, const uint8_t *data, uint8_t length) {
  Wire.beginTransmission(0x68);
  Wire.write(address);
  Wire.write(data, length);
  Wire.endTransmission();
}

void readRtcRam(uint8_t address, uint8_t *data, uint8_t length) {
  Wire.beginTransmission(0x68);
  Wire.write(address);
  Wire.endTransmission(false);
  Wire.requestFrom(static_cast<uint8_t>(0x68), length);
  for (uint8_t i = 0; i < length; ++i) data[i] = Wire.available() ? Wire.read() : 0;
}

void saveFeedCount() {
  if (!rtcReady) return;
  uint8_t data[5] = {RTC_RAM_MAGIC, static_cast<uint8_t>(feedCount),
                     static_cast<uint8_t>(feedCount >> 8),
                     static_cast<uint8_t>(feedCount >> 16),
                     static_cast<uint8_t>(feedCount >> 24)};
  writeRtcRam(RTC_RAM_BASE, data, sizeof(data));
}

void loadFeedCount() {
  uint8_t data[5] = {};
  readRtcRam(RTC_RAM_BASE, data, sizeof(data));
  if (data[0] != RTC_RAM_MAGIC) {
    feedCount = 0;
    saveFeedCount();
    return;
  }
  feedCount = static_cast<uint32_t>(data[1]) |
              (static_cast<uint32_t>(data[2]) << 8) |
              (static_cast<uint32_t>(data[3]) << 16) |
              (static_cast<uint32_t>(data[4]) << 24);
}

void startSweep() {
  if (sweeping) return;
  sweeping = true;
  sweepDirection = 1;
  servoAngle = 0;
  feederServo.write(servoAngle);
  Serial.println("[SERVO] Bat dau mot chu ky rai mau...");
}

void updateSweep() {
  if (!sweeping || millis() - lastServoUpdate < SERVO_INTERVAL_MS) return;
  lastServoUpdate = millis();
  servoAngle += sweepDirection * 3;
  if (servoAngle >= 180) {
    servoAngle = 180;
    sweepDirection = -1;
  } else if (servoAngle <= 0 && sweepDirection < 0) {
    servoAngle = 90;
    feederServo.write(servoAngle);
    sweeping = false;
    ++feedCount;
    saveFeedCount();
    Serial.printf("[SERVO] Hoan tat. So lan da luu trong DS3231: %lu\n",
                  static_cast<unsigned long>(feedCount));
    return;
  }
  feederServo.write(servoAngle);
}

void printSensorReport() {
  const int16_t phRaw = readAds(POT_PH);
  const int16_t doRaw = readAds(POT_DO);
  const int16_t salinityRaw = readAds(POT_SALINITY);
  const int16_t turbidityRaw = readAds(POT_TURBIDITY);
  const int tanRaw = analogRead(POT_TAN_PIN);
  const int wh148Raw = analogRead(POT_SERVO_PIN);
  temperatureSensor.requestTemperatures();
  const float waterTemperature = temperatureSensor.getTempCByIndex(0);
  const DateTime now = rtcReady ? rtc.now() : DateTime(2000, 1, 1, 0, 0, 0);

  Serial.printf("\n[%04d-%02d-%02d %02d:%02d:%02d] count=%lu, servo=%d deg\n",
                now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second(),
                static_cast<unsigned long>(feedCount), servoAngle);
  Serial.printf("DS18B20: %.2f C\n", waterTemperature);
  Serial.printf("ADS1115: pH raw=%d (%.3f V, %.1f%%), DO raw=%d (%.3f V, %.1f%%)\n",
                phRaw, adsVolts(phRaw), percentFromAds(phRaw), doRaw, adsVolts(doRaw), percentFromAds(doRaw));
  Serial.printf("         salinity raw=%d (%.3f V, %.1f%%), turbidity raw=%d (%.3f V, %.1f%%)\n",
                salinityRaw, adsVolts(salinityRaw), percentFromAds(salinityRaw),
                turbidityRaw, adsVolts(turbidityRaw), percentFromAds(turbidityRaw));
  Serial.printf("ESP32 ADC: TAN raw=%d (%.1f%%), WH148 raw=%d -> %d deg\n",
                tanRaw, percentFromEsp32(tanRaw), wh148Raw, map(wh148Raw, 0, 4095, 0, 180));
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== ShrimpMate hardware demo ===");
  Serial.printf("[Config] MQTT %s:%u | topic=%s\n", MQTT_HOST, MQTT_PORT, MQTT_TOPIC);
  analogReadResolution(12);
  analogSetPinAttenuation(POT_TAN_PIN, ADC_11db);
  analogSetPinAttenuation(POT_SERVO_PIN, ADC_11db);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  adsReady = ads.begin(ADS1115_ADDRESS);
  if (!adsReady) {
    Serial.println("[LOI] Khong tim thay ADS1115 tai 0x48. Kiem tra VDD/GND/SDA/SCL.");
  } else {
    ads.setGain(GAIN_ONE); // ±4.096 V; cấp module bằng 3.3 V
    Serial.println("[OK] ADS1115 san sang.");
  }
  rtcReady = rtc.begin();
  if (!rtcReady) {
    Serial.println("[LOI] Khong tim thay DS3231 tai 0x68.");
  } else {
    if (rtc.lostPower()) {
      Serial.println("[CANH BAO] DS3231 mat nguon; dat lai theo thoi gian bien dich.");
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }
    loadFeedCount();
    Serial.printf("[OK] DS3231 san sang; count=%lu.\n", static_cast<unsigned long>(feedCount));
  }
  scanI2cBus();
  temperatureSensor.begin();
  feederServo.setPeriodHertz(50);
  feederServo.attach(SERVO_PIN, 500, 2400);
  feederServo.write(servoAngle);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  connectWifi();
  Serial.println("[OK] DS18B20 va SG90 san sang.");
  Serial.println("Lenh Serial: r = chay servo, s = dung, z = xoa bo dem DS3231.");
  printSensorReport();
}

void loop() {
  connectWifi();
  connectMqtt();
  if (mqtt.connected()) mqtt.loop();
  if (Serial.available()) {
    const char command = static_cast<char>(Serial.read());
    if (command == 'r' || command == 'R') startSweep();
    else if (command == 's' || command == 'S') {
      sweeping = false;
      servoAngle = 90;
      feederServo.write(servoAngle);
      Serial.println("[SERVO] Da dung.");
    } else if (command == 'z' || command == 'Z') {
      feedCount = 0;
      saveFeedCount();
      Serial.println("[RTC] Da xoa bo dem va luu vao DS3231.");
    }
  }
  updateSweep();
  publishMqttData();
  if (millis() - lastSensorRead >= SENSOR_INTERVAL_MS) {
    lastSensorRead = millis();
    printSensorReport();
  }
  delay(1);
}
