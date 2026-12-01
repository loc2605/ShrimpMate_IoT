#include <Arduino.h>
#include <ArduinoJson.h>
#include <DHT.h>
#include <ESP32Servo.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <PubSubClient.h>
#include <DallasTemperature.h>
#include <esp_sntp.h>
#include <WiFi.h>
#include <Wire.h>
#include <math.h>
#include <time.h>

// ------------------------ Cấu hình dự án ------------------------
// Thay địa chỉ broker nếu máy chạy MQTT không truy cập được tại IP này.
// Broker công cộng dùng thử: "broker.emqx.io" (không dùng cho dữ liệu thật).
constexpr char MQTT_SERVER[] = "172.26.16.1";
constexpr uint16_t MQTT_PORT = 1883;
constexpr char WIFI_SSID[] = "Wokwi-GUEST";
constexpr char WIFI_PASSWORD[] = "";
constexpr char DEVICE_UID[] = "DEV-FEEDER-001";
constexpr char POND_ID[] = "208cf3b7-a60f-4c83-83b0-54d06fee3d97";
constexpr char FIRMWARE_VERSION[] = "1.0.0";

// ------------------------ Chân kết nối ------------------------
constexpr uint8_t SERVO_PIN = 18;
constexpr uint8_t DHT_PIN = 15;
constexpr uint8_t DO_PIN = 34;
constexpr uint8_t PH_PIN = 35;
constexpr uint8_t SALINITY_PIN = 32;
constexpr uint8_t AMMONIA_PIN = 33;
// GPIO36 (VP trên sơ đồ Wokwi ESP32 DevKit V1) là ngõ vào ADC.
constexpr uint8_t TURBIDITY_PIN = 36;
// GPIO39 (VN) là ngõ vào ADC còn trống trên sơ đồ Wokwi.
constexpr uint8_t TAN_PIN = 39;
constexpr float SIMULATED_WATER_CHANGE_M3 = 0.5f;
constexpr uint8_t WATER_TEMP_PIN = 27;
constexpr uint8_t STOP_BUTTON_PIN = 4;
constexpr uint8_t LCD_SDA_PIN = 21;
constexpr uint8_t LCD_SCL_PIN = 22;
constexpr uint8_t DHT_TYPE = DHT22;

constexpr unsigned long TELEMETRY_INTERVAL_MS = 5000;
constexpr unsigned long HEARTBEAT_INTERVAL_MS = 30000;
constexpr uint32_t NTP_SYNC_INTERVAL_MS = 30UL * 1000UL;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 10000;
constexpr unsigned long MQTT_RETRY_INTERVAL_MS = 5000;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 50;
constexpr unsigned long LCD_REFRESH_INTERVAL_MS = 500;
constexpr unsigned long SERVO_STEP_INTERVAL_MS = 20;
constexpr unsigned long MESSAGE_DISPLAY_MS = 5000;

const String feederCommandTopic =
    String("shrimpmate/devices/") + DEVICE_UID + "/feeder/command";
const String feederStatusTopic =
    String("shrimpmate/devices/") + DEVICE_UID + "/feeder/status";
const String heartbeatTopic =
    String("shrimpmate/devices/") + DEVICE_UID + "/heartbeat";
const String telemetryTopic = String("shrimpmate/telemetry/") + DEVICE_UID;

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
DHT dht(DHT_PIN, DHT_TYPE);
OneWire oneWire(WATER_TEMP_PIN);
DallasTemperature waterTemperatureSensor(&oneWire);
LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo feederServo;

struct FeedJob {
  bool active = false;
  String recordId;
  float targetAmountKg = 0.0f;
  float spreadRateKgPerMinute = 0.0f;
  float actualAmountKg = 0.0f;
  unsigned long startedAt = 0;
  unsigned long lastUpdatedAt = 0;
  unsigned long durationLimitMs = 0;
};

enum class DisplayMode : uint8_t { NORMAL, FEEDING, COMPLETED, STOPPED };

FeedJob feedJob;
DisplayMode displayMode = DisplayMode::NORMAL;
unsigned long displayModeChangedAt = 0;
unsigned long lastTelemetryAt = 0;
unsigned long lastHeartbeatAt = 0;
unsigned long lastWifiAttemptAt = 0;
unsigned long lastMqttAttemptAt = 0;
unsigned long lastLcdRefreshAt = 0;
unsigned long lastServoStepAt = 0;
int servoAngle = 0;
int servoDirection = 1;
bool buttonLastReading = HIGH;
bool buttonStableState = HIGH;
bool ntpSyncRequested = false;
volatile bool ntpTimeSynchronized = false;
volatile uint32_t ntpSyncCount = 0;
uint32_t loggedNtpSyncCount = 0;
unsigned long buttonLastChangedAt = 0;
float lastDissolvedOxygen = 5.5f;
float lastPh = 7.65f;

void connectWiFi();
void connectMqtt();
void syncNetworkTimeIfNeeded();
void onNetworkTimeSynchronized(struct timeval *timeValue);
void mqttCallback(char *topic, byte *payload, unsigned int length);
void sendTelemetry();
void sendHeartbeat();
void updateFeeding();
void updateStopButton();
void updateLcd();
void startFeeding(const JsonDocument &command);
void stopFeeding(const char *reason, const String &fallbackRecordId = "");
void completeFeeding();
void publishFeedStatus(const char *status, float actualAmountKg = -1.0f,
                       const char *stoppedReason = nullptr,
                       const String &recordId = "");
float readDissolvedOxygen();
float readPh();
float readPotentiometer(uint8_t pin, float minValue, float maxValue);
bool formatMeasuredAt(char *buffer, size_t bufferSize);
void printLcdLine(uint8_t row, const String &text);

void setup() {
  Serial.begin(115200);
  delay(100);

  pinMode(STOP_BUTTON_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(DO_PIN, ADC_11db);
  analogSetPinAttenuation(PH_PIN, ADC_11db);
  analogSetPinAttenuation(SALINITY_PIN, ADC_11db);
  analogSetPinAttenuation(AMMONIA_PIN, ADC_11db);
  analogSetPinAttenuation(TURBIDITY_PIN, ADC_11db);
  analogSetPinAttenuation(TAN_PIN, ADC_11db);

  Wire.begin(LCD_SDA_PIN, LCD_SCL_PIN);
  lcd.init();
  lcd.backlight();
  printLcdLine(0, "ShrimpMate");
  printLcdLine(1, "Khoi dong...");

  dht.begin();
  waterTemperatureSensor.begin();
  waterTemperatureSensor.setWaitForConversion(false);
  waterTemperatureSensor.requestTemperatures();
  feederServo.setPeriodHertz(50);

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);
  mqttClient.setSocketTimeout(2);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  connectWiFi();

  Serial.println();
  Serial.println("[ShrimpMate] Firmware feeder da khoi dong.");
  Serial.printf("[Config] MQTT broker: %s:%u\n", MQTT_SERVER, MQTT_PORT);
  Serial.printf("[Config] Device UID: %s | Pond ID: %s\n", DEVICE_UID, POND_ID);
}

void loop() {
  const unsigned long now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastWifiAttemptAt >= WIFI_RETRY_INTERVAL_MS) {
      connectWiFi();
    }
  } else if (!mqttClient.connected()) {
    if (now - lastMqttAttemptAt >= MQTT_RETRY_INTERVAL_MS) {
      connectMqtt();
    }
  } else {
    mqttClient.loop();
  }

  syncNetworkTimeIfNeeded();
  updateStopButton();
  updateFeeding();

  if (mqttClient.connected() && now - lastTelemetryAt >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryAt = now;
    sendTelemetry();
  }

  if (mqttClient.connected() && now - lastHeartbeatAt >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatAt = now;
    sendHeartbeat();
  }

  updateLcd();
  delay(1);
}

// Kết nối Wi-Fi theo lịch thử lại, không chặn vòng lặp điều khiển.
void connectWiFi() {
  lastWifiAttemptAt = millis();
  Serial.printf("[WiFi] Dang ket noi %s...\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void syncNetworkTimeIfNeeded() {
  if (WiFi.status() != WL_CONNECTED) {
    ntpSyncRequested = false;
    ntpTimeSynchronized = false;
    return;
  }

  if (!ntpSyncRequested) {
    sntp_set_time_sync_notification_cb(onNetworkTimeSynchronized);
    configTime(0, 0, "pool.ntp.org", "time.google.com",
               "time.cloudflare.com");
    sntp_set_sync_interval(NTP_SYNC_INTERVAL_MS);
    if (!sntp_restart()) {
      Serial.println("[Time] LOI: khong khoi dong lai duoc SNTP.");
      return;
    }
    ntpSyncRequested = true;
    Serial.printf("[Time] Da yeu cau dong bo NTP theo UTC moi %lu giay.\n",
                  NTP_SYNC_INTERVAL_MS / 1000UL);
  }

  if (ntpSyncCount != loggedNtpSyncCount) {
    loggedNtpSyncCount = ntpSyncCount;
    const time_t now = time(nullptr);
    struct tm utcTime;
    char timestamp[24];
    if (now >= 1704067200 && gmtime_r(&now, &utcTime) != nullptr &&
        strftime(timestamp, sizeof(timestamp), "%Y-%m-%dT%H:%M:%SZ",
                 &utcTime) > 0) {
      Serial.printf("[Time] NTP da dong bo: %s; timestamp UTC duoc phep gui.\n",
                    timestamp);
    } else {
      Serial.println("[Time] NTP callback nhan duoc nhung dong ho chua hop le.");
    }
  }
}

void onNetworkTimeSynchronized(struct timeval *timeValue) {
  if (timeValue != nullptr && timeValue->tv_sec >= 1704067200) {
    ntpTimeSynchronized = true;
    ++ntpSyncCount;
  }
}

void connectMqtt() {
  lastMqttAttemptAt = millis();
  String clientId = String(DEVICE_UID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);

  Serial.printf("[MQTT] Ket noi %s:%u...\n", MQTT_SERVER, MQTT_PORT);
  if (mqttClient.connect(clientId.c_str())) {
    Serial.println("[MQTT] Da ket noi.");
    if (!mqttClient.subscribe(feederCommandTopic.c_str(), 1)) {
      Serial.println("[MQTT] LOI: khong subscribe duoc topic lenh feeder.");
    }
    lastHeartbeatAt = millis() - HEARTBEAT_INTERVAL_MS;
    sendHeartbeat();
  } else {
    Serial.printf("[MQTT] That bai, ma loi=%d; se thu lai.\n", mqttClient.state());
  }
}

void mqttCallback(char *topic, byte *payload, unsigned int length) {
  if (feederCommandTopic != topic) {
    return;
  }

  JsonDocument commandDoc;
  const DeserializationError error = deserializeJson(commandDoc, payload, length);
  if (error) {
    Serial.printf("[MQTT] JSON lenh khong hop le: %s\n", error.c_str());
    return;
  }

  const char *command = commandDoc["command"] | "";
  const char *recordId = commandDoc["recordId"] | "";

  if (strcmp(command, "FEED") == 0) {
    startFeeding(commandDoc);
  } else if (strcmp(command, "STOP") == 0) {
    stopFeeding("Dừng khẩn cấp", recordId);
  } else {
    Serial.printf("[MQTT] Lenh khong duoc ho tro: %s\n", command);
  }
}

void startFeeding(const JsonDocument &command) {
  const char *recordId = command["recordId"] | "";
  const float amountKg = command["feedAmountKg"] | 0.0f;
  float rateKgPerMinute = command["spreadRateKgPerMinute"] | 0.0f;
  const uint32_t durationSeconds = command["durationSeconds"] | 0U;

  if (recordId[0] == '\0' || !isfinite(amountKg) || amountKg <= 0.0f) {
    Serial.println("[Feeder] Tu choi lenh: recordId/feedAmountKg khong hop le.");
    return;
  }

  if (feedJob.active) {
    Serial.println("[Feeder] Tu choi lenh FEED moi vi may dang cho an.");
    publishFeedStatus("busy", feedJob.actualAmountKg, nullptr, recordId);
    return;
  }

  if (!isfinite(rateKgPerMinute) || rateKgPerMinute <= 0.0f) {
    if (durationSeconds == 0) {
      Serial.println("[Feeder] Tu choi lenh: can spreadRate hoac duration hop le.");
      return;
    }
    rateKgPerMinute = amountKg * 60.0f / durationSeconds;
  }

  feedJob.active = true;
  feedJob.recordId = recordId;
  feedJob.targetAmountKg = amountKg;
  feedJob.spreadRateKgPerMinute = rateKgPerMinute;
  feedJob.actualAmountKg = 0.0f;
  feedJob.startedAt = millis();
  feedJob.lastUpdatedAt = feedJob.startedAt;
  feedJob.durationLimitMs =
      durationSeconds > 0 ? (unsigned long)durationSeconds * 1000UL : 0;

  if (!feederServo.attached()) {
    feederServo.attach(SERVO_PIN, 500, 2400);
  }
  servoAngle = 0;
  servoDirection = 1;
  feederServo.write(servoAngle);
  lastServoStepAt = feedJob.startedAt;

  displayMode = DisplayMode::FEEDING;
  displayModeChangedAt = feedJob.startedAt;
  publishFeedStatus("running");
  Serial.printf("[Feeder] Bat dau recordId=%s, muc tieu=%.2f kg, toc do=%.2f kg/phut.\n",
                recordId, amountKg, rateKgPerMinute);
}

// Cập nhật khối lượng theo thời gian thực, không dùng delay dài.
void updateFeeding() {
  if (!feedJob.active) {
    return;
  }

  const unsigned long now = millis();
  const unsigned long elapsedMs = now - feedJob.lastUpdatedAt;
  feedJob.lastUpdatedAt = now;
  feedJob.actualAmountKg +=
      feedJob.spreadRateKgPerMinute * (elapsedMs / 60000.0f);

  if (feedJob.actualAmountKg >= feedJob.targetAmountKg - 0.0001f) {
    completeFeeding();
    return;
  }

  if (feedJob.durationLimitMs > 0 &&
      now - feedJob.startedAt >= feedJob.durationLimitMs) {
    stopFeeding("Het thoi gian lenh");
    return;
  }

  if (now - lastServoStepAt >= SERVO_STEP_INTERVAL_MS) {
    lastServoStepAt = now;
    servoAngle += servoDirection * 5;
    if (servoAngle >= 180) {
      servoAngle = 180;
      servoDirection = -1;
    } else if (servoAngle <= 0) {
      servoAngle = 0;
      servoDirection = 1;
    }
    feederServo.write(servoAngle);
  }
}

void completeFeeding() {
  feedJob.actualAmountKg = feedJob.targetAmountKg;
  const String completedRecordId = feedJob.recordId;
  const float actualAmountKg = feedJob.actualAmountKg;

  feederServo.write(90);
  feederServo.detach();
  feedJob.active = false;
  displayMode = DisplayMode::COMPLETED;
  displayModeChangedAt = millis();
  publishFeedStatus("completed", actualAmountKg, nullptr, completedRecordId);
  Serial.printf("[Feeder] Hoan tat: %.2f kg.\n", actualAmountKg);
}

void stopFeeding(const char *reason, const String &fallbackRecordId) {
  const String stoppedRecordId =
      feedJob.active ? feedJob.recordId : fallbackRecordId;
  const float actualAmountKg = feedJob.active ? feedJob.actualAmountKg : 0.0f;

  if (feederServo.attached()) {
    feederServo.write(90);
    feederServo.detach();
  }
  feedJob.active = false;
  displayMode = DisplayMode::STOPPED;
  displayModeChangedAt = millis();
  publishFeedStatus("stopped", actualAmountKg, reason, stoppedRecordId);
  Serial.printf("[Feeder] DUNG KHAN CAP. Da rai %.2f kg.\n", actualAmountKg);
}

void publishFeedStatus(const char *status, float actualAmountKg,
                       const char *stoppedReason, const String &recordId) {
  if (!mqttClient.connected()) {
    Serial.println("[MQTT] Khong the gui feeder/status: broker dang mat ket noi.");
    return;
  }

  JsonDocument statusDoc;
  statusDoc["recordId"] =
      (recordId.length() > 0 || !feedJob.active) ? recordId : feedJob.recordId;
  statusDoc["deviceUid"] = DEVICE_UID;
  statusDoc["status"] = status;
  if (actualAmountKg >= 0.0f) {
    statusDoc["actualAmountKg"] = actualAmountKg;
  }
  if (stoppedReason != nullptr) {
    statusDoc["stoppedReason"] = stoppedReason;
  }

  char payload[256];
  const size_t payloadLength = serializeJson(statusDoc, payload, sizeof(payload));
  if (payloadLength == 0 ||
      !mqttClient.publish(feederStatusTopic.c_str(), payload, true)) {
    Serial.println("[MQTT] LOI: khong publish duoc feeder/status.");
  }
}

void updateStopButton() {
  const bool reading = digitalRead(STOP_BUTTON_PIN);
  if (reading != buttonLastReading) {
    buttonLastChangedAt = millis();
    buttonLastReading = reading;
  }

  if (millis() - buttonLastChangedAt >= BUTTON_DEBOUNCE_MS &&
      reading != buttonStableState) {
    buttonStableState = reading;
    if (buttonStableState == LOW) {
      stopFeeding("Dừng khẩn cấp");
    }
  }
}

float readDissolvedOxygen() {
  const int raw = analogRead(DO_PIN);
  return 3.0f + (raw / 4095.0f) * 5.0f;
}

float readPh() {
  const int raw = analogRead(PH_PIN);
  return 6.8f + (raw / 4095.0f) * 1.7f;
}

float readPotentiometer(uint8_t pin, float minValue, float maxValue) {
  const int raw = analogRead(pin);
  return minValue + (raw / 4095.0f) * (maxValue - minValue);
}

bool formatMeasuredAt(char *buffer, size_t bufferSize) {
  if (!ntpTimeSynchronized) {
    return false;
  }

  const time_t now = time(nullptr);
  if (now < 1704067200) {
    return false;
  }

  struct tm utcTime;
  if (gmtime_r(&now, &utcTime) == nullptr) {
    return false;
  }

  return strftime(buffer, bufferSize, "%Y-%m-%dT%H:%M:%SZ", &utcTime) > 0;
}

void sendTelemetry() {
  const float airTemperatureC = dht.readTemperature();
  const float humidityPercent = dht.readHumidity();
  if (!isfinite(airTemperatureC) || !isfinite(humidityPercent)) {
    Serial.println("[DHT22] LOI: khong doc duoc nhiet do/do am; bo qua telemetry.");
    return;
  }

  lastDissolvedOxygen = readDissolvedOxygen();
  lastPh = readPh();
  const float waterTemperatureC = waterTemperatureSensor.getTempCByIndex(0);
  waterTemperatureSensor.requestTemperatures();
  if (!isfinite(waterTemperatureC) ||
      waterTemperatureC == DEVICE_DISCONNECTED_C) {
    Serial.println("[DS18B20] LOI: khong doc duoc nhiet do nuoc; bo qua telemetry.");
    return;
  }
  const float salinityPpt = readPotentiometer(SALINITY_PIN, 0.0f, 40.0f);
  const float ammoniaMgL = readPotentiometer(AMMONIA_PIN, 0.01f, 1.0f);
  const float tanMgL = readPotentiometer(TAN_PIN, 0.0f, 1.0f);
  // Gioi han mo phong duoi nguong canh bao 80 NTU cho kich ban demo.
  const float turbidityNtu = readPotentiometer(TURBIDITY_PIN, 0.0f, 70.0f);

  char measuredAt[32];
  if (!formatMeasuredAt(measuredAt, sizeof(measuredAt))) {
    Serial.println("[Time] Chua dong bo NTP; bo qua telemetry.");
    return;
  }

  JsonDocument telemetryDoc;
  telemetryDoc["deviceUid"] = DEVICE_UID;
  telemetryDoc["pondId"] = POND_ID;
  telemetryDoc["measuredAt"] = measuredAt;
  telemetryDoc["ph"] = roundf(lastPh * 100.0f) / 100.0f;
  telemetryDoc["dissolvedOxygenMgL"] =
      roundf(lastDissolvedOxygen * 100.0f) / 100.0f;
  telemetryDoc["temperatureC"] =
      roundf(waterTemperatureC * 10.0f) / 10.0f;
  telemetryDoc["salinityPpt"] = roundf(salinityPpt * 10.0f) / 10.0f;
  telemetryDoc["ammoniaMgL"] = roundf(ammoniaMgL * 100.0f) / 100.0f;
  telemetryDoc["tanMgL"] = roundf(tanMgL * 100.0f) / 100.0f;
  telemetryDoc["turbidityNtu"] = roundf(turbidityNtu);

  JsonObject rawData = telemetryDoc["rawData"].to<JsonObject>();
  rawData["airTemperatureC"] = roundf(airTemperatureC * 10.0f) / 10.0f;
  rawData["humidityPercent"] = roundf(humidityPercent * 10.0f) / 10.0f;
  rawData["rainMm"] = 0.0f;
  rawData["waterChangeM3"] = SIMULATED_WATER_CHANGE_M3;
  rawData["batteryLevel"] = 95;

  char payload[512];
  const size_t payloadLength = serializeJson(telemetryDoc, payload, sizeof(payload));
  if (payloadLength == 0 ||
      !mqttClient.publish(telemetryTopic.c_str(), payload, false)) {
    Serial.println("[MQTT] LOI: khong publish duoc telemetry.");
    return;
  }

  Serial.printf(
      "[Telemetry] pH=%.2f, DO=%.2f mg/L, water=%.1f C, salinity=%.1f ppt, "
      "NH3=%.2f mg/L, TAN=%.2f mg/L, water change=%.2f m3, "
      "turbidity=%.0f NTU, air=%.1f C, RH=%.1f%%\n",
      lastPh, lastDissolvedOxygen, waterTemperatureC, salinityPpt, ammoniaMgL,
      tanMgL, SIMULATED_WATER_CHANGE_M3,
      turbidityNtu, airTemperatureC, humidityPercent);
}

void sendHeartbeat() {
  if (!mqttClient.connected()) {
    return;
  }

  JsonDocument heartbeatDoc;
  heartbeatDoc["deviceUid"] = DEVICE_UID;
  heartbeatDoc["status"] = "online";
  heartbeatDoc["firmwareVersion"] = FIRMWARE_VERSION;
  heartbeatDoc["ipAddress"] = WiFi.localIP().toString();
  heartbeatDoc["rssi"] = WiFi.RSSI();

  char payload[192];
  const size_t payloadLength = serializeJson(heartbeatDoc, payload, sizeof(payload));
  if (payloadLength == 0 ||
      !mqttClient.publish(heartbeatTopic.c_str(), payload, false)) {
    Serial.println("[MQTT] LOI: khong publish duoc heartbeat.");
  } else {
    Serial.println("[Heartbeat] Da gui heartbeat.");
  }
}

void updateLcd() {
  const unsigned long now = millis();
  if (now - lastLcdRefreshAt < LCD_REFRESH_INTERVAL_MS) {
    return;
  }
  lastLcdRefreshAt = now;

  if (displayMode == DisplayMode::COMPLETED &&
      now - displayModeChangedAt >= MESSAGE_DISPLAY_MS) {
    displayMode = DisplayMode::NORMAL;
  } else if (displayMode == DisplayMode::STOPPED &&
             now - displayModeChangedAt >= MESSAGE_DISPLAY_MS) {
    displayMode = DisplayMode::NORMAL;
  }

  switch (displayMode) {
  case DisplayMode::FEEDING: {
    const int progress = (int)roundf(
        (feedJob.actualAmountKg / feedJob.targetAmountKg) * 100.0f);
    printLcdLine(0, "FEED " + String(feedJob.actualAmountKg, 1) + "/" +
                        String(feedJob.targetAmountKg, 1) + " kg");
    printLcdLine(1, "Tien do: " + String(progress) + "%");
    break;
  }
  case DisplayMode::COMPLETED:
    printLcdLine(0, "HOAN THANH");
    printLcdLine(1, "Da rai xong cam");
    break;
  case DisplayMode::STOPPED:
    printLcdLine(0, "DA DUNG KHAN CAP");
    printLcdLine(1, "Kiem tra may rai");
    break;
  case DisplayMode::NORMAL:
    printLcdLine(0, "DO:" + String(lastDissolvedOxygen, 1) +
                        " pH:" + String(lastPh, 1));
    printLcdLine(1, mqttClient.connected() ? "MQTT: ONLINE"
                                         : "MQTT: OFFLINE");
    break;
  }
}

void printLcdLine(uint8_t row, const String &text) {
  String padded = text;
  if (padded.length() > 16) {
    padded.remove(16);
  }
  while (padded.length() < 16) {
    padded += ' ';
  }
  lcd.setCursor(0, row);
  lcd.print(padded);
}
