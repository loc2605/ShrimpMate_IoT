#include <Arduino.h>
#include <RTClib.h>
#include <DallasTemperature.h>
#include <ESP32Servo.h>
#include <OneWire.h>
#include <Preferences.h>
#include <Wire.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <time.h>

// ============================================================================
// ShrimpMate_IoT — Đã chỉnh khớp 100% với mạch ESP32 hiện tại (KHÔNG dùng ADS1115)
// Cả 6 biến trở cắm thẳng cụm 6 chân ADC1 bên trái bo ESP32 (an toàn khi bật Wi-Fi):
//   SP  (GPIO 36) -> Nhiệt độ (tự dùng DS18B20 nếu có gắn trên GPIO 4)
//   SM  (GPIO 39) -> Độ pH
//   G34 (GPIO 34) -> Oxy hòa tan (DO)
//   G35 (GPIO 35) -> Độ mặn (Salinity)
//   G32 (GPIO 32) -> Độ đục (Turbidity)
//   G33 (GPIO 33) -> NH3 / Ammonia (0.01 - 1.00 mg/L)
// ============================================================================
constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;
constexpr uint8_t DS18B20_PIN = 4;
constexpr uint8_t SERVO_PIN = 18;

// 6 chân ADC1 nội trên ESP32 (khớp thứ tự vật lý từ trên xuống dưới trên bo mạch)
constexpr uint8_t POT_TEMP_PIN = 36;      // SP  (GPIO 36) - Nhiệt độ (20.0 - 40.0 °C)
constexpr uint8_t POT_PH_PIN = 39;        // SM  (GPIO 39) - pH (6.0 - 8.0)
constexpr uint8_t POT_DO_PIN = 34;        // G34 (GPIO 34) - DO (0.0 - 10.0 mg/L)
constexpr uint8_t POT_SALINITY_PIN = 35;  // G35 (GPIO 35) - Độ mặn (0.0 - 40.0 ppt)
constexpr uint8_t POT_TURBIDITY_PIN = 32; // G32 (GPIO 32) - Độ đục (0 - 70 NTU)
constexpr uint8_t POT_NH3_PIN = 33;       // G33 (GPIO 33) - NH3 / Ammonia (0.01 - 1.00 mg/L)

constexpr uint32_t SENSOR_INTERVAL_MS = 2000;
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 10000;
constexpr int SERVO_MIN_ANGLE = 10;
constexpr int SERVO_MAX_ANGLE = 170;
constexpr int SERVO_SWEEP_STEP_DEG = 4;
constexpr uint32_t SERVO_SWEEP_INTERVAL_MS = 15;
constexpr uint32_t DEFAULT_MANUAL_FEED_MS = 5000; // Gõ 'r' trên Serial -> quét liên tục 5 giây rồi tự dừng

// ===== MQTT & WI-FI: CẤU HÌNH KẾT NỐI SHRIMPMATE =====
// Đặt thông tin Wi-Fi & mật khẩu MQTT thật vào include/secrets.h (đã gitignore).
// Khi build trên CI (không có secrets.h), firmware tự dùng include/secrets.example.h.
#if defined(__has_include) && __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"
#endif
constexpr char MQTT_DEVICE_ID[] = "DEV-FEEDER-001";
constexpr char MQTT_POND_ID[] = "1a6dd454-587f-48b9-ba25-2ab8c7a5b624";
constexpr char MQTT_TOPIC_TELEMETRY[] = "shrimpmate/telemetry/DEV-FEEDER-001";
constexpr char MQTT_TOPIC_HEARTBEAT[] = "shrimpmate/devices/DEV-FEEDER-001/heartbeat";
constexpr char MQTT_TOPIC_FEEDER_CMD[] = "shrimpmate/devices/DEV-FEEDER-001/feeder/command";
constexpr char MQTT_TOPIC_FEEDER_ACK[] = "shrimpmate/devices/DEV-FEEDER-001/feeder/ack";
constexpr char MQTT_TOPIC_FEEDER_STATUS[] = "shrimpmate/devices/DEV-FEEDER-001/feeder/status";

RTC_DS3231 rtc;
OneWire oneWire(DS18B20_PIN);
DallasTemperature temperatureSensor(&oneWire);
Servo feederServo;
Preferences prefs;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

uint32_t feedCount = 0;
uint32_t lastSensorRead = 0;
uint32_t lastServoUpdate = 0;
uint32_t sweepStartedMs = 0;
uint32_t sweepDurationMs = 0; // 0 = quét 1 chu kỳ đơn (~5s); >0 = quét liên tục đúng N ms
String activeRecordId = "";
float activeTargetAmountKg = 0.0f;
float activeSpreadRateKgPerMin = 0.0f;
int servoAngle = 90;
int sweepDirection = 1;
bool sweeping = false;
bool rtcReady = false;
bool hasDs18b20 = false;
bool ntpSynced = false;
uint32_t lastWifiAttempt = 0;
uint32_t lastMqttAttempt = 0;
uint32_t lastMqttPublish = 0;
uint32_t lastHeartbeatPublish = 0;

void startSweep(uint32_t durationSec = 0, const String &recordId = "",
                float targetAmountKg = 0.0f, float spreadRateKgPerMin = 0.0f);
void stopSweep(const char *reason = nullptr);
void publishFeedAck(const String &recordId);
void publishFeedStatus(const char *status, float actualAmountKg = -1.0f, const char *stoppedReason = nullptr);
void publishHeartbeat();

// Đọc ADC1 ổn định với bộ lọc trung vị 5 mẫu
int readStableAdc(uint8_t pin)
{
  (void)analogRead(pin);
  delayMicroseconds(200);
  int samples[5];
  for (int i = 0; i < 5; ++i)
  {
    samples[i] = analogRead(pin);
    delayMicroseconds(200);
  }
  for (int i = 0; i < 4; ++i)
  {
    for (int j = i + 1; j < 5; ++j)
    {
      if (samples[j] < samples[i])
      {
        int tmp = samples[i];
        samples[i] = samples[j];
        samples[j] = tmp;
      }
    }
  }
  return samples[2];
}

float percentFromEsp32(int raw)
{
  return constrain(raw * 100.0f / 4095.0f, 0.0f, 100.0f);
}

float readTemperatureC(int &tempRawOut)
{
  if (hasDs18b20)
  {
    temperatureSensor.requestTemperatures();
    const float t = temperatureSensor.getTempCByIndex(0);
    if (t != DEVICE_DISCONNECTED_C && t > -10.0f && t < 85.0f)
    {
      tempRawOut = 0;
      return t;
    }
  }
  // Không gắn DS18B20 -> đọc từ biến trở SP (GPIO 36), dải 20.0 - 40.0 °C
  tempRawOut = readStableAdc(POT_TEMP_PIN);
  return 20.0f + percentFromEsp32(tempRawOut) * 20.0f / 100.0f;
}

void scanI2cBus()
{
  Serial.println("[I2C] Dang quet bus SDA=21, SCL=22...");
  uint8_t found = 0;
  for (uint8_t address = 1; address < 127; ++address)
  {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0)
    {
      Serial.printf("[I2C] Tim thay thiet bi tai 0x%02X\n", address);
      ++found;
    }
  }
  if (found == 0)
    Serial.println("[I2C] Khong tim thay thiet bi nao.");
}

void connectWifi()
{
  if (WiFi.status() == WL_CONNECTED || millis() - lastWifiAttempt < 10000)
    return;
  lastWifiAttempt = millis();
  Serial.printf("[WiFi] Dang ket noi %s...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void syncNtpIfNeeded()
{
  if (ntpSynced || WiFi.status() != WL_CONNECTED)
    return;
  configTime(0, 0, "pool.ntp.org", "time.google.com");
  struct tm ti;
  if (getLocalTime(&ti, 500))
  {
    ntpSynced = true;
    if (rtcReady)
    {
      rtc.adjust(DateTime(ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
                          ti.tm_hour, ti.tm_min, ti.tm_sec));
    }
    Serial.println("[NTP] Da dong bo gio UTC thuc te.");
  }
}

DateTime getCurrentUtcTime()
{
  if (rtcReady)
    return rtc.now();
  struct tm ti;
  if (getLocalTime(&ti, 50))
  {
    return DateTime(ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
                    ti.tm_hour, ti.tm_min, ti.tm_sec);
  }
  return DateTime(2026, 12, 5, 0, 0, 0);
}

// Helper trích xuất giá trị số/chuỗi từ JSON lệnh feeder (không cần thêm thư viện)
String extractJsonString(const String &json, const char *key)
{
  String pattern = String("\"") + key + "\"";
  int keyPos = json.indexOf(pattern);
  if (keyPos < 0)
    return "";
  int colonPos = json.indexOf(':', keyPos + pattern.length());
  if (colonPos < 0)
    return "";
  int firstQuote = json.indexOf('"', colonPos + 1);
  if (firstQuote < 0)
    return "";
  int secondQuote = json.indexOf('"', firstQuote + 1);
  if (secondQuote < 0)
    return "";
  return json.substring(firstQuote + 1, secondQuote);
}

float extractJsonNumber(const String &json, const char *key, float fallback = 0.0f)
{
  String pattern = String("\"") + key + "\"";
  int keyPos = json.indexOf(pattern);
  if (keyPos < 0)
    return fallback;
  int colonPos = json.indexOf(':', keyPos + pattern.length());
  if (colonPos < 0)
    return fallback;
  int i = colonPos + 1;
  while (i < static_cast<int>(json.length()) &&
         (json[i] == ' ' || json[i] == '\t' || json[i] == '"'))
  {
    ++i;
  }
  int start = i;
  while (i < static_cast<int>(json.length()) &&
         ((json[i] >= '0' && json[i] <= '9') || json[i] == '.' || json[i] == '-'))
  {
    ++i;
  }
  if (i <= start)
    return fallback;
  return json.substring(start, i).toFloat();
}

void formatUtcIso(char *out, size_t outSize)
{
  const DateTime now = getCurrentUtcTime();
  snprintf(out, outSize, "%04d-%02d-%02dT%02d:%02d:%02dZ",
           now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second());
}

void publishFeedAck(const String &recordId)
{
  if (!mqtt.connected())
    return;
  char ts[32];
  formatUtcIso(ts, sizeof(ts));
  char buf[256];
  const char *recId = recordId.length() > 0 ? recordId.c_str() : "manual";
  snprintf(buf, sizeof(buf),
           "{\"recordId\":\"%s\",\"deviceUid\":\"%s\",\"status\":\"ACK\",\"timestamp\":\"%s\"}",
           recId, MQTT_DEVICE_ID, ts);
  if (mqtt.publish(MQTT_TOPIC_FEEDER_ACK, buf, false))
  {
    Serial.printf("[MQTT FEEDER ACK] >> %s\n", buf);
  }
}

void publishFeedStatus(const char *status, float actualAmountKg, const char *stoppedReason)
{
  if (!mqtt.connected())
    return;
  char ts[32];
  formatUtcIso(ts, sizeof(ts));
  char buf[384];
  const char *recId = activeRecordId.length() > 0 ? activeRecordId.c_str() : "manual";
  if (stoppedReason != nullptr && actualAmountKg >= 0.0f)
  {
    snprintf(buf, sizeof(buf),
             "{\"recordId\":\"%s\",\"deviceUid\":\"%s\",\"status\":\"%s\","
             "\"actualAmountKg\":%.2f,\"stoppedReason\":\"%s\",\"timestamp\":\"%s\"}",
             recId, MQTT_DEVICE_ID, status, actualAmountKg, stoppedReason, ts);
  }
  else if (actualAmountKg >= 0.0f)
  {
    snprintf(buf, sizeof(buf),
             "{\"recordId\":\"%s\",\"deviceUid\":\"%s\",\"status\":\"%s\","
             "\"actualAmountKg\":%.2f,\"timestamp\":\"%s\"}",
             recId, MQTT_DEVICE_ID, status, actualAmountKg, ts);
  }
  else
  {
    snprintf(buf, sizeof(buf),
             "{\"recordId\":\"%s\",\"deviceUid\":\"%s\",\"status\":\"%s\",\"timestamp\":\"%s\"}",
             recId, MQTT_DEVICE_ID, status, ts);
  }
  if (mqtt.publish(MQTT_TOPIC_FEEDER_STATUS, buf, false))
  {
    Serial.printf("[MQTT FEEDER STATUS] >> %s\n", buf);
  }
}

void onMqttMessage(char *topic, byte *payload, unsigned int length)
{
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; ++i)
    msg += static_cast<char>(payload[i]);
  Serial.printf("[MQTT CMD] << [%s] %s\n", topic, msg.c_str());
  if (String(topic) == MQTT_TOPIC_FEEDER_CMD)
  {
    // Hỗ trợ cả "command": "FEED"/"STOP" (chuẩn BE) lẫn "action": "start"/"stop"
    String cmd = extractJsonString(msg, "command");
    if (cmd.length() == 0)
      cmd = extractJsonString(msg, "action");
    cmd.toUpperCase();

    String recordId = extractJsonString(msg, "recordId");
    if (cmd == "STOP")
    {
      if (recordId.length() > 0 && activeRecordId.length() == 0)
        activeRecordId = recordId;
      stopSweep("Dung theo lenh MQTT");
      return;
    }

    // Gửi ACK ngay lập tức lên /feeder/ack (bắt buộc trong 20s với cữ ăn theo lịch)
    publishFeedAck(recordId);

    float feedAmountKg = extractJsonNumber(msg, "feedAmountKg", 0.0f);
    if (feedAmountKg <= 0.0f)
      feedAmountKg = extractJsonNumber(msg, "amountKg", 0.0f);
    float spreadRate = extractJsonNumber(msg, "spreadRateKgPerMinute", 0.0f);
    uint32_t durationSec = static_cast<uint32_t>(extractJsonNumber(msg, "durationSeconds", 0.0f));

    // Nếu BE không gửi durationSeconds mà gửi feedAmountKg & spreadRateKgPerMinute -> tự tính thời gian rải
    if (durationSec == 0 && feedAmountKg > 0.0f && spreadRate > 0.0f)
    {
      durationSec = static_cast<uint32_t>(ceilf((feedAmountKg / spreadRate) * 60.0f));
    }

    startSweep(durationSec, recordId, feedAmountKg, spreadRate);
  }
}

void publishHeartbeat()
{
  if (!mqtt.connected())
    return;
  char hb[256];
  snprintf(hb, sizeof(hb),
           "{\"deviceUid\":\"%s\",\"pondId\":\"%s\",\"status\":\"online\"}",
           MQTT_DEVICE_ID, MQTT_POND_ID);
  if (mqtt.publish(MQTT_TOPIC_HEARTBEAT, hb))
  {
    Serial.printf("[MQTT HB] >> %s\n", hb);
  }
}

void connectMqtt()
{
  if (WiFi.status() != WL_CONNECTED || mqtt.connected() ||
      millis() - lastMqttAttempt < 5000)
    return;
  lastMqttAttempt = millis();
  const String clientId = String(MQTT_DEVICE_ID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  Serial.printf("[MQTT] Dang ket noi %s:%u...\n", MQTT_HOST, MQTT_PORT);
  const bool hasAuth = strlen(MQTT_USERNAME) > 0;
  const bool connected = hasAuth
    ? mqtt.connect(clientId.c_str(), MQTT_USERNAME, MQTT_PASSWORD)
    : mqtt.connect(clientId.c_str());
  if (connected)
  {
    Serial.println("[MQTT] Da ket noi.");
    mqtt.subscribe(MQTT_TOPIC_FEEDER_CMD);
    publishHeartbeat();
    lastHeartbeatPublish = millis();
  }
  else
  {
    Serial.printf("[MQTT] That bai, ma loi=%d.\n", mqtt.state());
  }
}

void saveFeedCount()
{
  prefs.putULong("feedCount", feedCount);
}

void loadFeedCount()
{
  feedCount = prefs.getULong("feedCount", 0);
}

void publishMqttData()
{
  if (!mqtt.connected() || millis() - lastMqttPublish < SENSOR_INTERVAL_MS)
    return;
  lastMqttPublish = millis();

  const int phRaw = readStableAdc(POT_PH_PIN);
  const int doRaw = readStableAdc(POT_DO_PIN);
  const int salinityRaw = readStableAdc(POT_SALINITY_PIN);
  const int turbidityRaw = readStableAdc(POT_TURBIDITY_PIN);
  const int nh3Raw = readStableAdc(POT_NH3_PIN);
  int tempRaw = 0;
  const float temperature = readTemperatureC(tempRaw);
  const int wh148Raw = 0; // Cả 6 chân ADC1 đã dùng cho 6 chỉ số nước
  const DateTime now = getCurrentUtcTime();

  char payload[768];
  const float ph = 6.0f + percentFromEsp32(phRaw) * 2.0f / 100.0f;
  const float dissolvedOxygen = percentFromEsp32(doRaw) * 10.0f / 100.0f;
  const float salinity = percentFromEsp32(salinityRaw) * 40.0f / 100.0f;
  const float turbidity = percentFromEsp32(turbidityRaw) * 70.0f / 100.0f;
  const float ammoniaMgL = 0.01f + percentFromEsp32(nh3Raw) * 0.99f / 100.0f;

  snprintf(payload, sizeof(payload),
           "{\"deviceUid\":\"%s\",\"pondId\":\"%s\","
           "\"measuredAt\":\"%04d-%02d-%02dT%02d:%02d:%02dZ\","
           "\"ph\":%.2f,\"dissolvedOxygenMgL\":%.2f,\"temperatureC\":%.2f,"
           "\"salinityPpt\":%.2f,\"ammoniaMgL\":%.2f,\"turbidityNtu\":%.0f,"
           "\"rawData\":{\"phRaw\":%d,\"doRaw\":%d,\"salinityRaw\":%d,"
           "\"turbidityRaw\":%d,\"nh3Raw\":%d,\"tempRaw\":%d,\"wh148Raw\":%d,"
           "\"servoAngle\":%d,\"feedCount\":%lu}}",
           MQTT_DEVICE_ID, MQTT_POND_ID, now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second(),
           ph, dissolvedOxygen, temperature, salinity, ammoniaMgL, turbidity,
           phRaw, doRaw, salinityRaw, turbidityRaw, nh3Raw, tempRaw, wh148Raw, servoAngle,
           static_cast<unsigned long>(feedCount));
  if (mqtt.publish(MQTT_TOPIC_TELEMETRY, payload))
  {
    Serial.printf("[MQTT] Da gui: %s\n", payload);
  }
  else
  {
    Serial.println("[MQTT] Loi publish telemetry.");
  }
}

float computeActualAmountKg()
{
  if (activeSpreadRateKgPerMin > 0.0f)
  {
    float elapsedMin = (millis() - sweepStartedMs) / 60000.0f;
    float fed = activeSpreadRateKgPerMin * elapsedMin;
    if (activeTargetAmountKg > 0.0f && fed > activeTargetAmountKg)
      fed = activeTargetAmountKg;
    return fed;
  }
  if (sweepDurationMs > 0 && activeTargetAmountKg > 0.0f)
  {
    float ratio = static_cast<float>(millis() - sweepStartedMs) / static_cast<float>(sweepDurationMs);
    if (ratio > 1.0f)
      ratio = 1.0f;
    return activeTargetAmountKg * ratio;
  }
  return activeTargetAmountKg;
}

void stopSweep(const char *reason)
{
  const bool wasRunning = sweeping;
  const float actualFedKg = wasRunning ? computeActualAmountKg() : 0.0f;
  sweeping = false;
  sweepDurationMs = 0;
  servoAngle = 90;
  if (feederServo.attached())
  {
    feederServo.write(servoAngle);
    delay(150);
    feederServo.detach(); // Ngắt hẳn xung PWM -> motor dừng tuyệt đối tại 90°
  }
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  if (wasRunning && reason != nullptr)
  {
    publishFeedStatus("stopped", actualFedKg, reason);
  }
  Serial.printf("[SERVO] Da dung va ngat PWM (da rai=%.2f kg).\n", actualFedKg);
}

void startSweep(uint32_t durationSec, const String &recordId,
                float targetAmountKg, float spreadRateKgPerMin)
{
  sweeping = true;
  sweepStartedMs = millis();
  lastServoUpdate = sweepStartedMs;
  sweepDurationMs = (durationSec > 0) ? (durationSec * 1000UL) : DEFAULT_MANUAL_FEED_MS;
  activeRecordId = recordId;
  activeTargetAmountKg = targetAmountKg;
  activeSpreadRateKgPerMin = spreadRateKgPerMin;

  if (!feederServo.attached())
  {
    feederServo.setPeriodHertz(50);
    feederServo.attach(SERVO_PIN, 500, 2400);
    servoAngle = 90;
    sweepDirection = 1;
  }
  feederServo.write(servoAngle);
  publishFeedStatus("running");
  Serial.printf("[SERVO] Quet lien tuc (%d-%d deg) %.2f kg trong %lu giay (recordId=%s)...\n",
                SERVO_MIN_ANGLE, SERVO_MAX_ANGLE, targetAmountKg,
                static_cast<unsigned long>(sweepDurationMs / 1000UL),
                recordId.length() > 0 ? recordId.c_str() : "manual");
}

void completeSweep()
{
  servoAngle = 90;
  if (feederServo.attached())
  {
    feederServo.write(servoAngle);
    delay(150);
    feederServo.detach(); // Ngắt PWM sau khi hoàn tất -> motor đứng im hoàn toàn
  }
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  sweeping = false;
  sweepDurationMs = 0;
  ++feedCount;
  saveFeedCount();
  publishFeedStatus("completed", activeTargetAmountKg);
  Serial.printf("[SERVO] Hoan tat %.2f kg. So lan da luu trong Flash NVS: %lu\n",
                activeTargetAmountKg, static_cast<unsigned long>(feedCount));
}

void updateSweep()
{
  if (!sweeping)
    return;

  const uint32_t now = millis();
  if (now - sweepStartedMs >= sweepDurationMs)
  {
    completeSweep();
    return;
  }

  if (now - lastServoUpdate >= SERVO_SWEEP_INTERVAL_MS)
  {
    lastServoUpdate = now;
    servoAngle += sweepDirection * SERVO_SWEEP_STEP_DEG;
    if (servoAngle >= SERVO_MAX_ANGLE)
    {
      servoAngle = SERVO_MAX_ANGLE;
      sweepDirection = -1;
    }
    else if (servoAngle <= SERVO_MIN_ANGLE)
    {
      servoAngle = SERVO_MIN_ANGLE;
      sweepDirection = 1;
    }
    feederServo.write(servoAngle);
  }
}

void printSensorReport()
{
  const int phRaw = readStableAdc(POT_PH_PIN);
  const int doRaw = readStableAdc(POT_DO_PIN);
  const int salinityRaw = readStableAdc(POT_SALINITY_PIN);
  const int turbidityRaw = readStableAdc(POT_TURBIDITY_PIN);
  const int nh3Raw = readStableAdc(POT_NH3_PIN);
  int tempRaw = 0;
  const float waterTemperature = readTemperatureC(tempRaw);
  const DateTime now = getCurrentUtcTime();

  Serial.printf("\n[%04d-%02d-%02d %02d:%02d:%02d] count=%lu, servo=%d deg\n",
                now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second(),
                static_cast<unsigned long>(feedCount), servoAngle);
  Serial.printf("Nhiet do (%s): %.2f C (raw=%d)\n",
                hasDs18b20 ? "DS18B20 G4" : "Bien tro SP/36", waterTemperature, tempRaw);
  Serial.printf("ADC1: pH(SM/39)=%.2f (raw=%d), DO(G34)=%.2f mg/L (raw=%d)\n",
                6.0f + percentFromEsp32(phRaw) * 2.0f / 100.0f, phRaw,
                percentFromEsp32(doRaw) * 10.0f / 100.0f, doRaw);
  Serial.printf("      Sal(G35)=%.2f ppt (raw=%d), Turb(G32)=%.0f NTU (raw=%d), NH3(G33)=%.2f mg/L (raw=%d)\n",
                percentFromEsp32(salinityRaw) * 40.0f / 100.0f, salinityRaw,
                percentFromEsp32(turbidityRaw) * 70.0f / 100.0f, turbidityRaw,
                0.01f + percentFromEsp32(nh3Raw) * 0.99f / 100.0f, nh3Raw);
}

void setup()
{
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== ShrimpMate hardware demo (6x ADC1 - NO ADS1115) ===");
  Serial.printf("[Config] MQTT %s:%u | topic=%s\n", MQTT_HOST, MQTT_PORT, MQTT_TOPIC_TELEMETRY);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // Mở bộ nhớ Flash NVS để lưu feedCount bền vững (thay SRAM DS3231 không tồn tại)
  prefs.begin("shrimpmate", false);
  loadFeedCount();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  rtcReady = rtc.begin();
  if (!rtcReady)
  {
    Serial.println("[INFO] Khong tim thay DS3231 tai 0x68 -> dung gio mac dinh.");
  }
  else
  {
    if (rtc.lostPower())
    {
      Serial.println("[CANH BAO] DS3231 mat nguon; dat lai theo thoi gian bien dich.");
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }
    Serial.printf("[OK] DS3231 san sang; count=%lu.\n", static_cast<unsigned long>(feedCount));
  }
  scanI2cBus();

  temperatureSensor.begin();
  hasDs18b20 = (temperatureSensor.getDeviceCount() > 0);
  if (hasDs18b20)
  {
    Serial.println("[OK] DS18B20 san sang tren GPIO 4.");
  }
  else
  {
    Serial.println("[INFO] Khong gan DS18B20 -> tu dong doc Nhiet do tu bien tro SP (GPIO 36).");
  }

  // Không attach Servo lúc khởi động để motor đứng im 100% khi mới cắm điện
  // (chỉ attach khi có lệnh chạy và tự detach ngay khi dừng/hoàn tất)
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  mqtt.setBufferSize(1024); // Bắt buộc >= 512 vì payload JSON dài ~360 byte
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  connectWifi();

  Serial.println("[OK] 6 kenh ADC1 (SP, SM, G34, G35, G32, G33) va Servo SG90 (G18) san sang.");
  Serial.println("Lenh Serial: r = chay servo, s = dung, z = xoa bo dem.");
  printSensorReport();
}

void loop()
{
  connectWifi();
  syncNtpIfNeeded();
  connectMqtt();
  if (mqtt.connected())
  {
    mqtt.loop();
    if (millis() - lastHeartbeatPublish >= HEARTBEAT_INTERVAL_MS)
    {
      lastHeartbeatPublish = millis();
      publishHeartbeat();
    }
  }
  if (Serial.available())
  {
    const char command = static_cast<char>(Serial.read());
    if (command == 'r' || command == 'R')
      startSweep();
    else if (command == 's' || command == 'S')
    {
      stopSweep();
    }
    else if (command == 'z' || command == 'Z')
    {
      feedCount = 0;
      saveFeedCount();
      Serial.println("[NVS] Da xoa bo dem va luu vao Flash.");
    }
  }
  updateSweep();
  publishMqttData();
  if (millis() - lastSensorRead >= SENSOR_INTERVAL_MS)
  {
    lastSensorRead = millis();
    printSensorReport();
  }
  delay(1);
}