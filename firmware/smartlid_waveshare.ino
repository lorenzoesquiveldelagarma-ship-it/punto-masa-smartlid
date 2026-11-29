#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#define MQTT_MAX_PACKET_SIZE 1024
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_BME280.h>
#include <VL53L0X.h>   // Pololu VL53L0X
#include <string.h>
#include "lcd_mini.h"
#include <driver/gpio.h>
#include <driver/rtc_io.h>

// Punto Masa v1.0 - configuration portal, measurement, MQTT and deep sleep
// Hardware target: ESP32-C6 / Waveshare ESP32-C6-LCD-1.47 (adaptado para el Punto Masa de Lorenzo)
// Sensores: VL53L0X (0x29) + BME280 (0x76). Bateria por divisor 2x100k en GPIO1.
// Purpose: setup AP fallback, configuration page, measurement, MQTT publishing and deep sleep.

const char* AP_SSID = "PuntoMasa-Setup";
const char* AP_PASSWORD = "puntomasa123"; // Minimum 8 chars. Change later for release.
const char* APP_VERSION = "v1.0";
const char* APP_TITLE = "Punto Masa - Tapa inteligente para masa madre";

constexpr byte DNS_PORT = 53;
constexpr int WEB_PORT = 80;
constexpr int LED_PIN = 8;            // LED RGB WS2812 de la placa
constexpr int LCD_BL_PIN = 22;         // luz de fondo de la pantalla (apagada por ahora)
constexpr int I2C_SDA_PIN = 2;
constexpr int I2C_SCL_PIN = 3;
constexpr int VL53L1X_XSHUT_PIN = 18;  // XSHUT del VL53L0X
constexpr int BATTERY_ADC_PIN = 1;
constexpr int CUSTOM_PROFILE_SLOTS = 5;
constexpr int MAX_DISTANCE_SAMPLES = 20;
constexpr int DISTANCE_SAMPLE_DELAY_MS = 60;
constexpr unsigned long MQTT_FLUSH_MS = 2500;
constexpr unsigned long SERIAL_WAIT_MS = 5000;

DNSServer dnsServer;
WebServer server(WEB_PORT);
Preferences prefs;
WiFiClient mqttWifiClient;
PubSubClient mqttClient(mqttWifiClient);
Adafruit_BME280 bme;
VL53L0X tof;

bool ledState = false;
bool alwaysOnWaiting = false;
unsigned long nextCycleAtMs = 0;

// ---- Pantalla ST7789 172x320 de la Waveshare ESP32-C6-LCD-1.47 ----
constexpr int LCD_MOSI_PIN = 6;
constexpr int LCD_SCLK_PIN = 7;
constexpr int LCD_CS_PIN = 14;
constexpr int LCD_DC_PIN = 15;
constexpr int LCD_RST_PIN = 21;
// Estado de carga del TP4056: CHRG y STDBY son salidas open-drain (bajas = activo).
// CHRG va a GPIO0 porque es un pin LP y puede despertar a la ESP al conectar el cargador.
constexpr int CHG_CHRG_PIN = 0;
constexpr int CHG_STDBY_PIN = 19;
enum ChargeState { CHARGE_NONE = 0, CHARGE_CHARGING = 1, CHARGE_FULL = 2 };
unsigned long lastChargePollMs = 0;
int lastChargeShown = -1;
MiniLcd* gfx = new MiniLcd(LCD_SCLK_PIN, LCD_MOSI_PIN, LCD_CS_PIN, LCD_DC_PIN, LCD_RST_PIN);
bool displayReady = false;
bool setupApActive = false;
bool restartPending = false;
bool webServerStoppedByTimeout = false;
bool configSessionActive = false;
bool measurementStarted = false;
bool baselineResetRequested = false;
bool bmeReady = false;
bool tofReady = false;
unsigned long restartAtMs = 0;
unsigned long bootCompletedAtMs = 0;
unsigned long lastConfigActivityMs = 0;
String mqttClientId;

RTC_DATA_ATTR uint32_t bootCount = 0;
RTC_DATA_ATTR bool baselineDistanceSet = false;
RTC_DATA_ATTR int baselineDistanceMm = -1;
RTC_DATA_ATTR int initialHeightFromBottomMm = -1;

struct PuntoMasaConfig {
  String jarId = "jar01";
  String wifiSsid = "";
  String wifiPassword = "";
  String mqttHost = "";
  uint16_t mqttPort = 1883;
  String mqttUser = "";
  String mqttPassword = "";
  int wifiConnectTimeoutS = 15;
  int wifiConnectRetries = 3;
  bool wifiLockBssid = false;
  int wifiRssiWarningDbm = -75;
  String jarProfile = "weck_743_rr100";
  int distanceOffsetMm = 0;
  String filterMode = "median_without_first";
  String baselineMode = "manual";
  float batteryLowThresholdV = 3.60f;
  float batteryCriticalThresholdV = 3.40f;
  int sampleCount = 7;
  int sleepIntervalMin = 10;
  int configWindowS = 120;
  int configSessionTimeoutS = 300;
  String displayMode = "always_on";   // always_on (con USB) | after_measure (ahorro de bateria)
  int displayHoldS = 20;               // segundos encendida tras medir en modo after_measure
};

PuntoMasaConfig config;
String customProfileNames[CUSTOM_PROFILE_SLOTS];
int customSensorToBottomMm[CUSTOM_PROFILE_SLOTS];
int customUsableHeightMm[CUSTOM_PROFILE_SLOTS];
bool customProfileUsed[CUSTOM_PROFILE_SLOTS];

struct DistanceDebug {
  int samples[MAX_DISTANCE_SAMPLES];
  int validValues[MAX_DISTANCE_SAMPLES];
  int validCount = 0;
  int timeoutCount = 0;
  int minMm = -1;
  int maxMm = -1;
  int firstMm = -1;
  int medianAllMm = -1;
  int medianWithoutFirstMm = -1;
  int medianNonZeroMm = -1;
  int averageWithoutMinMaxMm = -1;
  int selectedRawMm = -1;
  String samplesCsv;
};

struct Measurements {
  float batteryVoltage = NAN;
  int chargeState = 0;
  float temperature = NAN;
  float humidity = NAN;
  float pressure = NAN;
  int surfaceDistanceRawMm = -1;
  int surfaceDistanceMm = -1;
  int heightFromBottomMm = -1;
  int initialHeightFromBottomMm = -1;
  int riseFromStartMm = 0;
  float risePct = 0.0f;
  int baselineDistanceMm = -1;
  int wifiRssi = 0;
  uint32_t boot = 0;
  int wakeReason = 0;
  unsigned long sensorMs = 0;
  unsigned long mqttConnectMs = 0;
  unsigned long cycleMs = 0;
  bool bmeOk = false;
  bool tofOk = false;
  bool tofTimeout = false;
  bool baselineSet = false;
  DistanceDebug distanceDebug;
};

const char* wifiStatusName(wl_status_t status) {
  switch (status) {
    case WL_IDLE_STATUS: return "WL_IDLE_STATUS";
    case WL_NO_SSID_AVAIL: return "WL_NO_SSID_AVAIL";
    case WL_SCAN_COMPLETED: return "WL_SCAN_COMPLETED";
    case WL_CONNECTED: return "WL_CONNECTED";
    case WL_CONNECT_FAILED: return "WL_CONNECT_FAILED";
    case WL_CONNECTION_LOST: return "WL_CONNECTION_LOST";
    case WL_DISCONNECTED: return "WL_DISCONNECTED";
    default: return "UNKNOWN";
  }
}

const char* encryptionName(wifi_auth_mode_t type) {
  switch (type) {
    case WIFI_AUTH_OPEN: return "OPEN";
    case WIFI_AUTH_WEP: return "WEP";
    case WIFI_AUTH_WPA_PSK: return "WPA_PSK";
    case WIFI_AUTH_WPA2_PSK: return "WPA2_PSK";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA_WPA2_PSK";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2_ENTERPRISE";
    case WIFI_AUTH_WPA3_PSK: return "WPA3_PSK";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2_WPA3_PSK";
    default: return "UNKNOWN";
  }
}

const char* resetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_UNKNOWN: return "ESP_RST_UNKNOWN";
    case ESP_RST_POWERON: return "ESP_RST_POWERON";
    case ESP_RST_EXT: return "ESP_RST_EXT";
    case ESP_RST_SW: return "ESP_RST_SW";
    case ESP_RST_PANIC: return "ESP_RST_PANIC";
    case ESP_RST_INT_WDT: return "ESP_RST_INT_WDT";
    case ESP_RST_TASK_WDT: return "ESP_RST_TASK_WDT";
    case ESP_RST_WDT: return "ESP_RST_WDT";
    case ESP_RST_DEEPSLEEP: return "ESP_RST_DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "ESP_RST_BROWNOUT";
    case ESP_RST_SDIO: return "ESP_RST_SDIO";
    default: return "UNKNOWN";
  }
}

void printDivider(const char* title) {
  Serial.println();
  Serial.print("----- ");
  Serial.print(title);
  Serial.println(" -----");
}

String htmlEscape(const String& value) {
  String out = value;
  out.replace("&", "&amp;");
  out.replace("<", "&lt;");
  out.replace(">", "&gt;");
  out.replace("\"", "&quot;");
  out.replace("'", "&#39;");
  return out;
}

String jsStringEscape(const String& value) {
  String out = value;
  out.replace("\\", "\\\\");
  out.replace("'", "\\'");
  out.replace("<", "\\x3C");
  out.replace(">", "\\x3E");
  out.replace("\n", " ");
  out.replace("\r", " ");
  return out;
}

String jsonStringEscape(const String& value) {
  String out = value;
  out.replace("\\", "\\\\");
  out.replace("\"", "\\\"");
  out.replace("\n", "\\n");
  out.replace("\r", "\\r");
  return out;
}

String selected(const String& actual, const String& expected) {
  return actual == expected ? " selected" : "";
}

String checked(bool value) {
  return value ? " checked" : "";
}

void markConfigActivity() {
  configSessionActive = true;
  lastConfigActivityMs = millis();
}

String timeoutStatusText() {
  if (setupApActive) {
    return "Setup AP mode: timeout is not enforced.";
  }
  if (webServerStoppedByTimeout) {
    return "Configuration web server stopped by timeout.";
  }
  unsigned long now = millis();
  unsigned long limitS = configSessionActive ? config.configSessionTimeoutS : config.configWindowS;
  unsigned long startMs = configSessionActive ? lastConfigActivityMs : bootCompletedAtMs;
  unsigned long elapsedS = (now - startMs) / 1000UL;
  if (elapsedS >= limitS) {
    return "Timeout due now.";
  }
  return "Timeout in about " + String(limitS - elapsedS) + " seconds.";
}

void setCustomProfileDefaults() {
  for (int i = 0; i < CUSTOM_PROFILE_SLOTS; i++) {
    customProfileNames[i] = "Custom profile " + String(i + 1);
    customSensorToBottomMm[i] = 140;
    customUsableHeightMm[i] = 130;
    customProfileUsed[i] = false;
  }
}

bool isCustomProfile(const String& profile) {
  return profile.startsWith("custom_");
}

int customSlotFromProfile(const String& profile) {
  if (!isCustomProfile(profile)) return -1;
  int slot = profile.substring(7).toInt();
  if (slot < 0 || slot >= CUSTOM_PROFILE_SLOTS) return -1;
  return slot;
}

int firstFreeCustomSlot() {
  for (int i = 0; i < CUSTOM_PROFILE_SLOTS; i++) {
    if (!customProfileUsed[i]) return i;
  }
  return -1;
}

String customProfileId(int slot) {
  return "custom_" + String(slot);
}

String jarProfileLabel(const String& profile) {
  if (profile == "weck_743_rr100") return "WECK tapered jar 750/850 ml - WECK 743 with RR100";
  if (profile == "weck_908_rr100") return "WECK tapered jar 900/1000 ml - WECK 908 with RR100";
  if (profile == "weck_742_rr100") return "WECK tapered jar 500/580 ml - WECK 742 with RR100";
  if (profile == "weck_745_rr100") return "WECK tulip jar 950/1062 ml - WECK 745 with RR100";
  int slot = customSlotFromProfile(profile);
  if (slot >= 0) return customProfileNames[slot];
  return profile;
}

int activeSensorToBottomMm() {
  int slot = customSlotFromProfile(config.jarProfile);
  if (slot >= 0) {
    return customSensorToBottomMm[slot];
  }
  if (config.jarProfile == "weck_742_rr100") return 95;
  if (config.jarProfile == "weck_743_rr100") return 135;
  if (config.jarProfile == "weck_745_rr100") return 135;
  if (config.jarProfile == "weck_908_rr100") return 155;
  return 110;
}

int activeUsableHeightMm() {
  int slot = customSlotFromProfile(config.jarProfile);
  if (slot >= 0) {
    return customUsableHeightMm[slot];
  }
  return activeSensorToBottomMm() - 10;
}

String maskSecret(const String& value) {
  if (value.length() == 0) {
    return "not set";
  }
  return "stored (" + String(value.length()) + " chars)";
}

void loadConfig() {
  printDivider("NVS");
  Serial.println("Loading configuration from NVS...");
  setCustomProfileDefaults();
  prefs.begin("smartlid", true);
  config.jarId = prefs.getString("jar_id", config.jarId);
  config.wifiSsid = prefs.getString("wifi_ssid", config.wifiSsid);
  config.wifiPassword = prefs.getString("wifi_pass", config.wifiPassword);
  config.mqttHost = prefs.getString("mqtt_host", config.mqttHost);
  config.mqttPort = prefs.getUShort("mqtt_port", config.mqttPort);
  config.mqttUser = prefs.getString("mqtt_user", config.mqttUser);
  config.mqttPassword = prefs.getString("mqtt_pass", config.mqttPassword);
  config.wifiConnectTimeoutS = constrain(prefs.getInt("wifi_to_s", config.wifiConnectTimeoutS), 5, 60);
  config.wifiConnectRetries = constrain(prefs.getInt("wifi_retry", config.wifiConnectRetries), 1, 5);
  config.wifiLockBssid = prefs.getBool("wifi_bssid", config.wifiLockBssid);
  config.wifiRssiWarningDbm = constrain(prefs.getInt("wifi_warn", config.wifiRssiWarningDbm), -95, -40);
  config.jarProfile = prefs.getString("jar_profile", config.jarProfile);

  for (int i = 0; i < CUSTOM_PROFILE_SLOTS; i++) {
    String prefix = "c" + String(i);
    customProfileUsed[i] = prefs.getBool((prefix + "u").c_str(), customProfileUsed[i]);
    customProfileNames[i] = prefs.getString((prefix + "n").c_str(), customProfileNames[i]);
    customSensorToBottomMm[i] = constrain(prefs.getInt((prefix + "s").c_str(), customSensorToBottomMm[i]), 10, 500);
    customUsableHeightMm[i] = constrain(prefs.getInt((prefix + "h").c_str(), customUsableHeightMm[i]), 10, 500);
  }

  String legacyCustomName = prefs.getString("custom_name", "");
  if (legacyCustomName.length() > 0 && !customProfileUsed[0]) {
    customProfileUsed[0] = true;
    customProfileNames[0] = legacyCustomName;
    customSensorToBottomMm[0] = constrain(prefs.getInt("sens_bottom", customSensorToBottomMm[0]), 10, 500);
    customUsableHeightMm[0] = constrain(prefs.getInt("usable_h", customUsableHeightMm[0]), 10, 500);
    if (config.jarProfile == "custom") {
      config.jarProfile = "custom_0";
    }
  }

  if (config.jarProfile == "custom") {
    config.jarProfile = "custom_0";
  }
  int activeCustomSlot = customSlotFromProfile(config.jarProfile);
  if (activeCustomSlot >= 0 && !customProfileUsed[activeCustomSlot]) {
    customProfileUsed[activeCustomSlot] = true;
  }

  config.distanceOffsetMm = prefs.getInt("dist_offset", config.distanceOffsetMm);
  config.filterMode = prefs.getString("filter_mode", config.filterMode);
  config.baselineMode = prefs.getString("base_mode", config.baselineMode);
  if (config.baselineMode != "manual" && config.baselineMode != "auto_on_power_on") {
    config.baselineMode = "manual";
  }
  config.batteryLowThresholdV = prefs.getFloat("bat_low_v", config.batteryLowThresholdV);
  config.batteryCriticalThresholdV = prefs.getFloat("bat_crit_v", config.batteryCriticalThresholdV);
  if (config.batteryCriticalThresholdV > config.batteryLowThresholdV) {
    config.batteryCriticalThresholdV = config.batteryLowThresholdV;
  }
  baselineDistanceSet = prefs.getBool("base_set", baselineDistanceSet);
  baselineDistanceMm = prefs.getInt("base_dist", baselineDistanceMm);
  initialHeightFromBottomMm = prefs.getInt("base_h_init", initialHeightFromBottomMm);
  config.sampleCount = constrain(prefs.getInt("sample_count", config.sampleCount), 3, 20);
  config.sleepIntervalMin = prefs.getInt("sleep_min", prefs.getInt("sleep_s", config.sleepIntervalMin * 60) / 60);
  config.sleepIntervalMin = constrain(config.sleepIntervalMin, 3, 45);
  config.displayMode = prefs.getString("disp_mode", config.displayMode);
  if (config.displayMode != "always_on" && config.displayMode != "after_measure") config.displayMode = "always_on";
  config.displayHoldS = constrain(prefs.getInt("disp_hold_s", config.displayHoldS), 0, 120);
  config.configWindowS = constrain(prefs.getInt("config_win_s", config.configWindowS), 30, 600);
  config.configSessionTimeoutS = constrain(prefs.getInt("cfg_sess_s", config.configSessionTimeoutS), 60, 1800);
  prefs.end();

  Serial.print("Loaded jar_id: ");
  Serial.println(config.jarId);
  Serial.print("Loaded wifi_ssid: ");
  Serial.println(config.wifiSsid.length() ? config.wifiSsid : String("<empty>"));
  Serial.print("Loaded wifi password: ");
  Serial.println(maskSecret(config.wifiPassword));
  Serial.print("Loaded MQTT host: ");
  Serial.println(config.mqttHost);
}

void printStoredConfig() {
  printDivider("Stored config");
  Serial.print("jar_id: ");
  Serial.println(config.jarId);
  Serial.print("wifi_ssid: ");
  Serial.println(config.wifiSsid.length() ? config.wifiSsid : String("<empty>"));
  Serial.print("wifi_pass: ");
  Serial.println(maskSecret(config.wifiPassword));
  Serial.print("mqtt_host: ");
  Serial.println(config.mqttHost);
  Serial.print("mqtt_port: ");
  Serial.println(config.mqttPort);
  Serial.print("mqtt_user: ");
  Serial.println(config.mqttUser);
  Serial.print("mqtt_pass: ");
  Serial.println(maskSecret(config.mqttPassword));
  Serial.print("wifi_connect_timeout_s: ");
  Serial.println(config.wifiConnectTimeoutS);
  Serial.print("wifi_connect_retries: ");
  Serial.println(config.wifiConnectRetries);
  Serial.print("wifi_lock_bssid: ");
  Serial.println(config.wifiLockBssid ? "true" : "false");
  Serial.print("wifi_rssi_warning_dbm: ");
  Serial.println(config.wifiRssiWarningDbm);
  Serial.print("jar_profile: ");
  Serial.println(config.jarProfile);
  for (int i = 0; i < CUSTOM_PROFILE_SLOTS; i++) {
    Serial.print("custom_");
    Serial.print(i);
    Serial.print(": ");
    Serial.print(customProfileUsed[i] ? "used, " : "empty, ");
    Serial.print(customProfileNames[i]);
    Serial.print(", sensor_to_bottom=");
    Serial.print(customSensorToBottomMm[i]);
    Serial.print(", usable=");
    Serial.println(customUsableHeightMm[i]);
  }
  Serial.print("distance_offset_mm: ");
  Serial.println(config.distanceOffsetMm);
  Serial.print("filter_mode: ");
  Serial.println(config.filterMode);
  Serial.print("baseline_mode: ");
  Serial.println(config.baselineMode);
  Serial.print("baseline_set: ");
  Serial.println(baselineDistanceSet ? "true" : "false");
  Serial.print("baseline_distance_mm: ");
  Serial.println(baselineDistanceMm);
  Serial.print("initial_height_from_bottom_mm: ");
  Serial.println(initialHeightFromBottomMm);
  Serial.print("battery_low_threshold_v: ");
  Serial.println(config.batteryLowThresholdV, 2);
  Serial.print("battery_critical_threshold_v: ");
  Serial.println(config.batteryCriticalThresholdV, 2);
  Serial.print("sample_count: ");
  Serial.println(config.sampleCount);
  Serial.print("sleep_interval_min: ");
  Serial.println(config.sleepIntervalMin);
  Serial.print("config_window_s: ");
  Serial.println(config.configWindowS);
  Serial.print("config_session_timeout_s: ");
  Serial.println(config.configSessionTimeoutS);
}

void saveConfigToPrefs() {
  prefs.begin("smartlid", false);
  prefs.putString("jar_id", config.jarId);
  prefs.putString("wifi_ssid", config.wifiSsid);
  prefs.putString("wifi_pass", config.wifiPassword);
  prefs.putString("mqtt_host", config.mqttHost);
  prefs.putUShort("mqtt_port", config.mqttPort);
  prefs.putString("mqtt_user", config.mqttUser);
  prefs.putString("mqtt_pass", config.mqttPassword);
  prefs.putInt("wifi_to_s", config.wifiConnectTimeoutS);
  prefs.putInt("wifi_retry", config.wifiConnectRetries);
  prefs.putBool("wifi_bssid", config.wifiLockBssid);
  prefs.putInt("wifi_warn", config.wifiRssiWarningDbm);
  prefs.putString("jar_profile", config.jarProfile);
  for (int i = 0; i < CUSTOM_PROFILE_SLOTS; i++) {
    String prefix = "c" + String(i);
    prefs.putBool((prefix + "u").c_str(), customProfileUsed[i]);
    prefs.putString((prefix + "n").c_str(), customProfileNames[i]);
    prefs.putInt((prefix + "s").c_str(), customSensorToBottomMm[i]);
    prefs.putInt((prefix + "h").c_str(), customUsableHeightMm[i]);
  }
  prefs.putInt("dist_offset", config.distanceOffsetMm);
  prefs.putString("filter_mode", config.filterMode);
  prefs.putString("base_mode", config.baselineMode);
  prefs.putFloat("bat_low_v", config.batteryLowThresholdV);
  prefs.putFloat("bat_crit_v", config.batteryCriticalThresholdV);
  prefs.putBool("base_set", baselineDistanceSet);
  prefs.putInt("base_dist", baselineDistanceMm);
  prefs.putInt("base_h_init", initialHeightFromBottomMm);
  prefs.putInt("sample_count", config.sampleCount);
  prefs.putInt("sleep_min", config.sleepIntervalMin);
  prefs.putString("disp_mode", config.displayMode);
  prefs.putInt("disp_hold_s", config.displayHoldS);
  prefs.putInt("sleep_s", config.sleepIntervalMin * 60);
  prefs.putInt("config_win_s", config.configWindowS);
  prefs.putInt("cfg_sess_s", config.configSessionTimeoutS);
  prefs.end();
}

void saveBaselineToPrefs() {
  prefs.begin("smartlid", false);
  prefs.putBool("base_set", baselineDistanceSet);
  prefs.putInt("base_dist", baselineDistanceMm);
  prefs.putInt("base_h_init", initialHeightFromBottomMm);
  prefs.end();
}

void saveConfigFromRequest() {
  config.jarId = server.arg("jar_id");
  config.wifiSsid = server.arg("wifi_ssid");

  if (server.arg("wifi_pass").length() > 0) {
    config.wifiPassword = server.arg("wifi_pass");
  }

  config.mqttHost = server.arg("mqtt_host");
  config.mqttPort = constrain(server.arg("mqtt_port").toInt(), 1, 65535);
  config.mqttUser = server.arg("mqtt_user");

  if (server.arg("mqtt_pass").length() > 0) {
    config.mqttPassword = server.arg("mqtt_pass");
  }

  config.wifiConnectTimeoutS = constrain(server.arg("wifi_connect_timeout_s").toInt(), 5, 60);
  config.wifiConnectRetries = constrain(server.arg("wifi_connect_retries").toInt(), 1, 5);
  config.wifiLockBssid = server.hasArg("wifi_lock_bssid");
  config.wifiRssiWarningDbm = constrain(server.arg("wifi_rssi_warning_dbm").toInt(), -95, -40);

  String requestedProfile = server.arg("jar_profile");
  String requestedCustomName = server.arg("custom_profile_name");
  int requestedSensorToBottom = constrain(server.arg("custom_sensor_to_bottom_mm").toInt(), 10, 500);
  int requestedUsableHeight = constrain(server.arg("custom_usable_height_mm").toInt(), 10, 500);

  if (requestedProfile == "new_custom") {
    int slot = firstFreeCustomSlot();
    if (slot < 0) {
      slot = 0;
    }
    String name = requestedCustomName;
    if (name.length() == 0) {
      name = "Custom profile " + String(slot + 1);
    }
    customProfileUsed[slot] = true;
    customProfileNames[slot] = name;
    customSensorToBottomMm[slot] = requestedSensorToBottom;
    customUsableHeightMm[slot] = requestedUsableHeight;
    config.jarProfile = customProfileId(slot);
  } else if (isCustomProfile(requestedProfile)) {
    int slot = customSlotFromProfile(requestedProfile);
    if (slot >= 0) {
      String name = requestedCustomName;
      if (name.length() == 0) {
        name = "Custom profile " + String(slot + 1);
      }
      customProfileUsed[slot] = true;
      customProfileNames[slot] = name;
      customSensorToBottomMm[slot] = requestedSensorToBottom;
      customUsableHeightMm[slot] = requestedUsableHeight;
      config.jarProfile = customProfileId(slot);
    } else {
      config.jarProfile = "weck_743_rr100";
    }
  } else {
    config.jarProfile = requestedProfile;
  }

  config.distanceOffsetMm = constrain(server.arg("distance_offset_mm").toInt(), -200, 200);
  config.filterMode = server.arg("filter_mode");
  config.baselineMode = server.arg("baseline_mode");
  if (config.baselineMode != "manual" && config.baselineMode != "auto_on_power_on") {
    config.baselineMode = "manual";
  }
  config.batteryLowThresholdV = constrain(server.arg("battery_low_threshold_v").toFloat(), 3.0f, 4.2f);
  config.batteryCriticalThresholdV = constrain(server.arg("battery_critical_threshold_v").toFloat(), 3.0f, 4.2f);
  if (config.batteryCriticalThresholdV > config.batteryLowThresholdV) {
    config.batteryCriticalThresholdV = config.batteryLowThresholdV;
  }
  config.sampleCount = constrain(server.arg("sample_count").toInt(), 3, 20);
  config.sleepIntervalMin = constrain(server.arg("sleep_interval_min").toInt(), 3, 45);
  if (server.hasArg("display_mode")) {
    config.displayMode = server.arg("display_mode");
    if (config.displayMode != "always_on" && config.displayMode != "after_measure") config.displayMode = "always_on";
  }
  if (server.hasArg("display_hold_s")) config.displayHoldS = constrain(server.arg("display_hold_s").toInt(), 0, 120);
  config.configWindowS = constrain(server.arg("config_window_s").toInt(), 30, 600);
  config.configSessionTimeoutS = constrain(server.arg("config_session_timeout_s").toInt(), 60, 1800);

  saveConfigToPrefs();
}

String pageShell(const String& title, const String& body) {
  String html;
  html += "<!doctype html><html lang='en'><head>";
  html += "<meta charset='utf-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>" + title + "</title>";
  html += "<style>";
  html += ":root{font-family:system-ui,-apple-system,Segoe UI,sans-serif;color:#17202a;background:#f5f7f8;}";
  html += "body{margin:0}.wrap{max-width:760px;margin:0 auto;padding:22px}";
  html += ".brand{background:#113b5f;color:white}.brand-inner{max-width:760px;margin:0 auto;padding:14px 22px;font-size:20px;font-weight:750}";
  html += "header{padding:22px 0 14px}h1{font-size:28px;margin:0 0 6px}p{line-height:1.45;color:#425466}";
  html += ".panel{background:white;border:1px solid #d9e1e7;border-radius:8px;padding:18px;margin:14px 0}";
  html += "label{display:block;font-weight:650;margin:16px 0 6px}.hint{font-size:13px;color:#607080;margin-top:4px}";
  html += ".warning{font-size:13px;color:#7a4a00;background:#fff4d8;border:1px solid #f0d28a;border-radius:6px;padding:10px;margin-top:10px}";
  html += "input,select{width:100%;box-sizing:border-box;font:inherit;padding:10px;border:1px solid #b8c4cc;border-radius:6px;background:white}";
  html += "input[readonly]{background:#eef2f4;color:#5f6b76}";
  html += ".checkrow{display:flex;gap:8px;align-items:center;margin-top:8px}.checkrow input{width:auto}.checkrow label{margin:0;font-weight:500}";
  html += ".row{display:grid;grid-template-columns:1fr 1fr;gap:14px}.actions{display:flex;gap:10px;flex-wrap:wrap;margin-top:18px}";
  html += "button,.btn{display:inline-block;border:0;border-radius:6px;background:#0b6bcb;color:white;padding:11px 14px;font:inherit;text-decoration:none;cursor:pointer}";
  html += ".secondary{background:#6b7885}.danger{background:#a83a32}.ok{color:#17633a;font-weight:700}";
  html += "code{background:#eef2f4;border-radius:4px;padding:2px 4px}.modal-backdrop{position:fixed;inset:0;background:rgba(0,0,0,.35);display:none;align-items:center;justify-content:center;padding:18px;z-index:10}.modal{background:white;max-width:520px;border-radius:10px;padding:20px;border:1px solid #d9e1e7;box-shadow:0 10px 30px rgba(0,0,0,.25)}.modal h2{margin-top:0}@media(max-width:640px){.row{grid-template-columns:1fr}}";
  html += "</style>";
  html += "<script>";
  html += "function toggle(id){const el=document.getElementById(id);el.type=el.type==='password'?'text':'password';}";
  html += "const profiles={weck_742_rr100:{sensor:95,usable:85},weck_743_rr100:{sensor:135,usable:125},weck_745_rr100:{sensor:135,usable:125},weck_908_rr100:{sensor:155,usable:145}";
  for (int i = 0; i < CUSTOM_PROFILE_SLOTS; i++) {
    if (customProfileUsed[i]) {
      html += ",custom_" + String(i) + ":{sensor:" + String(customSensorToBottomMm[i]) + ",usable:" + String(customUsableHeightMm[i]) + ",name:'" + jsStringEscape(customProfileNames[i]) + "'}";
    }
  }
  html += "};";
  html += "function updateCustom(){const p=document.getElementById('jar_profile');const n=document.getElementById('custom_name_wrap');const s=document.getElementById('sensor_to_bottom');const u=document.getElementById('usable_height');const cn=document.getElementById('custom_profile_name');const d=document.getElementById('delete_custom_link');if(!p||!s||!u)return;const existing=p.value.startsWith('custom_');const c=existing||p.value==='new_custom';if(n)n.style.display=c?'block':'none';s.readOnly=!c;u.readOnly=!c;if(d){d.style.display=existing?'inline-block':'none';if(existing)d.href='/confirm_delete_custom?slot='+p.value.substring(7);}if(profiles[p.value]){s.value=profiles[p.value].sensor;u.value=profiles[p.value].usable;if(c&&cn&&profiles[p.value].name)cn.value=profiles[p.value].name;}if(p.value==='new_custom'&&cn&&cn.value.length===0)cn.value='Custom profile';}";
  html += "let puntomasaDirty=false;let pendingActionUrl='';function markDirty(){puntomasaDirty=true;}function openDirtyDialog(url){pendingActionUrl=url;const b=document.getElementById('dirtyBackdrop');if(b)b.style.display='flex';}function closeDirtyDialog(){const b=document.getElementById('dirtyBackdrop');if(b)b.style.display='none';pendingActionUrl='';}function saveAndRunAction(){const f=document.getElementById('configForm');if(!f)return;f.action='/save?action='+encodeURIComponent(pendingActionUrl);f.submit();}function runActionWithoutSaving(){window.location.href=pendingActionUrl;}function setupDirtyGuard(){const f=document.getElementById('configForm');if(!f)return;f.querySelectorAll('input,select,textarea').forEach(function(el){el.addEventListener('input',markDirty);el.addEventListener('change',markDirty);});document.querySelectorAll('a[data-action-link]').forEach(function(a){a.addEventListener('click',function(e){if(puntomasaDirty){e.preventDefault();openDirtyDialog(a.getAttribute('href'));}});});}";
  html += "document.addEventListener('DOMContentLoaded',function(){updateCustom();setupDirtyGuard();});";
  html += "</script>";
  html += "</head><body><div class='brand'><div class='brand-inner'>" + String(APP_TITLE) + "</div></div><main class='wrap'>";
  html += body;
  html += "</main><div id='dirtyBackdrop' class='modal-backdrop'><div class='modal'><h2>Unsaved changes</h2><p>You have unsaved configuration changes. What should Punto Masa do before running this action?</p><div class='actions'><button type='button' onclick='saveAndRunAction()'>Save changes and run action</button><button type='button' class='secondary' onclick='runActionWithoutSaving()'>Run action without saving</button><button type='button' class='danger' onclick='closeDirtyDialog()'>Cancel</button></div></div></div></body></html>";
  return html;
}

void handleRoot() {
  String body;
  body += "<header><h1>" + String(APP_TITLE) + "</h1><p>Configure WiFi, MQTT and sourdough measurement settings.</p></header>";
  body += "<section class='panel'>";
  body += "<p><strong>Firmware:</strong> <code id='fwVersion'>" + String(APP_VERSION) + "</code></p>";
  body += "<p><strong>Mode:</strong> <code>" + String(setupApActive ? "Setup access point" : "Home WiFi") + "</code></p>";
  if (setupApActive) {
    body += "<p><strong>Setup access point:</strong> <code>" + String(AP_SSID) + "</code></p>";
    body += "<p><strong>Device IP:</strong> <code>" + WiFi.softAPIP().toString() + "</code></p>";
  } else {
    body += "<p><strong>Home WiFi SSID:</strong> <code>" + htmlEscape(WiFi.SSID()) + "</code></p>";
    body += "<p><strong>Device IP:</strong> <code>" + WiFi.localIP().toString() + "</code></p>";
  }
  body += "<p><strong>Current jar ID:</strong> <code>" + htmlEscape(config.jarId) + "</code></p>";
  body += "<p><strong>Configuration timeout:</strong> <code>" + htmlEscape(timeoutStatusText()) + "</code></p>";
  body += "<div class='actions'><a class='btn' href='/config'>Open configuration</a><a class='btn secondary' href='/summary'>View summary</a></div>";
  body += "</section>";
  server.send(200, "text/html", pageShell("Punto Masa Setup", body));
}

void handleConfig() {
  markConfigActivity();
  String body;
  body += "<header><h1>Configuration</h1><p>Values are stored in ESP32 NVS flash memory.</p><p><strong>Firmware:</strong> <code>" + String(APP_VERSION) + "</code></p></header>";
  body += "<form id='configForm' class='config-form' method='post' action='/save'>";

  body += "<section class='panel'><h2>Device</h2>";
  body += "<label>Jar ID</label><input name='jar_id' value='" + htmlEscape(config.jarId) + "'>";
  body += "<p class='hint'>Used as MQTT root: <code>puntomasa/&lt;jar_id&gt;/...</code></p>";
  body += "</section>";

  body += "<section class='panel'><h2>WiFi</h2>";
  body += "<label>WiFi SSID</label><input name='wifi_ssid' value='" + htmlEscape(config.wifiSsid) + "'>";
  body += "<label>WiFi password</label><input id='wifi_pass' name='wifi_pass' type='password' value='" + htmlEscape(config.wifiPassword) + "' placeholder='Leave empty to keep current password'>";
  body += "<div class='checkrow'><input type='checkbox' onclick=\"toggle('wifi_pass')\"><label>Show WiFi password</label></div>";
  body += "<label>WiFi connect timeout (seconds)</label><input name='wifi_connect_timeout_s' type='number' min='5' max='60' value='" + String(config.wifiConnectTimeoutS) + "'>";
  body += "<p class='hint'>Maximum time for one WiFi connection attempt. Standard: 15 seconds. Allowed range: 5-60 seconds. Higher values improve weak-signal startup reliability but keep the device awake longer.</p>";
  body += "<label>WiFi connect retries</label><input name='wifi_connect_retries' type='number' min='1' max='5' value='" + String(config.wifiConnectRetries) + "'>";
  body += "<p class='hint'>Number of connection attempts before Punto Masa starts its setup access point. Standard: 3. Allowed range: 1-5.</p>";
  body += "<div class='checkrow'><input name='wifi_lock_bssid' type='checkbox'" + checked(config.wifiLockBssid) + "><label>Lock connection to scanned BSSID</label></div>";
  body += "<p class='hint'>Normally leave this disabled. Enable only for testing if your router uses one stable access point. With repeaters or mesh WiFi, BSSID lock can make connection less reliable.</p>";
  body += "<label>WiFi RSSI warning threshold (dBm)</label><input name='wifi_rssi_warning_dbm' type='number' min='-95' max='-40' value='" + String(config.wifiRssiWarningDbm) + "'>";
  body += "<p class='hint'>If the scanned or connected signal is weaker than this threshold, Punto Masa prints a warning in the serial monitor. Standard: -75 dBm. Allowed range: -95 to -40 dBm.</p>";
  body += "</section>";

  body += "<section class='panel'><h2>MQTT</h2><div class='row'>";
  body += "<div><label>MQTT host</label><input name='mqtt_host' value='" + htmlEscape(config.mqttHost) + "'></div>";
  body += "<div><label>MQTT port</label><input name='mqtt_port' type='number' min='1' max='65535' value='" + String(config.mqttPort) + "'></div>";
  body += "</div>";
  body += "<label>MQTT user</label><input name='mqtt_user' value='" + htmlEscape(config.mqttUser) + "'>";
  body += "<label>MQTT password</label><input id='mqtt_pass' name='mqtt_pass' type='password' value='" + htmlEscape(config.mqttPassword) + "' placeholder='Leave empty to keep current password'>";
  body += "<div class='checkrow'><input type='checkbox' onclick=\"toggle('mqtt_pass')\"><label>Show MQTT password</label></div>";
  body += "</section>";

  body += "<section class='panel'><h2>Jar Profile</h2>";
  body += "<label>Profile</label><select id='jar_profile' name='jar_profile' onchange='updateCustom()'>";
  body += "<option value='weck_743_rr100'" + selected(config.jarProfile, "weck_743_rr100") + ">WECK tapered jar 750/850 ml - WECK 743 with RR100</option>";
  body += "<option value='weck_908_rr100'" + selected(config.jarProfile, "weck_908_rr100") + ">WECK tapered jar 900/1000 ml - WECK 908 with RR100</option>";
  body += "<option value='weck_742_rr100'" + selected(config.jarProfile, "weck_742_rr100") + ">WECK tapered jar 500/580 ml - WECK 742 with RR100</option>";
  body += "<option value='weck_745_rr100'" + selected(config.jarProfile, "weck_745_rr100") + ">WECK tulip jar 950/1062 ml - WECK 745 with RR100</option>";
  for (int i = 0; i < CUSTOM_PROFILE_SLOTS; i++) {
    if (customProfileUsed[i]) {
      String id = customProfileId(i);
      body += "<option value='" + id + "'" + selected(config.jarProfile, id) + ">" + htmlEscape(customProfileNames[i]) + "</option>";
    }
  }
  body += "<option value='new_custom'>New custom profile...</option>";
  body += "</select>";
  body += "<p class='hint'>Predefined WECK profiles use measured sensor-to-bottom heights. Usable height is currently set to sensor-to-bottom height minus 10 mm.</p>";
  int activeCustomSlot = customSlotFromProfile(config.jarProfile);
  String currentCustomName = activeCustomSlot >= 0 ? customProfileNames[activeCustomSlot] : "Custom profile";
  body += "<div id='custom_name_wrap'>";
  body += "<label>Custom profile name</label><input id='custom_profile_name' name='custom_profile_name' value='" + htmlEscape(currentCustomName) + "'>";
  body += "<p class='hint'>Use New custom profile to store another jar. Existing custom profiles can be edited by selecting them here and saving.</p>";
  body += "</div>";
  body += "<div class='row'>";
  body += "<div><label>Sensor-to-bottom height (mm)</label><input id='sensor_to_bottom' name='custom_sensor_to_bottom_mm' type='number' min='10' max='500' value='" + String(activeSensorToBottomMm()) + "'></div>";
  body += "<div><label>Usable height (mm)</label><input id='usable_height' name='custom_usable_height_mm' type='number' min='10' max='500' value='" + String(activeUsableHeightMm()) + "'></div>";
  body += "</div>";
  body += "<p class='hint'>For predefined WECK profiles these values are shown read-only. Select Custom to edit name and heights.</p>";
  String deleteDisplay = activeCustomSlot >= 0 ? "inline-block" : "none";
  String deleteHref = activeCustomSlot >= 0 ? "/confirm_delete_custom?slot=" + String(activeCustomSlot) : "#";
  body += "<div class='actions'><a id='delete_custom_link' class='btn danger' style='display:" + deleteDisplay + "' href='" + deleteHref + "'>Delete selected custom profile</a></div>";
  body += "</section>";

  body += "<section class='panel'><h2>Measurement</h2>";
  body += "<label>Sleep interval (minutes)</label><input name='sleep_interval_min' type='number' min='3' max='45' value='" + String(config.sleepIntervalMin) + "'>";
  body += "<label>Pantalla</label><select name='display_mode'>";
  body += "<option value='always_on'" + selected(config.displayMode, "always_on") + ">Siempre encendida (usar con USB conectado)</option>";
  body += "<option value='after_measure'" + selected(config.displayMode, "after_measure") + ">Solo al medir (ahorro de bateria)</option>";
  body += "</select>";
  body += "<p class='hint'>Siempre encendida: la tapa no entra en deep sleep y la pantalla muestra la ultima medicion todo el tiempo. Gasta mucha bateria, usala con cable. Solo al medir: la pantalla se prende unos segundos tras cada medicion y luego la tapa duerme.</p>";
  body += "<label>Segundos encendida tras medir (modo ahorro)</label><input name='display_hold_s' type='number' min='0' max='120' value='" + String(config.displayHoldS) + "'>";
  body += "<p class='hint'>How often Punto Masa wakes up, measures and publishes data. Standard: 10 minutes. Allowed range: 3-45 minutes. Longer intervals improve battery life but reduce measurement resolution.</p>";
  body += "<label>Distance offset (mm)</label><input name='distance_offset_mm' type='number' min='-200' max='200' value='" + String(config.distanceOffsetMm) + "'>";
  body += "<p class='hint'>Calibration offset added to the filtered distance value. Default: 0 mm. Allowed range: -200 to +200 mm. Edit this number only if your measured distance is consistently too high or too low.</p>";
  body += "<label>Sample count</label><input name='sample_count' type='number' min='3' max='20' value='" + String(config.sampleCount) + "'>";
  body += "<p class='hint'>Number of distance readings per wake cycle. Standard: 7. Allowed range: 3-20. Higher values may improve filtering but increase wake time and battery use.</p>";
  body += "<label>Filter mode</label><select name='filter_mode'>";
  body += "<option value='median_without_first'" + selected(config.filterMode, "median_without_first") + ">median_without_first</option>";
  body += "<option value='median_all'" + selected(config.filterMode, "median_all") + ">median_all</option>";
  body += "<option value='average_without_min_max'" + selected(config.filterMode, "average_without_min_max") + ">average_without_min_max</option>";
  body += "<option value='first_valid'" + selected(config.filterMode, "first_valid") + ">first_valid</option>";
  body += "<option value='max_valid'" + selected(config.filterMode, "max_valid") + ">max_valid</option>";
  body += "</select>";
  body += "<p class='warning'><strong>Recommended filter mode: median_without_first.</strong> The first distance sample is ignored and the median of the remaining samples is used. Standard: median_without_first. Do not change this in normal use. Change it only if required for testing or troubleshooting.</p>";
  body += "<label>Battery low threshold (V)</label><input name='battery_low_threshold_v' type='number' min='3.0' max='4.2' step='0.01' value='" + String(config.batteryLowThresholdV, 2) + "'>";
  body += "<p class='hint'>Used for MQTT <code>device/battery_state</code>. Standard: 3.60 V. If the measured voltage is below this value, state becomes <code>low</code>. USB power can influence this reading; evaluate battery runtime only on battery power.</p>";
  body += "<label>Battery critical threshold (V)</label><input name='battery_critical_threshold_v' type='number' min='3.0' max='4.2' step='0.01' value='" + String(config.batteryCriticalThresholdV, 2) + "'>";
  body += "<p class='hint'>Used for MQTT <code>device/battery_state</code>. Standard: 3.40 V. If the measured voltage is below this value, state becomes <code>critical</code>.</p>";
  body += "<label>Configuration access window (seconds)</label><input name='config_window_s' type='number' min='30' max='600' value='" + String(config.configWindowS) + "'>";
  body += "<p class='hint'>After power-on by the physical switch, Punto Masa should stay awake and reachable for configuration during this initial window instead of immediately entering deep sleep. Standard: 120 seconds. Allowed range: 30-600 seconds.</p>";
  body += "<label>Configuration session timeout (seconds)</label><input name='config_session_timeout_s' type='number' min='60' max='1800' value='" + String(config.configSessionTimeoutS) + "'>";
  body += "<p class='hint'>If the configuration page is opened, the device should extend the session. Each page action can refresh this timeout. If there is no activity for this time, the web server should stop and the device can enter measurement mode or deep sleep. Standard: 300 seconds. Allowed range: 60-1800 seconds. Higher values make configuration easier but reduce battery life if the device is left awake.</p>";
  body += "</section>";

  body += "<section class='panel'><h2>Fermentation Controls</h2>";
  body += "<label>Baseline mode</label><select name='baseline_mode'>";
  body += "<option value='manual'" + selected(config.baselineMode, "manual") + ">manual</option>";
  body += "<option value='auto_on_power_on'" + selected(config.baselineMode, "auto_on_power_on") + ">auto_on_power_on</option>";
  body += "</select>";
  body += "<p class='hint'><strong>manual</strong> keeps the saved fermentation baseline across deep sleep and power cycles. Use the button below when starting a new fermentation run. <strong>auto_on_power_on</strong> is an expert option: after a real power-on/restart, the next measurement automatically becomes the new baseline.</p>";
  body += "<p><strong>Set baseline on next measurement</strong> will mark the next filtered distance measurement as the start of the current fermentation run.</p>";
  body += "<p class='hint'>It does not measure immediately while the configuration page is open. The baseline is applied during the next normal measurement cycle, after samples, filter and distance offset have been applied.</p>";
  body += "<p class='hint'>Current baseline: <code>" + String(baselineDistanceSet ? "set" : "not set") + "</code>, baseline distance: <code>" + String(baselineDistanceMm) + " mm</code>, initial height: <code>" + String(initialHeightFromBottomMm) + " mm</code>.</p>";
  body += "<div class='actions'><a class='btn secondary' href='/set_baseline' data-action-link='1'>Set baseline on next measurement</a></div>";
  body += "</section>";

  body += "<section class='panel'><h2>MQTT Test</h2>";
  body += "<p>Use this manual test after WiFi and MQTT settings have been saved. It publishes a small set of test messages using the configured broker.</p>";
  body += "<div class='actions'><a class='btn' href='/mqtt_test' data-action-link='1'>Send MQTT test message</a></div>";
  body += "</section>";

  body += "<section class='panel'><h2>Maintenance</h2>";
  body += "<p class='hint'>Use these actions to back up, restore or reset the device configuration.</p>";
  body += "<div class='actions'><a class='btn' href='/export_settings' data-action-link='1'>Export settings</a><a class='btn secondary' href='/import_settings' data-action-link='1'>Import settings</a><a class='btn danger' href='/confirm_reset' data-action-link='1'>Reset all settings</a></div>";
  body += "</section>";

  body += "<div class='actions'><button type='submit'>Save configuration</button><a class='btn secondary' href='/'>Cancel</a></div>";
  body += "</form>";
  server.send(200, "text/html", pageShell("Punto Masa Configuration", body));
}

void handleSave() {
  markConfigActivity();
  saveConfigFromRequest();

  String actionAfterSave = server.arg("action");
  if (actionAfterSave.length() > 0 && actionAfterSave.startsWith("/")) {
    server.sendHeader("Location", actionAfterSave, true);
    server.send(302, "text/plain", "");
    return;
  }

  String body;
  body += "<header><h1>Configuration saved</h1><p class='ok'>The values were stored in NVS flash memory.</p></header>";
  body += "<section class='panel'><p>The device remains online so you can verify the saved values. Restart or power-cycle the device when you want to test WiFi fallback or normal startup behavior.</p>";
  body += "<div class='actions'><a class='btn' href='/summary'>View summary</a><a class='btn secondary' href='/config'>Back to configuration</a><a class='btn danger' href='/restart' data-action-link='1'>Restart now</a></div></section>";
  server.send(200, "text/html", pageShell("Configuration saved", body));
}

void handleSetBaseline() {
  markConfigActivity();
  baselineResetRequested = true;
  baselineDistanceSet = false;
  baselineDistanceMm = -1;
  initialHeightFromBottomMm = -1;
  saveBaselineToPrefs();

  String body;
  body += "<header><h1>New baseline requested</h1><p class='ok'>The next measurement will set a new fermentation baseline.</p></header>";
  body += "<section class='panel'>";
  body += "<p>After the next measurement, <code>rise_from_start_mm</code> will be 0 mm and <code>rise_pct</code> will be 0% for the new run.</p>";
  body += "<div class='actions'><a class='btn' href='/config'>Back to configuration</a><a class='btn secondary' href='/summary'>View summary</a></div>";
  body += "</section>";
  server.send(200, "text/html", pageShell("Set new baseline", body));
}

String mqttStateName(int state) {
  switch (state) {
    case MQTT_CONNECTION_TIMEOUT: return "MQTT_CONNECTION_TIMEOUT";
    case MQTT_CONNECTION_LOST: return "MQTT_CONNECTION_LOST";
    case MQTT_CONNECT_FAILED: return "MQTT_CONNECT_FAILED";
    case MQTT_DISCONNECTED: return "MQTT_DISCONNECTED";
    case MQTT_CONNECTED: return "MQTT_CONNECTED";
    case MQTT_CONNECT_BAD_PROTOCOL: return "MQTT_CONNECT_BAD_PROTOCOL";
    case MQTT_CONNECT_BAD_CLIENT_ID: return "MQTT_CONNECT_BAD_CLIENT_ID";
    case MQTT_CONNECT_UNAVAILABLE: return "MQTT_CONNECT_UNAVAILABLE";
    case MQTT_CONNECT_BAD_CREDENTIALS: return "MQTT_CONNECT_BAD_CREDENTIALS";
    case MQTT_CONNECT_UNAUTHORIZED: return "MQTT_CONNECT_UNAUTHORIZED";
    default: return "MQTT_UNKNOWN";
  }
}

bool mqttPublishString(const String& topic, const String& payload, String& report) {
  bool ok = mqttClient.publish(topic.c_str(), payload.c_str(), false);
  mqttClient.loop();
  delay(30);
  report += "<p><code>" + htmlEscape(topic) + "</code> = <code>" + htmlEscape(payload) + "</code> <span class='hint'>(" + String(payload.length()) + " bytes)</span> -> <strong>" + String(ok ? "OK" : "FAILED") + "</strong></p>";
  Serial.print(topic);
  Serial.print(" -> ");
  Serial.print(ok ? "OK" : "FAILED");
  Serial.print(" (");
  Serial.print(payload.length());
  Serial.print(" bytes)");
  Serial.print(" : ");
  Serial.println(payload);
  return ok;
}

void handleMqttTest() {
  markConfigActivity();
  String body;
  body += "<header><h1>MQTT Test</h1><p>Manual MQTT publish test using the saved configuration.</p></header>";
  body += "<section class='panel'>";

  if (WiFi.status() != WL_CONNECTED) {
    body += "<p><strong>WiFi:</strong> not connected. MQTT test cannot run.</p>";
    body += "<div class='actions'><a class='btn secondary' href='/config'>Back to configuration</a></div></section>";
    server.send(200, "text/html", pageShell("MQTT Test", body));
    return;
  }

  String baseTopic = "puntomasa/" + config.jarId + "/test";
  String clientId = "PuntoMasa-Config-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  applyMqttServer();
  mqttClient.setBufferSize(1536);
  mqttClient.setSocketTimeout(5);

  Serial.println();
  Serial.println("----- MQTT manual test -----");
  Serial.print("Broker: ");
  Serial.print(config.mqttHost);
  Serial.print(":");
  Serial.println(config.mqttPort);
  Serial.print("Client ID: ");
  Serial.println(clientId);

  body += "<p><strong>Broker:</strong> <code>" + htmlEscape(config.mqttHost) + ":" + String(config.mqttPort) + "</code></p>";
  body += "<p><strong>Client ID:</strong> <code>" + htmlEscape(clientId) + "</code></p>";

  int testSurfaceRawMm = -1;
  int testSurfaceMm = -1;
  int testHeightFromBottomMm = -1;
  DistanceDebug testDistance;

  body += "<h2>Distance test measurement</h2>";
  initSensors();
  if (tofReady) {
    testDistance = readDistanceSamples();
    testSurfaceRawMm = testDistance.selectedRawMm;
    if (testSurfaceRawMm >= 0) {
      testSurfaceMm = testSurfaceRawMm + config.distanceOffsetMm;
      if (testSurfaceMm < 0) testSurfaceMm = 0;
      testHeightFromBottomMm = activeSensorToBottomMm() - testSurfaceMm;
      if (testHeightFromBottomMm < 0) testHeightFromBottomMm = 0;
    }
    body += "<p><strong>Filter mode:</strong> <code>" + htmlEscape(config.filterMode) + "</code></p>";
    body += "<p><strong>Sample count:</strong> <code>" + String(config.sampleCount) + "</code></p>";
    body += "<p><strong>Samples:</strong> <code>" + htmlEscape(testDistance.samplesCsv) + "</code></p>";
    body += "<p><strong>Filtered raw surface distance:</strong> <code>" + String(testSurfaceRawMm) + " mm</code></p>";
    body += "<p><strong>Configured distance offset:</strong> <code>" + String(config.distanceOffsetMm) + " mm</code></p>";
    body += "<p><strong>Calibrated surface distance:</strong> <code>" + String(testSurfaceMm) + " mm</code></p>";
    body += "<p><strong>Height from bottom:</strong> <code>" + String(testHeightFromBottomMm) + " mm</code></p>";
  } else {
    body += "<p><strong>VL53L0X:</strong> <code>not available</code></p>";
  }

  bool connected = false;
  if (config.mqttUser.length() > 0) {
    connected = mqttClient.connect(clientId.c_str(), config.mqttUser.c_str(), config.mqttPassword.c_str());
  } else {
    connected = mqttClient.connect(clientId.c_str());
  }

  int state = mqttClient.state();
  body += "<p><strong>MQTT connect:</strong> <code>" + String(connected ? "OK" : "FAILED") + "</code></p>";
  body += "<p><strong>MQTT state:</strong> <code>" + String(state) + " " + mqttStateName(state) + "</code></p>";

  bool allOk = connected;
  if (connected) {
    String json = "{";
    json += "\"device\":\"puntomasa\",";
    json += "\"jar\":\"" + config.jarId + "\",";
    json += "\"firmware\":\"" + String(APP_VERSION) + "\",";
    json += "\"mqtt_test\":true,";
    json += "\"wifi_rssi_dbm\":" + String(WiFi.RSSI()) + ",";
    json += "\"filter_mode\":\"" + config.filterMode + "\",";
    json += "\"sample_count\":" + String(config.sampleCount) + ",";
    json += "\"surface_distance_raw_mm\":" + String(testSurfaceRawMm) + ",";
    json += "\"surface_distance_mm\":" + String(testSurfaceMm) + ",";
    json += "\"height_from_bottom_mm\":" + String(testHeightFromBottomMm) + ",";
    json += "\"distance_offset_mm\":" + String(config.distanceOffsetMm) + ",";
    json += "\"distance_samples_mm\":\"" + testDistance.samplesCsv + "\",";
    json += "\"uptime_ms\":" + String(millis());
    json += "}";

    body += "<h2>Published messages</h2>";
    allOk &= mqttPublishString(baseTopic + "/mqtt", "ok", body);
    allOk &= mqttPublishString(baseTopic + "/firmware", APP_VERSION, body);
    allOk &= mqttPublishString(baseTopic + "/distance/filter_mode", config.filterMode, body);
    allOk &= mqttPublishString(baseTopic + "/distance/sample_count", String(config.sampleCount), body);
    allOk &= mqttPublishString(baseTopic + "/distance/samples_mm", testDistance.samplesCsv, body);
    allOk &= mqttPublishString(baseTopic + "/distance/surface_raw_mm", String(testSurfaceRawMm), body);
    allOk &= mqttPublishString(baseTopic + "/distance/surface_calibrated_mm", String(testSurfaceMm), body);
    allOk &= mqttPublishString(baseTopic + "/distance/height_from_bottom_mm", String(testHeightFromBottomMm), body);
    allOk &= mqttPublishString(baseTopic + "/distance/offset_mm", String(config.distanceOffsetMm), body);
    allOk &= mqttPublishString(baseTopic + "/json", json, body);
    mqttClient.loop();
    delay(100);
    mqttClient.disconnect();
  }

  body += "<p><strong>Result:</strong> <code>" + String(allOk ? "ALL OK" : "FAILED") + "</code></p>";
  body += "<div class='actions'><a class='btn' href='/mqtt_test' data-action-link='1'>Run again</a><a class='btn secondary' href='/config'>Back to configuration</a></div>";
  body += "</section>";
  server.send(200, "text/html", pageShell("MQTT Test", body));
}

void handleSummary() {
  markConfigActivity();
  String body;
  body += "<header><h1>Configuration Summary</h1></header><section class='panel'>";
  body += "<p><strong>Firmware:</strong> <code id='fwVersion'>" + String(APP_VERSION) + "</code></p>";
  body += "<p><strong>Jar ID:</strong> <code>" + htmlEscape(config.jarId) + "</code></p>";
  body += "<p><strong>WiFi SSID:</strong> <code>" + htmlEscape(config.wifiSsid) + "</code></p>";
  body += "<p><strong>WiFi password:</strong> <code>" + htmlEscape(maskSecret(config.wifiPassword)) + "</code></p>";
  body += "<p><strong>WiFi connect timeout:</strong> <code>" + String(config.wifiConnectTimeoutS) + " s</code></p>";
  body += "<p><strong>WiFi connect retries:</strong> <code>" + String(config.wifiConnectRetries) + "</code></p>";
  body += "<p><strong>WiFi BSSID lock:</strong> <code>" + String(config.wifiLockBssid ? "enabled" : "disabled") + "</code></p>";
  body += "<p><strong>WiFi RSSI warning threshold:</strong> <code>" + String(config.wifiRssiWarningDbm) + " dBm</code></p>";
  body += "<p><strong>MQTT:</strong> <code>" + htmlEscape(config.mqttHost) + ":" + String(config.mqttPort) + "</code></p>";
  body += "<p><strong>MQTT password:</strong> <code>" + htmlEscape(maskSecret(config.mqttPassword)) + "</code></p>";
  body += "<p><strong>Jar profile:</strong> <code>" + htmlEscape(jarProfileLabel(config.jarProfile)) + "</code></p>";
  body += "<p><strong>Active sensor-to-bottom height:</strong> <code>" + String(activeSensorToBottomMm()) + " mm</code></p>";
  body += "<p><strong>Active usable height:</strong> <code>" + String(activeUsableHeightMm()) + " mm</code></p>";
  body += "<p><strong>Distance offset:</strong> <code>" + String(config.distanceOffsetMm) + " mm</code></p>";
  body += "<p><strong>Filter mode:</strong> <code>" + htmlEscape(config.filterMode) + "</code></p>";
  body += "<p><strong>Baseline mode:</strong> <code>" + htmlEscape(config.baselineMode) + "</code></p>";
  body += "<p><strong>Baseline distance:</strong> <code>" + String(baselineDistanceMm) + " mm</code></p>";
  body += "<p><strong>Initial height from bottom:</strong> <code>" + String(initialHeightFromBottomMm) + " mm</code></p>";
  body += "<p><strong>Battery low threshold:</strong> <code>" + String(config.batteryLowThresholdV, 2) + " V</code></p>";
  body += "<p><strong>Battery critical threshold:</strong> <code>" + String(config.batteryCriticalThresholdV, 2) + " V</code></p>";
  body += "<p><strong>Sample count:</strong> <code>" + String(config.sampleCount) + "</code></p>";
  body += "<p><strong>Sleep interval:</strong> <code>" + String(config.sleepIntervalMin) + " min</code></p>";
  body += "<p><strong>Pantalla:</strong> <code>" + htmlEscape(config.displayMode) + " (" + String(config.displayHoldS) + " s)</code></p>";
  body += "<p><strong>Configuration access window:</strong> <code>" + String(config.configWindowS) + " s</code></p>";
  body += "<p><strong>Configuration session timeout:</strong> <code>" + String(config.configSessionTimeoutS) + " s</code></p>";
  body += "<p><strong>Current timeout status:</strong> <code>" + htmlEscape(timeoutStatusText()) + "</code></p>";
  body += "<div class='actions'><a class='btn' href='/config'>Edit configuration</a><a class='btn secondary' href='/'>Home</a></div>";
  body += "</section>";
  server.send(200, "text/html", pageShell("Configuration Summary", body));
}

void handleConfirmDeleteCustom() {
  int slot = constrain(server.arg("slot").toInt(), 0, CUSTOM_PROFILE_SLOTS - 1);
  String name = customProfileNames[slot];

  String body;
  body += "<header><h1>Delete selected custom profile?</h1></header>";
  body += "<section class='panel'>";
  if (!customProfileUsed[slot]) {
    body += "<p>This custom profile slot is already empty.</p>";
    body += "<div class='actions'><a class='btn' href='/config'>Back to configuration</a></div>";
  } else {
    body += "<p>This will delete the selected custom profile: <code>" + htmlEscape(name) + "</code>.</p>";
    body += "<p class='hint'>Predefined WECK profiles cannot be deleted. If this profile is currently active, Punto Masa will switch back to WECK 743.</p>";
    body += "<div class='actions'><a class='btn danger' href='/delete_custom?slot=" + String(slot) + "&confirm=1'>Delete selected custom profile</a><a class='btn secondary' href='/config'>Cancel</a></div>";
  }
  body += "</section>";
  server.send(200, "text/html", pageShell("Delete custom profile", body));
}

void handleDeleteCustom() {
  int slot = constrain(server.arg("slot").toInt(), 0, CUSTOM_PROFILE_SLOTS - 1);
  if (server.arg("confirm") != "1") {
    server.sendHeader("Location", "/confirm_delete_custom?slot=" + String(slot), true);
    server.send(302, "text/plain", "");
    return;
  }
  String deletedName = customProfileNames[slot];

  customProfileUsed[slot] = false;
  customProfileNames[slot] = "Custom profile " + String(slot + 1);
  customSensorToBottomMm[slot] = 140;
  customUsableHeightMm[slot] = 130;

  if (config.jarProfile == customProfileId(slot)) {
    config.jarProfile = "weck_743_rr100";
  }

  prefs.begin("smartlid", false);
  String prefix = "c" + String(slot);
  prefs.putBool((prefix + "u").c_str(), false);
  prefs.putString((prefix + "n").c_str(), customProfileNames[slot]);
  prefs.putInt((prefix + "s").c_str(), customSensorToBottomMm[slot]);
  prefs.putInt((prefix + "h").c_str(), customUsableHeightMm[slot]);
  prefs.putString("jar_profile", config.jarProfile);
  prefs.end();

  String body;
  body += "<header><h1>Custom profile deleted</h1><p class='ok'>Deleted: <code>" + htmlEscape(deletedName) + "</code></p></header>";
  body += "<section class='panel'><p>The active jar profile is now <code>" + htmlEscape(jarProfileLabel(config.jarProfile)) + "</code>.</p>";
  body += "<div class='actions'><a class='btn' href='/config'>Back to configuration</a><a class='btn secondary' href='/summary'>View summary</a></div></section>";
  server.send(200, "text/html", pageShell("Custom profile deleted", body));
}

String buildSettingsExportJson(bool includePasswords) {
  DynamicJsonDocument doc(8192);
  doc["device"] = "puntomasa";
  doc["schema_version"] = 1;
  doc["firmware"] = APP_VERSION;

  doc["jar_id"] = config.jarId;

  JsonObject wifi = doc.createNestedObject("wifi");
  wifi["ssid"] = config.wifiSsid;
  if (includePasswords) {
    wifi["password"] = config.wifiPassword;
  }
  wifi["connect_timeout_s"] = config.wifiConnectTimeoutS;
  wifi["connect_retries"] = config.wifiConnectRetries;
  wifi["lock_bssid"] = config.wifiLockBssid;
  wifi["rssi_warning_dbm"] = config.wifiRssiWarningDbm;

  JsonObject mqtt = doc.createNestedObject("mqtt");
  mqtt["host"] = config.mqttHost;
  mqtt["port"] = config.mqttPort;
  mqtt["user"] = config.mqttUser;
  if (includePasswords) {
    mqtt["password"] = config.mqttPassword;
  }

  JsonObject jar = doc.createNestedObject("jar");
  jar["profile"] = config.jarProfile;
  JsonArray custom = jar.createNestedArray("custom_profiles");
  for (int i = 0; i < CUSTOM_PROFILE_SLOTS; i++) {
    JsonObject item = custom.createNestedObject();
    item["slot"] = i;
    item["used"] = customProfileUsed[i];
    item["name"] = customProfileNames[i];
    item["sensor_to_bottom_mm"] = customSensorToBottomMm[i];
    item["usable_height_mm"] = customUsableHeightMm[i];
  }

  JsonObject measurement = doc.createNestedObject("measurement");
  measurement["distance_offset_mm"] = config.distanceOffsetMm;
  measurement["filter_mode"] = config.filterMode;
  measurement["baseline_mode"] = config.baselineMode;
  measurement["battery_low_threshold_v"] = config.batteryLowThresholdV;
  measurement["battery_critical_threshold_v"] = config.batteryCriticalThresholdV;
  measurement["sample_count"] = config.sampleCount;
  measurement["sleep_interval_min"] = config.sleepIntervalMin;
  measurement["config_window_s"] = config.configWindowS;
  measurement["config_session_timeout_s"] = config.configSessionTimeoutS;

  JsonObject baseline = doc.createNestedObject("baseline");
  baseline["set"] = baselineDistanceSet;
  baseline["surface_distance_mm"] = baselineDistanceMm;
  baseline["initial_height_from_bottom_mm"] = initialHeightFromBottomMm;

  String output;
  serializeJsonPretty(doc, output);
  return output;
}

void handleExportSettings() {
  markConfigActivity();
  bool includePasswords = server.hasArg("include_passwords");
  String json = buildSettingsExportJson(includePasswords);

  String body;
  body += "<header><h1>Export settings</h1><p>Copy this JSON to back up or clone Punto Masa settings.</p></header>";
  body += "<section class='panel'>";
  body += "<form method='get' action='/export_settings'>";
  body += "<div class='checkrow'><input name='include_passwords' type='checkbox'" + checked(includePasswords) + " onchange='this.form.submit()'><label>Include WiFi and MQTT passwords in export</label></div>";
  body += "<p class='warning'><strong>Password warning:</strong> If enabled, passwords are exported as plain text. Only store or share this JSON securely.</p>";
  body += "</form>";
  body += "<label>Settings JSON</label><textarea readonly style='width:100%;box-sizing:border-box;min-height:360px;font:13px ui-monospace,SFMono-Regular,Consolas,monospace;border:1px solid #b8c4cc;border-radius:6px;padding:10px;background:#f8fafb'>" + htmlEscape(json) + "</textarea>";
  body += "<div class='actions'><a class='btn secondary' href='/config'>Back to configuration</a><a class='btn' href='/import_settings' data-action-link='1'>Import settings</a></div>";
  body += "</section>";
  server.send(200, "text/html", pageShell("Export settings", body));
}

bool applySettingsImportJson(const String& input, String& message) {
  DynamicJsonDocument doc(8192);
  DeserializationError err = deserializeJson(doc, input);
  if (err) {
    message = "JSON parse failed: " + String(err.c_str());
    return false;
  }

  if (doc["jar_id"].is<const char*>()) config.jarId = String((const char*)doc["jar_id"]);

  JsonObject wifi = doc["wifi"];
  if (!wifi.isNull()) {
    if (wifi["ssid"].is<const char*>()) config.wifiSsid = String((const char*)wifi["ssid"]);
    if (wifi.containsKey("password") && wifi["password"].is<const char*>()) config.wifiPassword = String((const char*)wifi["password"]);
    if (wifi["connect_timeout_s"].is<int>()) config.wifiConnectTimeoutS = constrain((int)wifi["connect_timeout_s"], 5, 60);
    if (wifi["connect_retries"].is<int>()) config.wifiConnectRetries = constrain((int)wifi["connect_retries"], 1, 5);
    if (wifi["lock_bssid"].is<bool>()) config.wifiLockBssid = wifi["lock_bssid"].as<bool>();
    if (wifi["rssi_warning_dbm"].is<int>()) config.wifiRssiWarningDbm = constrain((int)wifi["rssi_warning_dbm"], -95, -40);
  }

  JsonObject mqtt = doc["mqtt"];
  if (!mqtt.isNull()) {
    if (mqtt["host"].is<const char*>()) config.mqttHost = String((const char*)mqtt["host"]);
    if (mqtt["port"].is<int>()) config.mqttPort = constrain((int)mqtt["port"], 1, 65535);
    if (mqtt["user"].is<const char*>()) config.mqttUser = String((const char*)mqtt["user"]);
    if (mqtt.containsKey("password") && mqtt["password"].is<const char*>()) config.mqttPassword = String((const char*)mqtt["password"]);
  }

  JsonObject jar = doc["jar"];
  if (!jar.isNull()) {
    if (jar["profile"].is<const char*>()) config.jarProfile = String((const char*)jar["profile"]);
    JsonArray custom = jar["custom_profiles"];
    if (!custom.isNull()) {
      setCustomProfileDefaults();
      for (JsonObject item : custom) {
        int slot = item["slot"] | -1;
        if (slot >= 0 && slot < CUSTOM_PROFILE_SLOTS) {
          customProfileUsed[slot] = item["used"] | false;
          if (item["name"].is<const char*>()) customProfileNames[slot] = String((const char*)item["name"]);
          customSensorToBottomMm[slot] = constrain((int)(item["sensor_to_bottom_mm"] | customSensorToBottomMm[slot]), 10, 500);
          customUsableHeightMm[slot] = constrain((int)(item["usable_height_mm"] | customUsableHeightMm[slot]), 10, 500);
        }
      }
    }
  }

  JsonObject measurement = doc["measurement"];
  if (!measurement.isNull()) {
    if (measurement["distance_offset_mm"].is<int>()) config.distanceOffsetMm = constrain((int)measurement["distance_offset_mm"], -200, 200);
    if (measurement["filter_mode"].is<const char*>()) config.filterMode = String((const char*)measurement["filter_mode"]);
    if (measurement["baseline_mode"].is<const char*>()) {
      config.baselineMode = String((const char*)measurement["baseline_mode"]);
      if (config.baselineMode != "manual" && config.baselineMode != "auto_on_power_on") config.baselineMode = "manual";
    }
    if (measurement["battery_low_threshold_v"].is<float>() || measurement["battery_low_threshold_v"].is<int>()) {
      config.batteryLowThresholdV = constrain(measurement["battery_low_threshold_v"].as<float>(), 3.0f, 4.2f);
    }
    if (measurement["battery_critical_threshold_v"].is<float>() || measurement["battery_critical_threshold_v"].is<int>()) {
      config.batteryCriticalThresholdV = constrain(measurement["battery_critical_threshold_v"].as<float>(), 3.0f, 4.2f);
    }
    if (config.batteryCriticalThresholdV > config.batteryLowThresholdV) config.batteryCriticalThresholdV = config.batteryLowThresholdV;
    if (measurement["sample_count"].is<int>()) config.sampleCount = constrain((int)measurement["sample_count"], 3, 20);
    if (measurement["sleep_interval_min"].is<int>()) config.sleepIntervalMin = constrain((int)measurement["sleep_interval_min"], 3, 45);
    if (measurement["config_window_s"].is<int>()) config.configWindowS = constrain((int)measurement["config_window_s"], 30, 600);
    if (measurement["config_session_timeout_s"].is<int>()) config.configSessionTimeoutS = constrain((int)measurement["config_session_timeout_s"], 60, 1800);
  }

  JsonObject baseline = doc["baseline"];
  if (!baseline.isNull()) {
    if (baseline["set"].is<bool>()) baselineDistanceSet = baseline["set"].as<bool>();
    if (baseline["surface_distance_mm"].is<int>()) baselineDistanceMm = (int)baseline["surface_distance_mm"];
    if (baseline["initial_height_from_bottom_mm"].is<int>()) initialHeightFromBottomMm = (int)baseline["initial_height_from_bottom_mm"];
    if (!baselineDistanceSet) {
      baselineDistanceMm = -1;
      initialHeightFromBottomMm = -1;
    }
  }

  saveConfigToPrefs();
  message = "Settings imported and stored.";
  return true;
}

void handleImportSettingsForm() {
  markConfigActivity();
  String body;
  body += "<header><h1>Import settings</h1><p>Paste a Punto Masa settings JSON export.</p></header>";
  body += "<section class='panel'>";
  body += "<form method='post' action='/import_settings'>";
  body += "<label>Settings JSON</label><textarea name='settings_json' style='width:100%;box-sizing:border-box;min-height:360px;font:13px ui-monospace,SFMono-Regular,Consolas,monospace;border:1px solid #b8c4cc;border-radius:6px;padding:10px'></textarea>";
  body += "<p class='hint'>Missing password fields keep the currently stored passwords unchanged. Empty password fields clear the stored passwords.</p>";
  body += "<div class='actions'><button type='submit'>Import settings</button><a class='btn secondary' href='/config'>Cancel</a></div>";
  body += "</form>";
  body += "</section>";
  server.send(200, "text/html", pageShell("Import settings", body));
}

void handleImportSettingsPost() {
  markConfigActivity();
  String message;
  bool ok = applySettingsImportJson(server.arg("settings_json"), message);

  String body;
  body += "<header><h1>Import settings</h1><p class='" + String(ok ? "ok" : "warning") + "'>" + htmlEscape(message) + "</p></header>";
  body += "<section class='panel'>";
  if (ok) {
    body += "<p>The imported values are now stored. Restart to test WiFi and MQTT startup with the imported settings.</p>";
    body += "<div class='actions'><a class='btn' href='/summary'>View summary</a><a class='btn secondary' href='/config'>Back to configuration</a><a class='btn danger' href='/restart' data-action-link='1'>Restart now</a></div>";
  } else {
    body += "<p>The configuration was not changed.</p>";
    body += "<div class='actions'><a class='btn secondary' href='/import_settings' data-action-link='1'>Back to import</a></div>";
  }
  body += "</section>";
  server.send(200, "text/html", pageShell("Import settings", body));
}

void handleConfirmReset() {
  String body;
  body += "<header><h1>Reset all settings?</h1></header>";
  body += "<section class='panel'>";
  body += "<p>This will reset all settings to factory defaults, clear WiFi and MQTT settings, delete custom jar profiles and restart Punto Masa.</p>";
  body += "<p class='warning'><strong>This cannot be undone unless you exported your settings first.</strong></p>";
  body += "<div class='actions'><a class='btn danger' href='/reset_all?confirm=1'>Reset all settings now</a><a class='btn secondary' href='/config'>Cancel</a><a class='btn' href='/export_settings' data-action-link='1'>Export settings first</a></div>";
  body += "</section>";
  server.send(200, "text/html", pageShell("Reset all settings", body));
}

void handleResetAll() {
  if (server.arg("confirm") != "1") {
    server.sendHeader("Location", "/confirm_reset", true);
    server.send(302, "text/plain", "");
    return;
  }

  prefs.begin("smartlid", false);
  prefs.clear();
  prefs.end();

  config = PuntoMasaConfig();
  config.wifiSsid = "";
  config.wifiPassword = "";
  config.mqttHost = "";
  config.mqttUser = "";
  config.mqttPassword = "";
  setCustomProfileDefaults();
  baselineDistanceSet = false;
  baselineDistanceMm = -1;
  initialHeightFromBottomMm = -1;

  String body;
  body += "<header><h1>Settings reset</h1><p class='ok'>All settings were reset to factory defaults.</p></header>";
  body += "<section class='panel'><p>Punto Masa will restart and open the setup access point <code>" + String(AP_SSID) + "</code>.</p></section>";
  server.send(200, "text/html", pageShell("Settings reset", body));

  restartPending = true;
  restartAtMs = millis() + 3000;
}

void handleRestart() {
  String body;
  body += "<script>setTimeout(function(){window.location.href='/';},10000);</script>";
  body += "<header><h1>Restarting</h1><p>The device will restart in a few seconds.</p></header>";
  body += "<section class='panel'><p>This page will try to reopen Punto Masa automatically after about 10 seconds.</p>";
  body += "<p>If home WiFi is configured correctly, Punto Masa should return using its home network IP. If the home WiFi connection fails, connect to the setup access point <code>" + String(AP_SSID) + "</code> and open <code>http://192.168.4.1</code>.</p>";
  body += "<div class='actions'><a class='btn' href='/'>Try now</a><a class='btn secondary' href='http://192.168.4.1/'>Open setup AP page</a></div></section>";
  server.send(200, "text/html", pageShell("Restarting", body));

  restartPending = true;
  restartAtMs = millis() + 3000;
}

void handleNotFound() {
  server.sendHeader("Location", "/", true);
  server.send(302, "text/plain", "");
}

void startSetupPortal() {
  setupApActive = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  IPAddress apIp = WiFi.softAPIP();
  dnsServer.start(DNS_PORT, "*", apIp);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/config", HTTP_GET, handleConfig);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/set_baseline", HTTP_GET, handleSetBaseline);
  server.on("/summary", HTTP_GET, handleSummary);
  server.on("/mqtt_test", HTTP_GET, handleMqttTest);
  server.on("/export_settings", HTTP_GET, handleExportSettings);
  server.on("/import_settings", HTTP_GET, handleImportSettingsForm);
  server.on("/import_settings", HTTP_POST, handleImportSettingsPost);
  server.on("/confirm_reset", HTTP_GET, handleConfirmReset);
  server.on("/reset_all", HTTP_GET, handleResetAll);
  server.on("/confirm_delete_custom", HTTP_GET, handleConfirmDeleteCustom);
  server.on("/delete_custom", HTTP_GET, handleDeleteCustom);
  server.on("/restart", HTTP_GET, handleRestart);
  server.onNotFound(handleNotFound);
  server.begin();

  Serial.println();
  Serial.println("Punto Masa setup portal started.");
  Serial.print("AP SSID: ");
  Serial.println(AP_SSID);
  Serial.print("AP password: ");
  Serial.println(AP_PASSWORD);
  Serial.print("Open: http://");
  Serial.println(apIp);
}

void startWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/config", HTTP_GET, handleConfig);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/set_baseline", HTTP_GET, handleSetBaseline);
  server.on("/summary", HTTP_GET, handleSummary);
  server.on("/mqtt_test", HTTP_GET, handleMqttTest);
  server.on("/export_settings", HTTP_GET, handleExportSettings);
  server.on("/import_settings", HTTP_GET, handleImportSettingsForm);
  server.on("/import_settings", HTTP_POST, handleImportSettingsPost);
  server.on("/confirm_reset", HTTP_GET, handleConfirmReset);
  server.on("/reset_all", HTTP_GET, handleResetAll);
  server.on("/confirm_delete_custom", HTTP_GET, handleConfirmDeleteCustom);
  server.on("/delete_custom", HTTP_GET, handleDeleteCustom);
  server.on("/restart", HTTP_GET, handleRestart);
  server.onNotFound(handleNotFound);
  server.begin();
}

bool connectHomeWifi() {
  if (config.wifiSsid.length() == 0) {
    Serial.println("No WiFi SSID configured. Starting setup AP.");
    return false;
  }

  setupApActive = false;

  Serial.println();
  Serial.println("Connecting to home WiFi...");
  Serial.print("SSID: ");
  Serial.println(config.wifiSsid);
  Serial.print("Configured timeout per attempt: ");
  Serial.print(config.wifiConnectTimeoutS);
  Serial.println(" s");
  Serial.print("Configured retries: ");
  Serial.println(config.wifiConnectRetries);
  Serial.print("BSSID lock: ");
  Serial.println(config.wifiLockBssid ? "enabled" : "disabled");
  Serial.print("RSSI warning threshold: ");
  Serial.print(config.wifiRssiWarningDbm);
  Serial.println(" dBm");

  printDivider("WiFi radio reset");
  WiFi.persistent(false);
  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_OFF);
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);

  printDivider("WiFi scan");
  int networks = WiFi.scanNetworks();
  Serial.print("Networks found: ");
  Serial.println(networks);
  bool targetFound = false;
  int32_t targetChannel = 0;
  int32_t targetRssi = -999;
  uint8_t targetBssid[6] = {0, 0, 0, 0, 0, 0};
  for (int i = 0; i < networks; i++) {
    String ssid = WiFi.SSID(i);
    int32_t rssi = WiFi.RSSI(i);
    int32_t channel = WiFi.channel(i);
    wifi_auth_mode_t encryption = WiFi.encryptionType(i);
    uint8_t* bssid = WiFi.BSSID(i);

    Serial.print(i);
    Serial.print(": ");
    Serial.print(ssid);
    Serial.print(" RSSI=");
    Serial.print(rssi);
    Serial.print(" dBm");
    Serial.print(" channel=");
    Serial.print(channel);
    Serial.print(" encryption=");
    Serial.print(encryptionName(encryption));
    Serial.print(" BSSID=");
    if (bssid != nullptr) {
      for (int j = 0; j < 6; j++) {
        if (j > 0) Serial.print(":");
        if (bssid[j] < 16) Serial.print("0");
        Serial.print(bssid[j], HEX);
      }
    }
    if (ssid == config.wifiSsid) {
      Serial.print("  <-- configured SSID");
      targetFound = true;
      if (rssi > targetRssi && bssid != nullptr) {
        targetRssi = rssi;
        targetChannel = channel;
        memcpy(targetBssid, bssid, 6);
      }
    }
    Serial.println();
  }
  Serial.print("Configured SSID found: ");
  Serial.println(targetFound ? "YES" : "NO");
  if (targetFound && targetRssi > -999) {
    Serial.print("Strongest configured SSID RSSI: ");
    Serial.print(targetRssi);
    Serial.println(" dBm");
    if (targetRssi < config.wifiRssiWarningDbm) {
      Serial.print("WARNING: Scanned WiFi RSSI is weaker than configured threshold (");
      Serial.print(config.wifiRssiWarningDbm);
      Serial.println(" dBm). Connection may be unreliable.");
    }
  } else if (targetFound) {
    Serial.println("Configured SSID was found, but RSSI/BSSID details were not available.");
  }
  WiFi.scanDelete();

  bool connected = false;
  unsigned long totalStart = millis();
  for (int attempt = 1; attempt <= config.wifiConnectRetries && !connected; attempt++) {
    printDivider("WiFi connect attempt");
    Serial.print("Attempt ");
    Serial.print(attempt);
    Serial.print(" of ");
    Serial.println(config.wifiConnectRetries);

    WiFi.disconnect(false, false);
    delay(250);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);

    Serial.print("WiFi status before begin: ");
    Serial.print(WiFi.status());
    Serial.print(" ");
    Serial.println(wifiStatusName(WiFi.status()));

    Serial.print("Password length: ");
    Serial.println(config.wifiPassword.length());
    Serial.print("Connect method: ");
    if (config.wifiLockBssid && targetFound && targetChannel > 0) {
      Serial.println("SSID + password + channel + BSSID");
      WiFi.begin(config.wifiSsid.c_str(), config.wifiPassword.c_str(), targetChannel, targetBssid);
    } else {
      Serial.println("SSID + password");
      WiFi.begin(config.wifiSsid.c_str(), config.wifiPassword.c_str());
    }

    unsigned long attemptStart = millis();
    wl_status_t lastStatus = WL_IDLE_STATUS;
    unsigned long attemptTimeoutMs = (unsigned long)config.wifiConnectTimeoutS * 1000UL;
    while (WiFi.status() != WL_CONNECTED && millis() - attemptStart < attemptTimeoutMs) {
      wl_status_t currentStatus = WiFi.status();
      if (currentStatus != lastStatus) {
        Serial.println();
        Serial.print("WiFi status changed: ");
        Serial.print(currentStatus);
        Serial.print(" ");
        Serial.println(wifiStatusName(currentStatus));
        lastStatus = currentStatus;
      }
      Serial.print(".");
      delay(500);
    }
    Serial.println();

    connected = WiFi.status() == WL_CONNECTED;
    if (!connected) {
      Serial.print("Attempt failed. Status: ");
      Serial.print(WiFi.status());
      Serial.print(" ");
      Serial.println(wifiStatusName(WiFi.status()));
      Serial.print("Attempt elapsed ms: ");
      Serial.println(millis() - attemptStart);
    }
  }

  if (!connected) {
    Serial.print("Home WiFi failed. Status: ");
    Serial.print(WiFi.status());
    Serial.print(" ");
    Serial.println(wifiStatusName(WiFi.status()));
    Serial.print("Total elapsed ms: ");
    Serial.println(millis() - totalStart);
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_OFF);
    delay(300);
    return false;
  }

  Serial.println("Home WiFi connected.");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());
  Serial.print("Gateway: ");
  Serial.println(WiFi.gatewayIP());
  Serial.print("Subnet: ");
  Serial.println(WiFi.subnetMask());
  Serial.print("DNS: ");
  Serial.println(WiFi.dnsIP());
  Serial.print("RSSI: ");
  int32_t connectedRssi = WiFi.RSSI();
  Serial.println(connectedRssi);
  if (connectedRssi < config.wifiRssiWarningDbm) {
    Serial.print("WARNING: Connected WiFi RSSI is weaker than configured threshold (");
    Serial.print(config.wifiRssiWarningDbm);
    Serial.println(" dBm). Consider moving Punto Masa, router, or using a closer access point.");
  }
  Serial.print("Total elapsed ms: ");
  Serial.println(millis() - totalStart);
  startMdns();
  return true;
}

// El LED de esta placa es RGB direccionable: se maneja con rgbLedWrite, no con digitalWrite.
void ledWrite(bool on) {
  ledState = on;
  rgbLedWrite(LED_PIN, 0, on ? 25 : 0, 0);
}


// ================= Pantalla =================
constexpr uint16_t C_BG = 0x0000;
constexpr uint16_t C_TXT = 0xFFFF;
constexpr uint16_t C_DIM = 0x8410;
constexpr uint16_t C_ACC = 0xFD20;   // ambar
constexpr uint16_t C_OK = 0x07E0;
constexpr uint16_t C_BAD = 0xF800;
constexpr uint16_t C_MASA = 0xEF5B;  // crema

void displayInit() {
  if (displayReady) return;
  gpio_hold_dis((gpio_num_t)LCD_BL_PIN);
  pinMode(LCD_BL_PIN, OUTPUT);
  digitalWrite(LCD_BL_PIN, LOW);
  if (!gfx->begin()) {
    Serial.println("Pantalla: FAILED");
    return;
  }
  gfx->fillScreen(C_BG);
  digitalWrite(LCD_BL_PIN, HIGH);
  displayReady = true;
  Serial.println("Pantalla: OK");
}

void displayOff() {
  digitalWrite(LCD_BL_PIN, LOW);
  if (displayReady) gfx->displayOff();   // pone el ST7789 en modo sleep
  gpio_hold_en((gpio_num_t)LCD_BL_PIN);  // mantiene la luz apagada durante el deep sleep
}

void drawDegreeC(int x, int y, int size) {
  gfx->drawCircle(x + size * 2, y + size * 2, size + 1, C_TXT);
  gfx->setCursor(x + size * 5, y);
  gfx->print("C");
}

void displayStatus(const String& title, const String& line1, const String& line2 = "", const String& line3 = "") {
  if (!displayReady) return;
  gfx->fillScreen(C_BG);
  gfx->setTextColor(C_ACC);
  gfx->setTextSize(3);
  gfx->setCursor(12, 8);
  gfx->print(title);
  gfx->setTextColor(C_TXT);
  gfx->setTextSize(2);
  gfx->setCursor(12, 44);  gfx->print(line1);
  gfx->setCursor(12, 68);  gfx->print(line2);
  gfx->setTextColor(C_DIM);
  gfx->setCursor(12, 140); gfx->print(line3);
}

void displayFooter(const String& text, uint16_t color) {
  if (!displayReady) return;
  gfx->fillRect(70, 163, 250, 9, C_BG);
  gfx->setTextSize(1);
  gfx->setTextColor(color);
  gfx->setCursor(72, 164);
  gfx->print(text);
}

int readChargeState() {
  pinMode(CHG_CHRG_PIN, INPUT_PULLUP);
  pinMode(CHG_STDBY_PIN, INPUT_PULLUP);
  delay(2);
  if (digitalRead(CHG_CHRG_PIN) == LOW) return CHARGE_CHARGING;
  if (digitalRead(CHG_STDBY_PIN) == LOW) return CHARGE_FULL;
  return CHARGE_NONE;
}

const char* chargeStateName(int cs) {
  if (cs == CHARGE_CHARGING) return "charging";
  if (cs == CHARGE_FULL) return "full";
  return "none";
}

void displayBatteryLine(float v, int cs) {
  if (!displayReady) return;
  gfx->fillRect(70, 154, 98, 9, C_BG);
  gfx->setTextSize(1);
  gfx->setCursor(72, 155);
  bool batOk = !isnan(v) && v >= 2.5f;
  if (cs == CHARGE_CHARGING) {
    gfx->setTextColor(C_ACC);
    gfx->print("Cargando ");
  } else if (cs == CHARGE_FULL) {
    gfx->setTextColor(C_OK);
    gfx->print("Llena ");
  } else {
    gfx->setTextColor(batOk ? (v < config.batteryLowThresholdV ? C_BAD : C_TXT) : C_DIM);
    gfx->print("Bat ");
  }
  if (batOk) { gfx->print(v, 2); gfx->print(" V"); } else gfx->print("USB");
  lastChargeShown = cs;
}

void displayMeasurements(const Measurements& m) {
  if (!displayReady) return;
  gfx->fillScreen(C_BG);

  // La franja y=104..134 del panel esta danada: nada se dibuja ahi.
  // Frasco con el nivel de la masa
  const int fx = 10, fy = 4, fw = 46, fh = 98;
  gfx->drawRoundRect(fx, fy, fw, fh, 6, C_DIM);
  int usable = activeUsableHeightMm();
  if (usable < 10) usable = 10;
  if (m.heightFromBottomMm >= 0) {
    int h = constrain((m.heightFromBottomMm * (fh - 4)) / usable, 0, fh - 4);
    gfx->fillRoundRect(fx + 2, fy + fh - 2 - h, fw - 4, h, 4, C_MASA);
  }
  if (m.initialHeightFromBottomMm > 0) {
    int b = constrain((m.initialHeightFromBottomMm * (fh - 4)) / usable, 0, fh - 4);
    int yb = fy + fh - 2 - b;
    for (int x = fx - 4; x < fx + fw + 4; x += 6) gfx->drawFastHLine(x, yb, 3, C_ACC);
  }

  // Crecimiento
  gfx->setTextColor(C_DIM);
  gfx->setTextSize(2);
  gfx->setCursor(72, 4);
  gfx->print("Crecimiento");
  gfx->setTextColor(C_ACC);
  gfx->setTextSize(5);
  gfx->setCursor(72, 24);
  if (m.baselineSet && m.heightFromBottomMm >= 0) {
    if (m.risePct >= 0) gfx->print("+");
    gfx->print((int)lroundf(m.risePct));
    gfx->print("%");
  } else {
    gfx->print("--");
  }
  gfx->setTextColor(C_TXT);
  gfx->setTextSize(2);
  gfx->setCursor(72, 74);
  if (m.heightFromBottomMm >= 0) {
    gfx->print(m.heightFromBottomMm);
    gfx->print(" mm");
    if (m.baselineSet) {
      gfx->setTextColor(C_DIM);
      gfx->print("  (");
      if (m.riseFromStartMm >= 0) gfx->print("+");
      gfx->print(m.riseFromStartMm);
      gfx->print(")");
    }
  } else {
    gfx->print("sin lectura");
  }

  // Temperatura y humedad
  gfx->setTextColor(C_TXT);
  gfx->setTextSize(2);
  gfx->setCursor(72, 137);
  if (!isnan(m.temperature)) {
    gfx->print(m.temperature, 1);
    drawDegreeC(gfx->getCursorX() + 2, 137, 2);
  } else {
    gfx->print("--");
  }
  gfx->setCursor(210, 137);
  if (!isnan(m.humidity)) {
    gfx->print((int)lroundf(m.humidity));
    gfx->print(" %HR");
  } else {
    gfx->print("--");
  }

  // Bateria y WiFi
  displayBatteryLine(m.batteryVoltage, m.chargeState);
  gfx->setTextSize(1);
  gfx->setTextColor(m.wifiRssi < config.wifiRssiWarningDbm ? C_BAD : C_TXT);
  gfx->setCursor(170, 155);
  gfx->print("WiFi ");
  gfx->print(m.wifiRssi);
  gfx->print(" dBm");
  displayFooter("Enviando...", C_DIM);
}

void blinkLed(int count, int onMs = 80, int offMs = 120) {
  for (int i = 0; i < count; i++) {
    ledWrite(true);
    delay(onMs);
    ledWrite(false);
    delay(offMs);
  }
}

void sortInts(int* values, int count) {
  for (int i = 0; i < count - 1; i++) {
    for (int j = i + 1; j < count; j++) {
      if (values[j] < values[i]) {
        int tmp = values[i];
        values[i] = values[j];
        values[j] = tmp;
      }
    }
  }
}

int medianOf(int* values, int count) {
  if (count <= 0) return -1;
  sortInts(values, count);
  return values[count / 2];
}

float readBatteryVoltage() {
  const int samples = 20;
  long sumMv = 0;
  for (int i = 0; i < samples; i++) {
    sumMv += analogReadMilliVolts(BATTERY_ADC_PIN);
    delay(5);
  }
  float adcMv = sumMv / (float)samples;
  return (adcMv * 2.0f) / 1000.0f;
}

void resetTofSensor() {
  pinMode(VL53L1X_XSHUT_PIN, OUTPUT);
  digitalWrite(VL53L1X_XSHUT_PIN, LOW);
  delay(20);
  digitalWrite(VL53L1X_XSHUT_PIN, HIGH);
  delay(80);
}

bool initSensors() {
  Serial.println();
  Serial.println("Starting sensors...");
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);

  bmeReady = bme.begin(0x76, &Wire);
  if (!bmeReady) bmeReady = bme.begin(0x77, &Wire);
  Serial.print("BME280: ");
  Serial.println(bmeReady ? "OK" : "FAILED");

  resetTofSensor();
  tof.setBus(&Wire);
  tof.setTimeout(500);
  tofReady = tof.init();
  if (tofReady) {
    tof.setMeasurementTimingBudget(50000);
  }
  Serial.print("VL53L0X: ");
  Serial.println(tofReady ? "OK" : "FAILED");

  return bmeReady || tofReady;
}

DistanceDebug readDistanceSamples() {
  DistanceDebug d;
  int validWithoutFirst[MAX_DISTANCE_SAMPLES];
  int validNonZero[MAX_DISTANCE_SAMPLES];
  int validWithoutFirstCount = 0;
  int validNonZeroCount = 0;
  int sumWithoutMinMax = 0;

  int count = constrain(config.sampleCount, 3, MAX_DISTANCE_SAMPLES);
  for (int i = 0; i < count; i++) {
    int value = tof.readRangeSingleMillimeters();
    bool timeout = tof.timeoutOccurred() || value >= 8000;  // VL53L0X da 8190/8191 fuera de rango
    d.samples[i] = timeout ? -1 : value;

    if (i == 0 && !timeout) d.firstMm = value;
    d.samplesCsv += String(d.samples[i]);
    if (i < count - 1) d.samplesCsv += ",";

    if (timeout) {
      d.timeoutCount++;
    } else {
      d.validValues[d.validCount] = value;
      d.validCount++;
      if (i > 0) {
        validWithoutFirst[validWithoutFirstCount] = value;
        validWithoutFirstCount++;
      }
      if (value > 0) {
        validNonZero[validNonZeroCount] = value;
        validNonZeroCount++;
      }
      if (d.minMm < 0 || value < d.minMm) d.minMm = value;
      if (d.maxMm < 0 || value > d.maxMm) d.maxMm = value;
    }
    delay(DISTANCE_SAMPLE_DELAY_MS);
  }

  int validCopy[MAX_DISTANCE_SAMPLES];
  for (int i = 0; i < d.validCount; i++) validCopy[i] = d.validValues[i];
  d.medianAllMm = medianOf(validCopy, d.validCount);

  int withoutFirstCopy[MAX_DISTANCE_SAMPLES];
  for (int i = 0; i < validWithoutFirstCount; i++) withoutFirstCopy[i] = validWithoutFirst[i];
  d.medianWithoutFirstMm = medianOf(withoutFirstCopy, validWithoutFirstCount);

  int nonZeroCopy[MAX_DISTANCE_SAMPLES];
  for (int i = 0; i < validNonZeroCount; i++) nonZeroCopy[i] = validNonZero[i];
  d.medianNonZeroMm = medianOf(nonZeroCopy, validNonZeroCount);

  if (d.validCount >= 3 && d.minMm >= 0 && d.maxMm >= 0) {
    for (int i = 0; i < d.validCount; i++) sumWithoutMinMax += d.validValues[i];
    sumWithoutMinMax -= d.minMm;
    sumWithoutMinMax -= d.maxMm;
    d.averageWithoutMinMaxMm = sumWithoutMinMax / (d.validCount - 2);
  }

  if (config.filterMode == "median_all") d.selectedRawMm = d.medianAllMm;
  else if (config.filterMode == "average_without_min_max") d.selectedRawMm = d.averageWithoutMinMaxMm;
  else if (config.filterMode == "first_valid") d.selectedRawMm = d.firstMm;
  else if (config.filterMode == "max_valid") d.selectedRawMm = d.maxMm;
  else d.selectedRawMm = d.medianWithoutFirstMm;

  if (d.selectedRawMm < 0) d.selectedRawMm = d.medianAllMm;
  return d;
}

Measurements readMeasurements() {
  unsigned long start = millis();
  Measurements m;
  m.boot = bootCount;
  m.wakeReason = (int)esp_sleep_get_wakeup_cause();
  m.wifiRssi = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
  m.batteryVoltage = readBatteryVoltage();
  m.chargeState = readChargeState();
  m.bmeOk = bmeReady;
  m.tofOk = tofReady;

  if (m.bmeOk) {
    m.temperature = bme.readTemperature();
    m.humidity = bme.readHumidity();
    m.pressure = bme.readPressure() / 100.0f;
  }

  if (m.tofOk) {
    m.distanceDebug = readDistanceSamples();
    m.surfaceDistanceRawMm = m.distanceDebug.selectedRawMm;
    if (m.surfaceDistanceRawMm >= 0) {
      m.surfaceDistanceMm = m.surfaceDistanceRawMm + config.distanceOffsetMm;
      if (m.surfaceDistanceMm < 0) m.surfaceDistanceMm = 0;
      m.heightFromBottomMm = activeSensorToBottomMm() - m.surfaceDistanceMm;
      if (m.heightFromBottomMm < 0) m.heightFromBottomMm = 0;
    }
    m.tofTimeout = m.distanceDebug.validCount == 0;
  }

  if (baselineResetRequested) {
    baselineDistanceSet = false;
    baselineDistanceMm = -1;
    initialHeightFromBottomMm = -1;
    baselineResetRequested = false;
  }

  if (m.surfaceDistanceMm >= 0 && !baselineDistanceSet) {
    baselineDistanceMm = m.surfaceDistanceMm;
    initialHeightFromBottomMm = m.heightFromBottomMm;
    baselineDistanceSet = true;
    saveBaselineToPrefs();
    Serial.print("New baseline distance mm: ");
    Serial.println(baselineDistanceMm);
    Serial.print("New initial height from bottom mm: ");
    Serial.println(initialHeightFromBottomMm);
  }

  m.baselineSet = baselineDistanceSet;
  m.baselineDistanceMm = baselineDistanceMm;
  m.initialHeightFromBottomMm = initialHeightFromBottomMm;
  if (m.baselineSet && m.heightFromBottomMm >= 0 && m.initialHeightFromBottomMm > 0) {
    m.riseFromStartMm = m.heightFromBottomMm - m.initialHeightFromBottomMm;
    m.risePct = (m.riseFromStartMm * 100.0f) / (float)m.initialHeightFromBottomMm;
  }

  m.sensorMs = millis() - start;

  Serial.println();
  Serial.println("Measurements:");
  Serial.print("Battery V: "); Serial.println(m.batteryVoltage, 3);
  Serial.print("Temperature C: "); Serial.println(m.temperature, 2);
  Serial.print("Humidity %: "); Serial.println(m.humidity, 2);
  Serial.print("Pressure hPa: "); Serial.println(m.pressure, 2);
  Serial.print("Distance samples mm: "); Serial.println(m.distanceDebug.samplesCsv);
  Serial.print("Filter mode: "); Serial.println(config.filterMode);
  Serial.print("Surface raw mm: "); Serial.println(m.surfaceDistanceRawMm);
  Serial.print("Surface calibrated mm: "); Serial.println(m.surfaceDistanceMm);
  Serial.print("Height from bottom mm: "); Serial.println(m.heightFromBottomMm);
  Serial.print("Initial height from bottom mm: "); Serial.println(m.initialHeightFromBottomMm);
  Serial.print("Rise from start mm: "); Serial.println(m.riseFromStartMm);
  Serial.print("Rise pct: "); Serial.println(m.risePct, 1);
  Serial.print("Sensor read ms: "); Serial.println(m.sensorMs);
  return m;
}

String mqttBaseTopic() {
  return "puntomasa/" + config.jarId;
}

String batteryState(float voltage) {
  if (isnan(voltage)) return "unknown";
  if (voltage < config.batteryCriticalThresholdV) return "critical";
  if (voltage < config.batteryLowThresholdV) return "low";
  return "ok";
}

bool publishTopic(const String& suffix, const String& value, bool retained = true) {
  String fullTopic = mqttBaseTopic() + "/" + suffix;
  bool ok = mqttClient.publish(fullTopic.c_str(), value.c_str(), retained);
  Serial.print(fullTopic);
  Serial.print(" -> ");
  Serial.print(ok ? "OK" : "FAILED");
  Serial.print(" : ");
  Serial.println(value);
  return ok;
}

// La ESP se anuncia como puntomasa.local y busca la Mac por nombre,
// asi no importa que el router cambie las IPs.
const char* MDNS_NAME = "puntomasa";
const char* DEFAULT_MQTT_HOST = "Lorenzos-MacBook-Air.local";

void startMdns() {
  MDNS.end();
  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("mDNS: http://puntomasa.local");
  } else {
    Serial.println("mDNS: FAILED");
  }
}

void applyMqttServer() {
  String host = config.mqttHost;
  host.trim();
  if (host.endsWith(".local")) {
    String name = host.substring(0, host.length() - 6);
    IPAddress ip;
    for (int i = 0; i < 3 && ip == IPAddress(); i++) ip = MDNS.queryHost(name.c_str(), 1500);
    Serial.print("mDNS ");
    Serial.print(host);
    Serial.print(" -> ");
    Serial.println(ip);
    if (ip != IPAddress()) {
      mqttClient.setServer(ip, config.mqttPort);
      return;
    }
  }
  mqttClient.setServer(config.mqttHost.c_str(), config.mqttPort);
}

void migrateMqttHostToMdns() {
  Preferences p;
  p.begin("smartlid", false);
  if (!p.getBool("mdns_mig", false)) {
    if (config.mqttHost.length() == 0 || config.mqttHost.startsWith("172.") || config.mqttHost.startsWith("192.168.")) {
      config.mqttHost = DEFAULT_MQTT_HOST;
      p.putString("mqtt_host", config.mqttHost);
      Serial.println("MQTT host cambiado a " + config.mqttHost);
    }
    p.putBool("mdns_mig", true);
  }
  p.end();
}

bool connectMqttForMeasurement(unsigned long& connectMs) {
  applyMqttServer();
  mqttClient.setBufferSize(1536);
  mqttClient.setSocketTimeout(5);

  uint64_t mac = ESP.getEfuseMac();
  char macSuffix[9];
  snprintf(macSuffix, sizeof(macSuffix), "%08X", (uint32_t)mac);
  mqttClientId = "PuntoMasa-" + String(macSuffix);

  Serial.println();
  Serial.println("Connecting MQTT for measurement...");
  Serial.print("Broker: ");
  Serial.print(config.mqttHost);
  Serial.print(":");
  Serial.println(config.mqttPort);
  Serial.print("Client ID: ");
  Serial.println(mqttClientId);

  unsigned long start = millis();
  bool ok = false;
  if (config.mqttUser.length() > 0) {
    ok = mqttClient.connect(mqttClientId.c_str(), config.mqttUser.c_str(), config.mqttPassword.c_str());
  } else {
    ok = mqttClient.connect(mqttClientId.c_str());
  }
  connectMs = millis() - start;
  Serial.print("MQTT connect: ");
  Serial.println(ok ? "OK" : "FAILED");
  Serial.print("MQTT state: ");
  Serial.print(mqttClient.state());
  Serial.print(" ");
  Serial.println(mqttStateName(mqttClient.state()));
  return ok;
}

String buildMeasurementJson(const Measurements& m) {
  String payload = "{";
  payload += "\"device\":\"puntomasa\",";
  payload += "\"jar\":\"" + config.jarId + "\",";
  payload += "\"firmware\":\"" + String(APP_VERSION) + "\",";
  payload += "\"client\":\"" + mqttClientId + "\",";
  payload += "\"boot_count\":" + String(m.boot) + ",";
  payload += "\"wake_reason\":" + String(m.wakeReason) + ",";
  payload += "\"voltage_v\":" + String(m.batteryVoltage, 3) + ",";
  payload += "\"battery_state\":\"" + batteryState(m.batteryVoltage) + "\",";
  payload += "\"charging\":\"" + String(chargeStateName(m.chargeState)) + "\",";
  payload += "\"temperature_c\":" + String(m.temperature, 2) + ",";
  payload += "\"humidity_pct\":" + String(m.humidity, 2) + ",";
  payload += "\"pressure_hpa\":" + String(m.pressure, 2) + ",";
  payload += "\"surface_distance_mm\":" + String(m.surfaceDistanceMm) + ",";
  payload += "\"surface_distance_raw_mm\":" + String(m.surfaceDistanceRawMm) + ",";
  payload += "\"height_from_bottom_mm\":" + String(m.heightFromBottomMm) + ",";
  payload += "\"initial_height_from_bottom_mm\":" + String(m.initialHeightFromBottomMm) + ",";
  payload += "\"baseline_surface_distance_mm\":" + String(m.baselineDistanceMm) + ",";
  payload += "\"rise_from_start_mm\":" + String(m.riseFromStartMm) + ",";
  payload += "\"rise_pct\":" + String(m.risePct, 1) + ",";
  payload += "\"distance_offset_mm\":" + String(config.distanceOffsetMm) + ",";
  payload += "\"surface_distance_samples_mm\":\"" + m.distanceDebug.samplesCsv + "\",";
  payload += "\"distance_samples_valid\":" + String(m.distanceDebug.validCount) + ",";
  payload += "\"distance_samples_timeout\":" + String(m.distanceDebug.timeoutCount) + ",";
  payload += "\"wifi_rssi_dbm\":" + String(m.wifiRssi) + ",";
  payload += "\"sensor_ms\":" + String(m.sensorMs) + ",";
  payload += "\"mqtt_connect_ms\":" + String(m.mqttConnectMs) + ",";
  payload += "\"cycle_ms\":" + String(m.cycleMs) + ",";
  payload += "\"bme_ok\":" + String(m.bmeOk ? "true" : "false") + ",";
  payload += "\"tof_ok\":" + String(m.tofOk ? "true" : "false") + ",";
  payload += "\"tof_timeout\":" + String(m.tofTimeout ? "true" : "false") + ",";
  payload += "\"baseline_set\":" + String(m.baselineSet ? "true" : "false");
  payload += "}";
  return payload;
}

bool publishMeasurements(const Measurements& m) {
  bool allOk = true;
  allOk &= publishTopic("device/status", "online");
  allOk &= publishTopic("device/firmware", APP_VERSION);
  allOk &= publishTopic("device/battery_voltage_v", String(m.batteryVoltage, 3));
  allOk &= publishTopic("device/battery_state", batteryState(m.batteryVoltage));
  allOk &= publishTopic("device/charging", chargeStateName(m.chargeState));
  allOk &= publishTopic("device/wifi_rssi_dbm", String(m.wifiRssi));
  allOk &= publishTopic("device/boot_count", String(m.boot));
  allOk &= publishTopic("device/wake_reason", String(m.wakeReason));

  allOk &= publishTopic("sourdough/surface_distance_mm", String(m.surfaceDistanceMm));
  allOk &= publishTopic("sourdough/surface_distance_raw_mm", String(m.surfaceDistanceRawMm));
  allOk &= publishTopic("sourdough/height_from_bottom_mm", String(m.heightFromBottomMm));
  allOk &= publishTopic("sourdough/initial_height_from_bottom_mm", String(m.initialHeightFromBottomMm));
  allOk &= publishTopic("sourdough/baseline_surface_distance_mm", String(m.baselineDistanceMm));
  allOk &= publishTopic("sourdough/rise_from_start_mm", String(m.riseFromStartMm));
  allOk &= publishTopic("sourdough/rise_pct", String(m.risePct, 1));
  allOk &= publishTopic("sourdough/temperature_c", String(m.temperature, 2));
  allOk &= publishTopic("sourdough/humidity_pct", String(m.humidity, 2));
  allOk &= publishTopic("sourdough/pressure_hpa", String(m.pressure, 2));

  allOk &= publishTopic("config/jar_profile", config.jarProfile);
  allOk &= publishTopic("config/sensor_to_bottom_mm", String(activeSensorToBottomMm()));
  allOk &= publishTopic("config/usable_height_mm", String(activeUsableHeightMm()));
  allOk &= publishTopic("config/distance_offset_mm", String(config.distanceOffsetMm));
  allOk &= publishTopic("config/filter_mode", config.filterMode);
  allOk &= publishTopic("config/baseline_mode", config.baselineMode);
  allOk &= publishTopic("config/sample_count", String(config.sampleCount));
  allOk &= publishTopic("config/sleep_interval_min", String(config.sleepIntervalMin));
  allOk &= publishTopic("config/battery_low_threshold_v", String(config.batteryLowThresholdV, 2));
  allOk &= publishTopic("config/battery_critical_threshold_v", String(config.batteryCriticalThresholdV, 2));

  allOk &= publishTopic("debug/tof_timeout", String(m.tofTimeout ? 1 : 0));
  allOk &= publishTopic("debug/bme_ok", String(m.bmeOk ? 1 : 0));
  allOk &= publishTopic("debug/tof_ok", String(m.tofOk ? 1 : 0));
  allOk &= publishTopic("debug/distance/samples_mm", m.distanceDebug.samplesCsv);
  allOk &= publishTopic("debug/distance/first_mm", String(m.distanceDebug.firstMm));
  allOk &= publishTopic("debug/distance/median_all_mm", String(m.distanceDebug.medianAllMm));
  allOk &= publishTopic("debug/distance/median_without_first_mm", String(m.distanceDebug.medianWithoutFirstMm));
  allOk &= publishTopic("debug/distance/median_nonzero_mm", String(m.distanceDebug.medianNonZeroMm));
  allOk &= publishTopic("debug/distance/average_without_min_max_mm", String(m.distanceDebug.averageWithoutMinMaxMm));
  allOk &= publishTopic("debug/distance/min_mm", String(m.distanceDebug.minMm));
  allOk &= publishTopic("debug/distance/max_mm", String(m.distanceDebug.maxMm));
  allOk &= publishTopic("debug/sensor_ms", String(m.sensorMs));
  allOk &= publishTopic("debug/mqtt_connect_ms", String(m.mqttConnectMs));
  allOk &= publishTopic("debug/cycle_ms", String(m.cycleMs));
  allOk &= publishTopic("json", buildMeasurementJson(m));
  return allOk;
}

void flushMqtt(unsigned long durationMs) {
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    mqttClient.loop();
    delay(50);
  }
}

void prepareDeepSleep() {
  Serial.println();
  Serial.println("Preparing deep sleep...");
  if (mqttClient.connected()) {
    publishTopic("device/status", "sleeping");
    flushMqtt(MQTT_FLUSH_MS);
    mqttClient.disconnect();
  }
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  digitalWrite(VL53L1X_XSHUT_PIN, LOW);

  bool onCharger = readChargeState() != CHARGE_NONE;
  if (config.displayMode == "always_on" || onCharger) {
    nextCycleAtMs = millis() + (unsigned long)config.sleepIntervalMin * 60000UL;
    alwaysOnWaiting = true;
    Serial.println(onCharger ? "Cargador conectado: sin deep sleep mientras carga."
                             : "Pantalla siempre encendida: sin deep sleep, esperando la siguiente medicion.");
    return;
  }
  if (displayReady && config.displayHoldS > 0) delay((unsigned long)config.displayHoldS * 1000UL);
  enterDeepSleepNow();
}

void enterDeepSleepNow() {
  displayOff();
  // Despierta tambien al conectar el cargador (CHRG baja)
  rtc_gpio_pullup_en((gpio_num_t)CHG_CHRG_PIN);
  rtc_gpio_pulldown_dis((gpio_num_t)CHG_CHRG_PIN);
  esp_sleep_enable_ext1_wakeup_io(1ULL << CHG_CHRG_PIN, ESP_EXT1_WAKEUP_ANY_LOW);

  uint64_t sleepUs = (uint64_t)config.sleepIntervalMin * 60ULL * 1000000ULL;
  Serial.print("Sleeping for seconds: ");
  Serial.println(sleepUs / 1000000ULL);
  Serial.flush();
  esp_sleep_enable_timer_wakeup(sleepUs);
  esp_deep_sleep_start();
}

void runMeasurementCycle() {
  if (measurementStarted) return;
  measurementStarted = true;
  unsigned long cycleStart = millis();
  Serial.println();
  Serial.println("=== Measurement cycle started ===");

  initSensors();
  Measurements m = readMeasurements();
  displayMeasurements(m);
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi not connected before measurement publish. Trying reconnect...");
    if (!connectHomeWifi()) {
      blinkLed(5, 60, 80);
      displayFooter("Sin WiFi - datos no enviados", C_BAD);
      prepareDeepSleep();
      return;
    }
    m.wifiRssi = WiFi.RSSI();
  }

  if (!connectMqttForMeasurement(m.mqttConnectMs)) {
    blinkLed(5, 60, 80);
    displayFooter("Sin MQTT - datos no enviados", C_BAD);
    prepareDeepSleep();
    return;
  }

  m.cycleMs = millis() - cycleStart;
  bool ok = publishMeasurements(m);
  Serial.print("Publish summary: ");
  Serial.println(ok ? "ALL OK" : "ONE OR MORE FAILED");
  blinkLed(ok ? 1 : 3);
  displayFooter(String(ok ? "Enviado. " : "Error al enviar. ") + "Siguiente en " + String(config.sleepIntervalMin) + " min", ok ? C_OK : C_BAD);
  prepareDeepSleep();
}

void setup() {
  ledWrite(false);
  displayInit();
  displayStatus("Punto Masa", "Conectando WiFi...");

  Serial.begin(115200);
  unsigned long serialStart = millis();
  while (!Serial && millis() - serialStart < SERIAL_WAIT_MS) {
    delay(10);
  }
  delay(500);

  Serial.println();
  Serial.print("=== Punto Masa ");
  Serial.print(APP_VERSION);
  Serial.println(" ===");
  bootCount++;
  Serial.println("BOOT MARK 1: setup() reached");
  Serial.print("Reset reason: ");
  esp_reset_reason_t reason = esp_reset_reason();
  Serial.print((int)reason);
  Serial.print(" ");
  Serial.println(resetReasonName(reason));
  Serial.print("Millis at start: ");
  Serial.println(millis());
  esp_sleep_wakeup_cause_t wakeCause = esp_sleep_get_wakeup_cause();
  Serial.print("Wake cause: ");
  Serial.println((int)wakeCause);
  Serial.print("Boot count: ");
  Serial.println(bootCount);
  Serial.flush();

  loadConfig();
  migrateMqttHostToMdns();
  printStoredConfig();
  Serial.println("BOOT MARK 2: config loaded");
  Serial.flush();

  bool autoWake = (wakeCause == ESP_SLEEP_WAKEUP_TIMER || wakeCause == ESP_SLEEP_WAKEUP_EXT1);
  if (!autoWake && config.baselineMode == "auto_on_power_on") {
    baselineResetRequested = true;
    baselineDistanceSet = false;
    baselineDistanceMm = -1;
    initialHeightFromBottomMm = -1;
    saveBaselineToPrefs();
    Serial.println("Baseline mode auto_on_power_on: next measurement will set a new baseline.");
  }

  if (connectHomeWifi()) {
    if (autoWake) {
      Serial.println("BOOT MARK 3: timer wakeup, running measurement without config window");
      runMeasurementCycle();
    } else {
      Serial.println("BOOT MARK 3: home WiFi connected, starting web server");
      startWebServer();
      bootCompletedAtMs = millis();
      lastConfigActivityMs = bootCompletedAtMs;
      Serial.print("Open: http://");
      Serial.println(WiFi.localIP());
      displayStatus("Punto Masa", "Configuracion abierta", "http://" + WiFi.localIP().toString(), "Mide en " + String(config.configWindowS) + " s");
    }
  } else {
    if (autoWake) {
      Serial.println("BOOT MARK 3: timer wakeup WiFi failed, returning to deep sleep");
      blinkLed(5, 60, 80);
      prepareDeepSleep();
    } else {
      Serial.println("BOOT MARK 3: home WiFi not connected, starting setup AP");
      startSetupPortal();
      displayStatus("Configurar", String("WiFi: ") + AP_SSID, String("Clave: ") + AP_PASSWORD, "Abre http://192.168.4.1");
      bootCompletedAtMs = millis();
      lastConfigActivityMs = bootCompletedAtMs;
    }
  }

  Serial.println("BOOT MARK 4: setup() completed");
  Serial.flush();
}

void loop() {
  if (alwaysOnWaiting) {
    if (millis() - lastChargePollMs > 2000) {
      lastChargePollMs = millis();
      int cs = readChargeState();
      if (cs != lastChargeShown) displayBatteryLine(readBatteryVoltage(), cs);
      if (cs == CHARGE_NONE && config.displayMode != "always_on") {
        Serial.println("Cargador desconectado: vuelve a deep sleep.");
        alwaysOnWaiting = false;
        enterDeepSleepNow();
      }
    }
    if ((long)(millis() - nextCycleAtMs) >= 0) {
      alwaysOnWaiting = false;
      measurementStarted = false;
      displayFooter("Midiendo...", C_DIM);
      connectHomeWifi();
      runMeasurementCycle();
    } else {
      delay(200);
    }
    return;
  }
  if (setupApActive) {
    dnsServer.processNextRequest();
  }
  if (!webServerStoppedByTimeout) {
    server.handleClient();
  }

  if (restartPending && millis() >= restartAtMs) {
    Serial.println("Restarting now...");
    Serial.flush();
    ESP.restart();
  }

  if (!setupApActive && !webServerStoppedByTimeout && !restartPending) {
    unsigned long limitS = configSessionActive ? config.configSessionTimeoutS : config.configWindowS;
    unsigned long startMs = configSessionActive ? lastConfigActivityMs : bootCompletedAtMs;
    if (limitS > 0 && millis() - startMs >= limitS * 1000UL) {
      webServerStoppedByTimeout = true;
      server.close();
      Serial.println();
      Serial.println("Configuration timeout reached.");
      Serial.print("Mode: ");
      Serial.println(configSessionActive ? "configuration session timeout" : "initial access window timeout");
      Serial.println("Web server stopped. Starting measurement cycle.");
      runMeasurementCycle();
    }
  }

  static unsigned long lastBlink = 0;
  if (millis() - lastBlink > 1000) {
    lastBlink = millis();
    ledWrite(!ledState);
  }
}
