/*
  ===========================================================================
  Cargo Container Tilt & Movement Monitor — ESP8266 Firmware
  Author: Jeremiah Obikoya
  Department: Computer Engineering
  Institution: Federal University of Technology, Akure (FUTA)
  Final Year Project (500 Level)
  ===========================================================================

  WHAT THIS DOES
  - Starts a WiFi Access Point (SoftAP). No internet/router needed anywhere.
  - Serves a web dashboard (index.html) straight from the chip's flash
    (LittleFS), so a phone or laptop just connects to the AP and opens the
    page in a normal browser.
  - Reads the MPU6050 (accelerometer + gyroscope) using Adafruit libraries.
  - Applies fixed hardware calibration offsets to eliminate sensor bias
    without requiring runtime/on-boot calibration on moving vehicles.
  - Fuses the two sensors with a COMPLEMENTARY FILTER to get a smooth,
    drift-free lateral tilt (Roll: left / right) angle.
  - Container monitoring is strictly focused on sideways rollover (Roll),
    as long freight containers on trailers cannot tip forward/backward.
  - Adds an ADAPTIVE SHOCK-REJECTION step on top of that filter, so potholes,
    speed bumps and engine vibration do NOT get mistaken for the container
    actually tipping over.
  - Publishes the live angle + alarm state as JSON at "/data" so the webpage
    can poll it and animate the 3D container in real time.

  WIRING (ESP8266 NodeMCU)
    MPU6050 VCC -> 3.3V
    MPU6050 GND -> GND
    MPU6050 SCL -> D1  (GPIO5)
    MPU6050 SDA -> D2  (GPIO4)

  ARDUINO IDE SETUP
    1. Create a sketch folder called "cargo_tilt_monitor" and put THIS file
       inside it (Arduino requires the .ino filename to match the folder
       name — keep it as cargo_tilt_monitor.ino).
    2. Inside that SAME folder, create a sub-folder named exactly "data" and
       put index.html inside it:

         cargo_tilt_monitor/
           cargo_tilt_monitor.ino   <- this file
           data/
             index.html             <- the other file I gave you

    3. Install required libraries via Arduino Library Manager (Sketch -> Include
       Library -> Manage Libraries...):
       - Adafruit MPU6050 (by Adafruit)
       - Adafruit Unified Sensor (by Adafruit)
       - Adafruit BusIO (by Adafruit)

    4. Install the LittleFS upload tool for YOUR Arduino IDE version:
       - Arduino IDE 1.8.x: arduino-esp8266littlefs-plugin
       - Arduino IDE 2.x: arduino-littlefs-upload vsix extension
    5. Run the LittleFS upload step to flash index.html into the chip's
  filesystem.
    6. Select ESP8266 board & COM port, then upload this .ino file.
    7. Connect to WiFi "CargoTiltMonitor" (pass: 12345678) and open
  http://192.168.4.1
  ===========================================================================
*/

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <LittleFS.h>
#include <Wire.h>

// --------------------------- CONFIG ---------------------------------------

const char *AP_SSID = "CargoTiltMonitor";
const char *AP_PASSWORD =
    "12345678"; // 8+ chars, or set to "" for an open network

const int SDA_PIN = 4; // D2
const int SCL_PIN = 5; // D1
const int MPU_ADDR = 0x68;

// ===== CALIBRATION HARDWARE OFFSETS =====
// Stored offsets from calibration sketch - written directly to MPU6050
// registers on boot.
/*
13:57:29.037 -> Final Hardware Offset Values: Recent
13:57:29.037 -> ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
13:57:29.037 ->   Accel X Offset: -2463
13:57:29.037 ->   Accel Y Offset: -5015
13:57:29.037 ->   Accel Z Offset: 1494
13:57:29.037 ->   Gyro X Offset:  35
13:57:29.037 ->   Gyro Y Offset:  -6
13:57:29.037 ->   Gyro Z Offset:  3
*/

/*
03:19:40.823 -> Final Hardware Offset Values:
03:19:40.823 -> ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
03:19:40.823 ->   Accel X Offset: -2452
03:19:40.823 ->   Accel Y Offset: -5023
03:19:40.823 ->   Accel Z Offset: 1494
03:19:40.823 ->   Gyro X Offset:  35
03:19:40.823 ->   Gyro Y Offset:  -6
03:19:40.823 ->   Gyro Z Offset:  3
*/

  

const int16_t ACCEL_OFFSET_X = -2463;
const int16_t ACCEL_OFFSET_Y = -5015;
const int16_t ACCEL_OFFSET_Z = 1494;
const int16_t GYRO_OFFSET_X = 35;
const int16_t GYRO_OFFSET_Y = -6;
const int16_t GYRO_OFFSET_Z = 3;

// Dynamic alert thresholds (stored in LittleFS /config.json)
float warningAngle = 10.0; // yellow warning
float dangerAngle = 15.0;  // red alarm
bool audioEnabled = true;
int volumePercent = 80;
String sirenType = "urgent";
bool vibrateEnabled = true;

// The container must stay PAST the danger angle continuously for this many
// milliseconds before we actually declare an alarm. This is a second,
// independent layer of bump-rejection on top of the complementary filter:
// even if a single spike slipped through, a real detachment/tip-over event
// keeps growing, while a bump is over in a fraction of a second.
const unsigned long SUSTAINED_MS = 400;

// Complementary filter blend factor.
//   angle = alpha*(angle + gyro*dt) + (1-alpha)*angleFromAccelerometer
// Higher alpha = trust the (bump-immune) gyroscope more.
const float ALPHA_NORMAL = 0.98; // normal driving
const float ALPHA_SHOCK =
    0.999; // during a detected shock, trust gyro almost completely

// If the accelerometer's total magnitude deviates from 1g by more than this
// (in g), we treat it as a shock/vibration event (a pothole/bump adds extra
// linear acceleration on top of gravity) rather than a genuine tilt, and
// temporarily raise alpha so that spike barely touches the fused angle.
const float SHOCK_ACCEL_DEVIATION_G = 0.30;

// ---------------------------------------------------------------------------

struct MPUReading {
  float ax, ay, az; // in g
  float gx, gy, gz; // in deg/s
};

ESP8266WebServer server(80);
Adafruit_MPU6050 mpu;

float pitch = 0, roll = 0; // fused angles, degrees
String alarmLevel = "OK";  // "OK", "WARNING", "DANGER"
unsigned long lastMicros = 0;
unsigned long dangerSince = 0;   // 0 = not currently past danger angle
unsigned long lastSerialLog = 0; // timestamp for Serial monitor output
const unsigned long SERIAL_LOG_INTERVAL_MS =
    200; // print to Serial every 200ms (5 Hz)

// ---------------- BATTERY SENSING (PIN A0) ----------------
const int BATTERY_PIN = A0;
const float BATTERY_V_MAX = 4.20f; // 100% full charge
const float BATTERY_V_MIN =
    3.00f; // 0% critical cutoff (ESP8266 MCU Failure Threshold)
const float BATTERY_V_WARN = 3.30f; // Low battery warning threshold (~25%)

// Battery voltage sensing through a divider: R1 = 1k, R2 = 2k
// The midpoint voltage is read on A0 and converted back to the battery voltage.
const float BATTERY_DIVIDER_R1 = 1000.0f;
const float BATTERY_DIVIDER_R2 = 2000.0f;
const float BATTERY_DIVIDER_RATIO =
    BATTERY_DIVIDER_R2 / (BATTERY_DIVIDER_R1 + BATTERY_DIVIDER_R2);

// ESP8266 ADC reference voltage (3.3 V full-scale = ADC reading 1023)
const float ADC_REFERENCE_VOLTAGE = 3.3f;

float batteryFilteredAdc = -1.0; // Initial state
int batteryPercent = 100;
float batteryVoltage = 4.20;
String batteryStatus = "OK"; // "OK", "LOW", "CRITICAL", "USB"
unsigned long lastBatteryCheckMs = 0;
const unsigned long BATTERY_CHECK_INTERVAL_MS =
    250; // Read 4 times per second (4 Hz)

// Multi-sample trimmed mean + EMA low-pass filter to prevent jumpy readings
void updateBattery() {
  const int NUM_SAMPLES = 8;
  int samples[NUM_SAMPLES];
  int minVal = 1024, maxVal = -1;
  int sum = 0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    samples[i] = analogRead(BATTERY_PIN);
    if (samples[i] < minVal)
      minVal = samples[i];
    if (samples[i] > maxVal)
      maxVal = samples[i];
    sum += samples[i];
    delayMicroseconds(50);
  }

  // Reject min and max outliers
  float currentMean = (float)(sum - minVal - maxVal) / (float)(NUM_SAMPLES - 2);

  // Exponential Moving Average filter (Alpha = 0.05 for high stability)
  if (batteryFilteredAdc < 0) {
    batteryFilteredAdc = currentMean;
  } else {
    batteryFilteredAdc = 0.05f * currentMean + 0.95f * batteryFilteredAdc;
  }

  // Map filtered ADC reading:
  // If pin is floating/grounded or not connected (ADC < 50), default to 100%
  // (USB powered)
  if (batteryFilteredAdc < 50) {
    batteryPercent = 100;
    batteryVoltage = 5.00f;
    batteryStatus = "USB";
  } else {
    // Convert ADC count -> midpoint voltage -> actual battery voltage
    // V_midpoint = (adcRaw / 1023) * Vref
    // V_battery  = V_midpoint / BATTERY_DIVIDER_RATIO
    float vMid = (batteryFilteredAdc / 1023.0f) * ADC_REFERENCE_VOLTAGE;
    batteryVoltage = vMid / BATTERY_DIVIDER_RATIO;
    if (batteryVoltage > 4.30f)
      batteryVoltage = 4.30f;
    if (batteryVoltage < 2.00f)
      batteryVoltage = 2.00f;

    // Linear mapping between 3.00V (0% MCU failure cutoff) and 4.20V (100% full
    // charge)
    float pct =
        ((batteryVoltage - BATTERY_V_MIN) / (BATTERY_V_MAX - BATTERY_V_MIN)) *
        100.0f;
    if (pct > 100.0f)
      pct = 100.0f;
    if (pct < 0.0f)
      pct = 0.0f;
    batteryPercent = (int)round(pct);

    // Determine battery operating status & MCU failure alert
    if (batteryVoltage <= BATTERY_V_MIN) {
      batteryStatus = "CRITICAL"; // <= 3.00V: MCU failure imminent
    } else if (batteryVoltage <= BATTERY_V_WARN) {
      batteryStatus = "LOW"; // <= 3.30V: Low battery warning
    } else {
      batteryStatus = "OK";
    }
  }
}

// Forward declarations of hardware offset helpers
void setMPU6050Offsets(int16_t accelX, int16_t accelY, int16_t accelZ,
                       int16_t gyroX, int16_t gyroY, int16_t gyroZ);
void writeRegister(uint8_t reg, uint8_t value);
uint8_t readRegister(uint8_t reg);

// ---- JSON extraction helpers for zero-dependency config parsing ----
float extractJsonFloat(const String &json, const String &key,
                       float defaultVal) {
  int keyIdx = json.indexOf("\"" + key + "\"");
  if (keyIdx == -1)
    return defaultVal;
  int colonIdx = json.indexOf(":", keyIdx);
  if (colonIdx == -1)
    return defaultVal;
  int startIdx = colonIdx + 1;
  while (startIdx < (int)json.length() &&
         (json[startIdx] == ' ' || json[startIdx] == '\t'))
    startIdx++;
  int endIdx = startIdx;
  while (endIdx < (int)json.length() && json[endIdx] != ',' &&
         json[endIdx] != '}' && json[endIdx] != '\n' && json[endIdx] != '\r')
    endIdx++;
  String valStr = json.substring(startIdx, endIdx);
  valStr.trim();
  float v = valStr.toFloat();
  return (valStr.length() > 0) ? v : defaultVal;
}

String extractJsonString(const String &json, const String &key,
                         const String &defaultVal) {
  int keyIdx = json.indexOf("\"" + key + "\"");
  if (keyIdx == -1)
    return defaultVal;
  int colonIdx = json.indexOf(":", keyIdx);
  if (colonIdx == -1)
    return defaultVal;
  int quote1 = json.indexOf("\"", colonIdx);
  if (quote1 == -1)
    return defaultVal;
  int quote2 = json.indexOf("\"", quote1 + 1);
  if (quote2 == -1)
    return defaultVal;
  return json.substring(quote1 + 1, quote2);
}

bool extractJsonBool(const String &json, const String &key, bool defaultVal) {
  int keyIdx = json.indexOf("\"" + key + "\"");
  if (keyIdx == -1)
    return defaultVal;
  int colonIdx = json.indexOf(":", keyIdx);
  if (colonIdx == -1)
    return defaultVal;
  String sub = json.substring(colonIdx + 1);
  sub.toLowerCase();
  if (sub.indexOf("true") != -1 && (sub.indexOf("false") == -1 ||
                                    sub.indexOf("true") < sub.indexOf("false")))
    return true;
  if (sub.indexOf("false") != -1)
    return false;
  return defaultVal;
}

void applyConfigJson(const String &json) {
  warningAngle = extractJsonFloat(json, "warnAngle", warningAngle);
  warningAngle = extractJsonFloat(json, "warningAngle", warningAngle);
  dangerAngle = extractJsonFloat(json, "dangerAngle", dangerAngle);
  audioEnabled = extractJsonBool(json, "audioEnabled", audioEnabled);
  volumePercent = (int)extractJsonFloat(json, "volume", volumePercent);
  sirenType = extractJsonString(json, "sirenType", sirenType);
  vibrateEnabled = extractJsonBool(json, "vibrateEnabled", vibrateEnabled);

  Serial.println(
      "✓ Settings applied to ESP8266: Warning=" + String(warningAngle, 1) +
      "°, Danger=" + String(dangerAngle, 1) +
      "°, Volume=" + String(volumePercent) + "%");
}

void loadConfig() {
  if (LittleFS.exists("/config.json")) {
    File f = LittleFS.open("/config.json", "r");
    if (f) {
      String json = f.readString();
      f.close();
      applyConfigJson(json);
      Serial.println("✓ Loaded saved settings from LittleFS /config.json");
      return;
    }
  }
  Serial.println(
      "No /config.json found on flash. Initialized with default settings.");
}

void saveConfigFile(const String &json) {
  File f = LittleFS.open("/config.json", "w");
  if (f) {
    f.print(json);
    f.close();
    Serial.println("✓ Saved updated settings to LittleFS /config.json");
  } else {
    Serial.println("ERROR: Failed to open /config.json for writing!");
  }
}

// ---- MPU6050 reading using Adafruit Sensor Library -----------------------
bool readMPU(MPUReading &r) {
  sensors_event_t a, g, temp;
  if (!mpu.getEvent(&a, &g, &temp)) {
    return false;
  }

  // Convert accelerometer readings from m/s^2 to g (1g = 9.80665 m/s^2)
  r.ax = a.acceleration.x / 9.80665f;
  r.ay = a.acceleration.y / 9.80665f;
  r.az = a.acceleration.z / 9.80665f;

  // Convert gyroscope readings from rad/s to deg/s
  r.gx = g.gyro.x * (180.0f / PI);
  r.gy = g.gyro.y * (180.0f / PI);
  r.gz = g.gyro.z * (180.0f / PI);
  return true;
}

// ---- Tiny static file server out of LittleFS ------------------------------
String contentType(const String &path) {
  if (path.endsWith(".html"))
    return "text/html";
  if (path.endsWith(".css"))
    return "text/css";
  if (path.endsWith(".js"))
    return "application/javascript";
  if (path.endsWith(".json"))
    return "application/json";
  if (path.endsWith(".svg"))
    return "image/svg+xml";
  if (path.endsWith(".png"))
    return "image/png";
  if (path.endsWith(".jpg") || path.endsWith(".jpeg"))
    return "image/jpeg";
  return "text/plain";
}

bool serveFile(String path) {
  if (path.endsWith("/"))
    path += "index.html";
  if (LittleFS.exists(path)) {
    File f = LittleFS.open(path, "r");
    server.streamFile(f, contentType(path));
    f.close();
    return true;
  }
  return false;
}

void handleNotFound() {
  if (!serveFile(server.uri())) {
    server.send(404, "text/plain",
                "Not found. Did you upload the data folder with LittleFS?");
  }
}

void handleData() {
  // Lateral tilt is strictly the magnitude of Roll (sideways left/right lean)
  float tilt = fabs(roll);
  String json = "{";
  json += "\"pitch\":" + String(pitch, 2) + ",";
  json += "\"roll\":" + String(roll, 2) + ",";
  json += "\"tilt\":" + String(tilt, 2) + ",";
  json += "\"alarm\":\"" + alarmLevel + "\",";
  json += "\"battery\":" + String(batteryPercent) + ",";
  json += "\"vBat\":" + String(batteryVoltage, 2) + ",";
  json += "\"batStatus\":\"" + batteryStatus + "\"";
  json += "}";
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

void handleGetConfig() {
  String json;
  if (LittleFS.exists("/config.json")) {
    File f = LittleFS.open("/config.json", "r");
    if (f) {
      json = f.readString();
      f.close();
    }
  }
  if (json.length() == 0) {
    json = "{";
    json += "\"audioEnabled\":" + String(audioEnabled ? "true" : "false") + ",";
    json += "\"volume\":" + String(volumePercent) + ",";
    json += "\"sirenType\":\"" + sirenType + "\",";
    json +=
        "\"vibrateEnabled\":" + String(vibrateEnabled ? "true" : "false") + ",";
    json += "\"warnAngle\":" + String(warningAngle, 1) + ",";
    json += "\"dangerAngle\":" + String(dangerAngle, 1);
    json += "}";
  }
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

void handleSaveConfig() {
  if (server.hasArg("plain")) {
    String body = server.arg("plain");
    saveConfigFile(body);
    applyConfigJson(body);
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", "{\"status\":\"ok\",\"saved\":true}");
  } else {
    server.send(400, "text/plain", "Bad Request - Missing JSON body");
  }
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println("\nContainer Tilt Monitor Initializing...");

  Wire.begin(SDA_PIN, SCL_PIN);

  // Initialize MPU6050 with Adafruit library
  if (!mpu.begin(MPU_ADDR, &Wire)) {
    Serial.println("ERROR: MPU6050 not found! Check wiring and pull-ups.");
  } else {
    Serial.println("MPU6050 found and initialized!");
    // Configure sensor parameters
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

    // Apply fixed hardware calibration offsets
    Serial.println("Applying hardware calibration offsets...");
    setMPU6050Offsets(ACCEL_OFFSET_X, ACCEL_OFFSET_Y, ACCEL_OFFSET_Z,
                      GYRO_OFFSET_X, GYRO_OFFSET_Y, GYRO_OFFSET_Z);
    Serial.println("✓ Hardware offsets applied!");
  }

  // Seed pitch/roll from accelerometer reading on startup
  MPUReading r0;
  if (readMPU(r0)) {
    pitch = atan2(-r0.ax, sqrt(r0.ay * r0.ay + r0.az * r0.az)) * 180.0 / PI;
    roll = atan2(r0.ay, r0.az) * 180.0 / PI;
  }

  if (LittleFS.begin()) {
    Serial.println("LittleFS mounted successfully.");
    loadConfig();
  } else {
    Serial.println(
        "LittleFS mount failed - did you run 'ESP8266 LittleFS Data Upload'?");
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("Access Point started. Connect to WiFi \"");
  Serial.print(AP_SSID);
  Serial.println("\" and open http://192.168.4.1");

  server.on("/data", HTTP_GET, handleData);
  server.on("/config", HTTP_GET, handleGetConfig);
  server.on("/config", HTTP_POST, handleSaveConfig);
  server.onNotFound(handleNotFound);
  server.begin();

  // Initial battery reading
  updateBattery();

  lastMicros = micros();
}

void loop() {
  server.handleClient();

  // Periodic battery update (every 250ms)
  unsigned long currentMillis = millis();
  if (currentMillis - lastBatteryCheckMs >= BATTERY_CHECK_INTERVAL_MS) {
    lastBatteryCheckMs = currentMillis;
    updateBattery();
  }

  MPUReading r;
  if (readMPU(r)) {
    unsigned long now = micros();
    float dt = (now - lastMicros) / 1000000.0;
    lastMicros = now;
    if (dt <= 0 || dt > 0.5)
      dt = 0.01; // guard against overflow/first-run glitches

    float gx = r.gx;
    float gy = r.gy;

    // --- Shock detection: if the total accel magnitude isn't close to 1g,
    // extra linear acceleration (a bump, a pothole, braking) is present on
    // top of gravity, so we lean on the gyroscope almost exclusively for
    // this sample instead of letting the accelerometer pull the angle
    // toward a momentarily wrong value.
    float accelMag = sqrt(r.ax * r.ax + r.ay * r.ay + r.az * r.az);
    bool shock = fabs(accelMag - 1.0) > SHOCK_ACCEL_DEVIATION_G;
    float alpha = shock ? ALPHA_SHOCK : ALPHA_NORMAL;

    float pitchAcc = atan2(-r.ax, sqrt(r.ay * r.ay + r.az * r.az)) * 180.0 / PI;
    // Full 360-degree lateral roll (-180° to +180°) without flipping upright
    // when upside down
    float rollAcc = atan2(r.ay, r.az) * 180.0 / PI;

    // Complementary filter with correct gyro-to-axis pairing:
    // Pitch (rotation around Y-axis) integrates gy * dt
    pitch = alpha * (pitch + gy * dt) + (1.0f - alpha) * pitchAcc;

    // Roll (rotation around X-axis) integrates gx * dt with seamless 360°
    // boundary wrapping
    float rollPredict = roll + gx * dt;
    float rollDiff = rollAcc - rollPredict;
    while (rollDiff > 180.0f)
      rollDiff -= 360.0f;
    while (rollDiff < -180.0f)
      rollDiff += 360.0f;
    roll = rollPredict + (1.0f - alpha) * rollDiff;
    while (roll > 180.0f)
      roll -= 360.0f;
    while (roll < -180.0f)
      roll += 360.0f;

    // Lateral tilt angle (strictly left/right roll magnitude)
    float tilt = fabs(roll);

    // --- Debounced alarm logic (lateral tip-over protection with dynamic user
    // thresholds) ---
    if (tilt >= dangerAngle) {
      if (dangerSince == 0)
        dangerSince = millis();
      if (millis() - dangerSince >= SUSTAINED_MS) {
        alarmLevel = "DANGER";
      }
      // if it hasn't been sustained long enough yet, alarmLevel keeps its
      // previous value (won't jump straight to DANGER on a single spike)
    } else if (tilt >= warningAngle) {
      dangerSince = 0;
      alarmLevel = "WARNING";
    } else {
      dangerSince = 0;
      alarmLevel = "OK";
    }

    // --- Periodic Telemetry Output to Serial Monitor ---
    if (millis() - lastSerialLog >= SERIAL_LOG_INTERVAL_MS) {
      lastSerialLog = millis();

      Serial.print("ROLL: ");
      Serial.print(roll, 2);
      Serial.print("° (");
      if (roll > 0.5)
        Serial.print("RIGHT");
      else if (roll < -0.5)
        Serial.print("LEFT");
      else
        Serial.print("LEVEL");
      Serial.print(") | PITCH: ");
      Serial.print(pitch, 2);
      Serial.print("° | TILT: ");
      Serial.print(tilt, 2);
      Serial.print("° | ALARM: ");
      Serial.print(alarmLevel);
      Serial.print(" | BAT: ");
      Serial.print(batteryVoltage, 2);
      Serial.print("V (");
      Serial.print(batteryPercent);
      Serial.print("% - ");
      Serial.print(batteryStatus);
      Serial.print(")");
      if (batteryStatus == "CRITICAL") {
        Serial.print(" [⚠️ CRITICAL: MCU Brownout Risk!]");
      }
      Serial.print(" | Accel(g): [");
      Serial.print(r.ax, 2);
      Serial.print(", ");
      Serial.print(r.ay, 2);
      Serial.print(", ");
      Serial.print(r.az, 2);
      Serial.print("] | Gyro(°/s): [");
      Serial.print(r.gx, 1);
      Serial.print(", ");
      Serial.print(r.gy, 1);
      Serial.println("]");
    }
  }

  delay(10); // ~100 Hz sensor/filter loop
}

// Function to write calibration offsets to MPU6050 hardware registers
// CRITICAL: Preserves Temperature Compensation (TC) bits to prevent thermal
// drift
void setMPU6050Offsets(int16_t accelX, int16_t accelY, int16_t accelZ,
                       int16_t gyroX, int16_t gyroY, int16_t gyroZ) {
  // Read existing TC bits from the LOW byte accelerometer offset registers (bit
  // 0 of each)
  uint8_t tc_xa = readRegister(0x07) & 0x01; // XA_OFFSET_L TC bit
  uint8_t tc_ya = readRegister(0x09) & 0x01; // YA_OFFSET_L TC bit
  uint8_t tc_za = readRegister(0x0B) & 0x01; // ZA_OFFSET_L TC bit

  // Write accelerometer offsets while preserving TC bits on the LOW bytes
  writeRegister(0x06, accelX >> 8);             // XA_OFFSET_H (Write normally)
  writeRegister(0x07, (accelX & 0xFE) | tc_xa); // XA_OFFSET_L (Preserve TC bit)
  writeRegister(0x08, accelY >> 8);             // YA_OFFSET_H (Write normally)
  writeRegister(0x09, (accelY & 0xFE) | tc_ya); // YA_OFFSET_L (Preserve TC bit)
  writeRegister(0x0A, accelZ >> 8);             // ZA_OFFSET_H (Write normally)
  writeRegister(0x0B, (accelZ & 0xFE) | tc_za); // ZA_OFFSET_L (Preserve TC bit)

  // Write gyroscope offsets (no TC bits to preserve)
  writeRegister(0x13, gyroX >> 8);   // XG_OFFSET_H
  writeRegister(0x14, gyroX & 0xFF); // XG_OFFSET_L
  writeRegister(0x15, gyroY >> 8);   // YG_OFFSET_H
  writeRegister(0x16, gyroY & 0xFF); // YG_OFFSET_L
  writeRegister(0x17, gyroZ >> 8);   // ZG_OFFSET_H
  writeRegister(0x18, gyroZ & 0xFF); // ZG_OFFSET_L
}

// Helper function to write to MPU6050 register
void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

// Helper function to read from MPU6050 register
uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 1);
  return Wire.read();
}
