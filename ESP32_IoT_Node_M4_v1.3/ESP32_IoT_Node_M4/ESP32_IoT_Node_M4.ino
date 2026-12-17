/*
 * =====================================================================
 *  ESP32 IoT Node — Milestone 4  (DHT22, PIR, MQ-2, MQ-6, flame, MPU6050)
 *  Smart Home Security & LPG Gas Leakage System
 *
 *  What changed from Milestone 3
 *   - Every sensor is published in PHYSICAL UNITS (no ADC counts):
 *       MQ-2  -> sensor voltage (V), Rs/R0, LPG ppm, smoke ppm
 *       MQ-6  -> sensor voltage (V), Rs/R0, LPG ppm
 *       Flame -> sensor voltage (V), IR intensity (% of full scale above baseline)
 *       DHT22 -> deg C / %RH (factory calibrated)
 *       MPU6050 -> g and deg/s with bias removed
 *   - Clean-air calibration of R0 + flame baseline, stored in flash (NVS)
 *   - Gyro bias / accel offset calibration at every boot (keep node still)
 *   - NTP UTC timestamp, boot_id + seq (duplicate-proof), Wi-Fi RSSI
 *   - Test-scenario tag in every message for a labelled dataset
 *   - Non-blocking reconnect, larger MQTT buffer
 *
 *  Serial commands (115200 baud, "Newline" line ending):
 *    s <n>       set test scenario id (0..15), remembered across reboots
 *    rate <ms>   publish interval, 2000..60000 ms
 *    cal         recalibrate MQ-2 R0 + flame baseline + IMU
 *                (clean air, no flame nearby, node not moving)
 *    cal6        calibrate MQ-6 R0 (clean air, only once its voltage is stable;
 *                the MQ-6 needs 30+ min after power-on)
 *    info        print calibration values
 *
 *  v1.4: PIR noise filter (only pulses >= 300 ms count as motion)
 *  v1.5 (Milestone 5): BUZZER actuator on GPIO27, driven by the cloud.
 *        The node subscribes to esp32/cmd. An AWS Lambda (triggered by an
 *        IoT rule on danger readings) publishes e.g.
 *        {"alarm":"FIRE","buzzer":"fast","duration_s":15,...}
 *        buzzer: "on" = continuous (GAS), "fast" = fast beeps (FIRE),
 *                "beep" = short beeps (TAMPER), "off" = silence.
 *        The buzzer switches itself off after duration_s seconds.
 *    buzz        local buzzer test (2 s)
 *    help
 * =====================================================================
 */

#include <Wire.h>
#include <DHT.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include <math.h>
#include "secrets.h"
#include "config.h"
#include "json_buf.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// =====================================================================
// GLOBALS
// =====================================================================

DHT dht(DHTPIN, DHTTYPE);
WiFiClientSecure net;
PubSubClient client(net);
Preferences prefs;

struct Calibration {
  float mq2_r0_kohm   = NAN;
  float mq6_r0_kohm   = NAN;
  float flame_base_v  = NAN;
  float gyro_bias[3]  = {0, 0, 0};
  float accel_off[3]  = {0, 0, 0};
} cal;

uint32_t bootId          = 0;
uint32_t seqNo           = 0;
uint8_t  scenarioId      = 0;
unsigned long publishInterval   = DEFAULT_PUBLISH_INTERVAL_MS;
unsigned long lastPublish       = 0;
unsigned long lastWifiAttempt   = 0;
unsigned long lastMqttAttempt   = 0;
float    lastProcMs      = NAN;
bool     mpuOk           = false;
bool     gasCalPending   = false;
bool     ntpStarted      = false;

// PIR: remember motion between two readings, but IGNORE short noise spikes.
// A real HC-SR501 pulse lasts ~1.4 s or more; Wi-Fi / heater noise lasts only
// microseconds to a few ms. A pulse counts only if it stays HIGH >= PIR_MIN_PULSE_MS.
#ifndef PIR_MIN_PULSE_MS
#define PIR_MIN_PULSE_MS 300
#endif

volatile bool     pirSeen   = false;   // a real (long) pulse finished since last reading
volatile uint16_t pirEvents = 0;       // number of real pulses since last reading
volatile bool     pirHigh   = false;   // pin is HIGH right now
volatile uint32_t pirRiseMs = 0;       // when the current pulse started
volatile bool     pirCounted = false;  // current long pulse already counted

void IRAM_ATTR onPirChange() {
  uint32_t now = millis();
  if (digitalRead(PIR_PIN) == HIGH) {            // pulse started
    if (!pirHigh) { pirHigh = true; pirRiseMs = now; pirCounted = false; }
  } else if (pirHigh) {                          // pulse ended
    pirHigh = false;
    if (!pirCounted && (now - pirRiseMs) >= PIR_MIN_PULSE_MS) {
      pirSeen = true;
      pirEvents++;
    }
    pirCounted = false;
  }
}

// ---------------- Buzzer actuator (cloud-controlled) ----------------
#ifndef BUZZER_PIN
#define BUZZER_PIN 27              // left side of the board, free pin
#endif
#ifndef BUZZER_ACTIVE_HIGH
#define BUZZER_ACTIVE_HIGH 1       // set 0 for a low-level-trigger module
#endif
#define CMD_TOPIC "esp32/cmd"

// Buzzer modes as plain numbers (an enum type in a function signature breaks
// the Arduino IDE's automatic prototypes)
#define BUZZ_OFF  0
#define BUZZ_ON   1
#define BUZZ_FAST 2
#define BUZZ_BEEP 3
uint8_t buzzMode = BUZZ_OFF;
unsigned long buzzUntil = 0;
char lastAlarm[16] = "NONE";
uint32_t cmdCount = 0;

void buzzerWrite(bool on) {
  digitalWrite(BUZZER_PIN, (on == (BUZZER_ACTIVE_HIGH == 1)) ? HIGH : LOW);
}

void startBuzzer(uint8_t m, unsigned long seconds) {
  buzzMode = m;
  buzzUntil = millis() + seconds * 1000UL;
  if (m == BUZZ_OFF) buzzerWrite(false);
}

// Called often from loop(): makes the beep patterns, no delay()
void updateBuzzer() {
  if (buzzMode == BUZZ_OFF) return;
  if ((long)(millis() - buzzUntil) >= 0) {        // time is up
    buzzMode = BUZZ_OFF;
    buzzerWrite(false);
    Serial.println("[ACT] Buzzer off (duration ended)");
    return;
  }
  unsigned long t = millis();
  bool on = true;
  if (buzzMode == BUZZ_FAST) on = (t % 300) < 150;   // 3.3 beeps/s
  if (buzzMode == BUZZ_BEEP) on = (t % 1000) < 120;  // 1 short beep/s
  buzzerWrite(on);
}

// Very small JSON field reader: finds "key":"value" or "key":number
bool jsonGetStr(const char *js, const char *key, char *out, size_t n) {
  char pat[32]; snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char *p = strstr(js, pat); if (!p) return false;
  p = strchr(p + strlen(pat), ':'); if (!p) return false;
  p++; while (*p == ' ') p++;
  if (*p != '"') return false;
  p++; size_t i = 0;
  while (*p && *p != '"' && i < n - 1) out[i++] = *p++;
  out[i] = 0; return true;
}
long jsonGetInt(const char *js, const char *key, long def) {
  char pat[32]; snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char *p = strstr(js, pat); if (!p) return def;
  p = strchr(p + strlen(pat), ':'); if (!p) return def;
  return atol(p + 1);
}

// MQTT message from the cloud (Lambda) on esp32/cmd
void onMqttMessage(char *topic, byte *payload, unsigned int len) {
  static char msg[384];
  unsigned int n = len < sizeof(msg) - 1 ? len : sizeof(msg) - 1;
  memcpy(msg, payload, n); msg[n] = 0;
  if (strcmp(topic, CMD_TOPIC) != 0) return;

  char alarm[16] = "NONE", buzz[12] = "off", reason[64] = "";
  jsonGetStr(msg, "alarm", alarm, sizeof(alarm));
  jsonGetStr(msg, "buzzer", buzz, sizeof(buzz));
  jsonGetStr(msg, "reason", reason, sizeof(reason));
  long dur = jsonGetInt(msg, "duration_s", 15);
  if (dur < 1) dur = 1;
  if (dur > 120) dur = 120;

  uint8_t m = BUZZ_OFF;
  if      (strcmp(buzz, "on") == 0)   m = BUZZ_ON;
  else if (strcmp(buzz, "fast") == 0) m = BUZZ_FAST;
  else if (strcmp(buzz, "beep") == 0) m = BUZZ_BEEP;
  startBuzzer(m, (unsigned long)dur);
  strncpy(lastAlarm, alarm, sizeof(lastAlarm) - 1);
  cmdCount++;
  Serial.printf("\n[CMD] Cloud alarm %s (%s) -> buzzer %s for %ld s\n", alarm, reason, buzz, dur);
}

char serialLine[48];
uint8_t serialLen = 0;

// =====================================================================
// SMALL HELPERS
// =====================================================================

bool isWarmingUp() {
  return (millis() / 1000UL) < MQ_WARMUP_S;
}

float clampf(float v, float lo, float hi) {
  if (isnan(v)) return v;
  return v < lo ? lo : (v > hi ? hi : v);
}

// Averaged, eFuse-calibrated ADC reading in volts AT THE PIN
float readPinVolts(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    sum += analogReadMilliVolts(pin);
    delayMicroseconds(100);
  }
  return (sum / (float)ADC_SAMPLES) / 1000.0f;
}

// Volts at the sensor's AO pin (undo the resistor divider)
float sensorVolts(uint8_t pin, float dividerRatio) {
  return readPinVolts(pin) / dividerRatio;
}

// Sensing resistance Rs of an MQ sensor (kOhm) from its output voltage
float mqRs(float vOut, float rlKohm) {
  if (vOut < 0.02f || vOut >= MQ_VC_VOLTS) return NAN;  // open / shorted
  return rlKohm * (MQ_VC_VOLTS - vOut) / vOut;
}

// Datasheet power law: ppm = A * (Rs/R0)^B
float mqPpm(float ratio, float a, float b) {
  if (isnan(ratio) || ratio <= 0) return NAN;
  return clampf(a * powf(ratio, b), 0.0f, PPM_MAX);
}

// =====================================================================
// NVS (persistent calibration)
// =====================================================================

void loadPrefs() {
  prefs.begin("iotnode", false);
  bootId = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", bootId);
  scenarioId        = prefs.getUChar("scen", 0);
  cal.mq2_r0_kohm   = prefs.getFloat("mq2r0", NAN);
  cal.flame_base_v  = prefs.getFloat("flbase", NAN);
  cal.mq6_r0_kohm   = prefs.getFloat("mq6r0", NAN);

  // Re-use an MQ-6 R0 made with the MQ-6 test sketch (same pin, divider, RL)
  if (isnan(cal.mq6_r0_kohm)) {
    Preferences t;
    if (t.begin("mq6v2", true)) {
      float r = t.getFloat("r0", NAN);
      t.end();
      if (!isnan(r)) {
        cal.mq6_r0_kohm = r;
        prefs.putFloat("mq6r0", r);
        Serial.printf("[CAL] MQ-6 R0 %.3f kOhm imported from the MQ-6 test sketch.\n", r);
      }
    }
  }
}

void saveGasCal() {
  prefs.putFloat("mq2r0", cal.mq2_r0_kohm);
  prefs.putFloat("flbase", cal.flame_base_v);
}

// =====================================================================
// MPU6050
// =====================================================================

bool writeMpu(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool initializeMPU6050() {
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!writeMpu(0x6B, 0x00)) {          // wake up
    Serial.println("[ERROR] MPU6050 not detected!");
    return false;
  }
  writeMpu(0x1C, 0x00);                 // accel +/-2 g
  writeMpu(0x1B, 0x00);                 // gyro  +/-250 deg/s
  writeMpu(0x1A, 0x03);                 // DLPF ~44 Hz: less vibration noise
  Serial.println("[OK] MPU6050 initialized.");
  return true;
}

bool readMpu3(uint8_t reg, int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU6050_ADDR, (uint8_t)6, (uint8_t)true) != 6) return false;
  x = (int16_t)((Wire.read() << 8) | Wire.read());
  y = (int16_t)((Wire.read() << 8) | Wire.read());
  z = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

// Raw physical values (no calibration applied)
bool readImuRaw(float a[3], float g[3]) {
  int16_t ax, ay, az, gx, gy, gz;
  if (!readMpu3(0x3B, ax, ay, az)) return false;
  if (!readMpu3(0x43, gx, gy, gz)) return false;
  a[0] = ax / ACCEL_LSB_PER_G;  a[1] = ay / ACCEL_LSB_PER_G;  a[2] = az / ACCEL_LSB_PER_G;
  g[0] = gx / GYRO_LSB_PER_DPS; g[1] = gy / GYRO_LSB_PER_DPS; g[2] = gz / GYRO_LSB_PER_DPS;
  return true;
}

// Calibrated values
bool readImu(float a[3], float g[3]) {
  if (!mpuOk || !readImuRaw(a, g)) return false;
  for (int i = 0; i < 3; i++) {
    a[i] -= cal.accel_off[i];
    g[i] -= cal.gyro_bias[i];
  }
  return true;
}

void calibrateImu() {
  if (!mpuOk) return;
  Serial.println("[CAL] IMU: keep the node still for ~1 s...");
  double sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0};
  int n = 0;
  float a[3], g[3];
  for (int i = 0; i < IMU_CAL_SAMPLES; i++) {
    if (readImuRaw(a, g)) {
      for (int k = 0; k < 3; k++) { sa[k] += a[k]; sg[k] += g[k]; }
      n++;
    }
    delay(5);
  }
  if (n < IMU_CAL_SAMPLES / 2) {
    Serial.println("[CAL] IMU calibration failed (I2C errors).");
    return;
  }
  for (int k = 0; k < 3; k++) {
    sa[k] /= n;
    sg[k] /= n;
    cal.gyro_bias[k] = sg[k];
  }
  bool flat = fabs(sa[0]) < IMU_FLAT_TOL_G && fabs(sa[1]) < IMU_FLAT_TOL_G &&
              fabs(sa[2] - 1.0) < IMU_FLAT_TOL_G;
  if (flat) {
    cal.accel_off[0] = sa[0];
    cal.accel_off[1] = sa[1];
    cal.accel_off[2] = sa[2] - 1.0;
  } else {
    for (int k = 0; k < 3; k++) cal.accel_off[k] = 0;
    Serial.println("[CAL] Board not flat: accel offsets skipped (gyro bias still applied).");
  }
  Serial.printf("[CAL] Gyro bias (dps): %.3f %.3f %.3f | Accel off (g): %.3f %.3f %.3f\n",
                cal.gyro_bias[0], cal.gyro_bias[1], cal.gyro_bias[2],
                cal.accel_off[0], cal.accel_off[1], cal.accel_off[2]);
}

// =====================================================================
// GAS + FLAME CALIBRATION (clean air, no flame)
// =====================================================================

void calibrateGasAndFlame() {
  if (isWarmingUp()) {
    Serial.printf("[CAL] MQ heaters still warming up (%lu s left). Will run automatically.\n",
                  MQ_WARMUP_S - millis() / 1000UL);
    gasCalPending = true;
    return;
  }
  Serial.println("[CAL] Gas/flame: clean air, NO flame or lighter nearby. ~6 s...");
  double rs2 = 0, fl = 0;
  int n2 = 0, nf = 0;
  for (int i = 0; i < GAS_CAL_SAMPLES; i++) {
    float r2 = mqRs(sensorVolts(MQ2_PIN, MQ2_DIVIDER_RATIO), MQ2_RL_KOHM);
    float f  = sensorVolts(FLAME_PIN, FLAME_DIVIDER_RATIO);
    if (!isnan(r2)) { rs2 += r2; n2++; }
    fl += f; nf++;
    if (client.connected()) client.loop();
    delay(100);
  }
  if (n2 > 0) cal.mq2_r0_kohm = (rs2 / n2) / MQ2_CLEAN_AIR_RATIO;
  cal.flame_base_v = fl / nf;
  saveGasCal();
  gasCalPending = false;
  Serial.printf("[CAL] MQ-2 R0 = %.3f kOhm | Flame baseline = %.3f V (saved)\n",
                cal.mq2_r0_kohm, cal.flame_base_v);
  if (n2 == 0) Serial.println("[CAL] WARNING: MQ-2 output is 0 V or saturated — check wiring.");
}

// MQ-6 has its own calibration (it settles much more slowly than the MQ-2)
void calibrateMq6() {
  if (isWarmingUp()) {
    Serial.printf("[CAL6] Not yet: heaters warming up, %lu s left.\n", MQ_WARMUP_S - millis() / 1000UL);
    return;
  }
  Serial.println("[CAL6] MQ-6: clean air, no lighter/gas nearby. Measuring for 10 s...");
  double sum = 0;
  int n = 0;
  float vMin = 99, vMax = 0;
  for (int i = 0; i < MQ6_CAL_SAMPLES; i++) {
    float v  = sensorVolts(MQ6_PIN, MQ6_DIVIDER_RATIO);
    float rs = mqRs(v, MQ6_RL_KOHM);
    if (!isnan(rs)) { sum += rs; n++; }
    if (v < vMin) vMin = v;
    if (v > vMax) vMax = v;
    if (client.connected()) client.loop();
    delay(100);
  }
  if (n < MQ6_CAL_SAMPLES / 2) {
    Serial.println("[CAL6] FAILED: MQ-6 output is 0 V or saturated. Check wiring.");
    return;
  }
  cal.mq6_r0_kohm = (sum / n) / MQ6_CLEAN_AIR_RATIO;
  prefs.putFloat("mq6r0", cal.mq6_r0_kohm);
  float vSat = PIN_MAX_VOLTS / MQ6_DIVIDER_RATIO;
  float maxPpm = mqPpm(mqRs(vSat, MQ6_RL_KOHM) / cal.mq6_r0_kohm, MQ6_LPG_A, MQ6_LPG_B);
  Serial.printf("[CAL6] MQ-6 R0 = %.3f kOhm (saved) | sensor %.3f-%.3f V (spread %.0f mV) | max measurable %.0f ppm\n",
                cal.mq6_r0_kohm, vMin, vMax, (vMax - vMin) * 1000, maxPpm);
  if (vMax - vMin > 0.03f) Serial.println("[CAL6] WARNING: voltage not stable. Air the room and run cal6 again later.");
  if (vMin > 2.5f)         Serial.println("[CAL6] WARNING: clean-air voltage very high. Wait longer (burn-in) and run cal6 again.");
}

// Flame IR intensity as % of the span between baseline and full scale
float flameIntensityPct(float v) {
  if (isnan(cal.flame_base_v)) return NAN;
  float full = FLAME_ACTIVE_LOW ? 0.0f : FLAME_SUPPLY_VOLTS;
  float span = cal.flame_base_v - full;
  if (fabs(span) < 0.05f) return NAN;
  return clampf((cal.flame_base_v - v) / span * 100.0f, 0.0f, 100.0f);
}

void printInfo() {
  Serial.println("------------ CALIBRATION ------------");
  Serial.printf("Boot id: %lu | Scenario: %u | Interval: %lu ms\n", (unsigned long)bootId, (unsigned)scenarioId, publishInterval);
  Serial.printf("MQ-2 R0: %.3f kOhm | MQ-6 R0: %.3f kOhm%s\n", cal.mq2_r0_kohm, cal.mq6_r0_kohm,
                isnan(cal.mq6_r0_kohm) ? " (MQ-6 not calibrated: type cal6 when stable)" : "");
  Serial.printf("Flame baseline: %.3f V (%s)\n", cal.flame_base_v, FLAME_ACTIVE_LOW ? "active-low" : "active-high");
  Serial.printf("Gyro bias: %.3f %.3f %.3f dps\n", cal.gyro_bias[0], cal.gyro_bias[1], cal.gyro_bias[2]);
  Serial.printf("Accel off: %.3f %.3f %.3f g\n", cal.accel_off[0], cal.accel_off[1], cal.accel_off[2]);
  Serial.println("-------------------------------------");
}

// =====================================================================
// SERIAL COMMANDS
// =====================================================================

void runCommand(char *line) {
  while (*line == ' ') line++;
  if (strncmp(line, "s ", 2) == 0) {
    int s = atoi(line + 2);
    if (s >= 0 && s <= 15) {
      scenarioId = (uint8_t)s;
      prefs.putUChar("scen", scenarioId);
      Serial.printf("[CMD] Scenario set to %d\n", s);
    } else Serial.println("[CMD] Scenario must be 0..15");
  } else if (strncmp(line, "rate ", 5) == 0) {
    long r = atol(line + 5);
    if (r >= (long)MIN_PUBLISH_INTERVAL_MS && r <= (long)MAX_PUBLISH_INTERVAL_MS) {
      publishInterval = r;
      Serial.printf("[CMD] Publish interval = %ld ms\n", r);
    } else Serial.printf("[CMD] rate must be %lu..%lu\n", MIN_PUBLISH_INTERVAL_MS, MAX_PUBLISH_INTERVAL_MS);
  } else if (strcmp(line, "cal") == 0) {
    calibrateImu();
    calibrateGasAndFlame();
  } else if (strcmp(line, "cal6") == 0) {
    calibrateMq6();
  } else if (strcmp(line, "buzz") == 0) {
    Serial.println("[ACT] Local buzzer test (2 s)");
    startBuzzer(BUZZ_ON, 2);
  } else if (strcmp(line, "info") == 0) {
    printInfo();
    Serial.printf("PIR filter: pulses shorter than %d ms are ignored as noise\n", PIR_MIN_PULSE_MS);
  } else if (strlen(line) > 0) {
    Serial.println("Commands: s <0-15> | rate <ms> | cal | cal6 | info | buzz");
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialLine[serialLen] = 0;
      runCommand(serialLine);
      serialLen = 0;
    } else if (serialLen < sizeof(serialLine) - 1) {
      serialLine[serialLen++] = c;
    }
  }
}

// =====================================================================
// CONNECTIVITY (non-blocking reconnect)
// =====================================================================

void startNtp() {
  configTime(0, 0, "pool.ntp.org", "time.google.com");  // UTC
  ntpStarted = true;
}

bool timeValid() {
  return time(nullptr) > 1700000000;  // after Nov 2023 => synced
}

void maintainConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWifiAttempt > RECONNECT_INTERVAL_MS * 3) {
      lastWifiAttempt = millis();
      Serial.println("[NET] Wi-Fi down, reconnecting...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
    return;
  }
  if (!ntpStarted) startNtp();

  if (!client.connected() && millis() - lastMqttAttempt > RECONNECT_INTERVAL_MS) {
    lastMqttAttempt = millis();
    Serial.println("[NET] Connecting to AWS IoT Core...");
    if (client.connect(THINGNAME)) {
      Serial.println("[NET] AWS IoT Core connected.");
      if (client.subscribe(CMD_TOPIC, 1)) Serial.println("[NET] Subscribed to " CMD_TOPIC " (cloud commands)");
      else Serial.println("[NET] Subscribe to " CMD_TOPIC " FAILED - check the IoT policy");
    } else {
      Serial.printf("[NET] MQTT connect failed, state=%d\n", client.state());
    }
  }
}

// =====================================================================
// SETUP
// =====================================================================

void setup() {
  // Power workaround: the brownout detector resets the board when Wi-Fi
  // switches on and the supply dips. Disabling it lets the board ride
  // through short dips. Still fix the power supply (separate 5 V for MQ heaters).
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("==========================================");
  Serial.println(" ESP32 IoT NODE  — Milestone 4 (" FIRMWARE_VERSION ")");
  Serial.println(" Calibrated sensors -> AWS IoT -> EC2/RDS/S3");
  Serial.println("==========================================");

  loadPrefs();

  dht.begin();
  pinMode(PIR_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  buzzerWrite(false);
  attachInterrupt(digitalPinToInterrupt(PIR_PIN), onPirChange, CHANGE);
  analogReadResolution(12);
  analogSetPinAttenuation(MQ2_PIN, ADC_11db);
  analogSetPinAttenuation(MQ6_PIN, ADC_11db);
  analogSetPinAttenuation(FLAME_PIN, ADC_11db);

  mpuOk = initializeMPU6050();
  delay(100);
  calibrateImu();

  if (isnan(cal.mq2_r0_kohm) || isnan(cal.flame_base_v)) {
    Serial.println("[CAL] No stored gas/flame calibration. It will run automatically after");
    Serial.printf("      the %lu s heater warm-up. Keep the node in CLEAN AIR, no flame.\n", MQ_WARMUP_S);
    gasCalPending = true;
  }
  printInfo();

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_11dBm);   // lower current spikes (signal here is strong)
  delay(200);                           // let the supply settle before the radio starts
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiAttempt = millis();
  unsigned long t0 = millis();
  Serial.print("[NET] Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? " connected." : " not yet (will retry).");

  net.setCACert(AWS_CERT_CA);
  net.setCertificate(AWS_CERT_CRT);
  net.setPrivateKey(AWS_CERT_PRIVATE);
  client.setServer(AWS_IOT_ENDPOINT, 8883);
  client.setBufferSize(MQTT_BUFFER_SIZE);
  client.setKeepAlive(30);
  client.setCallback(onMqttMessage);

  Serial.println("Type 'help' for commands. Starting readings...");
}

// =====================================================================
// ONE MEASUREMENT + PUBLISH CYCLE
// =====================================================================

void runCycle() {
  unsigned long t0 = micros();
  bool warm = isWarmingUp();

  // ---- DHT22 ----
  float tempC = dht.readTemperature();
  float hum   = dht.readHumidity();
  if (!isnan(hum))   hum = clampf(hum, 0.0f, 100.0f);

  // ---- PIR (latched + noise filter) ----
  noInterrupts();
  bool     seen    = pirSeen;
  uint16_t events  = pirEvents;
  bool     highNow = pirHigh;
  uint32_t riseAt  = pirRiseMs;
  bool     counted = pirCounted;
  pirSeen = false;
  pirEvents = 0;
  // A pulse that is still HIGH and already long enough counts now (only once)
  if (highNow && !counted && (millis() - riseAt) >= PIR_MIN_PULSE_MS) {
    pirCounted = true;
    seen = true;
    events++;
  }
  interrupts();
  if (highNow && (millis() - riseAt) >= PIR_MIN_PULSE_MS) seen = true;  // still moving
  int motion = seen ? 1 : 0;

  // ---- MQ-2 ----
  float mq2V   = sensorVolts(MQ2_PIN, MQ2_DIVIDER_RATIO);
  float mq2Rs  = mqRs(mq2V, MQ2_RL_KOHM);
  float mq2Rat = isnan(cal.mq2_r0_kohm) ? NAN : mq2Rs / cal.mq2_r0_kohm;
  float mq2Lpg   = mqPpm(mq2Rat, MQ2_LPG_A, MQ2_LPG_B);
  float mq2Smoke = mqPpm(mq2Rat, MQ2_SMOKE_A, MQ2_SMOKE_B);

  // ---- MQ-6 ----
  float mq6Pin = readPinVolts(MQ6_PIN);
  bool  mq6Sat = mq6Pin > PIN_MAX_VOLTS - 0.05f;     // pin at its limit
  float mq6V   = mq6Pin / MQ6_DIVIDER_RATIO;
  float mq6Rs  = mqRs(mq6V, MQ6_RL_KOHM);
  float mq6Rat = isnan(cal.mq6_r0_kohm) ? NAN : mq6Rs / cal.mq6_r0_kohm;
  float mq6Lpg = mqPpm(mq6Rat, MQ6_LPG_A, MQ6_LPG_B);

  // ---- Flame ----
  float flameV   = sensorVolts(FLAME_PIN, FLAME_DIVIDER_RATIO);
  float flamePct = flameIntensityPct(flameV);

  // ---- MPU6050 ----
  float a[3] = {NAN, NAN, NAN}, g[3] = {NAN, NAN, NAN};
  bool imuValid = readImu(a, g);
  if (!imuValid) { for (int k = 0; k < 3; k++) { a[k] = NAN; g[k] = NAN; } }

  // ---- JSON ----
  static JsonBuf j;
  jBegin(j);
  jStr(j,  "device", THINGNAME);
  jStr(j,  "fw", FIRMWARE_VERSION);
  jInt(j,  "boot_id", bootId);
  jInt(j,  "seq", seqNo++);
  jKey(j, "ts");                                   // UTC epoch seconds, ms precision
  if (timeValid()) {
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    jAppend(j, "%ld.%03ld", (long)tv.tv_sec, (long)(tv.tv_usec / 1000));
  } else {
    jAppend(j, "null");
  }
  jInt(j,  "uptime_s", millis() / 1000UL);
  jInt(j,  "scenario", scenarioId);
  jInt(j,  "warmup", warm ? 1 : 0);
  jFloat(j, "temperature_c", tempC, 2);
  jFloat(j, "humidity_pct", hum, 2);
  jInt(j,  "motion", motion);
  jInt(j,  "motion_events", events);
  jFloat(j, "mq2_v", mq2V, 3);
  jFloat(j, "mq2_rs_r0", mq2Rat, 3);
  jFloat(j, "mq2_lpg_ppm", mq2Lpg, 1);
  jFloat(j, "mq2_smoke_ppm", mq2Smoke, 1);
  jFloat(j, "mq6_v", mq6V, 3);
  jFloat(j, "mq6_rs_r0", mq6Rat, 3);
  jFloat(j, "mq6_lpg_ppm", mq6Lpg, 1);
  jFloat(j, "flame_v", flameV, 3);
  jFloat(j, "flame_intensity_pct", flamePct, 1);
  jFloat(j, "accel_x_g", a[0], 3);
  jFloat(j, "accel_y_g", a[1], 3);
  jFloat(j, "accel_z_g", a[2], 3);
  jFloat(j, "gyro_x_dps", g[0], 2);
  jFloat(j, "gyro_y_dps", g[1], 2);
  jFloat(j, "gyro_z_dps", g[2], 2);
  jStr(j,  "last_alarm", lastAlarm);
  jInt(j,  "buzzer_on", buzzMode != BUZZ_OFF ? 1 : 0);
  jInt(j,  "rssi_dbm", WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);
  jFloat(j, "proc_ms", lastProcMs, 2);   // previous cycle's processing time
  jEnd(j);

  // ---- Serial ----
  Serial.println();
  Serial.println("==========================================");
  Serial.printf("SENSOR READINGS  (scenario %u%s)\n", (unsigned)scenarioId, warm ? ", MQ WARM-UP" : "");
  Serial.println("==========================================");
  Serial.printf("Temperature : %.2f C\n", tempC);
  Serial.printf("Humidity    : %.2f %%RH\n", hum);
  Serial.printf("PIR motion  : %s (%u trigger%s since last reading)\n",
                motion ? "DETECTED" : "none", (unsigned)events, events == 1 ? "" : "s");
  Serial.printf("MQ-2        : %.3f V  Rs/R0=%.3f  LPG=%.1f ppm  Smoke=%.1f ppm\n", mq2V, mq2Rat, mq2Lpg, mq2Smoke);
  Serial.printf("MQ-6        : %.3f V  Rs/R0=%.3f  LPG=%.1f ppm%s\n", mq6V, mq6Rat, mq6Lpg,
                mq6Sat ? "  [PIN AT LIMIT]" : (isnan(cal.mq6_r0_kohm) ? "  [type cal6 when stable]" : ""));
  Serial.printf("Flame       : %.3f V  IR intensity=%.1f %%\n", flameV, flamePct);
  if (imuValid) {
    Serial.printf("Accel (g)   : X=%.3f Y=%.3f Z=%.3f\n", a[0], a[1], a[2]);
    Serial.printf("Gyro (dps)  : X=%.2f Y=%.2f Z=%.2f\n", g[0], g[1], g[2]);
  } else {
    Serial.println("MPU6050     : read failed");
  }
  Serial.printf("Buzzer      : %s (last cloud alarm: %s, commands: %lu)\n",
                buzzMode != BUZZ_OFF ? "ON" : "off", lastAlarm, (unsigned long)cmdCount);
  Serial.println("JSON PAYLOAD:");
  Serial.println(j.b);

  // ---- Publish ----
  if (client.connected()) {
    bool ok = client.publish(AWS_IOT_PUBLISH_TOPIC, j.b);
    Serial.println(ok ? "[AWS] Data published successfully!" : "[AWS] Publish failed.");
  } else {
    Serial.println("[AWS] Not connected - message not sent.");
  }

  lastProcMs = (micros() - t0) / 1000.0f;
  Serial.printf("Processing time: %.3f ms | Payload size: %u bytes\n", lastProcMs, (unsigned)strlen(j.b));
}

// =====================================================================
// LOOP
// =====================================================================

void loop() {
  handleSerial();
  maintainConnection();
  if (client.connected()) client.loop();
  updateBuzzer();

  if (gasCalPending && !isWarmingUp()) {
    calibrateGasAndFlame();
  }

  if (millis() - lastPublish >= publishInterval) {
    lastPublish = millis();
    runCycle();
  }
  delay(10);
}