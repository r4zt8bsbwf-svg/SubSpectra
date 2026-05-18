#include <Servo.h>
#include <ArduinoJson.h>
#include "DFRobot_ECPRO.h"
#include "DFRobot_PH.h"
#include <EEPROM.h>
#include <OneWire.h>

// ------------------- CONFIG -------------------
#define NUM_LARGE 4
#define NUM_SMALL 4
#define SAFETY_THRESHOLD_CM 25.0
#define ULTRASONIC_MIN_VALID 2.0
#define ULTRASONIC_MAX_VALID 300.0
#define WATCHDOG_TIMEOUT_MS 500
#define REVERSAL_HOLD_MS 800
#define TELEMETRY_INTERVAL_MS 50 

// ------------------- PINS -------------------

// Large thrusters (ESC)
const int LARGE_PINS[NUM_LARGE] = {11,13,44,46};
Servo largeThrusters[NUM_LARGE];
Servo light;

// Small motors (L298N)
const int SMALL_IN1[NUM_SMALL] = {22,24,26,28};
const int SMALL_IN2[NUM_SMALL] = {23,25,27,29};
const int SMALL_EN[NUM_SMALL]  = {6,7,8,9}; // PWM

// Sensors
#define TEMP_PIN 30
#define PH_PIN   A0
#define EC_PIN   A1
#define TE_PIN   A2

// Lights
#define LIGHT_PIN 5

// Ultrasonic (hardware serial)
#define ultrasonicSerial Serial1

// ------------------- OBJECTS -------------------
OneWire ds(TEMP_PIN);
DFRobot_ECPRO ec;
DFRobot_ECPRO_PT1000 ecpt;
DFRobot_PH ph;

// ------------------- GLOBALS -------------------
float large_cmd[NUM_LARGE] = {0};
float small_cmd[NUM_SMALL] = {0};

float ultrasonic_cm = 30;
float water_temp = 25.0;
float ph_value = 0;
float ph_voltage = 0;
float tds_value = 0;

// Health flags
bool temp_ok = true;
bool ph_ok = false;
bool tds_ok = false;
bool temp_found = false;
bool lights_state = false;

unsigned long lastUltrasonicUpdate = 0;
unsigned long lastSensorUpdate = 0;
unsigned long lastCommandReceived  = 0;
unsigned long lastTelemetryUpdate  = 0;

const int SENSOR_INTERVAL = 200;
const int ESC_INTERVAL = 20;
unsigned long lastESCUpdate = 0;

bool system_armed = false;
unsigned long arm_time = 0;

byte temp_addr[8];

// ------------------- SETUP -------------------
void setup() {
  Serial.begin(115200);      // Pi comms
  Serial1.begin(115200);     // Ultrasonic

  ec.setCalibration(0.9825);
  ph.begin();

  // ESC init
  for(int i=0;i<NUM_LARGE;i++){
    largeThrusters[i].attach(LARGE_PINS[i]);
    largeThrusters[i].writeMicroseconds(1500);
  }

  // light
  light.attach(LIGHT_PIN);
  light.writeMicroseconds(1100);

  // Motor pins
  for(int i=0;i<NUM_SMALL;i++){
    pinMode(SMALL_IN1[i], OUTPUT);
    pinMode(SMALL_IN2[i], OUTPUT);
    pinMode(SMALL_EN[i], OUTPUT);

    digitalWrite(SMALL_IN1[i], LOW);
    digitalWrite(SMALL_IN2[i], LOW);
    analogWrite(SMALL_EN[i], 0);
  }

  if (ds.search(temp_addr)) {
    temp_found = true;
  }
  ds.reset_search();

  delay(5000);

  arm_time = millis();
  lastCommandReceived = millis();
}

// ------------------- LOOP -------------------
void loop() {
  readPiCommand();
  checkWatchdog();

  if (!system_armed && millis() - arm_time > 3000) {
    system_armed = true;
  }

  if (millis() - lastESCUpdate > ESC_INTERVAL) {
    lastESCUpdate = millis();
    updateThrusters();
  }

  if (millis() - lastSensorUpdate > SENSOR_INTERVAL) {
    lastSensorUpdate = millis();
    readUltrasonic();
    readPH();
    readTDS();
    water_temp = readTemperature();
  }

  if (millis() - lastTelemetryUpdate > TELEMETRY_INTERVAL_MS) {
    lastTelemetryUpdate = millis();
    publishTelemetry();
  }
}

void checkWatchdog() {
  if (millis() - lastCommandReceived > WATCHDOG_TIMEOUT_MS) {
    for (int i = 0; i < NUM_LARGE; i++) large_cmd[i] = 0.0;
    for (int i = 0; i < NUM_SMALL; i++) small_cmd[i] = 0.0;
  }
}



// ----------------- SENSOR READ -----------------

void readUltrasonic() {
  static unsigned char buffer[4];
  static int idx = 0;
  static unsigned long lastRequest = 0;

  if (millis() - lastRequest > 100) {
    ultrasonicSerial.write(0x55);
    lastRequest = millis();
  }

  while (ultrasonicSerial.available()) {
    unsigned char b = ultrasonicSerial.read();

    if (idx == 0 && b != 0xFF) continue;

    buffer[idx++] = b;

    if (idx == 4) {
      uint8_t checksum = buffer[0] + buffer[1] + buffer[2];

      if (checksum == buffer[3]) {
        int distance_mm = (buffer[1] << 8) | buffer[2];
        float reading = distance_mm / 10.0;

        if (reading >= ULTRASONIC_MIN_VALID && reading <= ULTRASONIC_MAX_VALID) {
          ultrasonic_cm = reading;
          lastUltrasonicUpdate = millis();
        }
      }

      idx = 0;
    }
  }
}

// ---- DS18B20 ----
float readTemperature() {
  static unsigned long lastRequest = 0;
  static bool waiting = false;

  if (!temp_found) {
    temp_ok = false;
    return water_temp;
  }

  if (!waiting) {
    ds.reset();
    ds.select(temp_addr);
    ds.write(0x44, 1);
    lastRequest = millis();
    waiting = true;
    return water_temp;
  }

  if (millis() - lastRequest < 750) {
    return water_temp;
  }

  waiting = false;

  byte data[9];
  ds.reset();
  ds.select(temp_addr);
  ds.write(0xBE);

  for (int i = 0; i < 9; i++) {
    data[i] = ds.read();
  }

  if (OneWire::crc8(data, 8) != data[8]) {
    temp_ok = false;
    return water_temp;
  }

  int16_t raw = (data[1] << 8) | data[0];
  float temp = raw / 16.0;

  // Health check
  if (temp == 85.0 || temp < -55 || temp > 125) {
    temp_ok = false;
    return water_temp;
  }

  temp_ok = true;
  return temp;
}

// ---- pH ----
void readPH() {
  int raw = analogRead(PH_PIN);
  ph_voltage = raw / 1023.0 * 5000;
  ph_ok = (raw > 20);
  if (ph_ok) {
    ph_value = ph.readPH(ph_voltage, water_temp);
  }
}

// ---- TDS ----
void readTDS() {
  long ec_sum = 0;
  long te_sum = 0;

  for(int i=0;i<5;i++){
    ec_sum += analogRead(EC_PIN);
    te_sum += analogRead(TE_PIN);
  }

  uint16_t EC_Voltage = (ec_sum/5) * 5000 / 1023;
  uint16_t TE_Voltage = (te_sum/5) * 5000 / 1023;

  float temp_ec = ecpt.convVoltagetoTemperature_C((float)TE_Voltage/1000);
  float conductivity = ec.getEC_us_cm(EC_Voltage, temp_ec);

  tds_ok = (analogRead(EC_PIN) > 20);
  if (tds_ok) {
    tds_value = conductivity * 0.5;
  }
}

// ----------------- COMMAND READ ----------------

String inputBuffer = "";

void readPiCommand() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n') {
      StaticJsonDocument<512> doc;
      if (inputBuffer.length() > 512) inputBuffer = "";

      if (!deserializeJson(doc, inputBuffer)) {
        JsonArray large = doc["motors"]["large"];
        JsonArray small_arr = doc["motors"]["small"];

        for (int i=0;i<NUM_LARGE;i++)
          large_cmd[i] = constrain(large[i].as<float>(), -1.0, 1.0);

        for (int i=0;i<NUM_SMALL;i++)
          small_cmd[i] = constrain(small_arr[i].as<float>(), -1.0, 1.0);

        if (doc.containsKey("actions")) {
          JsonObject actions = doc["actions"];
          if (actions.containsKey("lights")) {
            lights_state = actions["lights"];
          }
        }

        light.writeMicroseconds(lights_state ? 1900 : 1100);

        lastCommandReceived = millis();
      }

      inputBuffer = "";
    } else {
      inputBuffer += c;
    }
  }
}

// ----------------- MOTOR UPDATE ----------------

void updateThrusters() {

  if (!system_armed) {
    for(int i=0;i<NUM_LARGE;i++){
      largeThrusters[i].writeMicroseconds(1500);
    }
    return;
  }

  static int current_pwm[NUM_LARGE] = {1500,1500,1500,1500};
  static int last_direction[NUM_LARGE] = {0, 0, 0, 0};
  static unsigned long reversal_start[NUM_LARGE] = {0, 0, 0, 0};
  static bool in_reversal_hold[NUM_LARGE] = {false, false, false, false};

  bool ultrasonic_stale = (millis() - lastUltrasonicUpdate > 500);
  bool ultrasonic_valid = !ultrasonic_stale && (ultrasonic_cm >= ULTRASONIC_MIN_VALID && ultrasonic_cm <= ULTRASONIC_MAX_VALID);

  bool block_reverse = false; //(ultrasonic_valid && ultrasonic_cm < SAFETY_THRESHOLD_CM);

  bool block_all = false; //(!ultrasonic_valid);

  for(int i=0;i<NUM_LARGE;i++){

    float cmd = large_cmd[i];

    if (block_all) {
      cmd = 0.0;
    }
    else if (block_reverse && cmd < 0.0) {
      cmd = 0.0;
    }

    // Determine direction
    int direction = 0;
    if (cmd > 0.05) direction = 1;
    else if (cmd < -0.05) direction = -1;

    if (in_reversal_hold[i]) {
      current_pwm[i] = 1500;
      largeThrusters[i].writeMicroseconds(1500);

      if (millis() - reversal_start[i] >= REVERSAL_HOLD_MS) {
        in_reversal_hold[i] = false;
        last_direction[i] = 0;
      }
      continue;
    }

    if (last_direction[i] != 0 && direction != 0 && direction != last_direction[i]) {
      in_reversal_hold[i] = true;
      reversal_start[i] = millis();
      current_pwm[i] = 1500;
      largeThrusters[i].writeMicroseconds(1500);
      continue;
    }

    last_direction[i] = direction;

    // Convert to target PWM
    int target_pwm = 1500;
    if (direction != 0) {
      int min_offset = 120;
      int max_range = 500;
      float magnitude = fabs(cmd);

      if (direction > 0) {
        target_pwm = 1500 + min_offset + (int)(magnitude * (max_range - min_offset));
      } else {
        target_pwm = 1500 - min_offset - (int)(magnitude * (max_range - min_offset));
      }
    }

    target_pwm = constrain(target_pwm, 1100, 1900);

    // Ramping
    int step = 8;
    if (current_pwm[i] < target_pwm) current_pwm[i] = min(current_pwm[i] + step, target_pwm);
    else if (current_pwm[i] > target_pwm) current_pwm[i] = max(current_pwm[i] - step, target_pwm);

    largeThrusters[i].writeMicroseconds(current_pwm[i]);
  }

  for(int i=0;i<NUM_SMALL;i++){
    float cmd = small_cmd[i];

    if (block_all) {
      cmd = 0;
    }
    else if (block_reverse && cmd < 0) {
      cmd = 0.0;
    }

    float magnitude = fabs(cmd);
    int pwm = 0;

    if (magnitude > 0.05) {
      float curve = magnitude * magnitude;
      int min_pwm = 110;
      pwm = min_pwm + (int)(curve * (255 - min_pwm));

      if (cmd > 0) {
        digitalWrite(SMALL_IN1[i], HIGH);
        digitalWrite(SMALL_IN2[i], LOW);
      } else {
        digitalWrite(SMALL_IN1[i], LOW);
        digitalWrite(SMALL_IN2[i], HIGH);
      }
    } else {
      pwm = 0;
      digitalWrite(SMALL_IN1[i], LOW);
      digitalWrite(SMALL_IN2[i], LOW);
    }

    analogWrite(SMALL_EN[i], constrain(pwm, 0, 255));
  }
}

// ----------------- TELEMETRY -------------------

void publishTelemetry() {
  StaticJsonDocument<512> doc;

  // Water sensors
  doc["water"]["temp_c"] = water_temp;
  doc["water"]["ph"] = round(ph_value * 100) / 100.0;
  doc["water"]["tds"] = round(tds_value * 10) / 10.0;

  // Distance
  doc["distance"]["ultrasonic_cm"] = ultrasonic_cm;

  // Health
  doc["health"]["temp"] = temp_ok;
  doc["health"]["ph"] = ph_ok;
  doc["health"]["tds"] = tds_ok;

  // Motors
  doc["health"]["watchdog_ok"] = (millis() - lastCommandReceived <= WATCHDOG_TIMEOUT_MS);

  JsonArray large = doc["motors"].createNestedArray("large");
  JsonArray small_arr = doc["motors"].createNestedArray("small");

  for(int i=0;i<NUM_LARGE;i++) large.add(large_cmd[i]);
  for(int i=0;i<NUM_SMALL;i++) small_arr.add(small_cmd[i]);

  serializeJson(doc, Serial);
  Serial.println();
  Serial.flush();
}