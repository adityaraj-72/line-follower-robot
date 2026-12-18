/*
 * Standalone IR Sensor Array Calibration & Diagnostic Utility
 * Author : Aditya Raj (NIT Patna)
 *
 * Reads all 5 analog IR sensors (A0-A4), records min/max values for 6 seconds,
 * saves them to EEPROM (matching line_follower.ino layout), and streams live
 * calibrated sensor bars over Serial at 115200 baud.
 */

#include <Arduino.h>
#include <EEPROM.h>

constexpr uint8_t NUM_SENSORS = 5;
constexpr uint8_t SENSOR_PINS[NUM_SENSORS] = {A0, A1, A2, A3, A4};
constexpr uint16_t EEPROM_MAGIC_ADDR = 0;
constexpr uint16_t EEPROM_MAGIC_KEY  = 0x4C46;
constexpr uint16_t EEPROM_DATA_ADDR  = sizeof(uint16_t);
constexpr uint32_t CALIBRATION_MS    = 6000;

struct CalibrationData {
  uint16_t minVal[NUM_SENSORS];
  uint16_t maxVal[NUM_SENSORS];
};

CalibrationData gCal;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

  for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
    gCal.minVal[i] = 1023;
    gCal.maxVal[i] = 0;
  }

  Serial.println(F("Starting 6-second IR sensor calibration..."));
  Serial.println(F("Move the sensor bar smoothly over the line and background."));

  const uint32_t startMs = millis();
  while ((uint32_t)(millis() - startMs) < CALIBRATION_MS) {
    digitalWrite(LED_BUILTIN, ((millis() / 100) % 2) == 0 ? HIGH : LOW);
    for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
      const uint16_t raw = (uint16_t)analogRead(SENSOR_PINS[i]);
      if (raw < gCal.minVal[i]) gCal.minVal[i] = raw;
      if (raw > gCal.maxVal[i]) gCal.maxVal[i] = raw;
    }
    delay(5);
  }
  digitalWrite(LED_BUILTIN, LOW);

  EEPROM.put(EEPROM_MAGIC_ADDR, EEPROM_MAGIC_KEY);
  EEPROM.put(EEPROM_DATA_ADDR, gCal);

  Serial.println(F("\nCalibration Summary (saved to EEPROM):"));
  for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
    const uint16_t mid = (gCal.minVal[i] + gCal.maxVal[i]) / 2;
    Serial.print(F("  S"));
    Serial.print(i);
    Serial.print(F(" [A"));
    Serial.print(i);
    Serial.print(F("] -> min: "));
    Serial.print(gCal.minVal[i]);
    Serial.print(F(" | max: "));
    Serial.print(gCal.maxVal[i]);
    Serial.print(F(" | midpoint: "));
    Serial.println(mid);
  }
  Serial.println(F("\nStreaming live raw & normalized values:"));
}

void loop() {
  for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
    const int32_t raw = analogRead(SENSOR_PINS[i]);
    const int32_t span = (int32_t)gCal.maxVal[i] - (int32_t)gCal.minVal[i];
    int32_t norm = (span > 0) ? ((raw - (int32_t)gCal.minVal[i]) * 1000L) / span : 0;
    norm = constrain(norm, 0, 1000);

    Serial.print(F("S"));
    Serial.print(i);
    Serial.print(F(":"));
    Serial.print(raw);
    Serial.print(F("("));
    Serial.print(norm);
    Serial.print(F(")  "));
  }
  Serial.println();
  delay(200);
}
