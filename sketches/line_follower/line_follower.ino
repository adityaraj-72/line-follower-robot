/*
 * Autonomous Line Follower Robot (Arduino Uno + 5-IR Array + L298N)
 * Author : Aditya Raj (NIT Patna)
 *
 * Features:
 *  - Auto-calibration of 5 analog IR sensors with EEPROM persistence
 *  - Weighted-average line position estimation (-2000 .. +2000)
 *  - Discrete PID controller running at ~200 Hz for dynamic PWM speed control
 *  - Differential & reverse-pivot drive via L298N dual H-bridge motor driver
 *  - Line-loss recovery memory (steers toward last known side of the track)
 */

#include <Arduino.h>
#include <EEPROM.h>
#include "config.h"

struct CalibrationData {
  uint16_t minVal[NUM_SENSORS];
  uint16_t maxVal[NUM_SENSORS];
};

CalibrationData gCal;
uint16_t gNorm[NUM_SENSORS];

float gIntegral = 0.0f;
float gLastError = 0.0f;
int8_t gLastDirection = 0;  // -1 left, +1 right, 0 centered

uint32_t gLastLoopUs = 0;
uint32_t gLastLogMs = 0;

// Forward declarations
void setupMotorPins();
void loadCalibration();
void saveCalibration();
void resetCalibrationDefaults();
void runCalibrationRoutine();
void readNormalizedSensors();
bool computeLineError(int16_t& outError);
void setMotorSpeed(uint8_t enaPin, uint8_t in1, uint8_t in2, int16_t speed);
void driveMotors(int16_t leftSpeed, int16_t rightSpeed);
void stopMotors();

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_CALIBRATE_PIN, INPUT_PULLUP);
  pinMode(LED_STATUS_PIN, OUTPUT);
  setupMotorPins();
  stopMotors();

  loadCalibration();

  // Hold calibration button at boot (or press later during loop) to re-calibrate
  if (digitalRead(BUTTON_CALIBRATE_PIN) == LOW) {
    runCalibrationRoutine();
  }

  Serial.println(F("Line Follower Robot initialized."));
  Serial.println(F("Hold button on D2 at any time to recalibrate IR sensors."));
  delay(800);
  gLastLoopUs = micros();
}

void loop() {
  // On-demand recalibration via push button
  if (digitalRead(BUTTON_CALIBRATE_PIN) == LOW) {
    stopMotors();
    runCalibrationRoutine();
    gIntegral = 0.0f;
    gLastError = 0.0f;
    delay(500);
    gLastLoopUs = micros();
    return;
  }

  const uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - gLastLoopUs) < CONTROL_LOOP_US) {
    return;
  }
  const float dt = (float)(nowUs - gLastLoopUs) / 1000000.0f;
  gLastLoopUs = nowUs;

  readNormalizedSensors();

  int16_t error = 0;
  const bool lineDetected = computeLineError(error);

  if (!lineDetected) {
    // Recover by pivoting toward the last side where the line was detected
    if (gLastDirection < 0) {
      driveMotors(-RECOVERY_SPEED, RECOVERY_SPEED);
    } else if (gLastDirection > 0) {
      driveMotors(RECOVERY_SPEED, -RECOVERY_SPEED);
    } else {
      driveMotors(BASE_SPEED / 2, BASE_SPEED / 2);
    }
    return;
  }

  // Track last turn side for recovery
  if (error < -250) {
    gLastDirection = -1;
  } else if (error > 250) {
    gLastDirection = 1;
  } else {
    gLastDirection = 0;
  }

  // Compute PID correction
  gIntegral += (float)error * dt;
  gIntegral = constrain(gIntegral, -INTEGRAL_CLAMP, INTEGRAL_CLAMP);
  const float derivative = (dt > 0.0f) ? ((float)error - gLastError) / dt : 0.0f;
  gLastError = (float)error;

  const float correction = (PID_KP * (float)error) + (PID_KI * gIntegral) + (PID_KD * derivative);

  // Apply differential speed to left and right motors
  int16_t leftSpeed  = constrain((int16_t)(BASE_SPEED + correction), MIN_SPEED, MAX_SPEED);
  int16_t rightSpeed = constrain((int16_t)(BASE_SPEED - correction), MIN_SPEED, MAX_SPEED);

  driveMotors(leftSpeed, rightSpeed);

  if (ENABLE_SERIAL_DEBUG && (uint32_t)(millis() - gLastLogMs) >= TELEMETRY_MS) {
    gLastLogMs = millis();
    Serial.print(F("Err:"));
    Serial.print(error);
    Serial.print(F(" | Corr:"));
    Serial.print(correction, 1);
    Serial.print(F(" | L:"));
    Serial.print(leftSpeed);
    Serial.print(F(" | R:"));
    Serial.println(rightSpeed);
  }
}

void setupMotorPins() {
  pinMode(MOTOR_LEFT_ENA, OUTPUT);
  pinMode(MOTOR_LEFT_IN1, OUTPUT);
  pinMode(MOTOR_LEFT_IN2, OUTPUT);
  pinMode(MOTOR_RIGHT_ENB, OUTPUT);
  pinMode(MOTOR_RIGHT_IN3, OUTPUT);
  pinMode(MOTOR_RIGHT_IN4, OUTPUT);
}

void resetCalibrationDefaults() {
  for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
    gCal.minVal[i] = DEFAULT_SENSOR_MIN;
    gCal.maxVal[i] = DEFAULT_SENSOR_MAX;
  }
}

void loadCalibration() {
  uint16_t magic = 0;
  EEPROM.get(EEPROM_MAGIC_ADDR, magic);
  if (magic == EEPROM_MAGIC_KEY) {
    EEPROM.get(EEPROM_DATA_ADDR, gCal);
    // Sanity check loaded bounds
    bool valid = true;
    for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
      if (gCal.maxVal[i] <= gCal.minVal[i] + 50 || gCal.maxVal[i] > 1023) {
        valid = false;
        break;
      }
    }
    if (valid) {
      Serial.println(F("Loaded IR calibration data from EEPROM."));
      return;
    }
  }
  resetCalibrationDefaults();
  Serial.println(F("Using default IR sensor bounds (uncalibrated EEPROM)."));
}

void saveCalibration() {
  EEPROM.put(EEPROM_MAGIC_ADDR, EEPROM_MAGIC_KEY);
  EEPROM.put(EEPROM_DATA_ADDR, gCal);
  Serial.println(F("Calibration saved to EEPROM."));
}

void runCalibrationRoutine() {
  Serial.println(F("=== IR Calibration Started ==="));
  Serial.println(F("Sweep all 5 sensors across both line and background..."));

  for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
    gCal.minVal[i] = 1023;
    gCal.maxVal[i] = 0;
  }

  const uint32_t startMs = millis();
  while ((uint32_t)(millis() - startMs) < CALIBRATION_DURATION_MS) {
    digitalWrite(LED_STATUS_PIN, ((millis() / 120) % 2) == 0 ? HIGH : LOW);
    for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
      const uint16_t reading = (uint16_t)analogRead(SENSOR_PINS[i]);
      if (reading < gCal.minVal[i]) gCal.minVal[i] = reading;
      if (reading > gCal.maxVal[i]) gCal.maxVal[i] = reading;
    }
    delay(5);
  }
  digitalWrite(LED_STATUS_PIN, LOW);

  for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
    if (gCal.maxVal[i] <= gCal.minVal[i] + 50) {
      gCal.minVal[i] = DEFAULT_SENSOR_MIN;
      gCal.maxVal[i] = DEFAULT_SENSOR_MAX;
    }
    Serial.print(F("S"));
    Serial.print(i);
    Serial.print(F(" min="));
    Serial.print(gCal.minVal[i]);
    Serial.print(F(" max="));
    Serial.println(gCal.maxVal[i]);
  }

  saveCalibration();
  Serial.println(F("=== Calibration Complete ==="));
}

void readNormalizedSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
    const int32_t raw = analogRead(SENSOR_PINS[i]);
    const int32_t span = (int32_t)gCal.maxVal[i] - (int32_t)gCal.minVal[i];
    int32_t norm = (span > 0) ? ((raw - (int32_t)gCal.minVal[i]) * 1000L) / span : 0;
    norm = constrain(norm, 0, 1000);
    gNorm[i] = TRACK_IS_BLACK_LINE ? (uint16_t)norm : (uint16_t)(1000 - norm);
  }
}

bool computeLineError(int16_t& outError) {
  int32_t weightedSum = 0;
  int32_t totalValue = 0;
  bool anyActive = false;

  for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
    const uint16_t v = gNorm[i];
    if (v >= LINE_DETECT_THRESHOLD) {
      anyActive = true;
    }
    if (v > 80) {  // Ignore low ambient noise floor
      weightedSum += (int32_t)v * SENSOR_WEIGHTS[i];
      totalValue += (int32_t)v;
    }
  }

  if (!anyActive || totalValue == 0) {
    return false;
  }

  outError = (int16_t)(weightedSum / totalValue);
  return true;
}

void setMotorSpeed(uint8_t enaPin, uint8_t in1, uint8_t in2, int16_t speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(enaPin, (uint8_t)speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(enaPin, (uint8_t)(-speed));
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(enaPin, 0);
  }
}

void driveMotors(int16_t leftSpeed, int16_t rightSpeed) {
  setMotorSpeed(MOTOR_LEFT_ENA, MOTOR_LEFT_IN1, MOTOR_LEFT_IN2, leftSpeed);
  setMotorSpeed(MOTOR_RIGHT_ENB, MOTOR_RIGHT_IN3, MOTOR_RIGHT_IN4, rightSpeed);
}

void stopMotors() {
  driveMotors(0, 0);
}
