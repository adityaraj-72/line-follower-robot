#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ------------------------------------------------------------
// 1. Hardware Pin Configuration (Arduino Uno + L298N + 5-IR Array)
// ------------------------------------------------------------
constexpr uint8_t NUM_SENSORS = 5;
constexpr uint8_t SENSOR_PINS[NUM_SENSORS] = {A0, A1, A2, A3, A4};
// Sensor weights from far-left (-2000) to far-right (+2000)
constexpr int16_t SENSOR_WEIGHTS[NUM_SENSORS] = {-2000, -1000, 0, 1000, 2000};

// L298N Dual H-Bridge Motor Driver pins
constexpr uint8_t MOTOR_LEFT_ENA  = 5;  // PWM pin (Timer0)
constexpr uint8_t MOTOR_LEFT_IN1  = 7;
constexpr uint8_t MOTOR_LEFT_IN2  = 8;

constexpr uint8_t MOTOR_RIGHT_ENB = 6;  // PWM pin (Timer0)
constexpr uint8_t MOTOR_RIGHT_IN3 = 9;
constexpr uint8_t MOTOR_RIGHT_IN4 = 10;

// Optional calibration button (active LOW with INPUT_PULLUP) & status LED
constexpr uint8_t BUTTON_CALIBRATE_PIN = 2;
constexpr uint8_t LED_STATUS_PIN       = LED_BUILTIN;

// ------------------------------------------------------------
// 2. Track & Calibration Settings
// ------------------------------------------------------------
// true  = dark/black tape line on light/white surface
// false = light/white line on dark/black surface
constexpr bool TRACK_IS_BLACK_LINE = true;

// EEPROM layout for persisting calibrated IR min/max values
constexpr uint16_t EEPROM_MAGIC_ADDR = 0;
constexpr uint16_t EEPROM_MAGIC_KEY  = 0x4C46;  // "LF"
constexpr uint16_t EEPROM_DATA_ADDR  = sizeof(uint16_t);

// Default fallback bounds if EEPROM has not been calibrated yet
constexpr uint16_t DEFAULT_SENSOR_MIN = 150;
constexpr uint16_t DEFAULT_SENSOR_MAX = 850;
constexpr uint16_t CALIBRATION_DURATION_MS = 6000;
constexpr uint16_t LINE_DETECT_THRESHOLD = 350;  // Normalized 0..1000 scale

// ------------------------------------------------------------
// 3. PID Controller & Motor PWM Limits
// ------------------------------------------------------------
constexpr float PID_KP = 0.065f;
constexpr float PID_KI = 0.0002f;
constexpr float PID_KD = 0.42f;
constexpr float INTEGRAL_CLAMP = 4000.0f;

constexpr int16_t BASE_SPEED = 145;      // Nominal cruising PWM (0..255)
constexpr int16_t MAX_SPEED  = 220;      // Hard PWM cap for safe cornering
constexpr int16_t MIN_SPEED  = -120;     // Allow reverse pivot on tight curves
constexpr int16_t RECOVERY_SPEED = 125;  // Spin speed when line is temporarily lost

// Non-blocking telemetry cadence
constexpr uint32_t CONTROL_LOOP_US = 5000;   // 200 Hz control loop
constexpr uint32_t TELEMETRY_MS    = 250;    // 4 Hz Serial debug printout
constexpr bool ENABLE_SERIAL_DEBUG = true;

#endif  // CONFIG_H
