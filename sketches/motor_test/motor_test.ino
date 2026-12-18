/*
 * L298N Motor Driver & Direction Verification Sketch
 * Author : Aditya Raj (NIT Patna)
 *
 * Cycles through Forward, Stop, Reverse, Pivot Left, Pivot Right, and PWM Ramp
 * so you can verify motor polarity and wiring before running PID tracking.
 */

#include <Arduino.h>

constexpr uint8_t ENA = 5;
constexpr uint8_t IN1 = 7;
constexpr uint8_t IN2 = 8;
constexpr uint8_t ENB = 6;
constexpr uint8_t IN3 = 9;
constexpr uint8_t IN4 = 10;

void setMotor(uint8_t enPin, uint8_t p1, uint8_t p2, int16_t speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(p1, HIGH);
    digitalWrite(p2, LOW);
    analogWrite(enPin, (uint8_t)speed);
  } else if (speed < 0) {
    digitalWrite(p1, LOW);
    digitalWrite(p2, HIGH);
    analogWrite(enPin, (uint8_t)(-speed));
  } else {
    digitalWrite(p1, LOW);
    digitalWrite(p2, LOW);
    analogWrite(enPin, 0);
  }
}

void drive(int16_t leftSpeed, int16_t rightSpeed) {
  setMotor(ENA, IN1, IN2, leftSpeed);
  setMotor(ENB, IN3, IN4, rightSpeed);
}

void setup() {
  Serial.begin(115200);
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  drive(0, 0);
  Serial.println(F("L298N Motor Test Ready (place robot on blocks!)."));
  delay(1500);
}

void loop() {
  Serial.println(F("Forward (150, 150)"));
  drive(150, 150);
  delay(1200);

  Serial.println(F("Stop"));
  drive(0, 0);
  delay(600);

  Serial.println(F("Reverse (-150, -150)"));
  drive(-150, -150);
  delay(1200);

  Serial.println(F("Pivot Left (-140, 140)"));
  drive(-140, 140);
  delay(900);

  Serial.println(F("Pivot Right (140, -140)"));
  drive(140, -140);
  delay(900);

  Serial.println(F("PWM Ramp Up (80 -> 220)"));
  for (int16_t pwm = 80; pwm <= 220; pwm += 10) {
    drive(pwm, pwm);
    delay(120);
  }

  Serial.println(F("Stop (cycle complete)\n"));
  drive(0, 0);
  delay(2000);
}
