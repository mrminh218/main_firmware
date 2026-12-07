#pragma once
#include <Arduino.h>
#include <ESP32Servo.h>
#include "config.h"

class MotionModule {
public:
  void begin() {
    pinMode(AIN1_PIN, OUTPUT);
    pinMode(AIN2_PIN, OUTPUT);
    pinMode(BIN1_PIN, OUTPUT);
    pinMode(BIN2_PIN, OUTPUT);

#if STBY_PIN >= 0
    pinMode(STBY_PIN, OUTPUT);
    digitalWrite(STBY_PIN, HIGH);
#endif

    // Gan PWM cho TB6612FNG truoc (LEDC timer 0, 20 kHz, 8-bit)
    attachPwmPin(PWMA_PIN);
    attachPwmPin(PWMB_PIN);
    stopAll();

    // Tren ESP32-S3, ESP32Servo uu tien MCPWM va chi du phong LEDC timer 2, 3
    // -> khong bao gio xung dot voi timer 0 cua PWMA/PWMB
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);
    _servo.setPeriodHertz(50);
    _servo.attach(SERVO_PIN, 500, 2400);
    setServoAngle(90);
  }

  void setStandbyDriver(bool active) {
#if STBY_PIN >= 0
    digitalWrite(STBY_PIN, active ? HIGH : LOW);
#else
    (void)active;
#endif
  }

  void setSlewRate(uint8_t maxDeltaPerStep) {
    _slewStep = maxDeltaPerStep;
  }

  void setMotorMapping(bool invertA, bool invertB, bool swapAB) {
    _invertA = invertA;
    _invertB = invertB;
    _swapAB = swapAB;
  }

  // Ngat khan cap ngay lap tuc (bo qua slew-rate limiter)
  void stopAll() {
    _curLeft = 0;
    _curRight = 0;
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, LOW);
    digitalWrite(BIN1_PIN, LOW);
    digitalWrite(BIN2_PIN, LOW);
    writePwmPin(PWMA_PIN, 0);
    writePwmPin(PWMB_PIN, 0);
  }

  // Kenh A (motor trai)
  void driveMotorA(int dir, uint8_t speed) {
    setStandbyDriver(true);
    int d = _invertA ? -dir : dir;
    if (d > 0) {
      digitalWrite(AIN1_PIN, HIGH);
      digitalWrite(AIN2_PIN, LOW);
      writePwmPin(PWMA_PIN, speed);
    } else if (d < 0) {
      digitalWrite(AIN1_PIN, LOW);
      digitalWrite(AIN2_PIN, HIGH);
      writePwmPin(PWMA_PIN, speed);
    } else {
      digitalWrite(AIN1_PIN, LOW);
      digitalWrite(AIN2_PIN, LOW);
      writePwmPin(PWMA_PIN, 0);
    }
  }

  // Kenh B (motor phai)
  void driveMotorB(int dir, uint8_t speed) {
    setStandbyDriver(true);
    int d = _invertB ? -dir : dir;
    if (d > 0) {
      digitalWrite(BIN1_PIN, HIGH);
      digitalWrite(BIN2_PIN, LOW);
      writePwmPin(PWMB_PIN, speed);
    } else if (d < 0) {
      digitalWrite(BIN1_PIN, LOW);
      digitalWrite(BIN2_PIN, HIGH);
      writePwmPin(PWMB_PIN, speed);
    } else {
      digitalWrite(BIN1_PIN, LOW);
      digitalWrite(BIN2_PIN, LOW);
      writePwmPin(PWMB_PIN, 0);
    }
  }

  // Dieu khien vi sai truc tiep (-255..255)
  void setTankSpeed(int leftSpeed, int rightSpeed) {
    leftSpeed = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);
    _curLeft = leftSpeed;
    _curRight = rightSpeed;
    applyOutputs(leftSpeed, rightSpeed);
  }

  // Dieu khien vi sai co gioi han gia toc (slew-rate) giam truot banh
  void setTankSpeedSmooth(int targetLeft, int targetRight) {
    targetLeft = constrain(targetLeft, -255, 255);
    targetRight = constrain(targetRight, -255, 255);

    if (_slewStep == 0) {
      setTankSpeed(targetLeft, targetRight);
      return;
    }

    _curLeft = stepToward(_curLeft, targetLeft, _slewStep);
    _curRight = stepToward(_curRight, targetRight, _slewStep);
    applyOutputs(_curLeft, _curRight);
  }

  void setServoAngle(int angle) {
    angle = constrain(angle, 0, 180);
    _servoAngle = angle;
    _servo.write(angle);
  }

  int getServoAngle() const { return _servoAngle; }
  int getCurrentLeft() const { return _curLeft; }
  int getCurrentRight() const { return _curRight; }

private:
  Servo _servo;
  int _servoAngle = 90;
  int _curLeft = 0;
  int _curRight = 0;
  uint8_t _slewStep = 0;
  bool _invertA = false;
  bool _invertB = false;
  bool _swapAB = false;

  static int stepToward(int current, int target, uint8_t maxDelta) {
    int diff = target - current;
    if (diff > (int)maxDelta) return current + maxDelta;
    if (diff < -(int)maxDelta) return current - maxDelta;
    return target;
  }

  void applyOutputs(int leftSpeed, int rightSpeed) {
    int outA = _swapAB ? rightSpeed : leftSpeed;
    int outB = _swapAB ? leftSpeed : rightSpeed;

    if (outA > 0) driveMotorA(1, (uint8_t)outA);
    else if (outA < 0) driveMotorA(-1, (uint8_t)(-outA));
    else driveMotorA(0, 0);

    if (outB > 0) driveMotorB(1, (uint8_t)outB);
    else if (outB < 0) driveMotorB(-1, (uint8_t)(-outB));
    else driveMotorB(0, 0);
  }

  void attachPwmPin(uint8_t pin) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(pin, 20000, 8);
#else
    pinMode(pin, OUTPUT);
#endif
  }

  void writePwmPin(uint8_t pin, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(pin, duty);
#else
    analogWrite(pin, duty);
#endif
  }
};
