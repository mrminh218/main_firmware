#pragma once
#include <Arduino.h>
#include "config.h"
#include "motion_tb6612.h"
#include "sensors.h"

class LineFollowerController {
public:
  // Giữ public kp/ki/kd để tương thích nếu mã ngoài đọc trực tiếp
  float kp = 42.0f;
  float ki = 0.0f;
  float kd = 14.0f;

  void applyConfig(const BotConfig &cfg) {
    _cfg = cfg;
    kp = cfg.kp;
    ki = cfg.ki;
    kd = cfg.kd;
  }

  const BotConfig &getConfig() const {
    return _cfg;
  }

  void reset() {
    _lastError = 0.0f;
    _filteredD = 0.0f;
    _integral = 0.0f;
    _lastSearchDir = 1;
    _firstStep = true;
    _lastStepUs = micros();
    _obstacleStopped = false;
  }

  bool isObstacleStopped() const {
    return _obstacleStopped;
  }

  // Tra ve true neu dang chay binh thuong, false neu dung do vat can
  bool step(MotionModule &motion, SensorModule &sensors, float distanceCm) {
    return step(motion, sensors, distanceCm, _cfg);
  }

  bool step(MotionModule &motion, SensorModule &sensors, float distanceCm, const BotConfig &cfg) {
    applyConfig(cfg);
    motion.setSlewRate(cfg.slewStep);

    // 1. An toan vat can HC-SR04
    if (distanceCm > 0.0f && distanceCm < cfg.stopDistance) {
      motion.stopAll();
      _integral = 0.0f;
      _filteredD = 0.0f;
      _firstStep = true;
      _obstacleStopped = true;
      return false;
    }
    _obstacleStopped = false;

    // 2. Doc vi tri line lien tuc QTR-5RC (-2.0 .. +2.0)
    LineReading lr = sensors.readLine(cfg.lineBlack, cfg.lineThreshold);
    if (!lr.hasLine) {
      // Mat line: xoa tich phan va xoay theo huong lech cuoi cung
      _integral = 0.0f;
      _filteredD = 0.0f;
      _firstStep = true;

      int searchSpeed = constrain((int)cfg.turnSpeed, 0, 255);
      if (_lastSearchDir < 0) {
        motion.setTankSpeedSmooth(-searchSpeed, searchSpeed);
      } else {
        motion.setTankSpeedSmooth(searchSpeed, -searchSpeed);
      }
      return true;
    }

    // 3. Tinh dt thuc te (s)
    uint32_t nowUs = micros();
    float dtSec = 0.01f;
    if (!_firstStep) {
      dtSec = (float)(nowUs - _lastStepUs) * 1e-6f;
      if (dtSec < 0.001f) dtSec = 0.001f;
      else if (dtSec > 0.05f) dtSec = 0.05f;
    }
    _lastStepUs = nowUs;

    float error = lr.position;

    // 4. Tich phan co chong bao hoa (anti-windup) va xoa khi doi dau
    if (!_firstStep && ((error > 0.0f && _lastError < 0.0f) || (error < 0.0f && _lastError > 0.0f))) {
      _integral = 0.0f;
    }
    _integral += error * dtSec;
    if (_integral > _integralMax) _integral = _integralMax;
    else if (_integral < -_integralMax) _integral = -_integralMax;

    // 5. Dao ham loc EMA (chuan hoa theo chu ky 10 ms de giu he so kd truc quan)
    float rawD = 0.0f;
    if (!_firstStep) {
      float normDt = dtSec / 0.01f;
      rawD = (error - _lastError) / normDt;
    }
    _filteredD = (_dFilterAlpha * rawD) + ((1.0f - _dFilterAlpha) * _filteredD);

    _lastError = error;
    _firstStep = false;

    if (error < -0.15f) _lastSearchDir = -1;
    else if (error > 0.15f) _lastSearchDir = 1;

    float correction = (cfg.kp * error) + (cfg.ki * _integral) + (cfg.kd * _filteredD);

    int maxSpd = constrain((int)cfg.maxSpeed, 0, 255);
    int leftSpd = constrain((int)(cfg.baseSpeed + correction), -maxSpd, maxSpd);
    int rightSpd = constrain((int)(cfg.baseSpeed - correction), -maxSpd, maxSpd);
    motion.setTankSpeedSmooth(leftSpd, rightSpd);
    return true;
  }

private:
  BotConfig _cfg{};
  float _lastError = 0.0f;
  float _filteredD = 0.0f;
  float _integral = 0.0f;
  int _lastSearchDir = 1;
  bool _firstStep = true;
  bool _obstacleStopped = false;
  uint32_t _lastStepUs = 0;

  static constexpr float _dFilterAlpha = 0.35f;
  static constexpr float _integralMax = 1.5f;
};
