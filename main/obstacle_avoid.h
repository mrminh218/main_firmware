#pragma once
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "motion_tb6612.h"
#include "sensors.h"

class ObstacleAvoider {
public:
  enum AvoidState : uint8_t {
    AVOID_IDLE = 0,
    AVOID_STEP_SCAN,
    AVOID_BYPASS_OBSTACLE,
    AVOID_REJOIN_LINE,
    AVOID_ALIGN_ON_LINE
  };

  enum StepResult : uint8_t {
    RESULT_RUNNING = 0,
    RESULT_HANDOVER,
    RESULT_FAILED
  };

  void reset() {
    _state = AVOID_IDLE;
    _scanSub = SCAN_MOVE;
    _bypassSub = BYPASS_WALL;
    _scanCount = 0;
    _scanIdx = 0;
    _exitHits = 0;
    _lastBypassPingSequence = 0;
    _hasBypassPingSequence = false;
  }

  void start(MotionModule &motion, const BotConfig &cfg) {
    reset();
    motion.stopAll();
    buildScanAngles(cfg.scanStepDeg);
    _state = AVOID_STEP_SCAN;
    _scanSub = SCAN_MOVE;
    _stateStartMs = millis();
  }

  AvoidState getState() const {
    return _state;
  }

  const char *getStateName() const {
    switch (_state) {
      case AVOID_IDLE:            return "IDLE";
      case AVOID_STEP_SCAN:       return "STEP_SCAN";
      case AVOID_BYPASS_OBSTACLE: return "BYPASS";
      case AVOID_REJOIN_LINE:     return "REJOIN";
      case AVOID_ALIGN_ON_LINE:   return "ALIGN";
    }
    return "IDLE";
  }

  // Noi suy thoi gian quay (ms) cho goc angleDeg tai toc do speed tu duong cong hieu chuan 360 do
  static unsigned long estimatePivotMs(const BotConfig &cfg, int16_t speed, float angleDeg) {
    float absDeg = fabsf(angleDeg);
    if (absDeg < 1.0f) return 0;

    float msPerDeg = cfg.pivotMsPerDeg;
    if (cfg.turnCurveCount == 1) {
      const TurnCalPoint &p0 = cfg.turnCurve[0];
      float refSpd = (float)max((int)p0.speed, 40);
      float curSpd = (float)max((int)speed, 40);
      msPerDeg = p0.msPerDeg * (refSpd / curSpd);
    } else if (cfg.turnCurveCount >= 2) {
      const uint8_t n = cfg.turnCurveCount;
      if (speed <= cfg.turnCurve[0].speed) {
        float refSpd = (float)max((int)cfg.turnCurve[0].speed, 40);
        float curSpd = (float)max((int)speed, 40);
        msPerDeg = cfg.turnCurve[0].msPerDeg * (refSpd / curSpd);
      } else if (speed >= cfg.turnCurve[n - 1].speed) {
        float refSpd = (float)max((int)cfg.turnCurve[n - 1].speed, 40);
        float curSpd = (float)max((int)speed, 40);
        msPerDeg = cfg.turnCurve[n - 1].msPerDeg * (refSpd / curSpd);
      } else {
        for (uint8_t i = 0; i + 1 < n; i++) {
          if (speed >= cfg.turnCurve[i].speed && speed <= cfg.turnCurve[i + 1].speed) {
            float span = (float)(cfg.turnCurve[i + 1].speed - cfg.turnCurve[i].speed);
            float t = (span > 0.5f) ? ((float)(speed - cfg.turnCurve[i].speed) / span) : 0.0f;
            msPerDeg = cfg.turnCurve[i].msPerDeg + t * (cfg.turnCurve[i + 1].msPerDeg - cfg.turnCurve[i].msPerDeg);
            break;
          }
        }
      }
    }

    if (msPerDeg < 0.5f) msPerDeg = 0.5f;
    if (msPerDeg > 30.0f) msPerDeg = 30.0f;
    return (unsigned long)(msPerDeg * absDeg);
  }

  StepResult step(MotionModule &motion, SensorModule &sensors, const BotConfig &cfg) {
    unsigned long now = millis();

    switch (_state) {
      case AVOID_IDLE:
        return RESULT_HANDOVER;

      case AVOID_STEP_SCAN:
        return runStepScan(motion, sensors, cfg, now);

      case AVOID_BYPASS_OBSTACLE:
        return runBypass(motion, sensors, cfg, now);

      case AVOID_REJOIN_LINE:
        return runRejoin(motion, sensors, cfg, now);

      case AVOID_ALIGN_ON_LINE:
        return runAlign(motion, sensors, cfg, now);
    }
    return RESULT_FAILED;
  }

private:
  enum ScanSubState : uint8_t {
    SCAN_MOVE = 0,
    SCAN_SETTLE,
    SCAN_WAIT_PING,
    SCAN_PIVOT
  };

  enum BypassSubState : uint8_t {
    BYPASS_WALL = 0,
    BYPASS_CLEARANCE
  };

  static constexpr uint8_t MAX_SCAN_POINTS = 18;

  AvoidState _state = AVOID_IDLE;
  ScanSubState _scanSub = SCAN_MOVE;
  BypassSubState _bypassSub = BYPASS_WALL;

  int _scanAngles[MAX_SCAN_POINTS] = {0};
  float _scanDists[MAX_SCAN_POINTS] = {0.0f};
  uint8_t _scanCount = 0;
  uint8_t _scanIdx = 0;

  bool _bypassRight = true;
  uint8_t _exitHits = 0;
  uint32_t _lastBypassPingSequence = 0;
  bool _hasBypassPingSequence = false;

  unsigned long _stateStartMs = 0;
  unsigned long _phaseStartMs = 0;
  unsigned long _pivotDurMs = 0;

  void buildScanAngles(uint8_t stepDeg) {
    uint8_t step = (stepDeg >= 10 && stepDeg <= 30) ? stepDeg : 20;
    _scanCount = 0;
    for (int ang = 10; ang <= 170 && _scanCount < MAX_SCAN_POINTS; ang += step) {
      _scanAngles[_scanCount++] = ang;
    }
    if (_scanCount > 0 && _scanAngles[_scanCount - 1] != 170 && _scanCount < MAX_SCAN_POINTS) {
      _scanAngles[_scanCount++] = 170;
    }
  }

  StepResult runStepScan(MotionModule &motion, SensorModule &sensors, const BotConfig &cfg, unsigned long now) {
    if (_scanSub == SCAN_MOVE) {
      motion.stopAll();
      if (_scanIdx < _scanCount) {
        motion.setServoAngle(_scanAngles[_scanIdx]);
        _phaseStartMs = now;
        _scanSub = SCAN_SETTLE;
      } else {
        // Da quet xong toan bo cung 10..170 do -> tim sector rong nhat
        if (!planEscapeAndStartPivot(motion, cfg, now)) {
          motion.stopAll();
          motion.setServoAngle(90);
          reset();
          return RESULT_FAILED;
        }
        _scanSub = SCAN_PIVOT;
      }
    } else if (_scanSub == SCAN_SETTLE) {
      if (now - _phaseStartMs >= cfg.scanSettleMs) {
        sensors.requestFreshPing();
        _scanSub = SCAN_WAIT_PING;
      }
    } else if (_scanSub == SCAN_WAIT_PING) {
      float d = -1.0f;
      SensorModule::FreshPingStatus pingStatus = sensors.pollFreshPing(d);
      if (pingStatus == SensorModule::FRESH_PING_VALID) {
        _scanDists[_scanIdx] = d;
        _scanIdx++;
        _scanSub = SCAN_MOVE;
      } else if (pingStatus == SensorModule::FRESH_PING_FAILED) {
        Serial.println("[AVOID] Fresh ultrasonic ping failed; stopping safely.");
        motion.stopAll();
        motion.setServoAngle(90);
        reset();
        return RESULT_FAILED;
      }
    } else if (_scanSub == SCAN_PIVOT) {
      if (now - _phaseStartMs >= _pivotDurMs) {
        motion.stopAll();
        sensors.resetDistanceFilter();
        _state = AVOID_BYPASS_OBSTACLE;
        _bypassSub = BYPASS_WALL;
        _exitHits = 0;
        _stateStartMs = now;
        _phaseStartMs = now;
      }
    }
    return RESULT_RUNNING;
  }

  bool planEscapeAndStartPivot(MotionModule &motion, const BotConfig &cfg, unsigned long now) {
    int bestStart = -1;
    int bestEnd = -1;
    int bestLen = 0;
    float bestAvg = 0.0f;

    int curStart = -1;
    float curSum = 0.0f;

    for (int i = 0; i <= (int)_scanCount; i++) {
      bool open = (i < (int)_scanCount) && (_scanDists[i] > cfg.scanMinOpenCm);
      if (open) {
        if (curStart < 0) {
          curStart = i;
          curSum = 0.0f;
        }
        curSum += _scanDists[i];
      } else if (curStart >= 0) {
        int len = i - curStart;
        float avg = curSum / (float)len;
        if (len > bestLen || (len == bestLen && avg > bestAvg)) {
          bestLen = len;
          bestAvg = avg;
          bestStart = curStart;
          bestEnd = i - 1;
        }
        curStart = -1;
      }
    }

    if (bestLen == 0) {
      Serial.println("[AVOID] Khong tim thay khoang trong > scanMinOpenCm!");
      return false;
    }

    float thetaTarget = 0.5f * (float)(_scanAngles[bestStart] + _scanAngles[bestEnd]);
    _bypassRight = (thetaTarget < 90.0f);
    float turnAngle = fabsf(90.0f - thetaTarget);

    // Quay than xe ve huong thetaTarget va xoay servo vuong goc ve phia vat can
    int sideServo = _bypassRight ? 170 : 10;
    motion.setServoAngle(sideServo);

    int16_t pSpd = constrain(cfg.turnSpeed, SPEED_SLOW, 255);
    _pivotDurMs = estimatePivotMs(cfg, pSpd, turnAngle);
    _phaseStartMs = now;

    if (_pivotDurMs > 0) {
      if (_bypassRight) {
        motion.setTankSpeed(pSpd, -pSpd);   // Re phai tai cho
      } else {
        motion.setTankSpeed(-pSpd, pSpd);   // Re trai tai cho
      }
    }

    Serial.printf("[AVOID] theta=%.1f deg (%s), pivot=%lu ms, servo=%d\n",
                  thetaTarget, _bypassRight ? "RIGHT" : "LEFT", _pivotDurMs, sideServo);
    return true;
  }

  StepResult runBypass(MotionModule &motion, SensorModule &sensors, const BotConfig &cfg, unsigned long now) {
    if (now - _stateStartMs > 6500UL) {
      motion.stopAll();
      motion.setServoAngle(90);
      reset();
      return RESULT_FAILED;
    }

    int base = constrain((int)cfg.obsSpeed, SPEED_SLOW, 220);

    if (_bypassSub == BYPASS_WALL) {
      // Bo qua QTR-5RC trong khi bam hong vat can
      SensorModule::DistanceSample sideSample = sensors.readFilteredDistanceSample();
      float sideDist = sideSample.valid ? sideSample.cm : -1.0f;
      if (sideSample.valid &&
          (!_hasBypassPingSequence || sideSample.sequence != _lastBypassPingSequence)) {
        _hasBypassPingSequence = true;
        _lastBypassPingSequence = sideSample.sequence;
        if (sideDist > cfg.wallExitCm) {
          _exitHits++;
          if (_exitHits >= 2) {
            _bypassSub = BYPASS_CLEARANCE;
            _phaseStartMs = now;
            motion.setTankSpeed(base, base);
            return RESULT_RUNNING;
          }
        } else {
          _exitHits = 0;
        }
      } else if (!sideSample.valid) {
        _exitHits = 0;
      }

      int steer = 0;
      if (sideDist > 0.0f) {
        if (sideDist < cfg.wallMinCm) {
          // Qua gan vat can -> lai ra xa
          float err = cfg.wallMinCm - sideDist;
          steer = (int)(cfg.wallKp * err);
          steer = constrain(steer, 0, 70);
          // _bypassRight: vat can nam ben TRAI -> lai ra xa la re PHAI (+steer)
          if (!_bypassRight) steer = -steer;
        } else if (sideDist > cfg.wallMaxCm) {
          // Qua xa vat can -> lai sat vao
          float err = sideDist - cfg.wallMaxCm;
          steer = (int)(cfg.wallKp * err);
          steer = constrain(steer, 0, 70);
          // _bypassRight: vat can nam ben TRAI -> lai sat vao la re TRAI (-steer)
          steer = _bypassRight ? -steer : steer;
        }
      }

      int l = constrain(base + steer, 0, 255);
      int r = constrain(base - steer, 0, 255);
      motion.setTankSpeed(l, r);
    } else {
      // BYPASS_CLEARANCE: chay lo qua goc sau cua vat can
      motion.setTankSpeed(base, base);
      if (now - _phaseStartMs >= cfg.clearanceMs) {
        _state = AVOID_REJOIN_LINE;
        _stateStartMs = now;
      }
    }
    return RESULT_RUNNING;
  }

  StepResult runRejoin(MotionModule &motion, SensorModule &sensors, const BotConfig &cfg, unsigned long now) {
    if (now - _stateStartMs > 4500UL) {
      motion.stopAll();
      motion.setServoAngle(90);
      reset();
      return RESULT_FAILED;
    }

    int inner = constrain((int)cfg.arcInnerSpd, 0, 255);
    int outer = constrain((int)cfg.arcOuterSpd, SPEED_SLOW, 255);

    // _bypassRight -> line nam ben TRAI -> re vong cung TRAI
    if (_bypassRight) {
      motion.setTankSpeed(inner, outer);
    } else {
      motion.setTankSpeed(outer, inner);
    }

    // Kich hoat lai QTR-5RC va kiem tra 3 mat trong (s[1], s[2], s[3])
    LineReading lr = sensors.readLine(cfg.lineBlack, cfg.lineThreshold);
    for (uint8_t i = 1; i <= 3; i++) {
      uint16_t strength = cfg.lineBlack ? lr.s[i] : (uint16_t)(1000U - lr.s[i]);
      if (strength >= cfg.lineThreshold) {
        motion.setServoAngle(90);
        _state = AVOID_ALIGN_ON_LINE;
        _stateStartMs = now;
        return RESULT_RUNNING;
      }
    }
    return RESULT_RUNNING;
  }

  StepResult runAlign(MotionModule &motion, SensorModule &sensors, const BotConfig &cfg, unsigned long now) {
    motion.setServoAngle(90);

    int alignSpd = constrain((int)(cfg.turnSpeed * 0.85f), SPEED_SLOW, 180);
    // Quay nguoc nhe de can thang huong chay cua line
    if (_bypassRight) {
      motion.setTankSpeed(alignSpd, -alignSpd);
    } else {
      motion.setTankSpeed(-alignSpd, alignSpd);
    }

    LineReading lr = sensors.readLine(cfg.lineBlack, cfg.lineThreshold);
    uint16_t centerStrength = cfg.lineBlack ? lr.s[2] : (uint16_t)(1000U - lr.s[2]);

    if ((now - _stateStartMs) >= 60UL && centerStrength >= cfg.lineThreshold) {
      motion.stopAll();
      sensors.resetDistanceFilter();
      reset();
      return RESULT_HANDOVER;
    }

    if (now - _stateStartMs >= cfg.alignTimeoutMs) {
      motion.stopAll();
      sensors.resetDistanceFilter();
      reset();
      return RESULT_FAILED;
    }
    return RESULT_RUNNING;
  }
};
