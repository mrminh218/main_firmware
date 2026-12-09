#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <QTRSensors.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include "config.h"

namespace sensor_detail {
inline portMUX_TYPE echoMux = portMUX_INITIALIZER_UNLOCKED;
inline volatile int64_t echoStartUs = 0;
inline volatile bool echoActive = false;
inline volatile uint32_t lastEchoDurUs = 0;
inline volatile int64_t lastEchoStampUs = 0;
inline volatile bool freshPingRequested = false;
inline volatile bool freshPingDone = false;
inline volatile bool freshPingValid = false;
inline volatile float freshPingCm = -1.0f;
inline volatile uint32_t pingSeq = 0;
}

static void IRAM_ATTR hcsr04EchoIsr() {
  int64_t nowUs = esp_timer_get_time();
  int level = gpio_get_level((gpio_num_t)ECHO_PIN);
  portENTER_CRITICAL_ISR(&sensor_detail::echoMux);
  if (level == 1) {
    sensor_detail::echoStartUs = nowUs;
    sensor_detail::echoActive = true;
  } else if (sensor_detail::echoActive) {
    int64_t dur = nowUs - sensor_detail::echoStartUs;
    sensor_detail::echoActive = false;
    if (dur >= 100 && dur <= 25000) {
      sensor_detail::lastEchoDurUs = (uint32_t)dur;
      sensor_detail::lastEchoStampUs = nowUs;
      sensor_detail::pingSeq = sensor_detail::pingSeq + 1U;
    }
  }
  portEXIT_CRITICAL_ISR(&sensor_detail::echoMux);
}

class SensorModule {
public:
  struct DistanceSample {
    float cm;
    uint32_t sequence;
    bool valid;
  };

  enum FreshPingStatus : uint8_t {
    FRESH_PING_PENDING = 0,
    FRESH_PING_VALID,
    FRESH_PING_FAILED
  };

  // Tuong thich nguoc: true = line den tren nen trang, false = line trang tren nen den
  bool lineActiveHigh = true;
  bool reverseSensorOrder = false;

  LineReading getLastLineReading() const {
    return _lastLineReading;
  }

  void begin() {
    // 1. Cau hinh QTR-5RC (emitter noi thang 3V3/5V tren phan cung)
    const uint8_t qtrPins[5] = {S1_PIN, S2_PIN, S3_PIN, S4_PIN, S5_PIN};
    _qtr.setTypeRC();
    _qtr.setSensorPins(qtrPins, 5);
    _qtr.setTimeout(QTR_TIMEOUT_US);
#if QTR_EMITTER_PIN >= 0
    _qtr.setEmitterPin(QTR_EMITTER_PIN);
#endif

    // Cap phat bo nho calibrationOn noi bo truoc khi khoi phuc tu NVS
    _qtr.calibrate();
    if (!loadCalibrationFromNvs()) {
      applyFallbackCalibration();
      Serial.println("[QTR] Chua co du lieu NVS hop le, dung nguong tam thoi (can hieu chuan).");
    } else {
      Serial.println("[QTR] Da nap du lieu hieu chuan tu NVS.");
    }

    // 2. Cau hinh HC-SR04 non-blocking (ngat ngoai + task Core 0)
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    digitalWrite(TRIG_PIN, LOW);

    if (_ultrasonicTaskHandle == nullptr) {
      xTaskCreatePinnedToCore(
        ultrasonicTaskEntry,
        "hcsr04_task",
        2048,
        this,
        1,
        &_ultrasonicTaskHandle,
        0 // Core 0: tach biet voi Core 1 PID loop va QTR noInterrupts()
      );
    }
  }

  void setSensorType(LineSensorType type) {
    _sensorType = type;
  }

  LineSensorType getSensorType() const {
    return _sensorType;
  }

  // Bat dau phien hieu chuan moi (xoa min/max cu truoc khi quet)
  void beginCalibration() {
    _qtr.resetCalibration();
    _hasValidCalibration = false;
  }

  // Goi lap lai moi ~10 ms trong MODE_CALIBRATION
  void calibrateStep() {
    _qtr.calibrate();
  }

  // Ket thuc phien hieu chuan: kiem tra tuong phan va luu vao NVS
  bool finishCalibrationAndSave() {
    if (!_qtr.calibrationOn.initialized ||
        _qtr.calibrationOn.minimum == nullptr ||
        _qtr.calibrationOn.maximum == nullptr) {
      applyFallbackCalibration();
      return false;
    }

    uint8_t validChannels = 0;
    for (uint8_t i = 0; i < 5; i++) {
      uint16_t mn = _qtr.calibrationOn.minimum[i];
      uint16_t mx = _qtr.calibrationOn.maximum[i];
      if (mx > mn && (mx - mn) >= 40U && mx <= QTR_TIMEOUT_US) {
        validChannels++;
      } else {
        // Neu 1 mat chua quet qua ca 2 mau, dat khoang an toan tranh chia 0
        _qtr.calibrationOn.minimum[i] = 150;
        _qtr.calibrationOn.maximum[i] = 2000;
      }
    }

    _hasValidCalibration = (validChannels >= 3);
    if (_hasValidCalibration) {
      return saveCalibrationToNvs();
    }
    return false;
  }

  bool saveCalibrationToNvs() {
    if (!_qtr.calibrationOn.initialized) return false;
    Preferences prefs;
    if (!prefs.begin(NVS_QTR_NAMESPACE, false)) {
      return false;
    }
    prefs.putUInt("magic", NVS_QTR_MAGIC);
    prefs.putBytes("min", _qtr.calibrationOn.minimum, sizeof(uint16_t) * 5);
    prefs.putBytes("max", _qtr.calibrationOn.maximum, sizeof(uint16_t) * 5);
    prefs.end();
    _hasValidCalibration = true;
    Serial.println("[QTR] Da luu hieu chuan QTR-5RC vao NVS.");
    return true;
  }

  bool loadCalibrationFromNvs() {
    if (!_qtr.calibrationOn.initialized) return false;
    Preferences prefs;
    if (!prefs.begin(NVS_QTR_NAMESPACE, true)) {
      return false;
    }
    uint32_t magic = prefs.getUInt("magic", 0);
    if (magic != NVS_QTR_MAGIC) {
      prefs.end();
      return false;
    }

    uint16_t mins[5] = {0};
    uint16_t maxs[5] = {0};
    size_t minLen = prefs.getBytes("min", mins, sizeof(mins));
    size_t maxLen = prefs.getBytes("max", maxs, sizeof(maxs));
    prefs.end();

    if (minLen != sizeof(mins) || maxLen != sizeof(maxs)) {
      return false;
    }

    for (uint8_t i = 0; i < 5; i++) {
      if (mins[i] >= maxs[i] || maxs[i] > QTR_TIMEOUT_US) {
        return false;
      }
    }

    for (uint8_t i = 0; i < 5; i++) {
      _qtr.calibrationOn.minimum[i] = mins[i];
      _qtr.calibrationOn.maximum[i] = maxs[i];
    }
    _hasValidCalibration = true;
    return true;
  }

  bool hasValidCalibration() const {
    return _hasValidCalibration;
  }

  void getCalibrationBounds(uint16_t outMin[5], uint16_t outMax[5]) const {
    for (uint8_t i = 0; i < 5; i++) {
      if (_qtr.calibrationOn.initialized && _qtr.calibrationOn.minimum && _qtr.calibrationOn.maximum) {
        outMin[i] = _qtr.calibrationOn.minimum[i];
        outMax[i] = _qtr.calibrationOn.maximum[i];
      } else {
        outMin[i] = 0;
        outMax[i] = QTR_TIMEOUT_US;
      }
    }
  }

  // Doc line lien tuc QTR-5RC (0..4000 -> -2.0 .. +2.0)
  LineReading readLine(bool blackLine = true, uint16_t threshold = 200) {
    if (_sensorType == LineSensorType::ANALOG_STUB) {
      _lastLineReading = readLineAnalogStub(blackLine, threshold);
      return _lastLineReading;
    }

    LineReading out{};
    uint16_t rawPos = blackLine ? _qtr.readLineBlack(out.s)
                                : _qtr.readLineWhite(out.s);

    out.position = ((float)rawPos - 2000.0f) / 1000.0f;
    if (reverseSensorOrder) {
      uint16_t t0 = out.s[0]; out.s[0] = out.s[4]; out.s[4] = t0;
      uint16_t t1 = out.s[1]; out.s[1] = out.s[3]; out.s[3] = t1;
      out.position = -out.position;
    }
    out.hasLine = false;

    for (uint8_t i = 0; i < 5; i++) {
      // readLineWhite giu out.s[i] dang 0=trang..1000=den va dao ben trong khi tinh rawPos
      uint16_t lineStrength = blackLine ? out.s[i] : (uint16_t)(1000U - out.s[i]);
      if (lineStrength >= threshold) {
        out.hasLine = true;
        break;
      }
    }
    _lastLineReading = out;
    return _lastLineReading;
  }

  // Wrapper giu tuong thich ten ham cu
  LineReading readLine5Digital() {
    return readLine(lineActiveHigh, 200);
  }

  // Doc khoang cach sieu am tuc thoi (non-blocking, lay mau tu ngat ECHO tren Core 0)
  DistanceSample readDistanceSample() {
    uint32_t durUs = 0;
    int64_t stampUs = 0;
    uint32_t sequence = 0;

    portENTER_CRITICAL(&sensor_detail::echoMux);
    durUs = sensor_detail::lastEchoDurUs;
    stampUs = sensor_detail::lastEchoStampUs;
    sequence = sensor_detail::pingSeq;
    portEXIT_CRITICAL(&sensor_detail::echoMux);

    if (stampUs == 0 || (esp_timer_get_time() - stampUs) > 250000LL || durUs == 0) {
      return {-1.0f, sequence, false};
    }

    float cm = (durUs * 0.0343f) / 2.0f;
    return {cm, sequence, cm > 1.5f && cm <= 250.0f};
  }

  float readDistanceCm() {
    DistanceSample sample = readDistanceSample();
    return sample.valid ? sample.cm : -1.0f;
  }

  // Loc nhieu trung vi 3 mau cho LINE_FOLLOW / BYPASS_OBSTACLE (bo qua 0 hoac xung nhieu)
  DistanceSample readFilteredDistanceSample() {
    DistanceSample sample = readDistanceSample();
    if (!sample.valid) {
      return sample;
    }

    if (!_hasFilteredSequence || sample.sequence != _lastFilteredSequence) {
      _distHist[_distHistIdx] = sample.cm;
      _distHistIdx = (_distHistIdx + 1) % 3;
      if (_distHistCount < 3) _distHistCount++;
      _lastFilteredSequence = sample.sequence;
      _hasFilteredSequence = true;
    }

    if (_distHistCount < 3) return {_distHist[(_distHistIdx + 2) % 3], sample.sequence, true};

    float a = _distHist[0], b = _distHist[1], c = _distHist[2];
    if ((a <= b && b <= c) || (c <= b && b <= a)) return {b, sample.sequence, true};
    if ((b <= a && a <= c) || (c <= a && a <= b)) return {a, sample.sequence, true};
    return {c, sample.sequence, true};
  }

  float readFilteredDistanceCm() {
    DistanceSample sample = readFilteredDistanceSample();
    return sample.valid ? sample.cm : -1.0f;
  }

  void resetDistanceFilter() {
    _distHistCount = 0;
    _distHistIdx = 0;
    _hasFilteredSequence = false;
  }

  // Yeu cau 1 lan do moi dong bo sau khi servo dung on dinh (dung cho STEP_SCAN)
  void requestFreshPing() {
    portENTER_CRITICAL(&sensor_detail::echoMux);
    sensor_detail::freshPingDone = false;
    sensor_detail::freshPingValid = false;
    sensor_detail::freshPingCm = -1.0f;
    sensor_detail::freshPingRequested = true;
    _freshPingStartMs = millis();
    portEXIT_CRITICAL(&sensor_detail::echoMux);
    if (_ultrasonicTaskHandle != nullptr) {
      xTaskNotifyGive(_ultrasonicTaskHandle);
    }
  }

  FreshPingStatus pollFreshPing(float &outCm) {
    bool done = false;
    bool valid = false;
    float val = -1.0f;
    portENTER_CRITICAL(&sensor_detail::echoMux);
    done = sensor_detail::freshPingDone;
    valid = sensor_detail::freshPingValid;
    val = sensor_detail::freshPingCm;
    if (!done && (millis() - _freshPingStartMs) >= 100UL) {
      sensor_detail::freshPingRequested = false;
      sensor_detail::freshPingDone = true;
      sensor_detail::freshPingValid = false;
      done = true;
      valid = false;
    }
    portEXIT_CRITICAL(&sensor_detail::echoMux);

    if (!done) return FRESH_PING_PENDING;
    if (!valid || val <= 1.5f || val > 250.0f) return FRESH_PING_FAILED;
    outCm = val;
    return FRESH_PING_VALID;
  }

  // Khung du phong cho cam bien line analog trong tuong lai
  void calibrateAnalogStub() {
    // TODO: Doc ADC da kenh (analogRead), luu min/max tung mat vao NVS
  }

  LineReading readLineAnalogStub(bool blackLine, uint16_t threshold) {
    (void)blackLine;
    (void)threshold;
    LineReading out{};
    out.position = 0.0f;
    out.hasLine = false;
    return out;
  }

private:
  static constexpr const char *NVS_QTR_NAMESPACE = "qtr_cal";
  static constexpr uint32_t NVS_QTR_MAGIC = 0x51545235UL; // "QTR5"

  QTRSensors _qtr;
  LineSensorType _sensorType = LineSensorType::QTR_RC;
  bool _hasValidCalibration = false;
  LineReading _lastLineReading{};

  TaskHandle_t _ultrasonicTaskHandle = nullptr;
  float _distHist[3] = {0.0f, 0.0f, 0.0f};
  uint8_t _distHistIdx = 0;
  uint8_t _distHistCount = 0;
  uint32_t _lastFilteredSequence = 0;
  bool _hasFilteredSequence = false;
  unsigned long _freshPingStartMs = 0;

  void applyFallbackCalibration() {
    _hasValidCalibration = false;
    if (!_qtr.calibrationOn.initialized) return;
    for (uint8_t i = 0; i < 5; i++) {
      _qtr.calibrationOn.minimum[i] = 150;
      _qtr.calibrationOn.maximum[i] = 2000;
    }
  }

  static void ultrasonicTaskEntry(void *arg) {
    (void)arg;
    // Gan ngat tren Core 0 de khong bi chan boi QTR noInterrupts() tren Core 1
    attachInterrupt(digitalPinToInterrupt(ECHO_PIN), hcsr04EchoIsr, CHANGE);
    int64_t lastTriggerUs = 0;

    for (;;) {
      bool isFresh = false;
      uint32_t seqBefore = 0;
      bool shouldTrigger = false;
      bool echoActive = false;
      int64_t nowUs = esp_timer_get_time();

      portENTER_CRITICAL(&sensor_detail::echoMux);
      if (sensor_detail::echoActive && (esp_timer_get_time() - sensor_detail::echoStartUs) > 30000LL) {
        sensor_detail::echoActive = false;
      }
      isFresh = sensor_detail::freshPingRequested;
      echoActive = sensor_detail::echoActive;
      seqBefore = sensor_detail::pingSeq;
      shouldTrigger = !echoActive &&
        (lastTriggerUs == 0 || (nowUs - lastTriggerUs) >= 60000LL);
      portEXIT_CRITICAL(&sensor_detail::echoMux);

      if (!shouldTrigger) {
        if (isFresh) {
          vTaskDelay(pdMS_TO_TICKS(1));
        } else {
          ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(60));
        }
        continue;
      }

      digitalWrite(TRIG_PIN, LOW);
      delayMicroseconds(2);
      digitalWrite(TRIG_PIN, HIGH);
      delayMicroseconds(10);
      digitalWrite(TRIG_PIN, LOW);
      lastTriggerUs = esp_timer_get_time();

      if (isFresh) {
        // Cho toi da 26 ms de bat echo cho STEP_SCAN
        vTaskDelay(pdMS_TO_TICKS(26));
        portENTER_CRITICAL(&sensor_detail::echoMux);
        if (sensor_detail::freshPingRequested &&
            sensor_detail::pingSeq != seqBefore &&
            sensor_detail::lastEchoDurUs > 0) {
          sensor_detail::freshPingCm = (sensor_detail::lastEchoDurUs * 0.0343f) / 2.0f;
          sensor_detail::freshPingValid =
            sensor_detail::freshPingCm > 1.5f && sensor_detail::freshPingCm <= 250.0f;
        } else if (sensor_detail::freshPingRequested) {
          sensor_detail::freshPingCm = -1.0f;
          sensor_detail::freshPingValid = false;
        }
        if (sensor_detail::freshPingRequested) {
          sensor_detail::freshPingRequested = false;
          sensor_detail::freshPingDone = true;
        }
        portEXIT_CRITICAL(&sensor_detail::echoMux);
      } else {
        // Doi 60 ms hoac danh thuc ngay neu co requestFreshPing()
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(60));
      }
    }
  }
};
