#pragma once
#include <Arduino.h>
#include "config.h"

class UiModule {
public:
  enum ButtonEvent : uint8_t {
    BTN_NONE = 0,
    BTN_SHORT_PRESS,
    BTN_LONG_PRESS,
    BTN_DOUBLE_PRESS
  };

  void begin() {
    pinMode(BTN_MODE_PIN, INPUT_PULLUP);
    writeRgb(0, 0, 0);
  }

  // Mau LED tich hop theo che do (muc RGB_BRIGHTNESS ~40 de do choi)
  // - STANDBY: Vang (R=40, G=34, B=0)
  // - LINE_FOLLOW: Xanh la (R=0, G=40, B=0)
  // - DEBUG: Xanh duong (R=0, G=0, B=40)
  // - CALIBRATION: Tim nhap nhay (R=34, G=0, B=34)
  void showModeColor(SystemMode mode) {
    _currentMode = mode;
    switch (mode) {
      case MODE_STANDBY:
        writeRgb(RGB_BRIGHTNESS, (uint8_t)(RGB_BRIGHTNESS * 0.85f), 0);
        break;
      case MODE_LINE_FOLLOW:
        writeRgb(0, RGB_BRIGHTNESS, 0);
        break;
      case MODE_DEBUG:
        writeRgb(0, 0, RGB_BRIGHTNESS);
        break;
      case MODE_CALIBRATION:
        _lastPulseMs = 0; // Cap nhat ngay khi goi update()
        writeRgb((uint8_t)(RGB_BRIGHTNESS * 0.85f), 0, (uint8_t)(RGB_BRIGHTNESS * 0.85f));
        break;
    }
  }

  // Goi trong loop() de tao hieu ung tim nhip tho (non-blocking) khi hieu chuan
  void update() {
    if (_currentMode != MODE_CALIBRATION) return;
    unsigned long now = millis();
    if (now - _lastPulseMs < 35) return;
    _lastPulseMs = now;

    // Song tam giac chu ky ~700 ms trong khoang [8 .. RGB_BRIGHTNESS]
    uint16_t phase = (uint16_t)((now % 700UL) * 2U);
    uint16_t tri = (phase <= 700U) ? phase : (1400U - phase);
    uint8_t level = (uint8_t)(8U + (tri * (uint16_t)(RGB_BRIGHTNESS - 8U)) / 700U);
    writeRgb(level, 0, level);
  }

  void turnOffLed() {
    writeRgb(0, 0, 0);
  }

  // Phan biet nhan don, nhan dup (~350ms) va nhan giu (~900ms) khong xung dot.
  // Khi allowDoubleClick = false (vi du dang chay LINE_FOLLOW), nha nut phat BTN_SHORT_PRESS ngay.
  ButtonEvent pollButton(bool allowDoubleClick = true) {
    bool rawPressed = (digitalRead(BTN_MODE_PIN) == LOW);
    unsigned long now = millis();

    if (rawPressed != _lastRawState) {
      _lastDebounceMs = now;
      _lastRawState = rawPressed;
    }

    if ((now - _lastDebounceMs) > _debounceDelayMs) {
      if (rawPressed && !_isPressed) {
        _isPressed = true;
        _pressStartMs = now;
        _longTriggered = false;
      } else if (rawPressed && _isPressed && !_longTriggered) {
        if ((now - _pressStartMs) >= _longPressMs) {
          _longTriggered = true;
          _waitingSecondClick = false;
          return BTN_LONG_PRESS;
        }
      } else if (!rawPressed && _isPressed) {
        _isPressed = false;
        if (!_longTriggered) {
          if (!allowDoubleClick) {
            _waitingSecondClick = false;
            return BTN_SHORT_PRESS;
          }
          if (_waitingSecondClick && (now - _lastReleaseMs) <= _doubleClickMs) {
            _waitingSecondClick = false;
            return BTN_DOUBLE_PRESS;
          }
          _waitingSecondClick = true;
          _lastReleaseMs = now;
        }
      }
    }

    // Het cua so doi click thu 2 -> xac nhan nhan don
    if (_waitingSecondClick && !_isPressed && (now - _lastReleaseMs) > _doubleClickMs) {
      _waitingSecondClick = false;
      return BTN_SHORT_PRESS;
    }

    return BTN_NONE;
  }

  void resetButtonState() {
    _waitingSecondClick = false;
    _longTriggered = false;
  }

private:
  SystemMode _currentMode = MODE_STANDBY;
  unsigned long _lastPulseMs = 0;

  bool _lastRawState = false;
  bool _isPressed = false;
  bool _longTriggered = false;
  bool _waitingSecondClick = false;
  unsigned long _lastDebounceMs = 0;
  unsigned long _pressStartMs = 0;
  unsigned long _lastReleaseMs = 0;

  const unsigned long _debounceDelayMs = 35;
  const unsigned long _longPressMs = 900;
  const unsigned long _doubleClickMs = 350;

  static void writeRgb(uint8_t r, uint8_t g, uint8_t b) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    neopixelWrite(RGB_PIN, r, g, b);
#pragma GCC diagnostic pop
  }
};
