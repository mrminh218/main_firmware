---
name: line-follower-upgrade
description: Implementation patterns for migrating digital 5-channel sensors to QTR-5RC, implementing persistent NVS calibration, on-demand Wi-Fi SoftAP + Web UI lifecycle management (radio shutdown outside DEBUG mode), and zero-reflash tuning on ESP32-S3.
---

## 1. Non-Invasive Hardware & Architecture Strategy
- **Pinout Preservation:** Reuse the existing 5 sensor GPIOs (`S1=4, S2=5, S3=6, S4=7, S5=8`) directly for the Pololu QTR-5RC array. Because QTR-5RC measures capacitor discharge timing via digital I/O toggling, no analog ADC pin rerouting is required.
- **Hardwired Emitter (`LEDON`):** Tie the QTR-5RC `EMITTER` pin directly to `3.3V`/`5V` (keep `QTRSensors::setEmitterPin()` unused). Since calibration requires full IR illumination across both line and background surfaces, dynamic emitter switching adds unnecessary GPIO wiring without benefiting calibration accuracy.
- **Interface Stability (`LineReading` Contract):** Keep the `LineReading` struct signature intact inside `config.h` and `sensors.h` so `main.ino` and `line_follower.h` require minimal structural refactoring:
  - Map QTR-5RC continuous output (`0..4000`, center `2000`) to the existing normalized range `[-2.0f, +2.0f]` via `position = (rawPos - 2000.0f) / 1000.0f`.
  - Populate `s[0..4]` with calibrated `0..1000` reflectance values (replacing binary `0/1`) and derive `hasLine` by checking if any channel exceeds a configurable reflectance threshold (e.g., `> 200`).
- **Library Integration:** Add `pololu/QTRSensors` (and `ESPAsyncWebServer` + `AsyncTCP` or built-in `WebServer`) to `platformio.ini` / Arduino Library Manager and configure `QTRSensors::setTypeRC()` with a `2500 us` timeout.

## 2. QTR-5RC Calibration & NVS Persistence
- **Dual-Trigger Calibration (`MODE_CALIBRATION`):**
  - **Hardware Trigger:** Double-click the onboard mode button (`BTN_MODE_PIN`, GPIO 14) while in `MODE_STANDBY`.
  - **Software Trigger:** Send the `CAL` command via the Web UI button while in `MODE_DEBUG`.
- **Active Calibration Routine:**
  - Execute a ~3.5-second sweep across the track (autonomous motor oscillation via `motion.setTankSpeed` ) while calling `qtr.calibrate()` every `10 ms`.
  - Indicate active calibration using the onboard RGB LED (`neopixelWrite` pulsing purple) and return automatically to the previous mode (`MODE_STANDBY` or `MODE_DEBUG`) upon completion.
- **Non-Volatile Storage (`Preferences.h`):**
  - Immediately commit `qtr.calibrationOn.minimum[0..4]` and `qtr.calibrationOn.maximum[0..4]` to NVS namespace `"qtr_cal"` once calibration finishes.
  - On boot (`sensors.begin()`), call `qtr.calibrate()` once to allocate internal calibration arrays, then restore saved `min`/`max` arrays from NVS if valid—eliminating the need to recalibrate after power cycles.

## 3. Control Stability & Runtime Tuning Enhancements
- **Runtime Parameter Struct (`BotConfig`):**
  - Encapsulate tunable parameters (`kp`, `ki`, `kd`, `baseSpeed`, `maxSpeed`, `turnSpeed`, `stopDistance`, `lineBlack`) in a single struct stored in NVS namespace `"bot_cfg"`.
  - Load defaults on first boot; allow live updates over WebSocket/HTTP in `MODE_DEBUG` and persist to NVS only when receiving a `SAVE` command.
- **PID & RC-Noise Stabilization (`line_follower.h`):**
  - **EMA Derivative Filter:** Smooth RC timing jitter using `filteredD = alpha * rawD + (1.0f - alpha) * prevD` (`alpha ≈ 0.35`).
  - **Anti-Windup:** Clamp the integral term within `[-I_MAX, I_MAX]` and zero it when `error` crosses zero or during line loss.
  - **Line-Loss Latch:** Retain `lastValidError` sign when `hasLine == false` and pivot at `turnSpeed` until any sensor reacquires the line.
  - **Slew-Rate Limiter:** Bound per-step PWM delta (`maxDeltaPwm`) in `MotionModule::setTankSpeed()` to prevent wheel slip on sudden QTR position jumps.

## 4. On-Demand Wi-Fi SoftAP & Zero-Reflash Web UI
- **Strict Radio Gating (`comm_debug.h`):**
  - Keep Wi-Fi completely disabled during boot (`MODE_STANDBY`) and active racing (`MODE_LINE_FOLLOW`).
  - Call `debugComm.startWiFi()` exclusively when entering `MODE_DEBUG` (long-press `BTN_MODE_PIN`), and `debugComm.stopWiFi()` immediately when exiting `MODE_DEBUG`.
- **Clean Radio Shutdown Sequence:**
  - When leaving `MODE_DEBUG`, stop the HTTP/WebSocket server, then call `WiFi.softAPdisconnect(true)`, `WiFi.disconnect(true)`, and `WiFi.mode(WIFI_OFF)` to power down the 2.4 GHz RF transceiver and free Core 0 CPU/heap resources.
- **Embedded Single-Page Web UI (`PROGMEM`):**
  - Serve a self-contained, gzipped HTML/JS dashboard from `PROGMEM` at `http://192.168.4.1` (no LittleFS/SPIFFS upload needed) featuring:
    1. **Live Telemetry Bars (15–20 Hz):** Real-time bar visualizer for calibrated `s[0..4]` (`0..1000`), normalized line `position` (`-2.0..+2.0`), and ultrasonic `dist`.
    2. **Zero-Reflash Tuning Sliders:** Instant adjustment of `Kp`, `Ki`, `Kd`, `baseSpeed`, `turnSpeed`, and `stopDistance`.
    3. **Control & Persistence Actions:** Buttons for `Start / Standby`, `Run Calibration` (`CAL`), `Save Config to NVS` (`SAVE`), and manual D-pad / Servo jog testing.

## 5. Step-by-Step Migration Checklist
1. **`config.h`:** Add `BotConfig` struct, `MODE_CALIBRATION`, and change `LineReading::s[5]` from `uint8_t` to `uint16_t`.
2. **`ui_rgb_btn.h`:** Extend `pollButton()` to detect `BTN_DOUBLE_PRESS` (within `~350 ms` window) alongside `BTN_SHORT_PRESS` and `BTN_LONG_PRESS`.
3. **`sensors.h`:** Integrate `QTRSensors` (`setTypeRC`), `Preferences` NVS load/save helpers, and normalize `readLineBlack`/`readLineWhite` to `[-2.0f, +2.0f]`.
4. **`comm_debug.h`:** Replace BLE/polling stubs with `startWiFi()` / `stopWiFi()` lifecycle methods, `PROGMEM` Web UI hosting, and JSON/command endpoints (`SET`, `CAL`, `SAVE`, `RUN`, `STANDBY`).
5. **`line_follower.h` & `motion_tb6612.h`:** Add EMA D-filter, integral clamp, slew-rate limiting, and bind gains dynamically to `BotConfig`.
6. **`main.ino`:** Connect `BTN_DOUBLE_PRESS` and Web `CAL` trigger to `MODE_CALIBRATION`, and verify `switchMode()` powers off Wi-Fi before entering `MODE_STANDBY` or `MODE_LINE_FOLLOW`.