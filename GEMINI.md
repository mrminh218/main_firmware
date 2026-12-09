# ESP32-S3 Line Follower Robot Rules

## 1. Project Structure & Hardware Context
- **MCU:** ESP32-S3 (Arduino Core v3.x).
- **Layout:** `main/main.ino` is the entry point; all GPIO definitions and constants reside in `main/config.h`; modular drivers are header-only (`.h`) inside `main/`.
- **Pinout Rule:** ALWAYS read `main/config.h` first before modifying hardware logic. Never hardcode GPIO numbers or alter existing pin macros in `config.h`.
- **Hardware Stack:**
  - Motor Driver: TB6612FNG (Dual DC motors).
  - Line Sensor: Pololu QTR-5RC (upgraded from legacy TCRT5000 digital array).
  - Obstacle Sensor: HC-SR04 Ultrasonic mounted on SG90 Servo (spin horizonal).

## 2. Real-Time & ESP32-S3 Coding Standards
- **Strict Non-Blocking:** NEVER use `delay()` or `pulseIn()` inside the main control loop.
  - HC-SR04 must use external interrupts (`attachInterrupt`) or non-blocking state machines.
  - QTR-5RC must use Pololu `QTRSensors` (`QTRType::RC`).
- **ESP32 Arduino v3.x API:** Use `ledcAttach(pin, freq, res)` and `ledcWrite(pin, duty)` for TB6612 PWM and SG90 servo control. Do NOT use deprecated v2.x `ledcSetup`/`ledcAttachPin`.
- **Dual-Core Allocation:**
  - **Core 1:** Deterministic real-time loop (QTR-5RC read -> PID compute -> TB6612 PWM output).
  - **Core 0:** Wi-Fi AP and read-only AsyncWebServer/WebSocket telemetry in all modes; remote control and parameter changes are enabled only in MODE_DEBUG. Also handles HC-SR04 triggers and SG90 servo updates.

## 3. Token Optimization & Agent Behavior
- **Intent Strictness:** Modify only the specific `.h` module or `main.ino` section requested. The prototype logic cannot be modified without user confirmation.
- **Minimal Diff Output:** When editing existing files, output only the modified functions/blocks with clear insertion context. Do NOT print entire files unless explicitly asked.
- **Incremental Execution:** Implement and verify one module at a time (QTR-5RC -> PID -> Web Tuning -> HC-SR04/SG90).
