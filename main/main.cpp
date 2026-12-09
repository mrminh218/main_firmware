#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <math.h>
#include "config.h"
#include "ui_rgb_btn.h"
#include "motion_tb6612.h"
#include "sensors.h"
#include "line_follower.h"
#include "obstacle_avoid.h"
#include "comm_debug.h"

UiModule ui;
MotionModule motion;
SensorModule sensors;
LineFollowerController lineFollower;
ObstacleAvoider avoider;
DebugCommModule debugComm;

BotConfig botCfg;
SystemMode currentMode = MODE_STANDBY;
SystemMode preCalibrationMode = MODE_STANDBY;

bool avoidingObstacle = false;
uint8_t obstacleConfirmHits = 0;
uint32_t lastObstaclePingSequence = 0;

bool spinCalActive = false;
unsigned long spinCalStartMs = 0;
int16_t spinCalSpeed = 0;
uint8_t spinSampleCounts[MAX_TURN_CAL_POINTS] = {0};

unsigned long lastTelemetryMs = 0;
unsigned long lastControlUs = 0;
unsigned long calStartMs = 0;
unsigned long lastCalSampleMs = 0;
String serialRxBuf;

static constexpr const char *NVS_CFG_NAMESPACE = "bot_cfg";
static constexpr uint32_t NVS_CFG_MAGIC = 0x424F5433UL; // "BOT3"
static constexpr unsigned long TELEMETRY_INTERVAL_MS = 100UL;

const char *modeToStr(SystemMode mode) {
  switch (mode) {
    case MODE_STANDBY:     return "STANDBY";
    case MODE_LINE_FOLLOW: return "LINE_FOLLOW";
    case MODE_DEBUG:       return "DEBUG";
    case MODE_CALIBRATION: return "CALIBRATION";
  }
  return "STANDBY";
}

void clampConfig(BotConfig &cfg) {
  cfg.kp = constrain(cfg.kp, 0.0f, 300.0f);
  cfg.ki = constrain(cfg.ki, 0.0f, 50.0f);
  cfg.kd = constrain(cfg.kd, 0.0f, 200.0f);
  cfg.baseSpeed = (int16_t)constrain((int)cfg.baseSpeed, 0, 255);
  cfg.maxSpeed = (int16_t)constrain((int)cfg.maxSpeed, 0, 255);
  cfg.turnSpeed = (int16_t)constrain((int)cfg.turnSpeed, 0, 255);
  cfg.stopDistance = constrain(cfg.stopDistance, 2.0f, 100.0f);
  cfg.lineThreshold = (uint16_t)constrain((int)cfg.lineThreshold, 20, 950);
  cfg.slewStep = (uint8_t)constrain((int)cfg.slewStep, 0, 255);

  cfg.scanStepDeg = (uint8_t)constrain((int)cfg.scanStepDeg, 10, 30);
  cfg.scanSettleMs = (uint16_t)constrain((int)cfg.scanSettleMs, 20, 100);
  cfg.scanMinOpenCm = constrain(cfg.scanMinOpenCm, 15.0f, 100.0f);
  cfg.wallMinCm = constrain(cfg.wallMinCm, 5.0f, 40.0f);
  cfg.wallMaxCm = constrain(cfg.wallMaxCm, cfg.wallMinCm + 1.0f, 60.0f);
  cfg.wallExitCm = constrain(cfg.wallExitCm, 15.0f, 100.0f);
  cfg.wallKp = constrain(cfg.wallKp, 0.5f, 30.0f);
  cfg.obsSpeed = (int16_t)constrain((int)cfg.obsSpeed, 40, 255);
  cfg.clearanceMs = (uint16_t)constrain((int)cfg.clearanceMs, 0, 2000);
  cfg.arcInnerSpd = (int16_t)constrain((int)cfg.arcInnerSpd, 0, 255);
  cfg.arcOuterSpd = (int16_t)constrain((int)cfg.arcOuterSpd, 40, 255);
  cfg.alignTimeoutMs = (uint16_t)constrain((int)cfg.alignTimeoutMs, 300, 5000);
  cfg.pivotMsPerDeg = constrain(cfg.pivotMsPerDeg, 0.5f, 30.0f);
  if (cfg.turnCurveCount > MAX_TURN_CAL_POINTS) {
    cfg.turnCurveCount = MAX_TURN_CAL_POINTS;
  }
}

bool validateTurnCurve(const BotConfig &cfg) {
  if (cfg.turnCurveCount > MAX_TURN_CAL_POINTS) return false;
  int16_t previousSpeed = 0;
  for (uint8_t i = 0; i < cfg.turnCurveCount; i++) {
    const TurnCalPoint &point = cfg.turnCurve[i];
    if (point.speed <= previousSpeed || point.speed > 255 ||
        !isfinite(point.msPerDeg) || point.msPerDeg <= 0.0f) {
      return false;
    }
    previousSpeed = point.speed;
  }
  return true;
}

void loadBotConfig() {
  Preferences prefs;
  if (!prefs.begin(NVS_CFG_NAMESPACE, true)) return;
  uint32_t magic = prefs.getUInt("magic", 0);
  if (magic == NVS_CFG_MAGIC) {
    BotConfig loaded;
    if (prefs.getBytes("cfg", &loaded, sizeof(BotConfig)) == sizeof(BotConfig)) {
      if (!validateTurnCurve(loaded)) {
        loaded.turnCurveCount = 0;
        for (uint8_t i = 0; i < MAX_TURN_CAL_POINTS; i++) {
          loaded.turnCurve[i].speed = 0;
          loaded.turnCurve[i].msPerDeg = 0.0f;
        }
        Serial.println("[CFG] Invalid turn calibration curve; using default pivot calibration.");
      }
      clampConfig(loaded);
      botCfg = loaded;
      for (uint8_t i = 0; i < botCfg.turnCurveCount; i++) {
        spinSampleCounts[i] = 1;
      }
      Serial.println("[CFG] Da nap cau hinh PID/tranh vat can tu NVS.");
    }
  }
  prefs.end();
}

bool saveBotConfig() {
  clampConfig(botCfg);
  Preferences prefs;
  if (!prefs.begin(NVS_CFG_NAMESPACE, false)) return false;
  prefs.putUInt("magic", NVS_CFG_MAGIC);
  size_t written = prefs.putBytes("cfg", &botCfg, sizeof(BotConfig));
  prefs.end();
  Serial.println("[CFG] Da luu cau hinh vao NVS.");
  return written == sizeof(BotConfig);
}

void publishConfigSnapshot() {
  JsonDocument doc;
  doc["type"] = "cfg";
  doc["kp"] = botCfg.kp;
  doc["ki"] = botCfg.ki;
  doc["kd"] = botCfg.kd;
  doc["base"] = botCfg.baseSpeed;
  doc["max"] = botCfg.maxSpeed;
  doc["turn"] = botCfg.turnSpeed;
  doc["stopd"] = botCfg.stopDistance;
  doc["thresh"] = botCfg.lineThreshold;
  doc["slew"] = botCfg.slewStep;
  doc["black"] = botCfg.lineBlack ? 1 : 0;

  doc["avoid"] = botCfg.avoidEnable ? 1 : 0;
  doc["sstep"] = botCfg.scanStepDeg;
  doc["settle"] = botCfg.scanSettleMs;
  doc["sopen"] = botCfg.scanMinOpenCm;
  doc["wmin"] = botCfg.wallMinCm;
  doc["wmax"] = botCfg.wallMaxCm;
  doc["wexit"] = botCfg.wallExitCm;
  doc["wkp"] = botCfg.wallKp;
  doc["ospd"] = botCfg.obsSpeed;
  doc["clrms"] = botCfg.clearanceMs;
  doc["ain"] = botCfg.arcInnerSpd;
  doc["aout"] = botCfg.arcOuterSpd;
  doc["alignto"] = botCfg.alignTimeoutMs;
  doc["pivotMs"] = botCfg.pivotMsPerDeg;
  doc["inva"] = botCfg.invertMotorA ? 1 : 0;
  doc["invb"] = botCfg.invertMotorB ? 1 : 0;
  doc["swap"] = botCfg.swapMotors ? 1 : 0;
  doc["revs"] = botCfg.reverseSensors ? 1 : 0;

  JsonArray curveArr = doc["curve"].to<JsonArray>();
  for (uint8_t i = 0; i < botCfg.turnCurveCount; i++) {
    JsonObject pt = curveArr.add<JsonObject>();
    pt["s"] = botCfg.turnCurve[i].speed;
    pt["m"] = botCfg.turnCurve[i].msPerDeg;
  }

  doc["calValid"] = sensors.hasValidCalibration();
  uint16_t mn[5], mx[5];
  sensors.getCalibrationBounds(mn, mx);
  JsonArray minArr = doc["min"].to<JsonArray>();
  JsonArray maxArr = doc["max"].to<JsonArray>();
  for (int i = 0; i < 5; i++) {
    minArr.add(mn[i]);
    maxArr.add(mx[i]);
  }

  String json;
  serializeJson(doc, json);
  debugComm.setConfigSnapshot(json);
  if (debugComm.isWiFiActive()) {
    debugComm.sendTelemetry(json);
  }
}

void publishSensorTelemetry() {
  LineReading lr = currentMode == MODE_LINE_FOLLOW
    ? sensors.getLastLineReading()
    : sensors.readLine(botCfg.lineBlack, botCfg.lineThreshold);
  float dist = sensors.readFilteredDistanceCm();
  const char *modeName = modeToStr(currentMode);
  String json = "{\"mode\":\"" + String(modeName) +
                "\",\"readOnly\":" + String(currentMode != MODE_DEBUG ? "true" : "false") +
                ",\"line\":[" + String(lr.s[0]) + "," + String(lr.s[1]) + "," +
                String(lr.s[2]) + "," + String(lr.s[3]) + "," +
                String(lr.s[4]) + "],\"pos\":" + String(lr.position, 2) +
                ",\"hasLine\":" + String(lr.hasLine ? "true" : "false") +
                ",\"dist\":" + String(dist, 1) + "}";
  debugComm.sendTelemetry(json);
}

void recordSpinSample(int16_t speed, unsigned long durMs) {
  if (durMs < 200UL) return;
  float msPerDeg = constrain((float)durMs / 360.0f, 0.5f, 30.0f);

  // Neu da co moc toc do tuong duong (+-5 PWM) -> tinh trung binh cong don
  for (uint8_t i = 0; i < botCfg.turnCurveCount; i++) {
    if (abs((int)botCfg.turnCurve[i].speed - (int)speed) <= 5) {
      uint8_t n = spinSampleCounts[i];
      botCfg.turnCurve[i].msPerDeg = ((botCfg.turnCurve[i].msPerDeg * (float)n) + msPerDeg) / (float)(n + 1U);
      if (n < 20) spinSampleCounts[i] = n + 1U;
      botCfg.pivotMsPerDeg = (float)ObstacleAvoider::estimatePivotMs(botCfg, botCfg.turnSpeed, 100.0f) / 100.0f;
      publishConfigSnapshot();
      debugComm.sendTelemetry("{\"ack\":\"SPIN_REC\",\"spd\":" + String(speed) +
                              ",\"dur\":" + String(durMs) +
                              ",\"msPerDeg\":" + String(msPerDeg, 3) + "}");
      return;
    }
  }

  // Them moc toc do moi va sap xep tang dan theo speed
  if (botCfg.turnCurveCount < MAX_TURN_CAL_POINTS) {
    uint8_t idx = botCfg.turnCurveCount++;
    botCfg.turnCurve[idx].speed = speed;
    botCfg.turnCurve[idx].msPerDeg = msPerDeg;
    spinSampleCounts[idx] = 1;

    for (uint8_t i = 0; i < botCfg.turnCurveCount; i++) {
      for (uint8_t j = i + 1; j < botCfg.turnCurveCount; j++) {
        if (botCfg.turnCurve[j].speed < botCfg.turnCurve[i].speed) {
          TurnCalPoint tmp = botCfg.turnCurve[i];
          botCfg.turnCurve[i] = botCfg.turnCurve[j];
          botCfg.turnCurve[j] = tmp;
          uint8_t tc = spinSampleCounts[i];
          spinSampleCounts[i] = spinSampleCounts[j];
          spinSampleCounts[j] = tc;
        }
      }
    }
    botCfg.pivotMsPerDeg = (float)ObstacleAvoider::estimatePivotMs(botCfg, botCfg.turnSpeed, 100.0f) / 100.0f;
    publishConfigSnapshot();
    debugComm.sendTelemetry("{\"ack\":\"SPIN_REC\",\"spd\":" + String(speed) +
                            ",\"dur\":" + String(durMs) +
                            ",\"msPerDeg\":" + String(msPerDeg, 3) + "}");
  }
}

void switchMode(SystemMode nextMode) {
  // Luon ngat dong co truoc khi chuyen che do de dam bao an toan
  motion.stopAll();
  lineFollower.reset();
  avoider.reset();
  avoidingObstacle = false;
  obstacleConfirmHits = 0;
  spinCalActive = false;

  debugComm.startWiFi();

  currentMode = nextMode;
  debugComm.setControlEnabled(currentMode == MODE_DEBUG);
  ui.showModeColor(currentMode);

  if (currentMode == MODE_LINE_FOLLOW) {
    motion.setServoAngle(90);
    sensors.resetDistanceFilter();
  } else if (currentMode == MODE_CALIBRATION) {
    calStartMs = millis();
    lastCalSampleMs = 0;
    sensors.beginCalibration();
  }

  const char *modeName = modeToStr(currentMode);
  Serial.printf("[MODE] Chuyen sang: %s\n", modeName);
  if (debugComm.isWiFiActive()) {
    debugComm.sendTelemetry(String("{\"event\":\"mode\",\"mode\":\"") + modeName +
                            "\",\"readOnly\":" +
                            (currentMode != MODE_DEBUG ? "true}" : "false}"));
  }
}

void applySetCommand(const String &params) {
  int start = 0;
  while (start < (int)params.length()) {
    int comma = params.indexOf(',', start);
    String token = (comma < 0) ? params.substring(start) : params.substring(start, comma);
    start = (comma < 0) ? params.length() : (comma + 1);

    int eq = token.indexOf('=');
    if (eq <= 0) continue;
    String key = token.substring(0, eq);
    String val = token.substring(eq + 1);
    key.trim();
    val.trim();

    if (key == "KP") botCfg.kp = val.toFloat();
    else if (key == "KI") botCfg.ki = val.toFloat();
    else if (key == "KD") botCfg.kd = val.toFloat();
    else if (key == "BASE") botCfg.baseSpeed = (int16_t)val.toInt();
    else if (key == "MAX") botCfg.maxSpeed = (int16_t)val.toInt();
    else if (key == "TURN") botCfg.turnSpeed = (int16_t)val.toInt();
    else if (key == "STOPD") botCfg.stopDistance = val.toFloat();
    else if (key == "THRESH") botCfg.lineThreshold = (uint16_t)val.toInt();
    else if (key == "SLEW") botCfg.slewStep = (uint8_t)val.toInt();
    else if (key == "BLACK") botCfg.lineBlack = (val.toInt() != 0);
    else if (key == "AVOID") botCfg.avoidEnable = (val.toInt() != 0);
    else if (key == "SSTEP") botCfg.scanStepDeg = (uint8_t)val.toInt();
    else if (key == "SETTLE") botCfg.scanSettleMs = (uint16_t)val.toInt();
    else if (key == "SOPEN") botCfg.scanMinOpenCm = val.toFloat();
    else if (key == "WMIN") botCfg.wallMinCm = val.toFloat();
    else if (key == "WMAX") botCfg.wallMaxCm = val.toFloat();
    else if (key == "WEXIT") botCfg.wallExitCm = val.toFloat();
    else if (key == "WKP") botCfg.wallKp = val.toFloat();
    else if (key == "OSPD") botCfg.obsSpeed = (int16_t)val.toInt();
    else if (key == "CLRMS") botCfg.clearanceMs = (uint16_t)val.toInt();
    else if (key == "AIN") botCfg.arcInnerSpd = (int16_t)val.toInt();
    else if (key == "AOUT") botCfg.arcOuterSpd = (int16_t)val.toInt();
    else if (key == "ALIGNTO") botCfg.alignTimeoutMs = (uint16_t)val.toInt();
    else if (key == "INVA") botCfg.invertMotorA = (val.toInt() != 0);
    else if (key == "INVB") botCfg.invertMotorB = (val.toInt() != 0);
    else if (key == "SWAP") botCfg.swapMotors = (val.toInt() != 0);
    else if (key == "REVS") botCfg.reverseSensors = (val.toInt() != 0);
  }

  clampConfig(botCfg);
  motion.setMotorMapping(botCfg.invertMotorA, botCfg.invertMotorB, botCfg.swapMotors);
  sensors.lineActiveHigh = botCfg.lineBlack;
  sensors.reverseSensorOrder = botCfg.reverseSensors;
  lineFollower.applyConfig(botCfg);
  publishConfigSnapshot();
  debugComm.sendTelemetry("{\"ack\":\"SET\"}");
}

void handleDebugCommand(const String &cmdRaw) {
  String cmd = cmdRaw;
  cmd.trim();
  if (cmd.length() == 0) return;

  String upper = cmd;
  upper.toUpperCase();

  if (upper == "STOP" || upper == "S" || upper == "0") {
    motion.stopAll();
    if (spinCalActive) {
      spinCalActive = false;
      recordSpinSample(spinCalSpeed, millis() - spinCalStartMs);
    }
    if (currentMode == MODE_CALIBRATION) {
      sensors.loadCalibrationFromNvs();
      switchMode(preCalibrationMode);
    }
    debugComm.sendTelemetry("{\"ack\":\"STOP\"}");
  } else if (upper == "RUN" || upper == "GO" || upper == "1") {
    switchMode(MODE_LINE_FOLLOW);
  } else if (upper == "STANDBY" || upper == "WAIT") {
    if (currentMode == MODE_CALIBRATION) {
      sensors.loadCalibrationFromNvs();
    }
    switchMode(MODE_STANDBY);
  } else if (upper == "DEBUG") {
    switchMode(MODE_DEBUG);
  } else if (upper == "CAL" || upper == "CALIBRATE") {
    if (currentMode == MODE_STANDBY || currentMode == MODE_DEBUG) {
      preCalibrationMode = currentMode;
      switchMode(MODE_CALIBRATION);
    }
  } else if (upper == "SAVE") {
    bool ok = saveBotConfig();
    publishConfigSnapshot();
    debugComm.sendTelemetry(String("{\"ack\":\"SAVE\",\"ok\":") + (ok ? "true" : "false") + "}");
  } else if (upper == "GETCFG") {
    publishConfigSnapshot();
  } else if (upper.startsWith("SET:")) {
    applySetCommand(upper.substring(4));
  } else if (upper.startsWith("SPIN_GO:")) {
    if (currentMode == MODE_DEBUG) {
      // Cu phap: SPIN_GO:L,135 hoac SPIN_GO:R,135
      char dir = upper.charAt(8);
      int commaIdx = upper.indexOf(',');
      int16_t spd = (commaIdx > 8) ? (int16_t)constrain(upper.substring(commaIdx + 1).toInt(), 50, 255)
                                   : botCfg.turnSpeed;
      spinCalActive = true;
      spinCalStartMs = millis();
      spinCalSpeed = spd;
      if (dir == 'L') {
        motion.setTankSpeed(-spd, spd);
      } else {
        motion.setTankSpeed(spd, -spd);
      }
      debugComm.sendTelemetry("{\"ack\":\"SPIN_GO\",\"spd\":" + String(spd) + "}");
    }
  } else if (upper == "SPIN_END") {
    motion.stopAll();
    if (spinCalActive) {
      spinCalActive = false;
      recordSpinSample(spinCalSpeed, millis() - spinCalStartMs);
    }
  } else if (upper == "SPIN_CLEAR") {
    botCfg.turnCurveCount = 0;
    botCfg.pivotMsPerDeg = 5.5f;
    for (uint8_t i = 0; i < MAX_TURN_CAL_POINTS; i++) spinSampleCounts[i] = 0;
    publishConfigSnapshot();
    debugComm.sendTelemetry("{\"ack\":\"SPIN_CLEAR\"}");
  } else if (upper == "FWD" || upper == "F") {
    if (currentMode == MODE_DEBUG) motion.setTankSpeed(SPEED_FWD, SPEED_FWD);
  } else if (upper == "BACK" || upper == "B") {
    if (currentMode == MODE_DEBUG) motion.setTankSpeed(-SPEED_BACK, -SPEED_BACK);
  } else if (upper == "LEFT" || upper == "L") {
    if (currentMode == MODE_DEBUG) motion.setTankSpeed(-botCfg.turnSpeed, botCfg.turnSpeed);
  } else if (upper == "RIGHT" || upper == "R") {
    if (currentMode == MODE_DEBUG) motion.setTankSpeed(botCfg.turnSpeed, -botCfg.turnSpeed);
  } else if (upper.startsWith("SERVO:")) {
    if (currentMode == MODE_DEBUG || currentMode == MODE_STANDBY) {
      int ang = upper.substring(6).toInt();
      motion.setServoAngle(ang);
      debugComm.sendTelemetry("{\"ack\":\"SERVO\",\"angle\":" + String(constrain(ang, 0, 180)) + "}");
    }
  } else if (upper.startsWith("P:")) {
    if (currentMode == MODE_DEBUG) {
      int commaIdx = upper.indexOf(',');
      if (commaIdx > 2) {
        int l = upper.substring(2, commaIdx).toInt();
        int r = upper.substring(commaIdx + 1).toInt();
        motion.setTankSpeed(l, r);
        debugComm.sendTelemetry("{\"ack\":\"PWM\",\"l\":" + String(l) + ",\"r\":" + String(r) + "}");
      }
    }
  }
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (serialRxBuf.length() > 0) {
        handleDebugCommand(serialRxBuf);
        serialRxBuf = "";
      }
    } else if (serialRxBuf.length() < 256) {
      serialRxBuf += c;
    }
  }
}

void runCalibrationStep() {
  unsigned long now = millis();
  unsigned long elapsed = now - calStartMs;

  if (now - lastCalSampleMs >= 10UL) {
    lastCalSampleMs = now;
    sensors.calibrateStep();
  }

  int sweepSpd = constrain((int)botCfg.turnSpeed, SPEED_SLOW, 145);
  if (elapsed < 550UL) {
    motion.setTankSpeed(-sweepSpd, sweepSpd);
  } else if (elapsed < 1650UL) {
    motion.setTankSpeed(sweepSpd, -sweepSpd);
  } else if (elapsed < 2750UL) {
    motion.setTankSpeed(-sweepSpd, sweepSpd);
  } else if (elapsed < 3300UL) {
    motion.setTankSpeed(sweepSpd, -sweepSpd);
  } else {
    motion.stopAll();
  }

  if (elapsed >= 3500UL) {
    motion.stopAll();
    bool ok = sensors.finishCalibrationAndSave();
    if (!ok) {
      Serial.println("[QTR] Canh bao: tuong phan thap khi hieu chuan.");
    }
    publishConfigSnapshot();
    if (debugComm.isWiFiActive()) {
      debugComm.sendTelemetry(String("{\"event\":\"cal_done\",\"ok\":") + (ok ? "true" : "false") + "}");
    }
    switchMode(preCalibrationMode);
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  loadBotConfig();
  ui.begin();
  motion.begin();
  motion.setMotorMapping(botCfg.invertMotorA, botCfg.invertMotorB, botCfg.swapMotors);
  sensors.begin();
  sensors.lineActiveHigh = botCfg.lineBlack;
  sensors.reverseSensorOrder = botCfg.reverseSensors;
  lineFollower.applyConfig(botCfg);
  debugComm.begin();
  publishConfigSnapshot();

  switchMode(MODE_STANDBY);
}

void loop() {
  ui.update();

  // 1. Nhan lenh non-blocking tu Serial hoac WebSocket/HTTP
  pollSerialCommands();
  debugComm.poll();
  String netCmd;
  if (debugComm.hasCommand(netCmd)) {
    handleDebugCommand(netCmd);
  }

  // 2. Xu ly nut nhan (GPIO 14)
  bool allowDoubleClick = (currentMode == MODE_STANDBY || currentMode == MODE_DEBUG);
  UiModule::ButtonEvent ev = ui.pollButton(allowDoubleClick);
  if (ev == UiModule::BTN_SHORT_PRESS) {
    if (currentMode == MODE_STANDBY) {
      switchMode(MODE_LINE_FOLLOW);
    } else if (currentMode == MODE_LINE_FOLLOW) {
      switchMode(MODE_STANDBY);
    } else if (currentMode == MODE_DEBUG) {
      switchMode(MODE_STANDBY);
    } else if (currentMode == MODE_CALIBRATION) {
      sensors.loadCalibrationFromNvs();
      switchMode(MODE_STANDBY);
    }
  } else if (ev == UiModule::BTN_DOUBLE_PRESS) {
    if (currentMode == MODE_STANDBY || currentMode == MODE_DEBUG) {
      preCalibrationMode = currentMode;
      switchMode(MODE_CALIBRATION);
    }
  } else if (ev == UiModule::BTN_LONG_PRESS) {
    if (currentMode != MODE_DEBUG && currentMode != MODE_CALIBRATION) {
      switchMode(MODE_DEBUG);
    } else {
      if (currentMode == MODE_CALIBRATION) {
        sensors.loadCalibrationFromNvs();
      }
      switchMode(MODE_STANDBY);
    }
  }

  // 3. Thuc thi theo che do hien tai (Core 1)
  if (currentMode == MODE_STANDBY) {
    motion.stopAll();
  } else if (currentMode == MODE_LINE_FOLLOW) {
    unsigned long nowUs = micros();
    if (nowUs - lastControlUs >= 5000UL) { // 200 Hz deterministic loop
      lastControlUs = nowUs;

      if (avoidingObstacle) {
        ObstacleAvoider::StepResult res = avoider.step(motion, sensors, botCfg);
        if (res == ObstacleAvoider::RESULT_HANDOVER) {
          avoidingObstacle = false;
          obstacleConfirmHits = 0;
          lineFollower.reset();
          motion.setServoAngle(90);
          Serial.println("[AVOID] Hoan tat tranh vat can, tra lai PID bam line.");
        } else if (res == ObstacleAvoider::RESULT_FAILED) {
          Serial.println("[AVOID] That bai/timeout -> ve STANDBY an toan.");
          switchMode(MODE_STANDBY);
        }
      } else {
        SensorModule::DistanceSample distSample = sensors.readFilteredDistanceSample();
        float dist = distSample.valid ? distSample.cm : -1.0f;
        if (!distSample.valid) {
          obstacleConfirmHits = 0;
        } else if (distSample.sequence != lastObstaclePingSequence) {
          lastObstaclePingSequence = distSample.sequence;
          if (botCfg.avoidEnable && dist < botCfg.stopDistance) {
            obstacleConfirmHits++;
            if (obstacleConfirmHits >= 2) {
              obstacleConfirmHits = 0;
              avoidingObstacle = true;
              avoider.start(motion, botCfg);
              Serial.printf("[AVOID] Phat hien vat can (%.1f cm) -> STEP_SCAN\n", dist);
              return;
            }
          } else {
            obstacleConfirmHits = 0;
          }
        }

        // Neu tat avoidEnable thi truyen dist cho che do dung don gian
        lineFollower.step(motion, sensors, botCfg.avoidEnable ? -1.0f : dist, botCfg);
      }
    }
  } else if (currentMode == MODE_DEBUG) {
    unsigned long now = millis();
    if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
      lastTelemetryMs = now;
      publishSensorTelemetry();
    }
  } else if (currentMode == MODE_CALIBRATION) {
    runCalibrationStep();
  }

  if (currentMode == MODE_STANDBY || currentMode == MODE_LINE_FOLLOW ||
      currentMode == MODE_CALIBRATION) {
    unsigned long now = millis();
    if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
      lastTelemetryMs = now;
      publishSensorTelemetry();
    }
  }
}
