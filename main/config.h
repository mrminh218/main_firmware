#pragma once
#include <Arduino.h>

// ---- Toc do & nguong an toan (gia tri mac dinh) ----
#define SPEED_BASE      125
#define SPEED_FWD       130
#define SPEED_FAST      165
#define SPEED_SLOW      65
#define SPEED_TURN      135
#define SPEED_BACK      115
#define STOP_DISTANCE   12.0f   // cm

// ---- TB6612FNG ----
#define PWMA_PIN        39
#define AIN2_PIN        40
#define AIN1_PIN        41
#define BIN1_PIN        42
#define BIN2_PIN        2
#define PWMB_PIN        1
#define STBY_PIN        -1      // -1 neu noi thang 3V3

// ---- Servo SG90 ----
#define SERVO_PIN       13

// ---- Cam bien sieu am HC-SR04 ----
#define TRIG_PIN        18
#define ECHO_PIN        17

// ---- Cam bien line 5 mat QTR-5RC (Trai -> Phai) ----
#define S1_PIN          4
#define S2_PIN          5
#define S3_PIN          6
#define S4_PIN          7
#define S5_PIN          8
// Chan emitter (LEDON) noi thang 3V3/5V tren phan cung (-1 = khong dung GPIO)
#define QTR_EMITTER_PIN -1
#define QTR_TIMEOUT_US  2500

// ---- Nut nhan & LED RGB tich hop tren ESP32-S3 ----
#define BTN_MODE_PIN    14      // Noi nut nhan tu GPIO 14 xuong GND
#define RGB_PIN         48      // Doi thanh 38 neu board ESP32-S3 dung GPIO 38
#ifdef RGB_BRIGHTNESS
  #undef RGB_BRIGHTNESS
#endif
#define RGB_BRIGHTNESS  40      // Muc 30-50 vi LED tich hop rat sang

// ---- Chon kenh Debug: 1 = BLE, 2 = WiFi AP ----
#define DEBUG_TRANSPORT_BLE   1
#define DEBUG_TRANSPORT_WIFI  2
#define ACTIVE_DEBUG_TRANSPORT DEBUG_TRANSPORT_WIFI

// ---- Cau hinh Wi-Fi SoftAP cho MODE_DEBUG ----
#define DEBUG_AP_SSID   "ESP32S3_LineBot"
#define DEBUG_AP_PASS   "12345678"

// ---- Cac che do he thong ----
enum SystemMode : uint8_t {
  MODE_STANDBY = 0,       // Che do cho: dung im, tat Wi-Fi
  MODE_LINE_FOLLOW,       // Che do van hanh: bam line, tat Wi-Fi
  MODE_DEBUG,             // Che do go loi: bat Wi-Fi AP + Web UI
  MODE_CALIBRATION,       // Che do hieu chuan QTR-5RC (luu NVS)
  MODE_CALIBRATION_STUB = MODE_CALIBRATION // Tuong thich ma cu
};

// ---- Tuy chon loai cam bien (du phong cho analog line sensor) ----
enum class LineSensorType : uint8_t {
  QTR_RC = 0,
  ANALOG_STUB
};

struct LineReading {
  uint16_t s[5];          // s[0] (trai) .. s[4] (phai), gia tri 0..1000 sau hieu chuan
  float position;         // -2.0 .. 0.0 .. +2.0
  bool hasLine;
};

static constexpr uint8_t MAX_TURN_CAL_POINTS = 5;

struct TurnCalPoint {
  int16_t speed = 0;
  float msPerDeg = 0.0f;
};

struct BotConfig {
  float kp = 42.0f;
  float ki = 0.0f;
  float kd = 14.0f;
  int16_t baseSpeed = SPEED_BASE;
  int16_t maxSpeed = SPEED_FAST;
  int16_t turnSpeed = SPEED_TURN;
  float stopDistance = 15.0f;   // Nguong phat hien vat can (cm)
  bool lineBlack = true;
  uint16_t lineThreshold = 200; // Nguong 0..1000 de xac dinh co line
  uint8_t slewStep = 24;        // Gioi han thay doi PWM moi buoc (0 = tat)

  // ---- Tham so tranh vat can Step-Scan Radar ----
  bool avoidEnable = true;
  uint8_t scanStepDeg = 20;     // Buoc quet servo (15 hoac 20 do)
  uint16_t scanSettleMs = 35;   // Thoi gian cho on dinh co khi (30-40 ms)
  float scanMinOpenCm = 35.0f;  // Khoang trong toi thieu de di qua
  float wallMinCm = 12.0f;      // Khoang cach bam hong toi thieu
  float wallMaxCm = 15.0f;      // Khoang cach bam hong toi da
  float wallExitCm = 30.0f;     // Nguong thoat goc sau vat can
  float wallKp = 7.5f;          // He so P bam hong vat can
  int16_t obsSpeed = 115;       // Toc do di thang khi ne vat can
  uint16_t clearanceMs = 280;   // Thoi gian chay lo qua goc sau
  int16_t arcInnerSpd = 65;     // Toc do banh trong khi re vong cung tim line
  int16_t arcOuterSpd = 135;    // Toc do banh ngoai khi re vong cung tim line
  uint16_t alignTimeoutMs = 1500;

  // ---- Hieu chuan goc quay 360 do (NVS) ----
  float pivotMsPerDeg = 5.5f;   // Gia tri mac dinh khi chua hieu chuan
  uint8_t turnCurveCount = 0;
  TurnCalPoint turnCurve[MAX_TURN_CAL_POINTS];

  // ---- Dao chieu dong co & thu tu cam bien (tranh thao day han) ----
  bool invertMotorA = false;    // Dao chieu motor trai (kenh A)
  bool invertMotorB = false;    // Dao chieu motor phai (kenh B)
  bool swapMotors = false;      // Hoan doi kenh Trai <-> Phai (A <-> B)
  bool reverseSensors = false;  // Dao thu tu mat line s[0..4] <-> s[4..0]
};
