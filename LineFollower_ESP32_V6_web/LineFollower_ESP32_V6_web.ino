/*
 * ===================================================================
 *  XE DÒ LINE - ESP32 DEV MODULE (v6 - thêm web cấu hình qua Wi-Fi)
 *  QTR-8A (analog) + HC-SR04 + L298N + 2x Encoder GA25 (Pha A & B)
 *
 *  Máy trạng thái khi chạy:
 *    FOLLOW  : bám line bằng PD (đạo hàm có lọc, giảm tốc khi lệch)
 *    ADVANCE : thấy góc gắt -> đi thẳng 'tadv' ms để trục bánh tới góc,
 *              rồi kiểm tra phía trước: còn line => ngã rẽ/cua thoải (đi thẳng),
 *              hết line => góc 90 độ
 *    TURN    : xoay tại chỗ về phía góc, giảm tốc khi gần giữa, dừng khi line về giữa
 *    SEARCH  : mất line -> xoay về phía line thấy lần cuối, tối đa MỘT VÒNG;
 *              thấy line thì xoay tới khi line về giữa; hết vòng không thấy -> dừng
 *    Sau TURN/SEARCH có giai đoạn "settle": tăng tốc dần để bám lại line êm, không văng.
 *
 *  NÚT BOOT (GPIO0):
 *    - Bấm ngắn khi đang dừng  : chạy sau 1.5 s
 *    - Bấm khi đang chạy/đếm   : dừng ngay
 *    - Giữ 1.5 s khi đang dừng : bật/tắt chế độ cấu hình Wi-Fi
 *    (Đừng giữ BOOT lúc cấp nguồn/reset: ESP32 sẽ vào chế độ nạp code)
 *  WEB: Wi-Fi "LineBot-Setup", mật khẩu "12345678", mở http://192.168.4.1
 *    GPIO 25/26/27 thuộc ADC2 -> KHÔNG đọc analog được khi Wi-Fi bật. Vì vậy
 *    khi cấu hình chỉ xem trực tiếp được cảm biến ở ADC1; đủ 8 cảm biến + lỗi
 *    + encoder được xem qua "ảnh chụp" lúc bật Wi-Fi và nhật ký lần chạy cuối.
 *    Khi xe chạy, Wi-Fi luôn tắt.
 *
 *  SƠ ĐỒ CHÂN:
 *  - L298N (Bánh TRÁI - OUT3/OUT4) : ENB->21, IN3->23, IN4->22
 *  - L298N (Bánh PHẢI - OUT1/OUT2) : ENA->5,  IN1->18, IN2->19
 *  - Encoder TRÁI                  : A->17, B->16
 *  - Encoder PHẢI                  : A->4,  B->2   (GPIO2 là chân strapping!)
 *  - QTR-8A (OUT1..OUT8)           : 27, 32, 26, 35, 25, 34, 33, 39
 *  - HC-SR04                       : TRIG->12 (strapping!), ECHO->13 (chia áp 5V->3.3V)
 *
 *  LỆNH SERIAL (115200, Newline):
 *    c : hiệu chuẩn (4s)    s : chạy    x : dừng    p : in thông số
 *    kp kd ki base max      : thông số PD / tốc độ        (vd: kp 0.05)
 *    lost 140               : tốc độ xoay khi mất line
 *    tspd 170 / tadv 90     : tốc độ xoay khi cua / ms đi thẳng trước khi cua
 *    corner 0|1             : tắt/bật xử lý góc gắt
 *    tfull 1600             : thời gian (ms) xe xoay đủ MỘT VÒNG tại chỗ
 *    tcnt 0                 : số xung encoder cho một vòng (0 = dùng thời gian tfull)
 *    spin                   : xoay thử 'tfull' ms, in số xung encoder (để chỉnh tfull/tcnt)
 *    test / raw / dbg       : thử động cơ / in ADC thô / bật tắt debug
 *    save / clear           : lưu thông số vào flash / xóa dữ liệu đã lưu
 *    trim 0                 : bù lệch động cơ (+ : tăng bánh trái, giảm bánh phải)
 *    min -100 / cth 4500    : tốc độ nhỏ nhất / ngưỡng phát hiện góc
 *    web                    : bật/tắt chế độ cấu hình Wi-Fi
 */

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include "web_page.h"

// ============================ CẤU HÌNH ==============================
#define AUTO_START      true     // true: bật nguồn là tự chạy (không cần Serial)
const uint32_t START_DELAY_MS = 3000;              // chờ bao lâu sau khi bật nguồn rồi mới chạy
#define BLACK_LINE      false     // true: line đen nền trắng | false: line trắng nền đen
#define AUTO_CAL_SPIN   false    // true: xe tự xoay tại chỗ khi hiệu chuẩn bằng lệnh 'c'
#define USE_ENCODER     1        // 1: bật đọc encoder | 0: tắt hẳn ngắt encoder
#define CAL_TIME_MS     4000
#define NUM_SENSORS     8

// Web cấu hình
const char    *AP_SSID       = "LineBot-Setup";
const char    *AP_PASS       = "12345678";         // tối thiểu 8 ký tự
<<<<<<< HEAD
const uint8_t  BOOT_PIN      = 0;
=======
//const uint8_t  BOOT_PIN      = 0;
>>>>>>> 334dcb04a6b76054a58032b8e13e831028ef5ca0
const uint32_t LONG_PRESS_MS = 1500;
const uint32_t BTN_START_DELAY_MS = 1500;          // bấm BOOT -> chờ rút tay rồi chạy
const uint32_t WEB_START_DELAY_MS = 3000;          // "Lưu & chạy" trên web
const uint32_t LOG_PERIOD_MS = 20;                 // ghi nhật ký 50 mẫu/giây
#define LOG_CAPACITY   1500                        // giữ 30 giây cuối của lần chạy

// QTR-8A: OUT1..OUT8 (OUT1 = ngoài cùng TRÁI; nếu bị ngược hãy đảo thứ tự mảng này)
const uint8_t SENSOR_PINS[NUM_SENSORS] = {27,32,26,35,25,34,33,39}; 

// L298N (Trái = OUT3/OUT4, Phải = OUT1/OUT2)
const uint8_t EN_L = 21, IN1_L = 23, IN2_L = 22;   // Động cơ TRÁI (ENB, IN3, IN4)
const uint8_t EN_R = 5,  IN1_R = 18, IN2_R = 19;   // Động cơ PHẢI (ENA, IN1, IN2)
const bool INVERT_LEFT  = false;                   // đổi thành true nếu bánh trái quay ngược
const bool INVERT_RIGHT = true;                  // đổi thành true nếu bánh phải quay ngược

// HC-SR04
const uint8_t TRIG_PIN = 12, ECHO_PIN = 13;
const float    OBSTACLE_CM   = 15.0f;
const uint8_t  OBSTACLE_HITS = 2;                  // số lần đo liên tiếp để xác nhận vật cản (2 x 60ms)
const uint32_t US_MIN_WIDTH  = 120;                // us; xung ngắn hơn (~2cm) coi là nhiễu

// Encoder GA25 (Pha A + Pha B)
const uint8_t ENC_L_A = 17, ENC_L_B = 16;          // Trái
const uint8_t ENC_R_A = 4,  ENC_R_B = 15;           // Phải

// PWM
const uint32_t PWM_FREQ = 5000;
const uint8_t  PWM_BITS = 8;                       // 0..255

// Vòng điều khiển
const uint32_t LOOP_US = 2000;                     // 500 Hz

// Lọc đạo hàm: 1.0 = không lọc, càng nhỏ càng mượt (nhưng trễ hơn)
const float DERIV_ALPHA = 0.4f;

// Góc gắt / mất line / settle
const uint8_t  CORNER_CONFIRM = 2;                 // số vòng liên tiếp để xác nhận góc (chống nhiễu)
const int      TURN_FWD_SPEED = 110;               // tốc độ đi thẳng trong giai đoạn ADVANCE
<<<<<<< HEAD
const uint32_t TURN_MAX_MS    = 1000;               // xoay cua quá lâu thì chuyển sang SEARCH
const int      CENTER_BAND    = 700;               // |err| < giá trị này coi như line đã về giữa
const uint32_t LOST_GRACE_MS  = 30;                // mất line dưới thời gian này thì chưa phản ứng
=======
const uint32_t TURN_MAX_MS    = 900;               // xoay cua quá lâu thì chuyển sang SEARCH
const int      CENTER_BAND    = 700;               // |err| < giá trị này coi như line đã về giữa
const uint32_t LOST_GRACE_MS  = 40;                // mất line dưới thời gian này thì chưa phản ứng
>>>>>>> 334dcb04a6b76054a58032b8e13e831028ef5ca0
const uint32_t SETTLE_MS      = 300;               // thời gian tăng tốc dần sau khi cua/tìm lại line
const uint32_t CORNER_HOLD_MS = 250;               // sau khi đi thẳng qua ngã rẽ, bỏ qua phát hiện góc

// ======================= THAM SỐ CÓ THỂ CHỈNH ========================
float Kp = 0.050f, Ki = 0.0f, Kd = 1.0f;
int   baseSpeed = 175;
int   maxSpeed  = 230;
<<<<<<< HEAD
int   minSpeed  = -150;                             // cho phép đảo chiều nhẹ khi vào cua gắt
int  lostSpin  = 200;                             // tốc độ xoay khi mất line
bool  cornerMode = true;
int   turnSpeed  = 255;                            // tốc độ xoay tại chỗ khi cua 90 độ
int   turnAdvMs  = 25;                             // ms đi thẳng trước khi quyết định cua
=======
int   minSpeed  = -100;                             // cho phép đảo chiều nhẹ khi vào cua gắt
int   lostSpin  = 140;                             // tốc độ xoay khi mất line
bool  cornerMode = true;
int   turnSpeed  = 230;                            // tốc độ xoay tại chỗ khi cua 90 độ
int   turnAdvMs  = 40;                             // ms đi thẳng trước khi quyết định cua
>>>>>>> 334dcb04a6b76054a58032b8e13e831028ef5ca0
int   fullTurnMs  = 1600;                          // ms để xe xoay đủ 360 độ tại chỗ (chỉnh bằng lệnh 'spin')
int   fullTurnCnt = 0;                             // xung encoder cho 360 độ (0 = dùng fullTurnMs)
int   motorTrim = 0;                               // bù lệch khi đi thẳng/bám line (+: trái mạnh hơn)
int   cornerTh  = 4500;                            // ngưỡng cảm biến ngoài cùng "thấy line" (sv: 0..1000)

// ============================ BIẾN TOÀN CỤC ===========================
uint16_t calMin[NUM_SENSORS], calMax[NUM_SENSORS];
uint16_t sv[NUM_SENSORS];                          // giá trị chuẩn hóa 0..1000
bool     calibrated = false;

enum State { IDLE, CALIBRATING, RUNNING };
State state = IDLE;

enum RunMode { RM_FOLLOW, RM_ADVANCE, RM_TURN, RM_SEARCH };
RunMode  rmode = RM_FOLLOW;
int      turnDir = 0;                              // -1 quay trái, +1 quay phải
uint32_t modeStartMs = 0, settleStartMs = 0, lostSinceMs = 0, cornerHoldUntil = 0;
uint8_t  cornerCnt = 0;
bool     wasLost = false;
int32_t  searchEncL0 = 0, searchEncR0 = 0;

float    lastErr = 0, integral = 0, derivFilt = 0;
bool     havePrev = false;                         // tránh derivative kick
int      lastSide = 0;                             // -1: line lệch trái, +1: lệch phải (lần cuối thấy rõ)
bool     debugOn = false;
bool     obsPrinted = false;

float    curErr = 0;                               // lỗi của lần đọc cảm biến gần nhất
bool     curOnLine = false;

bool     configMode = false;                       // true = đang bật Wi-Fi cấu hình
bool     startPending = false;                     // đang đếm ngược để chạy
uint32_t startAtMs = 0;

#if USE_ENCODER
volatile int32_t encL = 0, encR = 0;
int32_t  lastEncL = 0, lastEncR = 0;
int32_t  speedL = 0, speedR = 0;                   // xung có dấu / 50 ms

void IRAM_ATTR isrL() {
  if (digitalRead(ENC_L_B)) encL--;
  else                      encL++;
}
void IRAM_ATTR isrR() {
  if (digitalRead(ENC_R_B)) encR--;
  else                      encR++;
}
#endif

// ---- HC-SR04 non-blocking ----
volatile uint32_t echoRiseUs  = 0;
volatile uint32_t echoWidthUs = 0;
volatile bool     echoRising  = false;
volatile bool     echoDone    = false;
float    distCm = 999;
uint8_t  obstacleCount = 0;
bool     obstacle = false;
bool     usWaiting = false;
uint32_t usTrigMs = 0;

// =============================== PWM ==================================
void pwmBegin(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, ch);
#endif
}

void pwmWrite(uint8_t pin, uint8_t ch, uint8_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void driveOne(uint8_t en, uint8_t chn, uint8_t inA, uint8_t inB, int spd, bool inv) {
  if (inv) spd = -spd;
  if (spd > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW);  }
  else if (spd < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); spd = -spd; }
  else              { digitalWrite(inA, LOW);  digitalWrite(inB, LOW);  }
  pwmWrite(en, chn, (uint8_t)constrain(spd, 0, 255));
}

void setMotors(int l, int r) {
  l = constrain(l, -255, 255);
  r = constrain(r, -255, 255);
  driveOne(EN_L, 0, IN1_L, IN2_L, l, INVERT_LEFT);
  driveOne(EN_R, 1, IN1_R, IN2_R, r, INVERT_RIGHT);
}

void stopMotors() { setMotors(0, 0); }             // thả trôi (coast)

// Phanh: hai chân IN cùng mức HIGH + EN full -> L298N đoản mạch cuộn dây, dừng nhanh
void brakeMotors() {
  digitalWrite(IN1_L, HIGH); digitalWrite(IN2_L, HIGH); pwmWrite(EN_L, 0, 255);
  digitalWrite(IN1_R, HIGH); digitalWrite(IN2_R, HIGH); pwmWrite(EN_R, 1, 255);
}

// ============================== HC-SR04 ===============================
void IRAM_ATTR isrEcho() {
  if (digitalRead(ECHO_PIN)) {
    echoRiseUs = micros();
    echoRising = true;
  } else if (echoRising) {
    echoWidthUs = micros() - echoRiseUs;
    echoRising  = false;
    echoDone    = true;
  }
}

void usReset() {
  noInterrupts();
  echoDone = false;
  echoRising = false;
  interrupts();
  usWaiting = false;
  obstacleCount = 0;
  obstacle = false;
  distCm = 999;
  usTrigMs = millis();
}

void usProcess(float cm) {
  distCm = cm;
  if (cm < OBSTACLE_CM) { if (obstacleCount < OBSTACLE_HITS + 2) obstacleCount++; }
  else                  { if (obstacleCount > 0) obstacleCount--; }
  obstacle = (obstacleCount >= OBSTACLE_HITS);
}

void updateObstacle(uint32_t ms) {
  if (usWaiting) {
    if (echoDone) {
      uint32_t w;
      noInterrupts(); w = echoWidthUs; echoDone = false; interrupts();
      usWaiting = false;
      if (w < US_MIN_WIDTH || w > 23200) usProcess(999.0f);   // nhiễu hoặc ngoài tầm
      else                               usProcess(w * 0.0343f / 2.0f);
    } else if (ms - usTrigMs > 30) {
      usWaiting = false;
      echoRising = false;
      usProcess(999.0f);
    }
  } else if (ms - usTrigMs >= 60) {
    echoDone = false;
    echoRising = false;
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    usTrigMs = ms;
    usWaiting = true;
  }
}

// ============================== QTR-8A ================================
// Đọc bỏ 1 lần đầu (xả điện tích còn lại từ kênh ADC trước), rồi lấy trung bình 2 lần
uint16_t readOne(uint8_t pin) {
  analogRead(pin);
  return (analogRead(pin) + analogRead(pin)) / 2;
}

void readRaw(uint16_t *raw) {
  for (int i = 0; i < NUM_SENSORS; i++) raw[i] = readOne(SENSOR_PINS[i]);
}

// ---- Lưu/đọc hiệu chuẩn và thông số vào flash (còn nguyên khi mất điện) ----
Preferences prefs;

void saveCal() {
  prefs.begin("linebot", false);
  prefs.putBytes("calMin", calMin, sizeof(calMin));
  prefs.putBytes("calMax", calMax, sizeof(calMax));
  prefs.end();
}

bool loadCal() {
  prefs.begin("linebot", false);
  bool ok = prefs.getBytesLength("calMin") == sizeof(calMin) &&
            prefs.getBytesLength("calMax") == sizeof(calMax);
  if (ok) {
    prefs.getBytes("calMin", calMin, sizeof(calMin));
    prefs.getBytes("calMax", calMax, sizeof(calMax));
  }
  prefs.end();
  if (ok) calibrated = true;
  return ok;
}

void saveParams() {
  prefs.begin("linebot", false);
  prefs.putFloat("kp", Kp); prefs.putFloat("ki", Ki); prefs.putFloat("kd", Kd);
  prefs.putInt("base", baseSpeed); prefs.putInt("max", maxSpeed); prefs.putInt("lost", lostSpin);
  prefs.putInt("tspd", turnSpeed); prefs.putInt("tadv", turnAdvMs); prefs.putBool("corner", cornerMode);
  prefs.putInt("tfull", fullTurnMs); prefs.putInt("tcnt", fullTurnCnt);
  prefs.putInt("trim", motorTrim); prefs.putInt("cth", cornerTh); prefs.putInt("min", minSpeed);
  prefs.end();
}

void loadParams() {
  prefs.begin("linebot", false);
  Kp = prefs.getFloat("kp", Kp); Ki = prefs.getFloat("ki", Ki); Kd = prefs.getFloat("kd", Kd);
  baseSpeed = prefs.getInt("base", baseSpeed);
  maxSpeed  = prefs.getInt("max", maxSpeed);
  lostSpin  = prefs.getInt("lost", lostSpin);
  turnSpeed = prefs.getInt("tspd", turnSpeed);
  turnAdvMs = prefs.getInt("tadv", turnAdvMs);
  cornerMode = prefs.getBool("corner", cornerMode);
  fullTurnMs  = prefs.getInt("tfull", fullTurnMs);
  fullTurnCnt = prefs.getInt("tcnt", fullTurnCnt);
  motorTrim = prefs.getInt("trim", motorTrim);
  cornerTh  = prefs.getInt("cth", cornerTh);
  minSpeed  = prefs.getInt("min", minSpeed);
  prefs.end();
}

void resetCal() {
  for (int i = 0; i < NUM_SENSORS; i++) { calMin[i] = 4095; calMax[i] = 0; }
}

void calibrateStep() {
  uint16_t raw[NUM_SENSORS];
  readRaw(raw);
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (raw[i] < calMin[i]) calMin[i] = raw[i];
    if (raw[i] > calMax[i]) calMax[i] = raw[i];
  }
}

void runCalibration(bool spin) {
  Serial.println(F("Hieu chuan: quet xe qua lai tren line..."));
  stopMotors();
  resetCal();
  uint32_t t0 = millis();
  if (spin) setMotors(90, -90);
  while (millis() - t0 < CAL_TIME_MS) { calibrateStep(); delay(2); }
  stopMotors();
  bool ok = true;
  for (int i = 0; i < NUM_SENSORS; i++) {
    bool bad = ((int)calMax[i] - (int)calMin[i]) < 200;
    if (bad) ok = false;
    Serial.printf("S%d (GPIO%u): min=%u max=%u%s\n", i + 1, SENSOR_PINS[i],
                  calMin[i], calMax[i], bad ? "  <-- DAI HEP, kiem tra day/khoang cach/quet lai" : "");
  }
  calibrated = true;
  saveCal();                                       // nhớ lại cho lần bật nguồn sau
  Serial.println(ok ? F("Xong. Gui 's' de chay.")
                    : F("Xong nhung co cam bien loi (xem tren). Nen gui 'c' lai."));
}

int readPosition(bool &onLine) {
  uint16_t raw[NUM_SENSORS];
  readRaw(raw);
  long wsum = 0, sum = 0;
  int  maxV = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    int range = (int)calMax[i] - (int)calMin[i];
    int v = 0;
    if (range > 50) {
      v = ((int)raw[i] - (int)calMin[i]) * 1000 / range;
      v = constrain(v, 0, 1000);
      if (!BLACK_LINE) v = 1000 - v;               // chỉ đảo khi cảm biến có dải hợp lệ
    }
    sv[i] = v;
    if (v > maxV) maxV = v;
    if (v > 150) {
      wsum += (long)v * i * 1000;
      sum  += v;
    }
  }
  onLine = (maxV > 250 && sum > 0);
  curOnLine = onLine;
  if (!onLine) { curErr = 0; return 3500; }
  int pos = (int)(wsum / sum);
  int e = pos - 3500;
  curErr = (float)e;
  if (e < -400)      lastSide = -1;                // chỉ cập nhật khi lệch rõ, tránh nhảy qua lại ở giữa
  else if (e > 400)  lastSide = +1;
  return pos;
}

// ============================ ĐIỀU KHIỂN ==============================
void dbgEvent(const __FlashStringHelper *s) { if (debugOn) Serial.println(s); }

void resetPid() {
  integral = 0;
  derivFilt = 0;
  havePrev = false;
}

// Tiến độ xoay (xung encoder trung bình hai bánh) kể từ lúc bắt đầu SEARCH
int32_t spinProgress() {
#if USE_ENCODER
  noInterrupts(); int32_t a = encL, b = encR; interrupts();
  return (abs(a - searchEncL0) + abs(b - searchEncR0)) / 2;
#else
  return 0;
#endif
}

bool searchFullTurnDone(uint32_t nowMs) {
#if USE_ENCODER
  if (fullTurnCnt > 0) return spinProgress() >= fullTurnCnt;
#endif
  return nowMs - modeStartMs >= (uint32_t)fullTurnMs;
}

// Quay lại FOLLOW và tăng tốc dần để bám lại line êm
void startSettle(uint32_t nowMs) {
  rmode = RM_FOLLOW;
  settleStartMs = nowMs;
  wasLost = false;
  cornerCnt = 0;
  resetPid();
}

void startSearch(uint32_t nowMs) {
  rmode = RM_SEARCH;
  modeStartMs = nowMs;
  turnDir = (lastSide >= 0) ? +1 : -1;             // xoay về phía line thấy lần cuối (chưa biết -> phải)
  wasLost = false;
#if USE_ENCODER
  noInterrupts(); searchEncL0 = encL; searchEncR0 = encR; interrupts();
#endif
  resetPid();
  dbgEvent(F("MAT LINE -> SEARCH"));
}

// ========================== NHẬT KÝ LẦN CHẠY ==========================
// Ghi vào RAM khi xe chạy (Wi-Fi tắt nên đọc đủ 8 cảm biến), xem lại trên web.
struct LogRec {
  uint32_t t;
  uint16_t s[NUM_SENSORS];
  int16_t  err, spL, spR;
  uint8_t  mode, online;
};
LogRec   logBuf[LOG_CAPACITY];
int      logHead = 0, logCount = 0;
uint32_t logT0 = 0, logLastMs = 0;

void logReset(uint32_t ms) { logHead = 0; logCount = 0; logT0 = ms; logLastMs = ms - LOG_PERIOD_MS; }

void logStep(uint32_t ms) {
  if (ms - logLastMs < LOG_PERIOD_MS) return;
  logLastMs = ms;
  LogRec &r = logBuf[logHead];
  r.t = ms - logT0;
  for (int i = 0; i < NUM_SENSORS; i++) r.s[i] = sv[i];
  r.err = (int16_t)curErr;
#if USE_ENCODER
  r.spL = (int16_t)speedL; r.spR = (int16_t)speedR;
#else
  r.spL = 0; r.spR = 0;
#endif
  r.mode = (uint8_t)rmode;
  r.online = curOnLine ? 1 : 0;
  logHead = (logHead + 1) % LOG_CAPACITY;
  if (logCount < LOG_CAPACITY) logCount++;
}

void startRun() {
  logReset(millis());
  resetPid();
  usReset();
  lastSide = 0;
  rmode = RM_FOLLOW;
  wasLost = false;
  cornerCnt = 0;
  cornerHoldUntil = 0;
  settleStartMs = millis();                        // xuất phát êm
  obsPrinted = false;
  state = RUNNING;
}

void controlStep() {
  bool onLine;
  int pos = readPosition(onLine);
  uint32_t nowMs = millis();
  float err = (float)pos - 3500.0f;

  // ---- Vật cản: phanh, hủy mọi thao tác dở dang ----
  if (obstacle != obsPrinted) {
    obsPrinted = obstacle;
    if (obstacle) Serial.printf("VAT CAN: %.0f cm -> phanh\n", distCm);
    else          Serial.println(F("Het vat can"));
  }
  if (obstacle) {
    brakeMotors();
    resetPid();
    rmode = RM_FOLLOW;
    wasLost = false;
    return;
  }

  // ---- ADVANCE: đi thẳng cho trục bánh tới góc, rồi quyết định ----
  if (rmode == RM_ADVANCE) {
    setMotors(TURN_FWD_SPEED + motorTrim, TURN_FWD_SPEED - motorTrim);
    if (nowMs - modeStartMs >= (uint32_t)turnAdvMs) {
      bool frontOn = sv[3] > 400 || sv[4] > 400;
      if (frontOn) {                               // phía trước vẫn còn line: không phải góc cụt
        cornerHoldUntil = nowMs + CORNER_HOLD_MS;
        startSettle(nowMs);
        dbgEvent(F("NGA RE/CUA THOAI -> di thang"));
      } else {                                     // hết line: góc 90 độ -> xoay
        rmode = RM_TURN;
        modeStartMs = nowMs;
        dbgEvent(F("GOC 90 -> TURN"));
      }
    }
    return;
  }

  // ---- TURN: xoay tại chỗ tới khi line về giữa ----
  if (rmode == RM_TURN) {
    uint32_t t = nowMs - modeStartMs;
    if (onLine && fabsf(err) < CENTER_BAND && t > 40) {
      startSettle(nowMs);
      dbgEvent(F("TURN xong"));
      return;
    }
    if (t > TURN_MAX_MS) { startSearch(nowMs); return; }
    int spd = (onLine && fabsf(err) < 1800.0f) ? (turnSpeed * 6 / 10) : turnSpeed;   // gần giữa thì chậm lại, tránh lố
    setMotors(turnDir * spd, -turnDir * spd);
    return;
  }

  // ---- SEARCH: xoay tối đa một vòng tìm line ----
  if (rmode == RM_SEARCH) {
    if (onLine && fabsf(err) < CENTER_BAND) {      // line đã về giữa mũi xe
      startSettle(nowMs);
      dbgEvent(F("SEARCH: tim thay line"));
      return;
    }
    if (searchFullTurnDone(nowMs)) {               // đủ một vòng mà không thấy
      brakeMotors();
      state = IDLE;
      rmode = RM_FOLLOW;
      Serial.println(F("KHONG TIM THAY LINE sau 1 vong -> DUNG. Dat xe len line, gui 's'."));
      return;
    }
    int spd = onLine ? (lostSpin * 6 / 10) : lostSpin;   // đã thấy line (chưa giữa) thì xoay chậm
    setMotors(turnDir * spd, -turnDir * spd);
    return;
  }

  // ================= FOLLOW =================
  if (!onLine) {
    if (!wasLost) { wasLost = true; lostSinceMs = nowMs; }
    if (nowMs - lostSinceMs < LOST_GRACE_MS) return;     // mất thoáng qua: giữ lệnh motor cũ
    startSearch(nowMs);
    return;
  }
  wasLost = false;

  // Phát hiện góc gắt: 2 cảm biến ngoài cùng MỘT bên đen, bên kia trắng
  if (cornerMode && nowMs >= cornerHoldUntil) {
    bool leftHit  = sv[0] > cornerTh && sv[1] > cornerTh;
    bool rightHit = sv[7] > cornerTh && sv[6] > cornerTh;
    bool leftAny  = sv[0] > cornerTh || sv[1] > cornerTh;
    bool rightAny = sv[7] > cornerTh || sv[6] > cornerTh;
    if ((leftHit && !rightAny) || (rightHit && !leftAny)) {
      if (++cornerCnt >= CORNER_CONFIRM) {
        cornerCnt = 0;
        turnDir = leftHit ? -1 : +1;
        lastSide = turnDir;
        rmode = RM_ADVANCE;
        modeStartMs = nowMs;
        resetPid();
        setMotors(TURN_FWD_SPEED + motorTrim, TURN_FWD_SPEED - motorTrim);
        return;
      }
    } else {
      cornerCnt = 0;
    }
  }

  // PD bám line
  if (!havePrev) { lastErr = err; havePrev = true; }
  integral = constrain(integral + err, -20000.0f, 20000.0f);
  float deriv = err - lastErr;
  lastErr = err;
  derivFilt += DERIV_ALPHA * (deriv - derivFilt);  // lọc thông thấp, giảm giật do lượng tử ADC

  float corr = Kp * err + Ki * integral + Kd * derivFilt;

  float slow = 1.0f - 0.25f * fabsf(err) / 3500.0f;      // lệch nhiều thì giảm tốc
  float ramp = 1.0f;
  uint32_t sinceSettle = nowMs - settleStartMs;
  if (sinceSettle < SETTLE_MS) ramp = 0.6f + 0.4f * (float)sinceSettle / (float)SETTLE_MS;
  int base = (int)(baseSpeed * ramp * slow);

  int l = constrain(base + (int)corr, minSpeed, maxSpeed);
  int r = constrain(base - (int)corr, minSpeed, maxSpeed);
  setMotors(l + motorTrim, r - motorTrim);
}

// ============================== LỆNH CHUNG =============================
void printParams() {
  Serial.printf("Kp=%.4f Ki=%.5f Kd=%.3f base=%d max=%d min=%d lost=%d trim=%d | corner=%d cth=%d tspd=%d tadv=%d | tfull=%d tcnt=%d\n",
                Kp, Ki, Kd, baseSpeed, maxSpeed, minSpeed, lostSpin, motorTrim,
                (int)cornerMode, cornerTh, turnSpeed, turnAdvMs, fullTurnMs, fullTurnCnt);
}

// Dùng chung cho Serial và web; giới hạn giá trị tại một chỗ
bool setParam(const char *key, float v) {
  if      (!strcmp(key, "kp"))     Kp = max(0.0f, v);
  else if (!strcmp(key, "ki"))     Ki = max(0.0f, v);
  else if (!strcmp(key, "kd"))     Kd = max(0.0f, v);
  else if (!strcmp(key, "base"))   baseSpeed = constrain((int)v, 0, 255);
  else if (!strcmp(key, "max"))    maxSpeed  = constrain((int)v, 0, 255);
  else if (!strcmp(key, "min"))    minSpeed  = constrain((int)v, -255, 0);
  else if (!strcmp(key, "lost"))   lostSpin  = constrain((int)v, 0, 255);
  else if (!strcmp(key, "trim"))   motorTrim = constrain((int)v, -60, 60);
  else if (!strcmp(key, "tspd"))   turnSpeed = constrain((int)v, 0, 255);
  else if (!strcmp(key, "tadv"))   turnAdvMs = constrain((int)v, 0, 500);
  else if (!strcmp(key, "corner")) cornerMode = (v != 0);
  else if (!strcmp(key, "cth"))    cornerTh = constrain((int)v, 0, 4500);
  else if (!strcmp(key, "tfull"))  fullTurnMs  = constrain((int)v, 200, 10000);
  else if (!strcmp(key, "tcnt"))   fullTurnCnt = max(0, (int)v);
  else return false;
  if (baseSpeed > maxSpeed) baseSpeed = maxSpeed;
  return true;
}

void stopAll() {
  startPending = false;
  state = IDLE;
  rmode = RM_FOLLOW;
  brakeMotors();
  Serial.println(F("STOP"));
}

void scheduleStart(uint32_t delayMs) {
  if (!calibrated) { Serial.println(F("Chua hieu chuan! Gui 'c' hoac hieu chuan tren web.")); return; }
  stopMotors();
  startPending = true;
  startAtMs = millis() + delayMs;
  Serial.printf("Chay sau %lu ms\n", (unsigned long)delayMs);
}

// ============================== WEB / WI-FI ============================
WebServer server(80);

enum WebAction { WA_NONE, WA_EXIT, WA_RUN, WA_CAL };
WebAction webAction = WA_NONE;                     // thực hiện trễ để kịp gửi phản hồi về điện thoại
uint32_t  webActionMs = 0;

uint16_t snapSv[NUM_SENSORS];                      // ảnh chụp 8 cảm biến ngay trước khi bật Wi-Fi
int      snapErr = 0;
bool     snapOnLine = false, snapValid = false;

bool isAdc2(uint8_t pin) {
  const uint8_t adc2[] = {0, 2, 4, 12, 13, 14, 15, 25, 26, 27};
  for (uint8_t p : adc2) if (p == pin) return true;
  return false;
}

void wifiStart() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.begin();
  configMode = true;
  Serial.printf("CONFIG: Wi-Fi '%s' (mat khau %s) -> http://%s\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
}

void wifiStop() {
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);                             // trả ADC2 lại cho cảm biến
  delay(100);
  configMode = false;
  Serial.println(F("Da tat Wi-Fi."));
}

void enterConfig() {
  if (configMode) return;
  startPending = false;
  state = IDLE;
  stopMotors();
  snapValid = calibrated;
  if (calibrated) {
    int keepSide = lastSide;
    readPosition(snapOnLine);
    lastSide = keepSide;
    for (int i = 0; i < NUM_SENSORS; i++) snapSv[i] = sv[i];
    snapErr = (int)curErr;
  }
  usReset();
  webAction = WA_NONE;
  wifiStart();
}

void exitConfig() {
  if (!configMode) return;
  webAction = WA_NONE;
  stopMotors();
  wifiStop();
}

// Đọc cảm biến khi Wi-Fi bật: bỏ qua chân ADC2 (trả -1)
void liveSensors(int *out) {
  for (int i = 0; i < NUM_SENSORS; i++) {
    out[i] = -1;
    if (isAdc2(SENSOR_PINS[i])) continue;
    int raw = readOne(SENSOR_PINS[i]);
    int range = (int)calMax[i] - (int)calMin[i];
    int v = 0;
    if (calibrated && range > 50) {
      v = constrain((raw - (int)calMin[i]) * 1000 / range, 0, 1000);
      if (!BLACK_LINE) v = 1000 - v;
    }
    out[i] = v;
  }
}

void handleRoot() { server.send_P(200, "text/html; charset=utf-8", WEB_PAGE); }

void handleData() {
  int v[NUM_SENSORS];
  liveSensors(v);
  long wsum = 0, sum = 0;
  int  maxV = 0;
  bool allReadable = true;
  String j = F("{\"s\":[");
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (i) j += ',';
    j += v[i];
    if (v[i] < 0) allReadable = false;
    if (v[i] > maxV) maxV = v[i];
    if (v[i] > 150) { wsum += (long)v[i] * i * 1000; sum += v[i]; }
  }
  j += F("],\"err\":");
  // Lỗi chỉ đúng khi đọc được đủ 8 cảm biến
  if (allReadable && calibrated && maxV > 250 && sum > 0) j += (int)(wsum / sum) - 3500;
  else j += F("null");
#if USE_ENCODER
  noInterrupts(); int32_t a = encL, b = encR; interrupts();
  j += ",\"encL\":" + String(a) + ",\"encR\":" + String(b);
  j += ",\"spdL\":" + String(speedL) + ",\"spdR\":" + String(speedR);
#else
  j += F(",\"encL\":0,\"encR\":0,\"spdL\":0,\"spdR\":0");
#endif
  j += ",\"dist\":" + String(distCm, 0);
  j += ",\"cal\":" + String(calibrated ? "true" : "false");
  j += F(",\"bad\":[");
  bool first = true;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (calibrated && ((int)calMax[i] - (int)calMin[i]) < 200) {
      if (!first) j += ',';
      j += i + 1;
      first = false;
    }
  }
  j += F("],\"snap\":");
  if (snapValid) {
    j += F("{\"s\":[");
    for (int i = 0; i < NUM_SENSORS; i++) { if (i) j += ','; j += snapSv[i]; }
    j += "],\"err\":" + (snapOnLine ? String(snapErr) : String("null")) + "}";
  } else j += F("null");
  j += '}';
  server.send(200, "application/json", j);
}

void handleParams() {
  char buf[360];
  snprintf(buf, sizeof(buf),
    "{\"kp\":%.4f,\"ki\":%.5f,\"kd\":%.3f,\"base\":%d,\"max\":%d,\"min\":%d,\"lost\":%d,\"trim\":%d,"
    "\"corner\":%d,\"cth\":%d,\"tspd\":%d,\"tadv\":%d,\"tfull\":%d,\"tcnt\":%d}",
    Kp, Ki, Kd, baseSpeed, maxSpeed, minSpeed, lostSpin, motorTrim,
    (int)cornerMode, cornerTh, turnSpeed, turnAdvMs, fullTurnMs, fullTurnCnt);
  server.send(200, "application/json", buf);
}

void handleSave() {
  // max trước base để base không bị cắt theo max cũ
  if (server.hasArg("max")) setParam("max", server.arg("max").toFloat());
  for (int i = 0; i < server.args(); i++) {
    String k = server.argName(i), val = server.arg(i);
    if (k == "then" || val.length() == 0) continue;
    setParam(k.c_str(), val.toFloat());
  }
  saveParams();
  printParams();
  handleParams();                                  // trả về giá trị thật (đã giới hạn)
  String then = server.arg("then");
  if (then == "exit")     { webAction = WA_EXIT; webActionMs = millis(); }
  else if (then == "run") { webAction = WA_RUN;  webActionMs = millis(); }
}

void handleCal() {
  server.send(200, "text/plain", "OK");
  webAction = WA_CAL;
  webActionMs = millis();
}

void handleLog() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  String chunk = F("t_ms,mode,online,err,s1,s2,s3,s4,s5,s6,s7,s8,encL,encR\n");
  int first = (logHead - logCount + LOG_CAPACITY) % LOG_CAPACITY;
  for (int n = 0; n < logCount; n++) {
    LogRec &r = logBuf[(first + n) % LOG_CAPACITY];
    char line[96];
    int len = snprintf(line, sizeof(line), "%lu,%u,%u,%d", (unsigned long)r.t, r.mode, r.online, r.err);
    for (int i = 0; i < NUM_SENSORS; i++) len += snprintf(line + len, sizeof(line) - len, ",%u", r.s[i]);
    snprintf(line + len, sizeof(line) - len, ",%d,%d\n", r.spL, r.spR);
    chunk += line;
    if (chunk.length() > 1200) { server.sendContent(chunk); chunk = ""; }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");                          // kết thúc truyền theo khối
}

void setupWebRoutes() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/data", HTTP_GET, handleData);
  server.on("/params", HTTP_GET, handleParams);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/cal", HTTP_POST, handleCal);
  server.on("/exit", HTTP_POST, []() {
    server.send(200, "text/plain", "OK");
    webAction = WA_EXIT; webActionMs = millis();
  });
  server.on("/log.csv", HTTP_GET, handleLog);
  server.onNotFound([]() { server.send(404, "text/plain", "404"); });
}

void handleWeb(uint32_t ms) {
  server.handleClient();
  if (webAction == WA_NONE || ms - webActionMs < 600) return;
  WebAction a = webAction;
  webAction = WA_NONE;
  if (a == WA_EXIT) exitConfig();
  else if (a == WA_RUN) { exitConfig(); scheduleStart(WEB_START_DELAY_MS); }
  else if (a == WA_CAL) {                          // phải tắt Wi-Fi thì mới đọc được ADC2
    exitConfig();
    delay(1500);                                   // thời gian chuẩn bị
    runCalibration(AUTO_CAL_SPIN);
    enterConfig();
  }
}

// ================================ NÚT BOOT =============================
void handleButton(uint32_t ms) {
  static bool     lastRaw = false, pressed = false, used = false;
  static uint32_t tChange = 0, tPress = 0;
  bool raw = digitalRead(BOOT_PIN) == LOW;
  if (raw != lastRaw) { lastRaw = raw; tChange = ms; }
  bool released = false;
  if (ms - tChange >= 30 && raw != pressed) {
    pressed = raw;
    if (pressed) {
      tPress = ms;
      used = false;
      if (state == RUNNING || startPending) { stopAll(); used = true; }   // dừng ngay khi vừa bấm
    } else released = true;
  }
  if (pressed && ms - tPress >= LONG_PRESS_MS && tPress != 0) {
    tPress = 0;                                    // mỗi lần giữ chỉ xử lý một lần
    used = true;
    if (configMode) exitConfig();
    else            enterConfig();
  }
  if (released && !used && !configMode) scheduleStart(BTN_START_DELAY_MS);
}

// ============================== SERIAL ================================
void processCommand(char *buf) {
  for (char *p = buf; *p; p++) *p = tolower((unsigned char)*p);

  if      (!strcmp(buf, "c"))   { exitConfig(); startPending = false; state = CALIBRATING; return; }
  else if (!strcmp(buf, "s"))   {
    exitConfig();
    startPending = false;
    if (!calibrated) Serial.println(F("Chua hieu chuan! Gui 'c' truoc."));
    else { startRun(); Serial.println(F("RUN")); }
    return;
  }
  else if (!strcmp(buf, "x"))   { stopAll(); return; }
  else if (!strcmp(buf, "web")) { if (configMode) exitConfig(); else enterConfig(); return; }
  else if (!strcmp(buf, "dbg")) {
    debugOn = !debugOn;
    Serial.println(debugOn ? F("DEBUG ON") : F("DEBUG OFF"));
    return;
  }
  else if (!strcmp(buf, "p"))   { printParams(); return; }
  else if (!strcmp(buf, "save")) { saveParams(); Serial.println(F("Da luu thong so vao flash.")); return; }
  else if (!strcmp(buf, "clear")) {
    prefs.begin("linebot", false); prefs.clear(); prefs.end();
    calibrated = false;
    Serial.println(F("Da xoa hieu chuan va thong so da luu."));
    return;
  }
  else if (!strcmp(buf, "test")) {                 // thử từng động cơ, mỗi bánh quay tới 1 giây
    startPending = false;
    state = IDLE;
    Serial.println(F("Test: banh TRAI quay toi..."));
    setMotors(150, 0); delay(1000);
    Serial.println(F("Test: banh PHAI quay toi..."));
    setMotors(0, 150); delay(1000);
    stopMotors();
    Serial.println(F("Xong test."));
    return;
  }
  else if (!strcmp(buf, "spin")) {                 // xoay phải 'tfull' ms: quan sát xem có đủ 1 vòng không
    startPending = false;
    state = IDLE;
    Serial.printf("Spin %d ms o toc do lost=%d ...\n", fullTurnMs, lostSpin);
#if USE_ENCODER
    noInterrupts(); int32_t a0 = encL, b0 = encR; interrupts();
#endif
    setMotors(lostSpin, -lostSpin);
    delay(fullTurnMs);
    brakeMotors();
#if USE_ENCODER
    noInterrupts(); int32_t a1 = encL, b1 = encR; interrupts();
    Serial.printf("Xung encoder: trai=%ld phai=%ld (trung binh %ld) -> neu dung 1 vong: 'tcnt %ld'\n",
                  (long)(a1 - a0), (long)(b1 - b0),
                  (long)((abs(a1 - a0) + abs(b1 - b0)) / 2), (long)((abs(a1 - a0) + abs(b1 - b0)) / 2));
#endif
    Serial.println(F("Xe xoay thieu -> tang tfull, xoay thua -> giam tfull."));
    return;
  }
  else if (!strcmp(buf, "raw")) {                  // in giá trị ADC thô của 8 cảm biến
    if (configMode) { Serial.println(F("Dang bat Wi-Fi: khong doc duoc ADC2. Gui 'web' de tat.")); return; }
    uint16_t raw[NUM_SENSORS];
    readRaw(raw);
    for (int i = 0; i < NUM_SENSORS; i++) Serial.printf("%4u ", raw[i]);
    Serial.printf("| dist=%.0f cm\n", distCm);
    return;
  }

  char key[16];
  float v;
  if (sscanf(buf, "%15s %f", key, &v) == 2 && setParam(key, v)) printParams();
  else Serial.println(F("Lenh khong hop le"));
}

void handleSerial() {
  static char    cmdBuf[32];
  static uint8_t cmdLen = 0;
  static bool    overflow = false;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (overflow) {                              // dòng quá dài: bỏ cả dòng, không xử lý phần đuôi
        Serial.println(F("Lenh qua dai"));
        overflow = false;
      } else if (cmdLen) {
        cmdBuf[cmdLen] = 0;
        processCommand(cmdBuf);
      }
      cmdLen = 0;
    } else if (!overflow) {
      if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = c;
      else overflow = true;
    }
  }
}

// ============================== SETUP/LOOP ============================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(IN1_L, OUTPUT); pinMode(IN2_L, OUTPUT);
  pinMode(IN1_R, OUTPUT); pinMode(IN2_R, OUTPUT);
  pwmBegin(EN_L, 0);
  pwmBegin(EN_R, 1);
  stopMotors();

  pinMode(BOOT_PIN, INPUT_PULLUP);
  WiFi.persistent(false);
  WiFi.mode(WIFI_OFF);
  setupWebRoutes();

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (int i = 0; i < NUM_SENSORS; i++) pinMode(SENSOR_PINS[i], INPUT);
  resetCal();

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), isrEcho, CHANGE);

#if USE_ENCODER
  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrR, RISING);
#endif

  loadParams();
  bool haveCal = loadCal();

  Serial.println(F("San sang. 'c' = hieu chuan, 's' = chay, 'x' = dung, 'save' = luu thong so."));
  Serial.println(F("Giu nut BOOT 1.5 s (hoac gui 'web') de cau hinh qua Wi-Fi."));
  printParams();

#if AUTO_START
  // Bật nguồn là tự chạy: đặt xe lên line, chờ START_DELAY_MS rồi xuất phát
  if (!haveCal) {
    // Không tự hiệu chuẩn: chỉ hiệu chuẩn khi người dùng gõ 'c'
    Serial.println(F("Chua co du lieu hieu chuan trong flash -> KHONG tu chay. Gui 'c' de hieu chuan."));
  } else {
    Serial.println(F("Da nap hieu chuan tu flash."));
    scheduleStart(START_DELAY_MS);                 // không dùng delay: bấm BOOT để hủy
  }
#else
  if (haveCal) Serial.println(F("Da nap hieu chuan tu flash."));
  else         Serial.println(F("Chua co du lieu hieu chuan trong flash. Gui 'c' de hieu chuan."));
#endif
}

void loop() {
  static uint32_t tNext = 0, tEnc = 0, tDbg = 0;
  handleSerial();
  handleButton(millis());
  if (configMode) handleWeb(millis());

  if (startPending && (int32_t)(millis() - startAtMs) >= 0) {
    startPending = false;
    startRun();
    Serial.println(F("RUN"));
  }

  if (state == CALIBRATING) {
    runCalibration(AUTO_CAL_SPIN);
    state = IDLE;
    return;
  }

  uint32_t now = micros();
  if ((int32_t)(now - tNext) < 0) return;
  tNext += LOOP_US;
  if ((int32_t)(now - tNext) > (int32_t)(10 * LOOP_US)) tNext = now + LOOP_US;

  uint32_t ms = millis();

#if USE_ENCODER
  if (ms - tEnc >= 50) {
    noInterrupts(); int32_t a = encL, b = encR; interrupts();
    speedL = a - lastEncL; speedR = b - lastEncR;
    lastEncL = a; lastEncR = b;
    tEnc = ms;
  }
#endif

  if (state == RUNNING) {
    updateObstacle(ms);
    controlStep();
    logStep(ms);
  } else if (configMode) {
    updateObstacle(ms);                            // để web hiển thị khoảng cách
  } else if (debugOn && calibrated) {
    bool dummy;
    readPosition(dummy);                           // cho phép xem cảm biến khi đang đứng yên
  }

  if (debugOn && !configMode && ms - tDbg >= 100) {
    tDbg = ms;
    for (int i = 0; i < NUM_SENSORS; i++) Serial.printf("%4u ", sv[i]);
#if USE_ENCODER
    Serial.printf("| m=%d err=%.0f dist=%.0f encL=%ld encR=%ld\n",
                  (int)rmode, curErr, distCm, (long)speedL, (long)speedR);
#else
    Serial.printf("| m=%d err=%.0f dist=%.0f\n", (int)rmode, curErr, distCm);
#endif
  }
}
