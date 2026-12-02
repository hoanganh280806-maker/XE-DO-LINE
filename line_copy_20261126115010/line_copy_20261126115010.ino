/*
  XE DÒ LINE ESP32 + L298N + QTR-8A + ENCODER   (BẢN V2)
  ------------------------------------------------------------
  Chức năng chạy:
   - Bám line PID, đi thẳng, cua mềm
   - Ngã 3 / ngã 4 : ƯU TIÊN RẼ PHẢI
       + có nhánh phải                         -> rẽ phải
       + chỉ có nhánh trái và hết line phía trước -> rẽ trái
       + chỉ có nhánh trái nhưng line đi thẳng    -> đi thẳng
   - Mất line (gap): chạy thẳng giữ hướng bằng encoder
   - Đường cụt (mất line quá GAP_MAX_MM): QUAY ĐẦU 180° rồi chạy tiếp
   - Đảo màu line: tự nhận lúc xuất phát + tự đảo khi đường đổi màu
   - Góc rẽ nhánh cấu hình được (BRANCH_ANGLE_R_DEG / BRANCH_ANGLE_L_DEG)

  Chức năng TEST (mở Serial Monitor 115200, chọn "Newline"):
     h         : hiện menu
     s         : test QTR-8A  (giá trị thô ADC, chuẩn hoá 0..1000, nhị phân, vị trí)
                 trong lúc test: p = đảo màu line, k = tự nhận màu, q = thoát
     e         : test ENCODER (mức xung A/B, số xung, số vòng, quãng đường)
                 trong lúc test: z = về 0, q = thoát
     m [pwm]   : test MOTOR + encoder (NHẤC BÁNH KHỎI MẶT ĐẤT), vd: m120
     a [độ]    : xoay tại chỗ theo góc, vd: a90  a-90  a45  a180   (dương = phải)
     u         : quay đầu 180°
     c         : học cảm biến (5 giây, quét xe qua lại ngang line) - TỰ LƯU vào flash
     x         : xoá dữ liệu học đã lưu
     b         : xem giá trị min/max đã học
     r         : chạy ngay (cần đã học cảm biến)
     v         : bật/tắt in trạng thái khi đang chạy
  Khi đang chạy: bấm BOOT hoặc gửi 1 ký tự bất kỳ để DỪNG.

  Cách chạy nhanh: bấm BOOT -> (lần đầu) học cảm biến 5s -> đặt xe vào vạch
  xuất phát -> bấm BOOT lần nữa -> xe chạy.
*/

#include <Arduino.h>
#include <math.h>
#include <Preferences.h>   // lưu dữ liệu học vào flash

// ======================= CHÂN KẾT NỐI (theo sơ đồ) =======================
// L298N - motor PHẢI (OUT1/OUT2)
const uint8_t PIN_ENA = 5,  PIN_IN1 = 18, PIN_IN2 = 19;
// L298N - motor TRÁI (OUT3/OUT4)
const uint8_t PIN_ENB = 21, PIN_IN3 = 23, PIN_IN4 = 22;

// Encoder
const uint8_t ENC_R_A = 17, ENC_R_B = 16;
const uint8_t ENC_L_A = 4,  ENC_L_B = 15;

// QTR-8A : OUT1..OUT8   (OUT1 trong sơ đồ ghi D39 trùng OUT2 -> giả định là D36)
const uint8_t SENSOR_PIN[8] = {39,33,34,25,35,26,32,27};

const uint8_t PIN_BTN = 0;   // nút BOOT
const uint8_t PIN_LED = 2;   // LED trên board

// ======================= THÔNG SỐ CƠ KHÍ (ĐO LẠI CHO XE CỦA BẠN) ==========
const float WHEEL_DIAMETER_MM = 45.0f;   // bánh 45mm
const float TICKS_PER_REV     = 360.0f;  // xung encoder / 1 vòng bánh (đo bằng lệnh 'e')
const float TRACK_WIDTH_MM    = 100.0f;  // khoảng cách 2 bánh (chỉnh bằng lệnh 'a360')
const float SENSOR_TO_AXLE_MM = 70.0f;   // từ mảng cảm biến tới trục bánh

// ======================= TÙY CHỌN ========================================
#define LINE_MODE        0      // 0 = tự nhận, 1 = line ĐEN nền trắng, 2 = line TRẮNG nền đen
#define SENSOR_REVERSED  false  // true nếu OUT1 nằm bên PHẢI xe
#define INVERT_L         false  // đảo chiều motor trái nếu quay ngược
#define INVERT_R         false  // đảo chiều motor phải nếu quay ngược
#define AUTO_SPIN_CALIB  false  // true: xe tự xoay để học cảm biến
#define ENABLE_UTURN     true   // true: gặp đường cụt thì quay đầu 180°
#define DEBUG_SERIAL     false  // in trạng thái khi chạy (có thể bật bằng lệnh 'v')

// góc của nhánh rẽ (90 = vuông góc). Có thể đặt 45, 60, 120...
const int BRANCH_ANGLE_R_DEG = 90;
const int BRANCH_ANGLE_L_DEG = 90;

// ======================= TỐC ĐỘ / PID (PWM 0..255) ========================
const int   BASE_SPEED   = 100;    // tốc độ đường thẳng
const int   MIN_SPEED    = 110;    // tốc độ khi cua gắt
const float KP           = 0.055f;
const float KD           = 0.40f;

const int   JUNC_SPEED   = 110;    // tốc độ khi qua ngã rẽ
const int   GAP_SPEED    = 130;    // tốc độ khi qua đoạn mất line
const int   TURN_SPEED   = 140;    // tốc độ xoay tại chỗ
const int   TURN_FINE    = 95;     // tốc độ xoay khi sắp tới đích
const int   RECOVER_SPEED= 110;

// ======================= THÔNG SỐ LOGIC ===================================
const float JUNC_PASS_MM   = 35.0f;   // quãng đi tiếp để vượt qua vạch ngang
const float IGNORE_MM      = 40.0f;   // sau rẽ/qua ngã không dò ngã mới trong quãng này
const float GAP_MAX_MM     = 250.0f;  // mất line quá xa -> đường cụt (quay đầu) / tìm line
const float GAP_CENTER_POS = 1500.0f; // lúc mất line mà |vị trí| < giá trị này => gap thẳng
const float TURN_MIN_FRAC  = 0.60f;   // phải xoay >= 60% góc mới bắt line
const float TURN_MAX_FRAC  = 1.25f;   // xoay quá 125% góc mà chưa thấy line -> bỏ
const unsigned long TURN_TIMEOUT_MS = 3500;
const unsigned long RECOVER_MS      = 900;
const unsigned long CAL_MS          = 5000;
const int   TRIM_K = 2;               // hệ số giữ thẳng bằng encoder

// ======================= BIẾN TOÀN CỤC ===================================
const int PWM_FREQ = 20000, PWM_BITS = 8;
const int CH_R = 0, CH_L = 1;

const float TICKS_PER_MM = TICKS_PER_REV / (PI * WHEEL_DIAMETER_MM);

volatile long encR = 0, encL = 0;

int  cmin[8], cmax[8];
int  rawv[8], norm[8], lv[8];
bool on[8];
int  onCount = 0;
float pos = 0, lastPos = 0, lastErr = 0;
bool lineIsHigh = true;        // true: line cho giá trị ADC cao hơn nền
bool calibrated = false;
Preferences prefs;
bool debugRun = DEBUG_SERIAL;

struct Mark { long r, l; };
Mark mGap, mJunc, mAxle, mTurn, mIgnore;

enum State { ST_RUN, ST_GAP, ST_RECOVER, ST_JPASS, ST_JAXLE, ST_TURN, ST_STOP };
State state = ST_STOP;

bool sawL = false, sawR = false;
int  turnDir = 0;              // +1 phải, -1 trái
int  turnAngleDeg = 90;        // góc của lần xoay đang thực hiện (tuyệt đối)
int  turnPhase = 0;
int  recSide = 1;
int  juncCnt = 0;
float gapLimit = GAP_MAX_MM;
bool uturnTried = false;
unsigned long tTurn = 0, tRecover = 0, tRunStart = 0;

// ======================= PWM / MOTOR =====================================
void pwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(CH_R, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_ENA, CH_R);
  ledcSetup(CH_L, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_ENB, CH_L);
#endif
}

void pwmWrite(uint8_t pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void driveMotor(int spd, uint8_t en, int ch, uint8_t inA, uint8_t inB, bool inv) {
  if (inv) spd = -spd;
  spd = constrain(spd, -255, 255);
  if (spd > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
  else if (spd < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); }
  else              { digitalWrite(inA, LOW);  digitalWrite(inB, LOW); }
  pwmWrite(en, ch, abs(spd));
}

void setMotors(int l, int r) {
  driveMotor(r, PIN_ENA, CH_R, PIN_IN1, PIN_IN2, INVERT_R);
  driveMotor(l, PIN_ENB, CH_L, PIN_IN3, PIN_IN4, INVERT_L);
}

void brakeMotors(int ms) {
  digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, HIGH);
  digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, HIGH);
  pwmWrite(PIN_ENA, CH_R, 255);
  pwmWrite(PIN_ENB, CH_L, 255);
  delay(ms);
  setMotors(0, 0);
}

// ======================= ENCODER =========================================
void IRAM_ATTR isrR() { if (digitalRead(ENC_R_B)) encR++; else encR--; }
void IRAM_ATTR isrL() { if (digitalRead(ENC_L_B)) encL++; else encL--; }

Mark getMark() { Mark m; m.r = encR; m.l = encL; return m; }

float distMm(const Mark &m) {
  long r = labs(encR - m.r), l = labs(encL - m.l);
  return (r + l) * 0.5f / TICKS_PER_MM;
}

// chạy thẳng, dùng encoder cân bằng 2 bánh
void driveStraight(int spd, const Mark &m) {
  long dR = labs(encR - m.r), dL = labs(encL - m.l);
  int trim = constrain((int)((dR - dL) * TRIM_K), -30, 30);
  setMotors(spd + trim, spd - trim);   // bánh phải nhanh hơn -> giảm phải, tăng trái
}

void spin(int s) { setMotors(s, -s); }  // s>0 xoay phải, s<0 xoay trái

// Xoay tại chỗ theo góc (độ). Dương = phải, âm = trái. Dùng encoder, chạy chậm dần khi sắp tới.
void turnAngle(float deg) {
  if (deg == 0) return;
  int dir = (deg > 0) ? 1 : -1;
  float arc = PI * TRACK_WIDTH_MM * fabsf(deg) / 360.0f;   // quãng mỗi bánh phải đi
  Mark m = getMark();
  unsigned long t0 = millis();
  while (true) {
    float rem = arc - distMm(m);
    if (rem <= 0) break;
    if (millis() - t0 > 6000) { Serial.println("[ANGLE] timeout"); break; }
    int s = TURN_FINE + (int)((TURN_SPEED - TURN_FINE) * constrain(rem / 30.0f, 0.0f, 1.0f));
    spin(dir * s);
    delay(1);
  }
  brakeMotors(80);
  Serial.printf("[ANGLE] yeu cau %.0f do, moi banh di %.1f / %.1f mm (encR=%ld encL=%ld)\n",
                deg, distMm(m), arc, (long)(encR - m.r), (long)(encL - m.l));
}

// ======================= CẢM BIẾN ========================================
void readSensors() {
  long sum = 0, w = 0;
  onCount = 0;
  for (int i = 0; i < 8; i++) {
    int ch = SENSOR_REVERSED ? (7 - i) : i;
    int raw = analogRead(SENSOR_PIN[ch]);
    rawv[i] = raw;
    int range = max(cmax[ch] - cmin[ch], 100);
    int n = constrain((long)(raw - cmin[ch]) * 1000L / range, 0, 1000);
    norm[i] = n;
    int v = lineIsHigh ? n : (1000 - n);
    lv[i] = v;
    on[i] = (v > 500);
    if (on[i]) onCount++;
    int vw = (v > 150) ? v : 0;          // lọc nhiễu nền khi tính vị trí
    sum += vw;
    w   += (long)vw * (i * 1000 - 3500);
  }
  if (sum > 0 && onCount > 0) pos = (float)w / (float)sum;   // -3500 (trái) .. +3500 (phải)
}

void calibrate() {
  for (int i = 0; i < 8; i++) { cmin[i] = 4095; cmax[i] = 0; }
  Serial.println("[CAL] dang hoc 5s - quet xe qua lai ngang line...");
  unsigned long t0 = millis();
  while (millis() - t0 < CAL_MS) {
    if (AUTO_SPIN_CALIB) {
      unsigned long ph = ((millis() - t0) / 400) % 4;
      spin((ph == 0 || ph == 3) ? -110 : 110);
    }
    for (int i = 0; i < 8; i++) {
      int v = analogRead(SENSOR_PIN[i]);
      if (v < cmin[i]) cmin[i] = v;
      if (v > cmax[i]) cmax[i] = v;
    }
    digitalWrite(PIN_LED, (millis() / 80) & 1);
    delay(3);
  }
  setMotors(0, 0);
  digitalWrite(PIN_LED, HIGH);
  calibrated = true;
  Serial.println("[CAL] xong");
  saveCal();
}

// Lưu / nạp giá trị học cảm biến vào flash (tắt điện không mất)
void saveCal() {
  prefs.begin("qtr", false);
  prefs.putBytes("min", cmin, sizeof(cmin));
  prefs.putBytes("max", cmax, sizeof(cmax));
  prefs.putBool("ok", true);
  prefs.end();
  Serial.println("[CAL] da luu vao flash");
}

bool loadCal() {
  prefs.begin("qtr", true);
  bool ok = prefs.getBool("ok", false);
  if (ok) {
    prefs.getBytes("min", cmin, sizeof(cmin));
    prefs.getBytes("max", cmax, sizeof(cmax));
  }
  prefs.end();
  if (!ok) return false;
  for (int i = 0; i < 8; i++) if (cmax[i] <= cmin[i]) return false;   // dữ liệu hỏng
  return true;
}

void eraseCal() {
  prefs.begin("qtr", false);
  prefs.clear();
  prefs.end();
  calibrated = false;
  for (int i = 0; i < 8; i++) { cmin[i] = 0; cmax[i] = 4095; }
  Serial.println("[CAL] da xoa du lieu hoc");
}

void printCal() {
  Serial.println("[CAL] cam bien : min .. max");
  for (int i = 0; i < 8; i++) Serial.printf("  S%d (OUT%d): %4d .. %4d\n", i + 1, i + 1, cmin[i], cmax[i]);
  if (!calibrated) Serial.println("  (chua hoc - dang dung mac dinh 0..4095)");
}

// Tự nhận màu line: line nằm giữa (cảm biến 3,4), nền ở 2 mép (0,1,6,7)
void detectPolarity() {
#if LINE_MODE == 1
  lineIsHigh = true;
#elif LINE_MODE == 2
  lineIsHigh = false;
#else
  lineIsHigh = true;               // để readSensors cho ra norm thuần
  float c = 0, o = 0;
  for (int k = 0; k < 20; k++) {
    readSensors();
    c += (norm[3] + norm[4]) * 0.5f;
    o += (norm[0] + norm[1] + norm[6] + norm[7]) * 0.25f;
    delay(5);
  }
  lineIsHigh = (c > o);
#endif
  Serial.println(lineIsHigh ? "[MAU] line DAM hon nen (gia tri ADC cao)" : "[MAU] line SANG hon nen (gia tri ADC thap)");
}

// ======================= NÚT BẤM =========================================
bool btnPressed() { return digitalRead(PIN_BTN) == LOW; }

void waitPress(int blinkMs) {
  while (btnPressed()) delay(10);
  while (!btnPressed()) { digitalWrite(PIN_LED, (millis() / blinkMs) & 1); delay(10); }
  while (btnPressed()) delay(10);
  delay(80);
}

// ======================= TEST ============================================
bool quitKey(char &c) {   // đọc 1 ký tự; trả true nếu là 'q'
  c = 0;
  if (Serial.available()) { c = Serial.read(); if (c == 'q' || c == 'Q') return true; }
  return false;
}

// Test QTR-8A: xem giá trị xung/analog trả về
void testSensors() {
  Serial.println("[TEST QTR-8A] q = thoat | p = dao mau line | k = tu nhan mau");
  Serial.println("RAW = ADC 12-bit (0..4095) | NORM = chuan hoa 0..1000 | BIN: 1 = thay line");
  while (true) {
    char c;
    if (quitKey(c)) break;
    if (c == 'p' || c == 'P') { lineIsHigh = !lineIsHigh; Serial.println(lineIsHigh ? "-> line DAM" : "-> line SANG"); }
    if (c == 'k' || c == 'K') detectPolarity();

    readSensors();
    Serial.print("RAW[");
    for (int i = 0; i < 8; i++) Serial.printf("%4d%s", rawv[i], i < 7 ? " " : "");
    Serial.print("] NORM[");
    for (int i = 0; i < 8; i++) Serial.printf("%4d%s", norm[i], i < 7 ? " " : "");
    Serial.print("] BIN=");
    for (int i = 0; i < 8; i++) Serial.print(on[i] ? '1' : '0');
    Serial.printf("  n=%d  pos=%+5.0f  %s\n", onCount, pos, lineIsHigh ? "line-dam" : "line-sang");
    digitalWrite(PIN_LED, onCount > 0);
    delay(100);
  }
  Serial.println("[TEST QTR-8A] thoat");
}

// Test encoder: xoay tay từng bánh, xem mức xung A/B và số xung đếm được
void testEncoders() {
  Serial.println("[TEST ENCODER] xoay TAY tung banh | z = ve 0 | q = thoat");
  Serial.printf("TICKS_PER_REV hien tai = %.0f  (xoay dung 1 vong banh, doc 'cnt' de hieu chinh)\n", TICKS_PER_REV);
  long lastR = encR, lastL = encL;
  while (true) {
    char c;
    if (quitKey(c)) break;
    if (c == 'z' || c == 'Z') { encR = 0; encL = 0; lastR = 0; lastL = 0; Serial.println("-> ve 0"); }
    long r = encR, l = encL;
    Serial.printf("PHAI: A=%d B=%d cnt=%7ld d=%+4ld (%.2f vong %.1fmm) | TRAI: A=%d B=%d cnt=%7ld d=%+4ld (%.2f vong %.1fmm)\n",
                  digitalRead(ENC_R_A), digitalRead(ENC_R_B), r, r - lastR, r / TICKS_PER_REV, r / TICKS_PER_MM,
                  digitalRead(ENC_L_A), digitalRead(ENC_L_B), l, l - lastL, l / TICKS_PER_REV, l / TICKS_PER_MM);
    lastR = r; lastL = l;
    delay(100);
  }
  Serial.println("[TEST ENCODER] thoat");
}

void motorStep(const char *name, bool right, int s) {
  long r0 = encR, l0 = encL;
  if (right) setMotors(0, s); else setMotors(s, 0);
  delay(1000);
  setMotors(0, 0);
  delay(400);
  Serial.printf("%-12s: encR=%+6ld  encL=%+6ld\n", name, (long)(encR - r0), (long)(encL - l0));
}

// Test motor: kiểm tra chiều quay + encoder đúng bên
void testMotors(int pwm) {
  pwm = constrain(pwm, 40, 255);
  Serial.printf("[TEST MOTOR] pwm=%d - NHAC BANH KHOI MAT DAT! bat dau sau 2s...\n", pwm);
  delay(2000);
  motorStep("PHAI toi", true,  pwm);
  motorStep("PHAI lui", true, -pwm);
  motorStep("TRAI toi", false,  pwm);
  motorStep("TRAI lui", false, -pwm);
  Serial.println("Kiem tra: 'toi' phai quay banh ve PHIA TRUOC xe, neu nguoc -> doi INVERT_R / INVERT_L.");
  Serial.println("Banh PHAI chay ma chi encL nhay (hoac nguoc lai) -> doi cheo day encoder / chan.");
}

// ======================= MENU / LỆNH =====================================
void printMenu() {
  Serial.println();
  Serial.println("=========== MENU ===========");
  Serial.println(" s       : test QTR-8A  (p dao mau, k tu nhan mau, q thoat)");
  Serial.println(" e       : test encoder (z ve 0, q thoat)");
  Serial.println(" m[pwm]  : test motor, vd m120 (nhac banh khoi dat)");
  Serial.println(" a[do]   : xoay goc, vd a90 a-90 a45 a180 (duong = phai)");
  Serial.println(" u       : quay dau 180");
  Serial.println(" c       : hoc lai cam bien (tu luu flash) | b : xem min/max | x : xoa du lieu hoc");
  Serial.println(" r       : chay ngay      | v : bat/tat in khi chay");
  Serial.println(" BOOT    : (lan dau) hoc cam bien -> dat xe -> BOOT -> chay");
  Serial.println("============================");
}

void startRun() {
  detectPolarity();
  for (int i = 0; i < 3; i++) { digitalWrite(PIN_LED, HIGH); delay(150); digitalWrite(PIN_LED, LOW); delay(150); }
  mIgnore = getMark();
  readSensors();
  lastPos = pos; lastErr = pos;
  juncCnt = 0;
  uturnTried = false;
  tRunStart = millis();
  state = ST_RUN;
  digitalWrite(PIN_LED, HIGH);
  Serial.println("[RUN] bat dau chay");
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  char c = tolower(line[0]);
  int arg = line.substring(1).toInt();
  switch (c) {
    case 'h': printMenu(); break;
    case 's': testSensors(); break;
    case 'e': testEncoders(); break;
    case 'm': testMotors(arg > 0 ? arg : 120); break;
    case 'a': turnAngle(arg == 0 ? 90 : arg); break;
    case 'u': turnAngle(180); break;
    case 'c': delay(1000); calibrate(); printCal(); break;
    case 'b': printCal(); break;
    case 'x': eraseCal(); break;
    case 'v': debugRun = !debugRun; Serial.println(debugRun ? "debug chay: BAT" : "debug chay: TAT"); break;
    case 'r':
      if (!calibrated) Serial.println("Chua hoc cam bien! Dung lenh 'c' hoac bam BOOT.");
      else startRun();
      break;
    default: Serial.println("Lenh khong hop le. Go 'h' de xem menu."); break;
  }
}

// ======================= HÀM HỖ TRỢ LOGIC ================================
void beginTurn() {
  brakeMotors(60);
  mTurn = getMark();
  turnPhase = 0;
  tTurn = millis();
  state = ST_TURN;
  Serial.printf("[RE] %s %d do\n", turnDir > 0 ? "PHAI" : "TRAI", turnAngleDeg);
}

void enterRecover(int side) {
  recSide = side;
  tRecover = millis();
  state = ST_RECOVER;
  Serial.println("[RECOVER] tim lai line");
}

// ======================= BÁM LINE + NHẬN NGÃ RẼ ==========================
void runLine() {
  // 1) Mất line
  if (onCount == 0) {
    if (fabsf(lastPos) < GAP_CENTER_POS) {          // đang giữa line -> đoạn đứt / đường cụt
      mGap = getMark();
      gapLimit = GAP_MAX_MM;
      state = ST_GAP;
      Serial.println("[GAP] mat line - chay thang");
    } else {                                         // văng khỏi line khi cua -> tìm lại
      enterRecover((lastPos > 0) ? 1 : -1);
    }
    return;
  }

  // 2) Nhận ngã 3 / ngã 4 / góc vuông: 3 cảm biến mép cùng sáng
  bool jr = on[5] && on[6] && on[7];
  bool jl = on[0] && on[1] && on[2];
  if ((jr || jl) && distMm(mIgnore) > IGNORE_MM) {
    if (++juncCnt >= 2) {
      sawL = jl; sawR = jr;
      mJunc = getMark();
      juncCnt = 0;
      state = ST_JPASS;
      Serial.println("[NGA] phat hien");
      return;
    }
  } else {
    juncCnt = 0;
  }

  // 3) PID bám line
  lastPos = pos;
  float err = pos;
  float d = err - lastErr;
  lastErr = err;
  float corr = KP * err + KD * d;

  float ramp = constrain((millis() - tRunStart) / 400.0f, 0.3f, 1.0f);
  int base = BASE_SPEED - (int)((BASE_SPEED - MIN_SPEED) * fabsf(err) / 3500.0f);
  base = (int)(base * ramp);

  setMotors(base + (int)corr, base - (int)corr);
}

// ======================= SETUP / LOOP ====================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(150);
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);

  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pwmInit();
  setMotors(0, 0);

  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrL, RISING);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  for (int i = 0; i < 8; i++) { cmin[i] = 0; cmax[i] = 4095; }   // mặc định khi chưa học

  if (loadCal()) {
    calibrated = true;
    Serial.println("[CAL] da nap du lieu hoc tu flash");
    printCal();
  }

  state = ST_STOP;
  printMenu();
  if (calibrated) Serial.println("San sang. Dat xe len vach xuat phat, bam BOOT de CHAY (muon hoc lai: go 'c').");
  else            Serial.println("Chua co du lieu hoc. Bam BOOT de hoc cam bien va chay.");
}

void loop() {
  // ---- Nút BOOT ----
  static bool prevBtn = false;
  static unsigned long lastBtn = 0;
  bool b = btnPressed();
  if (b && !prevBtn && millis() - lastBtn > 300) {
    lastBtn = millis();
    if (state == ST_STOP) {
      if (!calibrated) {
        while (btnPressed()) delay(10);
        delay(500);
        calibrate();
        printCal();
        Serial.println("Dat xe len vach xuat phat, bam BOOT de chay");
        waitPress(150);
      }
      startRun();
    } else {
      setMotors(0, 0);
      state = ST_STOP;
      digitalWrite(PIN_LED, LOW);
      Serial.println("[STOP] bam BOOT");
    }
  }
  prevBtn = b;

  // ---- Serial: lệnh khi đứng yên, dừng khẩn khi đang chạy ----
  if (Serial.available()) {
    if (state == ST_STOP) {
      String s = Serial.readStringUntil('\n');
      handleCommand(s);
    } else {
      while (Serial.available()) Serial.read();
      setMotors(0, 0);
      state = ST_STOP;
      digitalWrite(PIN_LED, LOW);
      Serial.println("[STOP] lenh Serial");
    }
  }

  // ---- Chu kỳ 4 ms ----
  static unsigned long lastLoop = 0;
  if (micros() - lastLoop < 4000) return;
  lastLoop = micros();

  if (state == ST_STOP) { setMotors(0, 0); return; }

  readSensors();

  if (debugRun) {
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint > 200) {
      lastPrint = millis();
      for (int i = 0; i < 8; i++) Serial.print(on[i] ? '1' : '0');
      Serial.printf("  pos=%+5.0f  st=%d\n", pos, (int)state);
    }
  }

  switch (state) {

    case ST_RUN:
      runLine();
      break;

    // ---- Đoạn mất line: chạy thẳng giữ hướng bằng encoder ----
    case ST_GAP:
      if (onCount > 0) {
        state = ST_RUN;
        uturnTried = false;
        mIgnore = getMark();
        lastPos = pos; lastErr = pos;
        break;
      }
      if (distMm(mGap) > gapLimit) {
        if (ENABLE_UTURN && !uturnTried) {            // ĐƯỜNG CỤT -> QUAY ĐẦU 180°
          uturnTried = true;
          turnDir = +1;
          turnAngleDeg = 180;
          Serial.println("[CUT] duong cut -> quay dau 180");
          beginTurn();
        } else {
          enterRecover((lastPos >= 0) ? 1 : -1);
        }
        break;
      }
      driveStraight(GAP_SPEED, mGap);
      break;

    // ---- Tìm lại line bằng cách xoay tại chỗ ----
    case ST_RECOVER: {
      unsigned long t = millis() - tRecover;
      if (on[3] || on[4]) {
        brakeMotors(30);
        state = ST_RUN;
        uturnTried = false;
        lastPos = pos; lastErr = pos;
        tRunStart = millis() - 300;
      } else if (t < RECOVER_MS)       spin(recSide * RECOVER_SPEED);
      else if (t < 3 * RECOVER_MS)     spin(-recSide * RECOVER_SPEED);
      else { setMotors(0, 0); state = ST_STOP; Serial.println("[STOP] khong tim thay line"); }
      break;
    }

    // ---- Đi tiếp qua vạch ngang để biết có line phía trước không ----
    case ST_JPASS: {
      if (on[5] && on[6] && on[7]) sawR = true;
      if (on[0] && on[1] && on[2]) sawL = true;
      driveStraight(JUNC_SPEED, mJunc);

      if (distMm(mJunc) >= JUNC_PASS_MM) {
        // Đi hết vạch mà vẫn gần như toàn bộ cảm biến sáng => ĐƯỜNG ĐÃ ĐỔI MÀU
        if (onCount >= 6) {
          lineIsHigh = !lineIsHigh;
          Serial.println("[MAU] duong doi mau -> dao line");
          state = ST_RUN;
          mIgnore = getMark();
          readSensors();
          lastPos = pos; lastErr = pos;
          break;
        }

        bool straight = on[3] || on[4];
        if (sawR)                    turnDir = +1;     // ƯU TIÊN RẼ PHẢI
        else if (sawL && !straight)  turnDir = -1;     // chỉ còn đường trái
        else                         turnDir = 0;      // đi thẳng

        if (turnDir == 0) {
          Serial.println("[NGA] di thang");
          state = ST_RUN;
          mIgnore = getMark();
          lastPos = pos; lastErr = pos;
        } else {
          turnAngleDeg = (turnDir > 0) ? BRANCH_ANGLE_R_DEG : BRANCH_ANGLE_L_DEG;
          if (SENSOR_TO_AXLE_MM > JUNC_PASS_MM) {
            mAxle = getMark();
            state = ST_JAXLE;
          } else {
            beginTurn();
          }
        }
      }
      break;
    }

    // ---- Đưa trục bánh xe vào tâm ngã rẽ rồi mới xoay ----
    case ST_JAXLE:
      driveStraight(JUNC_SPEED, mAxle);
      if (distMm(mAxle) >= (SENSOR_TO_AXLE_MM - JUNC_PASS_MM)) beginTurn();
      break;

    // ---- Xoay tại chỗ tới khi bắt được line mới (hoặc đủ góc) ----
    case ST_TURN: {
      float arcMm = PI * TRACK_WIDTH_MM * turnAngleDeg / 360.0f;
      float d = distMm(mTurn);
      if (turnPhase == 0) {
        spin(turnDir * TURN_SPEED);
        if (d >= arcMm * TURN_MIN_FRAC) turnPhase = 1;
      } else {
        spin(turnDir * TURN_FINE);
        if (on[3] || on[4]) {                          // bắt được line mới
          brakeMotors(40);
          state = ST_RUN;
          uturnTried = false;
          mIgnore = getMark();
          readSensors();
          lastPos = pos; lastErr = pos;
          tRunStart = millis() - 250;
          break;
        }
        if (d >= arcMm * TURN_MAX_FRAC) {              // xoay đủ góc mà chưa thấy line
          brakeMotors(40);
          if (turnAngleDeg >= 170) {                   // vừa quay đầu: chạy thẳng về phía line
            mGap = getMark();
            gapLimit = GAP_MAX_MM * 1.5f;
            state = ST_GAP;
            Serial.println("[CUT] da quay dau - chay thang tim line");
          } else {
            enterRecover(turnDir);
          }
          break;
        }
      }
      if (millis() - tTurn > TURN_TIMEOUT_MS) {
        setMotors(0, 0);
        state = ST_STOP;
        Serial.println("[STOP] xoay qua lau");
      }
      break;
    }

    case ST_STOP:
    default:
      setMotors(0, 0);
      break;
  }
}