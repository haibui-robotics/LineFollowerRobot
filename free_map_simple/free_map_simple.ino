/*
 1. Đọc 8 mắt IR + Đảo màu tự động (nền đen line trắng) + Lọc nhánh chữ Y
 2. Bám line PD + Tự giảm tốc khi vào cua gắt (ôm mượt cụm 6 cua R80)
 3. Phân biệt Góc vuông 90° / Góc nhọn với Ngã 3 chữ T bẫy / Ngã 4 chữ X
 4. Bắc cầu đoạn đứt line thẳng & Quét tìm line khi văng cua
 5. Tự dừng đích (ô trắng viền đen hoặc vạch đen dày >= 65mm) & Bảo vệ mất line

 NÚT BẤM (dùng chung dữ liệu Calib IR trong NVS "hrc2026"):
 - BTN_START (GPIO13): Nhấn ngắn = Chạy / Dừng khẩn cấp | Giữ 1s = Calib 8 mắt IR
 - BTN_MODE  (GPIO12): Nhấn ngắn = Đổi tốc độ (CHAM / VUA / NHANH)

 */

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <soc/gpio_reg.h>
#include <math.h>

// ================= 1. SƠ ĐỒ CHÂN & HẰNG SỐ CƠ KHÍ =================
const int LINE_PINS[8] = {36, 39, 34, 35, 32, 33, 25, 26};
const float WEIGHTS[8] = {-3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f};

const int AIN1 = 18, AIN2 = 21, PWMA = 14;   // Động cơ TRÁI (TB6612FNG)
const int BIN1 = 22, BIN2 = 19, PWMB = 27;   // Động cơ PHẢI
const int ENC_L_A = 4,  ENC_L_B = 5;         // Encoder TRÁI (chiều -1)
const int ENC_R_A = 16, ENC_R_B = 17;        // Encoder PHẢI (chiều +1)
const int I2C_SDA = 23, I2C_SCL = 15;        // OLED SSD1306 (0x3C)
const int BTN_START = 13, BTN_MODE = 12, LED_PIN = 2;

const float MM_PER_TICK      = (3.1415926f * 68.0f) / 408.3f; // Bánh 68mm, 408.3 xung/vòng
const float WHEEL_TRACK_MM   = 155.313f;     // Khoảng cách tâm 2 bánh
const float SENSOR_OFFSET_MM = 105.0f;       // Khoảng cách trục bánh -> thanh IR
const float COAST_MM         = 13.0f;        // Bù trôi quán tính khi phanh
const int   PWM_PIVOT_MIN    = 64;           // PWM tối thiểu thắng ma sát xoay

// 3 mức tốc độ đã hạ chuẩn cho động cơ 1650mm/s để ôm mượt 6 cua 
// {Tên, PWM nền, PWM tối đa, Kp, Kd}
struct ModeCfg { const char* name; int basePWM, maxPWM; float kp, kd; };
const ModeCfg MODES[3] = {
  {"CHAM",   90, 160, 20.0f, 15.0f},  // ~520 mm/s — cực êm, chắc chắn ăn gọn R80
  {"VUA",   112, 195, 22.0f, 20.0f},  // ~720 mm/s — tốc độ đẹp cho showoff
  {"NHANH", 132, 225, 25.0f, 28.0f}   // ~900 mm/s — chạy nhanh
};

// ================= 2. BIẾN TRẠNG THÁI (CHIA 4 NHÓM GỌN) =================
Preferences prefs;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledOk = false;

// (A) Chế độ chạy & Thời gian
bool isRunning = false;
int  modeIdx = 0;         // 0: CHAM | 1: VUA | 2: NHANH
unsigned long lastLoopUs = 0, runStartMs = 0, lastOledMs = 0;
int curBasePWM = 0;       // Tăng tốc mềm khi xuất phát

// (B) Cảm biến IR & Đảo màu
int   sMin[8] = {500,500,500,500,500,500,500,500};
int   sMax[8] = {3500,3500,3500,3500,3500,3500,3500,3500};
bool  inverted = false;
float invInMM = 0, invOutMM = 0;
struct SensorData {
  bool hasLine, leftL, rightL, leftEdge, rightEdge, tJunc, allDark;
  uint8_t activeCnt;
  float error;
} sr;

// (C) Encoder & Odometry
volatile int32_t encL = 0, encR = 0;
volatile uint8_t stEncL = 0, stEncR = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
DRAM_ATTR const int8_t QEM[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
int32_t prevL = 0, prevR = 0;
float distMM = 0, dsMM = 0, angleDeg = 0, cleanAngle = 0, speedMMS = 0;

// (D) PD bám line, Mất line, Góc 90° & Dừng đích
float lastErr = 0, dFilt = 0;
int   lastPwmL = 80, lastPwmR = 80;
int8_t recentEdgeDir = 0, lostDir = 1;
float  recentEdgeMM = -999, lostStartMM = 0, lostAngle = 0, lostErrSnap = 0;
bool   lostInit = false;
unsigned long lostStartMs = 0, noLineSinceMs = 0, offMatSinceMs = 0;

int8_t  pendDir = 0, turnDir = 0;       // pendDir: -1 trái | +1 phải | 2 chữ T
uint8_t pendLostCnt = 0, turnStage = 0; // turnStage: 0 bám line | 1 tiến | 15 phanh | 2 xoay | 25 góc nhọn
float   pendMM = 0, pendAngle = 0, turnAdvMM = 0, turnStartMM = 0, turnStartAng = 0, turnHoldAng = 0;
float   turnT = 0, brakeT = 0, postTurnMM = 999;

bool  finishBraking = false;
float finishStartMM = 0, allDarkMM = 0;
unsigned long finishStartMs = 0;
char  stopReason[20] = "READY";

// ================= 3. NGẮT ENCODER & ĐIỀU KHIỂN ĐỘNG CƠ =================
void IRAM_ATTR isrL() {
  portENTER_CRITICAL_ISR(&encMux);
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t c = (((in >> ENC_L_A) & 1U) << 1) | ((in >> ENC_L_B) & 1U);
  encL += QEM[(stEncL << 2) | c]; stEncL = c;
  portEXIT_CRITICAL_ISR(&encMux);
}
void IRAM_ATTR isrR() {
  portENTER_CRITICAL_ISR(&encMux);
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t c = (((in >> ENC_R_A) & 1U) << 1) | ((in >> ENC_R_B) & 1U);
  encR += QEM[(stEncR << 2) | c]; stEncR = c;
  portEXIT_CRITICAL_ISR(&encMux);
}

void setMotor(int pwmL, int pwmR) {
  pwmL = constrain(pwmL, -255, 255);
  pwmR = constrain(pwmR, -255, 255);
  // TB6612FNG: HIGH/HIGH là phanh khóa bánh (short brake)
  digitalWrite(AIN1, pwmL >= 0 ? HIGH : LOW); digitalWrite(AIN2, pwmL <= 0 ? HIGH : LOW);
  digitalWrite(BIN1, pwmR >= 0 ? HIGH : LOW); digitalWrite(BIN2, pwmR <= 0 ? HIGH : LOW);
  ledcWrite(PWMA, abs(pwmL));
  ledcWrite(PWMB, abs(pwmR));
  lastPwmL = pwmL; lastPwmR = pwmR;
}

void showBanner(const char* title, const char* l1, const char* l2) {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.fillRect(0, 0, 128, 15, SSD1306_WHITE);
  oled.setTextColor(SSD1306_BLACK); oled.setTextSize(1);
  oled.setCursor(6, 4); oled.print(title);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(4, 26); oled.print(l1);
  oled.setCursor(4, 44); oled.print(l2);
  oled.display();
}

// ================= 4. CALIB IR, BẮT ĐẦU & DỪNG XE =================
void stopRobot(const char* reason) {
  bool wasRun = isRunning;
  isRunning = false;
  turnStage = 0; pendDir = 0; finishBraking = false;
  setMotor(0, 0);
  digitalWrite(LED_PIN, LOW);
  strncpy(stopReason, reason, sizeof(stopReason) - 1);
  if (wasRun && distMM > 100.0f) {
    char l1[28]; snprintf(l1, sizeof(l1), "s=%.0fmm t=%.1fs", distMM, (millis() - runStartMs) * 0.001f);
    showBanner(reason, l1, MODES[modeIdx].name);
    lastOledMs = millis() + 1800;
  }
}

void calibrateIR() {
  stopRobot("CALIB");
  for (int i = 0; i < 8; i++) { sMin[i] = 4095; sMax[i] = 0; }
  showBanner("CALIB 8 MAT IR", "Quet qua line 3s...", "");
  unsigned long t0 = millis();
  while (millis() - t0 < 3000) {
    digitalWrite(LED_PIN, (millis() / 100) % 2);
    for (int i = 0; i < 8; i++) {
      int v = (analogRead(LINE_PINS[i]) + analogRead(LINE_PINS[i])) >> 1;
      if (v < sMin[i]) sMin[i] = v;
      if (v > sMax[i]) sMax[i] = v;
    }
    delay(2);
  }
  digitalWrite(LED_PIN, LOW);
  for (int i = 0; i < 8; i++) if (sMax[i] - sMin[i] < 150) { sMin[i] = 500; sMax[i] = 3500; }
  if (prefs.begin("hrc2026", false)) {
    prefs.putBytes("sMin", sMin, sizeof(sMin));
    prefs.putBytes("sMax", sMax, sizeof(sMax));
    prefs.end();
  }
  showBanner("CALIB XONG!", "Da luu vao NVS", "San sang chay!");
  lastOledMs = millis() + 1200;
}

void startRun() {
  portENTER_CRITICAL(&encMux); encL = encR = 0; portEXIT_CRITICAL(&encMux);
  prevL = prevR = 0; distMM = angleDeg = cleanAngle = speedMMS = 0;
  lastErr = dFilt = invInMM = invOutMM = allDarkMM = 0;
  inverted = lostInit = finishBraking = false;
  pendDir = turnDir = 0; pendLostCnt = turnStage = 0;
  brakeT = 0; postTurnMM = 999; recentEdgeDir = 0; recentEdgeMM = -999;
  noLineSinceMs = offMatSinceMs = 0; curBasePWM = PWM_PIVOT_MIN;
  lostStartMM = 0; lostStartMs = runStartMs = millis(); lastLoopUs = micros();
  isRunning = true;
  digitalWrite(LED_PIN, HIGH);
  showBanner("FREE MAP SHOWOFF", MODES[modeIdx].name, "Running 200Hz...");
}

// ================= 5. HÀM 1 & 2: ĐỌC ENCODER & 8 MẮT IR =================
void updateOdometry(float dt) {
  portENTER_CRITICAL(&encMux);
  int32_t cL = -encL, cR = encR; // ENC_L_SIGN = -1, ENC_R_SIGN = +1
  portEXIT_CRITICAL(&encMux);
  float dL = (cL - prevL) * MM_PER_TICK, dR = (cR - prevR) * MM_PER_TICK;
  prevL = cL; prevR = cR;

  dsMM = 0.5f * (dL + dR);
  angleDeg += ((dR - dL) / WHEEL_TRACK_MM) * 57.29578f;
  speedMMS = 0.35f * (dsMM / dt) + 0.65f * speedMMS;

  // Không cộng quãng đường khi đang xoay tại chỗ
  if (turnStage != 2 && turnStage != 25 && turnStage != 26) {
    distMM = max(0.0f, distMM + dsMM);
    postTurnMM += fabsf(dsMM);
  }
}

void readSensors() {
  sr = {};
  float dark[8];
  int darkCnt = 0;
  for (int i = 0; i < 8; i++) {
    int raw = (analogRead(LINE_PINS[i]) + analogRead(LINE_PINS[i])) >> 1;
    float norm = constrain((float)(raw - sMin[i]) / max(50, sMax[i] - sMin[i]), 0.0f, 1.0f);
    dark[i] = 1.0f - norm; // Line đen = ADC thấp -> dark cao
    if (dark[i] > 0.50f) darkCnt++;
  }

  // Đảo màu tự động theo quãng đường (22mm vào nền đen, 25mm thoát về nền trắng)
  bool lw = (dark[0] > 0.55f || dark[1] > 0.60f), rw = (dark[7] > 0.55f || dark[6] > 0.60f);
  bool midW = (dark[2] < 0.45f || dark[3] < 0.45f || dark[4] < 0.45f || dark[5] < 0.45f);
  bool outW = (dark[0] < 0.35f && dark[1] < 0.35f && dark[6] < 0.35f && dark[7] < 0.35f);
  if (!inverted) {
    if (lw && rw && midW && darkCnt >= 4 && darkCnt <= 7) { invInMM += fabsf(dsMM); if (invInMM >= 22.0f) { inverted = true; invInMM = 0; } }
    else invInMM = 0;
  } else {
    if (outW && darkCnt <= 3) { invOutMM += fabsf(dsMM); if (invOutMM >= 25.0f) { inverted = false; invOutMM = 0; } }
    else invOutMM = 0;
  }

  float s[8], sClean[8];
  for (int i = 0; i < 8; i++) {
    s[i] = inverted ? (1.0f - dark[i]) : dark[i];
    if (s[i] < 0.25f) s[i] = 0.0f;
  }
  // Chống nhiễu mép trắng ngoài khung đen khi ở vùng đảo màu
  if (inverted && (s[1] + s[2] + s[3] + s[4] + s[5] + s[6]) > 0.35f) {
    if (dark[1] > 0.50f) s[0] = 0.0f;
    if (dark[6] > 0.50f) s[7] = 0.0f;
  }
  for (int i = 0; i < 8; i++) sClean[i] = s[i];

  // Nếu có >= 2 cụm (ngã chữ Y), chỉ giữ cụm gần lastErr nhất để không giật lái
  int clS[4], clE[4], clCnt = 0; bool inCl = false;
  for (int i = 0; i < 8; i++) {
    if (s[i] > 0.40f) { if (!inCl && clCnt < 4) { clS[clCnt] = i; inCl = true; } if (inCl) clE[clCnt] = i; }
    else if (inCl) { clCnt++; inCl = false; }
  }
  if (inCl) clCnt++;
  if (clCnt >= 2) {
    int best = 0; float bestD = 999;
    for (int c = 0; c < clCnt; c++) {
      float d = fabsf(0.5f * (WEIGHTS[clS[c]] + WEIGHTS[clE[c]]) - lastErr);
      if (d < bestD) { bestD = d; best = c; }
    }
    for (int i = 0; i < 8; i++) if (i < clS[best] || i > clE[best]) sClean[i] = 0;
  }

  // Tính sai số trọng tâm mịn & các cờ hình học
  float sumW = 0, sumS = 0;
  for (int i = 0; i < 8; i++) {
    if (s[i] > 0.45f) sr.activeCnt++;
    sumW += WEIGHTS[i] * sClean[i]; sumS += sClean[i];
  }
  sr.tJunc     = !inverted && s[0] > 0.45f && s[7] > 0.45f && sr.activeCnt >= 5;
  sr.leftL     = !inverted && s[0] > 0.45f && s[1] > 0.45f && (s[2] > 0.40f || s[3] > 0.40f) && s[7] < 0.35f;
  sr.rightL    = !inverted && s[7] > 0.45f && s[6] > 0.45f && (s[5] > 0.40f || s[4] > 0.40f) && s[0] < 0.35f;
  sr.leftEdge  = s[0] > 0.50f && s[7] < 0.30f;
  sr.rightEdge = s[7] > 0.50f && s[0] < 0.30f;
  sr.allDark   = !inverted && darkCnt >= 7;
  if (sumS >= 0.40f && sr.activeCnt > 0) { sr.hasLine = true; sr.error = sumW / sumS; }

  // Lưu vết mép ngoài (chống nhận nhầm cua gắt R80 thành đứt line) & lọc góc thẳng sạch
  if (turnStage == 0) {
    if (sr.leftEdge)       { recentEdgeDir = -1; recentEdgeMM = distMM; }
    else if (sr.rightEdge) { recentEdgeDir = +1; recentEdgeMM = distMM; }
    if (pendDir == 0 && sr.hasLine && sr.activeCnt <= 3 && fabsf(sr.error) < 1.3f) {
      cleanAngle = (fabsf(angleDeg - cleanAngle) > 12.0f) ? angleDeg : (0.70f * cleanAngle + 0.30f * angleDeg);
    }
  }
}

// ================= 6. HÀM 3: AN TOÀN & DỪNG ĐÍCH =================
bool checkSafetyAndFinish() {
  // (1) Dừng đích: Vạch đen dày >= 65mm (sau khi đi > 1.2m) hoặc vào giữa Ô trắng Đích
  if (turnStage == 0 && !finishBraking && distMM > 1200.0f && sr.allDark) {
    allDarkMM += fabsf(dsMM);
    if (allDarkMM >= 65.0f) { stopRobot("FINISH!"); return true; }
  } else allDarkMM = 0;

  if (finishBraking) {
    // Khóa cứng dừng gọn giữa ô Finish (145mm hoặc tối đa 350ms), không bao giờ chạy xuyên qua sang vòng 2
    if ((distMM - finishStartMM) >= 145.0f || (millis() - finishStartMs) >= 350UL) {
      stopRobot("FINISH!"); return true;
    }
    int h = (int)(2.0f * (angleDeg - pendAngle));
    setMotor(82 + h, 82 - h); // Chạy chậm thẳng vào giữa ô Finish rồi dừng
    return true;
  }

  // (2) Bảo vệ an toàn: Tự ngắt motor nếu mất line > 1.2s hoặc nhấc xe (7-8 mắt đen > 0.45s)
  if (distMM > 80.0f) {
    if (!sr.hasLine) {
      if (noLineSinceMs == 0) noLineSinceMs = millis();
      else if (millis() - noLineSinceMs >= (turnStage ? 1800UL : 1200UL)) { stopRobot("NO LINE!"); return true; }
    } else noLineSinceMs = 0;

    if (distMM <= 1200.0f && sr.allDark) {
      if (offMatSinceMs == 0) offMatSinceMs = millis();
      else if (millis() - offMatSinceMs >= 450UL) { stopRobot("OFF MAT!"); return true; }
    } else offMatSinceMs = 0;
  } else { noLineSinceMs = offMatSinceMs = 0; }

  return false;
}

// ================= 7. HÀM 4: GÓC VUÔNG 90°, GÓC NHỌN & NGÃ 3 T / NGÃ 4 X =================
bool handleCorner90(float dt) {
  if (brakeT > 0) { brakeT -= dt; setMotor(0, 0); return true; } // Phanh tắt đà sau xoay

  // (A) Phát hiện vạch ngang & Khóa đi thẳng để phân biệt Góc 90° với Ngã T bẫy / Ngã X
  if (turnStage == 0) {
    if (!sr.hasLine) {
      if (pendDir == 1 || pendDir == -1) {
        if (++pendLostCnt >= 2) { // Mất line sau vạch ngang -> CHẮC CHẮN GÓC 90° / NHỌN!
          float rawAdv = SENSOR_OFFSET_MM - 12.0f - max(0.0f, distMM - pendMM) - COAST_MM;
          turnDir = pendDir; turnAdvMM = max(0.0f, rawAdv); turnHoldAng = pendAngle;
          turnStage = (rawAdv <= 8.0f) ? 15 : 1; turnT = 0; turnStartMM = distMM; turnStartAng = angleDeg;
          pendDir = pendLostCnt = 0;
        } else {
          int h = (int)(2.0f * (angleDeg - pendAngle)); setMotor(95 + h, 95 - h); return true;
        }
      } else if (pendDir == 2) { // Chữ T cụt -> Ô trắng Đích (nếu đã đi > 1.2m)
        if (++pendLostCnt >= 3) {
          if (distMM > 1200.0f) { finishBraking = true; finishStartMM = pendMM; finishStartMs = millis(); }
          pendDir = pendLostCnt = 0;
          return true;
        } else {
          int h = (int)(2.0f * (angleDeg - pendAngle)); setMotor(95 + h, 95 - h); return true;
        }
      }
    } else {
      pendLostCnt = 0;
      if (pendDir != 0 && (distMM - pendMM) >= 65.0f) pendDir = 0; // Còn line -> là Ngã T/X, đi thẳng qua!
      if ((pendDir == 1 || pendDir == -1) && sr.tJunc && (distMM - pendMM) < 25.0f) pendDir = 2;
      if (pendDir == 0 && !inverted && postTurnMM >= 25.0f) {
        if      (sr.tJunc)  { pendDir =  2; pendMM = distMM; pendAngle = cleanAngle; }
        else if (sr.leftL)  { pendDir = -1; pendMM = distMM; pendAngle = cleanAngle; }
        else if (sr.rightL) { pendDir = +1; pendMM = distMM; pendAngle = cleanAngle; }
      }
      if (pendDir != 0 && (sr.leftL || sr.rightL || sr.tJunc || sr.activeCnt >= 4)) {
        int h = (int)(2.0f * (angleDeg - pendAngle)); setMotor(98 + h, 98 - h); return true;
      }
    }
  }
  if (turnStage == 0) return false;

  // (B) Thực thi xoay 4 bước: 1 (tiến tâm góc) -> 15 (phanh) -> 2 (xoay 88°) -> 25 (quét góc nhọn)
  turnT += dt;
  int L = 0, R = 0; bool done = false;
  switch (turnStage) {
    case 1:
      if ((distMM - turnStartMM) >= turnAdvMM || turnT > 1.0f) { turnStage = 15; turnT = 0; }
      else { int h = (int)(2.0f * (angleDeg - turnHoldAng)); L = 92 + h; R = 92 - h; }
      break;
    case 15:
      if ((turnT >= 0.03f && fabsf(speedMMS) < 45.0f) || turnT >= 0.085f) { turnStage = 2; turnT = 0; turnStartAng = angleDeg; }
      break;
    case 2: {
      float rot = turnDir * (turnStartAng - angleDeg), rem = 88.0f - rot;
      if (rot >= 48.0f && sr.hasLine && sr.activeCnt <= 4 && fabsf(sr.error) < 1.3f) done = true;
      else if (rem <= 0.0f || turnT > 1.5f) { turnStage = 25; turnT = 0; }
      else { int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * rem), PWM_PIVOT_MIN, 130); L = turnDir * pv; R = -L; }
      break;
    }
    case 25: { // Quét tiếp cùng chiều bằng góc Encoder (tới 145° cho góc nhọn)
      float rot = turnDir * (turnStartAng - angleDeg);
      if (sr.hasLine && sr.activeCnt <= 4 && fabsf(sr.error) < 2.2f) done = true;
      else if (rot >= 145.0f || turnT > 0.45f) { turnStage = 26; turnT = 0; }
      else { int pv = PWM_PIVOT_MIN + 14; L = turnDir * pv; R = -L; }
      break;
    }
    case 26: // Đảo chiều quét ngược lại nếu bị xoay lố nhẹ góc 90°
      if ((sr.hasLine && sr.activeCnt <= 4 && fabsf(sr.error) < 2.2f) || turnT > 0.70f) done = true;
      else { int pv = PWM_PIVOT_MIN + 14; L = -turnDir * pv; R = -L; }
      break;
  }

  if (done) {
    turnStage = 0; brakeT = 0.045f; postTurnMM = 0; cleanAngle = angleDeg;
    lastErr = sr.hasLine ? sr.error : (turnDir * 3.5f);
    dFilt = 0; lostInit = false; recentEdgeDir = 0; curBasePWM = PWM_PIVOT_MIN;
    setMotor(0, 0); return true;
  }
  setMotor(L, R);
  return true;
}

// ================= 8. HÀM 5 & 6: BÁM LINE PD & XỬ LÝ MẤT LINE =================
void followLinePD() {
  lostStartMM = distMM; lostStartMs = millis(); lostInit = false;
  float rawD = constrain(sr.error - lastErr, -4.0f, 4.0f);
  lastErr = sr.error;
  dFilt = 0.38f * rawD + 0.62f * dFilt; // Lọc mượt khâu D

  // Tốc độ nền (tăng mềm khi xuất phát, hạ nhẹ khi đang chờ góc)
  int targetBase = MODES[modeIdx].basePWM;
  if (pendDir != 0) targetBase = min(targetBase, 95);
  curBasePWM = min(targetBase, curBasePWM + 3);

  // Tự giảm tốc mạnh khi vào cua gắt R80 (|error| càng lớn, tốc độ nền càng giảm)
  float ratio = min(1.0f, fabsf(sr.error) / 3.5f);
  int dynBase = max(45, curBasePWM - (int)(powf(ratio, 1.35f) * max(0, curBasePWM - 45)));

  // Tính góc lái PD (+ tăng lực 50% khi lệch sát mép |e| > 2.0)
  float corr = MODES[modeIdx].kp * sr.error + MODES[modeIdx].kd * dFilt;
  if (fabsf(sr.error) > 2.0f) corr *= 1.0f + 0.50f * min(1.0f, (fabsf(sr.error) - 2.0f) / 1.5f);

  // Trộn PWM + Chống bão hòa (bánh ngoài kịch maxPWM thì giảm thêm bánh trong)
  int maxP = MODES[modeIdx].maxPWM;
  int rawL = dynBase + (int)corr, rawR = dynBase - (int)corr;
  if (rawL > maxP)      { rawR -= (rawL - maxP); rawL = maxP; }
  else if (rawR > maxP) { rawL -= (rawR - maxP); rawR = maxP; }
  setMotor(constrain(rawL, -maxP, maxP), constrain(rawR, -maxP, maxP));
}

void handleLostLine() {
  bool hadEdge = (recentEdgeDir != 0) && ((distMM - recentEdgeMM) <= 45.0f);
  if (!lostInit) {
    lostInit = true;
    lostStartMM = distMM; lostStartMs = millis();
    lostAngle = angleDeg; lostErrSnap = lastErr;
    lostDir = hadEdge ? recentEdgeDir : ((lastErr >= 0) ? 1 : -1);
  }
  unsigned long lostMs = millis() - lostStartMs;
  float lostDist = fabsf(distMM - lostStartMM);

  // Nếu trước đó đang cân giữa line (không chạm mép s0/s7):
  // Đã chạy qua Start (>1.2m hoặc >3s) mà vào vùng trắng liên tục >= 65mm (hoặc >= 130ms)
  // -> CHẮC CHẮN ĐÃ VÀO Ô TRẮNG FINISH -> khóa finishBraking dừng gọn giữa ô, không sang vòng 2!
  bool pastStart = (distMM > 1200.0f) || ((millis() - runStartMs) > 3000UL);
  if (!hadEdge && fabsf(lostErrSnap) < 1.5f) {
    if (pastStart && (lostDist >= 65.0f || lostMs >= 130UL)) {
      finishBraking = true; finishStartMM = lostStartMM; finishStartMs = lostStartMs; pendAngle = lostAngle;
      return;
    }
    if (lostMs < 400 && lostDist < 150.0f) {
      int h = (int)(2.0f * (angleDeg - lostAngle));
      setMotor(85 + h, 85 - h);
      return;
    }
  }
  if (lostMs < 30) {
    setMotor(lastPwmL, lastPwmR); // Giữ lái cũ 30ms đầu
  } else {
    // Văng cua gắt -> xoay tại chỗ tìm lại line (450ms hướng cũ rồi đảo chiều)
    int8_t d = (lostMs < 480) ? lostDir : -lostDir;
    setMotor(d * (PWM_PIVOT_MIN + 28), -d * (PWM_PIVOT_MIN + 28));
  }
}

// ================= 9. NÚT NHẤN, OLED CHỜ, SETUP & LOOP 200 HZ =================
void handleButtons() {
  static uint8_t stopCnt = 0;
  static unsigned long lastStopChkMs = 0;
  if (isRunning) {
    if (millis() - lastStopChkMs >= 5) {
      lastStopChkMs = millis();
      if (digitalRead(BTN_START) == LOW) {
        if (++stopCnt >= 3) { stopRobot("E-STOP"); while (digitalRead(BTN_START) == LOW) delay(10); }
      } else stopCnt = 0;
    }
    return;
  }
  if (digitalRead(BTN_START) == LOW) {
    delay(25); unsigned long t0 = millis(); bool cal = false;
    while (digitalRead(BTN_START) == LOW) {
      if (millis() - t0 >= 1000) { cal = true; calibrateIR(); while (digitalRead(BTN_START) == LOW) delay(10); break; }
      delay(10);
    }
    if (!cal) { delay(300); startRun(); }
  }
  if (digitalRead(BTN_MODE) == LOW) {
    delay(30);
    if (digitalRead(BTN_MODE) == LOW) {
      modeIdx = (modeIdx + 1) % 3;
      char l1[24], l2[24];
      snprintf(l1, sizeof(l1), "-> M%d:%s", modeIdx + 1, MODES[modeIdx].name);
      snprintf(l2, sizeof(l2), "PWM:%d (Max:%d)", MODES[modeIdx].basePWM, MODES[modeIdx].maxPWM);
      showBanner("DOI CHE DO", l1, l2);
      lastOledMs = millis() + 600;
      for (int i = 0; i <= modeIdx; i++) {
        digitalWrite(LED_PIN, HIGH); delay(100);
        digitalWrite(LED_PIN, LOW);  delay(100);
      }
      while (digitalRead(BTN_MODE) == LOW) delay(10);
      delay(40); // Chống dội lúc nhả nút
    }
  }
}

void showIdleOLED() {
  if (!oledOk || (long)(millis() - lastOledMs) < 150L) return;
  lastOledMs = millis();
  readSensors();
  char l1[24], l2[24];
  snprintf(l1, sizeof(l1), "M%d:%-5s PWM:%d", modeIdx + 1, MODES[modeIdx].name, MODES[modeIdx].basePWM);
  snprintf(l2, sizeof(l2), "Err:%+.1f Act:%u", sr.error, sr.activeCnt);
  showBanner(stopReason, l1, l2);
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  for (int i = 0; i < 8; i++) pinMode(LINE_PINS[i], INPUT);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(LED_PIN, OUTPUT); pinMode(BTN_START, INPUT_PULLUP); pinMode(BTN_MODE, INPUT_PULLUP);
  ledcAttach(PWMA, 5000, 8); ledcAttach(PWMB, 5000, 8); setMotor(0, 0);

  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  stEncL = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  stEncR = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrR, CHANGE);

  // Nạp lại dữ liệu Calib 8 mắt IR đã lưu chung trong NVS "hrc2026"
  if (prefs.begin("hrc2026", true)) {
    if (prefs.getBytesLength("sMin") == sizeof(sMin)) prefs.getBytes("sMin", sMin, sizeof(sMin));
    if (prefs.getBytesLength("sMax") == sizeof(sMax)) prefs.getBytes("sMax", sMax, sizeof(sMax));
    prefs.end();
  }

  Wire.begin(I2C_SDA, I2C_SCL); Wire.setClock(400000);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) { oled.setTextWrap(false); }
  showBanner("FREE MAP SHOWOFF", "San sang demo!", "M1:90 M2:112 M3:132");
  delay(600);
}

// ================= VÒNG LẶP CHÍNH 200 HZ (CHỈ 12 DÒNG CỰC GỌN!) =================
void loop() {
  handleButtons();
  if (!isRunning) { showIdleOLED(); return; }

  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs < 5000UL) return; // Khóa chu kỳ đúng 5ms (200 Hz)
  float dt = constrain((nowUs - lastLoopUs) * 1e-6f, 0.001f, 0.020f);
  lastLoopUs = nowUs;

  updateOdometry(dt);                    // 1. Đọc Encoder -> quãng đường & góc quay
  readSensors();                         // 2. Đọc 8 mắt IR + Đảo màu + Tính error

  if (checkSafetyAndFinish()) return;    // 3. An toàn mất line & Dừng Đích
  if (handleCorner90(dt))     return;    // 4. Tầng 1: Góc vuông 90° & Ngã T bẫy / X
  if (sr.hasLine) followLinePD();        // 5. Tầng 2: Bám line PD + Tự chậm cua R80
  else            handleLostLine();      // 6. Tầng 3: Bắc cầu đứt line / Tìm line
}