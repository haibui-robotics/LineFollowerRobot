/*
 * ============================================================================
 *  CODE 2: ROBOT DÒ LINE FREE MAP — ĐƠN GIẢN & HIỆU QUẢ NHẤT (V2.0)
 *  Chạy mọi bản đồ bất kỳ (không cần nhớ map trước):
 *   - Tự ước lượng độ cong (kappaLive) -> đường thẳng chạy nhanh, cua gắt (R80) tự chậm
 *   - Tự xử lý góc vuông 90°, góc nhọn 45°..145°, đi thẳng qua ngã 3 chữ T / ngã 4 X
 *   - Tự động Đảo màu (nền đen line trắng)
 *   - Tự bắc cầu đoạn đứt line thẳng & đứt line cong
 *   - Cảm biến VL53L0X: Dừng chờ (STOP) hoặc Né vòng quay lại line (AVD-R / AVD-L)
 *   - Dừng đích tự động: Ô trắng viền đen và/hoặc Vạch đen dày (>= 65mm)
 *   - Dùng chung dữ liệu Calib 8 mắt IR (NVS "hrc2026") với Code 1 (hust_final.ino)
 *
 *  PHẦN CỨNG: ESP32 (Arduino Core 3.x), 8 IR analog, 2 Encoder 4x, TB6612FNG
 *             (STBY nối cứng 3.3V), OLED SSD1306 (0x3C) + VL53L0X (0x29) trên
 *             I2C (SDA=GPIO23, SCL=GPIO15).
 *  NÚT BẤM:
 *   - BTN_START_CALIB (GPIO13): Nhấn ngắn = Chạy / Dừng khẩn cấp | Giữ 1s = Calib 8 mắt IR
 *   - BTN_MODE        (GPIO12): Nhấn ngắn = Đổi tốc độ (CHAM/VUA/NHANH)
 *                               Giữ 1s    = Đổi chế độ vật cản (OFF -> STOP -> AVD-R -> AVD-L)
 * ============================================================================
 */
/*
- Vân hành theo chu kì là 200Hz, 5ms/lần -> lấy dữ liệu từ cb-> ra lệnh đc vs tính toán kc 
-4 tầng ưu tiên
-Thuật toán PD -> chạy bám line, tại sao dùng thành phần I, enconder+ odometry-> tính toán khoảng cách xe đi, góc xoay của xe
-Phần cứng: line 8 mắt -> digital , analog 0-4095  lưu vào bộ nhớ ram của esp
            driver tb6612
-tầng xử lý:
   tầng 1: ô an toàn, dừng đích
   tầng 2:b góc vuông 90, góc nhón
   tầng 3: bám line PD, tự động giảm tốc theo hàm mũ
   tầng 4: mất line

*/
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_VL53L0X.h>
#include <driver/gpio.h>
#include <soc/soc.h>
#include <soc/gpio_reg.h>
#include <math.h>
#include <string.h>

// ================= 1. KIỂU DỮ LIỆU =================
struct SensorResult {
  bool     hasLine;
  bool     leftL;
  bool     rightL;
  bool     leftEdge;
  bool     rightEdge;
  bool     tJunction;
  bool     allDark;
  bool     invTransition;
  uint8_t  activeCount;
  float    error;
};

struct SpeedProfile {
  const char* name;
  float speedScale;
  int   maxPWM;
  float kp;
  float kd;
};

// ================= 2. CẤU HÌNH PHẦN CỨNG & THAM SỐ =================
const bool ENABLE_ENCODERS   = true;
const bool ACTIVE_ON_BLACK   = false; // false: line đen ADC THẤP, nền trắng CAO
const bool ENABLE_OLED       = true;
const bool ENABLE_VL53L0X    = true;
const bool ENABLE_AUTO_INVERT = true;
const bool USE_ENCODER_PI    = true;

// Tham số tinh chỉnh qua CLI & lưu NVS
float   FREE_BASE_SPEED   = 780.0f; // Tốc độ gốc mm/s (nhân theo Mode; lệnh fv=)
uint8_t FREE_FINISH_MODE  = 1;      // 0: Tắt | 1: Ô trắng viền đen + Vạch đen dày | 2: Chỉ vạch đen dày (fstop=)
uint8_t OBS_MODE          = 2;      // 0: Tắt | 1: Dừng chờ | 2: Né vòng (obs=)
int     OBS_TRIG_MM       = 250;    // VL53L0X cách đầu line ~80mm -> 260mm ≈ còn ~180mm trước đầu line (obsd=)
int8_t  OBS_SIDE          = 1;      // +1: né PHẢI | -1: né TRÁI (obsside=)
float   OBS_OUT_MM        = 130.0f; // Quãng đi chéo tách line (độ lệch ngang ~135mm; obsout=)
float   OBS_PASS_MM       = 130.0f; // Quãng đi song song vượt hộp (obspass=)
int     TOF_OFFSET_MM     = -20;    // Bù sai số tĩnh VL53L0X (tofoff=)

float SENSOR_OFFSET_MM    = 105.0f; // Khoảng cách trục động cơ -> dãy IR (mm, lệnh sensx=)
float CHAIN_COAST_MM      = 13.0f;
float A_BRAKE_MMSS        = 3800.0f;
float A_ACCEL_MMSS        = 3500.0f;
float S_STOP_FINISH_MM    = 155.0f;
float MAX_SPEED_MMS       = 1050.0f;
int   PWM_PIVOT_MIN       = 64;
float CURVE_EXP           = 1.35f;
float EDGE_BOOST_MAX      = 0.60f;

const float D_FILTER_ALPHA = 0.38f;
const float STRAIGHT_KP_SC = 0.86f;
const float VEL_EMA_ALPHA  = 0.35f;
const float HEAD_HOLD_KP   = 2.0f;
const unsigned long LOST_HOLD_MS    = 30;
const unsigned long LOST_STOP_MS    = 1200; // Quá 1.2s không có line (ngoài lúc né vật cản) -> tự dừng!
const unsigned long OFF_MAT_STOP_MS = 450;  // Quá 0.45s đen 7-8 mắt khi tắt dừng đích / nhấc xe -> tự dừng!

// Cơ khí & Encoder
const int8_t ENC_L_SIGN       = -1;
const int8_t ENC_R_SIGN       =  1;
const float WHEEL_DIAMETER_MM = 68.0f;
const float WHEEL_TRACK_MM    = 155.313f;
const float TICKS_PER_REV     = 408.3f;
const float MM_PER_TICK       = (3.1415926f * WHEEL_DIAMETER_MM) / TICKS_PER_REV;
const float RAD_TO_DEG_F      = 57.2957795f;

// Sơ đồ chân (y hệt Code 1)
const int   LINE_PINS[8] = {36, 39, 34, 35, 32, 33, 25, 26};
const float WEIGHTS[8]   = {-3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f};

const int AIN1 = 18, AIN2 = 21, PWMA = 14;
const int BIN1 = 22, BIN2 = 19, PWMB = 27;
const int I2C_SDA = 23, I2C_SCL = 15;
const uint8_t OLED_ADDR = 0x3C;

const int ENC_L_A = 4,  ENC_L_B = 5;
const int ENC_R_A = 16, ENC_R_B = 17;
const int BTN_START_CALIB = 13, BTN_MODE = 12, LED_PIN = 2;

const int PWM_FREQ = 5000, PWM_RES = 8;

// ================= 3. 3 CHẾ ĐỘ TỐC ĐỘ =================
const SpeedProfile DEFAULT_PROFILES[3] = {
  {"CHAM",  0.65f, 180, 20.0f, 15.0f},
  {"VUA",   0.85f, 215, 22.0f, 20.0f},
  {"NHANH", 1.00f, 245, 25.0f, 28.0f}
};
SpeedProfile profiles[3] = { DEFAULT_PROFILES[0], DEFAULT_PROFILES[1], DEFAULT_PROFILES[2] };

int   currentMode = 0;
float speedScale  = profiles[0].speedScale;
int   maxSpeed    = profiles[0].maxPWM;
float kp = profiles[0].kp, kd = profiles[0].kd;

float velKp = 0.05f, velKi = 0.10f, velIntClamp = 300.0f;
float velIntegralL = 0.0f, velIntegralR = 0.0f;
float velL_filt = 0.0f, velR_filt = 0.0f;

// ================= 4. RING-BUFFER LOG RAM (1500 MẪU) =================
struct LogSample {
  uint32_t tMs;
  float    sMM;
  int16_t  err100, vRef, vL, vR, head10, pwmL, pwmR;
  uint8_t  act, flags;
};
const uint16_t LOG_CAP = 1500;
LogSample logBuf[LOG_CAP];
uint16_t logHead = 0, logCount = 0;
uint8_t  logDecim = 0;

void maybePushLog(uint32_t tMs, float sMM, const SensorResult &sr, float vRef,
                  float vL, float vR, float headDeg, int pwmL, int pwmR,
                  bool invMode, uint8_t st, bool finBrk) {
  if ((++logDecim & 1) == 0) {
    uint8_t fl = (sr.hasLine ? 0x01 : 0) | (invMode ? 0x02 : 0) | (sr.tJunction ? 0x04 : 0)
               | (sr.leftL ? 0x08 : 0) | (sr.rightL ? 0x10 : 0)
               | ((st > 0) ? 0x40 : 0) | (finBrk ? 0x80 : 0);
    logBuf[logHead] = {
      tMs, sMM,
      (int16_t)constrain((long)lroundf(sr.error * 100.0f), -32000L, 32000L),
      (int16_t)constrain((long)lroundf(vRef), -32000L, 32000L),
      (int16_t)constrain((long)lroundf(vL),   -32000L, 32000L),
      (int16_t)constrain((long)lroundf(vR),   -32000L, 32000L),
      (int16_t)constrain((long)lroundf(headDeg * 10.0f), -32000L, 32000L),
      (int16_t)pwmL, (int16_t)pwmR, sr.activeCount, fl
    };
    logHead = (logHead + 1) % LOG_CAP;
    if (logCount < LOG_CAP) logCount++;
  }
}

// ================= 5. BIẾN TRẠNG THÁI & ENCODER ISR =================
Preferences prefs;
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Adafruit_VL53L0X lox;

bool isRunning = false, invertedMode = false;
bool debugSensorMode = false, debugEncoderMode = false;
bool wasLostLine = false;

float invEnterDistMM = 0.0f, invExitDistMM = 0.0f;
uint8_t btnStopConfirmCnt = 0;
unsigned long lastBtnSampleUs = 0;

const unsigned long LOOP_INTERVAL_US = 5000; // 200 Hz
unsigned long lastLoopUs = 0, runStartMs = 0, lastDebugMs = 0;

float lastError = 0.0f, dFiltered = 0.0f;
float totalDistMM = 0.0f, headingDeg = 0.0f, cleanHeadDeg = 0.0f;
float straightMM = 0.0f, vCmdPrev = 0.0f, postTurnT = 1.0f, postTurnDistMM = 999.0f;
float kappaLive = 0.0f;
int8_t lastSharpDir = 0;
int8_t recentEdgeDir = 0;
float  recentEdgeMM  = -999.0f;
int lastPwmL = 100, lastPwmR = 100;

bool lostInit = false;
float lostStartMM = 0.0f, lostHeadDeg = 0.0f, lostErrSnap = 0.0f;
int8_t lostDir = 1;
unsigned long lostStartMs = 0, lostSearchStartMs = 0;
unsigned long noLineSinceMs = 0, offMatSinceMs = 0;

// Góc 90° / nhánh T / ngã tư X / Đích
int8_t  pendDir = 0; // -1: leftL | +1: rightL | 2: tJunction
float   pendMM = 0.0f, pendHead = 0.0f;
uint8_t pendLostCnt = 0;
float   allDarkMM = 0.0f;

uint8_t turnStage = 0; // 0: bám line | 1: tiến tâm góc | 15: phanh | 2: xoay | 25: quét tìm line
int8_t  turnDir = 0;
float   turnAdvMM = 150.0f, turnStageT = 0.0f, turnBrakeT = 0.0f;
float   turnStartMM = 0.0f, turnStartHead = 0.0f, turnHoldHead = 0.0f;

bool  finishBraking = false;
float finishEntryMM = 0.0f;
unsigned long finishEntryMs = 0;

// OLED + VL53L0X + Vật cản
bool oledOk = false, tofOk = false, tofValid = false;
uint16_t tofRawMM = 2000, tofDistMM = 2000;
uint8_t  tofNearCnt = 0;
unsigned long lastTofPollMs = 0, lastOledMs = 0;
float lastIrNorm[8] = {0};
float lastRunDistMM = 0.0f, lastRunSec = 0.0f;
char  lastStopReason[24] = "READY";

uint8_t obsStage = 0;
float   obsStageT = 0.0f, obsPauseT = 0.0f, obsBaseHead = 0.0f, obsStartMM = 0.0f, obsLatMM = 0.0f;
bool    obsPaused = false;
unsigned long obsClearSinceMs = 0, obsCooldownUntilMs = 0;

int   sensorMin[8]      = {500, 500, 500, 500, 500, 500, 500, 500};
int   sensorMax[8]      = {3500, 3500, 3500, 3500, 3500, 3500, 3500, 3500};
float invSensorRange[8] = {1.0f/3000, 1.0f/3000, 1.0f/3000, 1.0f/3000,
                           1.0f/3000, 1.0f/3000, 1.0f/3000, 1.0f/3000};
char cliBuf[48]; uint8_t cliLen = 0;

// Encoder 4x ISR
volatile int32_t encCountL = 0, encCountR = 0;
volatile uint8_t encStateL = 0, encStateR = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
DRAM_ATTR const int8_t QEM_TABLE[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

void IRAM_ATTR isrEncL() {
  portENTER_CRITICAL_ISR(&encMux);
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t curr = (((in >> ENC_L_A) & 1U) << 1) | ((in >> ENC_L_B) & 1U);
  encCountL += QEM_TABLE[(encStateL << 2) | curr];
  encStateL = curr;
  portEXIT_CRITICAL_ISR(&encMux);
}
void IRAM_ATTR isrEncR() {
  portENTER_CRITICAL_ISR(&encMux);
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t curr = (((in >> ENC_R_A) & 1U) << 1) | ((in >> ENC_R_B) & 1U);
  encCountR += QEM_TABLE[(encStateR << 2) | curr];
  encStateR = curr;
  portEXIT_CRITICAL_ISR(&encMux);
}
void readEncoders(int32_t &outL, int32_t &outR) {
  portENTER_CRITICAL(&encMux);
  outL = encCountL * ENC_L_SIGN;
  outR = encCountR * ENC_R_SIGN;
  portEXIT_CRITICAL(&encMux);
}
void resetEncoders() {
  portENTER_CRITICAL(&encMux);
  encCountL = 0; encCountR = 0;
  portEXIT_CRITICAL(&encMux);
}
int32_t prevTickL = 0, prevTickR = 0;

// ================= 6. NVS (DÙNG CHUNG CALIB IR VỚI HUST_FINAL) =================
const char* obsModeShort() {
  if (OBS_MODE == 0) return "OFF";
  if (OBS_MODE == 1) return "STOP";
  return (OBS_SIDE > 0) ? "AVD-R" : "AVD-L";
}

void updateInvSensorRange() {
  for (int i = 0; i < 8; i++)
    invSensorRange[i] = 1.0f / max(50.0f, (float)(sensorMax[i] - sensorMin[i]));
}

const char* BUILD_SIG = __DATE__ " " __TIME__;

void saveConfigToNVS() {
  if (prefs.begin("hrc2026", false)) {
    prefs.putBytes("sMin", sensorMin, sizeof(sensorMin));
    prefs.putBytes("sMax", sensorMax, sizeof(sensorMax));
    prefs.putString("fBuild", BUILD_SIG);
    prefs.putInt("fMode", currentMode);
    prefs.putUChar("fStop", FREE_FINISH_MODE);
    prefs.putFloat("freeV", FREE_BASE_SPEED);
    prefs.putUChar("fObsM", OBS_MODE);
    prefs.putInt("fObsTr4", OBS_TRIG_MM);
    prefs.putChar("obsSide", OBS_SIDE);
    prefs.putFloat("fObsOut4", OBS_OUT_MM);
    prefs.putFloat("fObsPas4", OBS_PASS_MM);
    prefs.putInt("tofOff", TOF_OFFSET_MM);
    prefs.putFloat("sensX2", SENSOR_OFFSET_MM);
    prefs.putFloat("coast", CHAIN_COAST_MM);
    prefs.putFloat("sStop", S_STOP_FINISH_MM);
    prefs.putFloat("maxV", MAX_SPEED_MMS);
    prefs.putInt("pivMin", PWM_PIVOT_MIN);
    prefs.putFloat("cExp", CURVE_EXP);
    prefs.putFloat("boost", EDGE_BOOST_MAX);

    float pKp[3], pKd[3];
    for (int i = 0; i < 3; i++) { pKp[i] = profiles[i].kp; pKd[i] = profiles[i].kd; }
    prefs.putBytes("fpKp", pKp, sizeof(pKp));
    prefs.putBytes("fpKd", pKd, sizeof(pKd));
    prefs.end();
    Serial.println("[NVS] Da luu cau hinh FREE MAP!");
  }
}

void loadConfigFromNVS() {
  if (prefs.begin("hrc2026", true)) {
    if (prefs.getBytesLength("sMin") == sizeof(sensorMin) &&
        prefs.getBytesLength("sMax") == sizeof(sensorMax)) {
      int tmpMin[8], tmpMax[8];
      prefs.getBytes("sMin", tmpMin, sizeof(tmpMin));
      prefs.getBytes("sMax", tmpMax, sizeof(tmpMax));
      for (int i = 0; i < 8; i++) {
        if (tmpMin[i] >= 0 && tmpMax[i] <= 4095 && (tmpMax[i] - tmpMin[i]) >= 150) {
          sensorMin[i] = tmpMin[i]; sensorMax[i] = tmpMax[i];
        }
      }
    }
    if (prefs.getString("fBuild", "") == BUILD_SIG) {
      currentMode      = constrain(prefs.getInt("fMode", currentMode), 0, 2);
      uint8_t vFS      = prefs.getUChar("fStop", FREE_FINISH_MODE);
      FREE_FINISH_MODE = (vFS <= 2) ? vFS : FREE_FINISH_MODE;
      float vFV        = prefs.getFloat("freeV", FREE_BASE_SPEED);
      FREE_BASE_SPEED  = isfinite(vFV) ? constrain(vFV, 350.0f, 1200.0f) : FREE_BASE_SPEED;
      uint8_t vOM      = prefs.getUChar("fObsM", OBS_MODE);
      OBS_MODE         = (vOM <= 2) ? vOM : OBS_MODE;
      OBS_TRIG_MM      = constrain(prefs.getInt("fObsTr4", OBS_TRIG_MM), 60, 600);
      OBS_SIDE         = (prefs.getChar("obsSide", OBS_SIDE) < 0) ? -1 : 1;
      float vOut       = prefs.getFloat("fObsOut4", OBS_OUT_MM);
      OBS_OUT_MM       = isfinite(vOut) ? constrain(vOut, 60.0f, 450.0f) : OBS_OUT_MM;
      float vPass      = prefs.getFloat("fObsPas4", OBS_PASS_MM);
      OBS_PASS_MM      = isfinite(vPass) ? constrain(vPass, 60.0f, 600.0f) : OBS_PASS_MM;
      TOF_OFFSET_MM    = constrain(prefs.getInt("tofOff", TOF_OFFSET_MM), -100, 100);
      float vSensX     = prefs.getFloat("sensX2", SENSOR_OFFSET_MM);
      SENSOR_OFFSET_MM = isfinite(vSensX) ? constrain(vSensX, 20.0f, 300.0f) : SENSOR_OFFSET_MM;
      float vCoast     = prefs.getFloat("coast", CHAIN_COAST_MM);
      CHAIN_COAST_MM   = isfinite(vCoast) ? constrain(vCoast, 0.0f, 40.0f) : CHAIN_COAST_MM;
      float vSStop     = prefs.getFloat("sStop", S_STOP_FINISH_MM);
      S_STOP_FINISH_MM = isfinite(vSStop) ? constrain(vSStop, 50.0f, 400.0f) : S_STOP_FINISH_MM;
      float vMaxV      = prefs.getFloat("maxV", MAX_SPEED_MMS);
      MAX_SPEED_MMS    = isfinite(vMaxV) ? constrain(vMaxV, 400.0f, 3500.0f) : MAX_SPEED_MMS;
      PWM_PIVOT_MIN    = constrain(prefs.getInt("pivMin", PWM_PIVOT_MIN), 25, 110);
      float vCExp      = prefs.getFloat("cExp", CURVE_EXP);
      CURVE_EXP        = isfinite(vCExp) ? constrain(vCExp, 0.8f, 3.0f) : CURVE_EXP;
      float vBoost     = prefs.getFloat("boost", EDGE_BOOST_MAX);
      EDGE_BOOST_MAX   = isfinite(vBoost) ? constrain(vBoost, 0.0f, 1.5f) : EDGE_BOOST_MAX;

      float pKp[3], pKd[3];
      if (prefs.getBytesLength("fpKp") == sizeof(pKp)) {
        prefs.getBytes("fpKp", pKp, sizeof(pKp));
        for (int i = 0; i < 3; i++) if (isfinite(pKp[i])) profiles[i].kp = constrain(pKp[i], 0.0f, 200.0f);
      }
      if (prefs.getBytesLength("fpKd") == sizeof(pKd)) {
        prefs.getBytes("fpKd", pKd, sizeof(pKd));
        for (int i = 0; i < 3; i++) if (isfinite(pKd[i])) profiles[i].kd = constrain(pKd[i], 0.0f, 200.0f);
      }
    } else {
      Serial.println("[NVS] Ban nap moi -> ap dung ngay thong so trong code (giu nguyen Calib IR)!");
    }
    prefs.end();
  }
  updateInvSensorRange();
}

// ================= 7. ĐỘNG CƠ, OLED & VL53L0X =================
void setMotorRaw(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);
  if (leftPWM > 0)      { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); }
  else if (leftPWM < 0) { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); }
  else                  { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH); }

  if (rightPWM > 0)      { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); }
  else if (rightPWM < 0) { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); }
  else                   { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH); }

  ledcWrite(PWMA, abs(leftPWM));
  ledcWrite(PWMB, abs(rightPWM));
}

void resetWheelPI() { velIntegralL = 0.0f; velIntegralR = 0.0f; }

void initI2CPeripherals() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(20);
  if (ENABLE_OLED) {
    oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
    if (!oledOk) oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
    if (oledOk) { display.setTextWrap(false); display.clearDisplay(); display.display(); }
  }
  if (ENABLE_VL53L0X) {
    tofOk = lox.begin(VL53L0X_I2C_ADDR, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
    if (tofOk) lox.startRangeContinuous(20);
  }
}

void pollVL53L0X() {
  if (!ENABLE_VL53L0X || !tofOk) return;
  unsigned long nowMs = millis();
  if (nowMs - lastTofPollMs < 10UL) return;
  lastTofPollMs = nowMs;
  if (lox.isRangeComplete()) {
    uint16_t raw = lox.readRangeResult();
    tofRawMM = raw;
    if (raw >= 20 && raw <= 1800) {
      tofDistMM = (uint16_t)constrain((int)raw + TOF_OFFSET_MM, 0, 1800);
      tofValid = true;
    } else {
      tofDistMM = 2000; tofValid = false;
    }
    if (tofValid && tofDistMM <= (uint16_t)OBS_TRIG_MM) {
      if (tofNearCnt < 10) tofNearCnt++;
    } else {
      tofNearCnt = 0;
    }
  }
}

void oledShowBanner(const char* title, const char* l1, const char* l2) {
  if (!oledOk) return;
  display.clearDisplay();
  display.fillRect(0, 0, 128, 15, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(6, 4); display.print(title);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(4, 24); display.print(l1);
  display.setCursor(4, 42); display.print(l2);
  display.display();
}

void oledShowRunning() {
  char l1[32], l2[32];
  snprintf(l1, sizeof(l1), "FREE | M%d:%s", currentMode + 1, profiles[currentMode].name);
  snprintf(l2, sizeof(l2), "%s D%d O%.0f P%.0f", obsModeShort(), OBS_TRIG_MM, OBS_OUT_MM, OBS_PASS_MM);
  oledShowBanner(" >>> FREE MAP <<<", l1, l2);
}

void oledUpdateIdle(const SensorResult &sr) {
  if (!oledOk) return;
  display.clearDisplay();
  display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(2, 2);  display.print("FREEMAP");
  display.setCursor(74, 2); display.printf("M%d:%-5s", currentMode + 1, profiles[currentMode].name);

  display.setTextColor(SSD1306_WHITE);
  display.setCursor(2, 13);
  if (!tofOk)        display.printf("ToF:ERR   [%s]", obsModeShort());
  else if (tofValid) display.printf("ToF:%4dmm [%s]", (int)tofDistMM, obsModeShort());
  else               display.printf("ToF: ---  [%s]", obsModeShort());

  display.setCursor(2, 23);
  display.printf("V:%.0f FS:%u X:%.0f", FREE_BASE_SPEED, FREE_FINISH_MODE, SENSOR_OFFSET_MM);

  for (int i = 0; i < 8; i++) {
    int x = 2 + i * 11;
    display.drawRect(x, 34, 8, 17, SSD1306_WHITE);
    int h = (int)(constrain(lastIrNorm[i], 0.0f, 1.0f) * 15.0f);
    if (h > 0) display.fillRect(x + 1, 50 - h, 6, h, SSD1306_WHITE);
  }
  display.setCursor(92, 35);
  if (invertedMode) display.print("INV!");
  else if (sr.hasLine) display.printf("E%+.1f", sr.error);
  else display.print("LOST");
  display.setCursor(92, 44); display.printf("A:%u", sr.activeCount);

  display.drawFastHLine(0, 53, 128, SSD1306_WHITE);
  display.setCursor(2, 56);
  if (lastRunDistMM > 100.0f)
    display.printf("%-6.6s %.1fm %.1fs", lastStopReason, lastRunDistMM * 0.001f, lastRunSec);
  else
    display.print("[S]Run/Cal [M]Mod/Obs");
  display.display();
}

void blinkLed(int times, int ms = 110) {
  if (isRunning) return;
  for (int i = 0; i < times; i++) {
    digitalWrite(LED_PIN, HIGH); delay(ms);
    digitalWrite(LED_PIN, LOW);  delay(ms);
  }
}

void stopRobot(const char* reason = "STOP") {
  bool wasRun = isRunning;
  isRunning = false;
  turnStage = 0; turnDir = 0; turnBrakeT = 0.0f;
  obsStage = 0; obsPauseT = 0.0f; obsLatMM = 0.0f; obsPaused = false; obsClearSinceMs = 0;
  finishBraking = false; pendDir = 0; pendLostCnt = 0; allDarkMM = 0.0f;
  kappaLive = 0.0f; btnStopConfirmCnt = 0;
  setMotorRaw(0, 0); resetWheelPI();
  digitalWrite(LED_PIN, LOW);
  if (wasRun && totalDistMM > 100.0f) {
    lastRunDistMM = totalDistMM;
    lastRunSec = (millis() - runStartMs) * 0.001f;
    strncpy(lastStopReason, reason, sizeof(lastStopReason) - 1);
    lastStopReason[sizeof(lastStopReason) - 1] = '\0';
    char l1[32], l2[32];
    snprintf(l1, sizeof(l1), "s=%.0fmm | t=%.2fs", totalDistMM, lastRunSec);
    snprintf(l2, sizeof(l2), "FREE | M%d:%s", currentMode + 1, profiles[currentMode].name);
    oledShowBanner(reason, l1, l2);
    lastOledMs = millis() + 1800UL;
  }
}

void applyProfile(int idx, bool persistNVS = true) {
  currentMode = idx % 3;
  speedScale  = profiles[currentMode].speedScale;
  maxSpeed    = profiles[currentMode].maxPWM;
  kp = profiles[currentMode].kp; kd = profiles[currentMode].kd;
  if (persistNVS) saveConfigToNVS();
  Serial.printf(">>> FREE MODE %d (%s): Scale=%.2f Kp=%.1f Kd=%.1f\n",
                currentMode + 1, profiles[currentMode].name, speedScale, kp, kd);
  blinkLed(currentMode + 1, 130);
}

void calibrateSensors() {
  stopRobot("CALIB");
  debugSensorMode = debugEncoderMode = false;
  Serial.println(">>> CALIB 8 MAT IR (Quet qua lai line trong 3s)...");
  for (int i = 0; i < 8; i++) { sensorMin[i] = 4095; sensorMax[i] = 0; }
  unsigned long t0 = millis(), lastBar = 0;
  while (millis() - t0 < 3000) {
    digitalWrite(LED_PIN, (millis() / 100) % 2);
    for (int i = 0; i < 8; i++) {
      int v = (analogRead(LINE_PINS[i]) + analogRead(LINE_PINS[i])) >> 1;
      if (v < sensorMin[i]) sensorMin[i] = v;
      if (v > sensorMax[i]) sensorMax[i] = v;
    }
    if (oledOk && millis() - lastBar >= 150) {
      lastBar = millis();
      int pct = (int)(((millis() - t0) * 100UL) / 3000UL);
      char l2[24]; snprintf(l2, sizeof(l2), "Progress: %d%%", constrain(pct, 0, 100));
      oledShowBanner("CALIB 8 MAT IR", "Quet qua lai line...", l2);
    }
    delay(2);
  }
  digitalWrite(LED_PIN, LOW);
  for (int i = 0; i < 8; i++) {
    if (sensorMax[i] - sensorMin[i] < 150) { sensorMin[i] = 500; sensorMax[i] = 3500; }
  }
  updateInvSensorRange();
  saveConfigToNVS();
  oledShowBanner("CALIB DONE!", "Saved to NVS", "Shared with HUST");
  lastOledMs = millis() + 1200UL;
  blinkLed(3, 100);
}

// ================= 8. ĐỌC 8 MẮT IR + ĐẢO MÀU TỰ ĐỘNG =================
SensorResult readLineSensors(float dsAbsMM) {
  SensorResult res = {};
  float dark[8];
  int darkCnt = 0;

  for (int i = 0; i < 8; i++) {
    int raw = (analogRead(LINE_PINS[i]) + analogRead(LINE_PINS[i])) >> 1;
    float norm = constrain((float)(raw - sensorMin[i]) * invSensorRange[i], 0.0f, 1.0f);
    dark[i] = ACTIVE_ON_BLACK ? norm : (1.0f - norm);
    if (dark[i] > 0.50f) darkCnt++;
  }

  if (ENABLE_AUTO_INVERT) {
    bool lw   = (dark[0] > 0.55f) || (dark[1] > 0.60f);
    bool rw   = (dark[7] > 0.55f) || (dark[6] > 0.60f);
    bool midW = (dark[2] < 0.45f) || (dark[3] < 0.45f) || (dark[4] < 0.45f) || (dark[5] < 0.45f);
    bool outW = (dark[0] < 0.35f) && (dark[1] < 0.35f) && (dark[6] < 0.35f) && (dark[7] < 0.35f);
    if (!invertedMode) {
      if (lw && rw && midW && darkCnt >= 4 && darkCnt <= 7) {
        invEnterDistMM += dsAbsMM;
        if (invEnterDistMM >= 22.0f) { invertedMode = true; invEnterDistMM = 0.0f; }
      } else invEnterDistMM = 0.0f;
    } else {
      if (outW && darkCnt <= 3) {
        invExitDistMM += dsAbsMM;
        if (invExitDistMM >= 25.0f) { invertedMode = false; invExitDistMM = 0.0f; }
      } else invExitDistMM = 0.0f;
    }
  }
  res.invTransition = (invEnterDistMM > 0.0f) || (invExitDistMM > 0.0f);

  float s[8], sClean[8];
  for (int i = 0; i < 8; i++) {
    s[i] = invertedMode ? (1.0f - dark[i]) : dark[i];
    lastIrNorm[i] = s[i];
    if (s[i] < 0.25f) s[i] = 0.0f;
  }
  if (invertedMode && (s[1] + s[2] + s[3] + s[4] + s[5] + s[6]) > 0.35f) {
    if (dark[1] > 0.50f) s[0] = 0.0f;
    if (dark[6] > 0.50f) s[7] = 0.0f;
  }
  for (int i = 0; i < 8; i++) sClean[i] = s[i];

  // Khi có >=2 cụm (ngã nhánh), giữ cụm gần lastError nhất
  int clStart[4], clEnd[4], clCnt = 0;
  bool inCl = false;
  for (int i = 0; i < 8; i++) {
    if (sClean[i] > 0.40f) {
      if (!inCl && clCnt < 4) { clStart[clCnt] = i; inCl = true; }
      if (inCl) clEnd[clCnt] = i;
    } else if (inCl) { clCnt++; inCl = false; }
  }
  if (inCl) clCnt++;
  if (clCnt >= 2) {
    int bestCl = 0; float bestDiff = 999.0f;
    for (int c = 0; c < clCnt; c++) {
      float d = fabsf(0.5f * (WEIGHTS[clStart[c]] + WEIGHTS[clEnd[c]]) - lastError);
      if (d < bestDiff) { bestDiff = d; bestCl = c; }
    }
    for (int i = 0; i < 8; i++)
      if (i < clStart[bestCl] || i > clEnd[bestCl]) sClean[i] = 0.0f;
  }

  float sumW = 0.0f, sumS = 0.0f;
  for (int i = 0; i < 8; i++) {
    if (s[i] > 0.45f) res.activeCount++;
    sumW += WEIGHTS[i] * sClean[i];
    sumS += sClean[i];
  }

  res.tJunction = (!invertedMode) && (s[0] > 0.45f && s[7] > 0.45f) && (res.activeCount >= 5);
  res.leftL     = (!invertedMode) && (s[0] > 0.45f && s[1] > 0.45f && (s[2] > 0.40f || s[3] > 0.40f)) && (s[7] < 0.35f);
  res.rightL    = (!invertedMode) && (s[7] > 0.45f && s[6] > 0.45f && (s[5] > 0.40f || s[4] > 0.40f)) && (s[0] < 0.35f);
  res.leftEdge  = (s[0] > 0.50f) && (s[7] < 0.30f);
  res.rightEdge = (s[7] > 0.50f) && (s[0] < 0.30f);
  res.allDark   = (!invertedMode) && (darkCnt >= 7);

  if (sumS >= 0.40f && res.activeCount > 0) {
    res.hasLine = true;
    res.error = sumW / sumS;
  }
  return res;
}

// ================= 9. KHỞI ĐỘNG, CLI & NÚT NHẤN =================
void startRun() {
  resetEncoders();
  prevTickL = prevTickR = 0;
  totalDistMM = headingDeg = cleanHeadDeg = 0.0f;
  straightMM = vCmdPrev = lastError = dFiltered = kappaLive = 0.0f;
  velL_filt = velR_filt = 0.0f;
  resetWheelPI();
  invertedMode = false; invEnterDistMM = invExitDistMM = 0.0f;
  btnStopConfirmCnt = 0; lastBtnSampleUs = micros();
  pendDir = 0; pendLostCnt = 0; allDarkMM = 0.0f;
  turnStage = 0; turnDir = 0; turnStageT = turnBrakeT = 0.0f;
  postTurnT = 1.0f; postTurnDistMM = 999.0f; wasLostLine = lostInit = false;
  lastSharpDir = 0; recentEdgeDir = 0; recentEdgeMM = -999.0f; lastPwmL = lastPwmR = 100;
  lostStartMM = 0.0f; lostStartMs = millis(); lostSearchStartMs = 0;
  noLineSinceMs = 0; offMatSinceMs = 0;
  finishBraking = false; finishEntryMM = 0.0f;
  obsStage = 0; obsPauseT = 0.0f; obsLatMM = 0.0f; obsPaused = false; obsClearSinceMs = 0; obsCooldownUntilMs = 0; tofNearCnt = 0;
  logHead = logCount = logDecim = 0;
  debugSensorMode = debugEncoderMode = false;

  oledShowRunning();
  runStartMs = millis();
  lastLoopUs = micros();
  isRunning  = true;
  digitalWrite(LED_PIN, HIGH);
  Serial.printf(">>> START FREE MAP! Mode=%s V=%.0f FStop=%u Obs=%s(%dmm)\n",
                profiles[currentMode].name, FREE_BASE_SPEED, FREE_FINISH_MODE, obsModeShort(), OBS_TRIG_MM);
}

void dumpLogCSV() {
  Serial.println("=== FREE MAP LOG (CSV) ===");
  Serial.println("t_ms,s_mm,err,vRef,vL,vR,head,pwmL,pwmR,act,flags");
  uint16_t start = (logCount == LOG_CAP) ? logHead : 0;
  for (uint16_t i = 0; i < logCount; i++) {
    const LogSample &ls = logBuf[(start + i) % LOG_CAP];
    Serial.printf("%lu,%.1f,%.2f,%d,%d,%d,%.1f,%d,%d,%u,%u\n",
                  (unsigned long)ls.tMs, ls.sMM, ls.err100 * 0.01f,
                  ls.vRef, ls.vL, ls.vR, ls.head10 * 0.1f,
                  ls.pwmL, ls.pwmR, ls.act, ls.flags);
  }
  Serial.println("=== END LOG ===");
}

void printStatus() {
  Serial.println("=== FREE MAP V2.0 ===");
  Serial.printf("Mode=%d(%s) V=%.0f FStop=%u | Kp=%.1f Kd=%.1f | SensX=%.0f SStop=%.0f\n",
                currentMode + 1, profiles[currentMode].name, FREE_BASE_SPEED, FREE_FINISH_MODE,
                kp, kd, SENSOR_OFFSET_MM, S_STOP_FINISH_MM);
  Serial.printf("ToF=%s dist=%umm (off=%+d) | Obs=%s Trig=%dmm Out=%.0f Pass=%.0f\n",
                tofOk ? "OK" : "ERR", (unsigned)tofDistMM, TOF_OFFSET_MM,
                obsModeShort(), OBS_TRIG_MM, OBS_OUT_MM, OBS_PASS_MM);
}

void executeCLICommand(const char* rawCmd) {
  char cmd[48];
  while (*rawCmd == ' ' || *rawCmd == '\t') rawCmd++;
  size_t len = strlen(rawCmd);
  while (len > 0 && (rawCmd[len - 1] == ' ' || rawCmd[len - 1] == '\t')) len--;
  if (len == 0) return;
  if (len >= sizeof(cmd)) len = sizeof(cmd) - 1;
  memcpy(cmd, rawCmd, len); cmd[len] = '\0';

  if (strcmp(cmd, "stop") == 0 || strcmp(cmd, "x") == 0) { stopRobot("SERIAL"); return; }
  if (isRunning) return;

  if      (strcmp(cmd, "go") == 0)     startRun();
  else if (strcmp(cmd, "calib") == 0)  calibrateSensors();
  else if (strcmp(cmd, "dump") == 0)   dumpLogCSV();
  else if (strcmp(cmd, "status") == 0) printStatus();
  else if (strcmp(cmd, "save") == 0)   saveConfigToNVS();
  else if (strcmp(cmd, "mode1") == 0)  applyProfile(0, true);
  else if (strcmp(cmd, "mode2") == 0)  applyProfile(1, true);
  else if (strcmp(cmd, "mode3") == 0)  applyProfile(2, true);
  else if (strcmp(cmd, "ir") == 0)     { debugSensorMode = !debugSensorMode; debugEncoderMode = false; }
  else if (strcmp(cmd, "enc") == 0)    { debugEncoderMode = !debugEncoderMode; debugSensorMode = false; resetEncoders(); prevTickL = prevTickR = 0; headingDeg = 0; }
  else if (strncmp(cmd, "fv=", 3) == 0)      { FREE_BASE_SPEED = constrain((float)atof(cmd + 3), 350.0f, 1200.0f); }
  else if (strncmp(cmd, "fstop=", 6) == 0)   { FREE_FINISH_MODE = (uint8_t)constrain(atoi(cmd + 6), 0, 2); saveConfigToNVS(); }
  else if (strncmp(cmd, "obs=", 4) == 0)     { OBS_MODE = (uint8_t)constrain(atoi(cmd + 4), 0, 2); saveConfigToNVS(); }
  else if (strncmp(cmd, "obsd=", 5) == 0)    { OBS_TRIG_MM = constrain(atoi(cmd + 5), 60, 600); saveConfigToNVS(); }
  else if (strncmp(cmd, "obsside=", 8) == 0) { OBS_SIDE = (atoi(cmd + 8) < 0) ? -1 : 1; saveConfigToNVS(); }
  else if (strncmp(cmd, "obsout=", 7) == 0)  { OBS_OUT_MM = constrain((float)atof(cmd + 7), 60.0f, 450.0f); }
  else if (strncmp(cmd, "obspass=", 8) == 0) { OBS_PASS_MM = constrain((float)atof(cmd + 8), 60.0f, 600.0f); }
  else if (strncmp(cmd, "tofoff=", 7) == 0)  { TOF_OFFSET_MM = constrain(atoi(cmd + 7), -100, 100); saveConfigToNVS(); }
  else if (strncmp(cmd, "kp=", 3) == 0)      { kp = profiles[currentMode].kp = constrain((float)atof(cmd + 3), 0.0f, 200.0f); }
  else if (strncmp(cmd, "kd=", 3) == 0)      { kd = profiles[currentMode].kd = constrain((float)atof(cmd + 3), 0.0f, 200.0f); }
  else if (strncmp(cmd, "sensx=", 6) == 0)   { SENSOR_OFFSET_MM = constrain((float)atof(cmd + 6), 20.0f, 300.0f); }
  else if (strncmp(cmd, "sstop=", 6) == 0)   { S_STOP_FINISH_MM = constrain((float)atof(cmd + 6), 50.0f, 400.0f); }
  else Serial.println("CLI: go|stop|calib|dump|status|save|mode1..3|fv=|fstop=0..2|obs=0..2|obsd=|obsside=|obsout=|obspass=|tofoff=|kp=|kd=|sensx=|sstop=|ir|enc");
}

void pollSerialNonBlocking() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cliLen > 0) { cliBuf[cliLen] = '\0'; executeCLICommand(cliBuf); cliLen = 0; }
    } else if (cliLen < sizeof(cliBuf) - 1) cliBuf[cliLen++] = c;
  }
}

void handleButtons() {
  if (isRunning) {
    unsigned long nowUs = micros();
    if (nowUs - lastBtnSampleUs >= 5000UL) {
      lastBtnSampleUs = nowUs;
      if (digitalRead(BTN_START_CALIB) == LOW) {
        if (++btnStopConfirmCnt >= 3) {
          stopRobot("E-STOP");
          while (digitalRead(BTN_START_CALIB) == LOW) delay(10);
        }
      } else btnStopConfirmCnt = 0;
    }
    return;
  }

  if (digitalRead(BTN_START_CALIB) == LOW) {
    delay(25);
    if (digitalRead(BTN_START_CALIB) == LOW) {
      unsigned long tPress = millis();
      bool didCalib = false;
      while (digitalRead(BTN_START_CALIB) == LOW) {
        if (millis() - tPress >= 1000) {
          didCalib = true; calibrateSensors();
          while (digitalRead(BTN_START_CALIB) == LOW) delay(10);
          break;
        }
        delay(10);
      }
      if (!didCalib) { delay(300); startRun(); }
    }
  }

  if (!isRunning && digitalRead(BTN_MODE) == LOW) {
    delay(25);
    if (digitalRead(BTN_MODE) == LOW) {
      unsigned long tPress = millis();
      bool changedObs = false;
      while (digitalRead(BTN_MODE) == LOW) {
        if (millis() - tPress >= 1000) {
          changedObs = true;
          // Xoay vòng: OFF -> STOP -> AVD-R -> AVD-L -> OFF
          if      (OBS_MODE == 0) { OBS_MODE = 1; }
          else if (OBS_MODE == 1) { OBS_MODE = 2; OBS_SIDE = 1; }
          else if (OBS_SIDE > 0)  { OBS_MODE = 2; OBS_SIDE = -1; }
          else                    { OBS_MODE = 0; }
          saveConfigToNVS();
          char l1[24]; snprintf(l1, sizeof(l1), "-> OBS: %s", obsModeShort());
          oledShowBanner("OBSTACLE MODE", l1, "Saved to NVS");
          lastOledMs = millis() + 900UL;
          blinkLed(2, 80);
          while (digitalRead(BTN_MODE) == LOW) delay(10);
          break;
        }
        delay(10);
      }
      if (!changedObs) applyProfile(currentMode + 1, true);
    }
  }
}

// ================= 10. SETUP & LOOP 200 HZ =================
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  for (int i = 0; i < 8; i++) pinMode(LINE_PINS[i], INPUT);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(LED_PIN, OUTPUT); digitalWrite(LED_PIN, LOW);
  pinMode(BTN_START_CALIB, INPUT_PULLUP);
  pinMode(BTN_MODE, INPUT_PULLUP);

  ledcAttach(PWMA, PWM_FREQ, PWM_RES);
  ledcAttach(PWMB, PWM_FREQ, PWM_RES);
  setMotorRaw(0, 0);

  if (ENABLE_ENCODERS) {
    pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
    pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
    encStateL = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
    encStateR = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
    attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrEncL, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrEncL, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrEncR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrEncR, CHANGE);
  }

  Serial.println("\n=== FREE MAP ROBOT V2.0 READY ===");
  loadConfigFromNVS();
  initI2CPeripherals();
  oledShowBanner("FREE MAP ROBOT", "Firmware V2.0", tofOk ? "VL53L0X: OK" : "VL53L0X: ERR");
  delay(750);
  applyProfile(currentMode, false);
}

void loop() {
  pollSerialNonBlocking();
  handleButtons();

  if (!isRunning) {
    pollVL53L0X();
    if (oledOk && ((long)(millis() - lastOledMs) >= 120L)) {
      lastOledMs = millis();
      oledUpdateIdle(readLineSensors(0.0f));
    }
    if ((debugSensorMode || debugEncoderMode) && (millis() - lastDebugMs >= 200)) {
      lastDebugMs = millis();
      if (debugSensorMode) {
        SensorResult dbg = readLineSensors(0.0f);
        for (int i = 0; i < 8; i++) Serial.printf("%4d ", analogRead(LINE_PINS[i]));
        Serial.printf("| err=%+.2f act=%u tof=%umm\n", dbg.error, dbg.activeCount, (unsigned)tofDistMM);
      } else {
        int32_t cL, cR; readEncoders(cL, cR);
        float dL = cL * MM_PER_TICK, dR = cR * MM_PER_TICK;
        Serial.printf("L:%.1fmm R:%.1fmm Head:%+.1fdeg\n", dL, dR, ((dR - dL) / WHEEL_TRACK_MM) * RAD_TO_DEG_F);
      }
    }
    return;
  }

  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs < LOOP_INTERVAL_US) return;
  float dt = constrain((nowUs - lastLoopUs) * 1e-6f, 0.001f, 0.020f);
  lastLoopUs = nowUs;

  // 1. Odometry & ước lượng độ cong tức thời kappaLive
  int32_t curL = 0, curR = 0;
  if (ENABLE_ENCODERS) readEncoders(curL, curR);
  float dsL = (curL - prevTickL) * MM_PER_TICK;
  float dsR = (curR - prevTickR) * MM_PER_TICK;
  prevTickL = curL; prevTickR = curR;

  float dsMM = 0.5f * (dsL + dsR);
  float dThetaDeg = ((dsR - dsL) / WHEEL_TRACK_MM) * RAD_TO_DEG_F;
  headingDeg += dThetaDeg;

  bool inPivot = (turnStage == 2 || turnStage == 25 ||
                  obsStage == 2 || obsStage == 4 || obsStage == 6 || obsStage == 8);
  if (!inPivot) {
    totalDistMM = max(0.0f, totalDistMM + dsMM);
    postTurnDistMM += fabsf(dsMM);
    if (obsStage != 0) {
      float dHeadRad = (headingDeg - obsBaseHead) / RAD_TO_DEG_F;
      obsLatMM += dsMM * (-sinf(dHeadRad)) * (float)OBS_SIDE;
    }
  }

  velL_filt = VEL_EMA_ALPHA * (dsL / dt) + (1.0f - VEL_EMA_ALPHA) * velL_filt;
  velR_filt = VEL_EMA_ALPHA * (dsR / dt) + (1.0f - VEL_EMA_ALPHA) * velR_filt;
  float vCenter = 0.5f * (velL_filt + velR_filt);
  postTurnT = min(1.0f, postTurnT + dt);

  pollVL53L0X();

  if (turnStage == 0 && obsStage == 0 && !obsPaused && !finishBraking && !wasLostLine &&
      fabsf(dsMM) > 0.35f && fabsf(vCenter) > 120.0f) {
    float kInst = (dThetaDeg / RAD_TO_DEG_F) / (dsMM * 0.001f);
    kappaLive = 0.88f * kappaLive + 0.12f * constrain(kInst, -12.5f, 12.5f);
  } else if (turnStage != 0 || obsStage != 0) {
    kappaLive = 0.0f;
  }

  // 2. Tính vận tốc mục tiêu thích nghi theo độ cong & vật cản
  float vRefMMS = FREE_BASE_SPEED * speedScale;
  float kAbs = fabsf(kappaLive);
  if (kAbs > 1.2f) {
    float vCurveCap = sqrtf(1.40f / kAbs) * 1000.0f * max(0.75f, speedScale);
    vRefMMS = min(vRefMMS, max(360.0f, vCurveCap));
  }
  if (pendDir != 0) vRefMMS = min(vRefMMS, 520.0f);

  if (ENABLE_VL53L0X && tofOk && OBS_MODE >= 1 && turnStage == 0 && obsStage == 0 &&
      !obsPaused && !finishBraking && totalDistMM > 40.0f &&
      millis() >= obsCooldownUntilMs && tofValid && tofDistMM <= (uint16_t)(OBS_TRIG_MM + 180)) {
    vRefMMS = min(vRefMMS, 340.0f);
  }

  float vAccelCap = vCmdPrev + A_ACCEL_MMSS * dt;
  if (vRefMMS > vAccelCap) vRefMMS = vAccelCap;
  vCmdPrev = vRefMMS;

  SensorResult sr = readLineSensors(fabsf(dsMM));

  // Bảo vệ an toàn: tự dừng nếu mất line quá LOST_STOP_MS hoặc nhấc xe/ra nền tối (7-8 mắt đen)
  if (obsStage == 0 && !obsPaused && !finishBraking && totalDistMM > 80.0f) {
    unsigned long nowMs = millis();
    if (!sr.hasLine) {
      if (noLineSinceMs == 0) noLineSinceMs = nowMs;
      unsigned long limMs = (turnStage != 0) ? 1800UL : LOST_STOP_MS;
      if (nowMs - noLineSinceMs >= limMs) {
        stopRobot("NO LINE!");
        Serial.printf(">>> NO LINE STOP (%lums)! s=%.0fmm\n", nowMs - noLineSinceMs, totalDistMM);
        return;
      }
    } else noLineSinceMs = 0;

    bool allowOffMat = (FREE_FINISH_MODE == 0) || (totalDistMM <= 400.0f && (millis() - runStartMs) <= 2500UL);
    if (allowOffMat && sr.allDark) {
      if (offMatSinceMs == 0) offMatSinceMs = nowMs;
      else if (nowMs - offMatSinceMs >= OFF_MAT_STOP_MS) {
        stopRobot("OFF MAT!");
        Serial.printf(">>> OFF MAT STOP! s=%.0fmm\n", totalDistMM);
        return;
      }
    } else offMatSinceMs = 0;
  } else {
    noLineSinceMs = 0; offMatSinceMs = 0;
  }

  if (turnStage == 0 && obsStage == 0) {
    if (sr.leftEdge && !sr.rightEdge)      { recentEdgeDir = -1; recentEdgeMM = totalDistMM; }
    else if (sr.rightEdge && !sr.leftEdge) { recentEdgeDir = +1; recentEdgeMM = totalDistMM; }
  }

  if (turnStage == 0 && obsStage == 0 && pendDir == 0 && sr.hasLine &&
      sr.activeCount <= 3 && fabsf(sr.error) < 1.3f && !sr.invTransition) {
    // Bám nhanh (0.70/0.30) & đồng bộ ngay khi lệch >12° -> lọc rung lắc PID nhưng không trễ sau cua
    if (fabsf(headingDeg - cleanHeadDeg) > 12.0f) cleanHeadDeg = headingDeg;
    else cleanHeadDeg = 0.70f * cleanHeadDeg + 0.30f * headingDeg;
  }

  // 3. XỬ LÝ VẬT CẢN VL53L0X (OBS_MODE=1: Dừng chờ | OBS_MODE=2: Né vòng chống trượt bánh)
  if (ENABLE_VL53L0X && tofOk && OBS_MODE >= 1 && turnStage == 0 && !finishBraking &&
      obsStage == 0 && !obsPaused && totalDistMM > 40.0f &&
      millis() >= obsCooldownUntilMs && tofNearCnt >= 2) {
    if (OBS_MODE == 1) {
      obsPaused = true; obsClearSinceMs = 0; vCmdPrev = 0.0f;
      setMotorRaw(0, 0); resetWheelPI();
      oledShowBanner("OBSTACLE STOP!", "Waiting to clear...", "");
      lastOledMs = millis();
    } else {
      obsStage = 1; obsStageT = 0.0f; obsPauseT = 0.0f;
      obsBaseHead = cleanHeadDeg; obsStartMM = totalDistMM; obsLatMM = 0.0f;
      pendDir = 0; pendLostCnt = 0; resetWheelPI();
      Serial.printf(">>> OBS START d=%umm head=%.1f (raw=%.1f) side=%+d\n",
                    (unsigned)tofDistMM, obsBaseHead, headingDeg, (int)OBS_SIDE);
    }
  }

  if (obsPaused) {
    setMotorRaw(0, 0); resetWheelPI(); vCmdPrev = 0.0f;
    if (!tofValid || tofDistMM > (uint16_t)(OBS_TRIG_MM + 55)) {
      if (obsClearSinceMs == 0) obsClearSinceMs = millis();
      else if (millis() - obsClearSinceMs >= 300UL) {
        obsPaused = false; obsClearSinceMs = 0; tofNearCnt = 0;
        obsCooldownUntilMs = millis() + 600UL;
        oledShowRunning();
      }
    } else obsClearSinceMs = 0;
    return;
  }

  if (obsStage != 0) {
    // Phanh tắt đà 45ms giữa mỗi bước xoay/chạy để KHÔNG trôi góc & KHÔNG lệch line gốc
    if (obsPauseT > 0.0f) {
      obsPauseT -= dt;
      setMotorRaw(0, 0); lastPwmL = lastPwmR = 0;
      return;
    }
    obsStageT += dt;
    int cmdL = 0, cmdR = 0;
    const float targetLatMM = OBS_OUT_MM * 0.819f; // sin(55°) ≈ 0.819

    if (obsStage == 1) {
      // Phanh khóa bánh êm (bỏ giật lùi -50 PWM để KHÔNG trượt bánh / vẩy đuôi trên bạt Hiflex!)
      cmdL = 0; cmdR = 0;
      if ((obsStageT >= 0.050f && fabsf(vCenter) < 35.0f) || obsStageT >= 0.18f) {
        obsStage = 2; obsStageT = 0.0f; obsPauseT = 0.030f;
      }
    } else if (obsStage == 2) {
      // Xoay êm 55° tách khỏi line (tối đa 98 PWM chống trượt lốp)
      float tgt = obsBaseHead - (float)OBS_SIDE * 55.0f;
      float rem = (float)OBS_SIDE * (headingDeg - tgt);
      if (rem <= 3.0f || obsStageT > 1.5f) {
        obsStage = 3; obsStageT = 0.0f; obsPauseT = 0.050f; obsStartMM = totalDistMM;
        Serial.printf(">>> OBS S2->S3 head=%.1f\n", headingDeg);
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.55f * rem), PWM_PIVOT_MIN, 98);
        cmdL = OBS_SIDE * pv; cmdR = -OBS_SIDE * pv;
      }
    } else if (obsStage == 3) {
      // Chạy chéo ra ngoài êm (88 PWM) theo OBS_OUT_MM
      float tgt = obsBaseHead - (float)OBS_SIDE * 55.0f;
      if (obsLatMM >= targetLatMM || (totalDistMM - obsStartMM) >= OBS_OUT_MM || obsStageT > 2.2f) {
        obsStage = 4; obsStageT = 0.0f; obsPauseT = 0.050f;
        Serial.printf(">>> OBS S3->S4 lat=%.0f\n", obsLatMM);
      } else {
        int h = (int)(HEAD_HOLD_KP * (headingDeg - tgt));
        cmdL = constrain(88 + h, -maxSpeed, maxSpeed);
        cmdR = constrain(88 - h, -maxSpeed, maxSpeed);
      }
    } else if (obsStage == 4) {
      // Xoay êm về hướng song song line gốc (tối đa 98 PWM)
      float rem = (float)(-OBS_SIDE) * (headingDeg - obsBaseHead);
      if (rem <= 3.0f || obsStageT > 1.5f) {
        obsStage = 5; obsStageT = 0.0f; obsPauseT = 0.050f; obsStartMM = totalDistMM;
        Serial.printf(">>> OBS S4->S5 head=%.1f\n", headingDeg);
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.55f * rem), PWM_PIVOT_MIN, 98);
        cmdL = -OBS_SIDE * pv; cmdR = OBS_SIDE * pv;
      }
    } else if (obsStage == 5) {
      // Chạy song song êm (92 PWM) vượt qua thân vật cản
      if ((totalDistMM - obsStartMM) >= OBS_PASS_MM || obsStageT > 2.2f) {
        obsStage = 6; obsStageT = 0.0f; obsPauseT = 0.050f;
        Serial.printf(">>> OBS S5->S6 d=%.0f\n", totalDistMM - obsStartMM);
      } else {
        int h = (int)(HEAD_HOLD_KP * (headingDeg - obsBaseHead));
        cmdL = constrain(92 + h, -maxSpeed, maxSpeed);
        cmdR = constrain(92 - h, -maxSpeed, maxSpeed);
      }
    } else if (obsStage == 6) {
      // Xoay êm 65° hướng mũi xe quay thẳng về cắt lại line gốc (tối đa 98 PWM)
      float tgt = obsBaseHead + (float)OBS_SIDE * 65.0f;
      float rem = (float)(-OBS_SIDE) * (headingDeg - tgt);
      if (rem <= 3.0f || obsStageT > 1.5f) {
        obsStage = 7; obsStageT = 0.0f; obsPauseT = 0.050f; obsStartMM = totalDistMM;
        Serial.printf(">>> OBS S6->S7 head=%.1f lat=%.0f\n", headingDeg, obsLatMM);
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.55f * rem), PWM_PIVOT_MIN, 98);
        cmdL = -OBS_SIDE * pv; cmdR = OBS_SIDE * pv;
      }
    } else if (obsStage == 7) {
      // Tiến chậm (82 PWM) cho tới khi mắt IR chạm vật lý vào line cũ
      float tgt = obsBaseHead + (float)OBS_SIDE * 65.0f;
      float adv = totalDistMM - obsStartMM;
      if (sr.hasLine && sr.activeCount >= 1) {
        obsStage = 75; obsStageT = 0.0f; obsStartMM = totalDistMM;
        Serial.printf(">>> OBS LINE HIT adv=%.0f lat=%.0f\n", adv, obsLatMM);
      } else if (obsLatMM <= -120.0f || adv >= (OBS_OUT_MM + 220.0f) || obsStageT > 2.6f) {
        obsStage = 8; obsStageT = 0.0f; obsPauseT = 0.050f;
        Serial.printf(">>> OBS S7 LIMIT adv=%.0f lat=%.0f\n", adv, obsLatMM);
      } else {
        int h = (int)(HEAD_HOLD_KP * (headingDeg - tgt));
        cmdL = constrain(82 + h, -maxSpeed, maxSpeed);
        cmdR = constrain(82 - h, -maxSpeed, maxSpeed);
      }
    } else if (obsStage == 75) {
      // Tiến đủ ~72mm đưa TRỤC BÁNH đè lên đúng line cũ trước khi xoay thẳng
      float tgt = obsBaseHead + (float)OBS_SIDE * 65.0f;
      float axleAdv = max(25.0f, SENSOR_OFFSET_MM - 20.0f - CHAIN_COAST_MM);
      if ((totalDistMM - obsStartMM) >= axleAdv || obsStageT > 1.0f) {
        obsStage = 8; obsStageT = 0.0f; obsPauseT = 0.050f;
      } else {
        int h = (int)(HEAD_HOLD_KP * (headingDeg - tgt));
        cmdL = constrain(82 + h, -maxSpeed, maxSpeed);
        cmdR = constrain(82 - h, -maxSpeed, maxSpeed);
      }
    } else if (obsStage == 8) {
      // Xoay êm chỉnh thẳng thân xe trùng line gốc (tối đa 95 PWM) & khóa PID ngay khi quét trúng line
      float rem = (float)OBS_SIDE * (headingDeg - obsBaseHead);
      bool aligned = (rem <= 4.0f) || (rem <= 45.0f && sr.hasLine && sr.activeCount <= 3 && fabsf(sr.error) < 1.5f);
      if (aligned || obsStageT > 1.5f) {
        obsStage = 0; obsPauseT = 0.0f; turnBrakeT = 0.045f;
        postTurnT = 0.0f; postTurnDistMM = 0.0f;
        recentEdgeDir = 0; recentEdgeMM = -999.0f;
        cleanHeadDeg = headingDeg;
        lastError    = sr.hasLine ? sr.error : ((float)(-OBS_SIDE) * 3.5f);
        lastSharpDir = sr.hasLine ? 0 : (int8_t)(-OBS_SIDE);
        dFiltered = 0.0f;
        wasLostLine = true; lostInit = false; lostStartMM = totalDistMM; lostStartMs = millis();
        vCmdPrev = 0.0f; tofNearCnt = 0; obsCooldownUntilMs = millis() + 1500UL;
        resetWheelPI(); setMotorRaw(0, 0);
        Serial.printf(">>> OBS DONE head=%.1f hasLine=%d\n", headingDeg, sr.hasLine ? 1 : 0);
        return;
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.50f * max(0.0f, rem)), PWM_PIVOT_MIN, 95);
        cmdL = OBS_SIDE * pv; cmdR = -OBS_SIDE * pv;
      }
    }
    setMotorRaw(cmdL, cmdR); lastPwmL = cmdL; lastPwmR = cmdR;
    maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt, headingDeg, cmdL, cmdR, invertedMode, obsStage, finishBraking);
    return;
  }

  // 4. Dừng đích (vạch đen dày >= 55mm hoặc ô trắng viền mảnh 2-3mm)
  bool pastStart = (totalDistMM > 400.0f) || ((millis() - runStartMs) > 2500UL);
  if (FREE_FINISH_MODE >= 1 && turnStage == 0) {
    if (!finishBraking && pastStart && sr.allDark) {
      allDarkMM += fabsf(dsMM);
      if (allDarkMM >= 55.0f) { stopRobot("FINISH!"); return; }
    } else allDarkMM = 0.0f;
  }
  if (finishBraking) {
    // Khóa cứng vào giữa ô Finish, bỏ qua line bên kia & dừng theo quãng đường hoặc thời gian dự phòng
    if ((totalDistMM - finishEntryMM) >= S_STOP_FINISH_MM || (millis() - finishEntryMs) >= 380UL) {
      stopRobot("FINISH!"); return;
    }
    int h = (int)(HEAD_HOLD_KP * (headingDeg - pendHead));
    setMotorRaw(constrain(82 + h, -maxSpeed, maxSpeed), constrain(82 - h, -maxSpeed, maxSpeed));
    return;
  }

  // Phanh tắt đà sau xoay
  if (turnBrakeT > 0.0f) { turnBrakeT -= dt; setMotorRaw(0, 0); lastPwmL = lastPwmR = 0; return; }

  // 5. Phát hiện góc vuông 90° / nhánh T / ngã tư X (hỗ trợ tốt đoạn ngắn liên tiếp!)
  if (turnStage == 0 && !finishBraking) {
    if (!sr.hasLine) {
      if (pendDir == 1 || pendDir == -1) {
        if (++pendLostCnt >= 2) {
          float alreadyAdv = max(0.0f, totalDistMM - pendMM);
          float rawAdv     = SENSOR_OFFSET_MM - 12.0f - alreadyAdv - CHAIN_COAST_MM;
          turnDir          = pendDir;
          turnAdvMM        = max(0.0f, rawAdv);
          turnHoldHead     = pendHead;
          turnStage        = (rawAdv <= 8.0f) ? 15 : 1; // Nếu đã đi sát đỉnh góc -> phanh & xoay ngay
          turnStageT       = 0.0f;
          turnStartMM      = totalDistMM; turnStartHead = headingDeg;
          pendDir = 0; pendLostCnt = 0;
        } else {
          int baseH = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), PWM_PIVOT_MIN, 120);
          int h = (int)(HEAD_HOLD_KP * (headingDeg - pendHead));
          setMotorRaw(constrain(baseH + h, -maxSpeed, maxSpeed), constrain(baseH - h, -maxSpeed, maxSpeed));
          return;
        }
      } else if (pendDir == 2) {
        if (++pendLostCnt >= 3) {
          if (FREE_FINISH_MODE == 1 && pastStart) {
            finishBraking = true; finishEntryMM = pendMM; finishEntryMs = millis();
          }
          pendDir = 0; pendLostCnt = 0;
          return;
        } else {
          int baseH = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), PWM_PIVOT_MIN, 120);
          int h = (int)(HEAD_HOLD_KP * (headingDeg - pendHead));
          setMotorRaw(constrain(baseH + h, -maxSpeed, maxSpeed), constrain(baseH - h, -maxSpeed, maxSpeed));
          return;
        }
      }
    } else {
      pendLostCnt = 0;
      if (pendDir != 0 && (totalDistMM - pendMM) >= 65.0f) pendDir = 0;
      if ((pendDir == 1 || pendDir == -1) && sr.tJunction && (totalDistMM - pendMM) < 25.0f) pendDir = 2;
      // Dùng khóa quãng đường ngắn (25mm) thay vì 0.25s để KHÔNG bỏ lỡ góc 90° kế tiếp trên đoạn đường ngắn!
      if (pendDir == 0 && !invertedMode && postTurnDistMM >= 25.0f) {
        if      (sr.tJunction) { pendDir =  2; pendMM = totalDistMM; pendHead = cleanHeadDeg; }
        else if (sr.leftL)     { pendDir = -1; pendMM = totalDistMM; pendHead = cleanHeadDeg; }
        else if (sr.rightL)    { pendDir = +1; pendMM = totalDistMM; pendHead = cleanHeadDeg; }
      }
      // Khóa thẳng khi đi ngang qua nhánh T / ngã tư X để nhánh nhiễu không kéo lệch xe
      if (pendDir != 0 && (sr.leftL || sr.rightL || sr.tJunction || sr.activeCount >= 4)) {
        lostStartMM = totalDistMM; lostStartMs = millis();
        int baseH = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), PWM_PIVOT_MIN, 130);
        int h = (int)(HEAD_HOLD_KP * (headingDeg - pendHead));
        int hL = constrain(baseH + h, -maxSpeed, maxSpeed);
        int hR = constrain(baseH - h, -maxSpeed, maxSpeed);
        setMotorRaw(hL, hR); lastPwmL = hL; lastPwmR = hR;
        return;
      }
    }
  }

  // 5b. Thực thi rẽ góc vuông / góc nhọn
  if (turnStage != 0) {
    turnStageT += dt;
    int cmdL = 0, cmdR = 0;
    bool done = false;

    if (turnStage == 1) {
      if ((totalDistMM - turnStartMM) >= turnAdvMM || turnStageT > 1.0f) { turnStage = 15; turnStageT = 0.0f; }
      else {
        int baseAdv = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), max(PWM_PIVOT_MIN, 55), 105);
        int h = (int)(HEAD_HOLD_KP * (headingDeg - turnHoldHead));
        cmdL = baseAdv + h; cmdR = baseAdv - h;
      }
    }
    if (turnStage == 15) {
      if ((turnStageT >= 0.030f && fabsf(vCenter) < 45.0f) || turnStageT >= 0.085f) {
        turnStage = 2; turnStageT = 0.0f; turnStartHead = headingDeg;
      }
    }
    if (turnStage == 2) {
      float rotated = (float)turnDir * (turnStartHead - headingDeg);
      float remaining = 88.0f - rotated;
      bool caught = (rotated >= 48.0f) && sr.hasLine && sr.activeCount >= 1 && sr.activeCount <= 4 && fabsf(sr.error) < 1.3f;
      if (caught) done = true;
      else if (remaining <= 0.0f || turnStageT > 1.5f) { turnStage = 25; turnStageT = 0.0f; }
      else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * max(0.0f, remaining)), PWM_PIVOT_MIN, 145);
        cmdL = turnDir * pv; cmdR = -turnDir * pv;
      }
    }
    if (turnStage == 25 && !done) {
      bool caught = sr.hasLine && sr.activeCount >= 1 && sr.activeCount <= 4 && fabsf(sr.error) < 2.2f;
      if (caught || turnStageT > 1.05f) done = true;
      else {
        // Quét tiếp 0.35s (~135° góc nhọn) rồi đảo chiều ngay để bắt lại line nếu bị lố nhẹ góc 90°
        int8_t sw = (turnStageT < 0.35f) ? turnDir : (int8_t)(-turnDir);
        cmdL = sw * PWM_PIVOT_MIN; cmdR = -sw * PWM_PIVOT_MIN;
      }
    }

    if (done) {
      int8_t prevDir = turnDir;
      turnStage = 0; turnDir = 0; turnStageT = 0.0f; turnBrakeT = 0.045f;
      postTurnT = 0.0f; postTurnDistMM = 0.0f;
      recentEdgeDir = 0; recentEdgeMM = -999.0f;
      cleanHeadDeg = headingDeg;
      lastError = sr.hasLine ? sr.error : ((float)prevDir * 3.5f);
      dFiltered = 0.0f; wasLostLine = true; lostInit = false; lostSearchStartMs = 0;
      lostStartMs = millis(); lostStartMM = totalDistMM;
      lastSharpDir = sr.hasLine ? 0 : prevDir;
      straightMM = 0.0f; vCmdPrev = 0.0f;
      resetWheelPI(); setMotorRaw(0, 0); lastPwmL = lastPwmR = 0;
      return;
    }
    setMotorRaw(cmdL, cmdR); lastPwmL = cmdL; lastPwmR = cmdR;
    maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt, headingDeg, cmdL, cmdR, invertedMode, turnStage, finishBraking);
    return;
  }

  // 6. BÁM LINE PID + ENCODER PI
  int pwmL = 0, pwmR = 0;
  if (sr.hasLine) {
    lostStartMM = totalDistMM; lostStartMs = millis(); lostInit = false; lostSearchStartMs = 0;
    if (fabsf(sr.error) >= 0.85f) lastSharpDir = (sr.error > 0.0f) ? 1 : -1;
    else if (fabsf(sr.error) < 0.30f) lastSharpDir = 0;
    straightMM = (fabsf(sr.error) < 0.60f && !invertedMode) ? (straightMM + fabsf(dsMM)) : 0.0f;

    float rawD = 0.0f;
    if (wasLostLine) { lastError = sr.error; dFiltered = 0.0f; wasLostLine = false; }
    else { rawD = constrain((sr.error - lastError) * (0.005f / dt), -4.0f, 4.0f); lastError = sr.error; }
    dFiltered = D_FILTER_ALPHA * rawD + (1.0f - D_FILTER_ALPHA) * dFiltered;

    int floorPWM = finishBraking ? 0 : PWM_PIVOT_MIN;
    int effBase  = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), floorPWM, maxSpeed);
    if (postTurnT < 0.30f) effBase = min(effBase, 130);

    float activeKp = (straightMM > 150.0f && fabsf(kappaLive) < 0.4f) ? (kp * STRAIGHT_KP_SC) : kp;
    float corr = 0.0f;
    if (sr.invTransition) { dFiltered = 0.0f; }
    else {
      corr = activeKp * sr.error + kd * dFiltered;
      float eAbs = fabsf(sr.error);
      if (eAbs > 2.0f) corr *= 1.0f + EDGE_BOOST_MAX * min(1.0f, (eAbs - 2.0f) / 1.5f);
    }

    int dynBase = effBase;
    if (!finishBraking) {
      float ratio = sr.invTransition ? 0.0f : min(1.0f, fabsf(sr.error) / 3.5f);
      int localMin = min(40, effBase);
      dynBase = max(localMin, effBase - (int)(powf(ratio, CURVE_EXP) * max(0, effBase - localMin)));
    }

    int rawL = dynBase + (int)corr, rawR = dynBase - (int)corr;
    if (rawL > maxSpeed)      { rawR -= (rawL - maxSpeed); rawL = maxSpeed; }
    else if (rawR > maxSpeed) { rawL -= (rawR - maxSpeed); rawR = maxSpeed; }
    pwmL = constrain(rawL, -maxSpeed, maxSpeed);
    pwmR = constrain(rawR, -maxSpeed, maxSpeed);

    if (ENABLE_ENCODERS && USE_ENCODER_PI) {
      float errVL = (pwmL / 255.0f) * MAX_SPEED_MMS - velL_filt;
      float errVR = (pwmR / 255.0f) * MAX_SPEED_MMS - velR_filt;
      float outL = pwmL + velKp * errVL + velKi * velIntegralL;
      float outR = pwmR + velKp * errVR + velKi * velIntegralR;
      if (!((outL >= maxSpeed && errVL > 0.0f) || (outL <= -maxSpeed && errVL < 0.0f)))
        velIntegralL = constrain(velIntegralL + errVL * dt, -velIntClamp, velIntClamp);
      if (!((outR >= maxSpeed && errVR > 0.0f) || (outR <= -maxSpeed && errVR < 0.0f)))
        velIntegralR = constrain(velIntegralR + errVR * dt, -velIntClamp, velIntClamp);
      pwmL = constrain(pwmL + (int)(velKp * errVL + velKi * velIntegralL), -maxSpeed, maxSpeed);
      pwmR = constrain(pwmR + (int)(velKp * errVR + velKi * velIntegralR), -maxSpeed, maxSpeed);
    }
    lastPwmL = pwmL; lastPwmR = pwmR;
    setMotorRaw(pwmL, pwmR);
  } else {
    // 7. Mất line: bắc cầu đoạn đứt thẳng/cong theo kappaLive, hoặc quét tìm line
    wasLostLine = true; straightMM = 0.0f; resetWheelPI();
    bool hadRecentEdge = (recentEdgeDir != 0) && ((totalDistMM - recentEdgeMM) <= 45.0f);
    if (!lostInit) {
      lostInit = true;
      lostStartMM = totalDistMM; lostStartMs = millis();
      lostHeadDeg = headingDeg; lostErrSnap = lastError;
      if (hadRecentEdge) lostDir = recentEdgeDir;
      else lostDir = (lastSharpDir != 0) ? lastSharpDir : ((lastError >= 0.0f) ? 1 : -1);
    }
    unsigned long lostMs = millis() - lostStartMs;
    float lostDist = fabsf(totalDistMM - lostStartMM);
    // Nếu vừa chạm mắt ngoài cùng (s[0]/s[7]) trong 45mm gần nhất -> là góc gắt/cua, TUYỆT ĐỐI không chạy thẳng bắc cầu!
    bool wasCentered = finishBraking || (!hadRecentEdge && fabsf(lostErrSnap) < 1.5f);
    // Dự phòng ô trắng Finish viền siêu mảnh 2-3mm: vào trắng thẳng >= 65mm hoặc >= 130ms (sau Start) -> chốt finishBraking ngay!
    if (FREE_FINISH_MODE == 1 && !finishBraking && pastStart && wasCentered &&
        fabsf(kappaLive) < 0.45f && (lostDist >= 65.0f || lostMs >= 130UL)) {
      finishBraking = true; finishEntryMM = lostStartMM; finishEntryMs = lostStartMs; pendHead = lostHeadDeg;
      return;
    }
    bool inGap = wasCentered && (lostMs < (finishBraking ? 1500UL : 550UL)) && (lostDist < (finishBraking ? 450.0f : 260.0f));

    if (!wasCentered && lostMs < LOST_HOLD_MS) {
      pwmL = lastPwmL; pwmR = lastPwmR; setMotorRaw(pwmL, pwmR);
    } else if (inGap) {
      if (finishBraking && vCenter > vRefMMS + 180.0f)     { pwmL = pwmR = -25; setMotorRaw(-25, -25); }
      else if (finishBraking && vCenter > vRefMMS + 50.0f) { pwmL = pwmR = 0;   setMotorRaw(0, 0); }
      else {
        int baseG = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), finishBraking ? 0 : PWM_PIVOT_MIN, 150);
        float c = 0.0f;
        if (!finishBraking && fabsf(kappaLive) > 0.45f) {
          float kGap = constrain(kappaLive, -5.0f, 5.0f);
          float cFF  = -(float)baseG * (kGap * (WHEEL_TRACK_MM * 0.0005f));
          float expHead = lostHeadDeg + (kGap * 0.001f * lostDist) * RAD_TO_DEG_F;
          c = cFF + HEAD_HOLD_KP * (headingDeg - expHead);
        } else c = HEAD_HOLD_KP * (headingDeg - lostHeadDeg);
        pwmL = constrain(baseG + (int)c, -maxSpeed, maxSpeed);
        pwmR = constrain(baseG - (int)c, -maxSpeed, maxSpeed);
        setMotorRaw(pwmL, pwmR);
      }
    } else {
      if (lostSearchStartMs == 0) lostSearchStartMs = millis();
      unsigned long tS = millis() - lostSearchStartMs;
      if (tS >= 1300UL) { stopRobot("LOST!"); return; }
      int8_t d = (tS < 450UL) ? lostDir : (int8_t)(-lostDir);
      int sp = constrain(PWM_PIVOT_MIN + 35, PWM_PIVOT_MIN, 110);
      pwmL = d * sp; pwmR = -d * sp; setMotorRaw(pwmL, pwmR);
    }
  }
  maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt, headingDeg, pwmL, pwmR, invertedMode, turnStage, finishBraking);
}
