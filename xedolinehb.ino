/*
 * ============================================================================
 *  ROBOT DÒ LINE TỐC ĐỘ CAO - HUST ROBOTICS COMPETITION 2026 & MAP BẤT KỲ
 *  BẢN V1.2: TÍCH HỢP OLED SSD1306 (0x3C) + CẢM BIẾN KHOẢNG CÁCH VL53L0X (0x29)
 *            TRÊN BUS I2C (SDA=GPIO23, SCL=GPIO15), NÉ / DỪNG VẬT CẢN TRÊN LINE,
 *            GIAO DIỆN OLED KHÔNG TRỄ LOOP 200Hz, HỖ TRỢ XE NGẮN SENSOR_OFFSET_MM
 *    - freemap=0 (Mặc định): Sa bàn chuẩn HUST 2026 (MAP_SCALE 0.85/1.00)
 *    - freemap=1 (FREE_MAP): Map bất kỳ Dễ/Khó (góc 90°, T/X, R80, đảo màu, đứt line)
 *    - Thư viện cần cài trong Arduino IDE:
 *        1. Adafruit GFX Library
 *        2. Adafruit SSD1306
 *        3. Adafruit VL53L0X
 *  LƯU Ý PHẦN CỨNG: GPIO23 nay dùng làm I2C SDA -> nối cứng chân STBY của TB6612FNG lên 3.3V!
 * ============================================================================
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
#include <stdarg.h>
#include <string.h>

struct SensorResult {
  bool     hasLine;
  bool     leftBranch;
  bool     rightBranch;
  bool     leftL;
  bool     rightL;
  bool     tJunction;
  bool     ySplit;
  bool     leftEdge;
  bool     rightEdge;
  bool     allDark;
  bool     invTransition;
  uint8_t  activeCount;
  float    error;
  uint32_t readUs;
};

// ================= 1. CẤU HÌNH CHIẾN THUẬT & CÔNG TẮC =================
const bool ENABLE_ENCODERS = true;

bool USE_FREE_MAP          = false;  // false: Sa bàn HUST 2026 | true: Map bất kỳ (lệnh freemap=1 / giữ BTN_MODE 1s)
uint8_t FREE_FINISH_MODE   = 1;      // 0: Tắt dừng đích | 1: Dừng ô trắng viền đen HOẶC vạch đen dày | 2: Chỉ vạch đen dày
float FREE_BASE_SPEED      = 780.0f; // Tốc độ chuẩn FREE_MAP (mm/s, nhân theo Mode 1/2/3; lệnh fv=)

// Cấu hình OLED & Cảm biến vật cản VL53L0X (lưu NVS)
bool    ENABLE_OLED        = true;
bool    ENABLE_VL53L0X     = true;
uint8_t OBS_MODE           = 2;      // 0: Tắt | 1: Dừng chờ | 2: Né vòng quay lại line (HUST Shortcut tự tông hộp) | 3: Chỉ tông hộp Shortcut
int     OBS_TRIG_MM        = 200;    // Khoảng cách phát hiện vật cản (mm, lệnh obsd=)
int8_t  OBS_SIDE           = 1;      // +1: né sang PHẢI | -1: né sang TRÁI (lệnh obsside=1/-1)
float   OBS_OUT_MM         = 220.0f; // Quãng đi chéo tách khỏi line khi né (mm, lệnh obsout=)
float   OBS_PASS_MM        = 260.0f; // Quãng đi song song vượt chiều dài vật cản (mm, lệnh obspass=)
int     TOF_OFFSET_MM      = -20;    // Bù sai số tĩnh VL53L0X (mm): thực 80mm / đo 100mm -> -20mm (lệnh tofoff=)

bool USE_HONEYCOMB_ROUTE_A = true;   // true: Phương án A | false: Phương án B
bool ENABLE_FEEDFORWARD    = true;
bool ENABLE_SPEED_PLANNER  = true;
bool ENABLE_CURVE_OPT      = true;
bool ENABLE_AUTO_INVERT    = true;
bool ENABLE_TRACKING_GATE  = true;
bool USE_ENCODER_PI        = true;
bool ENABLE_FINISH_STOP    = true;
bool ENABLE_STALL_RECOVERY = true;

const bool ACTIVE_ON_BLACK = false;  // false: line đen ADC THẤP, nền trắng CAO

// Thông số cơ khí & vật lý
float MAP_SCALE        = 0.85f;  // 0.85 cho sa bàn in 85% | 1.00 cho sa bàn thi đấu chuẩn (lệnh scale=)
float SENSOR_OFFSET_MM = 170.0f;
float CHAIN_COAST_MM   = 13.0f;  // trừ quãng phanh turnStage 15 trước khi xoay (lệnh coast=)
float A_BRAKE_MMSS     = 3800.0f;
float A_ACCEL_MMSS     = 3500.0f;
float S_STOP_FINISH_MM = 235.0f;
const float D_FILTER_ALPHA = 0.38f;
const float STRAIGHT_KP_SC = 0.86f;
const float VEL_EMA_ALPHA  = 0.35f;

// ---- Tham số cho XE DÀI (chỉnh nhanh bằng CLI, lưu bằng 'save') ----
float CURVE_EXP      = 1.35f;  // nhỏ hơn = giảm tốc sớm hơn khi lệch line (cũ 1.90)
float EDGE_BOOST_MAX = 0.60f;  // khuếch đại lái khi |error| > 2.0 (0 = tắt)
float FF_SIGN        = -1.0f;  // đảo dấu feedforward độ cong nếu bù ngược (lệnh ffsign=1 / -1)
const float HEAD_HOLD_KP = 2.0f;          // giữ hướng khi đi qua chỗ đứt line
const unsigned long LOST_HOLD_MS = 30;    // giữ lệnh cũ khi mất line thoáng qua

// ================= 2. THÔNG SỐ ENCODER & CƠ KHÍ =================
const int8_t ENC_L_SIGN = -1;
const int8_t ENC_R_SIGN =  1;

const float WHEEL_DIAMETER_MM = 68.0f;
const float WHEEL_TRACK_MM    = 155.313f;
const float TICKS_PER_REV     = 408.3f;
const float MM_PER_TICK       = (3.1415926f * WHEEL_DIAMETER_MM) / TICKS_PER_REV;
const float RAD_TO_DEG_F      = 57.2957795f;
float       MAX_SPEED_MMS     = 1050.0f;  // đo thực tế từ log encoder: v_thực / pwm * 255
const int   DEFAULT_PWM_PIVOT_MIN = 64;   // đo từ log: <=54 bị đứng bánh, >=58 quay mượt
int         PWM_PIVOT_MIN         = DEFAULT_PWM_PIVOT_MIN;

// ================= 3. SƠ ĐỒ CHÂN PHẦN CỨNG =================
const int LINE_PINS[8] = {36, 39, 34, 35, 32, 33, 25, 26};
const float WEIGHTS[8] = {-3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f};

// TB6612FNG (đã đổi đúng cặp chân chiều AIN1/2 <-> BIN1/2 khớp PWMA trái & PWMB phải)
// LƯU Ý: Chân STBY trên TB6612FNG nối cứng lên 3.3V để nhường GPIO23 cho I2C SDA
const int AIN1 = 18;
const int AIN2 = 21;
const int PWMA = 14;
const int BIN1 = 22;
const int BIN2 = 19;
const int PWMB = 27;

// I2C chung cho OLED 0.96" SSD1306 (0x3C) & Cảm biến laser VL53L0X (0x29)
const int I2C_SDA = 23;
const int I2C_SCL = 15;
const uint8_t OLED_ADDR = 0x3C;

// 2 Encoder 4x
const int ENC_L_A = 4;
const int ENC_L_B = 5;    // GPIO5 là chân strapping (dùng input được, tránh kéo cứng khi boot)
const int ENC_R_A = 16;
const int ENC_R_B = 17;

// Nút nhấn & LED
// LƯU Ý: GPIO12 / GPIO2 / GPIO15 là chân strapping, không giữ nút / kéo mức cao ngoài lúc cấp nguồn
const int BTN_START_CALIB = 13;
const int BTN_MODE        = 12;
const int LED_PIN         = 2;

const int PWM_FREQ = 5000;
const int PWM_RES  = 8;

// ================= 4. 3 CHẾ ĐỘ TỐC ĐỘ (LƯU TRONG NVS) =================
struct SpeedProfile {
  const char* name;
  float speedScale;
  int   maxPWM;
  int   minDynPWM;
  float kp;
  float kd;
  float kff;
};

const SpeedProfile DEFAULT_PROFILES[3] = {
  // Name    Scale   MaxPWM  MinDyn   Kp      Kd      Kff
  {"CHAM",   0.65f,  180,     85,   20.0f,  15.0f,  75.0f},
  {"VUA",    0.85f,  215,     90,   22.0f,  20.0f,  80.0f},
  {"NHANH",  1.00f,  245,     95,   25.0f,  28.0f,  85.0f}
};

SpeedProfile profiles[3] = {
  DEFAULT_PROFILES[0],
  DEFAULT_PROFILES[1],
  DEFAULT_PROFILES[2]
};

int   currentMode = 0;
float speedScale  = profiles[0].speedScale;
int   maxSpeed    = profiles[0].maxPWM;
int   minDynBase  = profiles[0].minDynPWM;
float kp          = profiles[0].kp;
float kd          = profiles[0].kd;
float kff         = profiles[0].kff;

float velKp        = 0.05f;
float velKi        = 0.10f;
float velIntClamp  = 300.0f;
float velIntegralL = 0.0f;
float velIntegralR = 0.0f;
float velL_filt    = 0.0f;
float velR_filt    = 0.0f;

// ================= 5. BẢNG SPEED ZONE (ĐƠN VỊ MM/S) =================
enum ZoneType : uint8_t {
  Z_LINE = 0,
  Z_CURVE,
  Z_INVERSION,
  Z_HONEYCOMB,
  Z_GEAR,
  Z_CURVED_GAP,
  Z_SHORTCUT,
  Z_HUST,
  Z_BUMP,
  Z_FINISH
};

struct SpeedZone {
  float    sStartMM;
  float    sEndMM;
  float    vMaxMMS;
  float    curvatureInvM;
  ZoneType type;
};

const SpeedZone ZONES_ROUTE_A[] = {
  {    0.0f,   220.0f,  950.0f,  0.00f, Z_LINE},
  {  220.0f,   840.0f, 1250.0f,  0.00f, Z_LINE},
  {  840.0f,  1293.0f,  620.0f, -8.00f, Z_CURVE},
  { 1293.0f,  1843.0f,  780.0f,  0.00f, Z_INVERSION},
  { 1843.0f,  2471.0f,  850.0f, +3.33f, Z_CURVE},
  { 2471.0f,  2700.0f,  900.0f,  0.00f, Z_LINE},
  { 2700.0f,  3040.0f,  620.0f, -8.00f, Z_CURVE},
  { 3040.0f,  3350.0f,  750.0f,  0.00f, Z_LINE},
  { 3350.0f,  3794.0f,  820.0f,  0.00f, Z_LINE},
  { 3794.0f,  4610.0f,  820.0f,  0.00f, Z_HONEYCOMB},
  { 4610.0f,  5050.0f,  600.0f,  0.00f, Z_LINE},
  { 5050.0f,  5302.0f,  520.0f,  0.00f, Z_LINE},
  { 5302.0f,  7200.0f,  520.0f,  0.00f, Z_GEAR},
  { 7200.0f,  7360.0f,  540.0f,  0.00f, Z_GEAR},
  { 7360.0f,  7520.0f,  580.0f, -1.74f, Z_GEAR},
  { 7520.0f,  8850.0f,  760.0f, -1.74f, Z_CURVED_GAP},
  { 8850.0f,  9680.0f,  950.0f,  0.00f, Z_SHORTCUT},
  { 9680.0f, 10050.0f, 1200.0f,  0.00f, Z_SHORTCUT},
  {10050.0f, 10260.0f,  800.0f,  0.00f, Z_SHORTCUT},
  {10260.0f, 10460.0f,  880.0f,  0.00f, Z_SHORTCUT},
  {10460.0f, 11180.0f, 1200.0f,  0.00f, Z_SHORTCUT},
  {11180.0f, 11520.0f,  900.0f,  0.00f, Z_BUMP},
  {11520.0f, 12020.0f,  820.0f,  0.00f, Z_BUMP},
  {12020.0f, 12180.0f,  760.0f,  0.00f, Z_BUMP},
  {12180.0f, 12280.0f,  800.0f,  0.00f, Z_HUST},
  {12280.0f, 12540.0f,  880.0f,  0.00f, Z_HUST},
  {12540.0f, 12680.0f,  760.0f,  0.00f, Z_HUST},
  {12680.0f, 13040.0f,  820.0f,  0.00f, Z_BUMP},
  {13040.0f, 13820.0f,  780.0f,  0.00f, Z_HUST},
  {13820.0f, 14040.0f, 1000.0f,  0.00f, Z_LINE},
  {14040.0f, 15200.0f, 1400.0f,  0.00f, Z_LINE},
  {15200.0f, 16000.0f,  750.0f,  0.00f, Z_FINISH}
};
const uint8_t NUM_ZONES_A = sizeof(ZONES_ROUTE_A) / sizeof(ZONES_ROUTE_A[0]);

const SpeedZone ZONES_ROUTE_B[] = {
  {    0.0f,   220.0f,  950.0f,  0.00f, Z_LINE},
  {  220.0f,   840.0f, 1250.0f,  0.00f, Z_LINE},
  {  840.0f,  1293.0f,  620.0f, -8.00f, Z_CURVE},
  { 1293.0f,  1843.0f,  780.0f,  0.00f, Z_INVERSION},
  { 1843.0f,  2471.0f,  850.0f, +3.33f, Z_CURVE},
  { 2471.0f,  2700.0f,  900.0f,  0.00f, Z_LINE},
  { 2700.0f,  3040.0f,  620.0f, -8.00f, Z_CURVE},
  { 3040.0f,  3794.0f,  800.0f,  0.00f, Z_LINE},
  { 3794.0f,  4841.0f,  800.0f,  0.00f, Z_HONEYCOMB},
  { 4841.0f,  5533.0f,  560.0f,  0.00f, Z_LINE},
  { 5533.0f,  7751.0f,  520.0f,  0.00f, Z_GEAR},
  { 7751.0f,  9081.0f,  760.0f, -1.74f, Z_CURVED_GAP},
  { 9081.0f, 11411.0f, 1050.0f,  0.00f, Z_SHORTCUT},
  {11411.0f, 12411.0f,  820.0f,  0.00f, Z_BUMP},
  {12411.0f, 12911.0f,  860.0f,  0.00f, Z_HUST},
  {12911.0f, 13271.0f,  820.0f,  0.00f, Z_BUMP},
  {13271.0f, 14051.0f,  780.0f,  0.00f, Z_HUST},
  {14051.0f, 15431.0f, 1400.0f,  0.00f, Z_LINE},
  {15431.0f, 16231.0f,  750.0f,  0.00f, Z_FINISH}
};
const uint8_t NUM_ZONES_B = sizeof(ZONES_ROUTE_B) / sizeof(ZONES_ROUTE_B[0]);

const uint16_t PLAN_STEP_MM = 50;
const uint16_t PLAN_LEN     = 340;
float vPlanMMS[PLAN_LEN];

// ================= 6. BẢNG NÚT GIAO (TỌA ĐỘ CHUẨN 100%, TỰ SCALE THEO MAP_SCALE) =================
// dir: +1 = rẽ PHẢI, -1 = rẽ TRÁI (heading giảm khi rẽ phải)
const uint8_t TF_NONE      = 0x00;
const uint8_t TF_PURE_ENC  = 0x01; // Xoay thuần encoder (không dùng lineCaught/stage 25) khi cạnh sau < SENSOR_OFFSET_MM
const uint8_t TF_ABS_START = 0x02; // Lưu mốc hướng tuyệt đối absRefHead khi bắt đầu chuỗi (Tổ ong / vòm chữ H)
const uint8_t TF_ABS_HEAD  = 0x04; // Xoay về góc tuyệt đối (absRefHead + absDeg) để chống cộng dồn sai số góc

struct TurnEvent {
  int8_t   dir;
  float    deg;
  float    sExpect;
  float    tol;
  ZoneType zone;
  float    chainAdvMM; // chiều dài đoạn nối hình học 100% (mm); >0 = tự nối chuỗi sau lượt rẽ trước
  float    absDeg;     // góc mục tiêu so với absRefHead khi bật TF_ABS_HEAD
  uint8_t  flags;
};

const TurnEvent PLAN_A[] = {
  // Tổ ong (7 lục giác cạnh 115.5mm, nửa cạnh 57.7mm): idx 0..7 xoay thuần encoder theo góc tuyệt đối, idx 8 bắt line thoát
  {+1,  90.0f,  3793.7f,  450.0f, Z_HONEYCOMB,   0.0f, -90.0f, TF_PURE_ENC | TF_ABS_START | TF_ABS_HEAD},
  {-1,  60.0f,  3851.5f,   80.0f, Z_HONEYCOMB,  57.7f, -30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  3966.9f,   80.0f, Z_HONEYCOMB, 115.5f, +30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  60.0f,  4082.4f,   80.0f, Z_HONEYCOMB, 115.5f, -30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  4197.9f,   80.0f, Z_HONEYCOMB, 115.5f, +30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  60.0f,  4313.3f,   80.0f, Z_HONEYCOMB, 115.5f, -30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  4428.8f,   80.0f, Z_HONEYCOMB, 115.5f, +30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  4544.3f,   80.0f, Z_HONEYCOMB, 115.5f, +90.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  90.0f,  4602.0f,   80.0f, Z_HONEYCOMB,  57.7f,   0.0f, TF_ABS_HEAD},
  // Giao đường chéo sau Tổ ong (p_split thực tế ở 4160mm @85% = 4894*0.85; cửa sổ 4101..4263mm, sau cửa Tổ ong 4082mm)
  { 0,   0.0f,  4920.0f,   95.0f, Z_LINE,        0.0f,   0.0f, TF_NONE},
  // Lối tắt có thưởng: idx 10 chỉ neo tọa độ tại ngã tư sau R574 (cửa sổ rộng phủ đủ Mode 1..3), idx 11 rẽ góc nhọn 100°
  { 0,   0.0f,  8950.0f,  550.0f, Z_SHORTCUT,    0.0f,   0.0f, TF_NONE},
  {-1, 100.0f, 10194.0f,  220.0f, Z_SHORTCUT,    0.0f,   0.0f, TF_NONE},
  // HUST: góc trên S/U (idx 12) & góc dưới S/U (idx 13) xoay thuần encoder góc tuyệt đối để tránh bắt nhầm vách trong chữ U (arccos(85/170)=60°)
  {-1,  90.0f, 12550.0f,  550.0f, Z_BUMP,        0.0f, +90.0f, TF_PURE_ENC | TF_ABS_START | TF_ABS_HEAD},
  {+1,  90.0f, 12620.0f,  260.0f, Z_HUST,        0.0f,   0.0f, TF_PURE_ENC | TF_ABS_HEAD},
  // Vòm dưới chữ H (200-200-200-100mm; ở 85% còn 170-170-170-85mm): nối chuỗi góc tuyệt đối, idx 18 bắt line về đích
  {+1,  90.0f, 13500.0f, 1100.0f, Z_BUMP,        0.0f, -90.0f, TF_PURE_ENC | TF_ABS_START | TF_ABS_HEAD},
  {-1,  90.0f, 13320.0f,   75.0f, Z_HUST,      200.0f,   0.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  90.0f, 13520.0f,   75.0f, Z_HUST,      200.0f, +90.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  90.0f, 13720.0f,   75.0f, Z_HUST,      200.0f,   0.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  90.0f, 13820.0f,   90.0f, Z_HUST,      100.0f, +90.0f, TF_ABS_HEAD},
};
const uint8_t LEN_PLAN_A = sizeof(PLAN_A) / sizeof(PLAN_A[0]);

const TurnEvent PLAN_B[] = {
  {+1,  90.0f,  3793.7f,  240.0f, Z_HONEYCOMB,   0.0f, -90.0f, TF_PURE_ENC | TF_ABS_START | TF_ABS_HEAD},
  {-1,  60.0f,  3851.5f,   80.0f, Z_HONEYCOMB,  57.7f, -30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  60.0f,  3966.9f,   80.0f, Z_HONEYCOMB, 115.5f, -90.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  4544.3f,  160.0f, Z_HONEYCOMB,   0.0f,   0.0f, TF_PURE_ENC},
  {+1,  90.0f,  4833.0f,  120.0f, Z_HONEYCOMB,   0.0f,   0.0f, TF_NONE},
  { 0,   0.0f,  5151.0f,   95.0f, Z_LINE,        0.0f,   0.0f, TF_NONE},
  { 0,   0.0f,  9181.0f,  550.0f, Z_SHORTCUT,    0.0f,   0.0f, TF_NONE},
  {-1, 100.0f, 10425.0f,  220.0f, Z_SHORTCUT,    0.0f,   0.0f, TF_NONE},
  {-1,  90.0f, 12781.0f,  550.0f, Z_BUMP,        0.0f, +90.0f, TF_PURE_ENC | TF_ABS_START | TF_ABS_HEAD},
  {+1,  90.0f, 12851.0f,  260.0f, Z_HUST,        0.0f,   0.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  90.0f, 13731.0f, 1100.0f, Z_BUMP,        0.0f, -90.0f, TF_PURE_ENC | TF_ABS_START | TF_ABS_HEAD},
  {-1,  90.0f, 13551.0f,   75.0f, Z_HUST,      200.0f,   0.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  90.0f, 13751.0f,   75.0f, Z_HUST,      200.0f, +90.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  90.0f, 13951.0f,   75.0f, Z_HUST,      200.0f,   0.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  90.0f, 14051.0f,   90.0f, Z_HUST,      100.0f, +90.0f, TF_ABS_HEAD},
};
const uint8_t LEN_PLAN_B = sizeof(PLAN_B) / sizeof(PLAN_B[0]);

// ================= 7. RING-BUFFER LOG RAM (2400 MẪU) =================
struct LogSample {
  uint32_t tMs;
  float    sMM;
  int16_t  err100;
  int16_t  vRef;
  int16_t  vL;
  int16_t  vR;
  int16_t  head10;
  int16_t  pwmL;
  int16_t  pwmR;
  uint8_t  zone;
  uint8_t  jnc;
  uint8_t  act;
  uint8_t  flags;
};
const uint16_t LOG_CAP = 2400;
LogSample logBuf[LOG_CAP];
uint16_t  logHead = 0;
uint16_t  logCount = 0;
uint8_t   logDecim = 0;

extern int sensorMin[8];
extern int sensorMax[8];

void pushLog(uint32_t tMs, float sMM, float err, float vRef, float vL, float vR,
             float headDeg, int pwmL, int pwmR, uint8_t z, uint8_t j, uint8_t act, uint8_t flags) {
  logBuf[logHead] = {
    tMs,
    sMM,
    (int16_t)constrain((long)lroundf(err * 100.0f), -32000L, 32000L),
    (int16_t)constrain((long)lroundf(vRef), -32000L, 32000L),
    (int16_t)constrain((long)lroundf(vL), -32000L, 32000L),
    (int16_t)constrain((long)lroundf(vR), -32000L, 32000L),
    (int16_t)constrain((long)lroundf(headDeg * 10.0f), -32000L, 32000L),
    (int16_t)pwmL,
    (int16_t)pwmR,
    z, j, act, flags
  };
  logHead = (logHead + 1) % LOG_CAP;
  if (logCount < LOG_CAP) logCount++;
}

inline void maybePushLog(uint32_t tMs, float sMM, const SensorResult &sr, float vRef,
                         float vL, float vR, float headDeg, int pwmL, int pwmR,
                         uint8_t z, uint8_t j, bool invMode, uint8_t turnSt, bool finBrk) {
  if ((++logDecim & 1) == 0) {
    uint8_t fl = (sr.hasLine     ? 0x01 : 0)
               | (invMode        ? 0x02 : 0)
               | (sr.tJunction   ? 0x04 : 0)
               | (sr.leftBranch  ? 0x08 : 0)
               | (sr.rightBranch ? 0x10 : 0)
               | (sr.ySplit      ? 0x20 : 0)
               | ((turnSt > 0)   ? 0x40 : 0)
               | (finBrk         ? 0x80 : 0);
    pushLog(tMs, sMM, sr.error, vRef, vL, vR, headDeg, pwmL, pwmR, z, j, sr.activeCount, fl);
  }
}

void dumpLogCSV() {
  Serial.println("=== RING-BUFFER LOG (CSV) ===");
  Serial.printf("#META FreeMap=%d FStop=%u FreeV=%.0f Mode=%d(%s) Route=%c MapScale=%.2f Scale=%.2f MaxPWM=%d MinDyn=%d Kp=%.2f Kd=%.2f Kff=%.2f\n",
                USE_FREE_MAP ? 1 : 0, FREE_FINISH_MODE, FREE_BASE_SPEED,
                currentMode + 1, profiles[currentMode].name, USE_HONEYCOMB_ROUTE_A ? 'A' : 'B',
                MAP_SCALE, speedScale, maxSpeed, minDynBase, kp, kd, kff);
  Serial.println("t_ms,s_mm,err,vRef_mms,vL_mms,vR_mms,head_deg,pwmL,pwmR,zone,jncIdx,act,flags");
  uint16_t start = (logCount == LOG_CAP) ? logHead : 0;
  for (uint16_t i = 0; i < logCount; i++) {
    const LogSample &ls = logBuf[(start + i) % LOG_CAP];
    Serial.printf("%lu,%.1f,%.2f,%d,%d,%d,%.1f,%d,%d,%u,%u,%u,%u\n",
                  (unsigned long)ls.tMs, ls.sMM, ls.err100 * 0.01f,
                  ls.vRef, ls.vL, ls.vR, ls.head10 * 0.1f,
                  ls.pwmL, ls.pwmR, ls.zone, ls.jnc, ls.act, ls.flags);
  }
  Serial.println("=== END LOG ===");
}

// ================= 8. BIẾN TRẠNG THÁI, NVS & ENCODER ISR =================
Preferences prefs;

bool isRunning        = false;
bool invertedMode     = false;
bool debugSensorMode  = false;
bool debugEncoderMode = false;
bool missedRecovery   = false;
bool wasLostLine      = false;

float invEnterDistMM = 0.0f;
float invExitDistMM  = 0.0f;
uint8_t jncConfirmCnt = 0;
uint8_t btnStopConfirmCnt = 0;
unsigned long lastBtnSampleUs = 0;

const unsigned long LOOP_INTERVAL_US = 5000; // 200 Hz
unsigned long lastLoopUs  = 0;
unsigned long runStartMs  = 0;
unsigned long lastDebugMs = 0;

float lastError     = 0.0f;
float dFiltered     = 0.0f;
float totalDistMM   = 0.0f;
float headingDeg    = 0.0f;   // dương = quay TRÁI, âm = quay PHẢI
float straightMM    = 0.0f;
float vCmdPrev      = 0.0f;
int8_t lastSharpDir = 0;
float lostStartMM   = 0.0f;
unsigned long lostStartMs = 0;
int lastPwmL = 100, lastPwmR = 100;
float postTurnT = 1.0f;

// Trạng thái xử lý mất line
bool          lostInit          = false;
float         lostHeadDeg       = 0.0f;
float         lostErrSnap       = 0.0f;
int8_t        lostDir           = 1;
unsigned long lostSearchStartMs = 0;

uint8_t jncIdx        = 0;
int8_t  forcedDir     = 0;
float   forcedDeg     = 0.0f;
float   forcedAdvMM   = 155.0f;
bool    forcedPureEnc = false; // true: xoay thuần theo encoder, không dùng lineCaught/stage 25
bool    forcedUseAbs  = false; // true: xoay tới góc tuyệt đối forcedTargetHead
bool    hasAbsRef     = false; // true sau khi đã lấy mốc góc ngang absRefHead ở cửa vào Tổ ong
float   absRefHead    = 0.0f;  // mốc góc tuyệt đối khi bắt đầu chuỗi Tổ ong hoặc vòm chữ H
float   forcedTargetHead = 0.0f;
float   advHoldHead      = 0.0f; // góc giữ thẳng trong turnStage == 1
float   forcedChainExitS = -1.0f; // >=0: neo lại totalDistMM khi kết thúc bước cuối của chuỗi
uint8_t turnStage     = 0;     // 0: không rẽ | 1: tiến tới tâm nút | 2: xoay tại chỗ | 25: xoay chậm tìm line
float   turnStageT    = 0.0f;
float   turnBrakeT    = 0.0f;  // thời gian phanh chủ động tắt đà sau mỗi lượt xoay (45ms)
float   turnStartMM   = 0.0f;
float   turnStartHead = 0.0f;
float   straightLockUntilMM = -1.0f;
float   straightLockHead    = 0.0f;

bool  finishBraking  = false;
float finishEntryMM  = 0.0f;

// Trạng thái chế độ Map bất kỳ (FREE_MAP)
int8_t  freePendDir    = 0;     // -1: leftL | +1: rightL | 2: tJunction (chờ xác nhận rẽ 90° hay đi thẳng qua nhánh T/X)
float   freePendMM     = 0.0f;
float   freePendHead   = 0.0f;
float   freePreHead    = 0.0f;  // hướng sạch trước khi chạm nhánh
uint8_t freeLostCnt    = 0;     // số chu kỳ liên tiếp mất line sau khi thấy nhánh L/T
float   freeAllDarkMM  = 0.0f;  // quãng đường cả >=7 mắt đen liên tục (nhận diện vạch đích đen dày)
float   kappaLive      = 0.0f;  // độ cong tức thời ước lượng từ encoder (rad/m, dương = cua TRÁI)

// Đối tượng & trạng thái OLED SSD1306 + VL53L0X
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Adafruit_VL53L0X lox;
bool          oledOk             = false;
bool          tofOk              = false;
uint16_t      tofRawMM           = 2000;
uint16_t      tofDistMM          = 2000;
bool          tofValid           = false;
uint8_t       tofNearCnt         = 0;
unsigned long lastTofPollMs      = 0;
unsigned long lastOledMs         = 0;
float         lastIrNorm[8]      = {0};
float         lastRunDistMM      = 0.0f;
float         lastRunSec         = 0.0f;
char          lastStopReason[24] = "READY";

// Trạng thái né / dừng vật cản (VL53L0X)
uint8_t       obsStage           = 0;     // 0: bình thường | 1: phanh | 2: xoay ra | 3: tiến ra | 4: xoay song song | 5: vượt hộp | 6: xoay vào | 7: tìm line | 8: chỉnh thẳng
float         obsStageT          = 0.0f;
float         obsBaseHead        = 0.0f;
float         obsStartMM         = 0.0f;
bool          obsPaused          = false;
unsigned long obsClearSinceMs    = 0;
unsigned long obsCooldownUntilMs = 0;

unsigned long stallStartMs   = 0;
unsigned long reverseUntilMs = 0;
uint8_t       stallRetries   = 0;

int   sensorMin[8]      = {500, 500, 500, 500, 500, 500, 500, 500};
int   sensorMax[8]      = {3500, 3500, 3500, 3500, 3500, 3500, 3500, 3500};
float invSensorRange[8] = {1.0f / 3000.0f, 1.0f / 3000.0f, 1.0f / 3000.0f, 1.0f / 3000.0f,
                           1.0f / 3000.0f, 1.0f / 3000.0f, 1.0f / 3000.0f, 1.0f / 3000.0f};

char    cliBuf[48];
uint8_t cliLen = 0;
char    runTrace[256] = "";
uint16_t runTraceLen = 0;

void appendRunTrace(const char* fmt, ...) {
  if (runTraceLen >= sizeof(runTrace) - 2) return;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(runTrace + runTraceLen, sizeof(runTrace) - runTraceLen, fmt, ap);
  va_end(ap);
  if (n > 0) {
    runTraceLen = min((uint16_t)(sizeof(runTrace) - 1), (uint16_t)(runTraceLen + n));
  }
}

volatile int32_t encCountL = 0, encCountR = 0;
volatile uint8_t encStateL = 0, encStateR = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

DRAM_ATTR const int8_t QEM_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0,
};

static_assert(ENC_L_A < 32 && ENC_L_B < 32 && ENC_R_A < 32 && ENC_R_B < 32,
              "Encoder pins must be < 32 for fast GPIO_IN_REG read");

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
  encCountL = 0;
  encCountR = 0;
  portEXIT_CRITICAL(&encMux);
}

int32_t prevTickL = 0, prevTickR = 0;

// ================= 9. NVS STORAGE =================
void updateInvSensorRange() {
  for (int i = 0; i < 8; i++) {
    invSensorRange[i] = 1.0f / max(50.0f, (float)(sensorMax[i] - sensorMin[i]));
  }
}

void saveConfigToNVS() {
  if (prefs.begin("hrc2026", false)) {
    prefs.putBytes("sMin", sensorMin, sizeof(sensorMin));
    prefs.putBytes("sMax", sensorMax, sizeof(sensorMax));
    prefs.putInt("mode", currentMode);
    prefs.putBool("freeMap", USE_FREE_MAP);
    prefs.putUChar("fStop", FREE_FINISH_MODE);
    prefs.putFloat("freeV", FREE_BASE_SPEED);
    prefs.putUChar("obsMode", OBS_MODE);
    prefs.putInt("obsTrig", OBS_TRIG_MM);
    prefs.putChar("obsSide", OBS_SIDE);
    prefs.putFloat("obsOut", OBS_OUT_MM);
    prefs.putFloat("obsPass", OBS_PASS_MM);
    prefs.putInt("tofOff", TOF_OFFSET_MM);
    prefs.putBool("routeA", USE_HONEYCOMB_ROUTE_A);
    prefs.putFloat("mapSc", MAP_SCALE);
    prefs.putFloat("sensX", SENSOR_OFFSET_MM);
    prefs.putFloat("coast", CHAIN_COAST_MM);
    prefs.putFloat("aBrake", A_BRAKE_MMSS);
    prefs.putFloat("aAccel", A_ACCEL_MMSS);
    prefs.putFloat("sStop", S_STOP_FINISH_MM);
    prefs.putFloat("maxV", MAX_SPEED_MMS);
    prefs.putFloat("velKp", velKp);
    prefs.putFloat("velKi", velKi);
    prefs.putInt("pivMin", PWM_PIVOT_MIN);
    prefs.putFloat("cExp", CURVE_EXP);
    prefs.putFloat("boost", EDGE_BOOST_MAX);
    prefs.putFloat("ffSign", FF_SIGN);

    float pKp[3], pKd[3], pKff[3];
    for (int i = 0; i < 3; i++) {
      pKp[i]  = profiles[i].kp;
      pKd[i]  = profiles[i].kd;
      pKff[i] = profiles[i].kff;
    }
    prefs.putBytes("pKp", pKp, sizeof(pKp));
    prefs.putBytes("pKd", pKd, sizeof(pKd));
    prefs.putBytes("pKff", pKff, sizeof(pKff));
    prefs.end();
    Serial.println("[NVS] Da luu cau hinh vao Flash!");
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
          sensorMin[i] = tmpMin[i];
          sensorMax[i] = tmpMax[i];
        }
      }
    }
    int   vMode   = prefs.getInt("mode", 0);
    int   vPivMin = prefs.getInt("pivMin", DEFAULT_PWM_PIVOT_MIN);
    uint8_t vFStop = prefs.getUChar("fStop", 1);
    float vFreeV  = prefs.getFloat("freeV", 780.0f);
    uint8_t vObsM = prefs.getUChar("obsMode", 2);
    int   vObsTr  = prefs.getInt("obsTrig", 200);
    int8_t vObsS  = prefs.getChar("obsSide", 1);
    float vObsOut = prefs.getFloat("obsOut", 220.0f);
    float vObsPas = prefs.getFloat("obsPass", 260.0f);
    int   vTofOff = prefs.getInt("tofOff", -20);
    float vMapSc  = prefs.getFloat("mapSc", 0.85f);
    float vSensX  = prefs.getFloat("sensX", 170.0f);
    float vCoast  = prefs.getFloat("coast", 13.0f);
    float vABrake = prefs.getFloat("aBrake", 3800.0f);
    float vAAccel = prefs.getFloat("aAccel", 3500.0f);
    float vSStop  = prefs.getFloat("sStop", 235.0f);
    float vMaxV   = prefs.getFloat("maxV", 1050.0f);
    float vVelKp  = prefs.getFloat("velKp", 0.05f);
    float vVelKi  = prefs.getFloat("velKi", 0.10f);
    float vCExp   = prefs.getFloat("cExp", 1.35f);
    float vBoost  = prefs.getFloat("boost", 0.60f);
    float vFfSign = prefs.getFloat("ffSign", -1.0f);

    currentMode           = constrain(vMode, 0, 2);
    USE_FREE_MAP          = prefs.getBool("freeMap", false);
    FREE_FINISH_MODE      = (vFStop <= 2) ? vFStop : 1;
    FREE_BASE_SPEED       = isfinite(vFreeV)  ? constrain(vFreeV,  350.0f, 1200.0f) : 780.0f;
    OBS_MODE              = (vObsM <= 3) ? vObsM : 2;
    OBS_TRIG_MM           = constrain(vObsTr, 60, 600);
    OBS_SIDE              = (vObsS < 0) ? -1 : 1;
    OBS_OUT_MM            = isfinite(vObsOut) ? constrain(vObsOut, 100.0f, 450.0f)  : 220.0f;
    OBS_PASS_MM           = isfinite(vObsPas) ? constrain(vObsPas, 100.0f, 600.0f)  : 260.0f;
    TOF_OFFSET_MM         = constrain(vTofOff, -100, 100);
    USE_HONEYCOMB_ROUTE_A = prefs.getBool("routeA", true);
    MAP_SCALE             = isfinite(vMapSc)  ? constrain(vMapSc,  0.50f, 1.20f)    : 0.85f;
    SENSOR_OFFSET_MM      = isfinite(vSensX)  ? constrain(vSensX,  20.0f, 300.0f)   : 170.0f;
    CHAIN_COAST_MM        = isfinite(vCoast)  ? constrain(vCoast,  0.0f,  40.0f)    : 13.0f;
    A_BRAKE_MMSS          = isfinite(vABrake) ? constrain(vABrake, 500.0f, 15000.0f): 3800.0f;
    A_ACCEL_MMSS          = isfinite(vAAccel) ? constrain(vAAccel, 500.0f, 15000.0f): 3500.0f;
    S_STOP_FINISH_MM      = isfinite(vSStop)  ? constrain(vSStop,  50.0f, 400.0f)   : 235.0f;
    MAX_SPEED_MMS         = isfinite(vMaxV)   ? constrain(vMaxV,   400.0f, 3500.0f) : 1050.0f;
    velKp                 = isfinite(vVelKp)  ? constrain(vVelKp,  0.0f, 2.0f)      : 0.05f;
    velKi                 = isfinite(vVelKi)  ? constrain(vVelKi,  0.0f, 5.0f)      : 0.10f;
    PWM_PIVOT_MIN         = constrain(vPivMin, 25, 110);
    CURVE_EXP             = isfinite(vCExp)   ? constrain(vCExp,   0.8f, 3.0f)      : 1.35f;
    EDGE_BOOST_MAX        = isfinite(vBoost)  ? constrain(vBoost,  0.0f, 1.5f)      : 0.60f;
    FF_SIGN               = (isfinite(vFfSign) && vFfSign >= 0.0f) ? 1.0f : -1.0f;

    float pKp[3], pKd[3], pKff[3];
    if (prefs.getBytesLength("pKp") == sizeof(pKp)) {
      prefs.getBytes("pKp", pKp, sizeof(pKp));
      for (int i = 0; i < 3; i++) {
        if (isfinite(pKp[i])) profiles[i].kp = constrain(pKp[i], 0.0f, 200.0f);
      }
    }
    if (prefs.getBytesLength("pKd") == sizeof(pKd)) {
      prefs.getBytes("pKd", pKd, sizeof(pKd));
      for (int i = 0; i < 3; i++) {
        if (isfinite(pKd[i])) profiles[i].kd = constrain(pKd[i], 0.0f, 200.0f);
      }
    }
    if (prefs.getBytesLength("pKff") == sizeof(pKff)) {
      prefs.getBytes("pKff", pKff, sizeof(pKff));
      for (int i = 0; i < 3; i++) {
        if (isfinite(pKff[i])) profiles[i].kff = constrain(pKff[i], 0.0f, 400.0f);
      }
    }
    String lr = prefs.getString("lastRun", "");
    if (lr.length() > 0) {
      strncpy(runTrace, lr.c_str(), sizeof(runTrace) - 1);
      runTrace[sizeof(runTrace) - 1] = '\0';
      runTraceLen = strlen(runTrace);
    }
    prefs.end();
  }
  updateInvSensorRange();
}

// ================= 10. QUÉT NGƯỢC PHANH VẬT LÝ =================
void computeBackwardBrakeProfile() {
  const SpeedZone* zArr = USE_HONEYCOMB_ROUTE_A ? ZONES_ROUTE_A : ZONES_ROUTE_B;
  uint8_t zLen          = USE_HONEYCOMB_ROUTE_A ? NUM_ZONES_A : NUM_ZONES_B;
  float ms              = MAP_SCALE;
  float tightCurveSc    = sqrtf(min(1.0f, ms)); // khi sa bàn thu nhỏ, bán kính cua nhỏ đi -> giảm v theo sqrt(R)

  for (uint16_t i = 0; i < PLAN_LEN; i++) {
    float s = i * (float)PLAN_STEP_MM;
    float v = zArr[zLen - 1].vMaxMMS * speedScale;
    for (uint8_t z = 0; z < zLen; z++) {
      if (s >= zArr[z].sStartMM * ms && s <= zArr[z].sEndMM * ms) {
        float cSc = (zArr[z].type == Z_CURVE || zArr[z].type == Z_GEAR) ? tightCurveSc : 1.0f;
        v = zArr[z].vMaxMMS * speedScale * cSc;
        break;
      }
    }
    vPlanMMS[i] = v;
  }
  for (int i = PLAN_LEN - 2; i >= 0; i--) {
    float vNext = vPlanMMS[i + 1];
    float vAllowed = sqrtf(vNext * vNext + 2.0f * A_BRAKE_MMSS * (float)PLAN_STEP_MM);
    if (vPlanMMS[i] > vAllowed) vPlanMMS[i] = vAllowed;
  }
}

void queryPlan(float sMM, float &outV_mms, float &outKappa, ZoneType &outType) {
  float ms    = MAP_SCALE;
  float sAxle = max(0.0f, sMM);
  float sMid  = max(0.0f, sMM + 55.0f);
  float sSens = max(0.0f, sMM + SENSOR_OFFSET_MM);
  uint16_t idxA = min((uint16_t)(PLAN_LEN - 1), (uint16_t)(sAxle / PLAN_STEP_MM));
  uint16_t idxS = min((uint16_t)(PLAN_LEN - 1), (uint16_t)(sSens / PLAN_STEP_MM));
  outV_mms = min(vPlanMMS[idxA], vPlanMMS[idxS]);

  const SpeedZone* zArr = USE_HONEYCOMB_ROUTE_A ? ZONES_ROUTE_A : ZONES_ROUTE_B;
  uint8_t zLen          = USE_HONEYCOMB_ROUTE_A ? NUM_ZONES_A : NUM_ZONES_B;
  outKappa = 0.0f;
  for (uint8_t z = 0; z < zLen; z++) {
    if (sMid >= zArr[z].sStartMM * ms && sMid <= zArr[z].sEndMM * ms) {
      outKappa = zArr[z].curvatureInvM / ms;
      break;
    }
  }
  if (sSens > zArr[zLen - 1].sEndMM * ms) {
    outType = zArr[zLen - 1].type;
    return;
  }
  outType = Z_LINE;
  for (uint8_t z = 0; z < zLen; z++) {
    if (sSens >= zArr[z].sStartMM * ms && sSens <= zArr[z].sEndMM * ms) {
      outType = zArr[z].type;
      return;
    }
  }
}

// ================= 11. ĐỘNG CƠ, LED, PROFILE & CALIB =================
void setMotorRaw(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  if (leftPWM > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else if (leftPWM < 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  } else {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, HIGH);
  }

  if (rightPWM > 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else if (rightPWM < 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  } else {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, HIGH);
  }

  ledcWrite(PWMA, abs(leftPWM));
  ledcWrite(PWMB, abs(rightPWM));
}

void resetWheelPI() {
  velIntegralL = 0.0f;
  velIntegralR = 0.0f;
}

// ================= 11b. OLED SSD1306 & VL53L0X (NON-BLOCKING) =================
const char* obsModeShort(uint8_t m) {
  switch (m) {
    case 0: return "OFF";
    case 1: return "STOP";
    case 2: return (OBS_SIDE > 0) ? "AVD-R" : "AVD-L";
    case 3: return "PUSH";
    default: return "OFF";
  }
}

void initI2CPeripherals() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(20);

  if (ENABLE_OLED) {
    oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
    if (!oledOk) oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
    if (oledOk) {
      display.setTextWrap(false);
      display.clearDisplay();
      display.display();
      Serial.println("[I2C] OLED SSD1306 OK!");
    } else {
      Serial.println("[I2C] Khong thay OLED SSD1306 (0x3C/0x3D) -> bo qua.");
    }
  }

  if (ENABLE_VL53L0X) {
    tofOk = lox.begin(VL53L0X_I2C_ADDR, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
    if (tofOk) {
      lox.startRangeContinuous(20);
      Serial.println("[I2C] VL53L0X ToF OK (High-Speed Continuous 20ms)!");
    } else {
      Serial.println("[I2C] Khong thay VL53L0X (0x29) -> bo qua.");
    }
  }
}

// Đọc VL53L0X hoàn toàn không chặn (< 0.35ms khi có dữ liệu mới) -> an toàn trong loop 200Hz
void pollVL53L0X() {
  if (!ENABLE_VL53L0X || !tofOk) return;
  unsigned long nowMs = millis();
  if (nowMs - lastTofPollMs < 10UL) return;
  lastTofPollMs = nowMs;

  if (lox.isRangeComplete()) {
    uint16_t raw = lox.readRangeResult();
    tofRawMM = raw;
    if (raw >= 20 && raw <= 1800) {
      int corr = (int)raw + TOF_OFFSET_MM;
      tofDistMM = (uint16_t)constrain(corr, 0, 1800);
      tofValid  = true;
    } else {
      tofDistMM = 2000;
      tofValid  = false;
    }
    if (tofValid && tofDistMM <= (uint16_t)OBS_TRIG_MM) {
      if (tofNearCnt < 10) tofNearCnt++;
    } else {
      tofNearCnt = 0;
    }
  }
}

void oledShowSplash() {
  if (!oledOk) return;
  display.clearDisplay();
  display.drawRect(0, 0, 128, 64, SSD1306_WHITE);
  display.fillRect(2, 2, 124, 14, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(16, 5);
  display.print("HRC 2026 ROBOT");

  display.setTextColor(SSD1306_WHITE);
  display.setCursor(12, 22);
  display.print("Firmware V1.2 ToF");
  display.setCursor(12, 35);
  display.printf("VL53L0X: %s", tofOk ? "OK (25ms)" : "NOT FOUND");
  display.setCursor(12, 48);
  display.printf("I2C SDA:%d SCL:%d", I2C_SDA, I2C_SCL);
  display.display();
}

void oledShowBanner(const char* title, const char* line1, const char* line2) {
  if (!oledOk) return;
  display.clearDisplay();
  display.fillRect(0, 0, 128, 15, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(6, 4);
  display.print(title);

  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(4, 24);
  display.print(line1);
  display.setCursor(4, 42);
  display.print(line2);
  display.display();
}

void oledShowRunning() {
  if (!oledOk) return;
  char l1[32], l2[32];
  snprintf(l1, sizeof(l1), "%s | M%d:%s", USE_FREE_MAP ? "FREEMAP" : "HUST26",
           currentMode + 1, profiles[currentMode].name);
  snprintf(l2, sizeof(l2), "OBS:%s(%dmm) X:%.0f", obsModeShort(OBS_MODE), OBS_TRIG_MM, SENSOR_OFFSET_MM);
  oledShowBanner("  >>> RUNNING <<<", l1, l2);
}

void oledDrawCalibProgress(int pct) {
  if (!oledOk) return;
  pct = constrain(pct, 0, 100);
  display.clearDisplay();
  display.fillRect(0, 0, 128, 14, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(14, 3);
  display.print("CALIB 8 MAT IR");

  display.setTextColor(SSD1306_WHITE);
  display.setCursor(6, 22);
  display.print("Quet qua lai line...");
  display.drawRect(8, 36, 112, 12, SSD1306_WHITE);
  int w = (108 * pct) / 100;
  if (w > 0) display.fillRect(10, 38, w, 8, SSD1306_WHITE);
  display.setCursor(52, 52);
  display.printf("%3d%%", pct);
  display.display();
}

void oledUpdateIdle(const SensorResult &sr) {
  if (!oledOk) return;
  display.clearDisplay();

  // Thanh tiêu đề đảo màu (0..10)
  display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(2, 2);
  display.print(USE_FREE_MAP ? "FREEMAP" : "HUST26");
  display.setCursor(74, 2);
  display.printf("M%d:%-5s", currentMode + 1, profiles[currentMode].name);

  // Dòng 2: Khoảng cách VL53L0X + chế độ vật cản
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(2, 13);
  if (!tofOk) {
    display.printf("ToF:ERR   [%s]", obsModeShort(OBS_MODE));
  } else if (tofValid) {
    display.printf("ToF:%4dmm [%s]", (int)tofDistMM, obsModeShort(OBS_MODE));
  } else {
    display.printf("ToF: ---  [%s]", obsModeShort(OBS_MODE));
  }

  // Dòng 3: Thông số chính & chiều dài cảm biến X
  display.setCursor(2, 23);
  if (USE_FREE_MAP) {
    display.printf("V:%.0f FS:%u  X:%.0f", FREE_BASE_SPEED, FREE_FINISH_MODE, SENSOR_OFFSET_MM);
  } else {
    display.printf("Rt:%c Sc:%.2f X:%.0f", USE_HONEYCOMB_ROUTE_A ? 'A' : 'B', MAP_SCALE, SENSOR_OFFSET_MM);
  }

  // Dòng 4 (y=34..51): Biểu đồ cột trực tiếp 8 mắt IR + lỗi bám line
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
  display.setCursor(92, 44);
  display.printf("A:%u", sr.activeCount);

  // Dòng cuối: kết quả lượt chạy gần nhất hoặc hướng dẫn nút bấm
  display.drawFastHLine(0, 53, 128, SSD1306_WHITE);
  display.setCursor(2, 56);
  if (lastRunDistMM > 100.0f) {
    display.printf("%-6.6s %.1fm %.1fs", lastStopReason, lastRunDistMM * 0.001f, lastRunSec);
  } else {
    display.print("[S]Run/Cal [M]Mod/Map");
  }
  display.display();
}

void stopRobot(const char* reason = "STOP") {
  bool wasRunning     = isRunning;
  isRunning           = false;
  forcedDir           = 0;
  forcedPureEnc       = false;
  forcedUseAbs        = false;
  forcedChainExitS    = -1.0f;
  turnStage           = 0;
  turnBrakeT          = 0.0f;
  obsStage            = 0;
  obsStageT           = 0.0f;
  obsPaused           = false;
  obsClearSinceMs     = 0;
  reverseUntilMs      = 0;
  stallStartMs        = 0;
  finishBraking       = false;
  straightLockUntilMM = -1.0f;
  freePendDir         = 0;
  freeLostCnt         = 0;
  freeAllDarkMM       = 0.0f;
  kappaLive           = 0.0f;
  btnStopConfirmCnt   = 0;
  setMotorRaw(0, 0);
  resetWheelPI();
  digitalWrite(LED_PIN, LOW);
  if (wasRunning && totalDistMM > 100.0f) {
    lastRunDistMM = totalDistMM;
    lastRunSec    = (millis() - runStartMs) * 0.001f;
    strncpy(lastStopReason, reason, sizeof(lastStopReason) - 1);
    lastStopReason[sizeof(lastStopReason) - 1] = '\0';
    appendRunTrace("END@%.0f(j%u,h%.0f,e%.1f)", totalDistMM, jncIdx, headingDeg, lastError);
    if (prefs.begin("hrc2026", false)) {
      prefs.putString("lastRun", runTrace);
      prefs.end();
    }
    char l1[32], l2[32];
    snprintf(l1, sizeof(l1), "s=%.0fmm | t=%.2fs", totalDistMM, lastRunSec);
    snprintf(l2, sizeof(l2), "%s | M%d:%s", USE_FREE_MAP ? "FREEMAP" : "HUST26",
             currentMode + 1, profiles[currentMode].name);
    oledShowBanner(reason, l1, l2);
    lastOledMs = millis() + 1800UL; // Giữ màn hình kết quả 1.8s trước khi quay lại dashboard
  }
}

void blinkLedBlocking(int times, int ms = 120) {
  if (isRunning) return;
  for (int i = 0; i < times; i++) {
    digitalWrite(LED_PIN, HIGH); delay(ms);
    digitalWrite(LED_PIN, LOW);  delay(ms);
  }
}

void applyProfile(int idx, bool persistNVS = true) {
  currentMode = idx % 3;
  speedScale  = profiles[currentMode].speedScale;
  maxSpeed    = profiles[currentMode].maxPWM;
  minDynBase  = profiles[currentMode].minDynPWM;
  kp          = profiles[currentMode].kp;
  kd          = profiles[currentMode].kd;
  kff         = profiles[currentMode].kff;
  computeBackwardBrakeProfile();
  if (persistNVS) saveConfigToNVS();
  Serial.printf(">>> MODE %d (%s): Scale=%.2f Kp=%.1f Kd=%.1f Kff=%.1f\n",
                currentMode + 1, profiles[currentMode].name, speedScale, kp, kd, kff);
  blinkLedBlocking(currentMode + 1, 140);
}

void calibrateSensors() {
  stopRobot("CALIB");
  debugSensorMode  = false;
  debugEncoderMode = false;
  Serial.println(">>> CALIB 8 MAT IR (Dat xe sat san, quet qua lai line den & nen trang trong 3s)...");
  for (int i = 0; i < 8; i++) { sensorMin[i] = 4095; sensorMax[i] = 0; }
  unsigned long t0 = millis();
  unsigned long lastBarMs = 0;
  oledDrawCalibProgress(0);
  while (millis() - t0 < 3000) {
    unsigned long el = millis() - t0;
    digitalWrite(LED_PIN, (millis() / 100) % 2);
    for (int i = 0; i < 8; i++) {
      int v = (analogRead(LINE_PINS[i]) + analogRead(LINE_PINS[i])) >> 1;
      if (v < sensorMin[i]) sensorMin[i] = v;
      if (v > sensorMax[i]) sensorMax[i] = v;
    }
    if (millis() - lastBarMs >= 150) {
      lastBarMs = millis();
      oledDrawCalibProgress((int)((el * 100UL) / 3000UL));
    }
    delay(2);
  }
  digitalWrite(LED_PIN, LOW);
  int minSpan = 4095;
  Serial.print(">>> IR Contrast (Max-Min): ");
  for (int i = 0; i < 8; i++) {
    int span = sensorMax[i] - sensorMin[i];
    if (span < minSpan) minSpan = span;
    Serial.printf("[%d:%d] ", i, span);
    if (span < 150) {
      Serial.print("(!YEU) ");
      sensorMin[i] = 500;
      sensorMax[i] = 3500;
    }
  }
  Serial.println();
  updateInvSensorRange();
  saveConfigToNVS();
  char l1[32];
  snprintf(l1, sizeof(l1), "Min contrast: %d", minSpan);
  oledShowBanner("CALIB DONE!", l1, "Saved to NVS");
  lastOledMs = millis() + 1200UL;
  blinkLedBlocking(3, 100);
}

void resetConfigToDefault() {
  if (prefs.begin("hrc2026", false)) {
    prefs.clear();
    prefs.end();
  }
  for (int i = 0; i < 3; i++) profiles[i] = DEFAULT_PROFILES[i];
  for (int i = 0; i < 8; i++) { sensorMin[i] = 500; sensorMax[i] = 3500; }
  updateInvSensorRange();
  USE_FREE_MAP          = false;
  FREE_FINISH_MODE      = 1;
  FREE_BASE_SPEED       = 780.0f;
  OBS_MODE              = 2;
  OBS_TRIG_MM           = 200;
  OBS_SIDE              = 1;
  OBS_OUT_MM            = 220.0f;
  OBS_PASS_MM           = 260.0f;
  TOF_OFFSET_MM         = -20;
  USE_HONEYCOMB_ROUTE_A = true;
  MAP_SCALE             = 0.85f;
  SENSOR_OFFSET_MM      = 170.0f;
  CHAIN_COAST_MM        = 13.0f;
  A_BRAKE_MMSS          = 3800.0f;
  A_ACCEL_MMSS          = 3500.0f;
  S_STOP_FINISH_MM      = 235.0f;
  MAX_SPEED_MMS         = 1050.0f;
  velKp                 = 0.05f;
  velKi                 = 0.10f;
  PWM_PIVOT_MIN         = DEFAULT_PWM_PIVOT_MIN;
  CURVE_EXP             = 1.35f;
  EDGE_BOOST_MAX        = 0.60f;
  FF_SIGN               = -1.0f;
  applyProfile(0, false);
  Serial.println("[NVS] Da xoa NVS & khoi phuc cau hinh mac dinh!");
}

// ================= 12. ĐỌC 8 MẮT IR =================
SensorResult readLineSensors(ZoneType zType, float dsAbsMM) {
  uint32_t t0 = micros();
  SensorResult res = {};
  float dark[8];
  int darkCnt = 0;

  for (int i = 0; i < 8; i++) {
    int raw = (analogRead(LINE_PINS[i]) + analogRead(LINE_PINS[i])) >> 1;
    float norm = constrain((float)(raw - sensorMin[i]) * invSensorRange[i], 0.0f, 1.0f);
    dark[i] = ACTIVE_ON_BLACK ? norm : (1.0f - norm);
    if (dark[i] > 0.50f) darkCnt++;
  }

  float ms   = MAP_SCALE;
  float sEff = totalDistMM + SENSOR_OFFSET_MM;
  bool inInvWindow = USE_FREE_MAP ? true : (sEff >= 1150.0f * ms && sEff <= 2050.0f * ms);
  if (ENABLE_AUTO_INVERT && (inInvWindow || invertedMode)) {
    bool lw = (dark[0] > 0.55f) || (dark[1] > 0.60f);
    bool rw = (dark[7] > 0.55f) || (dark[6] > 0.60f);
    bool midW = (dark[2] < 0.45f) || (dark[3] < 0.45f) || (dark[4] < 0.45f) || (dark[5] < 0.45f);
    bool outW = (dark[0] < 0.35f) && (dark[1] < 0.35f) && (dark[6] < 0.35f) && (dark[7] < 0.35f);
    if (!invertedMode) {
      if (inInvWindow && lw && rw && midW && darkCnt >= 4 && darkCnt <= 7) {
        invEnterDistMM += dsAbsMM;
        float enterThresh = USE_FREE_MAP ? 22.0f : 20.0f;
        if (invEnterDistMM >= enterThresh) { invertedMode = true; invEnterDistMM = 0.0f; }
      } else {
        invEnterDistMM = 0.0f;
      }
    } else {
      if ((outW && darkCnt <= 3) || !inInvWindow) {
        invExitDistMM += dsAbsMM;
        if (invExitDistMM >= 25.0f || !inInvWindow) {
          invertedMode = false;
          invExitDistMM = 0.0f;
          if (!USE_FREE_MAP && inInvWindow && sEff >= 1650.0f * ms) {
            totalDistMM = max(0.0f, 1818.0f * ms - SENSOR_OFFSET_MM);
          }
        }
      } else {
        invExitDistMM = 0.0f;
      }
    }
  } else {
    invertedMode = false;
    invEnterDistMM = invExitDistMM = 0.0f;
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

  float rShift = (USE_HONEYCOMB_ROUTE_A ? 0.0f : 231.0f) * ms;

  if (!USE_FREE_MAP) {
    bool inRewBox = (zType == Z_SHORTCUT && sEff >= (9620.0f * ms + rShift) && sEff <= (10020.0f * ms + rShift));
    if (inRewBox && (sClean[2] + sClean[3] + sClean[4] + sClean[5]) > 0.35f) {
      sClean[0] = sClean[1] = sClean[6] = sClean[7] = 0.0f;
    }
  }

  int clStart[4], clEnd[4], clCnt = 0;
  bool inCl = false;
  for (int i = 0; i < 8; i++) {
    if (sClean[i] > 0.40f) {
      if (!inCl && clCnt < 4) { clStart[clCnt] = i; inCl = true; }
      if (inCl) clEnd[clCnt] = i;
    } else if (inCl) { clCnt++; inCl = false; }
  }
  if (inCl) clCnt++;

  if (ENABLE_TRACKING_GATE && clCnt >= 2) {
    int bestCl = 0;
    if (!USE_FREE_MAP &&
        ((zType == Z_LINE && sEff >= (4950.0f * ms + rShift) && sEff <= (5350.0f * ms + rShift)) ||
         (zType == Z_GEAR && sEff < (7300.0f * ms + rShift)))) {
      bestCl = clCnt - 1;
    } else if (!USE_FREE_MAP && (zType == Z_CURVED_GAP || (zType == Z_GEAR && sEff >= (7300.0f * ms + rShift)))) {
      bestCl = 0;
    } else if (!USE_FREE_MAP && zType == Z_SHORTCUT && sEff < (10100.0f * ms + rShift)) {
      bestCl = 0;
    } else if (!USE_FREE_MAP &&
               ((sEff >= (11150.0f * ms + rShift) && sEff <= (11520.0f * ms + rShift)) ||
                (sEff >= (12120.0f * ms + rShift) && sEff <= (12560.0f * ms + rShift)))) {
      bestCl = clCnt - 1;
    } else {
      float bestDiff = 999.0f;
      for (int c = 0; c < clCnt; c++) {
        float d = fabsf(0.5f * (WEIGHTS[clStart[c]] + WEIGHTS[clEnd[c]]) - lastError);
        if (d < bestDiff) { bestDiff = d; bestCl = c; }
      }
    }
    for (int i = 0; i < 8; i++) {
      if (i < clStart[bestCl] || i > clEnd[bestCl]) sClean[i] = 0.0f;
    }
  }

  float sumW = 0.0f, sumS = 0.0f;
  for (int i = 0; i < 8; i++) {
    if (s[i] > 0.45f) res.activeCount++;
    sumW += WEIGHTS[i] * sClean[i];
    sumS += sClean[i];
  }

  res.tJunction   = (!invertedMode) && (s[0] > 0.45f && s[7] > 0.45f) && (res.activeCount >= 5);
  res.leftBranch  = (!invertedMode) && (s[0] > 0.45f && s[1] > 0.45f && s[2] > 0.45f) && (s[7] < 0.40f);
  res.rightBranch = (!invertedMode) && (s[7] > 0.45f && s[6] > 0.45f && s[5] > 0.45f) && (s[0] < 0.40f);
  res.leftL       = (!invertedMode) && (s[0] > 0.45f && s[1] > 0.45f && s[2] > 0.45f) && (s[3] > 0.30f || s[4] > 0.30f) && (s[7] < 0.35f);
  res.rightL      = (!invertedMode) && (s[7] > 0.45f && s[6] > 0.45f && s[5] > 0.45f) && (s[4] > 0.30f || s[3] > 0.30f) && (s[0] < 0.35f);
  res.ySplit      = (!invertedMode) && ((clCnt >= 2) || (res.activeCount >= 4));
  res.leftEdge    = (!invertedMode) && ((s[0] > 0.45f) || (s[1] > 0.50f));
  res.rightEdge   = (!invertedMode) && ((s[7] > 0.45f) || (s[6] > 0.50f));
  res.allDark     = (!invertedMode) && (darkCnt >= 7);

  if (sumS >= 0.40f && res.activeCount > 0) {
    res.hasLine = true;
    float err = sumW / sumS;
    if (!USE_FREE_MAP) {
      // Vùng giao 2 đường chéo sau Tổ ong (p_split): không cho nhánh chéo bên trái kéo xe rẽ trái
      if (sEff >= (4750.0f * ms + rShift) && sEff <= (5350.0f * ms + rShift) &&
          res.activeCount >= 3 && err < -0.5f) err = 0.0f;
      if (sEff >= (7350.0f * ms + rShift) && sEff <= (7800.0f * ms + rShift) && res.activeCount >= 2 && err > 1.2f) err = 0.3f;
      if (sEff >= (11180.0f * ms + rShift) && sEff <= (11480.0f * ms + rShift) && res.activeCount >= 3 && err < -1.0f) err = -0.3f;
      uint8_t idxSU  = USE_HONEYCOMB_ROUTE_A ? 13 : 9;
      uint8_t idxHIn = USE_HONEYCOMB_ROUTE_A ? 14 : 10;
      if (jncIdx == idxSU && sEff >= (12120.0f * ms + rShift) && sEff <= (12560.0f * ms + rShift) &&
          res.activeCount >= 3 && err < -0.8f) err = 0.0f;
      if (jncIdx == idxHIn && res.activeCount >= 4 && err > 0.6f) err = 0.0f;
    }
    res.error = err;
  }
  res.readUs = micros() - t0;
  return res;
}

// ================= 13. KHỞI ĐỘNG LƯỢT CHẠY =================
void startRun() {
  resetEncoders();
  prevTickL = prevTickR = 0;
  totalDistMM = 0.0f;
  headingDeg  = 0.0f;
  straightMM  = 0.0f;
  vCmdPrev    = 0.0f;
  lastError   = 0.0f;
  dFiltered   = 0.0f;
  velL_filt = velR_filt = 0.0f;
  resetWheelPI();
  invertedMode = false;
  invEnterDistMM = invExitDistMM = 0.0f;
  jncConfirmCnt = 0;
  btnStopConfirmCnt = 0;
  lastBtnSampleUs = micros();
  jncIdx = 0;
  forcedDir = 0;
  forcedDeg = 0.0f;
  forcedAdvMM = max(35.0f, SENSOR_OFFSET_MM - 15.0f);
  forcedPureEnc = false;
  forcedUseAbs  = false;
  hasAbsRef     = false;
  absRefHead    = 0.0f;
  forcedTargetHead = 0.0f;
  advHoldHead      = 0.0f;
  forcedChainExitS = -1.0f;
  runTrace[0]   = '\0';
  runTraceLen   = 0;
  turnStage = 0;
  turnStageT = 0.0f;
  turnBrakeT = 0.0f;
  turnStartMM = 0.0f;
  turnStartHead = 0.0f;
  straightLockUntilMM = -1.0f;
  straightLockHead    = 0.0f;
  postTurnT = 1.0f;
  missedRecovery = false;
  wasLostLine    = false;
  lostInit       = false;
  lostHeadDeg    = 0.0f;
  lostErrSnap    = 0.0f;
  lostDir        = 1;
  lostSearchStartMs = 0;
  lastSharpDir   = 0;
  lastPwmL = 100;
  lastPwmR = 100;
  lostStartMM = 0.0f;
  lostStartMs = millis();
  finishBraking = false;
  finishEntryMM = 0.0f;
  freePendDir   = 0;
  freePendMM    = 0.0f;
  freePendHead  = 0.0f;
  freePreHead   = 0.0f;
  freeLostCnt   = 0;
  freeAllDarkMM = 0.0f;
  kappaLive     = 0.0f;
  obsStage      = 0;
  obsStageT     = 0.0f;
  obsBaseHead   = 0.0f;
  obsStartMM    = 0.0f;
  obsPaused     = false;
  obsClearSinceMs    = 0;
  obsCooldownUntilMs = 0;
  tofNearCnt         = 0;
  stallStartMs = 0;
  reverseUntilMs = 0;
  stallRetries = 0;
  logHead = 0; logCount = 0; logDecim = 0;
  debugSensorMode  = false;
  debugEncoderMode = false;

  computeBackwardBrakeProfile();
  oledShowRunning();   // Vẽ 1 lần duy nhất trước khi chạy -> 0ms trễ I2C trong vòng PID 200Hz!
  runStartMs = millis();
  lastLoopUs = micros();
  isRunning  = true;
  digitalWrite(LED_PIN, HIGH);
  Serial.printf(">>> START RUN! Map=%s Mode=%s Route=%c MapScale=%.2f FreeV=%.0f FStop=%u Obs=%s(%dmm) SensX=%.0f Enc=%d\n",
                USE_FREE_MAP ? "FREE_MAP" : "HUST2026", profiles[currentMode].name,
                USE_HONEYCOMB_ROUTE_A ? 'A' : 'B', MAP_SCALE, FREE_BASE_SPEED, FREE_FINISH_MODE,
                obsModeShort(OBS_MODE), OBS_TRIG_MM, SENSOR_OFFSET_MM, ENABLE_ENCODERS);
}

// ================= 14. SERIAL CLI NON-BLOCKING =================
void printStatus() {
  Serial.println("=== STATUS (V1.2 OLED+VL53L0X) ===");
  Serial.printf("Map=%s (freemap=%d) | FStop=%u | FreeV=%.0f mm/s | Mode=%d (%s) | Running=%d | Enc=%d\n",
                USE_FREE_MAP ? "FREE_MAP" : "HUST2026", USE_FREE_MAP ? 1 : 0,
                FREE_FINISH_MODE, FREE_BASE_SPEED,
                currentMode + 1, profiles[currentMode].name, isRunning, ENABLE_ENCODERS);
  Serial.printf("OLED=%s | VL53L0X=%s (dist=%umm raw=%u off=%+d) | ObsMode=%u (%s) Trig=%dmm Side=%+d Out=%.0f Pass=%.0f\n",
                oledOk ? "OK" : "ERR", tofOk ? "OK" : "ERR", (unsigned)tofDistMM, (unsigned)tofRawMM, TOF_OFFSET_MM,
                OBS_MODE, obsModeShort(OBS_MODE), OBS_TRIG_MM, (int)OBS_SIDE, OBS_OUT_MM, OBS_PASS_MM);
  Serial.printf("Route=%c | MapScale=%.2f | Scale=%.2f MaxPWM=%d MinDyn=%d | Kp=%.2f Kd=%.2f Kff=%.2f\n",
                USE_HONEYCOMB_ROUTE_A ? 'A' : 'B', MAP_SCALE,
                speedScale, maxSpeed, minDynBase, kp, kd, kff);
  Serial.printf("MaxV=%.0f SensX=%.1f Coast=%.1f SStop=%.0f PivMin=%d Exp=%.2f Boost=%.2f FFsign=%+.0f\n",
                MAX_SPEED_MMS, SENSOR_OFFSET_MM, CHAIN_COAST_MM, S_STOP_FINISH_MM,
                PWM_PIVOT_MIN, CURVE_EXP, EDGE_BOOST_MAX, FF_SIGN);
  Serial.print("IR Min/Max: ");
  for (int i = 0; i < 8; i++) Serial.printf("[%d:%d/%d] ", i, sensorMin[i], sensorMax[i]);
  Serial.println();
  if (runTraceLen > 0) Serial.printf("LastRun: %s\n", runTrace);
}

void executeCLICommand(const char* rawCmd) {
  char cmd[48];
  const char* p = rawCmd;
  while (*p == ' ' || *p == '\t') p++;
  size_t len = strlen(p);
  while (len > 0 && (p[len - 1] == ' ' || p[len - 1] == '\t')) len--;
  if (len == 0) return;
  if (len >= sizeof(cmd)) len = sizeof(cmd) - 1;
  memcpy(cmd, p, len);
  cmd[len] = '\0';

  if (strcmp(cmd, "stop") == 0 || strcmp(cmd, "x") == 0 || strcmp(cmd, "X") == 0) {
    stopRobot("SERIAL");
    Serial.println(">>> STOPPED BY SERIAL");
    return;
  }
  if (isRunning) return;

  if (strcmp(cmd, "go") == 0) { startRun(); }
  else if (strcmp(cmd, "calib") == 0) { calibrateSensors(); }
  else if (strcmp(cmd, "dump") == 0) { dumpLogCSV(); }
  else if (strcmp(cmd, "status") == 0) { printStatus(); }
  else if (strcmp(cmd, "save") == 0) { saveConfigToNVS(); }
  else if (strcmp(cmd, "resetnvs") == 0) { resetConfigToDefault(); }
  else if (strcmp(cmd, "mode1") == 0) { applyProfile(0, true); }
  else if (strcmp(cmd, "mode2") == 0) { applyProfile(1, true); }
  else if (strcmp(cmd, "mode3") == 0) { applyProfile(2, true); }
  else if (strcmp(cmd, "freemap=1") == 0) {
    USE_FREE_MAP = true;
    saveConfigToNVS();
    Serial.println(">>> MAP MODE: FREE_MAP (Map bat ky: goc 90, nhanh T/X, R80, dao mau, dut line)");
  }
  else if (strcmp(cmd, "freemap=0") == 0) {
    USE_FREE_MAP = false;
    saveConfigToNVS();
    Serial.println(">>> MAP MODE: HUST 2026 (Sa ban chuan)");
  }
  else if (strncmp(cmd, "fstop=", 6) == 0) {
    int v = atoi(cmd + 6);
    FREE_FINISH_MODE = (uint8_t)constrain(v, 0, 2);
    saveConfigToNVS();
    Serial.printf(">>> FREE_FINISH_MODE=%u (0:Tat | 1:O trang vien den + Vach den day | 2:Chi vach den day)\n", FREE_FINISH_MODE);
  }
  else if (strncmp(cmd, "fv=", 3) == 0) {
    float v = (float)atof(cmd + 3);
    FREE_BASE_SPEED = constrain(v, 350.0f, 1200.0f);
    Serial.printf("fv=%.0f mm/s (go 'save' de luu)\n", FREE_BASE_SPEED);
  }
  else if (strncmp(cmd, "obs=", 4) == 0) {
    int v = atoi(cmd + 4);
    OBS_MODE = (uint8_t)constrain(v, 0, 3);
    saveConfigToNVS();
    Serial.printf(">>> OBS_MODE=%u (%s) | 0:Tat | 1:Dung cho | 2:Ne vong | 3:Chi tong Shortcut\n",
                  OBS_MODE, obsModeShort(OBS_MODE));
  }
  else if (strncmp(cmd, "obsd=", 5) == 0) {
    OBS_TRIG_MM = constrain(atoi(cmd + 5), 60, 600);
    saveConfigToNVS();
    Serial.printf(">>> obsd=%d mm (da luu NVS)\n", OBS_TRIG_MM);
  }
  else if (strncmp(cmd, "obsside=", 8) == 0) {
    OBS_SIDE = (atoi(cmd + 8) < 0) ? -1 : 1;
    saveConfigToNVS();
    Serial.printf(">>> OBS_SIDE=%+d (%s)\n", (int)OBS_SIDE, (OBS_SIDE > 0) ? "PHAI" : "TRAI");
  }
  else if (strncmp(cmd, "obsout=", 7) == 0) {
    OBS_OUT_MM = constrain((float)atof(cmd + 7), 100.0f, 450.0f);
    Serial.printf("obsout=%.0f mm (go 'save' de luu)\n", OBS_OUT_MM);
  }
  else if (strncmp(cmd, "obspass=", 8) == 0) {
    OBS_PASS_MM = constrain((float)atof(cmd + 8), 100.0f, 600.0f);
    Serial.printf("obspass=%.0f mm (go 'save' de luu)\n", OBS_PASS_MM);
  }
  else if (strncmp(cmd, "tofoff=", 7) == 0) {
    TOF_OFFSET_MM = constrain(atoi(cmd + 7), -100, 100);
    saveConfigToNVS();
    Serial.printf(">>> TOF_OFFSET_MM=%+d mm (raw=%u -> dist=%d mm)\n",
                  TOF_OFFSET_MM, (unsigned)tofRawMM, constrain((int)tofRawMM + TOF_OFFSET_MM, 0, 1800));
  }
  else if (strcmp(cmd, "tof") == 0) {
    Serial.printf("VL53L0X ok=%d valid=%d dist=%u mm (raw=%u off=%+d | trig=%dmm mode=%s)\n",
                  tofOk ? 1 : 0, tofValid ? 1 : 0, (unsigned)tofDistMM, (unsigned)tofRawMM, TOF_OFFSET_MM,
                  OBS_TRIG_MM, obsModeShort(OBS_MODE));
  }
  else if (strcmp(cmd, "route=A") == 0 || strcmp(cmd, "route=a") == 0) {
    USE_HONEYCOMB_ROUTE_A = true;
    computeBackwardBrakeProfile();
    saveConfigToNVS();
    Serial.println(">>> Route A");
  }
  else if (strcmp(cmd, "route=B") == 0 || strcmp(cmd, "route=b") == 0) {
    USE_HONEYCOMB_ROUTE_A = false;
    computeBackwardBrakeProfile();
    saveConfigToNVS();
    Serial.println(">>> Route B");
  }
  else if (strcmp(cmd, "ir") == 0) {
    debugSensorMode = !debugSensorMode;
    if (debugSensorMode) debugEncoderMode = false;
    Serial.printf("ir=%d\n", debugSensorMode);
  }
  else if (strcmp(cmd, "enc") == 0) {
    debugEncoderMode = !debugEncoderMode;
    if (debugEncoderMode) {
      debugSensorMode = false;
      resetEncoders();
      prevTickL = prevTickR = 0;
      headingDeg = 0.0f;
    }
    Serial.printf("enc=%d\n", debugEncoderMode);
  }
  else if (strncmp(cmd, "kp=", 3) == 0) {
    kp = constrain(atof(cmd + 3), 0.0f, 200.0f);
    profiles[currentMode].kp = kp;
    Serial.printf("kp=%.2f (go 'save' de luu)\n", kp);
  }
  else if (strncmp(cmd, "kd=", 3) == 0) {
    kd = constrain(atof(cmd + 3), 0.0f, 200.0f);
    profiles[currentMode].kd = kd;
    Serial.printf("kd=%.2f (go 'save' de luu)\n", kd);
  }
  else if (strncmp(cmd, "kff=", 4) == 0) {
    kff = constrain(atof(cmd + 4), 0.0f, 400.0f);
    profiles[currentMode].kff = kff;
    Serial.printf("kff=%.2f (go 'save' de luu)\n", kff);
  }
  else if (strncmp(cmd, "ffsign=", 7) == 0) {
    FF_SIGN = (atof(cmd + 7) >= 0.0f) ? 1.0f : -1.0f;
    Serial.printf("ffsign=%+.0f (go 'save' de luu)\n", FF_SIGN);
  }
  else if (strncmp(cmd, "maxv=", 5) == 0) {
    MAX_SPEED_MMS = constrain((float)atof(cmd + 5), 400.0f, 3500.0f);
    Serial.printf("maxv=%.0f mm/s (go 'save' de luu)\n", MAX_SPEED_MMS);
  }
  else if (strncmp(cmd, "boost=", 6) == 0) {
    EDGE_BOOST_MAX = constrain((float)atof(cmd + 6), 0.0f, 1.5f);
    Serial.printf("boost=%.2f (go 'save' de luu)\n", EDGE_BOOST_MAX);
  }
  else if (strncmp(cmd, "exp=", 4) == 0) {
    CURVE_EXP = constrain((float)atof(cmd + 4), 0.8f, 3.0f);
    Serial.printf("exp=%.2f (go 'save' de luu)\n", CURVE_EXP);
  }
  else if (strncmp(cmd, "piv=", 4) == 0) {
    int v = atoi(cmd + 4);
    PWM_PIVOT_MIN = constrain(v, 25, 110);
    Serial.printf("piv=%d (go 'save' de luu)\n", PWM_PIVOT_MIN);
  }
  else if (strncmp(cmd, "sensx=", 6) == 0) {
    float v = (float)atof(cmd + 6);
    SENSOR_OFFSET_MM = constrain(v, 20.0f, 300.0f);
    Serial.printf("sensx=%.1f mm (go 'save' de luu)\n", SENSOR_OFFSET_MM);
  }
  else if (strncmp(cmd, "scale=", 6) == 0) {
    float v = (float)atof(cmd + 6);
    MAP_SCALE = constrain(v, 0.50f, 1.20f);
    computeBackwardBrakeProfile();
    Serial.printf("scale=%.2f (go 'save' de luu)\n", MAP_SCALE);
  }
  else if (strncmp(cmd, "coast=", 6) == 0) {
    float v = (float)atof(cmd + 6);
    CHAIN_COAST_MM = constrain(v, 0.0f, 40.0f);
    Serial.printf("coast=%.1f mm (go 'save' de luu)\n", CHAIN_COAST_MM);
  }
  else if (strncmp(cmd, "sstop=", 6) == 0) {
    float v = (float)atof(cmd + 6);
    S_STOP_FINISH_MM = constrain(v, 50.0f, 400.0f);
    Serial.printf("sstop=%.0f mm (go 'save' de luu)\n", S_STOP_FINISH_MM);
  }
  else {
    Serial.println("CLI: go | stop | calib | dump | status | save | resetnvs | enc | ir | tof | mode1..3 | route=A/B");
    Serial.println("     freemap=1/0 | fstop=0/1/2 | fv= | obs=0..3 | obsd= | obsside=1/-1 | obsout= | obspass= | tofoff=");
    Serial.println("     kp= kd= kff= | ffsign=1/-1 | maxv= | boost= | exp= | piv= | sensx= | scale= | coast= | sstop=");
  }
}

void pollSerialNonBlocking() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cliLen > 0) {
        cliBuf[cliLen] = '\0';
        executeCLICommand(cliBuf);
        cliLen = 0;
      }
    } else if (cliLen < sizeof(cliBuf) - 1) {
      cliBuf[cliLen++] = c;
    }
  }
}

// ================= 15. XỬ LÝ NÚT NHẤN =================
void handleButtons() {
  if (isRunning) {
    unsigned long nowUs = micros();
    if (nowUs - lastBtnSampleUs >= 5000UL) {
      lastBtnSampleUs = nowUs;
      if (digitalRead(BTN_START_CALIB) == LOW) {
        if (++btnStopConfirmCnt >= 3) {
          unsigned long elapsedMs = millis() - runStartMs;
          stopRobot("E-STOP");
          Serial.printf(">>> EMERGENCY STOP (s=%.1f mm | t=%.2f s)\n",
                        totalDistMM, elapsedMs * 0.001f);
          while (digitalRead(BTN_START_CALIB) == LOW) delay(10);
        }
      } else {
        btnStopConfirmCnt = 0;
      }
    }
    return;
  }

  if (digitalRead(BTN_START_CALIB) == LOW) {
    delay(25);
    if (digitalRead(BTN_START_CALIB) == LOW) {
      unsigned long tPress = millis();
      bool triggeredCalib = false;
      while (digitalRead(BTN_START_CALIB) == LOW) {
        if (millis() - tPress >= 1000) {
          triggeredCalib = true;
          calibrateSensors();
          while (digitalRead(BTN_START_CALIB) == LOW) delay(10);
          break;
        }
        delay(10);
      }
      if (!triggeredCalib) {
        delay(300);
        startRun();
      }
    }
  }

  if (!isRunning && digitalRead(BTN_MODE) == LOW) {
    delay(25);
    if (digitalRead(BTN_MODE) == LOW) {
      unsigned long tPress = millis();
      bool toggledFreeMap = false;
      while (digitalRead(BTN_MODE) == LOW) {
        if (millis() - tPress >= 1000) {
          toggledFreeMap = true;
          USE_FREE_MAP = !USE_FREE_MAP;
          saveConfigToNVS();
          Serial.printf(">>> MAP MODE TOGGLED: %s\n", USE_FREE_MAP ? "FREE_MAP (Map bat ky)" : "HUST 2026");
          oledShowBanner("MAP MODE CHANGED", USE_FREE_MAP ? "-> FREE_MAP" : "-> HUST 2026", "Saved to NVS");
          lastOledMs = millis() + 900UL;
          blinkLedBlocking(USE_FREE_MAP ? 5 : 2, 80);
          while (digitalRead(BTN_MODE) == LOW) delay(10);
          break;
        }
        delay(10);
      }
      if (!toggledFreeMap) {
        applyProfile(currentMode + 1, true);
      }
    }
  }
}

// ================= 16. SETUP & LOOP 200 HZ =================
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  for (int i = 0; i < 8; i++) pinMode(LINE_PINS[i], INPUT);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  // GPIO23 (SDA) & GPIO15 (SCL) dùng cho I2C OLED + VL53L0X (chân STBY của TB6612FNG nối cứng lên 3.3V)
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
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

  Serial.println("\n=== HRC 2026 + FREE_MAP + OLED/VL53L0X READY V1.2 (5kHz PWM, NVS) ===");
  loadConfigFromNVS();
  initI2CPeripherals();
  oledShowSplash();
  delay(850);
  applyProfile(currentMode, false);
}

void loop() {
  pollSerialNonBlocking();
  handleButtons();

  if (!isRunning) {
    pollVL53L0X();
    if (oledOk && ((long)(millis() - lastOledMs) >= 120L)) {
      lastOledMs = millis();
      SensorResult idleSr = readLineSensors(Z_LINE, 0.0f);
      oledUpdateIdle(idleSr);
    }
    if ((debugSensorMode || debugEncoderMode) && (millis() - lastDebugMs >= 200)) {
      lastDebugMs = millis();
      if (debugSensorMode) {
        SensorResult dbg = readLineSensors(Z_LINE, 0.0f);
        Serial.printf("IR(%luus): ", (unsigned long)dbg.readUs);
        for (int i = 0; i < 8; i++) Serial.printf("%4d ", analogRead(LINE_PINS[i]));
        Serial.printf("| err=%+.2f act=%u tof=%umm\n", dbg.error, dbg.activeCount, (unsigned)tofDistMM);
      } else if (debugEncoderMode) {
        int32_t curL, curR;
        readEncoders(curL, curR);
        float distL = curL * MM_PER_TICK;
        float distR = curR * MM_PER_TICK;
        float dDeg  = ((distR - distL) / WHEEL_TRACK_MM) * RAD_TO_DEG_F;
        Serial.printf("ENC L: %6ld (%6.1f mm) | ENC R: %6ld (%6.1f mm) | Heading: %+6.1f deg\n",
                      (long)curL, distL, (long)curR, distR, dDeg);
      }
    }
    return;
  }

  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs < LOOP_INTERVAL_US) return;
  float dt = constrain((nowUs - lastLoopUs) * 1e-6f, 0.001f, 0.020f);
  lastLoopUs = nowUs;

  // 1. Odometry
  int32_t curL = 0, curR = 0;
  if (ENABLE_ENCODERS) readEncoders(curL, curR);
  float dsL = (curL - prevTickL) * MM_PER_TICK;
  float dsR = (curR - prevTickR) * MM_PER_TICK;
  prevTickL = curL; prevTickR = curR;

  float dsMM = 0.5f * (dsL + dsR);
  float dThetaDeg = ((dsR - dsL) / WHEEL_TRACK_MM) * RAD_TO_DEG_F;
  bool inPivot = (turnStage == 2 || turnStage == 25 ||
                  obsStage == 2 || obsStage == 4 || obsStage == 6 || obsStage == 8);
  if (!inPivot) {   // không cộng quãng đường khi xoay tại chỗ
    totalDistMM = max(0.0f, totalDistMM + dsMM);
  }
  headingDeg += dThetaDeg;

  float rawVL = dsL / dt;
  float rawVR = dsR / dt;
  velL_filt = VEL_EMA_ALPHA * rawVL + (1.0f - VEL_EMA_ALPHA) * velL_filt;
  velR_filt = VEL_EMA_ALPHA * rawVR + (1.0f - VEL_EMA_ALPHA) * velR_filt;
  float vCenter = 0.5f * (velL_filt + velR_filt);
  postTurnT = min(1.0f, postTurnT + dt);

  // Đọc VL53L0X không chặn (chu kỳ 15ms, chỉ đọc I2C khi thanh ghi báo xong)
  pollVL53L0X();

  // Ước lượng độ cong tức thời (rad/m, dương = cua TRÁI) cho FREE_MAP
  if (USE_FREE_MAP && ENABLE_ENCODERS && turnStage == 0 && obsStage == 0 && !obsPaused && !finishBraking && !wasLostLine &&
      fabsf(dsMM) > 0.35f && fabsf(vCenter) > 120.0f) {
    float kInst = (dThetaDeg / RAD_TO_DEG_F) / (dsMM * 0.001f);
    kappaLive = 0.88f * kappaLive + 0.12f * constrain(kInst, -12.5f, 12.5f);
  } else if (USE_FREE_MAP && (turnStage != 0 || obsStage != 0)) {
    kappaLive = 0.0f;
  }

  // 2. Speed Planner & Đọc cảm biến IR
  float vRefMMS = 900.0f;
  float mapKappa = 0.0f;
  ZoneType zType = Z_LINE;
  float ms = MAP_SCALE;
  float rShift = (USE_HONEYCOMB_ROUTE_A ? 0.0f : 231.0f) * ms;

  if (USE_FREE_MAP) {
    // Map bất kỳ: tốc độ theo Mode 1/2/3 + tự giảm tốc theo độ cong thực tế (R80 tự chậm, R500 & thẳng đi nhanh)
    vRefMMS = FREE_BASE_SPEED * speedScale;
    float kAbs = fabsf(kappaLive);
    if (kAbs > 1.2f) {
      float vCurveCap = sqrtf(1.40f / kAbs) * 1000.0f * max(0.75f, speedScale);
      vRefMMS = min(vRefMMS, max(360.0f, vCurveCap));
    }
    if (freePendDir != 0) {
      // Đang xác nhận góc vuông / nhánh T -> giảm nhẹ tốc để không lố góc
      vRefMMS = min(vRefMMS, 520.0f);
    }
  } else {
    if (ENABLE_SPEED_PLANNER) {
      queryPlan(totalDistMM, vRefMMS, mapKappa, zType);
    }
    float sSensPre = totalDistMM + SENSOR_OFFSET_MM;
    uint8_t idxBump1 = USE_HONEYCOMB_ROUTE_A ? 12 : 8;
    uint8_t idxBump2 = USE_HONEYCOMB_ROUTE_A ? 14 : 10;
    if (ENABLE_SPEED_PLANNER &&
        ((jncIdx == idxBump1 && sSensPre >= (11520.0f * ms + rShift)) ||
         (jncIdx == idxBump2 && sSensPre >= (12680.0f * ms + rShift)))) {
      zType = Z_BUMP;
      vRefMMS = min(vRefMMS, 820.0f * speedScale);
      if ((jncIdx == idxBump1 && sSensPre >= (12100.0f * ms + rShift)) ||
          (jncIdx == idxBump2 && sSensPre >= (13100.0f * ms + rShift))) {
        vRefMMS = min(vRefMMS, 760.0f * speedScale);
      }
    }
    if (missedRecovery) vRefMMS = min(vRefMMS, 780.0f);
    // HUST 2026: Trong Lối tắt có thưởng (Z_SHORTCUT), VL53L0X thấy hộp thưởng < 280mm -> tăng tốc đẩy hộp!
    if (ENABLE_VL53L0X && tofOk && OBS_MODE >= 2 && zType == Z_SHORTCUT &&
        forcedDir == 0 && tofValid && tofDistMM < 280) {
      vRefMMS = max(vRefMMS, 1250.0f * speedScale);
    }
  }
  bool inHustShortcut = (!USE_FREE_MAP && zType == Z_SHORTCUT);
  // Giảm tốc sớm ngay khi thấy vật cản ở cự ly OBS_TRIG_MM + 130mm để kịp phanh gọn, không tông qua vật cản!
  if (ENABLE_VL53L0X && tofOk && !inHustShortcut && (OBS_MODE == 1 || OBS_MODE == 2) &&
      turnStage == 0 && obsStage == 0 && !obsPaused && !finishBraking &&
      totalDistMM > 40.0f && millis() >= obsCooldownUntilMs &&
      tofValid && tofDistMM <= (uint16_t)(OBS_TRIG_MM + 130)) {
    vRefMMS = min(vRefMMS, 420.0f);
  }

  float vAccelCap = vCmdPrev + A_ACCEL_MMSS * dt;
  if (vRefMMS > vAccelCap) vRefMMS = vAccelCap;
  vCmdPrev = vRefMMS;

  SensorResult sr = readLineSensors(zType, fabsf(dsMM));

  // 2b. XỬ LÝ VẬT CẢN TRÊN LINE BẰNG VL53L0X (OBS_MODE=1: Dừng chờ | OBS_MODE=2: Né vòng quay lại line)
  if (ENABLE_VL53L0X && tofOk && !inHustShortcut && turnStage == 0 && !finishBraking && obsStage == 0 && !obsPaused) {
    if ((OBS_MODE == 1 || OBS_MODE == 2) && totalDistMM > 40.0f &&
        millis() >= obsCooldownUntilMs && tofNearCnt >= 2) {
      if (OBS_MODE == 1) {
        obsPaused = true;
        obsClearSinceMs = 0;
        setMotorRaw(0, 0);
        resetWheelPI();
        vCmdPrev = 0.0f;
        char l1[32];
        snprintf(l1, sizeof(l1), "Dist: %u mm (<%d)", (unsigned)tofDistMM, OBS_TRIG_MM);
        oledShowBanner("OBSTACLE STOP!", l1, "Waiting to clear...");
        lastOledMs = millis();
        Serial.printf(">>> OBSTACLE STOP! d=%u mm @ s=%.0f mm\n", (unsigned)tofDistMM, totalDistMM);
      } else if (OBS_MODE == 2 && ENABLE_ENCODERS) {
        obsStage      = 1;
        obsStageT     = 0.0f;
        obsBaseHead   = headingDeg;
        obsStartMM    = totalDistMM;
        freePendDir   = 0;
        freeLostCnt   = 0;
        resetWheelPI();
        appendRunTrace("OBS%c@%.0f(d%u) ", (OBS_SIDE > 0 ? 'R' : 'L'), totalDistMM, (unsigned)tofDistMM);
        Serial.printf(">>> OBSTACLE %u mm @ s=%.0f mm -> AVOID %s!\n",
                      (unsigned)tofDistMM, totalDistMM, (OBS_SIDE > 0 ? "RIGHT" : "LEFT"));
      }
    }
  }

  // Chế độ 1: Đang dừng chờ trước vật cản
  if (obsPaused) {
    setMotorRaw(0, 0);
    resetWheelPI();
    vCmdPrev = 0.0f;
    if (oledOk && (millis() - lastOledMs >= 180UL)) {
      lastOledMs = millis();
      char l1[32];
      if (tofValid) snprintf(l1, sizeof(l1), "Dist: %u mm (<%d)", (unsigned)tofDistMM, OBS_TRIG_MM);
      else          snprintf(l1, sizeof(l1), "Dist: CLEAR");
      oledShowBanner("OBSTACLE STOP!", l1, "Waiting to clear...");
    }
    if (!tofValid || tofDistMM > (uint16_t)(OBS_TRIG_MM + 55)) {
      if (obsClearSinceMs == 0) obsClearSinceMs = millis();
      else if (millis() - obsClearSinceMs >= 300UL) {
        obsPaused = false;
        obsClearSinceMs = 0;
        tofNearCnt = 0;
        obsCooldownUntilMs = millis() + 600UL;
        oledShowRunning();
        Serial.println(">>> OBSTACLE CLEARED -> RESUME!");
      }
    } else {
      obsClearSinceMs = 0;
    }
    maybePushLog(millis() - runStartMs, totalDistMM, sr, 0.0f, velL_filt, velR_filt,
                 headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, 9, finishBraking);
    return;
  }

  // Chế độ 2: State Machine né vòng qua vật cản bằng encoder (1:phanh -> 2:xoay 55° -> 3:ra -> 4:song song -> 5:vượt -> 6:xoay 45° vào -> 7:tìm line -> 8:chỉnh thẳng)
  if (obsStage != 0) {
    obsStageT += dt;
    int cmdL = 0, cmdR = 0;
    if (obsStage == 1) {
      // Phanh gấp chủ động trước vật cản (giật lùi nhẹ khi đang chạy nhanh >220mm/s rồi khóa bánh)
      if (vCenter > 220.0f && obsStageT < 0.055f) {
        cmdL = -50; cmdR = -50;
      } else {
        cmdL = 0; cmdR = 0;
      }
      if ((obsStageT >= 0.045f && fabsf(vCenter) < 45.0f) || obsStageT >= 0.14f) {
        char l1[32], l2[32];
        snprintf(l1, sizeof(l1), "Dist: %u mm", (unsigned)tofDistMM);
        snprintf(l2, sizeof(l2), "Bypass -> %s", (OBS_SIDE > 0) ? "RIGHT" : "LEFT");
        oledShowBanner("AVOID OBSTACLE!", l1, l2); // Xe đang đứng yên -> vẽ OLED 1 lần không trễ PID
        obsStage  = 2;
        obsStageT = 0.0f;
      }
    } else if (obsStage == 2) {
      // Xoay 55° tách khỏi line về phía OBS_SIDE
      float tgt = obsBaseHead - (float)OBS_SIDE * 55.0f;
      float rem = (float)OBS_SIDE * (headingDeg - tgt);
      if (rem <= 4.0f || obsStageT > 1.4f) {
        obsStage   = 3;
        obsStageT  = 0.0f;
        obsStartMM = totalDistMM;
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * rem), PWM_PIVOT_MIN, 130);
        cmdL =  OBS_SIDE * pv;
        cmdR = -OBS_SIDE * pv;
      }
    } else if (obsStage == 3) {
      // Chạy chéo ra ngoài OBS_OUT_MM
      float tgt = obsBaseHead - (float)OBS_SIDE * 55.0f;
      if ((totalDistMM - obsStartMM) >= OBS_OUT_MM || obsStageT > 2.2f) {
        obsStage  = 4;
        obsStageT = 0.0f;
      } else {
        int hold = (int)(HEAD_HOLD_KP * (headingDeg - tgt));
        cmdL = constrain(105 + hold, -maxSpeed, maxSpeed);
        cmdR = constrain(105 - hold, -maxSpeed, maxSpeed);
      }
    } else if (obsStage == 4) {
      // Xoay về hướng song song line (obsBaseHead)
      float rem = (float)(-OBS_SIDE) * (headingDeg - obsBaseHead);
      if (rem <= 4.0f || obsStageT > 1.4f) {
        obsStage   = 5;
        obsStageT  = 0.0f;
        obsStartMM = totalDistMM;
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * rem), PWM_PIVOT_MIN, 130);
        cmdL = -OBS_SIDE * pv;
        cmdR =  OBS_SIDE * pv;
      }
    } else if (obsStage == 5) {
      // Chạy song song vượt qua chiều dài vật cản OBS_PASS_MM
      if ((totalDistMM - obsStartMM) >= OBS_PASS_MM || obsStageT > 2.6f) {
        obsStage  = 6;
        obsStageT = 0.0f;
      } else {
        int hold = (int)(HEAD_HOLD_KP * (headingDeg - obsBaseHead));
        cmdL = constrain(110 + hold, -maxSpeed, maxSpeed);
        cmdR = constrain(110 - hold, -maxSpeed, maxSpeed);
      }
    } else if (obsStage == 6) {
      // Xoay 45° hướng mũi xe quay trở lại cắt vào line
      float tgt = obsBaseHead + (float)OBS_SIDE * 45.0f;
      float rem = (float)(-OBS_SIDE) * (headingDeg - tgt);
      if (rem <= 4.0f || obsStageT > 1.4f) {
        obsStage   = 7;
        obsStageT  = 0.0f;
        obsStartMM = totalDistMM;
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * rem), PWM_PIVOT_MIN, 130);
        cmdL = -OBS_SIDE * pv;
        cmdR =  OBS_SIDE * pv;
      }
    } else if (obsStage == 7) {
      // Tiến chậm tìm lại line
      float tgt = obsBaseHead + (float)OBS_SIDE * 45.0f;
      float adv = totalDistMM - obsStartMM;
      if ((adv >= 45.0f && sr.hasLine && sr.activeCount >= 1) ||
          adv >= (OBS_OUT_MM + 240.0f) || obsStageT > 2.6f) {
        obsStage  = 8;
        obsStageT = 0.0f;
      } else {
        int hold = (int)(HEAD_HOLD_KP * (headingDeg - tgt));
        cmdL = constrain(95 + hold, -maxSpeed, maxSpeed);
        cmdR = constrain(95 - hold, -maxSpeed, maxSpeed);
      }
    } else if (obsStage == 8) {
      // Chỉnh thẳng trục xe về obsBaseHead để bám line mượt
      float rem = (float)OBS_SIDE * (headingDeg - obsBaseHead);
      bool aligned = (rem <= 5.0f) || (rem <= 26.0f && sr.hasLine && sr.activeCount <= 3 && fabsf(sr.error) < 1.3f);
      if (aligned || obsStageT > 1.4f) {
        obsStage           = 0;
        obsStageT          = 0.0f;
        turnBrakeT         = 0.045f;
        postTurnT          = 0.0f;
        lastError          = sr.hasLine ? sr.error : 0.0f;
        dFiltered          = 0.0f;
        wasLostLine        = true;
        lostInit           = false;
        lostSearchStartMs  = 0;
        lostStartMM        = totalDistMM;
        lostStartMs        = millis();
        vCmdPrev           = 0.0f;
        tofNearCnt         = 0;
        obsCooldownUntilMs = millis() + 1500UL;
        resetWheelPI();
        setMotorRaw(0, 0);
        appendRunTrace("OBSDONE@%.0f ", totalDistMM);
        Serial.printf(">>> OBSTACLE AVOIDED! Back on line @ %.0f mm\n", totalDistMM);
        maybePushLog(millis() - runStartMs, totalDistMM, sr, 0.0f, velL_filt, velR_filt,
                     headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, 8, finishBraking);
        return;
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.8f * max(0.0f, rem)), PWM_PIVOT_MIN, 120);
        cmdL =  OBS_SIDE * pv;
        cmdR = -OBS_SIDE * pv;
      }
    }
    setMotorRaw(cmdL, cmdR);
    lastPwmL = cmdL; lastPwmR = cmdR;
    maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
                 headingDeg, cmdL, cmdR, (uint8_t)zType, jncIdx, invertedMode, obsStage, finishBraking);
    return;
  }

  // 3. Phục hồi khi bị kẹt tông Vật cản thưởng (chỉ trong sa bàn HUST 2026)
  if (reverseUntilMs > 0) {
    if (millis() < reverseUntilMs) {
      setMotorRaw(-130, -130);
      maybePushLog(millis() - runStartMs, totalDistMM, sr, 0.0f, velL_filt, velR_filt,
                   headingDeg, -130, -130, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
      return;
    } else {
      reverseUntilMs = 0;
      vCmdPrev = 0.0f;
      resetWheelPI();
    }
  }
  if (!USE_FREE_MAP && ENABLE_ENCODERS && ENABLE_STALL_RECOVERY && zType == Z_SHORTCUT && forcedDir == 0) {
    if (vRefMMS > 500.0f && fabsf(vCenter) < 0.20f * vRefMMS) {
      if (stallStartMs == 0) stallStartMs = millis();
      else if (millis() - stallStartMs > 300) {
        stallStartMs = 0;
        if (++stallRetries <= 2) {
          reverseUntilMs = millis() + 240;
          resetWheelPI();
          return;
        } else {
          stopRobot("STALL");
          Serial.println(">>> STALL OBSTACLE! STOPPED SAFELY.");
          return;
        }
      }
    } else {
      stallStartMs = 0;
    }
  } else {
    stallStartMs = 0;
  }

  // 4. Dừng Đích
  if (USE_FREE_MAP && ENABLE_ENCODERS && FREE_FINISH_MODE >= 1 && turnStage == 0) {
    // Nhận diện vạch/ô đen đặc dày >= 65 mm (sau khi đã chạy > 1200 mm)
    if (!finishBraking && totalDistMM > 1200.0f && sr.allDark) {
      freeAllDarkMM += fabsf(dsMM);
      if (freeAllDarkMM >= 65.0f) {
        maybePushLog(millis() - runStartMs, totalDistMM, sr, 0.0f, velL_filt, velR_filt,
                     headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, turnStage, true);
        stopRobot("FINISH!");
        Serial.printf(">>> FREE_MAP FINISH (SOLID BAR)! s=%.1f mm | t=%.2f s\n",
                      totalDistMM, (millis() - runStartMs) * 0.001f);
        return;
      }
    } else {
      freeAllDarkMM = 0.0f;
    }
  }

  if (ENABLE_ENCODERS && ((!USE_FREE_MAP && ENABLE_FINISH_STOP && zType == Z_FINISH) ||
                          (USE_FREE_MAP && finishBraking))) {
    if (!USE_FREE_MAP) {
      float sFinSens = totalDistMM + SENSOR_OFFSET_MM;
      if (!finishBraking && !invertedMode &&
          (sr.tJunction || sr.activeCount >= 5 || (sFinSens >= (15380.0f * ms + rShift)))) {
        finishBraking = true;
        finishEntryMM = totalDistMM;
      }
    }
    if (finishBraking) {
      // HUST: ô đích 300mm * MAP_SCALE | FREE_MAP: dùng trực tiếp S_STOP_FINISH_MM (lệnh sstop=)
      float effStopMM = USE_FREE_MAP
                        ? S_STOP_FINISH_MM
                        : min(S_STOP_FINISH_MM, max(185.0f, 300.0f * ms - 35.0f));
      float sInBox = totalDistMM - finishEntryMM;
      float sRem   = effStopMM - sInBox;
      if (sRem <= 8.0f) {
        maybePushLog(millis() - runStartMs, totalDistMM, sr, 0.0f, velL_filt, velR_filt,
                     headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
        stopRobot("FINISH!");
        Serial.printf(">>> FINISH STOP! s=%.1f mm | t=%.2f s\n",
                      totalDistMM, (millis() - runStartMs) * 0.001f);
        return;
      }
      vRefMMS  = min(vRefMMS, sqrtf(2.0f * A_BRAKE_MMSS * sRem));
      vCmdPrev = vRefMMS;
    }
  }

  // 4b. Khóa đi thẳng qua ngã tư p_split (giữ hướng bằng encoder để không bị kéo sang nhánh chéo)
  if (ENABLE_ENCODERS && totalDistMM < straightLockUntilMM) {
    int baseSt = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), PWM_PIVOT_MIN, 185);
    int holdSt = (int)(HEAD_HOLD_KP * (headingDeg - straightLockHead));
    int stL = constrain(baseSt + holdSt, -maxSpeed, maxSpeed);
    int stR = constrain(baseSt - holdSt, -maxSpeed, maxSpeed);
    setMotorRaw(stL, stR);
    maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
                 headingDeg, stL, stR, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
    return;
  }

  // 4c. Phanh chủ động tắt đà sau mỗi lượt xoay (45ms) trước khi sang bước nối chuỗi / bám line
  if (turnBrakeT > 0.0f) {
    turnBrakeT -= dt;
    setMotorRaw(0, 0);
    lastPwmL = 0; lastPwmR = 0;
    maybePushLog(millis() - runStartMs, totalDistMM, sr, 0.0f, velL_filt, velR_filt,
                 headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
    return;
  }

  // 5. Nút giao: HUST 2026 (theo bản đồ) HOẶC FREE_MAP (phản xạ góc 90° / nhánh T / ngã tư X / ô đích)
  float sSensor = totalDistMM + SENSOR_OFFSET_MM;
  if (USE_FREE_MAP && ENABLE_ENCODERS && turnStage == 0 && !finishBraking) {
    if (!sr.hasLine) {
      if (freePendDir == 1 || freePendDir == -1) {
        freeLostCnt++;
        if (freeLostCnt >= 2) {
          // XÁC NHẬN GÓC VUÔNG 90° (chữ L): thấy nhánh 4+ mắt rồi lập tức hết line!
          float alreadyAdv = max(0.0f, totalDistMM - freePendMM);
          float remAdv     = max(20.0f, SENSOR_OFFSET_MM - 20.0f - alreadyAdv - CHAIN_COAST_MM);
          forcedDir        = freePendDir;
          forcedDeg        = 88.0f;
          forcedAdvMM      = remAdv;
          forcedPureEnc    = false;
          forcedUseAbs     = false;
          advHoldHead      = freePendHead;
          forcedChainExitS = -1.0f;
          turnStage        = 1;
          turnStageT       = 0.0f;
          turnStartMM      = totalDistMM;
          turnStartHead    = headingDeg;
          appendRunTrace("FC%c@%.0f ", (forcedDir > 0 ? 'R' : 'L'), totalDistMM);
          freePendDir      = 0;
          freeLostCnt      = 0;
        } else {
          // Chờ 1 nhịp xác nhận (5ms): giữ thẳng hướng, không để bộ mất line xoay sớm
          int baseH = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), PWM_PIVOT_MIN, 130);
          int hold  = (int)(HEAD_HOLD_KP * (headingDeg - freePendHead));
          int hL = constrain(baseH + hold, -maxSpeed, maxSpeed);
          int hR = constrain(baseH - hold, -maxSpeed, maxSpeed);
          setMotorRaw(hL, hR);
          maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
                       headingDeg, hL, hR, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
          return;
        }
      } else if (freePendDir == 2) {
        freeLostCnt++;
        if (freeLostCnt >= 3) {
          if (FREE_FINISH_MODE == 1 && totalDistMM > 1200.0f) {
            // XÁC NHẬN Ô ĐÍCH TRẮNG VIỀN ĐEN (qua cạnh ngang tJunction rồi vào lòng trắng)
            finishBraking = true;
            finishEntryMM = freePendMM;
            appendRunTrace("FFIN@%.0f ", totalDistMM);
          }
          freePendDir = 0;
          freeLostCnt = 0;
        } else {
          int baseH = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), PWM_PIVOT_MIN, 130);
          int hold  = (int)(HEAD_HOLD_KP * (headingDeg - freePendHead));
          int hL = constrain(baseH + hold, -maxSpeed, maxSpeed);
          int hR = constrain(baseH - hold, -maxSpeed, maxSpeed);
          setMotorRaw(hL, hR);
          maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
                       headingDeg, hL, hR, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
          return;
        }
      }
    } else {
      freeLostCnt = 0;
      if (freePendDir != 0 && (totalDistMM - freePendMM) >= 70.0f) {
        // Line vẫn tiếp tục đi thẳng sau nhánh T / ngã tư X -> hủy chờ rẽ!
        freePendDir = 0;
      }
      if ((freePendDir == 1 || freePendDir == -1) && sr.tJunction && (totalDistMM - freePendMM) < 25.0f) {
        // Chạm cạnh ngang tJunction hơi nghiêng (mép chạm trước rồi mới ăn đủ 2 đầu) -> nâng cấp lên tJunction
        freePendDir = 2;
      }
      if (freePendDir == 0 && !invertedMode && postTurnT >= 0.25f) {
        if (sr.tJunction) {
          freePendDir  = 2;
          freePendMM   = totalDistMM;
          freePendHead = freePreHead;
        } else if (sr.leftL) {
          freePendDir  = -1;
          freePendMM   = totalDistMM;
          freePendHead = freePreHead;
        } else if (sr.rightL) {
          freePendDir  = +1;
          freePendMM   = totalDistMM;
          freePendHead = freePreHead;
        }
      }
      if (freePendDir == 0 && sr.activeCount <= 3 && fabsf(sr.error) < 1.5f) {
        freePreHead = headingDeg;
      }
      // Khi đang đi ngang qua vạch nhánh T / ngã tư X (4+ mắt đen): khóa hướng thẳng để nhánh nhiễu không kéo lệch xe!
      if (freePendDir != 0 && (sr.leftL || sr.rightL || sr.tJunction || sr.activeCount >= 4)) {
        lostStartMM = totalDistMM;
        lostStartMs = millis();
        int baseH = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), PWM_PIVOT_MIN, 145);
        int hold  = (int)(HEAD_HOLD_KP * (headingDeg - freePendHead));
        int hL = constrain(baseH + hold, -maxSpeed, maxSpeed);
        int hR = constrain(baseH - hold, -maxSpeed, maxSpeed);
        setMotorRaw(hL, hR);
        lastPwmL = hL; lastPwmR = hR;
        maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
                     headingDeg, hL, hR, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
        return;
      }
    }
  } else if (!USE_FREE_MAP && ENABLE_ENCODERS && ENABLE_SPEED_PLANNER) {
    const TurnEvent* activePlan = USE_HONEYCOMB_ROUTE_A ? PLAN_A : PLAN_B;
    uint8_t activePlanLen       = USE_HONEYCOMB_ROUTE_A ? LEN_PLAN_A : LEN_PLAN_B;

    if (forcedDir == 0 && jncIdx < activePlanLen) {
      const TurnEvent &ev = activePlan[jncIdx];
      float sExp = ev.sExpect * ms;
      float sTol = max(55.0f, ev.tol * ms);

      if (ev.chainAdvMM > 0.0f) {
        // Không kích chuỗi rẽ mù nếu nút cha trước đó đã bị lỡ hoặc xe đã vượt xa vị trí dự kiến
        if (missedRecovery || sSensor > sExp + sTol + 250.0f) {
          jncIdx++;
          jncConfirmCnt = 0;
        } else {
          bool isLastInChain = (jncIdx + 1 >= activePlanLen) || (activePlan[jncIdx + 1].chainAdvMM <= 0.0f);
          forcedDir        = ev.dir;
          forcedDeg        = ev.deg;
          forcedAdvMM      = max(20.0f, ev.chainAdvMM * ms - CHAIN_COAST_MM);
          forcedPureEnc    = ((ev.flags & TF_PURE_ENC) != 0);
          forcedUseAbs     = ((ev.flags & TF_ABS_HEAD) != 0);
          advHoldHead      = forcedUseAbs ? forcedTargetHead : headingDeg;
          forcedTargetHead = absRefHead + ev.absDeg;
          forcedChainExitS = isLastInChain ? sExp : -1.0f;
          turnStage        = 1;
          turnStageT       = 0.0f;
          turnStartMM      = totalDistMM;
          turnStartHead    = headingDeg;
          jncIdx++;
        }
      } else if (sSensor > sExp + sTol) {
        appendRunTrace("M%u@%.0f ", jncIdx, totalDistMM);
        jncIdx++;
        missedRecovery = true;
        jncConfirmCnt = 0;
      } else {
        bool zoneOk = (zType == ev.zone)
                   || (jncIdx == 0 && zType == Z_LINE)
                   || (USE_HONEYCOMB_ROUTE_A && (
                         (jncIdx == 10 && zType == Z_CURVED_GAP) ||
                         (jncIdx == 12 && zType == Z_HUST) ||
                         (jncIdx == 13 && zType == Z_BUMP) ||
                         (jncIdx == 14 && zType == Z_HUST)))
                   || (!USE_HONEYCOMB_ROUTE_A && (
                         (jncIdx == 6 && zType == Z_CURVED_GAP) ||
                         (jncIdx == 8 && zType == Z_HUST) ||
                         (jncIdx == 9 && zType == Z_BUMP) ||
                         (jncIdx == 10 && zType == Z_HUST)));

        if (fabsf(sSensor - sExp) <= sTol && !invertedMode && zoneOk) {
          bool trig = false;
          uint8_t idxPsplitRet = USE_HONEYCOMB_ROUTE_A ? 10 : 6;
          uint8_t idxCorner100 = USE_HONEYCOMB_ROUTE_A ? 11 : 7;
          uint8_t idxEndS      = USE_HONEYCOMB_ROUTE_A ? 12 : 8;
          uint8_t idxSU        = USE_HONEYCOMB_ROUTE_A ? 13 : 9;
          uint8_t idxHIn       = USE_HONEYCOMB_ROUTE_A ? 14 : 10;

          if (ev.zone == Z_HONEYCOMB) trig = sr.tJunction || sr.leftBranch || sr.rightBranch;
          else if (jncIdx == idxPsplitRet) trig = sr.leftEdge && (sr.tJunction || sr.leftBranch || sr.ySplit || sr.activeCount >= 3);
          else if (ev.dir == 0) trig = sr.leftBranch || sr.rightBranch || sr.tJunction || sr.ySplit || (sr.activeCount >= 3);
          else if (jncIdx == idxCorner100) trig = sr.leftBranch || sr.tJunction || (sr.leftEdge && sr.activeCount >= 2) || (!sr.hasLine && sSensor >= (10080.0f * ms + rShift));
          else if (jncIdx == idxEndS) trig = (sSensor >= (12000.0f * ms + rShift)) && (sr.leftBranch || sr.tJunction);
          else if (jncIdx == idxSU) trig = (sSensor >= (12580.0f * ms + rShift)) && (sr.rightBranch || sr.tJunction || !sr.hasLine || (sr.rightEdge && sr.activeCount >= 3));
          else if (jncIdx == idxHIn) trig = (!sr.hasLine) && (sSensor >= (13080.0f * ms + rShift));
          else {
            bool dirBr = (ev.dir < 0) ? sr.leftBranch : sr.rightBranch;
            trig = dirBr || sr.tJunction || (!sr.hasLine && sSensor >= sExp - 45.0f * ms);
          }

          if (trig) {
            jncConfirmCnt++;
            uint8_t idxHBridgeEnd = USE_HONEYCOMB_ROUTE_A ? 17 : 13;
            bool oneSampleOk = sr.tJunction || jncIdx == 0 || ev.dir == 0 ||
                               (jncIdx >= idxPsplitRet && jncIdx <= idxHBridgeEnd && jncIdx != idxHIn);
            if (jncConfirmCnt >= (oneSampleOk ? 1 : 2)) {
              jncConfirmCnt = 0;
              uint8_t curIdx = jncIdx;
              float anchorS = sExp;
              // idxPsplitRet neo về 9250*ms để 803mm (ở 85%) tới đúng góc nhọn 100° idxCorner100 (10194*ms)
              if (curIdx == idxPsplitRet) anchorS = 9250.0f * ms + rShift;
              else if (curIdx == idxEndS) anchorS = 12120.0f * ms + rShift;
              else if (curIdx == idxHIn)  anchorS = 13120.0f * ms + rShift;
              appendRunTrace("J%u@%.0f(h%.0f) ", curIdx, totalDistMM, headingDeg);
              totalDistMM = max(0.0f, anchorS - SENSOR_OFFSET_MM);
              missedRecovery = false;
              jncIdx++;
              if (ev.dir == 0) {
                if (curIdx != idxPsplitRet) {
                  // Cụm giao kép 2 đường chéo sau Tổ ong (p_split): khóa thẳng 155*ms theo hướng thẳng hiện tại
                  straightLockUntilMM = totalDistMM + 155.0f * ms;
                  straightLockHead    = headingDeg;
                }
                // Với idxPsplitRet: không khóa thẳng và không xoay dừng -> để tracking gate bestCl=0 tự rẽ trái êm vào lối tắt
              } else {
                if ((ev.flags & TF_ABS_START) != 0) {
                  absRefHead = headingDeg;
                  hasAbsRef  = true;
                }
                forcedDir        = ev.dir;
                forcedDeg        = ev.deg;
                forcedPureEnc    = ((ev.flags & TF_PURE_ENC) != 0);
                forcedUseAbs     = ((ev.flags & TF_ABS_HEAD) != 0);
                forcedTargetHead = absRefHead + ev.absDeg;
                advHoldHead      = headingDeg;
                forcedChainExitS = -1.0f;
                // Quy đổi quãng tiến trục bánh tới tâm nút giao theo SENSOR_OFFSET_MM (hỗ trợ cả xe đã rút ngắn cảm biến)
                // Riêng idxHIn kích bằng !hasLine (2 mẫu) đã vượt tâm góc ~35mm nên tiến ngắn hơn 35mm -> thoát H thẳng tắp về đích!
                if (curIdx == idxHIn) forcedAdvMM = max(25.0f, SENSOR_OFFSET_MM - 55.0f);
                else                  forcedAdvMM = max(35.0f, SENSOR_OFFSET_MM - 20.0f);
                turnStage     = 1;
                turnStageT    = 0.0f;
                turnStartMM   = totalDistMM;
                turnStartHead = headingDeg;
              }
            }
          } else {
            jncConfirmCnt = 0;
          }
        }
      }
    }
  }

  // 5b. THỰC THI RẼ (1 tiến tới tâm nút -> 15 phanh tắt đà tiến -> 2 xoay tại chỗ -> 25 xoay chậm tìm line)
  if (turnStage != 0) {
    turnStageT += dt;
    int cmdL = 0, cmdR = 0;
    bool done = false;

    if (turnStage == 1) {
      float adv = totalDistMM - turnStartMM;
      if (adv >= forcedAdvMM || turnStageT > 1.2f) {
        turnStage  = 15;
        turnStageT = 0.0f;
      } else {
        int maxAdvPWM = forcedUseAbs ? 100 : 120;
        int baseAdv = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), max(PWM_PIVOT_MIN, 55), maxAdvPWM);
        int hold = (int)(HEAD_HOLD_KP * (headingDeg - advHoldHead));  // trôi trái -> bù sang phải
        cmdL = baseAdv + hold;
        cmdR = baseAdv - hold;
      }
    }
    if (turnStage == 15) {
      // Phanh chủ động tắt đà tiến trước khi xoay tại chỗ (chống văng trục bánh tiến thêm ~60mm lọt vào lòng chữ U!)
      if ((turnStageT >= 0.030f && fabsf(vCenter) < 45.0f) || turnStageT >= 0.085f) {
        turnStage     = 2;
        turnStageT    = 0.0f;
        turnStartHead = headingDeg;
      } else {
        cmdL = 0;
        cmdR = 0;
      }
    }
    if (turnStage == 2) {
      // rotated > 0 khi xe đã quay đúng chiều rẽ (rẽ phải: heading giảm; rẽ trái: heading tăng)
      float rotated = (float)forcedDir * (turnStartHead - headingDeg);
      float remaining = forcedUseAbs
                        ? ((float)forcedDir * (headingDeg - forcedTargetHead))
                        : (forcedDeg - rotated);
      // HUST: yêu cầu quay >=82% góc đặt (chống tường trong chữ U); FREE_MAP: cho phép bắt sớm từ 48% (~42°) để bắt cả góc 45°..90°
      float minCatchRatio = USE_FREE_MAP ? 0.48f : 0.82f;
      float catchErrLim   = USE_FREE_MAP ? 1.1f  : 1.0f;
      bool lineCaught = (!forcedPureEnc) && (rotated >= minCatchRatio * forcedDeg) && sr.hasLine &&
                        sr.activeCount >= 1 && sr.activeCount <= 3 && fabsf(sr.error) < catchErrLim;
      if (lineCaught) {
        done = true;
      } else if (forcedPureEnc && (remaining <= 4.0f || turnStageT > 1.6f)) {
        done = true;
      } else if (!forcedPureEnc && (remaining <= 0.0f || turnStageT > 1.6f)) {
        turnStage  = 25;
        turnStageT = 0.0f;
      } else {
        int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * max(0.0f, remaining)), PWM_PIVOT_MIN, 150);
        cmdL =  forcedDir * pv;   // dir=+1 (phải): bánh trái tiến, bánh phải lùi
        cmdR = -forcedDir * pv;
      }
    }
    if (turnStage == 25 && !done) {
      bool caught = sr.hasLine && sr.activeCount >= 1 && sr.activeCount <= 3 && fabsf(sr.error) < 2.2f;
      float maxSweepT = USE_FREE_MAP ? 1.35f : 1.05f;
      if (caught || turnStageT > maxSweepT) {
        done = true;
      } else {
        // HUST: 0.35s đầu xoay tiếp cùng chiều; FREE_MAP: 0.62s phủ tới góc nhọn ~145° rồi mới quét ngược
        float fwdSweepT = USE_FREE_MAP ? 0.62f : 0.35f;
        int8_t sweepDir = (turnStageT < fwdSweepT) ? forcedDir : (int8_t)(-forcedDir);
        cmdL =  sweepDir * PWM_PIVOT_MIN;
        cmdR = -sweepDir * PWM_PIVOT_MIN;
      }
    }

    if (done) {
      int8_t prevDir = forcedDir;
      if (forcedChainExitS >= 0.0f) {
        totalDistMM = forcedChainExitS;
        forcedChainExitS = -1.0f;
        appendRunTrace("X%u@%.0f(h%.0f) ", jncIdx, totalDistMM, headingDeg);
      }
      forcedDir     = 0;
      forcedPureEnc = false;
      forcedUseAbs  = false;
      turnStage     = 0;
      turnStageT    = 0.0f;
      turnBrakeT    = 0.045f;       // phanh chủ động 45ms để tắt hẳn đà xoay
      postTurnT     = 0.0f;
      // Nếu thoát rẽ mà chưa thấy line, giữ dấu lệch mạnh để bộ mất line KHÔNG hiểu nhầm là đoạn đứt thẳng
      lastError    = sr.hasLine ? sr.error : ((float)prevDir * 3.5f);
      dFiltered    = 0.0f;
      wasLostLine  = true;          // để nhánh bám line reset thành phần D
      lostInit     = false;
      lostSearchStartMs = 0;
      lostStartMs  = millis();
      lostStartMM  = totalDistMM;
      lastSharpDir = sr.hasLine ? 0 : prevDir;
      straightMM   = 0.0f;
      vCmdPrev     = 0.0f;
      resetWheelPI();
      setMotorRaw(0, 0);
      lastPwmL = 0; lastPwmR = 0;
      maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
                   headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
      return;
    } else {
      setMotorRaw(cmdL, cmdR);
      lastPwmL = cmdL; lastPwmR = cmdR;
      maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
                   headingDeg, cmdL, cmdR, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
      return;
    }
  }

  // 6. BÁM LINE
  int pwmL = 0, pwmR = 0;
  if (sr.hasLine) {
    lostStartMM = totalDistMM;
    lostStartMs = millis();
    lostInit = false;
    lostSearchStartMs = 0;

    if (fabsf(sr.error) >= 0.85f) lastSharpDir = (sr.error > 0.0f) ? 1 : -1;
    else if (fabsf(sr.error) < 0.30f) lastSharpDir = 0;

    if (fabsf(sr.error) < 0.60f && !invertedMode) straightMM += fabsf(dsMM);
    else straightMM = 0.0f;

    float rawD = 0.0f;
    if (wasLostLine) {
      lastError = sr.error;
      dFiltered = 0.0f;
      wasLostLine = false;
    } else {
      rawD = constrain((sr.error - lastError) * (0.005f / dt), -4.0f, 4.0f);
      lastError = sr.error;
    }
    dFiltered = ENABLE_CURVE_OPT ? (D_FILTER_ALPHA * rawD + (1.0f - D_FILTER_ALPHA) * dFiltered) : rawD;

    // Không kẹp sàn effBase bằng minDynBase để Speed Planner, FREE_MAP và finishBraking giảm tốc chính xác
    int floorPWM = finishBraking ? 0 : PWM_PIVOT_MIN;
    int effBase = (ENABLE_SPEED_PLANNER || USE_FREE_MAP)
                  ? constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), floorPWM, maxSpeed)
                  : constrain((int)(180 * speedScale), floorPWM, maxSpeed);
    // Ngay sau khi rẽ: đi chậm 0.3s cho xe dài ổn định lại
    if (postTurnT < 0.30f) effBase = min(effBase, 130);

    float activeKp = (straightMM > 150.0f && fabsf(mapKappa) < 0.1f && fabsf(kappaLive) < 0.4f) ? (kp * STRAIGHT_KP_SC) : kp;
    float activeKd = kd;

    float uFF = 0.0f;
    if (!USE_FREE_MAP && ENABLE_SPEED_PLANNER && ENABLE_FEEDFORWARD && fabsf(mapKappa) > 0.05f) {
      uFF = FF_SIGN * kff * (mapKappa * (WHEEL_TRACK_MM * 0.0005f)) * ((float)effBase / 180.0f);
    }

    float corr = 0.0f;
    if (sr.invTransition) {
      dFiltered = 0.0f;
      corr = 0.0f;
    } else {
      corr = activeKp * sr.error + activeKd * dFiltered + uFF;
      // EDGE BOOST: line sắp ra khỏi dải cảm biến -> lái mạnh hơn (bánh trong có thể quay ngược)
      float eAbs = fabsf(sr.error);
      if (eAbs > 2.0f) {
        corr *= 1.0f + EDGE_BOOST_MAX * min(1.0f, (eAbs - 2.0f) / 1.5f);
      }
    }

    float ratio = sr.invTransition ? 0.0f : min(1.0f, fabsf(sr.error) / 3.5f);
    int dynBase = effBase;
    if (!finishBraking) {
      // FREE_MAP: cho phép hạ dynBase sâu xuống 40 ở cua gắt R80 để bánh trong đảo chiều mượt, không bị văng
      int localMin = (zType == Z_GEAR) ? min(52, effBase)
                   : (USE_FREE_MAP ? min(40, effBase) : min(minDynBase, effBase));
      if (localMin == effBase) localMin = min(effBase, max(floorPWM, 40));
      dynBase = effBase - (int)(powf(ratio, CURVE_EXP) * max(0, effBase - localMin));
      dynBase = max(dynBase, localMin);
    }

    int rawL = dynBase + (int)corr;
    int rawR = dynBase - (int)corr;
    if (ENABLE_CURVE_OPT) {
      if (rawL > maxSpeed) { rawR -= (rawL - maxSpeed); rawL = maxSpeed; }
      else if (rawR > maxSpeed) { rawL -= (rawR - maxSpeed); rawR = maxSpeed; }
    }
    pwmL = constrain(rawL, -maxSpeed, maxSpeed);
    pwmR = constrain(rawR, -maxSpeed, maxSpeed);

    if (ENABLE_ENCODERS && USE_ENCODER_PI) {
      float tgtVL = (pwmL / 255.0f) * MAX_SPEED_MMS;
      float tgtVR = (pwmR / 255.0f) * MAX_SPEED_MMS;
      float errVL = tgtVL - velL_filt;
      float errVR = tgtVR - velR_filt;

      float outL_pre = pwmL + velKp * errVL + velKi * velIntegralL;
      if (!((outL_pre >= maxSpeed && errVL > 0.0f) || (outL_pre <= -maxSpeed && errVL < 0.0f))) {
        velIntegralL = constrain(velIntegralL + errVL * dt, -velIntClamp, velIntClamp);
      }
      float outR_pre = pwmR + velKp * errVR + velKi * velIntegralR;
      if (!((outR_pre >= maxSpeed && errVR > 0.0f) || (outR_pre <= -maxSpeed && errVR < 0.0f))) {
        velIntegralR = constrain(velIntegralR + errVR * dt, -velIntClamp, velIntClamp);
      }

      pwmL = constrain(pwmL + (int)(velKp * errVL + velKi * velIntegralL), -maxSpeed, maxSpeed);
      pwmR = constrain(pwmR + (int)(velKp * errVR + velKi * velIntegralR), -maxSpeed, maxSpeed);
    }
    lastPwmL = pwmL; lastPwmR = pwmR;
    setMotorRaw(pwmL, pwmR);
  } else {
    // ===== MẤT LINE (tối ưu cho xe dài, cảm biến xa trục bánh) =====
    wasLostLine = true;
    straightMM = 0.0f;
    resetWheelPI();

    if (!lostInit) {
      lostInit    = true;
      lostHeadDeg = headingDeg;
      lostErrSnap = lastError;
      // Chiều tìm line = phía line cuối cùng nhìn thấy (error > 0: line bên phải -> xoay phải)
      lostDir = (lastSharpDir != 0) ? lastSharpDir : ((lastError >= 0.0f) ? 1 : -1);
    }

    unsigned long lostMs = millis() - lostStartMs;
    float lostDist = fabsf(totalDistMM - lostStartMM);
    bool gapZone = (!USE_FREE_MAP) && (zType == Z_CURVED_GAP || zType == Z_SHORTCUT || zType == Z_BUMP || zType == Z_FINISH);
    // HUST Z_CURVED_GAP: 2.6 | FREE_MAP: 1.6 (bắc cầu đoạn đứt thẳng/cong hoặc thoát ô Start)
    float centerLim = USE_FREE_MAP ? 1.6f : ((zType == Z_CURVED_GAP) ? 2.6f : 1.2f);
    bool wasCentered = finishBraking || (fabsf(lostErrSnap) < centerLim);

    unsigned long gapMs = 0;
    float gapMM = 0.0f;
    if (wasCentered) {
      if (finishBraking) {
        gapMs = 1500UL;
        gapMM = 450.0f;
      } else if (USE_FREE_MAP) {
        gapMs = 550UL;
        gapMM = 260.0f;
      } else {
        gapMs = gapZone ? 700UL : 180UL;
        gapMM = gapZone ? (450.0f * ms) : 70.0f;
      }
    }
    bool inGap = wasCentered && (lostMs < gapMs) && (lostDist < gapMM);

    if (!wasCentered && lostMs < LOST_HOLD_MS) {
      // Mất thoáng qua ở mép: giữ nguyên lệnh lái cũ
      pwmL = lastPwmL; pwmR = lastPwmR;
      setMotorRaw(pwmL, pwmR);
    } else if (inGap) {
      // Đoạn đứt cong -> feedforward động học đầy đủ + giữ góc cung tròn; phanh đích -> hãm chủ động theo vận tốc thực
      if (finishBraking && vCenter > vRefMMS + 180.0f) {
        pwmL = -25; pwmR = -25;
        setMotorRaw(pwmL, pwmR);
      } else if (finishBraking && vCenter > vRefMMS + 50.0f) {
        pwmL = 0; pwmR = 0;
        setMotorRaw(0, 0);
      } else {
        int baseGMin = finishBraking ? 0 : PWM_PIVOT_MIN;
        int baseG = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), baseGMin, 150);
        float c = 0.0f;
        if (USE_FREE_MAP && !finishBraking && fabsf(kappaLive) > 0.45f) {
          // FREE_MAP: bắc cầu đoạn đứt cong dựa trên độ cong thực tế đo từ encoder (kappaLive > 0 là cua TRÁI)
          float kGap = constrain(kappaLive, -5.0f, 5.0f);
          float cFF  = -(float)baseG * (kGap * (WHEEL_TRACK_MM * 0.0005f));
          float expHeadDeg = lostHeadDeg + (kGap * 0.001f * lostDist) * RAD_TO_DEG_F;
          c = cFF + HEAD_HOLD_KP * (headingDeg - expHeadDeg);
        } else if (!USE_FREE_MAP && gapZone && fabsf(mapKappa) > 0.05f) {
          float cFF = FF_SIGN * (float)baseG * (mapKappa * (WHEEL_TRACK_MM * 0.0005f));
          float expHeadDeg = lostHeadDeg + (-FF_SIGN) * (mapKappa * 0.001f * lostDist) * RAD_TO_DEG_F;
          c = cFF + HEAD_HOLD_KP * (headingDeg - expHeadDeg);
        } else {
          c = HEAD_HOLD_KP * (headingDeg - lostHeadDeg);
        }
        pwmL = constrain(baseG + (int)c, -maxSpeed, maxSpeed);
        pwmR = constrain(baseG - (int)c, -maxSpeed, maxSpeed);
        setMotorRaw(pwmL, pwmR);
      }
    } else {
      // Tìm line: xoay tại chỗ về phía cuối cùng thấy line, không thấy thì quét ngược lại, rồi dừng
      if (lostSearchStartMs == 0) lostSearchStartMs = millis();
      unsigned long tS = millis() - lostSearchStartMs;
      int8_t d = lostDir;
      if (tS >= 450UL && tS < 1300UL) d = -lostDir;
      if (tS >= 1300UL) {
        pwmL = 0; pwmR = 0;
        maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
                     headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
        stopRobot("LOST!");
        Serial.println(">>> LOST LINE! STOPPED.");
        return;
      }
      int sp = constrain(PWM_PIVOT_MIN + 35, PWM_PIVOT_MIN, 110);
      pwmL =  d * sp;     // d=+1 (phải): bánh trái tiến, bánh phải lùi
      pwmR = -d * sp;
      setMotorRaw(pwmL, pwmR);
    }
  }
  maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt,
               headingDeg, pwmL, pwmR, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
}