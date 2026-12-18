/*
 * ============================================================================
 *  CODE 1: ROBOT DÒ LINE CHUNG KẾT HUST ROBOTICS COMPETITION 2026 (V2.0)
 *  Tối ưu riêng cho bản đồ chung kết — ĐÃ VÁ TOÀN BỘ 5 RỦI RO THỰC CHIẾN:
 *   1. Khóa an toàn VL53L0X theo vùng:
 *      - Tuyến Lối tắt (CP0): CHỈ kích hoạt tăng tốc tông hộp trong vùng Shortcut,
 *        tắt hoàn toàn né vật cản ngoài vùng (không bị gờ giảm tốc/mép bàn bẫy).
 *      - Tuyến Compa (CP1): Tự động né khối lập phương + chiếu hình chiếu cos(dHead)
 *        vào totalDistMM để KHÔNG lệch tọa độ odometry sau khi né.
 *   2. Bổ sung 3 điểm xuất phát Checkpoint chọn trực tiếp trên OLED / nút BTN_MODE:
 *      - CP0: START (Xuất phát -> Tổ ong -> Bánh răng -> R574 -> Lối tắt -> HUST -> Đích)
 *      - CP1: COMPA (Đặt lại Checkpoint -> Vòng R184 -> Né khối lập phương -> HUST -> Đích)
 *      - CP2: HUST  (Test nhanh trực tiếp chặng HUST + Gờ giảm tốc -> Về đích)
 *   3. Chống nghiêng chuỗi Tổ ong / chữ H: dùng cleanHeadDeg (góc lọc khi bám thẳng)
 *      làm mốc absRefHead thay vì góc tức thời lúc rung lắc.
 *   4. Chống kích nhầm rẽ vào chữ H (idxHIn) khi nảy qua gờ giảm tốc đáy chữ U
 *      (yêu cầu mất line liên tục 25ms hoặc bắt cạnh phải vòm chữ H sau mốc an toàn).
 *   5. Tách hoàn toàn khỏi Free Map -> code gọn, rõ ràng, dễ tune cho sân 100% / 85%.
 *
 *  PHẦN CỨNG: ESP32 (Arduino Core 3.x), 8 IR analog, 2 Encoder 4x, TB6612FNG
 *             (STBY nối cứng 3.3V), OLED SSD1306 (0x3C) + VL53L0X (0x29) trên
 *             I2C (SDA=GPIO23, SCL=GPIO15).
 *  NÚT BẤM:
 *   - BTN_START_CALIB (GPIO13): Nhấn ngắn = Chạy / Dừng khẩn cấp | Giữ 1s = Calib 8 mắt IR
 *   - BTN_MODE        (GPIO12): Nhấn ngắn = Đổi tốc độ (CHAM/VUA/NHANH)
 *                               Giữ 1s    = Đổi Checkpoint (START -> COMPA -> HUST)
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

// ================= 1. KIỂU DỮ LIỆU =================
enum CheckpointMode : uint8_t {
  CP_START = 0, // Chạy toàn bộ từ Xuất phát -> Lối tắt tông hộp thưởng
  CP_COMPA = 1, // Đặt lại Checkpoint -> Vòng Compa R184 + Né khối lập phương -> HUST
  CP_HUST  = 2  // Xuất phát trực tiếp đầu chữ HUST (tiện tập luyện)
};

enum ZoneType : uint8_t {
  Z_LINE = 0,
  Z_CURVE,
  Z_INVERSION,
  Z_HONEYCOMB,
  Z_GEAR,
  Z_CURVED_GAP,
  Z_SHORTCUT,
  Z_COMPA_IN,
  Z_COMPA_ARC,
  Z_COMPA_OBS,
  Z_HUST,
  Z_BUMP,
  Z_FINISH
};

struct SensorResult {
  bool     hasLine;
  bool     leftBranch;
  bool     rightBranch;
  bool     tJunction;
  bool     ySplit;
  bool     leftEdge;
  bool     rightEdge;
  bool     invTransition;
  uint8_t  activeCount;
  float    error;
  uint32_t readUs;
};

struct SpeedProfile {
  const char* name;
  float speedScale;
  int   maxPWM;
  int   minDynPWM;
  float kp;
  float kd;
  float kff;
};

struct SpeedZone {
  float    sStartMM;
  float    sEndMM;
  float    vMaxMMS;
  float    curvatureInvM; // dương = cua TRÁI, âm = cua PHẢI
  ZoneType type;
};

const uint8_t TF_NONE      = 0x00;
const uint8_t TF_PURE_ENC  = 0x01; // Xoay thuần encoder (cạnh sau < SENSOR_OFFSET_MM)
const uint8_t TF_ABS_START = 0x02; // Lưu mốc góc tuyệt đối absRefHead từ cleanHeadDeg
const uint8_t TF_ABS_HEAD  = 0x04; // Xoay tới góc tuyệt đối (absRefHead + absDeg)

struct TurnEvent {
  int8_t   dir;        // +1: PHẢI, -1: TRÁI, 0: khóa thẳng / neo tọa độ
  float    deg;
  float    sExpect;
  float    tol;
  ZoneType zone;
  float    chainAdvMM; // >0: tự nối chuỗi sau lượt rẽ trước
  float    absDeg;     // góc mục tiêu so với absRefHead khi bật TF_ABS_HEAD
  uint8_t  flags;
};

// ================= 2. CẤU HÌNH CHIẾN THUẬT & PHẦN CỨNG =================
const bool ENABLE_ENCODERS        = true;
const bool ACTIVE_ON_BLACK        = false; // false: line đen ADC THẤP, nền trắng CAO
const bool ENABLE_OLED            = true;
const bool ENABLE_VL53L0X         = true;
const bool ENABLE_FEEDFORWARD     = true;
const bool ENABLE_SPEED_PLANNER   = true;
const bool ENABLE_CURVE_OPT       = true;
const bool ENABLE_AUTO_INVERT     = true;
const bool ENABLE_TRACKING_GATE   = true;
const bool USE_ENCODER_PI         = true;
const bool ENABLE_FINISH_STOP     = true;
const bool ENABLE_STALL_RECOVERY  = true;

// Tham số có thể chỉnh qua CLI & lưu NVS
uint8_t startCheckpoint    = CP_START;
bool USE_HONEYCOMB_ROUTE_A = true;    // true: Phương án A | false: Phương án B
float MAP_SCALE            = 1.00f;   // 1.00: sân thi đấu chung kết chuẩn 100% | 0.85: sân test 85% (lệnh scale=)
float SENSOR_OFFSET_MM     = 100.5f;  // khoảng cách trục bánh -> 2 mắt GIỮA s[3],s[4] thanh cong (lệnh sensx=)
float CURVED_BAR_ARC_MM    = 15.0f;   // độ cong thụt lùi từ mắt giữa s[3..4] về 2 mắt ngoài s[0],s[7] (lệnh arc=, thanh thẳng = 0)
float CHAIN_COAST_MM       = 18.0f;   // trừ quãng trôi phanh đo thực tế từ log ở 76 PWM (lệnh coast=)
float A_BRAKE_MMSS         = 3800.0f;
float A_ACCEL_MMSS         = 3500.0f;
float S_STOP_FINISH_MM     = 235.0f;
float MAX_SPEED_MMS        = 1650.0f; // đo trực tiếp từ log COM15: pwm 138 -> 980 mm/s, pwm 144 -> 1155 mm/s
int   PWM_PIVOT_MIN        = 64;
float CURVE_EXP            = 1.35f;
float EDGE_BOOST_MAX       = 0.60f;
float FF_SIGN              = -1.0f;

// Tham số cảm biến vật cản VL53L0X (VL53L0X cách đầu line ~80mm)
int    OBS_TRIG_MM   = 260;    // 260mm tại VL53L0X ≈ còn ~180mm trước đầu line (lệnh obsd=)
int8_t OBS_SIDE      = 1;      // +1: né sang PHẢI | -1: né sang TRÁI trên nhánh Compa (lệnh obsside=)
float  OBS_OUT_MM    = 175.0f; // Quãng đi chéo tách line khi né khối lập phương (lệnh obsout=)
float  OBS_PASS_MM   = 250.0f; // Quãng đi song song vượt khối lập phương (lệnh obspass=)
int    TOF_OFFSET_MM = -20;    // Bù sai số tĩnh VL53L0X (lệnh tofoff=)

const float D_FILTER_ALPHA = 0.38f;
const float STRAIGHT_KP_SC = 0.86f;
const float VEL_EMA_ALPHA  = 0.35f;
const float HEAD_HOLD_KP   = 2.0f;
const unsigned long LOST_HOLD_MS       = 30;
const unsigned long LOST_STOP_MS       = 1200; // Quá 1.2s không có line (lúc bám line) -> tự dừng an toàn!
const unsigned long CHAIN_LOST_STOP_MS = 2600; // Quá 2.6s không chạm line (lúc nối chuỗi Tổ ong/H) -> tự dừng!
const unsigned long OFF_MAT_STOP_MS    = 350;  // Quá 0.35s đen 7-8 mắt (văng ra nền tối / nhấc xe) -> tự dừng!

// Cơ khí & Encoder
const int8_t ENC_L_SIGN       = -1;
const int8_t ENC_R_SIGN       =  1;
const float WHEEL_DIAMETER_MM = 68.0f;
const float WHEEL_TRACK_MM    = 155.313f;
const float TICKS_PER_REV     = 408.3f;
const float MM_PER_TICK       = (3.1415926f * WHEEL_DIAMETER_MM) / TICKS_PER_REV;
const float RAD_TO_DEG_F      = 57.2957795f;

// Sơ đồ chân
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

// ================= 3. CẤU HÌNH TỐC ĐỘ (4 CHẾ ĐỘ: CHAM / VUA / NHANH / MAX) =================
const int NUM_PROFILES = 4;
const SpeedProfile DEFAULT_PROFILES[NUM_PROFILES] = {
  {"CHAM",  0.65f, 180,  85, 20.0f, 15.0f, 75.0f},
  {"VUA",   0.85f, 215,  90, 22.0f, 20.0f, 80.0f},
  {"NHANH", 1.00f, 245,  95, 25.0f, 28.0f, 85.0f},
  {"MAX",   1.26f, 255,  78, 27.0f, 34.0f, 92.0f}
};
SpeedProfile profiles[NUM_PROFILES] = {
  DEFAULT_PROFILES[0], DEFAULT_PROFILES[1], DEFAULT_PROFILES[2], DEFAULT_PROFILES[3]
};

int   currentMode = 0;
float speedScale  = profiles[0].speedScale;
int   maxSpeed    = profiles[0].maxPWM;
int   minDynBase  = profiles[0].minDynPWM;
float kp = profiles[0].kp, kd = profiles[0].kd, kff = profiles[0].kff;

float velKp = 0.05f, velKi = 0.10f, velIntClamp = 300.0f;
float velIntegralL = 0.0f, velIntegralR = 0.0f;
float velL_filt = 0.0f, velR_filt = 0.0f;

// ================= 4. BẢN ĐỒ TỐC ĐỘ & NÚT GIAO HUST 2026 =================
const SpeedZone ZONES_ROUTE_A[] = {
  {    0.0f,   220.0f,  950.0f,  0.00f, Z_LINE},
  {  220.0f,   840.0f, 1250.0f,  0.00f, Z_LINE},
  {  840.0f,  1293.0f,  620.0f, -8.00f, Z_CURVE},
  { 1293.0f,  1843.0f,  780.0f,  0.00f, Z_INVERSION},
  { 1843.0f,  2471.0f,  850.0f, +3.33f, Z_CURVE},
  { 2471.0f,  2700.0f,  900.0f,  0.00f, Z_LINE},
  { 2700.0f,  3040.0f,  620.0f, -8.00f, Z_CURVE},
  { 3040.0f,  3794.0f,  820.0f,  0.00f, Z_LINE},
  { 3794.0f,  4610.0f,  820.0f,  0.00f, Z_HONEYCOMB},
  { 4610.0f,  5302.0f,  560.0f,  0.00f, Z_LINE},
  { 5302.0f,  7360.0f,  520.0f,  0.00f, Z_GEAR},
  { 7360.0f,  7750.0f,  560.0f, -1.74f, Z_GEAR},
  { 7750.0f,  8850.0f,  760.0f, -1.74f, Z_CURVED_GAP},
  { 8850.0f,  9750.0f, 1100.0f,  0.00f, Z_SHORTCUT},
  { 9750.0f, 10240.0f,  580.0f,  0.00f, Z_SHORTCUT},
  {10240.0f, 11180.0f, 1150.0f,  0.00f, Z_SHORTCUT},
  {11180.0f, 12180.0f,  800.0f,  0.00f, Z_BUMP},
  {12180.0f, 12680.0f,  820.0f,  0.00f, Z_HUST},
  {12680.0f, 13040.0f,  780.0f,  0.00f, Z_BUMP},
  {13040.0f, 13820.0f,  780.0f,  0.00f, Z_HUST},
  {13820.0f, 15200.0f, 1400.0f,  0.00f, Z_LINE},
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
  {11411.0f, 12411.0f,  800.0f,  0.00f, Z_BUMP},
  {12411.0f, 12911.0f,  820.0f,  0.00f, Z_HUST},
  {12911.0f, 13271.0f,  780.0f,  0.00f, Z_BUMP},
  {13271.0f, 14051.0f,  780.0f,  0.00f, Z_HUST},
  {14051.0f, 15431.0f, 1400.0f,  0.00f, Z_LINE},
  {15431.0f, 16231.0f,  750.0f,  0.00f, Z_FINISH}
};
const uint8_t NUM_ZONES_B = sizeof(ZONES_ROUTE_B) / sizeof(ZONES_ROUTE_B[0]);

// Tuyến dự phòng Compa (CP_COMPA): đi lên R184 -> vòng R184 (trái, kappa=+5.43) -> né khối lập phương -> nhập đỉnh HUST
const SpeedZone ZONES_COMPA[] = {
  {   0.0f, 1150.0f, 920.0f,  0.00f, Z_COMPA_IN},
  {1150.0f, 1850.0f, 600.0f, +5.43f, Z_COMPA_ARC},
  {1850.0f, 3200.0f, 660.0f,  0.00f, Z_COMPA_OBS},
  {3200.0f, 4800.0f, 760.0f,  0.00f, Z_BUMP}
};
const uint8_t NUM_ZONES_COMPA = sizeof(ZONES_COMPA) / sizeof(ZONES_COMPA[0]);

const uint16_t PLAN_STEP_MM = 50;
const uint16_t PLAN_LEN     = 340;
const uint16_t COMPA_LEN    = 100;
float vPlanMMS[PLAN_LEN];
float vPlanCompaMMS[COMPA_LEN];

const TurnEvent PLAN_A[] = {
  // Tổ ong (7 lục giác cạnh 115.5mm): idx 0..7 xoay thuần encoder theo góc tuyệt đối, idx 8 bắt line thoát
  {+1,  90.0f,  3793.7f,  450.0f, Z_HONEYCOMB,   0.0f, -90.0f, TF_PURE_ENC | TF_ABS_START | TF_ABS_HEAD},
  {-1,  60.0f,  3851.5f,   80.0f, Z_HONEYCOMB,  57.7f, -30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  3966.9f,   80.0f, Z_HONEYCOMB, 115.5f, +30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  60.0f,  4082.4f,   80.0f, Z_HONEYCOMB, 115.5f, -30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  4197.9f,   80.0f, Z_HONEYCOMB, 115.5f, +30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  60.0f,  4313.3f,   80.0f, Z_HONEYCOMB, 115.5f, -30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  4428.8f,   80.0f, Z_HONEYCOMB, 115.5f, +30.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {-1,  60.0f,  4544.3f,   80.0f, Z_HONEYCOMB, 115.5f, +90.0f, TF_PURE_ENC | TF_ABS_HEAD},
  {+1,  90.0f,  4602.0f,   80.0f, Z_HONEYCOMB,  57.7f,   0.0f, TF_ABS_HEAD},
  // Giao đường chéo sau Tổ ong (p_split)
  { 0,   0.0f,  4920.0f,   95.0f, Z_LINE,        0.0f,   0.0f, TF_NONE},
  // Lối tắt có thưởng: idx 10 neo tọa độ ngã tư sau R574, idx 11 rẽ góc nhọn 100°
  { 0,   0.0f,  8950.0f,  550.0f, Z_SHORTCUT,    0.0f,   0.0f, TF_NONE},
  {-1, 100.0f, 10194.0f,  220.0f, Z_SHORTCUT,    0.0f,   0.0f, TF_NONE},
  // HUST: góc trên S/U (idx 12) & góc dưới S/U (idx 13)
  {-1,  90.0f, 12550.0f,  550.0f, Z_BUMP,        0.0f, +90.0f, TF_PURE_ENC | TF_ABS_START | TF_ABS_HEAD},
  {+1,  90.0f, 12620.0f,  260.0f, Z_HUST,        0.0f,   0.0f, TF_PURE_ENC | TF_ABS_HEAD},
  // Vòm dưới chữ H (200-200-200-100mm): nối chuỗi góc tuyệt đối, idx 18 bắt line về đích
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

// ================= 5. RING-BUFFER LOG RAM (2000 MẪU) =================
struct LogSample {
  uint32_t tMs;
  float    sMM;
  int16_t  err100, vRef, vL, vR, head10, pwmL, pwmR;
  uint8_t  zone, jnc, act, flags;
};
const uint16_t LOG_CAP = 2000;
LogSample logBuf[LOG_CAP];
uint16_t logHead = 0, logCount = 0;
uint8_t  logDecim = 0;

void maybePushLog(uint32_t tMs, float sMM, const SensorResult &sr, float vRef,
                  float vL, float vR, float headDeg, int pwmL, int pwmR,
                  uint8_t z, uint8_t j, bool invMode, uint8_t st, bool finBrk) {
  if ((++logDecim & 1) == 0) {
    uint8_t fl = (sr.hasLine ? 0x01 : 0) | (invMode ? 0x02 : 0) | (sr.tJunction ? 0x04 : 0)
               | (sr.leftBranch ? 0x08 : 0) | (sr.rightBranch ? 0x10 : 0)
               | ((st > 0) ? 0x40 : 0) | (finBrk ? 0x80 : 0);
    logBuf[logHead] = {
      tMs, sMM,
      (int16_t)constrain((long)lroundf(sr.error * 100.0f), -32000L, 32000L),
      (int16_t)constrain((long)lroundf(vRef), -32000L, 32000L),
      (int16_t)constrain((long)lroundf(vL),   -32000L, 32000L),
      (int16_t)constrain((long)lroundf(vR),   -32000L, 32000L),
      (int16_t)constrain((long)lroundf(headDeg * 10.0f), -32000L, 32000L),
      (int16_t)pwmL, (int16_t)pwmR, z, j, sr.activeCount, fl
    };
    logHead = (logHead + 1) % LOG_CAP;
    if (logCount < LOG_CAP) logCount++;
  }
}

// ================= 6. BIẾN TRẠNG THÁI, PHẦN CỨNG & ISR =================
Preferences prefs;
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Adafruit_VL53L0X lox;

bool isRunning = false, invertedMode = false;
bool debugSensorMode = false, debugEncoderMode = false;
bool missedRecovery = false, wasLostLine = false;
bool inCompaLeg = false; // true khi xuất phát CP_COMPA và chưa nhập đỉnh chữ HUST
bool compaCubeAvoided = false;

float invEnterDistMM = 0.0f, invExitDistMM = 0.0f;
uint8_t jncConfirmCnt = 0, btnStopConfirmCnt = 0;
unsigned long lastBtnSampleUs = 0;

const unsigned long LOOP_INTERVAL_US = 5000; // 200 Hz
unsigned long lastLoopUs = 0, runStartMs = 0, lastDebugMs = 0;

float lastError = 0.0f, dFiltered = 0.0f;
float totalDistMM = 0.0f, headingDeg = 0.0f, cleanHeadDeg = 0.0f;
float straightMM = 0.0f, vCmdPrev = 0.0f, postTurnT = 1.0f;
int8_t lastSharpDir = 0;
int lastPwmL = 100, lastPwmR = 100;

bool lostInit = false;
float lostStartMM = 0.0f, lostHeadDeg = 0.0f, lostErrSnap = 0.0f;
int8_t lostDir = 1;
unsigned long lostStartMs = 0, lostSearchStartMs = 0;
unsigned long noLineSinceMs = 0, offMatSinceMs = 0;

uint8_t jncIdx = 0, turnStage = 0;
int8_t  forcedDir = 0;
float   forcedDeg = 0.0f, forcedAdvMM = 155.0f;
bool    forcedPureEnc = false, forcedUseAbs = false;
float   absRefHead = 0.0f, forcedTargetHead = 0.0f, advHoldHead = 0.0f;
float   forcedChainExitS = -1.0f;
float   turnStageT = 0.0f, turnBrakeT = 0.0f, turnStartMM = 0.0f, turnStartHead = 0.0f;
float   straightLockUntilMM = -1.0f, straightLockHead = 0.0f;

bool  finishBraking = false;
float finishEntryMM = 0.0f;
float finishArcCompMM = 0.0f;

// OLED + VL53L0X
bool oledOk = false, tofOk = false, tofValid = false;
uint16_t tofRawMM = 2000, tofDistMM = 2000;
uint8_t  tofNearCnt = 0;
unsigned long lastTofPollMs = 0, lastOledMs = 0;
float lastIrNorm[8] = {0};
float lastRunDistMM = 0.0f, lastRunSec = 0.0f;
char  lastStopReason[24] = "READY";

// Né khối lập phương (chỉ kích hoạt trong Z_COMPA_OBS của CP_COMPA)
uint8_t obsStage = 0;
float   obsStageT = 0.0f, obsBaseHead = 0.0f, obsStartMM = 0.0f;
unsigned long obsCooldownUntilMs = 0;

// Phục hồi kẹt khi tông hộp thưởng Shortcut
unsigned long stallStartMs = 0, reverseUntilMs = 0;
uint8_t stallRetries = 0;

int   sensorMin[8]      = {500, 500, 500, 500, 500, 500, 500, 500};
int   sensorMax[8]      = {3500, 3500, 3500, 3500, 3500, 3500, 3500, 3500};
float invSensorRange[8] = {1.0f/3000, 1.0f/3000, 1.0f/3000, 1.0f/3000,
                           1.0f/3000, 1.0f/3000, 1.0f/3000, 1.0f/3000};

char cliBuf[48]; uint8_t cliLen = 0;
char runTrace[256] = ""; uint16_t runTraceLen = 0;

void appendRunTrace(const char* fmt, ...) {
  if (runTraceLen >= sizeof(runTrace) - 2) return;
  va_list ap; va_start(ap, fmt);
  int n = vsnprintf(runTrace + runTraceLen, sizeof(runTrace) - runTraceLen, fmt, ap);
  va_end(ap);
  if (n > 0) runTraceLen = min((uint16_t)(sizeof(runTrace) - 1), (uint16_t)(runTraceLen + n));
}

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

// ================= 7. NVS (DÙNG CHUNG CALIB IR VỚI FREE_MAP) =================
const char* cpName(uint8_t cp) {
  switch (cp) {
    case CP_START: return "START";
    case CP_COMPA: return "COMPA";
    case CP_HUST:  return "HUST";
    default:       return "START";
  }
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
    prefs.putString("hBuild", BUILD_SIG);
    prefs.putInt("hMode", currentMode);
    prefs.putUChar("hCp", startCheckpoint);
    prefs.putBool("routeA", USE_HONEYCOMB_ROUTE_A);
    prefs.putFloat("mapSc", MAP_SCALE);
    prefs.putFloat("sensX2", SENSOR_OFFSET_MM);
    prefs.putFloat("arcMM", CURVED_BAR_ARC_MM);
    prefs.putFloat("coast", CHAIN_COAST_MM);
    prefs.putFloat("sStop", S_STOP_FINISH_MM);
    prefs.putFloat("maxV", MAX_SPEED_MMS);
    prefs.putInt("pivMin", PWM_PIVOT_MIN);
    prefs.putFloat("cExp", CURVE_EXP);
    prefs.putFloat("boost", EDGE_BOOST_MAX);
    prefs.putFloat("ffSign", FF_SIGN);
    prefs.putInt("hObsTr2", OBS_TRIG_MM);
    prefs.putChar("obsSide", OBS_SIDE);
    prefs.putFloat("hObsOut2", OBS_OUT_MM);
    prefs.putFloat("hObsPas2", OBS_PASS_MM);
    prefs.putInt("tofOff", TOF_OFFSET_MM);

    float pKp[NUM_PROFILES], pKd[NUM_PROFILES], pKff[NUM_PROFILES];
    for (int i = 0; i < NUM_PROFILES; i++) {
      pKp[i] = profiles[i].kp; pKd[i] = profiles[i].kd; pKff[i] = profiles[i].kff;
    }
    prefs.putBytes("hpKp", pKp, sizeof(pKp));
    prefs.putBytes("hpKd", pKd, sizeof(pKd));
    prefs.putBytes("hpKff", pKff, sizeof(pKff));
    prefs.end();
    Serial.println("[NVS] Da luu cau hinh HUST FINAL!");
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
    if (prefs.getString("hBuild", "") == BUILD_SIG) {
      currentMode           = constrain(prefs.getInt("hMode", currentMode), 0, NUM_PROFILES - 1);
      uint8_t vCp           = prefs.getUChar("hCp", startCheckpoint);
      startCheckpoint       = (vCp <= CP_HUST) ? vCp : startCheckpoint;
      USE_HONEYCOMB_ROUTE_A = prefs.getBool("routeA", USE_HONEYCOMB_ROUTE_A);
      float vMapSc          = prefs.getFloat("mapSc", MAP_SCALE);
      MAP_SCALE             = isfinite(vMapSc) ? constrain(vMapSc, 0.50f, 1.20f) : MAP_SCALE;
      float vSensX          = prefs.getFloat("sensX2", SENSOR_OFFSET_MM);
      SENSOR_OFFSET_MM      = isfinite(vSensX) ? constrain(vSensX, 20.0f, 300.0f) : SENSOR_OFFSET_MM;
      float vArc            = prefs.getFloat("arcMM", CURVED_BAR_ARC_MM);
      CURVED_BAR_ARC_MM     = isfinite(vArc) ? constrain(vArc, 0.0f, 45.0f) : CURVED_BAR_ARC_MM;
      float vCoast          = prefs.getFloat("coast", CHAIN_COAST_MM);
      CHAIN_COAST_MM        = isfinite(vCoast) ? constrain(vCoast, 0.0f, 40.0f) : CHAIN_COAST_MM;
      float vSStop          = prefs.getFloat("sStop", S_STOP_FINISH_MM);
      S_STOP_FINISH_MM      = isfinite(vSStop) ? constrain(vSStop, 50.0f, 400.0f) : S_STOP_FINISH_MM;
      float vMaxV           = prefs.getFloat("maxV", MAX_SPEED_MMS);
      MAX_SPEED_MMS         = isfinite(vMaxV) ? constrain(vMaxV, 400.0f, 3500.0f) : MAX_SPEED_MMS;
      PWM_PIVOT_MIN         = constrain(prefs.getInt("pivMin", PWM_PIVOT_MIN), 25, 110);
      float vCExp           = prefs.getFloat("cExp", CURVE_EXP);
      CURVE_EXP             = isfinite(vCExp) ? constrain(vCExp, 0.8f, 3.0f) : CURVE_EXP;
      float vBoost          = prefs.getFloat("boost", EDGE_BOOST_MAX);
      EDGE_BOOST_MAX        = isfinite(vBoost) ? constrain(vBoost, 0.0f, 1.5f) : EDGE_BOOST_MAX;
      float vFf             = prefs.getFloat("ffSign", FF_SIGN);
      FF_SIGN               = (isfinite(vFf) && vFf >= 0.0f) ? 1.0f : -1.0f;
      OBS_TRIG_MM           = constrain(prefs.getInt("hObsTr2", OBS_TRIG_MM), 60, 600);
      OBS_SIDE              = (prefs.getChar("obsSide", OBS_SIDE) < 0) ? -1 : 1;
      float vOut            = prefs.getFloat("hObsOut2", OBS_OUT_MM);
      OBS_OUT_MM            = isfinite(vOut) ? constrain(vOut, 60.0f, 450.0f) : OBS_OUT_MM;
      float vPass           = prefs.getFloat("hObsPas2", OBS_PASS_MM);
      OBS_PASS_MM           = isfinite(vPass) ? constrain(vPass, 60.0f, 600.0f) : OBS_PASS_MM;
      TOF_OFFSET_MM         = constrain(prefs.getInt("tofOff", TOF_OFFSET_MM), -100, 100);

      float pKp[NUM_PROFILES], pKd[NUM_PROFILES], pKff[NUM_PROFILES];
      if (prefs.getBytesLength("hpKp") == sizeof(pKp)) {
        prefs.getBytes("hpKp", pKp, sizeof(pKp));
        for (int i = 0; i < NUM_PROFILES; i++) if (isfinite(pKp[i])) profiles[i].kp = constrain(pKp[i], 0.0f, 200.0f);
      }
      if (prefs.getBytesLength("hpKd") == sizeof(pKd)) {
        prefs.getBytes("hpKd", pKd, sizeof(pKd));
        for (int i = 0; i < NUM_PROFILES; i++) if (isfinite(pKd[i])) profiles[i].kd = constrain(pKd[i], 0.0f, 200.0f);
      }
      if (prefs.getBytesLength("hpKff") == sizeof(pKff)) {
        prefs.getBytes("hpKff", pKff, sizeof(pKff));
        for (int i = 0; i < NUM_PROFILES; i++) if (isfinite(pKff[i])) profiles[i].kff = constrain(pKff[i], 0.0f, 400.0f);
      }
    } else {
      Serial.println("[NVS] Ban nap moi -> ap dung ngay thong so trong code (giu nguyen Calib IR)!");
    }
    prefs.end();
  }
  updateInvSensorRange();
}

// ================= 8. QUÉT NGƯỢC PHANH VẬT LÝ =================
void buildBrakeArray(const SpeedZone* zArr, uint8_t zLen, float* outBuf, uint16_t bufLen) {
  float ms = MAP_SCALE;
  float tightCurveSc = sqrtf(min(1.0f, ms));
  // Mode 4 (MAX): đường thẳng & xoay kéo max tốc (1.26x), cua gắt (R125/Bánh răng) kẹp <=1.08x, đoạn đứt R574 <=1.12x và phanh sớm (2300 mm/s²)
  float curveSpeedSc = min(speedScale, 1.08f);
  float gapArcSc     = min(speedScale, 1.12f);
  float effBrake     = (currentMode == 3) ? 2300.0f : A_BRAKE_MMSS;
  for (uint16_t i = 0; i < bufLen; i++) {
    float s = i * (float)PLAN_STEP_MM;
    float v = zArr[zLen - 1].vMaxMMS * speedScale;
    for (uint8_t z = 0; z < zLen; z++) {
      if (s >= zArr[z].sStartMM * ms && s <= zArr[z].sEndMM * ms) {
        if (zArr[z].type == Z_CURVED_GAP) {
          v = zArr[z].vMaxMMS * gapArcSc * tightCurveSc;
        } else if (zArr[z].type == Z_CURVE || zArr[z].type == Z_GEAR || zArr[z].type == Z_COMPA_ARC) {
          v = zArr[z].vMaxMMS * curveSpeedSc * tightCurveSc;
        } else {
          v = zArr[z].vMaxMMS * speedScale;
        }
        break;
      }
    }
    outBuf[i] = v;
  }
  for (int i = (int)bufLen - 2; i >= 0; i--) {
    float vNext = outBuf[i + 1];
    float vAllow = sqrtf(vNext * vNext + 2.0f * effBrake * (float)PLAN_STEP_MM);
    if (outBuf[i] > vAllow) outBuf[i] = vAllow;
  }
}

void computeBackwardBrakeProfile() {
  const SpeedZone* zArr = USE_HONEYCOMB_ROUTE_A ? ZONES_ROUTE_A : ZONES_ROUTE_B;
  uint8_t zLen          = USE_HONEYCOMB_ROUTE_A ? NUM_ZONES_A : NUM_ZONES_B;
  buildBrakeArray(zArr, zLen, vPlanMMS, PLAN_LEN);
  buildBrakeArray(ZONES_COMPA, NUM_ZONES_COMPA, vPlanCompaMMS, COMPA_LEN);
}

void queryPlan(float sMM, float &outV_mms, float &outKappa, ZoneType &outType) {
  float ms    = MAP_SCALE;
  float sAxle = max(0.0f, sMM);
  float sMid  = max(0.0f, sMM + 55.0f);
  float sSens = max(0.0f, sMM + SENSOR_OFFSET_MM);

  const SpeedZone* zArr = inCompaLeg ? ZONES_COMPA : (USE_HONEYCOMB_ROUTE_A ? ZONES_ROUTE_A : ZONES_ROUTE_B);
  uint8_t zLen          = inCompaLeg ? NUM_ZONES_COMPA : (USE_HONEYCOMB_ROUTE_A ? NUM_ZONES_A : NUM_ZONES_B);
  const float* pBuf     = inCompaLeg ? vPlanCompaMMS : vPlanMMS;
  uint16_t pLen         = inCompaLeg ? COMPA_LEN : PLAN_LEN;

  uint16_t idxA = min((uint16_t)(pLen - 1), (uint16_t)(sAxle / PLAN_STEP_MM));
  uint16_t idxS = min((uint16_t)(pLen - 1), (uint16_t)(sSens / PLAN_STEP_MM));
  outV_mms = min(pBuf[idxA], pBuf[idxS]);

  outKappa = 0.0f;
  for (uint8_t z = 0; z < zLen; z++) {
    if (sMid >= zArr[z].sStartMM * ms && sMid <= zArr[z].sEndMM * ms) {
      outKappa = zArr[z].curvatureInvM / ms;
      break;
    }
  }
  outType = zArr[zLen - 1].type;
  for (uint8_t z = 0; z < zLen; z++) {
    if (sSens >= zArr[z].sStartMM * ms && sSens <= zArr[z].sEndMM * ms) {
      outType = zArr[z].type;
      return;
    }
  }
}

// ================= 9. ĐỘNG CƠ, I2C OLED & VL53L0X =================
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
  snprintf(l1, sizeof(l1), "CP:%-5s M%d:%s", cpName(startCheckpoint), currentMode + 1, profiles[currentMode].name);
  snprintf(l2, sizeof(l2), "Rt:%c Sc:%.2f X:%.0f", USE_HONEYCOMB_ROUTE_A ? 'A' : 'B', MAP_SCALE, SENSOR_OFFSET_MM);
  oledShowBanner(" >>> HUST FINAL <<<", l1, l2);
}

void oledUpdateIdle(const SensorResult &sr) {
  if (!oledOk) return;
  display.clearDisplay();
  display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(2, 2);  display.printf("HUST:%s", cpName(startCheckpoint));
  display.setCursor(74, 2); display.printf("M%d:%-5s", currentMode + 1, profiles[currentMode].name);

  display.setTextColor(SSD1306_WHITE);
  display.setCursor(2, 13);
  if (!tofOk)        display.print("ToF:ERR");
  else if (tofValid) display.printf("ToF:%4dmm Side:%c", (int)tofDistMM, OBS_SIDE > 0 ? 'R' : 'L');
  else               display.printf("ToF: ---  Side:%c", OBS_SIDE > 0 ? 'R' : 'L');

  display.setCursor(2, 23);
  display.printf("Rt:%c Sc:%.2f X:%.0f", USE_HONEYCOMB_ROUTE_A ? 'A' : 'B', MAP_SCALE, SENSOR_OFFSET_MM);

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
    display.print("[S]Run/Cal [M]Mod/CP");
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
  forcedDir = 0; forcedPureEnc = false; forcedUseAbs = false; forcedChainExitS = -1.0f;
  turnStage = 0; turnBrakeT = 0.0f; obsStage = 0;
  reverseUntilMs = 0; stallStartMs = 0; finishBraking = false;
  straightLockUntilMM = -1.0f; btnStopConfirmCnt = 0;
  setMotorRaw(0, 0); resetWheelPI();
  digitalWrite(LED_PIN, LOW);
  if (wasRun && totalDistMM > 100.0f) {
    lastRunDistMM = totalDistMM;
    lastRunSec = (millis() - runStartMs) * 0.001f;
    strncpy(lastStopReason, reason, sizeof(lastStopReason) - 1);
    lastStopReason[sizeof(lastStopReason) - 1] = '\0';
    appendRunTrace("END@%.0f(j%u,h%.0f)", totalDistMM, jncIdx, headingDeg);
    char l1[32], l2[32];
    snprintf(l1, sizeof(l1), "s=%.0fmm | t=%.2fs", totalDistMM, lastRunSec);
    snprintf(l2, sizeof(l2), "CP:%s | M%d:%s", cpName(startCheckpoint), currentMode + 1, profiles[currentMode].name);
    oledShowBanner(reason, l1, l2);
    lastOledMs = millis() + 1800UL;
  }
}

void applyProfile(int idx, bool persistNVS = true) {
  currentMode = idx % NUM_PROFILES;
  speedScale  = profiles[currentMode].speedScale;
  maxSpeed    = profiles[currentMode].maxPWM;
  minDynBase  = profiles[currentMode].minDynPWM;
  kp = profiles[currentMode].kp; kd = profiles[currentMode].kd; kff = profiles[currentMode].kff;
  computeBackwardBrakeProfile();
  if (persistNVS) saveConfigToNVS();
  Serial.printf(">>> MODE %d (%s): Scale=%.2f Kp=%.1f Kd=%.1f Kff=%.1f\n",
                currentMode + 1, profiles[currentMode].name, speedScale, kp, kd, kff);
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
  oledShowBanner("CALIB DONE!", "Saved to NVS", "Shared with FreeMap");
  lastOledMs = millis() + 1200UL;
  blinkLed(3, 100);
}

// ================= 10. ĐỌC 8 MẮT IR =================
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
  bool inInvWindow = (!inCompaLeg) && (sEff >= 1150.0f * ms && sEff <= 2050.0f * ms);
  if (ENABLE_AUTO_INVERT && (inInvWindow || invertedMode)) {
    bool lw = (dark[0] > 0.55f) || (dark[1] > 0.60f);
    bool rw = (dark[7] > 0.55f) || (dark[6] > 0.60f);
    bool midW = (dark[2] < 0.45f) || (dark[3] < 0.45f) || (dark[4] < 0.45f) || (dark[5] < 0.45f);
    bool outW = (dark[0] < 0.35f) && (dark[1] < 0.35f) && (dark[6] < 0.35f) && (dark[7] < 0.35f);
    if (!invertedMode) {
      if (inInvWindow && lw && rw && midW && darkCnt >= 4 && darkCnt <= 7) {
        invEnterDistMM += dsAbsMM;
        if (invEnterDistMM >= 20.0f) { invertedMode = true; invEnterDistMM = 0.0f; }
      } else invEnterDistMM = 0.0f;
    } else {
      if ((outW && darkCnt <= 3) || !inInvWindow) {
        invExitDistMM += dsAbsMM;
        if (invExitDistMM >= 25.0f || !inInvWindow) {
          invertedMode = false; invExitDistMM = 0.0f;
          if (inInvWindow && sEff >= 1650.0f * ms)
            totalDistMM = max(0.0f, 1818.0f * ms - max(20.0f, SENSOR_OFFSET_MM - CURVED_BAR_ARC_MM));
        }
      } else invExitDistMM = 0.0f;
    }
  } else {
    invertedMode = false; invEnterDistMM = invExitDistMM = 0.0f;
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
  if (!inCompaLeg && zType == Z_SHORTCUT && sEff >= (9620.0f * ms + rShift) && sEff <= (10020.0f * ms + rShift)) {
    if ((sClean[2] + sClean[3] + sClean[4] + sClean[5]) > 0.35f)
      sClean[0] = sClean[1] = sClean[6] = sClean[7] = 0.0f;
  }

  // Tracking gate chọn cụm cảm biến đúng nhánh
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
    if (!inCompaLeg && ((zType == Z_LINE && sEff >= (4950.0f * ms + rShift) && sEff <= (5350.0f * ms + rShift)) ||
                        (zType == Z_GEAR && sEff < (7300.0f * ms + rShift)))) {
      bestCl = clCnt - 1;
    } else if (!inCompaLeg && (zType == Z_CURVED_GAP || (zType == Z_GEAR && sEff >= (7300.0f * ms + rShift)) ||
                               (zType == Z_SHORTCUT && sEff < (10100.0f * ms + rShift)))) {
      bestCl = 0;
    } else if (!inCompaLeg && ((sEff >= (11150.0f * ms + rShift) && sEff <= (11520.0f * ms + rShift)) ||
                               (sEff >= (12120.0f * ms + rShift) && sEff <= (12560.0f * ms + rShift)))) {
      bestCl = clCnt - 1;
    } else if (inCompaLeg && zType == Z_BUMP) {
      // Trên đỉnh T-S của nhánh Compa: giữ cụm bên phải (đỉnh thẳng) tránh nhánh thân chữ T bên trái
      bestCl = clCnt - 1;
    } else {
      float bestDiff = 999.0f;
      for (int c = 0; c < clCnt; c++) {
        float d = fabsf(0.5f * (WEIGHTS[clStart[c]] + WEIGHTS[clEnd[c]]) - lastError);
        if (d < bestDiff) { bestDiff = d; bestCl = c; }
      }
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

  // Nhận diện giao cắt tối ưu cho thanh CONG 8 mắt (vẫn tương thích 100% thanh thẳng khi arc=0):
  // Trên thanh cong, khi 2 mắt ngoài s[0]/s[7] chạm vạch ngang 18mm thì mắt giữa s[3]/s[4] đã đi qua rồi
  // -> không bắt buộc activeCount >= 5; nhánh trái/phải cho phép 2 mắt ngoài + mắt kế chớm chạm.
  bool leftOuter  = (s[0] > 0.45f) || (s[1] > 0.50f);
  bool rightOuter = (s[7] > 0.45f) || (s[6] > 0.50f);
  res.tJunction   = (!invertedMode) && ((s[0] > 0.45f && s[7] > 0.45f) || (leftOuter && rightOuter && res.activeCount >= 3));
  res.leftBranch  = (!invertedMode) && (s[7] < 0.40f) &&
                    ((s[0] > 0.45f && s[1] > 0.45f && (s[2] > 0.25f || res.activeCount >= 3)) ||
                     (s[1] > 0.45f && s[2] > 0.45f && s[3] > 0.40f && s[0] > 0.25f));
  res.rightBranch = (!invertedMode) && (s[0] < 0.40f) &&
                    ((s[7] > 0.45f && s[6] > 0.45f && (s[5] > 0.25f || res.activeCount >= 3)) ||
                     (s[6] > 0.45f && s[5] > 0.45f && s[4] > 0.40f && s[7] > 0.25f));
  res.ySplit      = (!invertedMode) && ((clCnt >= 2) || (res.activeCount >= 4));
  res.leftEdge    = (!invertedMode) && leftOuter;
  res.rightEdge   = (!invertedMode) && rightOuter;

  if (sumS >= 0.40f && res.activeCount > 0) {
    res.hasLine = true;
    float err = sumW / sumS;
    if (!inCompaLeg) {
      if (sEff >= (4750.0f * ms + rShift) && sEff <= (5350.0f * ms + rShift) && res.activeCount >= 3 && err < -0.5f) err = 0.0f;
      if (sEff >= (7350.0f * ms + rShift) && sEff <= (7800.0f * ms + rShift) && res.activeCount >= 3 && err > 1.4f)  err = 1.1f;
      if (sEff >= (11180.0f * ms + rShift) && sEff <= (11480.0f * ms + rShift) && res.activeCount >= 3 && err < -1.0f) err = -0.3f;
      uint8_t idxSU  = USE_HONEYCOMB_ROUTE_A ? 13 : 9;
      uint8_t idxHIn = USE_HONEYCOMB_ROUTE_A ? 14 : 10;
      // Thân S/U (j=13) & đáy chữ U có 3 vạch gờ giảm tốc (j=14): đoạn đi thẳng,
      // chặn cú giật lái 2 bên khi mắt thanh cong quét qua thanh ngang/vạch gờ!
      if (jncIdx == idxSU  && sEff >= (12120.0f * ms + rShift) && sEff <= (12560.0f * ms + rShift) && (res.activeCount >= 3 || res.tJunction) && fabsf(err) > 0.6f) err = 0.0f;
      if (jncIdx == idxHIn && sEff <= (13050.0f * ms + rShift) && (res.activeCount >= 3 || res.tJunction) && fabsf(err) > 0.5f) err = 0.0f;
    } else if (zType == Z_BUMP && (res.activeCount >= 3 || res.tJunction) && err < -0.8f) {
      err = 0.0f;
    }
    res.error = err;
  }
  res.readUs = micros() - t0;
  return res;
}

// ================= 11. KHỞI ĐỘNG LƯỢT CHẠY THEO CHECKPOINT =================
void startRun() {
  resetEncoders();
  prevTickL = prevTickR = 0;
  headingDeg = cleanHeadDeg = 0.0f;
  straightMM = vCmdPrev = lastError = dFiltered = 0.0f;
  velL_filt = velR_filt = 0.0f;
  resetWheelPI();
  invertedMode = false; invEnterDistMM = invExitDistMM = 0.0f;
  jncConfirmCnt = btnStopConfirmCnt = 0;
  lastBtnSampleUs = micros();

  float ms = MAP_SCALE;
  float rShift = (USE_HONEYCOMB_ROUTE_A ? 0.0f : 231.0f) * ms;
  uint8_t idxEndS = USE_HONEYCOMB_ROUTE_A ? 12 : 8;

  if (startCheckpoint == CP_COMPA) {
    inCompaLeg = true;
    compaCubeAvoided = false;
    totalDistMM = 0.0f;
    jncIdx = idxEndS; // chờ gặp đỉnh cuối chữ S rồi nhập vào PLAN_A/B
  } else if (startCheckpoint == CP_HUST) {
    inCompaLeg = false;
    totalDistMM = max(0.0f, (11300.0f * ms + rShift) - SENSOR_OFFSET_MM);
    jncIdx = idxEndS;
  } else {
    inCompaLeg = false;
    totalDistMM = 0.0f;
    jncIdx = 0;
  }

  forcedDir = 0; forcedDeg = 0.0f; forcedAdvMM = max(35.0f, SENSOR_OFFSET_MM - 20.0f);
  forcedPureEnc = forcedUseAbs = false;
  absRefHead = forcedTargetHead = advHoldHead = 0.0f;
  forcedChainExitS = -1.0f;
  turnStage = 0; turnStageT = turnBrakeT = turnStartMM = turnStartHead = 0.0f;
  straightLockUntilMM = -1.0f; straightLockHead = 0.0f;
  postTurnT = 1.0f;
  missedRecovery = wasLostLine = lostInit = false;
  lastSharpDir = 0; lastPwmL = lastPwmR = 100;
  lostStartMM = totalDistMM; lostStartMs = millis(); lostSearchStartMs = 0;
  noLineSinceMs = 0; offMatSinceMs = 0;
  finishBraking = false; finishEntryMM = 0.0f; finishArcCompMM = 0.0f;
  obsStage = 0; obsStageT = obsBaseHead = obsStartMM = 0.0f;
  obsCooldownUntilMs = 0; tofNearCnt = 0;
  stallStartMs = reverseUntilMs = 0; stallRetries = 0;
  logHead = logCount = logDecim = 0;
  runTrace[0] = '\0'; runTraceLen = 0;
  debugSensorMode = debugEncoderMode = false;

  computeBackwardBrakeProfile();
  oledShowRunning();
  runStartMs = millis();
  lastLoopUs = micros();
  isRunning  = true;
  digitalWrite(LED_PIN, HIGH);
  Serial.printf(">>> START HUST FINAL! CP=%s Mode=%s Route=%c Scale=%.2f SensX=%.0f\n",
                cpName(startCheckpoint), profiles[currentMode].name,
                USE_HONEYCOMB_ROUTE_A ? 'A' : 'B', MAP_SCALE, SENSOR_OFFSET_MM);
}

// ================= 12. SERIAL CLI & NÚT NHẤN =================
void dumpLogCSV() {
  Serial.println("=== HUST FINAL LOG (CSV) ===");
  Serial.println("t_ms,s_mm,err,vRef,vL,vR,head,pwmL,pwmR,zone,jnc,act,flags");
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

void printStatus() {
  Serial.println("=== HUST FINAL V2.0 ===");
  Serial.printf("CP=%s | Mode=%d(%s) | Route=%c | Scale=%.2f | Kp=%.1f Kd=%.1f Kff=%.1f\n",
                cpName(startCheckpoint), currentMode + 1, profiles[currentMode].name,
                USE_HONEYCOMB_ROUTE_A ? 'A' : 'B', MAP_SCALE, kp, kd, kff);
  Serial.printf("SensX=%.1f Arc=%.1f Coast=%.1f SStop=%.0f MaxV=%.0f PivMin=%d Exp=%.2f Boost=%.2f FFsign=%+.0f\n",
                SENSOR_OFFSET_MM, CURVED_BAR_ARC_MM, CHAIN_COAST_MM, S_STOP_FINISH_MM, MAX_SPEED_MMS,
                PWM_PIVOT_MIN, CURVE_EXP, EDGE_BOOST_MAX, FF_SIGN);
  Serial.printf("ToF=%s dist=%umm (off=%+d) | CompaObs: Trig=%dmm Side=%+d Out=%.0f Pass=%.0f\n",
                tofOk ? "OK" : "ERR", (unsigned)tofDistMM, TOF_OFFSET_MM,
                OBS_TRIG_MM, (int)OBS_SIDE, OBS_OUT_MM, OBS_PASS_MM);
  if (runTraceLen > 0) Serial.printf("LastRun: %s\n", runTrace);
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

  if      (strcmp(cmd, "go") == 0)       startRun();
  else if (strcmp(cmd, "calib") == 0)    calibrateSensors();
  else if (strcmp(cmd, "dump") == 0)     dumpLogCSV();
  else if (strcmp(cmd, "status") == 0)   printStatus();
  else if (strcmp(cmd, "save") == 0)     saveConfigToNVS();
  else if (strcmp(cmd, "mode1") == 0)    applyProfile(0, true);
  else if (strcmp(cmd, "mode2") == 0)    applyProfile(1, true);
  else if (strcmp(cmd, "mode3") == 0)    applyProfile(2, true);
  else if (strcmp(cmd, "mode4") == 0)    applyProfile(3, true);
  else if (strncmp(cmd, "cp=", 3) == 0)  { startCheckpoint = (uint8_t)constrain(atoi(cmd + 3), 0, 2); saveConfigToNVS(); Serial.printf(">>> CP=%s\n", cpName(startCheckpoint)); }
  else if (strcmp(cmd, "route=A") == 0 || strcmp(cmd, "route=a") == 0) { USE_HONEYCOMB_ROUTE_A = true;  computeBackwardBrakeProfile(); saveConfigToNVS(); }
  else if (strcmp(cmd, "route=B") == 0 || strcmp(cmd, "route=b") == 0) { USE_HONEYCOMB_ROUTE_A = false; computeBackwardBrakeProfile(); saveConfigToNVS(); }
  else if (strcmp(cmd, "ir") == 0)  { debugSensorMode = !debugSensorMode; debugEncoderMode = false; }
  else if (strcmp(cmd, "enc") == 0) { debugEncoderMode = !debugEncoderMode; debugSensorMode = false; resetEncoders(); prevTickL = prevTickR = 0; headingDeg = 0; }
  else if (strncmp(cmd, "scale=", 6) == 0)   { MAP_SCALE = constrain((float)atof(cmd + 6), 0.50f, 1.20f); computeBackwardBrakeProfile(); Serial.printf("scale=%.2f\n", MAP_SCALE); }
  else if (strncmp(cmd, "sensx=", 6) == 0)   { SENSOR_OFFSET_MM = constrain((float)atof(cmd + 6), 20.0f, 300.0f); Serial.printf("sensx=%.1f\n", SENSOR_OFFSET_MM); }
  else if (strncmp(cmd, "arc=", 4) == 0)     { CURVED_BAR_ARC_MM = constrain((float)atof(cmd + 4), 0.0f, 45.0f); Serial.printf("arc=%.1f\n", CURVED_BAR_ARC_MM); }
  else if (strncmp(cmd, "coast=", 6) == 0)   { CHAIN_COAST_MM = constrain((float)atof(cmd + 6), 0.0f, 40.0f); Serial.printf("coast=%.1f\n", CHAIN_COAST_MM); }
  else if (strncmp(cmd, "sstop=", 6) == 0)   { S_STOP_FINISH_MM = constrain((float)atof(cmd + 6), 50.0f, 400.0f); Serial.printf("sstop=%.0f\n", S_STOP_FINISH_MM); }
  else if (strncmp(cmd, "kp=", 3) == 0)      { kp = profiles[currentMode].kp = constrain((float)atof(cmd + 3), 0.0f, 200.0f); }
  else if (strncmp(cmd, "kd=", 3) == 0)      { kd = profiles[currentMode].kd = constrain((float)atof(cmd + 3), 0.0f, 200.0f); }
  else if (strncmp(cmd, "kff=", 4) == 0)     { kff = profiles[currentMode].kff = constrain((float)atof(cmd + 4), 0.0f, 400.0f); }
  else if (strncmp(cmd, "maxv=", 5) == 0)    { MAX_SPEED_MMS = constrain((float)atof(cmd + 5), 400.0f, 3500.0f); }
  else if (strncmp(cmd, "piv=", 4) == 0)     { PWM_PIVOT_MIN = constrain(atoi(cmd + 4), 25, 110); }
  else if (strncmp(cmd, "obsd=", 5) == 0)    { OBS_TRIG_MM = constrain(atoi(cmd + 5), 60, 600); saveConfigToNVS(); }
  else if (strncmp(cmd, "obsside=", 8) == 0) { OBS_SIDE = (atoi(cmd + 8) < 0) ? -1 : 1; saveConfigToNVS(); }
  else if (strncmp(cmd, "obsout=", 7) == 0)  { OBS_OUT_MM = constrain((float)atof(cmd + 7), 100.0f, 450.0f); }
  else if (strncmp(cmd, "obspass=", 8) == 0) { OBS_PASS_MM = constrain((float)atof(cmd + 8), 100.0f, 600.0f); }
  else if (strncmp(cmd, "tofoff=", 7) == 0)  { TOF_OFFSET_MM = constrain(atoi(cmd + 7), -100, 100); saveConfigToNVS(); }
  else Serial.println("CLI: go|stop|calib|dump|status|save|mode1..4|cp=0..2|route=A/B|scale=|sensx=|arc=|coast=|sstop=|kp=|kd=|kff=|obsd=|obsside=|obsout=|obspass=|tofoff=|ir|enc");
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
      bool changedCP = false;
      while (digitalRead(BTN_MODE) == LOW) {
        if (millis() - tPress >= 1000) {
          changedCP = true;
          startCheckpoint = (startCheckpoint + 1) % 3;
          saveConfigToNVS();
          char l1[24]; snprintf(l1, sizeof(l1), "-> CP: %s", cpName(startCheckpoint));
          oledShowBanner("CHECKPOINT MODE", l1, "Saved to NVS");
          lastOledMs = millis() + 900UL;
          blinkLed(startCheckpoint + 1, 80);
          while (digitalRead(BTN_MODE) == LOW) delay(10);
          break;
        }
        delay(10);
      }
      if (!changedCP) applyProfile(currentMode + 1, true);
    }
  }
}

// ================= 13. SETUP & LOOP 200 HZ =================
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

  Serial.println("\n=== HUST FINAL 2026 V2.0 READY ===");
  loadConfigFromNVS();
  initI2CPeripherals();
  oledShowBanner("HRC 2026 FINAL", "Firmware V2.0", tofOk ? "VL53L0X: OK" : "VL53L0X: ERR");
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
      oledUpdateIdle(readLineSensors(Z_LINE, 0.0f));
    }
    if ((debugSensorMode || debugEncoderMode) && (millis() - lastDebugMs >= 200)) {
      lastDebugMs = millis();
      if (debugSensorMode) {
        SensorResult dbg = readLineSensors(Z_LINE, 0.0f);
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

  // 1. Odometry (VÁ LỖI: Khi né vật cản chỉ cộng hình chiếu cos(dHead) dọc theo line gốc!)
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
    if (obsStage == 3 || obsStage == 5 || obsStage == 7) {
      float proj = dsMM * cosf((headingDeg - obsBaseHead) / RAD_TO_DEG_F);
      totalDistMM = max(0.0f, totalDistMM + proj);
    } else {
      totalDistMM = max(0.0f, totalDistMM + dsMM);
    }
  }

  velL_filt = VEL_EMA_ALPHA * (dsL / dt) + (1.0f - VEL_EMA_ALPHA) * velL_filt;
  velR_filt = VEL_EMA_ALPHA * (dsR / dt) + (1.0f - VEL_EMA_ALPHA) * velR_filt;
  float vCenter = 0.5f * (velL_filt + velR_filt);
  postTurnT = min(1.0f, postTurnT + dt);

  pollVL53L0X();

  // 2. Speed Planner & Đọc IR
  float vRefMMS = 900.0f, mapKappa = 0.0f;
  ZoneType zType = Z_LINE;
  float ms = MAP_SCALE;
  float rShift = (USE_HONEYCOMB_ROUTE_A ? 0.0f : 231.0f) * ms;
  float sSensor = totalDistMM + SENSOR_OFFSET_MM;

  if (ENABLE_SPEED_PLANNER) queryPlan(totalDistMM, vRefMMS, mapKappa, zType);

  if (!inCompaLeg) {
    uint8_t idxBump1 = USE_HONEYCOMB_ROUTE_A ? 12 : 8;
    uint8_t idxBump2 = USE_HONEYCOMB_ROUTE_A ? 14 : 10;
    if ((jncIdx == idxBump1 && sSensor >= (11520.0f * ms + rShift)) ||
        (jncIdx == idxBump2 && sSensor >= (12680.0f * ms + rShift))) {
      zType = Z_BUMP;
      vRefMMS = min(vRefMMS, 780.0f * min(speedScale, 1.08f));
    }
    if (missedRecovery) vRefMMS = min(vRefMMS, 760.0f);

    // LỐI TẮT CÓ THƯỞNG (VL53L0X cách đầu line ~80mm -> 360mm ≈ cách đầu line 280mm): thấy hộp thưởng -> TĂNG TỐC TÔNG ĐỔ!
    bool inShortcutPush = (zType == Z_SHORTCUT) || (sSensor >= (8550.0f * ms + rShift) && sSensor <= (10200.0f * ms + rShift));
    if (ENABLE_VL53L0X && tofOk && inShortcutPush && forcedDir == 0 && tofValid && tofDistMM < 360) {
      vRefMMS = max(vRefMMS, 1280.0f * speedScale);
    }
  } else {
    // NHÁNH COMPA: giảm tốc sớm từ 420mm khi thấy khối lập phương trong vùng Z_COMPA_OBS
    if (ENABLE_VL53L0X && tofOk && zType == Z_COMPA_OBS && !compaCubeAvoided &&
        obsStage == 0 && turnStage == 0 && millis() >= obsCooldownUntilMs &&
        tofValid && tofDistMM <= (uint16_t)(OBS_TRIG_MM + 160)) {
      vRefMMS = min(vRefMMS, 380.0f);
    }
  }

  const bool isMaxMode = (currentMode == 3);
  const float effAccel = isMaxMode ? 6200.0f : A_ACCEL_MMSS;
  const float effCoast = isMaxMode ? (CHAIN_COAST_MM + 4.0f) : CHAIN_COAST_MM;

  float vAccelCap = vCmdPrev + effAccel * dt;
  if (vRefMMS > vAccelCap) vRefMMS = vAccelCap;
  vCmdPrev = vRefMMS;

  SensorResult sr = readLineSensors(zType, fabsf(dsMM));

  // 2a. BẢO VỆ AN TOÀN: tự dừng nếu văng ra nền tối / nhấc xe (7-8 mắt đen > 0.35s) hoặc mất line quá thời gian
  if (obsStage == 0 && !finishBraking && totalDistMM > 80.0f) {
    unsigned long nowMs = millis();
    bool offMat = (!invertedMode) && (sr.activeCount >= 7);
    if (offMat) {
      if (offMatSinceMs == 0) offMatSinceMs = nowMs;
      else if (nowMs - offMatSinceMs >= OFF_MAT_STOP_MS) {
        maybePushLog(nowMs - runStartMs, totalDistMM, sr, 0.0f, velL_filt, velR_filt, headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
        stopRobot("OFF MAT!");
        Serial.printf(">>> OFF MAT STOP! s=%.0fmm act=%u\n", totalDistMM, sr.activeCount);
        return;
      }
    } else offMatSinceMs = 0;

    bool hasValidLine = sr.hasLine && sr.activeCount >= 1 && sr.activeCount <= 6;
    if (!hasValidLine) {
      if (noLineSinceMs == 0) noLineSinceMs = nowMs;
      unsigned long limMs = (turnStage != 0) ? CHAIN_LOST_STOP_MS : LOST_STOP_MS;
      if (nowMs - noLineSinceMs >= limMs) {
        maybePushLog(nowMs - runStartMs, totalDistMM, sr, 0.0f, velL_filt, velR_filt, headingDeg, 0, 0, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
        stopRobot("NO LINE!");
        Serial.printf(">>> NO LINE STOP (%lums)! s=%.0fmm j=%u\n", nowMs - noLineSinceMs, totalDistMM, jncIdx);
        return;
      }
    } else noLineSinceMs = 0;
  } else {
    noLineSinceMs = 0; offMatSinceMs = 0;
  }

  // Cập nhật góc chạy thẳng sạch (bám nhanh 0.70/0.30 & chống trễ sau cua)
  if (turnStage == 0 && obsStage == 0 && sr.hasLine && sr.activeCount <= 3 &&
      fabsf(sr.error) < 1.2f && !sr.invTransition && postTurnT >= 0.12f) {
    if (fabsf(headingDeg - cleanHeadDeg) > 12.0f) cleanHeadDeg = headingDeg;
    else cleanHeadDeg = 0.70f * cleanHeadDeg + 0.30f * headingDeg;
  }

  // 2b. NÉ KHỐI LẬP PHƯƠNG (CHỈ KÍCH HOẠT TRONG Z_COMPA_OBS CỦA CP_COMPA!)
  if (inCompaLeg && ENABLE_VL53L0X && tofOk && zType == Z_COMPA_OBS && !compaCubeAvoided &&
      turnStage == 0 && obsStage == 0 && millis() >= obsCooldownUntilMs && tofNearCnt >= 2) {
    obsStage = 1; obsStageT = 0.0f; obsBaseHead = headingDeg; obsStartMM = totalDistMM;
    resetWheelPI();
    appendRunTrace("CUBE@%.0f(d%u) ", totalDistMM, (unsigned)tofDistMM);
    Serial.printf(">>> COMPA CUBE %u mm @ %.0f mm -> AVOID %s!\n",
                  (unsigned)tofDistMM, totalDistMM, OBS_SIDE > 0 ? "RIGHT" : "LEFT");
  }

  if (obsStage != 0) {
    obsStageT += dt;
    int cmdL = 0, cmdR = 0;
    if (obsStage == 1) {
      cmdL = (vCenter > 220.0f && obsStageT < 0.055f) ? -50 : 0;
      cmdR = cmdL;
      if ((obsStageT >= 0.045f && fabsf(vCenter) < 45.0f) || obsStageT >= 0.14f) {
        obsStage = 2; obsStageT = 0.0f;
      }
    } else if (obsStage == 2) {
      float tgt = obsBaseHead - (float)OBS_SIDE * 55.0f;
      float rem = (float)OBS_SIDE * (headingDeg - tgt);
      if (rem <= 4.0f || obsStageT > 1.4f) { obsStage = 3; obsStageT = 0.0f; obsStartMM = totalDistMM; }
      else { int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * rem), PWM_PIVOT_MIN, 130); cmdL = OBS_SIDE * pv; cmdR = -OBS_SIDE * pv; }
    } else if (obsStage == 3) {
      float tgt = obsBaseHead - (float)OBS_SIDE * 55.0f;
      float outProj = OBS_OUT_MM * cosf(55.0f / RAD_TO_DEG_F);
      if ((totalDistMM - obsStartMM) >= outProj || obsStageT > 2.0f) { obsStage = 4; obsStageT = 0.0f; }
      else { int h = (int)(HEAD_HOLD_KP * (headingDeg - tgt)); cmdL = constrain(105 + h, -maxSpeed, maxSpeed); cmdR = constrain(105 - h, -maxSpeed, maxSpeed); }
    } else if (obsStage == 4) {
      float rem = (float)(-OBS_SIDE) * (headingDeg - obsBaseHead);
      if (rem <= 4.0f || obsStageT > 1.4f) { obsStage = 5; obsStageT = 0.0f; obsStartMM = totalDistMM; }
      else { int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * rem), PWM_PIVOT_MIN, 130); cmdL = -OBS_SIDE * pv; cmdR = OBS_SIDE * pv; }
    } else if (obsStage == 5) {
      if ((totalDistMM - obsStartMM) >= OBS_PASS_MM || obsStageT > 2.5f) { obsStage = 6; obsStageT = 0.0f; }
      else { int h = (int)(HEAD_HOLD_KP * (headingDeg - obsBaseHead)); cmdL = constrain(110 + h, -maxSpeed, maxSpeed); cmdR = constrain(110 - h, -maxSpeed, maxSpeed); }
    } else if (obsStage == 6) {
      float tgt = obsBaseHead + (float)OBS_SIDE * 45.0f;
      float rem = (float)(-OBS_SIDE) * (headingDeg - tgt);
      if (rem <= 4.0f || obsStageT > 1.4f) { obsStage = 7; obsStageT = 0.0f; obsStartMM = totalDistMM; }
      else { int pv = constrain(PWM_PIVOT_MIN + (int)(0.9f * rem), PWM_PIVOT_MIN, 130); cmdL = -OBS_SIDE * pv; cmdR = OBS_SIDE * pv; }
    } else if (obsStage == 7) {
      float tgt = obsBaseHead + (float)OBS_SIDE * 45.0f;
      float adv = totalDistMM - obsStartMM;
      if ((adv >= 35.0f && sr.hasLine && sr.activeCount >= 1) || adv >= (OBS_OUT_MM + 180.0f) || obsStageT > 2.5f) {
        obsStage = 8; obsStageT = 0.0f;
      } else { int h = (int)(HEAD_HOLD_KP * (headingDeg - tgt)); cmdL = constrain(95 + h, -maxSpeed, maxSpeed); cmdR = constrain(95 - h, -maxSpeed, maxSpeed); }
    } else if (obsStage == 8) {
      float rem = (float)OBS_SIDE * (headingDeg - obsBaseHead);
      bool aligned = (rem <= 5.0f) || (rem <= 26.0f && sr.hasLine && sr.activeCount <= 3 && fabsf(sr.error) < 1.3f);
      if (aligned || obsStageT > 1.4f) {
        obsStage = 0; obsStageT = 0.0f; compaCubeAvoided = true;
        turnBrakeT = 0.045f; postTurnT = 0.0f; cleanHeadDeg = headingDeg;
        lastError = sr.hasLine ? sr.error : 0.0f; dFiltered = 0.0f;
        wasLostLine = true; lostInit = false; lostStartMM = totalDistMM; lostStartMs = millis();
        vCmdPrev = 0.0f; tofNearCnt = 0; obsCooldownUntilMs = millis() + 2000UL;
        resetWheelPI(); setMotorRaw(0, 0);
        appendRunTrace("CUBEDONE@%.0f ", totalDistMM);
        return;
      } else { int pv = constrain(PWM_PIVOT_MIN + (int)(0.8f * max(0.0f, rem)), PWM_PIVOT_MIN, 120); cmdL = OBS_SIDE * pv; cmdR = -OBS_SIDE * pv; }
    }
    setMotorRaw(cmdL, cmdR); lastPwmL = cmdL; lastPwmR = cmdR;
    maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt, headingDeg, cmdL, cmdR, (uint8_t)zType, jncIdx, invertedMode, obsStage, finishBraking);
    return;
  }

  // 3. Phục hồi kẹt khi tông hộp thưởng Shortcut
  if (reverseUntilMs > 0) {
    if (millis() < reverseUntilMs) { setMotorRaw(-130, -130); return; }
    reverseUntilMs = 0; vCmdPrev = 0.0f; resetWheelPI();
  }
  if (!inCompaLeg && ENABLE_STALL_RECOVERY && zType == Z_SHORTCUT && forcedDir == 0) {
    if (vRefMMS > 500.0f && fabsf(vCenter) < 0.20f * vRefMMS) {
      if (stallStartMs == 0) stallStartMs = millis();
      else if (millis() - stallStartMs > 300) {
        stallStartMs = 0;
        if (++stallRetries <= 2) { reverseUntilMs = millis() + 240; resetWheelPI(); return; }
        stopRobot("STALL"); return;
      }
    } else stallStartMs = 0;
  } else stallStartMs = 0;

  // 4. Dừng Đích
  if (!inCompaLeg && ENABLE_FINISH_STOP && zType == Z_FINISH) {
    if (!finishBraking && !invertedMode && (sr.tJunction || sr.activeCount >= 5 || sSensor >= (15380.0f * ms + rShift))) {
      finishBraking = true; finishEntryMM = totalDistMM;
      finishArcCompMM = sr.tJunction ? CURVED_BAR_ARC_MM : 0.0f;
    }
    if (finishBraking) {
      float effStopMM = max(140.0f, min(S_STOP_FINISH_MM, max(185.0f, 300.0f * ms - 35.0f)) - finishArcCompMM);
      float sRem = effStopMM - (totalDistMM - finishEntryMM);
      if (sRem <= 8.0f) {
        stopRobot("FINISH!");
        Serial.printf(">>> FINISH! s=%.1f mm | t=%.2f s\n", totalDistMM, (millis() - runStartMs) * 0.001f);
        return;
      }
      vRefMMS = min(vRefMMS, sqrtf(2.0f * A_BRAKE_MMSS * sRem));
      vCmdPrev = vRefMMS;
    }
  }

  // 4b. Khóa đi thẳng qua ngã giao chéo p_split
  if (totalDistMM < straightLockUntilMM) {
    int baseSt = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), PWM_PIVOT_MIN, 185);
    int holdSt = (int)(HEAD_HOLD_KP * (headingDeg - straightLockHead));
    int stL = constrain(baseSt + holdSt, -maxSpeed, maxSpeed);
    int stR = constrain(baseSt - holdSt, -maxSpeed, maxSpeed);
    setMotorRaw(stL, stR);
    return;
  }

  // 4c. Phanh tắt đà sau xoay (45ms)
  if (turnBrakeT > 0.0f) {
    turnBrakeT -= dt; setMotorRaw(0, 0); lastPwmL = lastPwmR = 0;
    return;
  }

  // 5. Nhận diện nút giao theo bản đồ HUST 2026 (và bàn giao từ CP_COMPA sang HUST)
  const TurnEvent* activePlan = USE_HONEYCOMB_ROUTE_A ? PLAN_A : PLAN_B;
  uint8_t activePlanLen       = USE_HONEYCOMB_ROUTE_A ? LEN_PLAN_A : LEN_PLAN_B;
  uint8_t idxPsplitRet        = USE_HONEYCOMB_ROUTE_A ? 10 : 6;
  uint8_t idxCorner100        = USE_HONEYCOMB_ROUTE_A ? 11 : 7;
  uint8_t idxEndS             = USE_HONEYCOMB_ROUTE_A ? 12 : 8;
  uint8_t idxSU               = USE_HONEYCOMB_ROUTE_A ? 13 : 9;
  uint8_t idxHIn              = USE_HONEYCOMB_ROUTE_A ? 14 : 10;

  if (inCompaLeg && forcedDir == 0) {
    // Chờ chạm góc cuối chữ S sau khi qua thân chữ T (~3290mm) -> neo về tọa độ HUST chuẩn và chạy tiếp PLAN_A/B!
    if (sSensor >= 3600.0f * ms && sSensor <= 4700.0f * ms && (sr.leftBranch || sr.tJunction)) {
      const TurnEvent &ev = activePlan[idxEndS];
      float compaSensOff = max(20.0f, SENSOR_OFFSET_MM - CURVED_BAR_ARC_MM);
      inCompaLeg = false;
      appendRunTrace("CHUST@%.0f ", totalDistMM);
      totalDistMM = max(0.0f, (12120.0f * ms + rShift) - compaSensOff);
      jncIdx = idxEndS + 1;
      absRefHead = cleanHeadDeg;
      forcedDir = ev.dir; forcedDeg = ev.deg;
      forcedPureEnc = true; forcedUseAbs = true;
      forcedTargetHead = absRefHead + ev.absDeg;
      advHoldHead = cleanHeadDeg; forcedChainExitS = -1.0f;
      forcedAdvMM = max(18.0f, compaSensOff - 22.0f - effCoast);
      turnStage = 1; turnStageT = 0.0f; turnStartMM = totalDistMM; turnStartHead = headingDeg;
    }
  } else if (!inCompaLeg && forcedDir == 0 && jncIdx < activePlanLen) {
    const TurnEvent &ev = activePlan[jncIdx];
    float sExp = ev.sExpect * ms;
    float sTol = max(55.0f, ev.tol * ms);

    if (ev.chainAdvMM > 0.0f) {
      if (missedRecovery || sSensor > sExp + sTol + 250.0f) { jncIdx++; jncConfirmCnt = 0; }
      else {
        bool isLastInChain = (jncIdx + 1 >= activePlanLen) || (activePlan[jncIdx + 1].chainAdvMM <= 0.0f);
        forcedDir        = ev.dir;
        forcedDeg        = ev.deg;
        forcedAdvMM      = max(20.0f, ev.chainAdvMM * ms - effCoast);
        forcedPureEnc    = ((ev.flags & TF_PURE_ENC) != 0);
        forcedUseAbs     = ((ev.flags & TF_ABS_HEAD) != 0);
        advHoldHead      = forcedUseAbs ? forcedTargetHead : headingDeg;
        forcedTargetHead = absRefHead + ev.absDeg;
        forcedChainExitS = isLastInChain ? sExp : -1.0f;
        turnStage = 1; turnStageT = 0.0f; turnStartMM = totalDistMM; turnStartHead = headingDeg;
        jncIdx++;
      }
    } else if (sSensor > sExp + sTol) {
      appendRunTrace("M%u@%.0f ", jncIdx, totalDistMM);
      jncIdx++; missedRecovery = true; jncConfirmCnt = 0;
    } else {
      bool zoneOk = (zType == ev.zone) || (jncIdx == 0 && zType == Z_LINE)
                 || (jncIdx == idxPsplitRet && zType == Z_CURVED_GAP)
                 || (jncIdx == idxEndS && zType == Z_HUST)
                 || (jncIdx == idxSU && zType == Z_BUMP)
                 || (jncIdx == idxHIn && zType == Z_HUST);

      if (fabsf(sSensor - sExp) <= sTol && !invertedMode && zoneOk) {
        bool trig = false;
        uint8_t reqSamples = 2;

        if (jncIdx == 0) {
          // Chặn kích nhầm J0 (Tổ ong) ngay sau cua R125 thứ 2: chỉ kích từ 3550*ms trở đi khi gặp vạch ngang T (>=4 mắt)!
          trig = (sSensor >= 3550.0f * ms) && (sr.tJunction || sr.activeCount >= 4);
          reqSamples = sr.tJunction ? 1 : 2;
        } else if (ev.zone == Z_HONEYCOMB) {
          trig = sr.tJunction || sr.leftBranch || sr.rightBranch;
          if (sr.tJunction) reqSamples = 1;
        } else if (jncIdx == idxPsplitRet) {
          trig = sr.leftEdge && (sr.tJunction || sr.leftBranch || sr.ySplit || sr.activeCount >= 3);
          reqSamples = 1;
        } else if (ev.dir == 0) {
          trig = sr.leftBranch || sr.rightBranch || sr.tJunction || sr.ySplit || (sr.activeCount >= 3);
          reqSamples = 1;
        } else if (jncIdx == idxCorner100) {
          trig = sr.leftBranch || sr.tJunction || (sr.leftEdge && sr.activeCount >= 2) || (!sr.hasLine && sSensor >= (10080.0f * ms + rShift));
          reqSamples = 1;
        } else if (jncIdx == idxEndS) {
          trig = (sSensor >= (12000.0f * ms + rShift)) && (sr.leftBranch || sr.tJunction);
          reqSamples = 1;
        } else if (jncIdx == idxSU) {
          bool brRight = sr.rightBranch || sr.tJunction || (sr.rightEdge && sr.activeCount >= 3);
          bool lostEnd = (!sr.hasLine) && (sSensor >= (12610.0f * ms + rShift));
          trig = ((sSensor >= (12520.0f * ms + rShift)) && brRight) || lostEnd;
          reqSamples = brRight ? 1 : 3;
        } else if (jncIdx == idxHIn) {
          // VÁ RỦI RO 4: chống kích sớm do nảy gờ giảm tốc đáy U -> đòi 5 mẫu (25ms) mất line HOẶC nhánh phải
          bool rightCornerH = sr.rightBranch || sr.tJunction;
          trig = (sSensor >= (13060.0f * ms + rShift)) && (!sr.hasLine || rightCornerH);
          reqSamples = rightCornerH ? 2 : 5;
        } else {
          bool dirBr = (ev.dir < 0) ? sr.leftBranch : sr.rightBranch;
          trig = dirBr || sr.tJunction || (!sr.hasLine && sSensor >= sExp - 45.0f * ms);
          reqSamples = sr.tJunction ? 1 : 2;
        }

        if (trig) {
          if (++jncConfirmCnt >= reqSamples) {
            jncConfirmCnt = 0;
            uint8_t curIdx = jncIdx;
            float anchorS = sExp;
            if      (curIdx == idxPsplitRet) anchorS = 9250.0f * ms + rShift;
            else if (curIdx == idxEndS)      anchorS = 12120.0f * ms + rShift;
            else if (curIdx == idxHIn)       anchorS = 13120.0f * ms + rShift;
            // Trên thanh cong, nếu kích bằng 2 mắt ngoài (T / nhánh trái-phải) thì điểm chạm thụt gần trục bánh hơn CURVED_BAR_ARC_MM
            bool trigByOuter = sr.tJunction || sr.leftBranch || sr.rightBranch;
            float trigSensOff = trigByOuter ? max(20.0f, SENSOR_OFFSET_MM - CURVED_BAR_ARC_MM) : SENSOR_OFFSET_MM;
            appendRunTrace("J%u@%.0f ", curIdx, totalDistMM);
            totalDistMM = max(0.0f, anchorS - trigSensOff);
            missedRecovery = false;
            jncIdx++;

            if (ev.dir == 0) {
              if (curIdx != idxPsplitRet) {
                straightLockUntilMM = totalDistMM + 155.0f * ms;
                straightLockHead = cleanHeadDeg;
              }
            } else {
              // VÁ RỦI RO 3: Dùng cleanHeadDeg làm mốc tuyệt đối chống nghiêng cả chuỗi
              if ((ev.flags & TF_ABS_START) != 0) absRefHead = cleanHeadDeg;
              forcedDir        = ev.dir;
              forcedDeg        = ev.deg;
              forcedPureEnc    = ((ev.flags & TF_PURE_ENC) != 0);
              forcedUseAbs     = ((ev.flags & TF_ABS_HEAD) != 0);
              forcedTargetHead = absRefHead + ev.absDeg;
              advHoldHead      = cleanHeadDeg;
              forcedChainExitS = -1.0f;
              // Trừ effCoast + bù độ cong thanh IR để trục bánh xe dừng chuẩn tâm góc trước khi xoay!
              forcedAdvMM = (curIdx == idxHIn)
                            ? max(15.0f, trigSensOff - (trigByOuter ? 30.0f : 45.0f) - effCoast)
                            : max(18.0f, trigSensOff - 22.0f - effCoast);
              turnStage = 1; turnStageT = 0.0f; turnStartMM = totalDistMM; turnStartHead = headingDeg;
            }
          }
        } else jncConfirmCnt = 0;
      }
    }
  }

  // 5b. Thực thi rẽ (1: tiến -> 15: phanh tắt đà -> 2: xoay -> 25: quét tìm line)
  if (turnStage != 0) {
    turnStageT += dt;
    int cmdL = 0, cmdR = 0;
    bool done = false;

    if (turnStage == 1) {
      if ((totalDistMM - turnStartMM) >= forcedAdvMM || turnStageT > 1.2f) { turnStage = 15; turnStageT = 0.0f; }
      else {
        // Mode 1..3: 76/85 PWM êm | Mode 4 (MAX): 115/128 PWM bứt tốc nhanh + phanh ngược nhẹ ở stage 15!
        int maxAdv = isMaxMode ? (forcedUseAbs ? 115 : 128) : (forcedUseAbs ? 76 : 85);
        int baseAdv = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), max(PWM_PIVOT_MIN, 58), maxAdv);
        int hold = constrain((int)(HEAD_HOLD_KP * (headingDeg - advHoldHead)), -45, 45);
        cmdL = baseAdv + hold; cmdR = baseAdv - hold;
      }
    }
    if (turnStage == 15) {
      if (isMaxMode && turnStageT < 0.022f && vCenter > 220.0f) { cmdL = -55; cmdR = -55; }
      float vLim = isMaxMode ? 95.0f : 60.0f;
      float tLim = isMaxMode ? 0.048f : 0.080f;
      if ((turnStageT >= 0.022f && fabsf(vCenter) < vLim) || turnStageT >= tLim) {
        turnStage = 2; turnStageT = 0.0f; turnStartHead = headingDeg;
      }
    }
    if (turnStage == 2) {
      float rotated = (float)forcedDir * (turnStartHead - headingDeg);
      float remaining = forcedUseAbs ? ((float)forcedDir * (headingDeg - forcedTargetHead)) : (forcedDeg - rotated);
      bool lineCaught = (!forcedPureEnc) && (rotated >= 0.72f * forcedDeg) && sr.hasLine &&
                        sr.activeCount >= 1 && sr.activeCount <= 3 && fabsf(sr.error) < 1.8f;
      float rotLead = isMaxMode ? 12.5f : 11.5f;
      if (lineCaught) done = true;
      // Mọi góc có TF_ABS_HEAD dừng sớm theo rotLead để bù trôi quán tính -> KHÔNG xoay thừa!
      else if ((forcedPureEnc || forcedUseAbs) && (remaining <= rotLead || turnStageT > 1.6f)) done = true;
      else if (!forcedPureEnc && !forcedUseAbs && (remaining <= 0.0f || turnStageT > 1.6f)) { turnStage = 25; turnStageT = 0.0f; }
      else {
        int maxPv   = isMaxMode ? 134 : 96;
        float kRem  = isMaxMode ? 0.85f : 0.50f;
        int pv = constrain(PWM_PIVOT_MIN + (int)(kRem * max(0.0f, remaining)), PWM_PIVOT_MIN, maxPv);
        cmdL = forcedDir * pv; cmdR = -forcedDir * pv;
      }
    }
    if (turnStage == 25 && !done) {
      bool caught = sr.hasLine && sr.activeCount >= 1 && sr.activeCount <= 3 && fabsf(sr.error) < 2.2f;
      if (caught || turnStageT > 1.05f) done = true;
      else {
        int8_t sw = (turnStageT < 0.35f) ? forcedDir : (int8_t)(-forcedDir);
        int swPv = PWM_PIVOT_MIN + (isMaxMode ? 14 : 0);
        cmdL = sw * swPv; cmdR = -sw * swPv;
      }
    }

    if (done) {
      int8_t prevDir = forcedDir;
      if (forcedChainExitS >= 0.0f) { totalDistMM = forcedChainExitS; forcedChainExitS = -1.0f; }
      forcedDir = 0; forcedPureEnc = forcedUseAbs = false;
      turnStage = 0; turnStageT = 0.0f; turnBrakeT = isMaxMode ? 0.022f : 0.040f; postTurnT = 0.0f;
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
    maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt, headingDeg, cmdL, cmdR, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
    return;
  }

  // 6. BÁM LINE PID + FEEDFORWARD + ENCODER PI
  int pwmL = 0, pwmR = 0;
  if (sr.hasLine) {
    lostStartMM = totalDistMM; lostStartMs = millis(); lostInit = false; lostSearchStartMs = 0;
    if (fabsf(sr.error) >= 0.85f) lastSharpDir = (sr.error > 0.0f) ? 1 : -1;
    else if (fabsf(sr.error) < 0.30f) lastSharpDir = 0;

    straightMM = (fabsf(sr.error) < 0.60f && !invertedMode) ? (straightMM + fabsf(dsMM)) : 0.0f;

    float rawD = 0.0f;
    if (wasLostLine) { lastError = sr.error; dFiltered = 0.0f; wasLostLine = false; }
    else { rawD = constrain((sr.error - lastError) * (0.005f / dt), -4.0f, 4.0f); lastError = sr.error; }
    dFiltered = ENABLE_CURVE_OPT ? (D_FILTER_ALPHA * rawD + (1.0f - D_FILTER_ALPHA) * dFiltered) : rawD;

    int floorPWM = finishBraking ? 0 : PWM_PIVOT_MIN;
    int effBase  = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), floorPWM, maxSpeed);
    if (postTurnT < (isMaxMode ? 0.16f : 0.30f)) effBase = min(effBase, isMaxMode ? 170 : 130);

    float activeKp = (straightMM > 150.0f && fabsf(mapKappa) < 0.1f) ? (kp * STRAIGHT_KP_SC) : kp;
    float uFF = 0.0f;
    if (ENABLE_FEEDFORWARD && fabsf(mapKappa) > 0.05f)
      uFF = FF_SIGN * kff * (mapKappa * (WHEEL_TRACK_MM * 0.0005f)) * ((float)effBase / 180.0f);

    float corr = 0.0f;
    if (sr.invTransition) { dFiltered = 0.0f; }
    else {
      corr = activeKp * sr.error + kd * dFiltered + uFF;
      float eAbs = fabsf(sr.error);
      if (eAbs > 2.0f) corr *= 1.0f + EDGE_BOOST_MAX * min(1.0f, (eAbs - 2.0f) / 1.5f);
    }

    int dynBase = effBase;
    if (!finishBraking) {
      float ratio = sr.invTransition ? 0.0f : min(1.0f, fabsf(sr.error) / 3.5f);
      int gearMin  = isMaxMode ? 62 : 52;
      int localMin = (zType == Z_GEAR) ? min(gearMin, effBase) : min(minDynBase, effBase);
      if (localMin == effBase) localMin = min(effBase, max(floorPWM, 40));
      dynBase = max(localMin, effBase - (int)(powf(ratio, CURVE_EXP) * max(0, effBase - localMin)));
    }

    int rawL = dynBase + (int)corr, rawR = dynBase - (int)corr;
    if (ENABLE_CURVE_OPT) {
      if (rawL > maxSpeed)      { rawR -= (rawL - maxSpeed); rawL = maxSpeed; }
      else if (rawR > maxSpeed) { rawL -= (rawR - maxSpeed); rawR = maxSpeed; }
    }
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
    // 7. Mất line & bắc cầu đoạn đứt cong R574 / phanh đích
    wasLostLine = true; straightMM = 0.0f; resetWheelPI();
    if (!lostInit) {
      lostInit = true; lostHeadDeg = headingDeg; lostErrSnap = lastError;
      lostDir = (lastSharpDir != 0) ? lastSharpDir : ((lastError >= 0.0f) ? 1 : -1);
    }
    unsigned long lostMs = millis() - lostStartMs;
    float lostDist = fabsf(totalDistMM - lostStartMM);
    bool gapZone = (zType == Z_CURVED_GAP || zType == Z_SHORTCUT || zType == Z_BUMP || zType == Z_FINISH);
    float centerLim = (zType == Z_CURVED_GAP || zType == Z_BUMP) ? 2.6f : 1.2f;
    bool wasCentered = finishBraking || (fabsf(lostErrSnap) < centerLim);

    unsigned long gapMs = finishBraking ? 1500UL : (gapZone ? 700UL : 180UL);
    float         gapMM = finishBraking ? 450.0f : (gapZone ? (450.0f * ms) : 70.0f);
    bool inGap = wasCentered && (lostMs < gapMs) && (lostDist < gapMM);

    if (!wasCentered && lostMs < LOST_HOLD_MS) {
      pwmL = lastPwmL; pwmR = lastPwmR; setMotorRaw(pwmL, pwmR);
    } else if (inGap) {
      if (finishBraking && vCenter > vRefMMS + 180.0f)      { pwmL = pwmR = -25; setMotorRaw(-25, -25); }
      else if (finishBraking && vCenter > vRefMMS + 50.0f)  { pwmL = pwmR = 0;   setMotorRaw(0, 0); }
      else {
        int baseG = constrain((int)((vRefMMS / MAX_SPEED_MMS) * 255.0f), finishBraking ? 0 : PWM_PIVOT_MIN, 150);
        float c = 0.0f;
        if (gapZone && fabsf(mapKappa) > 0.05f) {
          float cFF = FF_SIGN * (float)baseG * (mapKappa * (WHEEL_TRACK_MM * 0.0005f));
          float expHead = lostHeadDeg + (-FF_SIGN) * (mapKappa * 0.001f * lostDist) * RAD_TO_DEG_F;
          c = cFF + HEAD_HOLD_KP * (headingDeg - expHead);
        } else {
          float refH = (zType == Z_BUMP && fabsf(headingDeg - cleanHeadDeg) < 15.0f) ? cleanHeadDeg : lostHeadDeg;
          c = HEAD_HOLD_KP * (headingDeg - refH);
        }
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
  maybePushLog(millis() - runStartMs, totalDistMM, sr, vRefMMS, velL_filt, velR_filt, headingDeg, pwmL, pwmR, (uint8_t)zType, jncIdx, invertedMode, turnStage, finishBraking);
}
