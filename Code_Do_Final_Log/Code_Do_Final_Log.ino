// ==============================================================================
// Code Do Final LOG (Sa ban Chung ket Bang Sinh vien — Ban co doc/hoc log 2 luot)
// ESP32 1000 Hz Cascade PD-PI + Centripetal Velocity Profile
// Phan cung: TB6612FNG (STBY noi cung 3.3V), Canh cong 6+2 (100x70mm, pitch 12mm,
// Mat canh rong 84mm lui 18mm), Vo v2 OptB (ThanXe_v2_OptB_SW2026.step +
// NapXe_v2_OptB_Khit_SW2026.step, Hang truoc cach truc banh 106.6mm, VL53L0X +65mm),
// Encoder 4x (D=68mm, W=155.313mm, 408.3 PPR), I2C (SDA=GPIO23, SCL=GPIO15),
// BTN_START=GPIO13, BTN_MODE=GPIO12, LED=GPIO2.
// Lo trinh ngoai qua vong R218 (bo qua nhanh STOP) + VL53L0X ne Chuong ngai vat O30.
// ==============================================================================
// Variant metadata tags parsed by the Web Simulator .ino compiler
#define QUAL_19_12_MODE 1
#define FINAL_SV_BYPASS_ACTIVE 1
#define GENERIC_TRACK_MODE 0
#define MAZE_TURN_PREF 1
#define GENERIC_GAP_MAX_MM 95.0f
#define FINISH_STOP_ENABLED 1
#define FINISH_MIN_TRACK_DIST_MM 12000.0f
#define FINISH_BOX_LOST_MM 145.0f
#define BTN_START_HOLD_CALIB 1

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <driver/pcnt.h>
#include <esp_arduino_version.h>
#include <math.h>
#include <soc/gpio_reg.h>
#include <string.h>

// Bat cam bien vat can VL53L0X (Ban co doc/hoc log 2 luot)
#ifndef ENABLE_VL53L0X
#define ENABLE_VL53L0X 1
#endif
#define TRACK_MAP_LOG_ENABLED 1

// Da tat OLED SSD1306 (bo comment dong duoi neu sau nay thay man hinh moi)
// #define USE_OLED_SSD1306
#if defined(USE_OLED_SSD1306) || ENABLE_VL53L0X
#include <Wire.h>
#endif
#ifdef USE_OLED_SSD1306
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#endif
#if ENABLE_VL53L0X
#include <Adafruit_VL53L0X.h>
#endif

// ==============================================================================
// 1. PINOUT & MECHANICAL CONFIGURATION (1 = Xe thuc te HaiBui, 0 = Mach PCNT cu)
// ==============================================================================
#ifndef USE_REAL_ROBOT_PINOUT
#define USE_REAL_ROBOT_PINOUT 1
#endif

constexpr uint8_t SENSOR_PINS[8] = {36, 39, 34, 35, 32, 33, 25, 26};
#if USE_REAL_ROBOT_PINOUT
#define ACTIVE_ON_BLACK 0
#define ENABLE_BAT_ADC 0
#if ENABLE_BAT_ADC
#error \
    "PIN_BAT_ADC (GPIO27) xung dot voi PIN_PWMB (GPIO27) khi USE_REAL_ROBOT_PINOUT=1"
#endif
constexpr uint8_t PIN_AIN1 = 18;
constexpr uint8_t PIN_AIN2 = 21;
constexpr uint8_t PIN_PWMA = 14;
constexpr uint8_t PIN_BIN1 = 22;
constexpr uint8_t PIN_BIN2 = 19;
constexpr uint8_t PIN_PWMB = 27;
// STBY noi cung 3.3V tren phan cung HaiBui; TUYET DOI KHONG dung GPIO23 vi la I2C SDA
constexpr int8_t PIN_STBY = -1;
constexpr uint8_t PIN_ENC_L_A = 4;
constexpr uint8_t PIN_ENC_L_B = 5;
constexpr uint8_t PIN_ENC_R_A = 16;
constexpr uint8_t PIN_ENC_R_B = 17;
constexpr int8_t ENC_L_SIGN = -1;
constexpr int8_t ENC_R_SIGN = 1;
constexpr uint8_t PIN_BAT_ADC = 27;
constexpr uint8_t PIN_OLED_SDA = 23;
constexpr uint8_t PIN_OLED_SCL = 15;
constexpr uint8_t PIN_BTN_CALIB = 0; // Nut BOOT tren bo ESP32 (nut calib phu)
constexpr uint8_t PIN_BTN_START = 13;
constexpr uint8_t PIN_BTN_MODE = 12; // CANH BAO GPIO12/MTDI (strapping): KHONG
                                     // keo HIGH hoac giu nut khi bat nguon
constexpr int8_t PIN_LED = 2;
constexpr float WHEEL_DIAMETER_MM = 68.0f;
constexpr float ENCODER_PPR_4X = 408.3f;
#else
#define ACTIVE_ON_BLACK 1
#define ENABLE_BAT_ADC 1
constexpr uint8_t PIN_AIN1 = 12;
constexpr uint8_t PIN_AIN2 = 15;
constexpr uint8_t PIN_PWMA = 4;
constexpr uint8_t PIN_BIN1 = 23;
constexpr uint8_t PIN_BIN2 = 2;
constexpr uint8_t PIN_PWMB = 5;
constexpr int8_t PIN_STBY = -1;
constexpr uint8_t PIN_ENC_L_A = 16;
constexpr uint8_t PIN_ENC_L_B = 17;
constexpr uint8_t PIN_ENC_R_A = 18;
constexpr uint8_t PIN_ENC_R_B = 19;
constexpr int8_t ENC_L_SIGN = 1;
constexpr int8_t ENC_R_SIGN = 1;
constexpr uint8_t PIN_BAT_ADC = 27;
constexpr uint8_t PIN_OLED_SDA = 21;
constexpr uint8_t PIN_OLED_SCL = 22;
constexpr uint8_t PIN_BTN_CALIB = 0;
constexpr uint8_t PIN_BTN_START = 13;
constexpr uint8_t PIN_BTN_MODE = 14;
constexpr int8_t PIN_LED =
    -1; // GPIO2 trung PIN_BIN2 tren mach PCNT cu -> tat LED
constexpr float WHEEL_DIAMETER_MM = 65.0f;
constexpr float ENCODER_PPR_4X = 880.0f;
#endif

// Thong so co khi & hinh hoc mach 8 mat canh cong tren vo v2 OptB (ThanXe_v2_OptB_SW2026.step + NapXe_v2_OptB_Khit_SW2026.step)
constexpr float WHEEL_TRACK_MM = 155.313f;     // Khoang cach tam 2 banh xe thuc te
// Lo ga cam bien X=123.56mm (+100.56mm tu truc banh X=23.0) + 6mm den hang S1..S6 => 106.6mm
constexpr float SENSOR_BAR_LENGTH_MM = 106.6f; // Truc banh -> hang 6 mat truoc S1..S6
constexpr float PCB_WIDTH_MM = 100.0f;         // Phu bi ngang PCB canh cong
constexpr float PCB_LENGTH_MM = 70.0f;         // Phu bi doc PCB canh cong
constexpr float ARC_WIDTH_MM = 84.0f;          // Khoang cach tam eye0 <-> eye7 (2 x 42mm)
constexpr float ARC_CURVATURE_MM =
    18.0f; // Do lui doc truc cua eye0, eye7 so voi hang 6 mat truoc (eye1..6)
constexpr float MOUNT_HOLE_PITCH_MM = 20.0f;
constexpr float SENSOR_PITCH_MM = 12.0f; // Buoc mat hang ngang 6 mat truoc
constexpr float WING_EXIT_MASK_DIST_MM =
    ARC_CURVATURE_MM +
    18.0f; // 36 mm: bit eye0/eye7 sau khi hang truoc thoat dao mau
constexpr float WING_CROSS_MASK_DIST_MM =
    ARC_CURVATURE_MM +
    28.0f; // 46 mm: bit eye0/eye7 sau khi hang truoc qua vach ngang
constexpr float MM_PER_PULSE_4X =
    (3.141592653589793f * WHEEL_DIAMETER_MM) / ENCODER_PPR_4X;

constexpr uint32_t CONTROL_FREQ_HZ = 1000;
constexpr float CONTROL_DT_SEC = 1.0f / (float)CONTROL_FREQ_HZ;
constexpr uint32_t UI_FREQ_HZ = 20;
constexpr uint32_t UI_DT_MS = 1000 / UI_FREQ_HZ;

constexpr uint32_t PWM_FREQ_HZ = 5000;
constexpr uint8_t PWM_RES_BITS = 10;
constexpr int32_t PWM_MAX_DUTY = 1023;
constexpr uint8_t LEDC_CH_LEFT = 0;
constexpr uint8_t LEDC_CH_RIGHT = 1;
constexpr float PWM_SLEW_RATE_MAX = 7500.0f;

// 6 mat giua thang hang buoc 12mm (trong so buoc 1000), 2 mat canh ngoai
// eye0/eye7 cach tam 42mm & lui 18mm -> bu canh tay don 106.6/88.6 => +/-4210
constexpr int32_t SENSOR_WEIGHTS[8] = {-4210, -2500, -1500, -500,
                                       500,   1500,  2500,  4210};
constexpr uint16_t SENSOR_NOISE_TH = 80;
constexpr uint32_t LINE_DETECT_SUM_TH = 180;
constexpr float LINE_LOSS_GAIN = 1.20f;

constexpr float CROSSING_BLANK_DIST_MM = 26.0f;
constexpr float CROSS_TAIL_HOLD_MM = 75.0f;
constexpr float OVERSHOOT_DAMP_DIST_MM = 65.0f;
constexpr float EMERGENCY_STOP_DIST_MM = 500.0f;
// Tren Ck-sinh-vien.pdf, go giam toc thu 5 (250x18 mm) cach mep Finish 397 mm -> ha nguong tu 750 xuong 280 mm
constexpr float FINISH_STRAIGHT_MIN_MM = 280.0f;
constexpr float POST_INV_GEAR_DIST_MM = 6200.0f;
constexpr float HEX_ZONE_ENTER_INV_MM = 1900.0f;
constexpr float HEX_ZONE_EXIT_INV_MM = 3680.0f;
constexpr float GEAR_ZONE_ENTER_INV_MM = 4230.0f;
constexpr float GEAR_ZONE_EXIT_INV_MM = 7000.0f;
constexpr float JUNCTION_BRAKE_DIST_MM = 120.0f;
constexpr float POST_LOOP_HUST_MIN_MM = 3000.0f;
constexpr float HUST_V2_CORNER_CAP_MPS = 0.54f; // v2 OptB (L=106.6mm) corner cap inside HUST
constexpr float HUST_TURN_ARM_GAP_MM = 4300.0f;
constexpr float HUST_TURN_SLOW_GAP_MM = 4150.0f;
constexpr float HUST_TURN_ABORT_GAP_MM = 6000.0f;
constexpr float HUST_POST_T_REZERO_MM = 350.0f;
constexpr float HUST_POST_T_SLOW_MM = 680.0f;
constexpr float HUST_POST_T_ARM_MM = 780.0f;
constexpr float HUST_POST_T_EXPIRE_MM = 1500.0f;
constexpr float HUST_TOP_STRAIGHT_MAX_RAD = 45.0f * (3.141592653589793f / 180.0f);
constexpr float HUST_IDLE_STRAIGHT_WIN_MM = 40.0f;
constexpr float HUST_IDLE_STRAIGHT_WIN_RAD = 6.0f * (3.141592653589793f / 180.0f);
constexpr float HUST_IDLE_PRE_STRAIGHT_MM = 160.0f;
constexpr float HUST_IDLE_DIRECT_STRAIGHT_MM = 900.0f;
constexpr float HUST_IDLE_FORK_CLEAR_MM = 350.0f;
constexpr float HUST_TURN_ARC_VBASE = 0.34f;
constexpr float HUST_TURN_ARC_VDIFF = 0.27f; // R ~= 98mm compensating lag for L=106.6mm
constexpr float HUST_FAST_TURN_VL = -0.22f;
constexpr float HUST_FAST_TURN_VR = 0.34f;
constexpr float HUST_TURN_MIN_RAD = 68.0f * (3.141592653589793f / 180.0f);
constexpr float HUST_TURN_MAX_RAD = 90.0f * (3.141592653589793f / 180.0f);
constexpr float HUST_TURN_MAX_DIST_MM = 320.0f;
constexpr float HUST_DESC_APPROACH_MM = 320.0f;
constexpr float HUST_DESC_TURN_RAD = 45.0f * (3.141592653589793f / 180.0f);
constexpr float HUST_BOT_ARCH_SLOW_MM = 400.0f;
constexpr float HUST_BOT_FORCED_RIGHT_MM = 540.0f;
constexpr float HUST_BOT_RIGHT_LEG_MIN_MM = 500.0f;
constexpr float HUST_BOT_LEFT_LEG_MIN_MM = 850.0f;
constexpr float HUST_BOT_EXIT_CLEAR_MM = 440.0f;
constexpr float HUST_BOT_EXIT_FORCE_MM = 700.0f;
constexpr float HUST_BOT_RIGHT_LEG_RAD = 45.0f * (3.141592653589793f / 180.0f);
constexpr float HUST_BOT_LEFT_LEG_DELTA_RAD = 125.0f * (3.141592653589793f / 180.0f);
constexpr float HUST_BOT_STUB_DELTA_RAD = 40.0f * (3.141592653589793f / 180.0f);
constexpr float HUST_BOT_EXIT_DELTA_RAD = 55.0f * (3.141592653589793f / 180.0f);
constexpr float MAZE_WING_VBASE_CAP = 0.24f;
constexpr float MAZE_WING_REV_ALLOW = 0.38f;

// Tham so cam bien vat can VL53L0X (CJVL53L0X V2) ne vat can thuan cam bien (khong nho map)
constexpr uint8_t TOF_I2C_ADDR = 0x29;
constexpr int16_t TOF_OFFSET_MM = -20;
constexpr uint16_t TOF_MIN_VALID_MM = 20;
constexpr uint16_t TOF_MAX_VALID_MM = 1800;
constexpr uint16_t TOF_INVALID_DIST_MM = 2000;
constexpr uint16_t TOF_AVOID_TRIG_MM = 400;
constexpr uint8_t TOF_AVOID_DEBOUNCE = 4;
constexpr float TOF_STARTUP_ARM_DIST_MM = 250.0f;
constexpr uint32_t TOF_AVOID_HOLD_MS = 250UL;
constexpr uint32_t TOF_TIMING_BUDGET_US = 20000UL;
constexpr uint32_t TOF_POLL_PERIOD_MS = 25UL;
constexpr uint32_t TOF_TASK_DELAY_MS = 10UL;
constexpr uint32_t TOF_STALE_TIMEOUT_MS = 500UL;
constexpr uint16_t TOF_BOOT_FOV_WARN_MM = 380;
constexpr float TOF_DISARM_KAPPA_MAX = 1.8f;
// Perfboard nap tren lo nap v2 (X=23..81mm) -> mep truoc VL53L0X ~65mm truoc truc banh
constexpr float TOF_MOUNT_FWD_MM = 65.0f;
constexpr float OBS_RADIUS_MM = 15.0f;
// Quy dao ne ben PHAI (ra vung trong X > 3600, tranh nhanh STOP ben trai)
constexpr int8_t BYPASS_SIDE_DIR = 1; // +1 = re phai (delta_theta am)
constexpr float BYPASS_MIN_TRIG_MM = 120.0f;
constexpr float BYPASS_CLOSE_TRIG_MM = 300.0f;
constexpr float BYPASS_CLOSE_VBASE_MIN = 0.18f;
constexpr float BYPASS_CLOSE_TURN_DIFF = 0.34f;
constexpr float BYPASS_ANGLE_RAD = 42.0f * (3.141592653589793f / 180.0f);
constexpr float BYPASS_REJOIN_ANGLE_RAD = 38.0f * (3.141592653589793f / 180.0f);
constexpr float BYPASS_EARLY_REJOIN_RAD = 15.0f * (3.141592653589793f / 180.0f);
constexpr float BYPASS_LATERAL_MM = 155.0f;
constexpr float BYPASS_PASS_MARGIN_MM = 85.0f;
constexpr float BYPASS_SEEK_MIN_MM = 15.0f;
constexpr float BYPASS_SEEK_CURVE_START_MM = 180.0f;
constexpr float BYPASS_SEEK_CURVE_DIFF = 0.14f;
constexpr float BYPASS_SEEK_MAX_MM = 550.0f;
constexpr float BYPASS_REARM_DIST_MM = 600.0f;
constexpr float BYPASS_SPEED_MPS = 0.44f;
constexpr float BYPASS_SEEK_SPEED_SCALE = 0.90f;
constexpr float BYPASS_TURN_DIFF_MPS = 0.28f;
constexpr float BYPASS_SLEW_RATE = 24000.0f;

// Tuned Cascade Parameters calibrated for real 1.65 m/s robot @ 12V (3S LiPo)
constexpr float DEFAULT_KP_BASE = 0.00024f;
constexpr float DEFAULT_KP_NONLIN = 0.000012f;
constexpr float DEFAULT_KD_LINE = 0.000020f;
constexpr float DEFAULT_ALPHA_EMA_D = 0.12f;

constexpr float DEFAULT_V_MAX = 0.85f;
constexpr float DEFAULT_V_MIN = 0.34f;
constexpr float DEFAULT_K_CURVE_SPD = 0.00020f;
constexpr float DEFAULT_K_RATE_SPD = 0.00004f;
constexpr float V_CORNER_MAX = 0.44f;
constexpr float V_PIVOT_BASE = 0.14f;
constexpr float V_PIVOT_DIFF = 0.52f;

constexpr float DEFAULT_KP_MOTOR = 260.0f;
constexpr float DEFAULT_KI_MOTOR = 220.0f;
constexpr float MOTOR_INTEGRAL_LIMIT = 180.0f;

constexpr float MOTOR_DEADZONE_PWM = 120.0f;
constexpr uint16_t CALIB_MIN_SPAN = 500;
constexpr int16_t CALIB_SPIN_PWM = 380;
constexpr float CALIB_SLEW_RATE = 8000.0f;
constexpr float CALIB_TARGET_SWEEP_RAD = 1.00f;
constexpr float LAUNCH_ACCEL_MPS2 = 1.9f;
constexpr float LAUNCH_POST_ACCEL_MPS2 = 3.2f;
constexpr float LAUNCH_PWM_SLEW_MAX = 2200.0f;
constexpr float LAUNCH_SLEW_HANDOFF_MPS = 0.55f;
constexpr float MOTOR_KV_FF = 455.0f;
constexpr float V_BAT_NOMINAL = 12.0f;
constexpr float V_BAT_MIN_SAFE = 6.5f;
constexpr float V_WHEEL_SAT_MPS = 1.65f;
constexpr uint32_t NVS_MAGIC_SIGNATURE = 0xA55A2042UL;

// Tham so hoc map tu log (2 luot): ghi kappa(s) + su kien moi 10 mm, toi da 2200 diem (22 m)
constexpr float MAP_LOG_STEP_MM = 10.0f;
constexpr uint16_t MAP_LOG_MAX_POINTS = 2200;
constexpr uint16_t MAP_LOG_MIN_POINTS = 100;
constexpr uint32_t MAP_LOG_MAGIC = 0x4D415032UL; // "MAP2"
constexpr float MAP_ALAT_MAX = 4.2f;
constexpr float MAP_A_BRAKE_MPS2 = 3.2f;
constexpr float MAP_A_ACCEL_MPS2 = 3.0f;
constexpr float MAP_V_MIN = 0.42f;
constexpr float MAP_HEX_CAP = 0.58f;
constexpr float MAP_GEAR_CAP = 0.72f;
constexpr float MAP_CORNER_CAP = 0.56f;
constexpr float MAP_INV_CAP = 1.15f;
constexpr float MAP_HUST_CORNER_CAP = 0.54f;
constexpr float MAP_RESYNC_MAX_ERR_MM = 800.0f;
constexpr float MAP_BRAKE_LOOKAHEAD_MM = 200.0f;

enum MapEventFlags : uint8_t {
  MAP_EVT_NONE = 0,
  MAP_EVT_INV_ENTER = 1 << 0,
  MAP_EVT_INV_EXIT = 1 << 1,
  MAP_EVT_GEAR_GAP = 1 << 2,
  MAP_EVT_CROSS = 1 << 3,
  MAP_EVT_CORNER = 1 << 4,
  MAP_EVT_HEX = 1 << 5,
  MAP_EVT_GEAR = 1 << 6,
  MAP_EVT_HUST = 1 << 7,
};

enum class SpeedMode : uint8_t { CHAM = 0, VUA = 1, NHANH = 2, MAX = 3 };
struct SpeedProfile {
  const char *name;
  float v_min;
  float v_max;
  float kp_base;
  float kd_line;
  float k_curve_spd;
  float a_lat_max;
  float brake_win_mm;
  float straight_release_mm;
  float pwm_slew_max;
  float corner_cap;
  float gap_speed;
  float maze_cap;
  float gear_cap;
  float edge_cap;
  float inv_cap;
  float sharp_pivot_diff;
};
constexpr SpeedMode DEFAULT_SPEED_MODE = SpeedMode::CHAM;
static const SpeedProfile SPEED_PROFILES[4] = {
    {"CHAM", 0.34f, 0.85f, 0.00024f, 0.000020f, 0.00020f, 2.7f, 165.0f, 95.0f,
     20000.0f, 0.48f, 0.72f, 0.48f, 0.54f, 0.44f, 0.85f, 0.58f},
    {"VUA", 0.36f, 1.15f, 0.00024f, 0.000020f, 0.00022f, 3.1f, 150.0f, 85.0f,
     24000.0f, 0.50f, 0.76f, 0.50f, 0.58f, 0.44f, 0.95f, 0.58f},
    {"NHANH", 0.42f, 1.42f, 0.00026f, 0.000023f, 0.00022f, 3.8f, 135.0f, 75.0f,
     24000.0f, 0.54f, 0.82f, 0.52f, 0.64f, 0.46f, 1.05f, 0.62f},
    {"MAX", 0.46f, 1.65f, 0.00028f, 0.000025f, 0.00020f, 4.6f, 115.0f, 65.0f,
     25000.0f, 0.58f, 0.86f, 0.54f, 0.68f, 0.48f, 1.18f, 0.65f},
};

// ==============================================================================
// 2. DATA STRUCTURES
// ==============================================================================
enum class RobotState : uint8_t {
  IDLE = 0,
  CALIBRATING = 1,
  RUNNING = 2,
  CROSSING_BLANK = 3,
  LINE_LOST = 4,
  EMERGENCY_STOP = 5,
  GAP_BRIDGE = 6,
  FINISH_STOP = 7
};

static inline bool isStoppedState(RobotState st) {
  return st == RobotState::IDLE || st == RobotState::FINISH_STOP ||
         st == RobotState::EMERGENCY_STOP;
}

struct SensorEstimate {
  float line_pos;
  float line_error;
  uint16_t norm_raw[8];
  uint16_t norm_filtered[8];
  uint32_t total_mass;
  uint8_t active_count;
  bool inverted_mode;
  bool left_branch_hit;
  bool sym_cross_hit;
  bool fork_hit;
  RobotState state_suggestion;
};

struct SensorContext {
  bool overshoot_damped;
  int8_t corner_dir;
  float corner_brake_dist_mm;
  float pre_lost_straight_dist_mm;
  float avg_curve_err;
  float last_valid_err;
  float recent_lost_dist_mm;
  float recent_gap_dist_mm;
  float recent_bump_dist_mm;
  bool lost_was_sharp_corner;
  bool in_maze;
  bool inv_straight_exit;
  float recent_inv_exit_dist_mm;
  bool post_inv_gap_cap;
  bool avoid_armed;
  bool in_post_loop_hust;
  bool pre_hust_loop_active;
  bool in_hex_zone;
  bool in_gear_zone;
  bool junction_slow;
};

struct TofStatus {
  bool sensor_ok;
  bool avoid_active;
  bool near_caution;
  uint16_t dist_mm;
  uint16_t trig_dist_mm;
};

enum class BypassPhase : uint8_t {
  IDLE = 0,
  TURN_OUT = 1,
  PASS_OUT = 2,
  ALIGN_PARALLEL = 3,
  STRAIGHT_PAST = 4,
  TURN_IN = 5,
  SEEK_LINE = 6,
  DONE = 7,
  ABORT = 8
};

struct BypassCmd {
  bool active;
  bool finished;
  bool abort;
  float v_L_cmd;
  float v_R_cmd;
};

enum class HustRoutePhase : uint8_t {
  IDLE = 0,
  TOP_STRAIGHT = 1,
  TURN_DOWN_US = 2,
  DESCEND_US = 3,
  BOTTOM_U_H = 4,
  DONE = 5
};

struct HustNavHints {
  bool in_hust_active;
  bool slow_approach;
  bool ignore_left_branch;
  bool ignore_right_branch;
  bool force_exit_t_turn;
  int8_t forced_lost_dir;
};

struct HustNavInput {
  bool in_post_loop_hust;
  float gap_dist_mm;
  float ds_L_mm;
  float ds_R_mm;
  bool left_branch_hit;
  bool sym_cross_hit;
  bool fork_hit;
  bool line_lost;
  bool line_centered;
  bool suppress_idle_topo;
};

struct HustNavCmd {
  bool override_wheels;
  bool turn_finished;
  bool hust_exited;
  float v_L_cmd;
  float v_R_cmd;
  HustNavHints hints;
};

struct ControlInput {
  float line_error;
  float line_pos;
  float v_meas_L;
  float v_meas_R;
  float ds_L;
  float ds_R;
  float ds_step_mm;
  float bat_voltage;
  float dt;
  RobotState fsm_state;
  bool inverted_mode;
  float curr_pwm_L;
  float curr_pwm_R;
  bool map_profile_active;
  float map_v_ref_mps;
  bool map_brake_ahead;
  SensorContext ctx;
};

struct ControlOutput {
  int16_t pwm_L;
  int16_t pwm_R;
  float v_base_cmd;
  float v_L_cmd;
  float v_R_cmd;
  float eff_slew_rate;
  float eff_diff_slew_rate;
  bool release_corner_brake;
};

struct RobotTelemetry {
  float line_pos;
  float line_error;
  float v_base_cmd;
  float v_L_cmd;
  float v_R_cmd;
  float v_L_meas;
  float v_R_meas;
  float total_dist_mm;
  float bat_voltage;
  int16_t pwm_L;
  int16_t pwm_R;
  uint16_t sensor_norm[8];
  RobotState state;
  SpeedMode speed_mode;
  uint32_t loop_count;
};

#pragma pack(push, 1)
struct NVS_ConfigPacket {
  uint32_t magic;
  uint16_t adc_min[8];
  uint16_t adc_max[8];
  float kp_base;
  float kp_nonlin;
  float kd_line;
  float kp_motor;
  float ki_motor;
  float v_max;
  float v_min;
  float k_curve_spd;
  uint8_t speed_mode;
  uint8_t reserved[3];
  uint32_t crc;
};
#pragma pack(pop)
static_assert(sizeof(NVS_ConfigPacket) == 76,
              "NVS_ConfigPacket must be 76 bytes");

#pragma pack(push, 1)
struct MapProfilePacket {
  uint32_t magic;
  uint16_t count;
  uint16_t step_mm_x10;
  uint16_t lm_inv_enter_mm;
  uint16_t lm_inv_exit_mm;
  uint16_t lm_gear_gap_mm[4];
  uint8_t lm_gear_gap_count;
  uint8_t reserved;
  uint8_t v_ref_cmps[MAP_LOG_MAX_POINTS];
  uint32_t crc;
};
#pragma pack(pop)
static_assert(sizeof(MapProfilePacket) == 2226,
              "MapProfilePacket must be 2226 bytes");

class TrackMapLearner {
public:
  TrackMapLearner() { clear(); }

  void clear() {
    memset(&m_profile, 0, sizeof(m_profile));
    resetRecordingBuffers();
    m_profile_valid = false;
    m_has_raw_samples = false;
    m_learning = false;
    m_playing = false;
    m_play_s_mm = 0.0f;
    m_resynced_inv_in = false;
    m_resynced_inv_out = false;
    m_next_gap_idx = 0;
  }

  // Dung phien hoc/phat hien tai ma KHONG xoa profile hop le da co trong RAM/NVS
  void stopRun() {
    m_learning = false;
    m_playing = false;
  }

  void beginPlayback() {
    m_learning = false;
    m_playing = m_profile_valid;
    m_play_s_mm = 0.0f;
    m_resynced_inv_in = false;
    m_resynced_inv_out = false;
    m_next_gap_idx = 0;
  }

  bool isPlaybackActive() const { return m_playing; }
  float getPlayDistMm() const { return m_play_s_mm; }

  // Dong bo quang duong khi dang ne vat can (bcmd.active) hoac re HUST (override_wheels)
  void advancePlaybackDistance(float ds_mm) {
    if (!m_playing || !m_profile_valid || m_profile.count == 0)
      return;
    float ds_pos = (ds_mm > 0.0f) ? ds_mm : 0.0f;
    m_play_s_mm += ds_pos;
    float max_s_mm = (float)m_profile.count * MAP_LOG_STEP_MM;
    if (m_play_s_mm > max_s_mm + 400.0f)
      m_playing = false;
  }

  bool updatePlayback(float ds_mm, bool inv_enter_edge, bool inv_exit_edge,
                      bool gear_gap_edge, float &out_v_ref_mps,
                      bool &out_brake_ahead) {
    out_v_ref_mps = V_WHEEL_SAT_MPS;
    out_brake_ahead = false;
    if (!m_playing || !m_profile_valid || m_profile.count == 0 ||
        m_profile.count > MAP_LOG_MAX_POINTS)
      return false;

    float ds_pos = (ds_mm > 0.0f) ? ds_mm : 0.0f;
    m_play_s_mm += ds_pos;

    if (inv_enter_edge && !m_resynced_inv_in && m_profile.lm_inv_enter_mm > 0 &&
        fabsf(m_play_s_mm - (float)m_profile.lm_inv_enter_mm) <=
            MAP_RESYNC_MAX_ERR_MM) {
      m_play_s_mm = (float)m_profile.lm_inv_enter_mm;
      m_resynced_inv_in = true;
    }
    if (inv_exit_edge && !m_resynced_inv_out && m_profile.lm_inv_exit_mm > 0 &&
        fabsf(m_play_s_mm - (float)m_profile.lm_inv_exit_mm) <=
            MAP_RESYNC_MAX_ERR_MM) {
      m_play_s_mm = (float)m_profile.lm_inv_exit_mm;
      m_resynced_inv_out = true;
    }
    if (gear_gap_edge && m_next_gap_idx < m_profile.lm_gear_gap_count) {
      float target = (float)m_profile.lm_gear_gap_mm[m_next_gap_idx];
      if (fabsf(m_play_s_mm - target) <= MAP_RESYNC_MAX_ERR_MM) {
        m_play_s_mm = target;
        m_next_gap_idx++;
      }
    }

    float max_s_mm = (float)m_profile.count * MAP_LOG_STEP_MM;
    if (m_play_s_mm > max_s_mm + 400.0f) {
      m_playing = false;
      return false;
    }

    float fidx = m_play_s_mm / MAP_LOG_STEP_MM;
    uint16_t idx = (fidx <= 0.0f) ? 0U : (uint16_t)fidx;
    if (idx >= m_profile.count)
      idx = m_profile.count - 1U;
    float v_now = (float)m_profile.v_ref_cmps[idx] * 0.01f;
    out_v_ref_mps = v_now;

    uint16_t look_steps =
        (uint16_t)((MAP_BRAKE_LOOKAHEAD_MM / MAP_LOG_STEP_MM) + 0.5f);
    uint16_t end_idx = idx + look_steps;
    if (end_idx >= m_profile.count)
      end_idx = m_profile.count - 1U;
    for (uint16_t k = idx + 1U; k <= end_idx; ++k) {
      float vk = (float)m_profile.v_ref_cmps[k] * 0.01f;
      if (vk + 0.15f < v_now) {
        out_brake_ahead = true;
        break;
      }
    }
    return true;
  }

  // Bat dau ghi vao bo dem tam — chi ghi de m_profile khi finalizeProfile() thanh cong
  void beginLearn() {
    resetRecordingBuffers();
    m_playing = false;
    m_learning = true;
    m_next_sample_s_mm = MAP_LOG_STEP_MM;
  }

  bool isLearning() const { return m_learning; }
  bool hasValidProfile() const { return m_profile_valid; }
  bool hasRawSamples() const { return m_has_raw_samples; }
  const MapProfilePacket &getProfile() const { return m_profile; }

  void recordStep(float ds_mm, float kappa_filt, uint8_t evt_flags) {
    if (!m_learning)
      return;
    float ds_pos = (ds_mm > 0.0f) ? ds_mm : 0.0f;
    m_rec_s_mm += ds_pos;
    if (evt_flags & MAP_EVT_INV_ENTER) {
      if (m_rec_inv_enter_mm == 0)
        m_rec_inv_enter_mm = (uint16_t)constrain(m_rec_s_mm, 1.0f, 65000.0f);
    }
    if (evt_flags & MAP_EVT_INV_EXIT) {
      if (m_rec_inv_exit_mm == 0)
        m_rec_inv_exit_mm = (uint16_t)constrain(m_rec_s_mm, 1.0f, 65000.0f);
    }
    if ((evt_flags & MAP_EVT_GEAR_GAP) && m_rec_gear_gap_count < 4) {
      uint16_t s_u16 = (uint16_t)constrain(m_rec_s_mm, 1.0f, 65000.0f);
      if (m_rec_gear_gap_count == 0 ||
          s_u16 > m_rec_gear_gap_mm[m_rec_gear_gap_count - 1] + 50U) {
        m_rec_gear_gap_mm[m_rec_gear_gap_count++] = s_u16;
      }
    }
    m_pending_flags |= evt_flags;
    float ak = fabsf(kappa_filt);
    if (ak >= m_peak_abs_kappa) {
      m_peak_abs_kappa = ak;
      m_peak_kappa = kappa_filt;
    }
    while (m_rec_s_mm >= m_next_sample_s_mm && m_rec_count < MAP_LOG_MAX_POINTS) {
      float k_clamp = constrain(m_peak_kappa, -15.0f, 15.0f);
      m_kappa_q[m_rec_count] = (int16_t)(k_clamp * 100.0f);
      m_flags[m_rec_count] = m_pending_flags;
      m_rec_count++;
      m_next_sample_s_mm += MAP_LOG_STEP_MM;
      m_pending_flags = 0;
      m_peak_abs_kappa = 0.0f;
      m_peak_kappa = 0.0f;
    }
  }

  bool finalizeProfile() {
    m_learning = false;
    if (m_rec_count < MAP_LOG_MIN_POINTS) {
      return false;
    }
    const uint16_t n = m_rec_count;
    const float ds_m = MAP_LOG_STEP_MM * 0.001f;
    static float v_lim[MAP_LOG_MAX_POINTS];

    for (uint16_t i = 0; i < n; ++i) {
      float v = V_WHEEL_SAT_MPS;
      float k_abs = fabsf((float)m_kappa_q[i] * 0.01f);
      if (k_abs > 0.8f) {
        float vk = sqrtf(MAP_ALAT_MAX / k_abs);
        if (vk < v)
          v = vk;
      }
      uint8_t fl = m_flags[i];
      if ((fl & MAP_EVT_HEX) && MAP_HEX_CAP < v)
        v = MAP_HEX_CAP;
      if ((fl & MAP_EVT_GEAR) && MAP_GEAR_CAP < v)
        v = MAP_GEAR_CAP;
      if ((fl & MAP_EVT_CORNER) && MAP_CORNER_CAP < v)
        v = MAP_CORNER_CAP;
      if ((fl & (MAP_EVT_INV_ENTER | MAP_EVT_INV_EXIT)) && MAP_INV_CAP < v)
        v = MAP_INV_CAP;
      if ((fl & MAP_EVT_HUST) && (fl & MAP_EVT_CORNER) &&
          MAP_HUST_CORNER_CAP < v)
        v = MAP_HUST_CORNER_CAP;
      v_lim[i] = constrain(v, MAP_V_MIN, V_WHEEL_SAT_MPS);
    }

    // Backward braking pass: giam toc som truoc cua / to ong / banh rang / HUST
    for (int i = (int)n - 2; i >= 0; --i) {
      float v_next = v_lim[i + 1];
      float v_allow = sqrtf(v_next * v_next + 2.0f * MAP_A_BRAKE_MPS2 * ds_m);
      if (v_allow < v_lim[i])
        v_lim[i] = v_allow;
    }
    // Forward acceleration pass: tang toc muot o doan thang
    if (v_lim[0] > MAP_V_MIN + 0.15f)
      v_lim[0] = MAP_V_MIN + 0.15f;
    for (uint16_t i = 1; i < n; ++i) {
      float v_prev = v_lim[i - 1];
      float v_allow = sqrtf(v_prev * v_prev + 2.0f * MAP_A_ACCEL_MPS2 * ds_m);
      if (v_allow < v_lim[i])
        v_lim[i] = v_allow;
    }

    memset(&m_profile, 0, sizeof(m_profile));
    m_profile.magic = MAP_LOG_MAGIC;
    m_profile.count = n;
    m_profile.step_mm_x10 = (uint16_t)(MAP_LOG_STEP_MM * 10.0f + 0.5f);
    m_profile.lm_inv_enter_mm = m_rec_inv_enter_mm;
    m_profile.lm_inv_exit_mm = m_rec_inv_exit_mm;
    m_profile.lm_gear_gap_count = m_rec_gear_gap_count;
    for (uint8_t g = 0; g < m_rec_gear_gap_count && g < 4U; ++g)
      m_profile.lm_gear_gap_mm[g] = m_rec_gear_gap_mm[g];
    for (uint16_t i = 0; i < n; ++i) {
      float cmps = constrain(v_lim[i] * 100.0f, 0.0f, 250.0f);
      m_profile.v_ref_cmps[i] = (uint8_t)(cmps + 0.5f);
    }
    m_profile_valid = true;
    m_has_raw_samples = true;
    return true;
  }

  void loadFromPacket(const MapProfilePacket &pkt) {
    m_profile = pkt;
    if (m_profile.lm_gear_gap_count > 4U)
      m_profile.lm_gear_gap_count = 4U;
    memset(m_kappa_q, 0, sizeof(m_kappa_q));
    memset(m_flags, 0, sizeof(m_flags));
    m_learning = false;
    m_playing = false;
    m_has_raw_samples = false;
    m_profile_valid = (pkt.magic == MAP_LOG_MAGIC &&
                       pkt.count >= MAP_LOG_MIN_POINTS &&
                       pkt.count <= MAP_LOG_MAX_POINTS);
  }

  void dumpSerial() const {
    if (!m_profile_valid) {
      Serial.println(F("[MAP_LOG] Empty (no valid profile)"));
      return;
    }
    uint8_t gap_cnt =
        (m_profile.lm_gear_gap_count <= 4U) ? m_profile.lm_gear_gap_count : 4U;
    Serial.printf("[MAP_LOG] pts=%u step=%.1fmm raw=%s inv=%u/%u gaps=%u:",
                  (unsigned)m_profile.count,
                  (float)m_profile.step_mm_x10 * 0.1f,
                  m_has_raw_samples ? "LIVE" : "NVS_VREF_ONLY",
                  (unsigned)m_profile.lm_inv_enter_mm,
                  (unsigned)m_profile.lm_inv_exit_mm, (unsigned)gap_cnt);
    for (uint8_t g = 0; g < gap_cnt; ++g)
      Serial.printf(" %u", (unsigned)m_profile.lm_gear_gap_mm[g]);
    Serial.println();
    for (uint16_t i = 0; i < m_profile.count; ++i) {
      if (m_has_raw_samples) {
        Serial.printf("MAP,%u,%.0f,%.2f,%.2f,0x%02X\n", (unsigned)i,
                      (float)i * MAP_LOG_STEP_MM,
                      (float)m_kappa_q[i] * 0.01f,
                      (float)m_profile.v_ref_cmps[i] * 0.01f,
                      (unsigned)m_flags[i]);
      } else {
        Serial.printf("MAP,%u,%.0f,NA,%.2f,NA\n", (unsigned)i,
                      (float)i * MAP_LOG_STEP_MM,
                      (float)m_profile.v_ref_cmps[i] * 0.01f);
      }
      if ((i & 15U) == 15U)
        delay(1);
    }
  }

private:
  void resetRecordingBuffers() {
    memset(m_kappa_q, 0, sizeof(m_kappa_q));
    memset(m_flags, 0, sizeof(m_flags));
    m_rec_s_mm = 0.0f;
    m_next_sample_s_mm = 0.0f;
    m_pending_flags = 0;
    m_peak_abs_kappa = 0.0f;
    m_peak_kappa = 0.0f;
    m_rec_count = 0;
    m_rec_inv_enter_mm = 0;
    m_rec_inv_exit_mm = 0;
    m_rec_gear_gap_count = 0;
    memset(m_rec_gear_gap_mm, 0, sizeof(m_rec_gear_gap_mm));
  }

  MapProfilePacket m_profile;
  int16_t m_kappa_q[MAP_LOG_MAX_POINTS];
  uint8_t m_flags[MAP_LOG_MAX_POINTS];
  bool m_profile_valid;
  bool m_has_raw_samples;
  bool m_learning;
  float m_rec_s_mm;
  float m_next_sample_s_mm;
  uint8_t m_pending_flags;
  float m_peak_abs_kappa;
  float m_peak_kappa;
  uint16_t m_rec_count;
  uint16_t m_rec_inv_enter_mm;
  uint16_t m_rec_inv_exit_mm;
  uint16_t m_rec_gear_gap_mm[4];
  uint8_t m_rec_gear_gap_count;
  bool m_playing;
  float m_play_s_mm;
  bool m_resynced_inv_in;
  bool m_resynced_inv_out;
  uint8_t m_next_gap_idx;
};

// ==============================================================================
// 3. SUBSYSTEM CLASSES (DiscretePID, SensorArray, MotorEncoder, Cascade, NVS,
// UI)
// ==============================================================================
class DiscretePID {
public:
  DiscretePID()
      : m_kp(0.0f), m_ki(0.0f), m_kd(0.0f), m_alpha_d(0.25f),
        m_out_min(-1023.0f), m_out_max(1023.0f), m_int_limit(300.0f),
        m_integral(0.0f), m_prev_meas(0.0f), m_filtered_d(0.0f),
        m_first_run(true) {}

  void init(float kp, float ki, float kd, float alpha_d, float out_min,
            float out_max, float int_limit) {
    m_kp = kp;
    m_ki = ki;
    m_kd = kd;
    m_alpha_d = alpha_d;
    m_out_min = out_min;
    m_out_max = out_max;
    m_int_limit = int_limit;
    reset();
  }
  void reset() {
    m_integral = 0;
    m_prev_meas = 0;
    m_filtered_d = 0;
    m_first_run = true;
  }
  void setGains(float kp, float ki, float kd) {
    m_kp = kp;
    m_ki = ki;
    m_kd = kd;
  }
  float getKp() const { return m_kp; }
  float getKi() const { return m_ki; }
  float getIntegral() const { return m_integral; }
  void setIntegral(float val) {
    m_integral = constrain(val, -m_int_limit, m_int_limit);
  }

  float compute(float target, float measured, float dt, float ff = 0.0f,
                float slew_lo = -PWM_MAX_DUTY, float slew_hi = PWM_MAX_DUTY,
                float bat_comp = 1.0f) {
    if (!(dt > 0.0f))
      dt = 0.001f;
    float error = target - measured;
    if (m_first_run) {
      m_prev_meas = measured;
      m_filtered_d = 0.0f;
      m_first_run = false;
    }
    float meas_rate = (measured - m_prev_meas) / dt;
    m_prev_meas = measured;
    float d_raw = -m_kd * meas_rate;
    m_filtered_d = m_alpha_d * d_raw + (1.0f - m_alpha_d) * m_filtered_d;
    float p_term = m_kp * error;
    float u_unsat_scaled = (ff + p_term + m_integral + m_filtered_d) * bat_comp;
    float hi_lim = (slew_hi < m_out_max) ? slew_hi : m_out_max;
    float lo_lim = (slew_lo > m_out_min) ? slew_lo : m_out_min;
    bool sat_hi = (u_unsat_scaled >= m_out_max || u_unsat_scaled >= hi_lim) &&
                  (error > 0.0f);
    bool sat_lo = (u_unsat_scaled <= m_out_min || u_unsat_scaled <= lo_lim) &&
                  (error < 0.0f);
    if (!sat_hi && !sat_lo) {
      m_integral += m_ki * error * dt;
      m_integral = constrain(m_integral, -m_int_limit, m_int_limit);
    }
    return ff + p_term + m_integral + m_filtered_d;
  }

private:
  float m_kp, m_ki, m_kd, m_alpha_d, m_out_min, m_out_max, m_int_limit;
  float m_integral, m_prev_meas, m_filtered_d;
  bool m_first_run;
};

class SensorArray {
public:
  SensorArray()
      : m_hist_idx(0), m_calib_valid_mask(0), m_filter_primed(false),
        m_last_valid_err(0.0f), m_lost_line_dist_mm(0.0f),
        m_crossing_blank_dist_mm(0.0f), m_overshoot_dist_mm(0.0f),
        m_corner_dist_mm(0.0f), m_recent_cross_dist_mm(999.0f),
        m_recent_lost_dist_mm(999.0f), m_corner_brake_dist_mm(999.0f),
        m_pre_lost_straight_dist_mm(0.0f), m_recent_gap_dist_mm(999.0f),
        m_recent_bump_dist_mm(999.0f), m_avg_curve_err(0.0f),
        m_overshoot_flag(false), m_inverted_mode(false),
        m_lost_pivot_active(false), m_block_gap_after_cross(false),
        m_corner_dir(0), m_lost_pivot_dir(0), m_inv_enter_ticks(0),
        m_inv_exit_ticks(0), m_recent_inv_exit_dist_mm(999.0f),
        m_current_state(RobotState::RUNNING) {
    resetCalibration();
  }
  void init() {
    for (int i = 0; i < 8; ++i)
      pinMode(SENSOR_PINS[i], INPUT);
    resetCalibration();
    resetFSM();
  }
  void setCalibration(const uint16_t min_vals[8], const uint16_t max_vals[8]) {
    m_calib_valid_mask = 0;
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = min_vals[i];
      m_adc_max[i] = max_vals[i];
      if (max_vals[i] > min_vals[i] &&
          (uint16_t)(max_vals[i] - min_vals[i]) >= CALIB_MIN_SPAN) {
        m_calib_valid_mask |= (uint8_t)(1U << i);
      }
    }
  }
  void getCalibration(uint16_t min_vals[8], uint16_t max_vals[8]) const {
    for (int i = 0; i < 8; ++i) {
      min_vals[i] = m_adc_min[i];
      max_vals[i] = m_adc_max[i];
    }
  }
  uint8_t getCalibValidMask() const { return m_calib_valid_mask; }
  void resetCalibration() {
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = 350;
      m_adc_max[i] = 3600;
      m_temporal_history[i][0] = 350;
      m_temporal_history[i][1] = 350;
      m_temporal_history[i][2] = 350;
    }
    m_calib_valid_mask = 0;
    m_hist_idx = 0;
    m_filter_primed = false;
  }
  void beginManualCalibration() {
    for (int i = 0; i < 8; ++i) {
      m_calib_bak_min[i] = m_adc_min[i];
      m_calib_bak_max[i] = m_adc_max[i];
      m_adc_min[i] = 4095;
      m_adc_max[i] = 0;
      m_temporal_history[i][0] = 350;
      m_temporal_history[i][1] = 350;
      m_temporal_history[i][2] = 350;
    }
    m_calib_bak_mask = m_calib_valid_mask;
    m_calib_valid_mask = 0;
    m_calib_sample_cnt = 0;
    m_hist_idx = 0;
    m_filter_primed = false;
  }
  void abortManualCalibration() {
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = m_calib_bak_min[i];
      m_adc_max[i] = m_calib_bak_max[i];
    }
    m_calib_valid_mask = m_calib_bak_mask;
    m_calib_sample_cnt = 0;
    m_filter_primed = false;
  }
  void finalizeCalibration() {
    uint32_t sum_min = 0, sum_max = 0;
    uint8_t valid_cnt = 0;
    uint8_t mask = 0;
    for (int i = 0; i < 8; ++i) {
      if (m_adc_max[i] > m_adc_min[i] &&
          (uint16_t)(m_adc_max[i] - m_adc_min[i]) >= CALIB_MIN_SPAN) {
        mask |= (uint8_t)(1U << i);
        sum_min += m_adc_min[i];
        sum_max += m_adc_max[i];
        valid_cnt++;
      }
    }
    uint16_t fb_min = (valid_cnt >= 4) ? (uint16_t)(sum_min / valid_cnt) : 350U;
    uint16_t fb_max = (valid_cnt >= 4) ? (uint16_t)(sum_max / valid_cnt) : 3600U;
    for (int i = 0; i < 8; ++i) {
      if (!(mask & (uint8_t)(1U << i))) {
        m_adc_min[i] = fb_min;
        m_adc_max[i] = fb_max;
      }
    }
    m_calib_valid_mask = mask;
  }
  void readRawSnapshot(uint16_t out_raw[8], uint16_t out_norm[8]) const {
    for (int i = 0; i < 8; ++i) {
      uint16_t r0 = (uint16_t)analogRead(SENSOR_PINS[i]);
      uint16_t r1 = (uint16_t)analogRead(SENSOR_PINS[i]);
      uint16_t r2 = (uint16_t)analogRead(SENSOR_PINS[i]);
      uint16_t raw = medianOf3(r0, r1, r2);
      out_raw[i] = raw;
      int32_t span = (int32_t)m_adc_max[i] - (int32_t)m_adc_min[i];
      int32_t scaled =
          (span >= (int32_t)CALIB_MIN_SPAN)
              ? constrain(((int32_t)(raw - m_adc_min[i]) * 1000) / span, 0,
                          1000)
              : 0;
      out_norm[i] = (uint16_t)((span >= (int32_t)CALIB_MIN_SPAN)
                                   ? (ACTIVE_ON_BLACK ? scaled : (1000 - scaled))
                                   : 0);
    }
  }
  void resetFSM() {
    resetTrackingState();
    m_crossing_blank_dist_mm = 0.0f;
    m_recent_cross_dist_mm = 999.0f;
    m_recent_gap_dist_mm = 999.0f;
    m_recent_bump_dist_mm = 999.0f;
    m_recent_fork_dist_mm = 999.0f;
    m_avg_curve_err = 0.0f;
    m_total_dist_tracked_mm = 0.0f;
    m_pre_cross_straight_mm = 0.0f;
    m_recent_inv_exit_dist_mm = 999.0f;
    m_inv_straight_exit = false;
    m_passed_inv_zone = false;
    m_passed_gap_after_inv = false;
    m_gear_gap_count = 0;
    m_filter_primed = false;
    m_split_cross_resync = false;
  }
  void sampleCalibrationStep() {
    uint8_t slot = m_hist_idx;
    for (int i = 0; i < 8; ++i)
      m_temporal_history[i][slot] = (uint16_t)analogRead(SENSOR_PINS[i]);
    m_hist_idx = (uint8_t)((m_hist_idx + 1U) % 3U);
    if (m_calib_sample_cnt < 3U)
      m_calib_sample_cnt++;
    if (m_calib_sample_cnt < 3U)
      return;
    for (int i = 0; i < 8; ++i) {
      uint16_t raw = medianOf3(m_temporal_history[i][0],
                               m_temporal_history[i][1],
                               m_temporal_history[i][2]);
      if (raw < m_adc_min[i])
        m_adc_min[i] = raw;
      if (raw > m_adc_max[i])
        m_adc_max[i] = raw;
    }
  }
  void releaseCornerBrake() { m_corner_brake_dist_mm = 999.0f; }
  bool consumeSplitCrossResync() {
    bool v = m_split_cross_resync;
    m_split_cross_resync = false;
    return v;
  }
  bool getInMaze() const { return m_in_maze; }
  void markHustCompleted() {
    m_passed_gap_after_inv = false;
    m_gear_gap_count = 0;
  }
  void resetAfterBypass() {
    resetTrackingState();
    m_split_cross_resync = true;
  }
  void fillControlContext(SensorContext &out) const {
    out.overshoot_damped = m_overshoot_flag;
    out.corner_dir = m_corner_dir;
    out.corner_brake_dist_mm = m_corner_brake_dist_mm;
    out.pre_lost_straight_dist_mm = m_pre_lost_straight_dist_mm;
    out.avg_curve_err = m_avg_curve_err;
    out.last_valid_err = m_last_valid_err;
    out.recent_lost_dist_mm = m_recent_lost_dist_mm;
    out.recent_gap_dist_mm = m_recent_gap_dist_mm;
    out.recent_bump_dist_mm = m_recent_bump_dist_mm;
    out.lost_was_sharp_corner = m_lost_was_sharp_corner;
    out.in_maze = m_in_maze;
    out.inv_straight_exit = m_inv_straight_exit;
    out.recent_inv_exit_dist_mm = m_recent_inv_exit_dist_mm;
    out.post_inv_gap_cap = m_passed_inv_zone &&
                           (m_recent_inv_exit_dist_mm > POST_INV_GEAR_DIST_MM) &&
                           (m_recent_gap_dist_mm < 200.0f);
    bool in_hust_z = isInPostLoopHust();
    bool in_hex_z = m_passed_inv_zone && !m_passed_gap_after_inv &&
                    (m_recent_inv_exit_dist_mm >= HEX_ZONE_ENTER_INV_MM) &&
                    (m_recent_inv_exit_dist_mm <= HEX_ZONE_EXIT_INV_MM);
    bool in_gear_z = m_passed_inv_zone && !m_passed_gap_after_inv &&
                     (m_recent_inv_exit_dist_mm >= GEAR_ZONE_ENTER_INV_MM) &&
                     (m_recent_inv_exit_dist_mm <= GEAR_ZONE_EXIT_INV_MM);
    out.in_post_loop_hust = in_hust_z;
    out.pre_hust_loop_active = m_passed_gap_after_inv && !in_hust_z;
    out.in_hex_zone = in_hex_z;
    out.in_gear_zone = in_gear_z;
    // Chi bat VL53L0X o doan chay binh thuong ngoai dao mau / luc giac / banh rang / HUST
    out.avoid_armed = !m_inverted_mode && !in_hex_z && !in_gear_z &&
                      !in_hust_z && !m_in_maze &&
                      (m_current_state == RobotState::RUNNING) &&
                      (m_total_dist_tracked_mm >= TOF_STARTUP_ARM_DIST_MM);
    out.junction_slow = (m_recent_fork_dist_mm < JUNCTION_BRAKE_DIST_MM);
  }

  static inline uint16_t medianOf3(uint16_t a, uint16_t b, uint16_t c) {
    uint16_t mn = (a < b) ? a : b;
    uint16_t mx = (a > b) ? a : b;
    uint16_t mn2 = (mx < c) ? mx : c;
    return (mn > mn2) ? mn : mn2;
  }

  bool process(float ds_step_mm, float kappa_filt, SensorEstimate &out_est,
               const HustNavHints &hust_hints = {}) {
    out_est.left_branch_hit = false;
    out_est.sym_cross_hit = false;
    out_est.fork_hit = false;
    uint16_t raw_readings[8];
    for (int i = 0; i < 8; ++i)
      raw_readings[i] = analogRead(SENSOR_PINS[i]);
    if (!m_filter_primed) {
      for (int i = 0; i < 8; ++i) {
        m_temporal_history[i][0] = raw_readings[i];
        m_temporal_history[i][1] = raw_readings[i];
        m_temporal_history[i][2] = raw_readings[i];
      }
      m_hist_idx = 0;
      m_filter_primed = true;
    } else {
      m_hist_idx = (m_hist_idx + 1) % 3;
      for (int i = 0; i < 8; ++i)
        m_temporal_history[i][m_hist_idx] = raw_readings[i];
    }
    uint16_t filtered[8];
    uint8_t darkCount = 0, whiteCount = 0, innerWhiteCount = 0,
            innerDarkCount = 0;
    uint8_t frontDarkCount = 0, frontWhiteCount = 0, frontCenterWhiteCount = 0;
    for (int i = 0; i < 8; ++i) {
      filtered[i] =
          medianOf3(m_temporal_history[i][0], m_temporal_history[i][1],
                    m_temporal_history[i][2]);
      int32_t span = (int32_t)m_adc_max[i] - (int32_t)m_adc_min[i];
      int32_t scaled =
          (span >= (int32_t)CALIB_MIN_SPAN)
              ? constrain(((int32_t)(filtered[i] - m_adc_min[i]) * 1000) / span,
                          0, 1000)
              : 0;
      int32_t norm = (span >= (int32_t)CALIB_MIN_SPAN)
                         ? (ACTIVE_ON_BLACK ? scaled : (1000 - scaled))
                         : 0;
      out_est.norm_raw[i] = norm;
      if (norm > 650)
        darkCount++;
      if (norm < 350)
        whiteCount++;
      if (i >= 1 && i <= 6) {
        if (norm > 650)
          frontDarkCount++;
        if (norm < 350)
          frontWhiteCount++;
        if (norm < 450)
          innerWhiteCount++;
        if (norm > 550)
          innerDarkCount++;
        if (i >= 2 && i <= 5 && norm < 450)
          frontCenterWhiteCount++;
      }
    }

    // Bat-wing (6-front + 2-rear): phat hien hang truoc vao vung dao mau truoc
    // 18mm de chan is_y_fork cuop lai
    bool has_inner_white_gap = (innerWhiteCount >= 1);
    bool inv_plate_pattern = out_est.norm_raw[0] > 700 &&
                             out_est.norm_raw[7] > 700 && has_inner_white_gap &&
                             darkCount >= 5 && whiteCount <= 2;
    bool front_inv_pattern = out_est.norm_raw[1] > 700 &&
                             out_est.norm_raw[6] > 700 &&
                             frontCenterWhiteCount >= 1 &&
                             frontDarkCount >= 4 && frontWhiteCount <= 2;
    if (m_current_state == RobotState::CROSSING_BLANK &&
        (inv_plate_pattern || front_inv_pattern)) {
      m_current_state = RobotState::RUNNING;
      m_crossing_blank_dist_mm = CROSSING_BLANK_DIST_MM;
      m_recent_cross_dist_mm = 60.0f;
      m_block_gap_after_cross = false;
    }
    bool in_post_gear_inv_mask = inPostGearZone(150.0f);
    bool in_oblique_xcross_zone = inPostGearZone(510.0f, 725.0f);
    bool in_loop_corridor = inPostGearZone(725.0f);
    bool is_inv_cand = !in_post_gear_inv_mask &&
                       (m_current_state != RobotState::CROSSING_BLANK) &&
                       (m_recent_cross_dist_mm >= 50.0f) && inv_plate_pattern;
    bool front_inv_cand = !in_post_gear_inv_mask && !m_inverted_mode &&
                          (m_current_state != RobotState::CROSSING_BLANK) &&
                          (m_recent_cross_dist_mm >= 50.0f) &&
                          front_inv_pattern && !inv_plate_pattern;
    if (!m_inverted_mode) {
      if (is_inv_cand) {
        m_inv_exit_ticks = 0;
        if (++m_inv_enter_ticks >= 4) {
          m_inverted_mode = true;
          m_inv_straight_exit = false;
          m_inv_enter_ticks = 0;
        }
      } else {
        m_inv_enter_ticks = 0;
      }
    } else {
      // Hang 6 mat truoc (eye1..6) thoat khoi nen den cung luc -> thoat som
      // inverted_mode sau 2 ticks
      bool front_bar_exit =
          (out_est.norm_raw[1] < 350 && out_est.norm_raw[6] < 350 &&
           frontWhiteCount >= 4 && innerDarkCount >= 1) ||
          ((fabsf(kappa_filt) < 1.6f) &&
           ((out_est.norm_raw[2] < 320 && out_est.norm_raw[5] < 320 &&
             (out_est.norm_raw[3] > 520 || out_est.norm_raw[4] > 520)) ||
            (frontWhiteCount >= 3 && innerDarkCount >= 1)));
      bool full_exit =
          (out_est.norm_raw[0] < 300 && out_est.norm_raw[7] < 300 &&
           innerDarkCount >= 1 && whiteCount >= 5) ||
          whiteCount >= 7;
      if (full_exit || front_bar_exit) {
        m_inv_enter_ticks = 0;
        uint8_t need_exit_ticks = front_bar_exit ? 2 : 4;
        if (++m_inv_exit_ticks >= need_exit_ticks) {
          m_inverted_mode = false;
          m_inv_straight_exit = front_bar_exit;
          m_recent_inv_exit_dist_mm = 0.0f;
          m_inv_exit_ticks = 0;
        }
      } else {
        m_inv_exit_ticks = 0;
      }
    }
    out_est.inverted_mode = m_inverted_mode;
    bool trans_hold = (!m_inverted_mode && m_inv_enter_ticks > 0) ||
                      (m_inverted_mode && m_inv_exit_ticks > 0);
    float ds_pos = (ds_step_mm > 0.0f) ? ds_step_mm : 0.0f;
    m_total_dist_tracked_mm += ds_pos;
    m_recent_cross_dist_mm += ds_pos;
    if (m_inverted_mode)
      m_recent_inv_exit_dist_mm = 0.0f;
    else
      m_recent_inv_exit_dist_mm += ds_pos;
    m_recent_lost_dist_mm += ds_pos;
    m_recent_gap_dist_mm += ds_pos;
    m_corner_brake_dist_mm += ds_pos;
    m_recent_bump_dist_mm += ds_pos;
    m_recent_fork_dist_mm += ds_pos;
    if (m_inverted_mode)
      m_passed_inv_zone = true;
    // Keep post-gear state armed through R218 loop (~3460mm) and HUST (~3460..8000mm)
    if (m_passed_gap_after_inv && m_recent_gap_dist_mm >= 8000.0f) {
      m_passed_gap_after_inv = false;
      m_gear_gap_count = 0;
    }

    uint8_t active_eyes = 0, left_count = 0, right_count = 0;
    uint8_t front_active = 0, front_left_count = 0, front_right_count = 0;
    uint8_t front_bar_eyes = 0, front_bar_left = 0, front_bar_right = 0;
    uint32_t total_mass = 0, left_mass = 0, right_mass = 0;
    uint32_t front_total_mass = 0, front_left_mass = 0, front_right_mass = 0;
    uint16_t eye0 = 0, eye1 = 0, eye6 = 0, eye7 = 0;
    int64_t weighted_sum = 0;
    uint32_t inner_line_mass = 0;
    if (!m_inverted_mode && m_inv_straight_exit &&
        m_recent_inv_exit_dist_mm < WING_EXIT_MASK_DIST_MM) {
      for (int k = 1; k <= 6; ++k) {
        if (out_est.norm_raw[k] >= SENSOR_NOISE_TH)
          inner_line_mass += out_est.norm_raw[k];
      }
    }
    bool mask_exit_tips =
        !m_inverted_mode && m_inv_straight_exit &&
        (m_recent_inv_exit_dist_mm < WING_EXIT_MASK_DIST_MM) &&
        (inner_line_mass >= LINE_DETECT_SUM_TH);
    bool mask_cross_wings = !m_inverted_mode && !m_in_maze &&
                            (m_recent_cross_dist_mm < WING_CROSS_MASK_DIST_MM);
    bool use_front_inv_preview = front_inv_cand;

    for (int i = 0; i < 8; ++i) {
      uint16_t n = (m_inverted_mode || use_front_inv_preview)
                       ? (1000 - out_est.norm_raw[i])
                       : out_est.norm_raw[i];
      if ((mask_exit_tips || mask_cross_wings || use_front_inv_preview ||
           in_oblique_xcross_zone) &&
          (i == 0 || i == 7))
        n = 0;
      uint16_t n_clean = (n < SENSOR_NOISE_TH) ? 0 : n;
      out_est.norm_filtered[i] = n_clean;
      if (i == 0)
        eye0 = n_clean;
      if (i == 1)
        eye1 = n_clean;
      if (i == 6)
        eye6 = n_clean;
      if (i == 7)
        eye7 = n_clean;
      if (n_clean > 300) {
        active_eyes++;
        if (i < 4)
          left_count++;
        else
          right_count++;
        if (i >= 1 && i <= 6) {
          front_active++;
          if (i <= 3)
            front_left_count++;
          else
            front_right_count++;
        }
      }
      if (i < 4)
        left_mass += n_clean;
      else
        right_mass += n_clean;
      if (i >= 1 && i <= 6) {
        if (n_clean >= 220) {
          front_bar_eyes++;
          if (i <= 3)
            front_bar_left++;
          else
            front_bar_right++;
        }
        front_total_mass += n_clean;
        if (i <= 3)
          front_left_mass += n_clean;
        else
          front_right_mass += n_clean;
      }
      total_mass += n_clean;
      weighted_sum += (int64_t)n_clean * SENSOR_WEIGHTS[i];
    }
    out_est.total_mass = total_mass;
    out_est.active_count = active_eyes;

    if (trans_hold) {
      out_est.line_pos = 0;
      out_est.line_error = 0;
      m_lost_line_dist_mm = 0;
      m_corner_dir = 0;
      m_lost_pivot_active = false;
      m_lost_was_sharp_corner = false;
      out_est.state_suggestion = RobotState::RUNNING;
      m_current_state = RobotState::RUNNING;
      return true;
    }

    int32_t mass_diff = (int32_t)left_mass - (int32_t)right_mass;
    int32_t front_mass_diff =
        (int32_t)front_left_mass - (int32_t)front_right_mass;
    bool is_bump_strip =
        !is_inv_cand && !front_inv_cand && !m_inverted_mode &&
        front_active == 4 && front_left_count == 2 && front_right_count == 2 &&
        front_left_mass >= 1100 && front_right_mass >= 1100 &&
        abs(front_mass_diff) < 1500 && !m_in_maze &&
        m_pre_lost_straight_dist_mm > 100.0f && eye1 < 350 && eye6 < 350;
    float t_bar_min_straight = hust_hints.force_exit_t_turn ? 10.0f : 120.0f;
    bool ldr_t_bar =
        (m_pre_lost_straight_dist_mm > t_bar_min_straight) && (front_bar_eyes >= 5) &&
        (out_est.norm_filtered[3] >= 450 || out_est.norm_filtered[4] >= 450) &&
        (eye1 >= 220 && eye6 >= 220) && (front_total_mass >= 2100) &&
        (front_left_mass >= 800 && front_right_mass >= 800) &&
        (abs(front_mass_diff) < 1200);
    bool sym_cross =
        !is_bump_strip && !is_inv_cand && !front_inv_cand &&
        !m_inverted_mode && (!m_in_maze || hust_hints.force_exit_t_turn) &&
        (m_recent_inv_exit_dist_mm >= 120.0f) &&
        ((!has_inner_white_gap && front_active >= 5 &&
          front_total_mass >= 3400 && front_left_mass >= 1200 &&
          front_right_mass >= 1200 && abs(front_mass_diff) < 1200 &&
          eye1 > 300 && eye6 > 300) ||
         ldr_t_bar);
    out_est.sym_cross_hit = sym_cross;
    if (sym_cross) {
      if (m_current_state != RobotState::CROSSING_BLANK)
        m_pre_cross_straight_mm = m_pre_lost_straight_dist_mm;
      m_current_state = RobotState::CROSSING_BLANK;
      m_crossing_blank_dist_mm = 0.0f;
      m_recent_cross_dist_mm = 0.0f;
      m_lost_line_dist_mm = 0.0f;
      m_block_gap_after_cross = true;
      m_corner_dir = 0;
      m_maze_clean_straight_mm = 0.0f;
      m_corner_dist_mm = 0.0f;
      m_corner_brake_dist_mm = 0.0f;
      m_pre_lost_straight_dist_mm = 0.0f;
    }
    if (m_current_state == RobotState::CROSSING_BLANK) {
      m_crossing_blank_dist_mm += ds_pos;
      if (m_crossing_blank_dist_mm < CROSSING_BLANK_DIST_MM) {
        out_est.line_pos = 0;
        out_est.line_error = 0;
        out_est.state_suggestion = RobotState::CROSSING_BLANK;
        return true;
      }
      m_current_state = RobotState::RUNNING;
    }
    if (total_mass < LINE_DETECT_SUM_TH || active_eyes == 0) {
      m_lost_line_dist_mm += ds_pos;
      bool is_finish_roll_gap =
          FINISH_STOP_ENABLED && !m_passed_gap_after_inv &&
          m_total_dist_tracked_mm >= FINISH_MIN_TRACK_DIST_MM &&
          m_pre_lost_straight_dist_mm > FINISH_STRAIGHT_MIN_MM &&
          fabsf(m_last_valid_err) < 700.0f;
      if (is_finish_roll_gap && m_corner_dir == 0 &&
          m_lost_line_dist_mm >= FINISH_BOX_LOST_MM) {
        out_est.state_suggestion = RobotState::FINISH_STOP;
        m_current_state = RobotState::FINISH_STOP;
        return false;
      }
      if (m_lost_line_dist_mm > EMERGENCY_STOP_DIST_MM) {
        out_est.state_suggestion = RobotState::EMERGENCY_STOP;
        m_current_state = RobotState::EMERGENCY_STOP;
        return false;
      }
      // On Vong Loai / CK SV, HUST starts ~3460mm after mat_line gaps (via R218 circle)
      bool in_post_loop_hust = isInPostLoopHust() || hust_hints.in_hust_active;
      bool allow_mid_gap =
          !m_in_maze && (is_finish_roll_gap || !in_post_loop_hust);
      float gap_cap = is_finish_roll_gap ? 230.0f : GENERIC_GAP_MAX_MM;
      float max_edge_weight =
          (float)((abs(SENSOR_WEIGHTS[0]) > abs(SENSOR_WEIGHTS[7]))
                      ? abs(SENSOR_WEIGHTS[0])
                      : abs(SENSOR_WEIGHTS[7]));
      float err_gap_lim =
          (m_recent_gap_dist_mm < 220.0f)
              ? (max_edge_weight * 1.05f > 3200.0f ? max_edge_weight * 1.05f
                                                   : 3200.0f)
              : 1200.0f;
      if (allow_mid_gap && !m_block_gap_after_cross &&
          !m_lost_pivot_active && m_corner_dir == 0 &&
          fabsf(m_last_valid_err) < err_gap_lim &&
          m_lost_line_dist_mm < gap_cap) {
        if (m_passed_inv_zone &&
            m_recent_inv_exit_dist_mm > POST_INV_GEAR_DIST_MM &&
            m_recent_gap_dist_mm > 45.0f) {
          if (m_recent_gap_dist_mm < 260.0f) {
            if (m_gear_gap_count < 255)
              m_gear_gap_count++;
          } else {
            m_gear_gap_count = 1;
          }
          if (m_gear_gap_count >= 2)
            m_passed_gap_after_inv = true;
        }
        // Do not rewind loop distance once past mat_line (~400mm)
        if (!m_passed_gap_after_inv || m_recent_gap_dist_mm < 400.0f)
          m_recent_gap_dist_mm = 0.0f;
        out_est.line_pos = 0;
        out_est.line_error = 0;
        out_est.state_suggestion = RobotState::GAP_BRIDGE;
        return true;
      }
      m_overshoot_flag = true;
      m_overshoot_dist_mm = 0.0f;
      m_recent_lost_dist_mm = 0.0f;
      m_corner_brake_dist_mm = 0.0f;
      m_maze_clean_straight_mm = 0.0f;
      if (!m_lost_pivot_active) {
        bool hit_dead_end_t =
            m_block_gap_after_cross &&
            (m_pre_cross_straight_mm >
             (hust_hints.force_exit_t_turn ? 10.0f : 120.0f));
        if (hit_dead_end_t && !hust_hints.force_exit_t_turn)
          m_in_maze = true;
        m_lost_was_sharp_corner = (m_corner_dir != 0) || hit_dead_end_t ||
                                  m_in_maze || hust_hints.force_exit_t_turn;
        m_pre_lost_straight_dist_mm = 0.0f;
        m_lost_pivot_active = true;
        if (hust_hints.forced_lost_dir != 0) {
          m_lost_pivot_dir = hust_hints.forced_lost_dir;
        } else {
          m_lost_pivot_dir =
              hit_dead_end_t
                  ? MAZE_TURN_PREF
                  : ((m_corner_dir != 0)
                         ? m_corner_dir
                         : ((m_last_valid_err >= 0.0f) ? 1 : -1));
        }
      }
      float lost_val = (float)m_lost_pivot_dir * max_edge_weight * LINE_LOSS_GAIN;
      out_est.line_pos = lost_val;
      out_est.line_error = lost_val;
      out_est.state_suggestion = RobotState::LINE_LOST;
      m_current_state = RobotState::LINE_LOST;
      return false;
    }

    m_lost_line_dist_mm = 0.0f;
    m_lost_pivot_active = false;
    m_lost_was_sharp_corner = false;
    if (m_recent_cross_dist_mm >= CROSS_TAIL_HOLD_MM)
      m_block_gap_after_cross = false;
    float pos =
        is_bump_strip ? 0.0f : ((float)weighted_sum / (float)total_mass);
    bool saw_fork = false;
    if (is_bump_strip) {
      m_recent_bump_dist_mm = 0.0f;
      m_corner_dir = 0;
      m_split_cross_resync = true;
    } else if (!m_inverted_mode && !is_inv_cand && !front_inv_cand) {
      int num_clusters = 0;
      float min_c = 1e9f, max_c = -1e9f, min_abs = 1e9f;
      float best_pos = pos, best_dist = 1e9f, center_pos = pos;
      float ref_pos = m_last_valid_err;
      int ci = 0;
      while (ci < 8) {
        if (out_est.norm_filtered[ci] >= 300) {
          num_clusters++;
          int32_t cm = 0;
          int64_t cw = 0;
          while (ci < 8 && out_est.norm_filtered[ci] >= 200) {
            cm += out_est.norm_filtered[ci];
            cw += (int64_t)out_est.norm_filtered[ci] * SENSOR_WEIGHTS[ci];
            ci++;
          }
          if (cm > 0) {
            float cp0 = (float)cw / (float)cm;
            if (cp0 < min_c)
              min_c = cp0;
            if (cp0 > max_c)
              max_c = cp0;
            if (fabsf(cp0) < min_abs) {
              min_abs = fabsf(cp0);
              center_pos = cp0;
            }
            float dd = fabsf(cp0 - ref_pos);
            if (dd < best_dist) {
              best_dist = dd;
              best_pos = cp0;
            }
          }
        } else {
          ci++;
        }
      }
      if (num_clusters >= 2) {
        saw_fork = true;
        out_est.fork_hit = true;
        if (!in_oblique_xcross_zone)
          m_recent_fork_dist_mm = 0.0f;
        // Block gear X-crossing on both long hex3 (~3740-4177mm) and shorter hex3 (~3107+505mm) paths
        bool in_pre_gear_approach =
            !m_in_maze && m_passed_inv_zone && !m_passed_gap_after_inv &&
            ((m_recent_inv_exit_dist_mm > 3850.0f) ||
             (m_recent_inv_exit_dist_mm > 3300.0f &&
              m_pre_lost_straight_dist_mm > 280.0f));
        bool is_y_fork = !in_pre_gear_approach && !in_post_gear_inv_mask &&
                         (min_c < -850.0f) && (max_c > 850.0f) &&
                         (min_abs > 1250.0f) &&
                         (m_recent_lost_dist_mm > 100.0f) &&
                         (m_recent_inv_exit_dist_mm > 120.0f);
        if (is_y_fork)
          m_in_maze = true;
        if (in_oblique_xcross_zone) {
          pos = 0.0f;
        } else if (hust_hints.ignore_right_branch) {
          pos = min_c;
        } else if (hust_hints.ignore_left_branch) {
          pos = max_c;
        } else if (in_loop_corridor) {
          // Stay right on Y/tangent forks; stay centered when center/left cluster meets extreme +4210 wing
          bool is_loop_right_split = (max_c <= 2800.0f) || (min_c >= 1500.0f);
          pos = is_loop_right_split
                    ? max_c
                    : ((min_abs < 1800.0f) ? center_pos : best_pos);
        } else if (in_pre_gear_approach && min_abs < 1500.0f) {
          // Keep straight across oblique X-crossing (2840, 1584): main_diag exits left,
          // so prefer centered cluster or inner-right cluster (straight_hex_to_gear) over left pull
          pos = (min_abs < 800.0f) ? center_pos
                                   : ((max_c > 0.0f && max_c < 2200.0f) ? max_c : center_pos);
        } else if (m_in_maze) {
          m_maze_clean_straight_mm = 0.0f;
          pos = (MAZE_TURN_PREF > 0) ? max_c : min_c;
        } else {
          pos = best_pos;
        }
        // Only clear corner latch on true opposite-side forks or oblique X-crossing;
        // preserve m_corner_dir when curved wing + front eyes form two same-side clusters (e.g. [1.11....])
        if (in_oblique_xcross_zone || (min_c < 0.0f && max_c > 0.0f)) {
          m_corner_dir = 0;
        }
        m_split_cross_resync = true;
      }
      if (in_oblique_xcross_zone && (saw_fork || active_eyes >= 3)) {
        pos = 0.0f;
        m_corner_dir = 0;
        m_split_cross_resync = true;
      }
    }
    bool suppress_xcross_corner =
        in_oblique_xcross_zone && (saw_fork || active_eyes >= 3);
    out_est.line_pos = pos;
    out_est.line_error = pos;
    m_last_valid_err = pos;
    m_avg_curve_err = 0.94f * m_avg_curve_err + 0.06f * pos;
    m_pre_lost_straight_dist_mm += ds_pos;
    if (m_in_maze) {
      if (!saw_fork && active_eyes <= 3 && fabsf(pos) < 700.0f) {
        m_maze_clean_straight_mm += ds_pos;
        if (m_maze_clean_straight_mm > 320.0f)
          m_in_maze = false;
      } else {
        m_maze_clean_straight_mm = 0.0f;
      }
    }
    out_est.state_suggestion = RobotState::RUNNING;
    m_current_state = RobotState::RUNNING;

    bool left_corner_hit =
        (front_bar_eyes >= 4 && front_bar_left >= 3 && eye1 >= 260 &&
         eye6 < 180 && front_mass_diff >= 1000) ||
        (active_eyes >= 4 && left_count >= 3 && eye0 > 350 && eye7 < 200 &&
         mass_diff >= 1400);
    bool right_corner_hit =
        (front_bar_eyes >= 4 && front_bar_right >= 3 && eye6 >= 260 &&
         eye1 < 180 && (-front_mass_diff) >= 1000) ||
        (active_eyes >= 4 && right_count >= 3 && eye7 > 350 && eye0 < 200 &&
         (-mass_diff) >= 1400);
    bool solid_left_t_bar =
        (front_bar_eyes >= 4 && front_bar_left >= 3 && eye1 >= 260 &&
         eye6 < 180 && front_mass_diff >= 900);
    out_est.left_branch_hit = solid_left_t_bar || (!saw_fork && left_corner_hit);

    // On HUST straight legs with side T-branches (x=2558, h_2285_s, h_2145_s, v_857, v_271),
    // keep tracking the center/straight line instead of letting the perpendicular branch yank the nose.
    bool center_line_present =
        (out_est.norm_filtered[2] >= 350 || out_est.norm_filtered[3] >= 350 ||
         out_est.norm_filtered[4] >= 350 || out_est.norm_filtered[5] >= 350);
    bool ignore_left_now =
        hust_hints.ignore_left_branch && left_corner_hit && center_line_present;
    bool force_left_exit_stub =
        hust_hints.force_exit_t_turn && (hust_hints.forced_lost_dir < 0);
    bool ignore_right_now =
        hust_hints.ignore_right_branch && right_corner_hit &&
        (center_line_present || force_left_exit_stub);
    if (ignore_left_now || ignore_right_now) {
      int i0 = ignore_left_now ? 2 : 1;
      int i1 = ignore_left_now ? 6 : (force_left_exit_stub ? 4 : 5);
      uint32_t cm = 0;
      int64_t cw = 0;
      for (int i = i0; i <= i1; ++i) {
        cm += out_est.norm_filtered[i];
        cw += (int64_t)out_est.norm_filtered[i] * SENSOR_WEIGHTS[i];
      }
      if (cm >= LINE_DETECT_SUM_TH) {
        pos = (float)cw / (float)cm;
        out_est.line_pos = pos;
        out_est.line_error = pos;
        m_last_valid_err = pos;
      }
      if (ignore_left_now)
        left_corner_hit = false;
      if (ignore_right_now)
        right_corner_hit = false;
    }

    if (is_bump_strip || front_inv_cand || suppress_xcross_corner) {
      m_corner_dir = 0;
    } else if (left_corner_hit) {
      m_corner_dir = -1;
      m_corner_dist_mm = 0.0f;
      m_corner_brake_dist_mm = 0.0f;
    } else if (right_corner_hit) {
      m_corner_dir = 1;
      m_corner_dist_mm = 0.0f;
      m_corner_brake_dist_mm = 0.0f;
    } else if (m_corner_dir != 0) {
      m_corner_dist_mm += ds_pos;
      if (m_corner_dist_mm > 95.0f ||
          (active_eyes <= 2 && pos * (float)m_corner_dir < -1800.0f)) {
        m_corner_dir = 0;
      } else if (active_eyes <= 2 && fabsf(pos) < 1250.0f &&
                 m_corner_dist_mm > 40.0f) {
        m_corner_dir = 0;
      } else if (active_eyes <= 3 && fabsf(pos) < 600.0f &&
                 m_corner_dist_mm > 40.0f) {
        m_corner_dir = 0;
      }
    }
    if (m_overshoot_flag) {
      m_overshoot_dist_mm += ds_pos;
      if (m_overshoot_dist_mm >= OVERSHOOT_DAMP_DIST_MM || fabsf(pos) < 700.0f)
        m_overshoot_flag = false;
    }
    return true;
  }

private:
  void resetTrackingState() {
    m_last_valid_err = 0.0f;
    m_lost_line_dist_mm = 0.0f;
    m_overshoot_dist_mm = 0.0f;
    m_overshoot_flag = false;
    m_corner_dir = 0;
    m_corner_dist_mm = 0.0f;
    m_recent_lost_dist_mm = 999.0f;
    m_corner_brake_dist_mm = 999.0f;
    m_pre_lost_straight_dist_mm = 0.0f;
    m_block_gap_after_cross = false;
    m_lost_pivot_active = false;
    m_lost_pivot_dir = 0;
    m_lost_was_sharp_corner = false;
    m_in_maze = false;
    m_maze_clean_straight_mm = 0.0f;
    m_inverted_mode = false;
    m_inv_enter_ticks = 0;
    m_inv_exit_ticks = 0;
    m_current_state = RobotState::RUNNING;
  }
  bool isInPostLoopHust() const {
    return m_passed_gap_after_inv &&
           (m_recent_gap_dist_mm >= POST_LOOP_HUST_MIN_MM);
  }
  bool inPostGearZone(float min_dist_mm, float max_dist_mm = 3450.0f) const {
    return m_passed_gap_after_inv && !m_in_maze &&
           (m_recent_gap_dist_mm >= min_dist_mm) &&
           (m_recent_gap_dist_mm < max_dist_mm);
  }
  uint16_t m_adc_min[8], m_adc_max[8], m_temporal_history[8][3];
  uint16_t m_calib_bak_min[8], m_calib_bak_max[8];
  uint8_t m_hist_idx, m_calib_valid_mask, m_calib_bak_mask = 0,
                                          m_calib_sample_cnt = 0;
  bool m_filter_primed;
  float m_last_valid_err, m_lost_line_dist_mm,
      m_crossing_blank_dist_mm, m_overshoot_dist_mm;
  float m_corner_dist_mm, m_recent_cross_dist_mm, m_recent_lost_dist_mm,
      m_corner_brake_dist_mm;
  float m_pre_lost_straight_dist_mm, m_recent_gap_dist_mm,
      m_recent_bump_dist_mm, m_recent_fork_dist_mm = 999.0f, m_avg_curve_err;
  bool m_overshoot_flag, m_inverted_mode, m_lost_pivot_active,
      m_block_gap_after_cross,
      m_split_cross_resync = false, m_lost_was_sharp_corner = false,
      m_in_maze = false, m_inv_straight_exit = false,
      m_passed_inv_zone = false, m_passed_gap_after_inv = false;
  float m_total_dist_tracked_mm = 0.0f, m_maze_clean_straight_mm = 0.0f,
        m_pre_cross_straight_mm = 0.0f;
  int8_t m_corner_dir, m_lost_pivot_dir;
  uint8_t m_inv_enter_ticks, m_inv_exit_ticks, m_gear_gap_count = 0;
  float m_recent_inv_exit_dist_mm;
  RobotState m_current_state;
};

#if USE_REAL_ROBOT_PINOUT
static_assert(PIN_ENC_L_A < 32 && PIN_ENC_L_B < 32 && PIN_ENC_R_A < 32 &&
                  PIN_ENC_R_B < 32,
              "QEM GPIO_IN_REG requires pins < 32");
static volatile int32_t s_qem_cnt_L = 0, s_qem_cnt_R = 0;
static volatile uint8_t s_qem_state_L = 0, s_qem_state_R = 0;
static portMUX_TYPE s_qem_mux = portMUX_INITIALIZER_UNLOCKED;
DRAM_ATTR static const int8_t QEM_LUT[16] = {0,  -1, 1, 0, 1, 0, 0,  -1,
                                             -1, 0,  0, 1, 0, 1, -1, 0};
void IRAM_ATTR ISR_Exp_Enc_L() {
  portENTER_CRITICAL_ISR(&s_qem_mux);
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t c = (((in >> PIN_ENC_L_A) & 1U) << 1) | ((in >> PIN_ENC_L_B) & 1U);
  s_qem_cnt_L += QEM_LUT[(s_qem_state_L << 2) | c];
  s_qem_state_L = c;
  portEXIT_CRITICAL_ISR(&s_qem_mux);
}
void IRAM_ATTR ISR_Exp_Enc_R() {
  portENTER_CRITICAL_ISR(&s_qem_mux);
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t c = (((in >> PIN_ENC_R_A) & 1U) << 1) | ((in >> PIN_ENC_R_B) & 1U);
  s_qem_cnt_R += QEM_LUT[(s_qem_state_R << 2) | c];
  s_qem_state_R = c;
  portEXIT_CRITICAL_ISR(&s_qem_mux);
}
#endif

class MotorEncoder {
public:
  MotorEncoder()
      : m_v_meas_L(0), m_v_meas_R(0), m_last_ds_L(0), m_last_ds_R(0),
        m_total_dist_mm(0), m_curr_pwmL(0), m_curr_pwmR(0) {}
  void init() {
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_BIN2, OUTPUT);
    pinMode(PIN_PWMA, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT);
    if (PIN_STBY >= 0) {
      pinMode((uint8_t)PIN_STBY, OUTPUT);
      digitalWrite((uint8_t)PIN_STBY, HIGH);
    }
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
#if defined(ESP_ARDUINO_VERSION) &&                                            \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    ledcSetup(LEDC_CH_LEFT, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(LEDC_CH_RIGHT, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(PIN_PWMA, LEDC_CH_LEFT);
    ledcAttachPin(PIN_PWMB, LEDC_CH_RIGHT);
#endif
#if USE_REAL_ROBOT_PINOUT
    pinMode(PIN_ENC_L_A, INPUT_PULLUP);
    pinMode(PIN_ENC_L_B, INPUT_PULLUP);
    pinMode(PIN_ENC_R_A, INPUT_PULLUP);
    pinMode(PIN_ENC_R_B, INPUT_PULLUP);
    s_qem_state_L =
        (uint8_t)((digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B));
    s_qem_state_R =
        (uint8_t)((digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B));
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), ISR_Exp_Enc_L, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), ISR_Exp_Enc_L, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), ISR_Exp_Enc_R, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), ISR_Exp_Enc_R, CHANGE);
#else
    initPCNTUnit(0, PIN_ENC_L_A, PIN_ENC_L_B);
    initPCNTUnit(1, PIN_ENC_R_A, PIN_ENC_R_B);
#endif
    resetOdometry();
    coast();
  }
  void resetOdometry() {
#if USE_REAL_ROBOT_PINOUT
    portENTER_CRITICAL(&s_qem_mux);
    s_qem_cnt_L = 0;
    s_qem_cnt_R = 0;
    portEXIT_CRITICAL(&s_qem_mux);
#else
    pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_counter_clear(PCNT_UNIT_1);
#endif
    m_v_meas_L = 0;
    m_v_meas_R = 0;
    m_last_ds_L = 0;
    m_last_ds_R = 0;
    m_total_dist_mm = 0;
    m_curr_pwmL = 0;
    m_curr_pwmR = 0;
  }
  void readOdometry(float dt, float &out_vL, float &out_vR, float &out_ds) {
    if (!(dt > 0.0f))
      dt = CONTROL_DT_SEC;
    int16_t pulses_L = 0, pulses_R = 0;
#if USE_REAL_ROBOT_PINOUT
    portENTER_CRITICAL(&s_qem_mux);
    pulses_L = (int16_t)(s_qem_cnt_L * ENC_L_SIGN);
    pulses_R = (int16_t)(s_qem_cnt_R * ENC_R_SIGN);
    s_qem_cnt_L = 0;
    s_qem_cnt_R = 0;
    portEXIT_CRITICAL(&s_qem_mux);
#else
    pcnt_get_counter_value(PCNT_UNIT_0, &pulses_L);
    pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_get_counter_value(PCNT_UNIT_1, &pulses_R);
    pcnt_counter_clear(PCNT_UNIT_1);
    pulses_L *= ENC_L_SIGN;
    pulses_R *= ENC_R_SIGN;
#endif
    float ds_L = (float)pulses_L * MM_PER_PULSE_4X;
    float ds_R = (float)pulses_R * MM_PER_PULSE_4X;
    m_last_ds_L = ds_L;
    m_last_ds_R = ds_R;
    m_v_meas_L = 0.70f * m_v_meas_L + 0.30f * ((ds_L * 0.001f) / dt);
    m_v_meas_R = 0.70f * m_v_meas_R + 0.30f * ((ds_R * 0.001f) / dt);
    out_vL = m_v_meas_L;
    out_vR = m_v_meas_R;
    out_ds = (ds_L + ds_R) * 0.5f;
    m_total_dist_mm += out_ds;
  }
  float getLastDsL() const { return m_last_ds_L; }
  float getLastDsR() const { return m_last_ds_R; }
  void setOutput(int16_t target_pwmL, int16_t target_pwmR, float dt,
                 float slew_rate = PWM_SLEW_RATE_MAX,
                 float diff_slew_rate = -1.0f) {
    if (!(dt > 0.0f))
      dt = CONTROL_DT_SEC;
    if (diff_slew_rate < 0.0f || fabsf(diff_slew_rate - slew_rate) < 1.0f) {
      float max_chg = slew_rate * dt;
      m_curr_pwmL +=
          constrain((float)target_pwmL - m_curr_pwmL, -max_chg, max_chg);
      m_curr_pwmR +=
          constrain((float)target_pwmR - m_curr_pwmR, -max_chg, max_chg);
    } else {
      float curr_c = 0.5f * (m_curr_pwmL + m_curr_pwmR);
      float curr_d = 0.5f * (m_curr_pwmL - m_curr_pwmR);
      float targ_c = 0.5f * ((float)target_pwmL + (float)target_pwmR);
      float targ_d = 0.5f * ((float)target_pwmL - (float)target_pwmR);
      float max_c = slew_rate * dt;
      float max_d = diff_slew_rate * dt;
      float next_c = curr_c + constrain(targ_c - curr_c, -max_c, max_c);
      float next_d = curr_d + constrain(targ_d - curr_d, -max_d, max_d);
      m_curr_pwmL =
          constrain(next_c + next_d, (float)-PWM_MAX_DUTY, (float)PWM_MAX_DUTY);
      m_curr_pwmR =
          constrain(next_c - next_d, (float)-PWM_MAX_DUTY, (float)PWM_MAX_DUTY);
    }
    setMotorRaw(
        PIN_AIN1, PIN_AIN2, LEDC_CH_LEFT,
        (int16_t)constrain((int32_t)m_curr_pwmL, -PWM_MAX_DUTY, PWM_MAX_DUTY));
    setMotorRaw(
        PIN_BIN1, PIN_BIN2, LEDC_CH_RIGHT,
        (int16_t)constrain((int32_t)m_curr_pwmR, -PWM_MAX_DUTY, PWM_MAX_DUTY));
  }
  void activeBrake() {
    m_curr_pwmL = 0;
    m_curr_pwmR = 0;
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, HIGH);
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, HIGH);
#if defined(ESP_ARDUINO_VERSION) &&                                            \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcWrite(PIN_PWMA, PWM_MAX_DUTY);
    ledcWrite(PIN_PWMB, PWM_MAX_DUTY);
#else
    ledcWrite(LEDC_CH_LEFT, PWM_MAX_DUTY);
    ledcWrite(LEDC_CH_RIGHT, PWM_MAX_DUTY);
#endif
  }
  void coast() {
    m_curr_pwmL = 0;
    m_curr_pwmR = 0;
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
#if defined(ESP_ARDUINO_VERSION) &&                                            \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcWrite(PIN_PWMA, 0);
    ledcWrite(PIN_PWMB, 0);
#else
    ledcWrite(LEDC_CH_LEFT, 0);
    ledcWrite(LEDC_CH_RIGHT, 0);
#endif
  }
  float getTotalDistance() const { return m_total_dist_mm; }
  float getCurrPwmL() const { return m_curr_pwmL; }
  float getCurrPwmR() const { return m_curr_pwmR; }

private:
  void initPCNTUnit(uint8_t unit_id, int pinA, int pinB) {
    pcnt_unit_t unit = (pcnt_unit_t)unit_id;
    pcnt_config_t cfg0 = {};
    cfg0.pulse_gpio_num = pinA;
    cfg0.ctrl_gpio_num = pinB;
    cfg0.channel = PCNT_CHANNEL_0;
    cfg0.unit = unit;
    cfg0.pos_mode = PCNT_COUNT_DEC;
    cfg0.neg_mode = PCNT_COUNT_INC;
    cfg0.lctrl_mode = PCNT_MODE_KEEP;
    cfg0.hctrl_mode = PCNT_MODE_REVERSE;
    cfg0.counter_h_lim = 30000;
    cfg0.counter_l_lim = -30000;
    pcnt_unit_config(&cfg0);

    pcnt_config_t cfg1 = {};
    cfg1.pulse_gpio_num = pinB;
    cfg1.ctrl_gpio_num = pinA;
    cfg1.channel = PCNT_CHANNEL_1;
    cfg1.unit = unit;
    cfg1.pos_mode = PCNT_COUNT_INC;
    cfg1.neg_mode = PCNT_COUNT_DEC;
    cfg1.lctrl_mode = PCNT_MODE_KEEP;
    cfg1.hctrl_mode = PCNT_MODE_REVERSE;
    cfg1.counter_h_lim = 30000;
    cfg1.counter_l_lim = -30000;
    pcnt_unit_config(&cfg1);

    pcnt_set_filter_value(unit, 100);
    pcnt_filter_enable(unit);
    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
  }
  void setMotorRaw(uint8_t in1, uint8_t in2, uint8_t ledc_ch, int16_t pwm_val) {
    uint8_t pwm_pin = (ledc_ch == LEDC_CH_LEFT) ? PIN_PWMA : PIN_PWMB;
    (void)pwm_pin;
    (void)ledc_ch;
    uint32_t duty = (uint32_t)abs(pwm_val);
    if (duty > (uint32_t)PWM_MAX_DUTY)
      duty = (uint32_t)PWM_MAX_DUTY;
    if (pwm_val > 0) {
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
    } else if (pwm_val < 0) {
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
    } else {
      digitalWrite(in1, LOW);
      digitalWrite(in2, LOW);
      duty = 0;
    }
#if defined(ESP_ARDUINO_VERSION) &&                                            \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcWrite(pwm_pin, duty);
#else
    ledcWrite(ledc_ch, duty);
#endif
  }
  float m_v_meas_L, m_v_meas_R, m_last_ds_L, m_last_ds_R, m_total_dist_mm,
      m_curr_pwmL, m_curr_pwmR;
};

class CascadeController {
public:
  CascadeController()
      : m_kp_base(DEFAULT_KP_BASE), m_kp_nonlin(DEFAULT_KP_NONLIN),
        m_kd_line(DEFAULT_KD_LINE), m_alpha_d(DEFAULT_ALPHA_EMA_D),
        m_v_max(DEFAULT_V_MAX), m_v_min(DEFAULT_V_MIN),
        m_k_curve_spd(DEFAULT_K_CURVE_SPD), m_k_rate_spd(DEFAULT_K_RATE_SPD),
        m_prev_line_pos(0), m_filtered_deriv(0), m_kappa_filt(0),
        m_abs_kappa_filt(0), m_bend_sev(0), m_launch_v(0), m_v_base_slewed(0),
        m_kwin_ds_diff_mm(0), m_kwin_ds_sum_mm(0), m_first_run(true),
        m_maxspeed_mode(false) {
    applyDynamicProfile(SPEED_PROFILES[0]);
  }

  void init() {
    m_pid_vel_L.init(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR, 0, 1.0f, -PWM_MAX_DUTY,
                     PWM_MAX_DUTY, MOTOR_INTEGRAL_LIMIT);
    m_pid_vel_R.init(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR, 0, 1.0f, -PWM_MAX_DUTY,
                     PWM_MAX_DUTY, MOTOR_INTEGRAL_LIMIT);
    reset();
  }
  void reset() {
    m_prev_line_pos = 0;
    m_filtered_deriv = 0;
    m_kappa_filt = 0;
    m_abs_kappa_filt = 0;
    m_bend_sev = 0;
    m_launch_v = 0.0f;
    m_v_base_slewed = 0.0f;
    resetKappaWindow();
    m_first_run = true;
    m_pid_vel_L.reset();
    m_pid_vel_R.reset();
  }
  void setMaxspeedMode(bool enabled) { m_maxspeed_mode = enabled; }
  void resyncLinePosition(float pos) {
    m_prev_line_pos = pos;
    m_filtered_deriv = 0;
    m_first_run = false;
  }
  void resyncAfterOverride(float pos, float v_meas_mps) {
    reset();
    float v_seed = constrain(v_meas_mps, 0.0f, m_v_max);
    m_launch_v = v_seed;
    m_v_base_slewed = v_seed;
    resyncLinePosition(pos);
  }
  void dampIntegrals(float scale) {
    m_pid_vel_L.setIntegral(m_pid_vel_L.getIntegral() * scale);
    m_pid_vel_R.setIntegral(m_pid_vel_R.getIntegral() * scale);
  }
  void setOuterGains(float kp_base, float kp_nonlin, float kd_line,
                     float alpha_d) {
    m_kp_base = kp_base;
    m_kp_nonlin = kp_nonlin;
    m_kd_line = kd_line;
    m_alpha_d = alpha_d;
  }
  void setInnerGains(float kp_motor, float ki_motor) {
    m_pid_vel_L.setGains(kp_motor, ki_motor, 0);
    m_pid_vel_R.setGains(kp_motor, ki_motor, 0);
  }
  void setSpeedLimits(float v_min, float v_max) {
    m_v_min = v_min;
    m_v_max = v_max;
  }
  void setKCurveSpd(float k_curve) { m_k_curve_spd = k_curve; }
  void applyDynamicProfile(const SpeedProfile &prof) {
    m_a_lat_max = prof.a_lat_max;
    m_brake_win_mm = prof.brake_win_mm;
    m_straight_release_mm = prof.straight_release_mm;
    m_pwm_slew_max = prof.pwm_slew_max;
    m_corner_cap = prof.corner_cap;
    m_gap_speed = prof.gap_speed;
    m_maze_cap = prof.maze_cap;
    m_gear_cap = prof.gear_cap;
    m_edge_cap = prof.edge_cap;
    m_inv_cap = prof.inv_cap;
    m_sharp_pivot_diff = prof.sharp_pivot_diff;
  }
  float getPwmSlewMax() const { return m_pwm_slew_max; }
  float getKpBase() const { return m_kp_base; }
  float getKpNonlin() const { return m_kp_nonlin; }
  float getKdLine() const { return m_kd_line; }
  float getVMin() const { return m_v_min; }
  float getVMax() const { return m_v_max; }
  float getKCurveSpd() const { return m_k_curve_spd; }
  float getKpMotor() const { return m_pid_vel_L.getKp(); }
  float getKiMotor() const { return m_pid_vel_L.getKi(); }
  float getKappaFilt() const { return m_kappa_filt; }

  void update(const ControlInput &in, ControlOutput &out) {
    out.release_corner_brake = false;
    float dt = (in.dt > 0.0f) ? in.dt : CONTROL_DT_SEC;
    if (in.fsm_state == RobotState::RUNNING && in.ds_step_mm > 0.0f &&
        (in.v_meas_L + in.v_meas_R) > 0.20f) {
      if (in.ds_step_mm > 0.25f) {
        float k_inst =
            constrain(((in.ds_L - in.ds_R) / WHEEL_TRACK_MM) /
                          (in.ds_step_mm * 0.001f),
                      -15.0f, 15.0f);
        m_kappa_filt = 0.92f * m_kappa_filt + 0.08f * k_inst;
      }
      // Integrate differential wheel travel over a 12 mm spatial window so 1-ms
      // encoder quantization pulses do not masquerade as curvature on straights.
      m_kwin_ds_diff_mm += (in.ds_L - in.ds_R);
      m_kwin_ds_sum_mm += in.ds_step_mm;
      if (m_kwin_ds_sum_mm >= 12.0f) {
        float k_win = constrain(
            (m_kwin_ds_diff_mm / WHEEL_TRACK_MM) / (m_kwin_ds_sum_mm * 0.001f),
            -15.0f, 15.0f);
        float k_abs = fabsf(k_win);
        float k_rel_alpha = (k_abs < 0.8f) ? 0.32f : 0.16f;
        m_abs_kappa_filt =
            (k_abs >= m_abs_kappa_filt)
                ? (m_abs_kappa_filt + 0.55f * (k_abs - m_abs_kappa_filt))
                : (m_abs_kappa_filt + k_rel_alpha * (k_abs - m_abs_kappa_filt));
        resetKappaWindow();
      }
    } else if (in.fsm_state == RobotState::LINE_LOST) {
      resetKappaWindow();
      m_kappa_filt *= 0.96f;
      m_abs_kappa_filt *= 0.98f;
    }

    float e_norm = in.line_error * 0.001f;
    float kp_eff = m_kp_base + m_kp_nonlin * (e_norm * e_norm);
    float abs_err = fabsf(in.line_error);
    if (abs_err > 2000.0f) {
      kp_eff *= 1.0f + 0.45f * constrain((abs_err - 2000.0f) / 2220.0f,
                                         0.0f, 1.0f);
    }
    if (m_first_run) {
      m_prev_line_pos = in.line_pos;
      m_filtered_deriv = 0;
      float v_seed = fmaxf(0.0f, 0.5f * (in.v_meas_L + in.v_meas_R));
      m_launch_v = v_seed;
      m_v_base_slewed = v_seed;
      m_first_run = false;
    }
    float pos_rate = (in.line_pos - m_prev_line_pos) / dt;
    m_prev_line_pos = in.line_pos;
    m_filtered_deriv = constrain(
        m_alpha_d * (m_kd_line * pos_rate) + (1.0f - m_alpha_d) * m_filtered_deriv,
        -0.42f, 0.42f);
    // Deadbanded, smoothed-attack / distance-based slow-release bend severity
    float sev_raw = constrain((abs_err - 250.0f) / 2150.0f, 0.0f, 1.0f);
    float sev_rel = constrain(in.ds_step_mm / 50.0f, 0.004f, 0.25f);
    float sev_alpha = (sev_raw >= m_bend_sev) ? 0.08f : sev_rel;
    m_bend_sev += sev_alpha * (sev_raw - m_bend_sev);
    if (in.ctx.overshoot_damped && abs_err < 1400.0f && m_bend_sev < 0.45f)
      kp_eff *= 0.78f;
    float delta_v_cmd =
        constrain(kp_eff * in.line_error + m_filtered_deriv, -1.15f, 1.15f);
    if (in.fsm_state != RobotState::LINE_LOST) {
      float accel = (m_launch_v < LAUNCH_SLEW_HANDOFF_MPS)
                        ? LAUNCH_ACCEL_MPS2
                        : LAUNCH_POST_ACCEL_MPS2;
      m_launch_v = fminf(m_v_max, m_launch_v + accel * dt);
    }
    float v_base;
    if (in.fsm_state == RobotState::LINE_LOST) {
      m_v_base_slewed = fmaxf(0.0f, 0.5f * (in.v_meas_L + in.v_meas_R));
      v_base = in.ctx.lost_was_sharp_corner ? -0.08f : V_PIVOT_BASE;
      float v_piv =
          in.ctx.lost_was_sharp_corner ? m_sharp_pivot_diff : V_PIVOT_DIFF;
      delta_v_cmd = ((in.line_pos >= 0.0f) ? 1.0f : -1.0f) * v_piv;
    } else if (in.fsm_state == RobotState::CROSSING_BLANK ||
               in.fsm_state == RobotState::GAP_BRIDGE) {
      resetKappaWindow();
      m_filtered_deriv = 0.0f;
      delta_v_cmd = (in.fsm_state == RobotState::GAP_BRIDGE)
                        ? constrain(0.00018f * (0.5f * in.ctx.avg_curve_err +
                                                0.5f * in.ctx.last_valid_err),
                                    -0.18f, 0.18f)
                        : 0.0f;
      float avg_int =
          0.5f * (m_pid_vel_L.getIntegral() + m_pid_vel_R.getIntegral());
      m_pid_vel_L.setIntegral(avg_int);
      m_pid_vel_R.setIntegral(avg_int);
      v_base = (in.fsm_state == RobotState::GAP_BRIDGE)
                   ? constrain(m_gap_speed, m_v_min, m_v_max)
                   : constrain(m_corner_cap, m_v_min, m_v_max);
      if (v_base > m_launch_v)
        v_base = m_launch_v;
    } else {
      v_base = constrain(m_v_max - m_k_curve_spd * abs_err -
                             m_k_rate_spd * fabsf(m_filtered_deriv),
                         m_v_min, m_v_max);
      if (m_bend_sev > 0.22f) {
        float v_bend =
            m_v_max - (m_bend_sev - 0.22f) * (m_v_max - m_v_min) * 0.78f;
        if (v_bend < v_base)
          v_base = (v_bend > m_v_min) ? v_bend : m_v_min;
      }
      float k_eff = fmaxf(fabsf(m_kappa_filt), m_abs_kappa_filt);
      if (k_eff > 1.2f) {
        float v_curve_cap = sqrtf(m_a_lat_max / k_eff);
        float eff_cap = (m_v_min > v_curve_cap) ? m_v_min : v_curve_cap;
        if (eff_cap < v_base)
          v_base = eff_cap;
      }
      bool straight_sprint =
          m_maxspeed_mode && !in.ctx.in_maze && !in.ctx.in_hex_zone &&
          !in.ctx.in_gear_zone && !in.ctx.junction_slow && !in.inverted_mode &&
          !(in.map_profile_active && in.map_brake_ahead) &&
          in.ctx.pre_lost_straight_dist_mm > m_straight_release_mm &&
          abs_err < 520.0f && k_eff < 0.90f && m_bend_sev < 0.28f &&
          in.ctx.corner_dir == 0;
      float corner_brake_dist = in.ctx.corner_brake_dist_mm;
      if (straight_sprint ||
          (!in.ctx.in_hex_zone && !in.ctx.in_gear_zone &&
           !in.ctx.junction_slow &&
           in.ctx.pre_lost_straight_dist_mm > m_straight_release_mm &&
           abs_err < 650.0f && k_eff < 0.9f &&
           in.ctx.corner_dir == 0)) {
        corner_brake_dist = 999.0f;
        out.release_corner_brake = true;
      }
      if (straight_sprint) {
        v_base = m_v_max;
      }
      // Map profile chi lam tran giam toc nhin truoc an toan (khong vuot rao cua)
      if (in.map_profile_active) {
        float map_lim = (m_v_min > in.map_v_ref_mps) ? m_v_min : in.map_v_ref_mps;
        if (map_lim < v_base)
          v_base = map_lim;
      }
      if (in.ctx.in_maze || in.ctx.in_hex_zone) {
        float maze_lim = (m_v_min > m_maze_cap) ? m_v_min : m_maze_cap;
        if (maze_lim < v_base)
          v_base = maze_lim;
      }
      if (in.ctx.in_gear_zone) {
        float gear_lim = (m_v_min > m_gear_cap) ? m_v_min : m_gear_cap;
        if (gear_lim < v_base)
          v_base = gear_lim;
      }
      float edge_lim = in.ctx.in_maze ? V_CORNER_MAX : m_edge_cap;
      if (abs_err > 2600.0f && edge_lim < v_base)
        v_base = edge_lim;
      if (in.ctx.in_maze && abs_err > 3000.0f && v_base > MAZE_WING_VBASE_CAP)
        v_base = MAZE_WING_VBASE_CAP;
      if (in.ctx.recent_bump_dist_mm < 130.0f) {
        float bump_lim = fmaxf(0.65f, m_corner_cap);
        float bump_cap = (m_v_min > bump_lim) ? m_v_min : bump_lim;
        if (bump_cap < v_base)
          v_base = bump_cap;
      }
      if ((in.inverted_mode && k_eff < 1.6f) ||
          (in.ctx.inv_straight_exit && in.ctx.recent_inv_exit_dist_mm < 140.0f)) {
        float inv_cap = (m_v_min > m_inv_cap) ? m_v_min : m_inv_cap;
        if (inv_cap < v_base)
          v_base = inv_cap;
      }
      float brake_window_mm = (in.ctx.recent_gap_dist_mm < 900.0f)
                                  ? fminf(140.0f, m_brake_win_mm)
                                  : m_brake_win_mm;
      if (in.ctx.corner_dir != 0 || corner_brake_dist < brake_window_mm ||
          in.ctx.junction_slow) {
        float eff_corner_cap =
            (m_v_min > m_corner_cap) ? m_v_min : m_corner_cap;
        if (eff_corner_cap < v_base)
          v_base = eff_corner_cap;
      }
      // On v2 OptB chassis (L=106.6mm), slow tight corners inside HUST while sprinting straights
      if (in.ctx.in_post_loop_hust && !straight_sprint &&
          (in.ctx.corner_dir != 0 ||
           corner_brake_dist < fminf(110.0f, brake_window_mm) ||
           abs_err > 1500.0f)) {
        float hust_cap = (m_v_min > HUST_V2_CORNER_CAP_MPS)
                             ? m_v_min
                             : HUST_V2_CORNER_CAP_MPS;
        if (hust_cap < v_base)
          v_base = hust_cap;
      }
      if (in.ctx.post_inv_gap_cap) {
        float gap_lim = constrain(m_gap_speed, m_v_min, m_v_max);
        if (gap_lim < v_base)
          v_base = gap_lim;
      }
      if (v_base > m_launch_v)
        v_base = m_launch_v;
      // Allow controlled inner-wheel braking on tight outer-edge corners / gear teeth
      float rev_allow =
          (abs_err > 1600.0f)
              ? (0.22f * constrain((abs_err - 1600.0f) / 1400.0f, 0.0f, 1.0f))
              : 0.0f;
      if (in.ctx.in_maze && abs_err > 3000.0f)
        rev_allow = MAZE_WING_REV_ALLOW;
      float max_diff_track = v_base + rev_allow;
      delta_v_cmd = constrain(delta_v_cmd, -max_diff_track, max_diff_track);
    }
    if (in.fsm_state != RobotState::LINE_LOST) {
      if (v_base > m_v_base_slewed) {
        float fwd_accel = (m_v_base_slewed < LAUNCH_SLEW_HANDOFF_MPS)
                              ? LAUNCH_ACCEL_MPS2
                              : LAUNCH_POST_ACCEL_MPS2;
        v_base = fminf(v_base, m_v_base_slewed + fwd_accel * dt);
      }
      m_v_base_slewed = v_base;
    }
    out.v_base_cmd = v_base;
    float v_L_target = v_base + delta_v_cmd;
    float v_R_target = v_base - delta_v_cmd;
    // Differential steering desaturation: shed excess from outer wheel onto inner wheel braking
    if (in.fsm_state != RobotState::LINE_LOST) {
      if (v_L_target > V_WHEEL_SAT_MPS) {
        v_R_target = constrain(v_R_target - (v_L_target - V_WHEEL_SAT_MPS),
                               -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
        v_L_target = V_WHEEL_SAT_MPS;
      } else if (v_R_target > V_WHEEL_SAT_MPS) {
        v_L_target = constrain(v_L_target - (v_R_target - V_WHEEL_SAT_MPS),
                               -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
        v_R_target = V_WHEEL_SAT_MPS;
      }
      v_L_target = constrain(v_L_target, -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
      v_R_target = constrain(v_R_target, -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
    }
    out.v_L_cmd = v_L_target;
    out.v_R_cmd = v_R_target;

    float v_meas_avg = 0.5f * (in.v_meas_L + in.v_meas_R);
    // Chi gioi han common-mode luc xuat phat tu 0 de chong boc dau;
    // KHONG tai kich hoat giua duong sau LINE_LOST va LUON giu differential slew nhanh de lai sat line
    bool soft_launch_slew =
        (m_launch_v < LAUNCH_SLEW_HANDOFF_MPS) && (v_meas_avg < 0.25f) &&
        (in.fsm_state == RobotState::RUNNING) && !in.ctx.in_maze &&
        (in.ctx.corner_dir == 0);
    float run_slew_max = soft_launch_slew
                             ? fminf(m_pwm_slew_max, LAUNCH_PWM_SLEW_MAX)
                             : m_pwm_slew_max;
    out.eff_slew_rate =
        (in.fsm_state == RobotState::LINE_LOST)
            ? (in.ctx.lost_was_sharp_corner ? 28000.0f : 24000.0f)
            : ((in.ctx.recent_lost_dist_mm < 60.0f || in.ctx.in_maze)
                   ? 24000.0f
                   : run_slew_max);
    out.eff_diff_slew_rate =
        (in.fsm_state == RobotState::LINE_LOST) ? out.eff_slew_rate : m_pwm_slew_max;
    // Dung m_pwm_slew_max cho anti-windup de khong bop lai vi sai khi xuat phat
    computeWheelPwmOnly(v_L_target, v_R_target, in.v_meas_L, in.v_meas_R,
                        in.curr_pwm_L, in.curr_pwm_R, in.bat_voltage, dt,
                        m_pwm_slew_max, out.pwm_L, out.pwm_R);
  }

  void computeWheelPwmOnly(float v_L_target, float v_R_target, float v_meas_L,
                           float v_meas_R, float curr_pwm_L, float curr_pwm_R,
                           float bat_voltage, float dt, float slew_max,
                           int16_t &pwm_L, int16_t &pwm_R) {
    auto calc_ff = [](float v_ref) -> float {
      if (fabsf(v_ref) > 0.01f)
        return ((v_ref > 0.0f) ? 1.0f : -1.0f) * MOTOR_DEADZONE_PWM +
               MOTOR_KV_FF * v_ref;
      return 0.0f;
    };
    float bat_comp = (bat_voltage >= V_BAT_MIN_SAFE)
                         ? (V_BAT_NOMINAL / bat_voltage)
                         : 1.0f;
    float max_delta = slew_max * dt;
    float u_L = m_pid_vel_L.compute(v_L_target, v_meas_L, dt,
                                    calc_ff(v_L_target), curr_pwm_L - max_delta,
                                    curr_pwm_L + max_delta, bat_comp);
    float u_R = m_pid_vel_R.compute(v_R_target, v_meas_R, dt,
                                    calc_ff(v_R_target), curr_pwm_R - max_delta,
                                    curr_pwm_R + max_delta, bat_comp);
    pwm_L = (int16_t)constrain((int32_t)(u_L * bat_comp), -PWM_MAX_DUTY,
                               PWM_MAX_DUTY);
    pwm_R = (int16_t)constrain((int32_t)(u_R * bat_comp), -PWM_MAX_DUTY,
                               PWM_MAX_DUTY);
  }

private:
  void resetKappaWindow() {
    m_kwin_ds_diff_mm = 0.0f;
    m_kwin_ds_sum_mm = 0.0f;
  }
  float m_kp_base, m_kp_nonlin, m_kd_line, m_alpha_d, m_v_max, m_v_min,
      m_k_curve_spd, m_k_rate_spd;
  float m_a_lat_max, m_brake_win_mm, m_straight_release_mm, m_pwm_slew_max,
      m_corner_cap, m_gap_speed, m_maze_cap, m_gear_cap, m_edge_cap, m_inv_cap,
      m_sharp_pivot_diff;
  float m_prev_line_pos, m_filtered_deriv, m_kappa_filt, m_abs_kappa_filt,
      m_bend_sev, m_launch_v, m_v_base_slewed, m_kwin_ds_diff_mm,
      m_kwin_ds_sum_mm;
  bool m_first_run, m_maxspeed_mode;
  DiscretePID m_pid_vel_L, m_pid_vel_R;
};

static Preferences s_prefs;
class StorageNVS {
public:
  void init() { s_prefs.begin("line_bot_log", false); }
  static uint32_t calcFletcher32(const uint8_t *p, size_t len) {
    uint32_t sum1 = 0xffff, sum2 = 0xffff;
    while (len) {
      size_t tlen = len > 359 ? 359 : len;
      len -= tlen;
      do {
        sum1 += *p++;
        sum2 += sum1;
      } while (--tlen);
      sum1 = (sum1 & 0xffff) + (sum1 >> 16);
      sum2 = (sum2 & 0xffff) + (sum2 >> 16);
    }
    sum1 = (sum1 & 0xffff) + (sum1 >> 16);
    sum2 = (sum2 & 0xffff) + (sum2 >> 16);
    return (sum2 << 16) | sum1;
  }
  static uint32_t calculateChecksum(const NVS_ConfigPacket &pkt) {
    return calcFletcher32(reinterpret_cast<const uint8_t *>(&pkt),
                          offsetof(NVS_ConfigPacket, crc));
  }
  static uint32_t calculateMapChecksum(const MapProfilePacket &pkt) {
    return calcFletcher32(reinterpret_cast<const uint8_t *>(&pkt),
                          offsetof(MapProfilePacket, crc));
  }
  void getDefaults(NVS_ConfigPacket &pkt) {
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = NVS_MAGIC_SIGNATURE;
    for (int i = 0; i < 8; ++i) {
      pkt.adc_min[i] = 350;
      pkt.adc_max[i] = 3600;
    }
    pkt.kp_base = DEFAULT_KP_BASE;
    pkt.kp_nonlin = DEFAULT_KP_NONLIN;
    pkt.kd_line = DEFAULT_KD_LINE;
    pkt.kp_motor = DEFAULT_KP_MOTOR;
    pkt.ki_motor = DEFAULT_KI_MOTOR;
    pkt.v_max = DEFAULT_V_MAX;
    pkt.v_min = DEFAULT_V_MIN;
    pkt.k_curve_spd = DEFAULT_K_CURVE_SPD;
    pkt.speed_mode = static_cast<uint8_t>(DEFAULT_SPEED_MODE);
    pkt.crc = calculateChecksum(pkt);
  }
  bool load(NVS_ConfigPacket &pkt) {
    if (!s_prefs.isKey("config_pkt")) {
      getDefaults(pkt);
      return false;
    }
    NVS_ConfigPacket loaded;
    if (s_prefs.getBytes("config_pkt", &loaded, sizeof(loaded)) !=
            sizeof(loaded) ||
        loaded.magic != NVS_MAGIC_SIGNATURE ||
        loaded.crc != calculateChecksum(loaded)) {
      getDefaults(pkt);
      return false;
    }
    pkt = loaded;
    return true;
  }
  bool save(const NVS_ConfigPacket &pkt) {
    NVS_ConfigPacket to_save = pkt;
    to_save.magic = NVS_MAGIC_SIGNATURE;
    to_save.crc = calculateChecksum(to_save);
    return s_prefs.putBytes("config_pkt", &to_save, sizeof(to_save)) ==
           sizeof(to_save);
  }
  bool loadMapProfile(MapProfilePacket &pkt) {
    if (!s_prefs.isKey("map_prof")) {
      memset(&pkt, 0, sizeof(pkt));
      return false;
    }
    if (s_prefs.getBytes("map_prof", &pkt, sizeof(pkt)) != sizeof(pkt) ||
        pkt.magic != MAP_LOG_MAGIC ||
        pkt.count < MAP_LOG_MIN_POINTS ||
        pkt.count > MAP_LOG_MAX_POINTS ||
        pkt.lm_gear_gap_count > 4U ||
        pkt.crc != calculateMapChecksum(pkt)) {
      memset(&pkt, 0, sizeof(pkt));
      return false;
    }
    return true;
  }
  bool saveMapProfile(const MapProfilePacket &pkt) {
    static MapProfilePacket to_save;
    to_save = pkt;
    to_save.magic = MAP_LOG_MAGIC;
    to_save.crc = calculateMapChecksum(to_save);
    return s_prefs.putBytes("map_prof", &to_save, sizeof(to_save)) ==
           sizeof(to_save);
  }
  bool clearMapProfile() {
    if (!s_prefs.isKey("map_prof"))
      return true;
    return s_prefs.remove("map_prof");
  }
};

#ifdef USE_OLED_SSD1306
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
static Adafruit_SSD1306 s_display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
#endif
static portMUX_TYPE s_telem_mux = portMUX_INITIALIZER_UNLOCKED;
static RobotTelemetry s_telem_snapshot = {};

class UIDisplay {
public:
  UIDisplay()
      : m_bat_voltage(12.0f), m_calib_state(HIGH), m_start_state(HIGH),
        m_mode_state(HIGH), m_last_debounce(0), m_start_press_ms(0),
        m_mode_press_ms(0), m_start_long_fired(false),
        m_wait_start_release(false), m_mode_long_fired(false),
        m_btn_mode_long(false), m_btn_calib(false), m_btn_start(false),
        m_btn_mode(false), m_oled_ok(false), m_mode_blink_count(0),
        m_mode_blink_start_ms(0), m_last_oled_ms(0),
        m_last_oled_state(RobotState::EMERGENCY_STOP) {}
  void init() {
    pinMode(PIN_BTN_CALIB, INPUT_PULLUP);
    pinMode(PIN_BTN_START, INPUT_PULLUP);
    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    if (PIN_LED >= 0) {
      pinMode((uint8_t)PIN_LED, OUTPUT);
      digitalWrite((uint8_t)PIN_LED, LOW);
    }
#if ENABLE_BAT_ADC
    pinMode(PIN_BAT_ADC, INPUT);
#endif
#ifdef USE_OLED_SSD1306
    m_oled_ok = s_display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
    if (!m_oled_ok)
      m_oled_ok = s_display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
    if (m_oled_ok) {
      s_display.setTextWrap(false);
      s_display.clearDisplay();
      s_display.setTextColor(SSD1306_WHITE);
      s_display.setTextSize(1);
      s_display.setCursor(6, 20);
      s_display.println(F("FINAL-SV 1kHz"));
      s_display.setCursor(16, 36);
      s_display.println(F("VL53L0X READY"));
      s_display.display();
    }
#endif
  }
  static void publishTelemetry(const RobotTelemetry &data) {
    portENTER_CRITICAL(&s_telem_mux);
    s_telem_snapshot = data;
    portEXIT_CRITICAL(&s_telem_mux);
  }
  static void fetchTelemetry(RobotTelemetry &out) {
    portENTER_CRITICAL(&s_telem_mux);
    out = s_telem_snapshot;
    portEXIT_CRITICAL(&s_telem_mux);
  }
  float updateBatteryVoltage() {
#if ENABLE_BAT_ADC
    uint32_t mv = analogReadMilliVolts(PIN_BAT_ADC);
    float v_inst = ((float)mv * 3.0f) * 0.001f;
    if (v_inst > 5.0f && v_inst < 14.0f) {
      portENTER_CRITICAL(&s_telem_mux);
      m_bat_voltage = 0.90f * m_bat_voltage + 0.10f * v_inst;
      portEXIT_CRITICAL(&s_telem_mux);
    }
#endif
    return getBatteryVoltage();
  }
  float getBatteryVoltage() const {
    portENTER_CRITICAL(&s_telem_mux);
    float v = m_bat_voltage;
    portEXIT_CRITICAL(&s_telem_mux);
    return v;
  }
  void triggerModeBlink(SpeedMode spd) {
    m_mode_blink_count = static_cast<uint8_t>(spd) + 1U;
    if (m_mode_blink_count < 1 || m_mode_blink_count > 4)
      m_mode_blink_count = 2;
    m_mode_blink_start_ms = millis();
  }
  void triggerLearnBlink(bool on) {
    m_mode_blink_count = on ? 5U : 2U;
    m_mode_blink_start_ms = millis();
  }
  void scanButtons(bool is_idle, bool is_stopped) {
    uint32_t now = millis();
    if (now - m_last_debounce < 30)
      return;
    m_last_debounce = now;
    uint8_t c = digitalRead(PIN_BTN_CALIB), s = digitalRead(PIN_BTN_START),
            m = digitalRead(PIN_BTN_MODE);
    if (is_idle && m_calib_state == HIGH && c == LOW)
      m_btn_calib = true;
    if (!is_idle) {
      if (m_start_state == HIGH && s == LOW) {
        m_btn_start = true;
      }
      if (s == LOW)
        m_wait_start_release = true;
      m_start_long_fired = false;
    } else if (m_wait_start_release) {
      if (s == HIGH)
        m_wait_start_release = false;
      m_start_long_fired = false;
    } else {
      if (m_start_state == HIGH && s == LOW) {
        m_start_press_ms = now;
        m_start_long_fired = false;
      } else if (m_start_state == LOW && s == LOW) {
        if (!m_start_long_fired && (now - m_start_press_ms >= 900UL)) {
          m_start_long_fired = true;
          m_btn_calib = true;
        }
      } else if (m_start_state == LOW && s == HIGH) {
        if (!m_start_long_fired) {
          m_btn_start = true;
        }
        m_start_long_fired = false;
      }
    }
    if (!is_stopped) {
      m_mode_long_fired = false;
    } else if (m_mode_state == HIGH && m == LOW) {
      m_mode_press_ms = now;
      m_mode_long_fired = false;
    } else if (m_mode_state == LOW && m == LOW) {
      if (!m_mode_long_fired && (now - m_mode_press_ms >= 900UL)) {
        m_mode_long_fired = true;
        m_btn_mode_long = true;
      }
    } else if (m_mode_state == LOW && m == HIGH) {
      if (!m_mode_long_fired) {
        m_btn_mode = true;
      }
      m_mode_long_fired = false;
    }
    m_calib_state = c;
    m_start_state = s;
    m_mode_state = m;
  }
  void updateStatusLed(RobotState state, SpeedMode spd, bool arming = false) {
    (void)spd;
    if (PIN_LED < 0)
      return;
    uint32_t now = millis();
    if (arming || state == RobotState::CALIBRATING) {
      m_mode_blink_count = 0;
      digitalWrite((uint8_t)PIN_LED, ((now / 90UL) % 2) ? HIGH : LOW);
    } else if (isStoppedState(state)) {
      if (m_mode_blink_count > 0) {
        const uint32_t step_ms = 200UL; // 200ms sang + 200ms tat moi phat
        uint32_t elapsed = now - m_mode_blink_start_ms;
        uint32_t total_ms = (uint32_t)m_mode_blink_count * (step_ms * 2UL);
        if (elapsed < total_ms) {
          digitalWrite((uint8_t)PIN_LED,
                       ((elapsed % (step_ms * 2UL)) < step_ms) ? HIGH : LOW);
          return;
        }
        m_mode_blink_count = 0;
      }
      uint8_t idle_level = (state == RobotState::EMERGENCY_STOP)
                               ? (((now / 250UL) % 2) ? HIGH : LOW)
                               : LOW;
      digitalWrite((uint8_t)PIN_LED, idle_level);
    } else {
      m_mode_blink_count = 0;
      digitalWrite((uint8_t)PIN_LED, HIGH);
    }
  }
  bool wasCalibPressed() {
    bool ev = m_btn_calib;
    m_btn_calib = false;
    return ev;
  }
  bool wasStartPressed() {
    bool ev = m_btn_start;
    m_btn_start = false;
    return ev;
  }
  bool wasModePressed() {
    bool ev = m_btn_mode;
    m_btn_mode = false;
    return ev;
  }
  bool wasModeLongPressed() {
    bool ev = m_btn_mode_long;
    m_btn_mode_long = false;
    return ev;
  }
  void renderOLED(const RobotTelemetry &telem) {
#ifdef USE_OLED_SSD1306
    if (!m_oled_ok)
      return;
    bool is_static = (telem.state == RobotState::IDLE ||
                      telem.state == RobotState::FINISH_STOP ||
                      telem.state == RobotState::EMERGENCY_STOP);
    uint32_t now = millis();
    bool state_changed = (telem.state != m_last_oled_state);
    if (!state_changed) {
      if (!is_static)
        return;
      if (now - m_last_oled_ms < 150UL)
        return;
    }
    m_last_oled_ms = now;
    m_last_oled_state = telem.state;

    const char *spd_str =
        (telem.speed_mode == SpeedMode::CHAM)
            ? "CHAM"
            : ((telem.speed_mode == SpeedMode::NHANH)
                   ? "NHANH"
                   : ((telem.speed_mode == SpeedMode::MAX) ? "MAX" : "VUA"));
    const char *st_str = "RUN";
    if (telem.state == RobotState::IDLE)
      st_str = "IDLE";
    else if (telem.state == RobotState::CALIBRATING)
      st_str = "CALIB";
    else if (telem.state == RobotState::FINISH_STOP)
      st_str = "FINISH";
    else if (telem.state == RobotState::EMERGENCY_STOP)
      st_str = "E-STOP";

    s_display.clearDisplay();
    s_display.setTextSize(1);
    s_display.setTextColor(SSD1306_WHITE);
    s_display.setCursor(0, 0);
    s_display.printf("FIN %-5s [%s]", spd_str, st_str);
    s_display.setCursor(0, 14);
    s_display.printf("D:%.0fmm E:%+.0f", telem.total_dist_mm, telem.line_error);
    s_display.setCursor(0, 28);
    s_display.printf("V:%.2f L:%.2f R:%.2f", telem.v_base_cmd, telem.v_L_meas,
                     telem.v_R_meas);
    s_display.setCursor(0, 48);
    s_display.print("[S]Run/Cal [M]Mode");
    s_display.display();
#else
    (void)telem;
#endif
  }
  void streamTelemetryCSV(const RobotTelemetry &telem) {
    Serial.printf("CSV,%lu,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%.2f,%u\n",
                  (unsigned long)telem.loop_count, telem.total_dist_mm,
                  telem.line_error, telem.v_base_cmd, telem.v_L_cmd,
                  telem.v_R_cmd, telem.v_L_meas, telem.v_R_meas,
                  (int)telem.pwm_L, (int)telem.pwm_R, telem.bat_voltage,
                  (unsigned)telem.state);
  }

private:
  float m_bat_voltage;
  uint8_t m_calib_state, m_start_state, m_mode_state;
  uint32_t m_last_debounce, m_start_press_ms, m_mode_press_ms;
  bool m_start_long_fired, m_wait_start_release, m_mode_long_fired,
      m_btn_mode_long;
  bool m_btn_calib, m_btn_start, m_btn_mode, m_oled_ok;
  uint8_t m_mode_blink_count;
  uint32_t m_mode_blink_start_ms;
  uint32_t m_last_oled_ms;
  RobotState m_last_oled_state;
};

static SensorArray g_sensor_array;
static MotorEncoder g_motor_encoder;
static CascadeController g_cascade_ctrl;
static StorageNVS g_storage_nvs;
static UIDisplay g_ui_display;
static TrackMapLearner g_map_learner;

static volatile RobotState g_sys_state = RobotState::IDLE;
static volatile SpeedMode g_speed_mode = DEFAULT_SPEED_MODE;
static SpeedMode g_pending_speed_mode = DEFAULT_SPEED_MODE;
static bool g_learn_mode = false;
static bool g_req_start_run = false;
static bool g_req_stop_run = false;
static bool g_req_calib = false;
static bool g_req_apply_mode = false;
static bool g_req_save_mode = false;
static bool g_req_log_mode = false;
static bool g_req_log_calib = false;
static bool g_request_nvs_save = false;
static bool g_req_map_save = false;
static portMUX_TYPE s_ctrl_cmd_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_nvs_mux = portMUX_INITIALIZER_UNLOCKED;
static NVS_ConfigPacket s_nvs_snapshot = {};
static MapProfilePacket s_map_nvs_snapshot = {};
static uint32_t g_calib_start_ms = 0;
static uint32_t g_calib_phase3_ms = 0;
static float g_calib_theta_rad = 0.0f;
static uint8_t g_calib_phase = 0;
static bool g_calib_enc_active = false;

static void captureNvsSnapshot() {
  NVS_ConfigPacket pkt;
  g_storage_nvs.getDefaults(pkt);
  g_sensor_array.getCalibration(pkt.adc_min, pkt.adc_max);
  pkt.kp_base = g_cascade_ctrl.getKpBase();
  pkt.kp_nonlin = g_cascade_ctrl.getKpNonlin();
  pkt.kd_line = g_cascade_ctrl.getKdLine();
  pkt.kp_motor = g_cascade_ctrl.getKpMotor();
  pkt.ki_motor = g_cascade_ctrl.getKiMotor();
  pkt.v_min = g_cascade_ctrl.getVMin();
  pkt.v_max = g_cascade_ctrl.getVMax();
  pkt.k_curve_spd = g_cascade_ctrl.getKCurveSpd();
  portENTER_CRITICAL(&s_ctrl_cmd_mux);
  pkt.speed_mode = static_cast<uint8_t>(g_speed_mode);
  portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  portENTER_CRITICAL(&s_nvs_mux);
  s_nvs_snapshot = pkt;
  portEXIT_CRITICAL(&s_nvs_mux);
}

static void logSpeedModeSerial(SpeedMode mode) {
  uint8_t idx = (static_cast<uint8_t>(mode) <= 3)
                    ? static_cast<uint8_t>(mode)
                    : static_cast<uint8_t>(DEFAULT_SPEED_MODE);
  const SpeedProfile &prof = SPEED_PROFILES[idx];
  Serial.printf(
      "[MODE] Speed=%s (vMin=%.2f, vMax=%.2f, Kp=%.5f, Kd=%.6f, Kcurv=%.5f)\n",
      prof.name, prof.v_min, prof.v_max, prof.kp_base, prof.kd_line,
      prof.k_curve_spd);
}

static void applySpeedMode(SpeedMode mode, bool save_nvs = false,
                           bool log_serial = true) {
  uint8_t idx = (static_cast<uint8_t>(mode) <= 3)
                    ? static_cast<uint8_t>(mode)
                    : static_cast<uint8_t>(DEFAULT_SPEED_MODE);
  SpeedMode safe_mode = static_cast<SpeedMode>(idx);
  portENTER_CRITICAL(&s_ctrl_cmd_mux);
  g_speed_mode = safe_mode;
  portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  const SpeedProfile &prof = SPEED_PROFILES[idx];
  g_cascade_ctrl.setOuterGains(prof.kp_base, DEFAULT_KP_NONLIN, prof.kd_line,
                               DEFAULT_ALPHA_EMA_D);
  g_cascade_ctrl.setSpeedLimits(prof.v_min, prof.v_max);
  g_cascade_ctrl.setKCurveSpd(prof.k_curve_spd);
  g_cascade_ctrl.applyDynamicProfile(prof);
  g_cascade_ctrl.setMaxspeedMode(safe_mode == SpeedMode::MAX);
  if (log_serial) {
    logSpeedModeSerial(safe_mode);
  } else {
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    g_req_log_mode = true;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  }
  if (save_nvs) {
    captureNvsSnapshot();
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    g_request_nvs_save = true;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  }
}

static void requestSpeedModeFromUI(SpeedMode mode, bool save_nvs) {
  portENTER_CRITICAL(&s_ctrl_cmd_mux);
  g_pending_speed_mode = mode;
  g_req_save_mode = save_nvs;
  g_req_apply_mode = true;
  portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  g_ui_display.triggerModeBlink(mode);
}

class TofObstacleSensor {
public:
  TofObstacleSensor()
      : m_ok(false), m_avoid_active(false), m_dist_mm(TOF_INVALID_DIST_MM),
        m_trig_dist_mm(TOF_INVALID_DIST_MM), m_near_count(0), m_med_idx(0),
        m_last_poll_ms(0), m_last_near_ms(0), m_last_valid_ms(0) {
    m_med_buf[0] = m_med_buf[1] = m_med_buf[2] = TOF_INVALID_DIST_MM;
  }

  static inline bool isValidRangeReading(int8_t i2c_status, uint16_t raw_mm,
                                         uint8_t range_status) {
#if ENABLE_VL53L0X
    return (i2c_status == (int8_t)VL53L0X_ERROR_NONE) && (raw_mm != 0xFFFFU) &&
           (range_status == 0U);
#else
    return (i2c_status == 0) && (raw_mm != 0xFFFFU) && (range_status == 0U);
#endif
  }

  bool init() {
    reset();
#if ENABLE_VL53L0X
    m_ok = m_lox.begin(TOF_I2C_ADDR, false, &Wire,
                       Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
    if (m_ok) {
      Wire.setClock(100000);
      bool budget_ok =
          m_lox.setMeasurementTimingBudgetMicroSeconds(TOF_TIMING_BUDGET_US);
      m_ok = budget_ok &&
             m_lox.startRangeContinuous((uint16_t)TOF_POLL_PERIOD_MS);
    }
#else
    m_ok = false;
#endif
    return m_ok;
  }

  void checkBootFovWarning() {
#if ENABLE_VL53L0X
    if (!m_ok)
      return;
    uint32_t t0 = millis();
    uint8_t samples = 0;
    while ((millis() - t0) < 250UL && samples < 4U) {
      if (m_lox.isRangeComplete()) {
        uint16_t raw = m_lox.readRangeResult();
        bool valid = isValidRangeReading((int8_t)m_lox.Status, raw,
                                         m_lox.readRangeStatus());
        updateSample(raw, valid, millis());
        samples++;
        if (valid && m_dist_mm < TOF_BOOT_FOV_WARN_MM) {
          Serial.printf(
              "[TOF][WARN] Boot FoV=%umm (<%umm) - kiem tra day/nap truoc chan tia VL53L0X!\n",
              (unsigned)m_dist_mm, (unsigned)TOF_BOOT_FOV_WARN_MM);
          break;
        }
      }
      delay(5);
    }
    reset();
#endif
  }

  void reset() {
    m_avoid_active = false;
    m_dist_mm = TOF_INVALID_DIST_MM;
    m_trig_dist_mm = TOF_INVALID_DIST_MM;
    m_near_count = 0;
    m_med_idx = 0;
    m_med_buf[0] = m_med_buf[1] = m_med_buf[2] = TOF_INVALID_DIST_MM;
    m_last_poll_ms = 0;
    m_last_near_ms = 0;
    m_last_valid_ms = 0;
  }

  void setSensorOkForTest(bool ok) { m_ok = ok; }

  // Doc non-blocking tren Core 0 de khong bao gio chan vong 1000 Hz tren Core 1
  void poll(uint32_t now_ms) {
#if ENABLE_VL53L0X
    if (!m_ok || (now_ms - m_last_poll_ms) < TOF_TASK_DELAY_MS)
      return;
    m_last_poll_ms = now_ms;
    if (m_lox.isRangeComplete()) {
      uint16_t raw = m_lox.readRangeResult();
      bool valid = isValidRangeReading((int8_t)m_lox.Status, raw,
                                       m_lox.readRangeStatus());
      updateSample(raw, valid, now_ms);
    } else {
      if (m_avoid_active && (now_ms - m_last_near_ms) > TOF_AVOID_HOLD_MS) {
        m_avoid_active = false;
        m_trig_dist_mm = TOF_INVALID_DIST_MM;
      }
      if (m_last_valid_ms != 0 &&
          (now_ms - m_last_valid_ms) > TOF_STALE_TIMEOUT_MS) {
        m_dist_mm = TOF_INVALID_DIST_MM;
        m_near_count = 0;
        m_med_idx = 0;
        m_med_buf[0] = m_med_buf[1] = m_med_buf[2] = TOF_INVALID_DIST_MM;
        m_last_valid_ms = 0;
      }
    }
#else
    (void)now_ms;
#endif
  }

  void updateSample(uint16_t raw_mm, bool valid_read, uint32_t now_ms) {
    if (!m_ok) {
      m_avoid_active = false;
      m_near_count = 0;
      m_med_idx = 0;
      m_med_buf[0] = m_med_buf[1] = m_med_buf[2] = TOF_INVALID_DIST_MM;
      m_dist_mm = TOF_INVALID_DIST_MM;
      m_trig_dist_mm = TOF_INVALID_DIST_MM;
      return;
    }
    bool in_range =
        valid_read && (raw_mm >= TOF_MIN_VALID_MM) && (raw_mm <= TOF_MAX_VALID_MM);
    if (in_range) {
      int32_t adj = (int32_t)raw_mm + (int32_t)TOF_OFFSET_MM;
      uint16_t adj_mm = (uint16_t)constrain(adj, 0, (int32_t)TOF_MAX_VALID_MM);
      m_med_buf[m_med_idx] = adj_mm;
      m_med_idx = (uint8_t)((m_med_idx + 1U) % 3U);
      m_dist_mm =
          SensorArray::medianOf3(m_med_buf[0], m_med_buf[1], m_med_buf[2]);
      m_last_valid_ms = now_ms;
      if (m_dist_mm <= TOF_AVOID_TRIG_MM) {
        if (m_near_count < TOF_AVOID_DEBOUNCE)
          m_near_count++;
        if (m_near_count >= TOF_AVOID_DEBOUNCE) {
          m_avoid_active = true;
          m_trig_dist_mm = m_dist_mm;
          m_last_near_ms = now_ms;
        }
      } else {
        m_near_count = 0;
      }
    } else {
      m_med_buf[m_med_idx] = TOF_INVALID_DIST_MM;
      m_med_idx = (uint8_t)((m_med_idx + 1U) % 3U);
      m_near_count = 0;
      m_dist_mm = TOF_INVALID_DIST_MM;
    }
    if (m_avoid_active && (now_ms - m_last_near_ms) > TOF_AVOID_HOLD_MS) {
      m_avoid_active = false;
      m_trig_dist_mm = TOF_INVALID_DIST_MM;
    }
  }

  TofStatus getStatus() const {
    return {m_ok, m_avoid_active, m_ok && (m_near_count >= 2U), m_dist_mm,
            m_trig_dist_mm};
  }

private:
#if ENABLE_VL53L0X
  Adafruit_VL53L0X m_lox;
#endif
  bool m_ok;
  bool m_avoid_active;
  uint16_t m_dist_mm;
  uint16_t m_trig_dist_mm;
  uint16_t m_med_buf[3];
  uint8_t m_near_count;
  uint8_t m_med_idx;
  uint32_t m_last_poll_ms;
  uint32_t m_last_near_ms;
  uint32_t m_last_valid_ms;
};

// State machine ne Chuong ngai vat O30 bang odometry 2D cuc bo (x_rel, y_rel, theta_rel)
// co bu khoang cach phat hien trig_dist_mm de on dinh tren 4 cap toc do & 9.0..11.1V.
class ObstacleBypassController {
public:
  ObstacleBypassController() { reset(); }

  void reset() {
    m_phase = BypassPhase::IDLE;
    m_x_rel_mm = 0.0f;
    m_y_rel_mm = 0.0f;
    m_theta_rel_rad = 0.0f;
    m_trig_dist_mm = (float)TOF_AVOID_TRIG_MM;
    m_obs_x_rel_mm = 0.0f;
    m_seg_dist_mm = 0.0f;
    m_rearm_dist_mm = 0.0f;
  }

  bool isActive() const {
    return m_phase != BypassPhase::IDLE && m_phase != BypassPhase::DONE &&
           m_phase != BypassPhase::ABORT;
  }
  bool isDone() const { return m_phase == BypassPhase::DONE; }
  BypassPhase getPhase() const { return m_phase; }

  BypassCmd update(bool avoid_armed, bool tof_ok, bool tof_trigger,
                   uint16_t trig_dist_mm, float ds_L_mm, float ds_R_mm,
                   bool line_seen) {
    BypassCmd cmd = {false, false, false, 0.0f, 0.0f};
    if (m_phase == BypassPhase::ABORT)
      return cmd;
    if (m_phase == BypassPhase::DONE) {
      // Tu mo khoa lai cho cam bien VL53L0X sau quang duong an toan va khong con vat can truoc mat
      m_rearm_dist_mm += fabsf(0.5f * (ds_L_mm + ds_R_mm));
      if (!tof_trigger && m_rearm_dist_mm >= BYPASS_REARM_DIST_MM) {
        m_phase = BypassPhase::IDLE;
        m_rearm_dist_mm = 0.0f;
      }
      return cmd;
    }

    if (m_phase == BypassPhase::IDLE) {
      if (!(avoid_armed && tof_ok && tof_trigger))
        return cmd;
      m_phase = BypassPhase::TURN_OUT;
      m_x_rel_mm = 0.0f;
      m_y_rel_mm = 0.0f;
      m_theta_rel_rad = 0.0f;
      m_trig_dist_mm = constrain((float)trig_dist_mm, BYPASS_MIN_TRIG_MM,
                                 (float)TOF_AVOID_TRIG_MM);
      m_obs_x_rel_mm = m_trig_dist_mm + TOF_MOUNT_FWD_MM + OBS_RADIUS_MM;
      m_seg_dist_mm = 0.0f;
      m_rearm_dist_mm = 0.0f;
    }

    float ds_avg_mm = 0.5f * (ds_L_mm + ds_R_mm);
    float dtheta_rad = (ds_R_mm - ds_L_mm) / WHEEL_TRACK_MM; // + = re trai (CCW)
    float mid_th_rad = m_theta_rel_rad + 0.5f * dtheta_rad;
    m_x_rel_mm += ds_avg_mm * cosf(mid_th_rad);
    m_y_rel_mm += ds_avg_mm * sinf(mid_th_rad);
    m_theta_rel_rad += dtheta_rad;
    m_seg_dist_mm += fabsf(ds_avg_mm);

    // Chuan hoa dau goc theo huong ne (BYPASS_SIDE_DIR = +1: re phai -> theta am)
    constexpr float out_sign = (BYPASS_SIDE_DIR >= 0) ? -1.0f : 1.0f;
    float lat_out_mm = m_y_rel_mm * out_sign;
    float th_out_rad = m_theta_rel_rad * out_sign;

    auto set_turn = [&](float turn_dir_out, float v_base,
                        float turn_diff = BYPASS_TURN_DIFF_MPS) {
      float diff = turn_dir_out * (-out_sign) * turn_diff;
      cmd.v_L_cmd = constrain(v_base + diff, -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
      cmd.v_R_cmd = constrain(v_base - diff, -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
    };

    switch (m_phase) {
    case BypassPhase::TURN_OUT:
      if (th_out_rad >= BYPASS_ANGLE_RAD) {
        m_phase = BypassPhase::PASS_OUT;
        m_seg_dist_mm = 0.0f;
      } else {
        // Neu phat hien vat can o cu ly rat gan (< 240mm), siet ban kinh re de tranh va cham
        float v_out = BYPASS_SPEED_MPS;
        float d_out = BYPASS_TURN_DIFF_MPS;
        if (m_trig_dist_mm < BYPASS_CLOSE_TRIG_MM) {
          float frac = constrain((BYPASS_CLOSE_TRIG_MM - m_trig_dist_mm) /
                                     (BYPASS_CLOSE_TRIG_MM - BYPASS_MIN_TRIG_MM),
                                 0.0f, 1.0f);
          v_out = BYPASS_SPEED_MPS -
                  frac * (BYPASS_SPEED_MPS - BYPASS_CLOSE_VBASE_MIN);
          d_out = BYPASS_TURN_DIFF_MPS +
                  frac * (BYPASS_CLOSE_TURN_DIFF - BYPASS_TURN_DIFF_MPS);
        }
        set_turn(1.0f, v_out, d_out);
      }
      break;
    case BypassPhase::PASS_OUT:
      if (lat_out_mm >= BYPASS_LATERAL_MM) {
        m_phase = BypassPhase::ALIGN_PARALLEL;
        m_seg_dist_mm = 0.0f;
      } else {
        cmd.v_L_cmd = BYPASS_SPEED_MPS;
        cmd.v_R_cmd = BYPASS_SPEED_MPS;
      }
      break;
    case BypassPhase::ALIGN_PARALLEL:
      if (th_out_rad <= 0.0f) {
        m_phase = BypassPhase::STRAIGHT_PAST;
        m_seg_dist_mm = 0.0f;
      } else {
        set_turn(-1.0f, BYPASS_SPEED_MPS);
      }
      break;
    case BypassPhase::STRAIGHT_PAST:
      if (m_x_rel_mm >= m_obs_x_rel_mm + BYPASS_PASS_MARGIN_MM) {
        m_phase = BypassPhase::TURN_IN;
        m_seg_dist_mm = 0.0f;
      } else {
        cmd.v_L_cmd = BYPASS_SPEED_MPS;
        cmd.v_R_cmd = BYPASS_SPEED_MPS;
      }
      break;
    case BypassPhase::TURN_IN:
      if (th_out_rad <= -BYPASS_EARLY_REJOIN_RAD && line_seen) {
        m_phase = BypassPhase::DONE;
        cmd.finished = true;
        return cmd;
      }
      if (th_out_rad <= -BYPASS_REJOIN_ANGLE_RAD) {
        m_phase = BypassPhase::SEEK_LINE;
        m_seg_dist_mm = 0.0f;
      } else {
        set_turn(-1.0f, BYPASS_SPEED_MPS);
      }
      break;
    case BypassPhase::SEEK_LINE:
      if (m_seg_dist_mm >= BYPASS_SEEK_MIN_MM && line_seen) {
        m_phase = BypassPhase::DONE;
        cmd.finished = true;
        return cmd;
      }
      if (m_seg_dist_mm > BYPASS_SEEK_MAX_MM) {
        m_phase = BypassPhase::ABORT;
        cmd.abort = true;
        return cmd;
      }
      {
        float v_seek = BYPASS_SPEED_MPS * BYPASS_SEEK_SPEED_SCALE;
        if (m_seg_dist_mm >= BYPASS_SEEK_CURVE_START_MM) {
          set_turn(-1.0f, v_seek, BYPASS_SEEK_CURVE_DIFF);
        } else {
          cmd.v_L_cmd = v_seek;
          cmd.v_R_cmd = v_seek;
        }
      }
      break;
    default:
      break;
    }
    cmd.active = (m_phase != BypassPhase::DONE && m_phase != BypassPhase::ABORT);
    return cmd;
  }

private:
  BypassPhase m_phase;
  float m_x_rel_mm, m_y_rel_mm, m_theta_rel_rad, m_trig_dist_mm,
      m_obs_x_rel_mm, m_seg_dist_mm, m_rearm_dist_mm;
};

static TofObstacleSensor g_tof_sensor;
static ObstacleBypassController g_obstacle_bypass;

// Dieu huong lo trinh HUST theo duong ve cua nguoi dung:
// Top T+S -> re TRAI 90o xuong v_1428 (giua U|S) -> re PHAI 90o day U ->
// luon vom duoi chu H (duoi thanh ngang 144mm) -> re TRAI 90o xuong 5 go giam toc & Finish.
class HustRouteNavigator {
public:
  HustRouteNavigator() { reset(); }

  void reset() {
    m_phase = HustRoutePhase::IDLE;
    m_seg_dist_mm = 0.0f;
    m_post_t_dist_mm = 0.0f;
    m_post_t_theta_rad = 0.0f;
    m_post_t_max_abs_theta = 0.0f;
    m_idle_straight_mm = 0.0f;
    m_idle_recent_curve_mm = 999.0f;
    m_idle_recent_fork_mm = 999.0f;
    m_idle_win_ds_mm = 0.0f;
    m_idle_win_dth_rad = 0.0f;
    m_left_leg_dist_mm = 0.0f;
    m_theta_rad = 0.0f;
    m_min_theta_rad = 0.0f;
    m_max_theta_rad = 0.0f;
    m_bot_max_theta_rad = 0.0f;
    m_stub_min_theta_rad = 0.0f;
    m_saw_t_branch = false;
    m_fast_turn_entry = false;
    m_idle_had_curve = false;
    m_idle_had_bypass = false;
    m_saw_h_right_leg = false;
    m_saw_h_left_leg = false;
    m_on_h_exit_stub = false;
    m_idle_left_ticks = 0;
    m_hints = {};
  }

  void cancelTopBarCandidate() {
    m_saw_t_branch = false;
    m_post_t_dist_mm = 0.0f;
    m_post_t_theta_rad = 0.0f;
    m_post_t_max_abs_theta = 0.0f;
    m_idle_straight_mm = 0.0f;
    m_idle_win_ds_mm = 0.0f;
    m_idle_win_dth_rad = 0.0f;
    m_idle_left_ticks = 0;
  }

  void notifyBypassActive() {
    cancelTopBarCandidate();
    m_idle_had_bypass = true;
    m_idle_recent_curve_mm = 999.0f;
  }

  bool isOverriding() const { return m_phase == HustRoutePhase::TURN_DOWN_US; }
  bool isInsideHust() const {
    return m_phase == HustRoutePhase::TURN_DOWN_US ||
           m_phase == HustRoutePhase::DESCEND_US ||
           m_phase == HustRoutePhase::BOTTOM_U_H;
  }
  HustRoutePhase getPhase() const { return m_phase; }
  HustNavHints getHints() const { return m_hints; }

  HustNavCmd update(bool in_post_loop_hust, float gap_dist_mm, float ds_L_mm,
                    float ds_R_mm, bool left_branch_hit, bool sym_cross_hit,
                    bool line_lost, bool line_centered,
                    bool suppress_idle_topo = false) {
    HustNavInput in = {in_post_loop_hust, gap_dist_mm,        ds_L_mm,
                       ds_R_mm,           left_branch_hit,    sym_cross_hit,
                       false,             line_lost,          line_centered,
                       suppress_idle_topo};
    return update(in);
  }

  HustNavCmd update(const HustNavInput &in) {
    HustNavCmd cmd = {};
    float ds_avg = 0.5f * (in.ds_L_mm + in.ds_R_mm);
    float ds_pos = (ds_avg > 0.0f) ? ds_avg : 0.0f;
    float dtheta = (in.ds_R_mm - in.ds_L_mm) / WHEEL_TRACK_MM; // + = CCW (LEFT)

    switch (m_phase) {
    case HustRoutePhase::IDLE: {
      if (in.in_post_loop_hust) {
        m_phase = HustRoutePhase::TOP_STRAIGHT;
        m_seg_dist_mm = 0.0f;
        m_theta_rad = 0.0f;
      } else {
        if (in.suppress_idle_topo) {
          cancelTopBarCandidate();
          m_idle_recent_curve_mm = 0.0f;
          m_idle_had_curve = true;
          m_hints = {};
          cmd.hints = m_hints;
          return cmd;
        }
        // Nhan dien HUST doc lap theo dac trung hinh hoc:
        // (1) v_2558 (nhanh trai khi khong dang vao cua) -> chay thang 780..1500mm (|dTheta| <= 45 deg) -> v_1428.
        // (2) Neu xe dat thang tren thanh ngang tren T/S (da qua v_2558, VD checkpoint hust x=2640):
        //     chay thang sach >= 420mm tu luc bat dau (khong cua, khong nga re gan, khong bypass) -> v_1428.
        if (in.fork_hit) {
          m_idle_recent_fork_mm = 0.0f;
        } else {
          m_idle_recent_fork_mm += ds_pos;
        }
        if (in.line_lost) {
          m_idle_straight_mm = 0.0f;
          m_idle_win_ds_mm = 0.0f;
          m_idle_win_dth_rad = 0.0f;
          m_idle_had_curve = true;
        } else {
          m_idle_win_ds_mm += ds_pos;
          m_idle_win_dth_rad += dtheta;
          m_idle_recent_curve_mm += ds_pos;
          if (m_idle_win_ds_mm >= HUST_IDLE_STRAIGHT_WIN_MM) {
            if (fabsf(m_idle_win_dth_rad) <= HUST_IDLE_STRAIGHT_WIN_RAD) {
              m_idle_straight_mm += m_idle_win_ds_mm;
            } else {
              m_idle_straight_mm = 0.0f;
              m_idle_recent_curve_mm = 0.0f;
              m_idle_had_curve = true;
            }
            m_idle_win_ds_mm = 0.0f;
            m_idle_win_dth_rad = 0.0f;
          }
        }
        advanceTopBarCandidate(ds_pos, dtheta, in.line_lost, true);
        if (in.left_branch_hit && !in.line_lost) {
          if (m_idle_left_ticks < 255U)
            m_idle_left_ticks++;
        } else {
          m_idle_left_ticks = 0;
        }
        bool direct_v1428_armed =
            !m_saw_t_branch && !m_idle_had_curve && !m_idle_had_bypass &&
            (m_idle_recent_fork_mm >= HUST_IDLE_FORK_CLEAR_MM) &&
            (m_idle_straight_mm >= HUST_IDLE_DIRECT_STRAIGHT_MM);
        bool topo_armed = m_saw_t_branch &&
                          (m_post_t_dist_mm >= HUST_POST_T_ARM_MM) &&
                          (m_post_t_max_abs_theta <= HUST_TOP_STRAIGHT_MAX_RAD);
        if ((topo_armed && in.left_branch_hit && !in.line_lost) ||
            (direct_v1428_armed && m_idle_left_ticks >= 2U)) {
          return enterTurnDownUS(!topo_armed);
        }
        if (!topo_armed && !direct_v1428_armed && in.left_branch_hit &&
            !in.line_lost &&
            (m_saw_t_branch ? (m_post_t_dist_mm < HUST_POST_T_REZERO_MM)
                            : (m_idle_recent_curve_mm >=
                               HUST_IDLE_PRE_STRAIGHT_MM))) {
          latchTopBarAnchor();
        }
        m_hints = {};
        if (m_saw_t_branch) {
          m_hints.ignore_left_branch = (m_post_t_dist_mm < 150.0f);
          m_hints.slow_approach = (m_post_t_dist_mm >= HUST_POST_T_SLOW_MM);
        }
        cmd.hints = m_hints;
        return cmd;
      }
      [[fallthrough]];
    }
    case HustRoutePhase::TOP_STRAIGHT: {
      if (!m_saw_t_branch && in.gap_dist_mm > HUST_TURN_ABORT_GAP_MM) {
        m_phase = HustRoutePhase::DONE;
        m_hints = {};
        break;
      }
      advanceTopBarCandidate(ds_pos, dtheta, false, false);

      // Anchor v_1428 (1130 mm after v_2558) to the first left branch on HUST top bar
      // so bypass/R218 encoder drift cannot misidentify x=2558 or skip v_1428.
      bool armed_for_v1428 =
          m_saw_t_branch ? (m_post_t_dist_mm >= HUST_POST_T_ARM_MM)
                         : (in.gap_dist_mm >= HUST_TURN_ARM_GAP_MM);
      if (!armed_for_v1428 && in.left_branch_hit &&
          (!m_saw_t_branch || m_post_t_dist_mm < HUST_POST_T_REZERO_MM)) {
        latchTopBarAnchor();
      }
      if (armed_for_v1428 && in.left_branch_hit) {
        return enterTurnDownUS();
      }
      m_hints = {};
      m_hints.ignore_left_branch = !armed_for_v1428;
      m_hints.slow_approach =
          m_saw_t_branch ? (m_post_t_dist_mm >= HUST_POST_T_SLOW_MM)
                         : (in.gap_dist_mm >= HUST_TURN_SLOW_GAP_MM);
      break;
    }

    case HustRoutePhase::TURN_DOWN_US:
      m_theta_rad += dtheta;
      m_seg_dist_mm += fabsf(ds_avg);
      if ((m_theta_rad >= HUST_TURN_MIN_RAD && in.line_centered) ||
          m_theta_rad >= HUST_TURN_MAX_RAD ||
          m_seg_dist_mm >= HUST_TURN_MAX_DIST_MM) {
        m_phase = HustRoutePhase::DESCEND_US;
        m_seg_dist_mm = 0.0f;
        m_theta_rad = 0.0f;
        cmd.turn_finished = true;
        m_hints = {};
        m_hints.in_hust_active = true;
        m_hints.ignore_left_branch = true;
      } else {
        cmd.override_wheels = true;
        cmd.v_L_cmd = m_fast_turn_entry
                          ? HUST_FAST_TURN_VL
                          : (HUST_TURN_ARC_VBASE - HUST_TURN_ARC_VDIFF);
        cmd.v_R_cmd = m_fast_turn_entry
                          ? HUST_FAST_TURN_VR
                          : (HUST_TURN_ARC_VBASE + HUST_TURN_ARC_VDIFF);
        m_hints = {};
        m_hints.in_hust_active = true;
        m_hints.slow_approach = true;
      }
      break;

    case HustRoutePhase::DESCEND_US:
      m_seg_dist_mm += ds_pos;
      m_theta_rad += dtheta;
      if (m_seg_dist_mm >= HUST_DESC_APPROACH_MM &&
          m_theta_rad <= -HUST_DESC_TURN_RAD && !in.line_lost) {
        m_phase = HustRoutePhase::BOTTOM_U_H;
        m_seg_dist_mm = 0.0f;
        // Preserve exact heading relative to WEST (-90 deg from SOUTH) without discarding remaining turn
        m_theta_rad += 1.5707963f;
        m_min_theta_rad = m_theta_rad;
        m_max_theta_rad = m_theta_rad;
        m_bot_max_theta_rad = m_theta_rad;
        m_stub_min_theta_rad = m_theta_rad;
        m_saw_h_right_leg = false;
        m_saw_h_left_leg = false;
        m_on_h_exit_stub = false;
        m_hints = {};
        m_hints.in_hust_active = true;
        m_hints.ignore_right_branch = true;
        break;
      }
      m_hints = {};
      m_hints.in_hust_active = true;
      // Bo qua ca 2 nhanh trai vao chu S (h_2285_s & h_2145_s) trong suot qua trinh xuong v_1428
      m_hints.ignore_left_branch = true;
      if (m_seg_dist_mm >= HUST_DESC_APPROACH_MM) {
        m_hints.slow_approach = true;
        m_hints.force_exit_t_turn = true;
        m_hints.forced_lost_dir = 1; // Re PHAI tai (1428, 2008) sang day chu U
      }
      break;

    case HustRoutePhase::BOTTOM_U_H: {
      m_seg_dist_mm += ds_pos;
      m_theta_rad += dtheta;
      // Differential peak-tracked heading sequence across lower H arch:
      // h_2008_m (0) -> R90 v_704_b (-90) -> L90 h_2296_h (0) -> L90 v_398_b (+90)
      // -> R90 h_2008_l (0) -> L90 straight_finish_1602 (+90).
      // Tracking each turn relative to the immediately preceding leg's extremum
      // cancels accumulated heading drift from asymmetric slip or encoder scale error.
      if (!m_saw_h_right_leg) {
        if (m_seg_dist_mm < 180.0f || m_theta_rad > m_bot_max_theta_rad)
          m_bot_max_theta_rad = m_theta_rad;
        if (m_seg_dist_mm >= HUST_BOT_RIGHT_LEG_MIN_MM &&
            (m_bot_max_theta_rad - m_theta_rad) >= HUST_BOT_RIGHT_LEG_RAD) {
          m_saw_h_right_leg = true;
          m_min_theta_rad = m_theta_rad;
        }
      }
      if (m_saw_h_right_leg && !m_saw_h_left_leg) {
        if (m_theta_rad < m_min_theta_rad)
          m_min_theta_rad = m_theta_rad;
        if (m_seg_dist_mm >= HUST_BOT_LEFT_LEG_MIN_MM &&
            (m_theta_rad - m_min_theta_rad) >= HUST_BOT_LEFT_LEG_DELTA_RAD) {
          m_saw_h_left_leg = true;
          m_left_leg_dist_mm = m_seg_dist_mm;
          m_max_theta_rad = m_theta_rad;
        }
      }
      if (m_saw_h_left_leg && !m_on_h_exit_stub) {
        if (m_theta_rad > m_max_theta_rad)
          m_max_theta_rad = m_theta_rad;
        if ((m_max_theta_rad - m_theta_rad) >= HUST_BOT_STUB_DELTA_RAD &&
            (!in.line_lost || in.sym_cross_hit)) {
          m_on_h_exit_stub = true;
          m_stub_min_theta_rad = m_theta_rad;
        }
      }
      if (m_on_h_exit_stub && m_theta_rad < m_stub_min_theta_rad) {
        m_stub_min_theta_rad = m_theta_rad;
      }
      bool exited_via_stub =
          m_on_h_exit_stub &&
          ((m_theta_rad - m_stub_min_theta_rad) >= HUST_BOT_EXIT_DELTA_RAD) &&
          !in.line_lost;
      bool exited_via_smooth_cut =
          m_saw_h_left_leg &&
          (((m_seg_dist_mm >= m_left_leg_dist_mm + HUST_BOT_EXIT_CLEAR_MM) &&
            ((m_theta_rad - m_min_theta_rad) >= HUST_BOT_LEFT_LEG_DELTA_RAD)) ||
           (m_seg_dist_mm >= m_left_leg_dist_mm + HUST_BOT_EXIT_FORCE_MM)) &&
          !in.line_lost;
      if (exited_via_stub || exited_via_smooth_cut) {
        m_phase = HustRoutePhase::DONE;
        cmd.hust_exited = true;
        m_hints = {};
        break;
      }
      bool turning_onto_exit_stub =
          m_saw_h_left_leg &&
          ((m_max_theta_rad - m_theta_rad) >= HUST_BOT_STUB_DELTA_RAD);
      m_hints = {};
      m_hints.in_hust_active = true;
      // Khong re nham len v_857 (giua H|U) va khong re nham len v_271 (canh trai ngoai chu H),
      // ke ca ngay tick dau cham v_271 khi vua xoay phai tu (398, 2008)
      m_hints.ignore_right_branch =
          !m_saw_h_right_leg || m_on_h_exit_stub || turning_onto_exit_stub;
      m_hints.slow_approach = (m_seg_dist_mm >= HUST_BOT_ARCH_SLOW_MM);
      if (!m_saw_h_right_leg && m_seg_dist_mm >= HUST_BOT_FORCED_RIGHT_MM) {
        m_hints.forced_lost_dir = 1; // Goc chu L tai (704, 2008) luon re PHAI len v_704_b
      } else if (m_on_h_exit_stub) {
        m_hints.force_exit_t_turn = true;
        m_hints.forced_lost_dir = -1; // Nga 3 tai (272, 2008) luon re TRAI xuong 5 go & Finish
      } else if (turning_onto_exit_stub) {
        m_hints.force_exit_t_turn = true;
      }
      break;
    }

    case HustRoutePhase::DONE:
    default:
      m_hints = {};
      break;
    }

    cmd.hints = m_hints;
    return cmd;
  }

private:
  void latchTopBarAnchor() {
    m_saw_t_branch = true;
    m_post_t_dist_mm = 0.0f;
    m_post_t_theta_rad = 0.0f;
    m_post_t_max_abs_theta = 0.0f;
  }

  void advanceTopBarCandidate(float ds_pos, float dtheta, bool cancel_on_lost,
                              bool check_yaw) {
    if (!m_saw_t_branch)
      return;
    m_post_t_dist_mm += ds_pos;
    m_post_t_theta_rad += dtheta;
    float abs_th = fabsf(m_post_t_theta_rad);
    if (abs_th > m_post_t_max_abs_theta)
      m_post_t_max_abs_theta = abs_th;
    if (cancel_on_lost ||
        (check_yaw && m_post_t_max_abs_theta > HUST_TOP_STRAIGHT_MAX_RAD) ||
        m_post_t_dist_mm > HUST_POST_T_EXPIRE_MM) {
      m_saw_t_branch = false;
      m_post_t_dist_mm = 0.0f;
      m_post_t_theta_rad = 0.0f;
      m_post_t_max_abs_theta = 0.0f;
    }
  }

  HustNavCmd enterTurnDownUS(bool fast_entry = false) {
    HustNavCmd cmd = {};
    m_phase = HustRoutePhase::TURN_DOWN_US;
    m_fast_turn_entry = fast_entry;
    m_seg_dist_mm = 0.0f;
    m_theta_rad = 0.0f;
    cmd.override_wheels = true;
    cmd.v_L_cmd = fast_entry ? HUST_FAST_TURN_VL
                             : (HUST_TURN_ARC_VBASE - HUST_TURN_ARC_VDIFF);
    cmd.v_R_cmd = fast_entry ? HUST_FAST_TURN_VR
                             : (HUST_TURN_ARC_VBASE + HUST_TURN_ARC_VDIFF);
    m_hints = {};
    m_hints.in_hust_active = true;
    m_hints.slow_approach = true;
    cmd.hints = m_hints;
    return cmd;
  }

  HustRoutePhase m_phase;
  float m_seg_dist_mm;
  float m_post_t_dist_mm;
  float m_post_t_theta_rad;
  float m_post_t_max_abs_theta;
  float m_idle_straight_mm;
  float m_idle_recent_curve_mm;
  float m_idle_recent_fork_mm;
  float m_idle_win_ds_mm;
  float m_idle_win_dth_rad;
  float m_left_leg_dist_mm;
  float m_theta_rad;
  float m_min_theta_rad;
  float m_max_theta_rad;
  float m_bot_max_theta_rad;
  float m_stub_min_theta_rad;
  bool m_saw_t_branch;
  bool m_fast_turn_entry;
  bool m_idle_had_curve;
  bool m_idle_had_bypass;
  bool m_saw_h_right_leg;
  bool m_saw_h_left_leg;
  bool m_on_h_exit_stub;
  uint8_t m_idle_left_ticks;
  HustNavHints m_hints;
};

static HustRouteNavigator g_hust_nav;
static TofStatus s_tof_snapshot = {false, false, false, TOF_INVALID_DIST_MM,
                                   TOF_INVALID_DIST_MM};
static BypassPhase s_bypass_phase_snapshot = BypassPhase::IDLE;
static bool g_req_tof_reset = false;

static void printCalibSummarySerial() {
  uint16_t mn[8], mx[8];
  g_sensor_array.getCalibration(mn, mx);
  uint8_t mask = g_sensor_array.getCalibValidMask();
  Serial.printf("[CALIB] mask=0x%02X min=[%u,%u,%u,%u,%u,%u,%u,%u] "
                "max=[%u,%u,%u,%u,%u,%u,%u,%u] span=[%u,%u,%u,%u,%u,%u,%u,%u]\n",
                (unsigned)mask, mn[0], mn[1], mn[2], mn[3], mn[4], mn[5], mn[6],
                mn[7], mx[0], mx[1], mx[2], mx[3], mx[4], mx[5], mx[6], mx[7],
                (unsigned)(mx[0] - mn[0]), (unsigned)(mx[1] - mn[1]),
                (unsigned)(mx[2] - mn[2]), (unsigned)(mx[3] - mn[3]),
                (unsigned)(mx[4] - mn[4]), (unsigned)(mx[5] - mn[5]),
                (unsigned)(mx[6] - mn[6]), (unsigned)(mx[7] - mn[7]));
}

static void printRawSensorsSerial() {
  uint16_t raw[8], norm[8];
  g_sensor_array.readRawSnapshot(raw, norm);
  Serial.printf("[RAW] adc=[%u,%u,%u,%u,%u,%u,%u,%u] "
                "norm=[%u,%u,%u,%u,%u,%u,%u,%u]\n",
                raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], raw[6], raw[7],
                norm[0], norm[1], norm[2], norm[3], norm[4], norm[5], norm[6],
                norm[7]);
}

static void printTofDiagSerial() {
  portENTER_CRITICAL(&s_ctrl_cmd_mux);
  TofStatus tof_snap = s_tof_snapshot;
  BypassPhase byp_snap = s_bypass_phase_snapshot;
  portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  Serial.printf("[TOF] ok=%s dist=%umm trig=%d@%umm th=%umm off=%+d byp=%u\n",
                tof_snap.sensor_ok ? "OK" : "ERR", (unsigned)tof_snap.dist_mm,
                (int)tof_snap.avoid_active, (unsigned)tof_snap.trig_dist_mm,
                (unsigned)TOF_AVOID_TRIG_MM, (int)TOF_OFFSET_MM,
                (unsigned)byp_snap);
}

static void processSerialModeCLI() {
  static char cli_buf[32];
  static uint8_t cli_len = 0;
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      if (cli_len == 0)
        continue;
      cli_buf[cli_len] = '\0';
      uint8_t start = 0;
      while (start < cli_len &&
             (cli_buf[start] == ' ' || cli_buf[start] == '\t'))
        start++;
      int end = static_cast<int>(cli_len) - 1;
      while (end >= static_cast<int>(start) &&
             (cli_buf[end] == ' ' || cli_buf[end] == '\t')) {
        cli_buf[end--] = '\0';
      }
      for (uint8_t i = start; cli_buf[i] != '\0'; i++) {
        if (cli_buf[i] >= 'A' && cli_buf[i] <= 'Z')
          cli_buf[i] = static_cast<char>(cli_buf[i] + 32);
      }
      const char *cmd = &cli_buf[start];
      if (strcmp(cmd, "mode1") == 0 || strcmp(cmd, "cham") == 0)
        requestSpeedModeFromUI(SpeedMode::CHAM, true);
      else if (strcmp(cmd, "mode2") == 0 || strcmp(cmd, "vua") == 0)
        requestSpeedModeFromUI(SpeedMode::VUA, true);
      else if (strcmp(cmd, "mode3") == 0 || strcmp(cmd, "nhanh") == 0)
        requestSpeedModeFromUI(SpeedMode::NHANH, true);
      else if (strcmp(cmd, "mode4") == 0 || strcmp(cmd, "max") == 0 ||
               strcmp(cmd, "maxspeed") == 0)
        requestSpeedModeFromUI(SpeedMode::MAX, true);
      else if (strcmp(cmd, "save") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        SpeedMode cur_or_pending =
            g_req_apply_mode ? g_pending_speed_mode : g_speed_mode;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        requestSpeedModeFromUI(cur_or_pending, true);
      } else if (strcmp(cmd, "raw") == 0) {
        printRawSensorsSerial();
        printCalibSummarySerial();
      } else if (strcmp(cmd, "tof") == 0) {
        printTofDiagSerial();
      } else if (strcmp(cmd, "calib") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        bool can_cal = (g_sys_state == RobotState::IDLE);
        if (can_cal)
          g_req_calib = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        Serial.println(can_cal ? F("[CALIB] Requested Auto-Calib")
                               : F("[CALIB] Ignored (not IDLE)"));
      } else if (strcmp(cmd, "diag") == 0 || strcmp(cmd, "status") == 0) {
        RobotTelemetry t_snap = {};
        UIDisplay::fetchTelemetry(t_snap);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        SpeedMode cur_or_pending =
            g_req_apply_mode ? g_pending_speed_mode : g_speed_mode;
        TofStatus tof_snap = s_tof_snapshot;
        BypassPhase byp_snap = s_bypass_phase_snapshot;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        const SpeedProfile &prof =
            SPEED_PROFILES[static_cast<uint8_t>(cur_or_pending)];
        Serial.printf("[STATUS][LOG] Speed=%s vMin=%.2f vMax=%.2f DZ=%.0f "
                      "KV=%.0f Kp=%.5f Kd=%.6f State=%u ToF=%s(%umm,trig=%d@%umm) "
                      "Byp=%u Map=%s(%u) Learn=%d\n",
                      prof.name, prof.v_min, prof.v_max, MOTOR_DEADZONE_PWM,
                      MOTOR_KV_FF, prof.kp_base, prof.kd_line,
                      (unsigned)t_snap.state,
                      tof_snap.sensor_ok ? "OK" : "ERR",
                      (unsigned)tof_snap.dist_mm, (int)tof_snap.avoid_active,
                      (unsigned)tof_snap.trig_dist_mm, (unsigned)byp_snap,
                      g_map_learner.hasValidProfile() ? "OK" : "EMPTY",
                      (unsigned)g_map_learner.getProfile().count,
                      g_learn_mode ? 1 : 0);
        if (strcmp(cmd, "diag") == 0) {
          printRawSensorsSerial();
          printCalibSummarySerial();
          printTofDiagSerial();
        }
      } else if (strcmp(cmd, "log dump") == 0) {
        g_map_learner.dumpSerial();
      } else if (strcmp(cmd, "log clear") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_req_map_save = false;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_map_learner.clear();
        g_storage_nvs.clearMapProfile();
        Serial.println(F("[MAP_LOG] Cleared RAM + NVS"));
      } else if (strcmp(cmd, "learn") == 0 || strcmp(cmd, "learn on") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_learn_mode = (strcmp(cmd, "learn") == 0) ? !g_learn_mode : true;
        bool lm = g_learn_mode;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_ui_display.triggerLearnBlink(lm);
        Serial.printf("[MAP_LOG] Learn=%s\n", lm ? "ON" : "OFF");
      } else if (strcmp(cmd, "learn off") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_learn_mode = false;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_ui_display.triggerLearnBlink(false);
        Serial.println(F("[MAP_LOG] Learn=OFF"));
      }
      cli_len = 0;
    } else if (cli_len < (sizeof(cli_buf) - 1)) {
      cli_buf[cli_len++] = ch;
    }
  }
}

static TaskHandle_t g_handle_control_core1 = NULL;
static TaskHandle_t g_handle_ui_core0 = NULL;

void Task_Realtime_Control_Core1(void *pvParameters) {
  (void)pvParameters;
  TickType_t xLastWakeTime = xTaskGetTickCount();
  uint32_t loop_counter = 0;
  uint32_t prev_us = micros();
  float dt = CONTROL_DT_SEC;
  RobotState last_fsm_state = RobotState::IDLE;
  bool prev_inv_mode = false;
  bool prev_gap_bridge = false;
  bool prev_cross_blank = false;
  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    uint32_t now_us = micros();
    uint32_t elapsed_us = now_us - prev_us;
    dt = (elapsed_us > 0U)
             ? constrain((float)elapsed_us * 1e-6f, 0.0005f, 0.010f)
             : CONTROL_DT_SEC;
    prev_us = now_us;
    loop_counter++;
    bool do_stop = false, do_apply_mode = false, do_save_mode = false,
         do_calib = false, do_start = false;
    SpeedMode req_mode = DEFAULT_SPEED_MODE;
    RobotState cur_state_snap;
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    cur_state_snap = g_sys_state;
    if (g_req_stop_run) {
      g_req_stop_run = false;
      do_stop = true;
    } else {
      if (isStoppedState(cur_state_snap) && g_req_apply_mode) {
        g_req_apply_mode = false;
        do_apply_mode = true;
        do_save_mode = g_req_save_mode;
        g_req_save_mode = false;
        req_mode = g_pending_speed_mode;
      }
      if (cur_state_snap == RobotState::IDLE) {
        if (g_req_calib) {
          g_req_calib = false;
          do_calib = true;
        } else if (g_req_start_run) {
          g_req_start_run = false;
          do_start = true;
        }
      }
    }
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);

    if (do_stop) {
      if (cur_state_snap == RobotState::CALIBRATING) {
        g_sensor_array.abortManualCalibration();
      }
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      g_sys_state = RobotState::IDLE;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      g_motor_encoder.coast();
      g_cascade_ctrl.reset();
      g_obstacle_bypass.reset();
      g_hust_nav.reset();
      g_map_learner.stopRun();
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      s_bypass_phase_snapshot = BypassPhase::IDLE;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      last_fsm_state = RobotState::IDLE;
    } else {
      if (do_apply_mode) {
        applySpeedMode(req_mode, do_save_mode, false);
      }
      if (do_calib) {
        g_motor_encoder.resetOdometry();
        g_sensor_array.beginManualCalibration();
        g_calib_start_ms = millis();
        g_calib_phase3_ms = 0;
        g_calib_theta_rad = 0.0f;
        g_calib_phase = 0;
        g_calib_enc_active = false;
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::CALIBRATING;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      } else if (do_start) {
        g_motor_encoder.resetOdometry();
        g_cascade_ctrl.reset();
        g_sensor_array.resetFSM();
        g_obstacle_bypass.reset();
        g_hust_nav.reset();
        last_fsm_state = RobotState::IDLE;
        prev_inv_mode = false;
        prev_gap_bridge = false;
        prev_cross_blank = false;
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        bool start_learn = g_learn_mode || (g_speed_mode == SpeedMode::CHAM);
        g_req_tof_reset = true;
        s_tof_snapshot.avoid_active = false;
        s_tof_snapshot.near_caution = false;
        s_tof_snapshot.dist_mm = TOF_INVALID_DIST_MM;
        s_tof_snapshot.trig_dist_mm = TOF_INVALID_DIST_MM;
        s_bypass_phase_snapshot = BypassPhase::IDLE;
        g_sys_state = RobotState::RUNNING;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        if (start_learn) {
          g_map_learner.beginLearn();
        } else if (g_map_learner.hasValidProfile()) {
          g_map_learner.beginPlayback();
        }
      }
    }
    float v_meas_L = 0, v_meas_R = 0, ds_step_mm = 0;
    g_motor_encoder.readOdometry(dt, v_meas_L, v_meas_R, ds_step_mm);

    SensorEstimate sensor_est = {};
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    RobotState current_state = g_sys_state;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    int16_t pwmL = 0, pwmR = 0;
    float v_base_cmd = 0, vL_cmd = 0, vR_cmd = 0;

    switch (current_state) {
    case RobotState::IDLE:
      g_motor_encoder.coast();
      g_cascade_ctrl.reset();
      g_obstacle_bypass.reset();
      g_hust_nav.reset();
      g_map_learner.stopRun();
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      s_bypass_phase_snapshot = BypassPhase::IDLE;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      last_fsm_state = RobotState::IDLE;
      break;
    case RobotState::CALIBRATING: {
      last_fsm_state = RobotState::IDLE;
      uint32_t now_cal_ms = millis();
      uint32_t elapsed = now_cal_ms - g_calib_start_ms;
      g_calib_theta_rad +=
          (g_motor_encoder.getLastDsR() - g_motor_encoder.getLastDsL()) /
          WHEEL_TRACK_MM;
      if (fabsf(g_calib_theta_rad) >= 0.10f)
        g_calib_enc_active = true;
      g_sensor_array.sampleCalibrationStep();
      if (g_calib_phase == 0) {
        g_motor_encoder.setOutput(-CALIB_SPIN_PWM, CALIB_SPIN_PWM, dt,
                                  CALIB_SLEW_RATE);
        if (g_calib_theta_rad >= CALIB_TARGET_SWEEP_RAD || elapsed >= 650UL)
          g_calib_phase = 1;
      } else if (g_calib_phase == 1) {
        g_motor_encoder.setOutput(CALIB_SPIN_PWM, -CALIB_SPIN_PWM, dt,
                                  CALIB_SLEW_RATE);
        if (g_calib_theta_rad <= -CALIB_TARGET_SWEEP_RAD || elapsed >= 1950UL)
          g_calib_phase = 2;
      } else if (g_calib_phase == 2) {
        g_motor_encoder.setOutput(-CALIB_SPIN_PWM, CALIB_SPIN_PWM, dt,
                                  CALIB_SLEW_RATE);
        if ((g_calib_enc_active && g_calib_theta_rad >= 0.0f) ||
            elapsed >= 2600UL) {
          g_calib_phase = 3;
          g_calib_phase3_ms = now_cal_ms;
          g_motor_encoder.activeBrake();
        }
      } else if ((now_cal_ms - g_calib_phase3_ms) < 250UL) {
        g_motor_encoder.activeBrake();
      } else {
        g_motor_encoder.activeBrake();
        g_sensor_array.finalizeCalibration();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::IDLE;
        g_req_log_calib = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        captureNvsSnapshot();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_request_nvs_save = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      }
      break;
    }
    case RobotState::RUNNING: {
      g_sensor_array.process(ds_step_mm, g_cascade_ctrl.getKappaFilt(),
                             sensor_est, g_hust_nav.getHints());
      ControlInput ctrl_in = {};
      g_sensor_array.fillControlContext(ctrl_in.ctx);
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      TofStatus tof_snap = s_tof_snapshot;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      bool line_seen_now = (sensor_est.total_mass >= LINE_DETECT_SUM_TH) &&
                           (sensor_est.active_count >= 1);
      bool bypass_arm_now =
          ctrl_in.ctx.avoid_armed && !g_hust_nav.isInsideHust() &&
          (fabsf(g_cascade_ctrl.getKappaFilt()) <= TOF_DISARM_KAPPA_MAX);
      BypassCmd bcmd = g_obstacle_bypass.update(
          bypass_arm_now, tof_snap.sensor_ok, tof_snap.avoid_active,
          tof_snap.trig_dist_mm, g_motor_encoder.getLastDsL(),
          g_motor_encoder.getLastDsR(), line_seen_now);
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      s_bypass_phase_snapshot = g_obstacle_bypass.getPhase();
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      if (bcmd.abort) {
        g_map_learner.stopRun();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::EMERGENCY_STOP;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_motor_encoder.activeBrake();
        last_fsm_state = RobotState::IDLE;
        break;
      }
      if (bcmd.active) {
        g_hust_nav.notifyBypassActive();
        // Dong bo quang duong ~600mm khi ne vat can de Pass 2 khong lech moc
        if (g_map_learner.isLearning())
          g_map_learner.recordStep(ds_step_mm, 0.0f, MAP_EVT_NONE);
        else if (g_map_learner.isPlaybackActive())
          g_map_learner.advancePlaybackDistance(ds_step_mm);
        vL_cmd = bcmd.v_L_cmd;
        vR_cmd = bcmd.v_R_cmd;
        v_base_cmd = 0.5f * (vL_cmd + vR_cmd);
        g_cascade_ctrl.computeWheelPwmOnly(
            vL_cmd, vR_cmd, v_meas_L, v_meas_R, g_motor_encoder.getCurrPwmL(),
            g_motor_encoder.getCurrPwmR(), g_ui_display.getBatteryVoltage(), dt,
            BYPASS_SLEW_RATE, pwmL, pwmR);
        g_motor_encoder.setOutput(pwmL, pwmR, dt, BYPASS_SLEW_RATE);
        break;
      }
      if (bcmd.finished) {
        g_sensor_array.resetAfterBypass();
        g_sensor_array.process(0.0f, 0.0f, sensor_est, g_hust_nav.getHints());
        g_cascade_ctrl.resyncAfterOverride(sensor_est.line_pos,
                                           0.5f * (v_meas_L + v_meas_R));
        last_fsm_state = RobotState::RUNNING;
        g_sensor_array.fillControlContext(ctrl_in.ctx);
      }
      bool line_centered_now =
          line_seen_now && (fabsf(sensor_est.line_pos) < 1600.0f);
      HustNavInput h_in = {
          ctrl_in.ctx.in_post_loop_hust,
          ctrl_in.ctx.recent_gap_dist_mm,
          g_motor_encoder.getLastDsL(),
          g_motor_encoder.getLastDsR(),
          sensor_est.left_branch_hit,
          sensor_est.sym_cross_hit,
          sensor_est.fork_hit,
          sensor_est.state_suggestion == RobotState::LINE_LOST,
          line_centered_now,
          sensor_est.inverted_mode || ctrl_in.ctx.pre_hust_loop_active ||
              ctrl_in.ctx.in_hex_zone || ctrl_in.ctx.in_gear_zone};
      HustNavCmd hcmd = g_hust_nav.update(h_in);
      if (hcmd.override_wheels) {
        if (g_map_learner.isLearning())
          g_map_learner.recordStep(ds_step_mm, 0.0f,
                                   MAP_EVT_HUST | MAP_EVT_CORNER);
        else if (g_map_learner.isPlaybackActive())
          g_map_learner.advancePlaybackDistance(ds_step_mm);
        vL_cmd = hcmd.v_L_cmd;
        vR_cmd = hcmd.v_R_cmd;
        v_base_cmd = 0.5f * (vL_cmd + vR_cmd);
        g_cascade_ctrl.computeWheelPwmOnly(
            vL_cmd, vR_cmd, v_meas_L, v_meas_R, g_motor_encoder.getCurrPwmL(),
            g_motor_encoder.getCurrPwmR(), g_ui_display.getBatteryVoltage(), dt,
            BYPASS_SLEW_RATE, pwmL, pwmR);
        g_motor_encoder.setOutput(pwmL, pwmR, dt, BYPASS_SLEW_RATE);
        break;
      }
      if (hcmd.turn_finished) {
        g_sensor_array.resetAfterBypass();
        g_sensor_array.process(0.0f, 0.0f, sensor_est, hcmd.hints);
        g_cascade_ctrl.dampIntegrals(0.25f);
        g_cascade_ctrl.resyncLinePosition(sensor_est.line_pos);
        last_fsm_state = RobotState::RUNNING;
        g_sensor_array.fillControlContext(ctrl_in.ctx);
      }
      if (hcmd.hust_exited) {
        g_sensor_array.markHustCompleted();
        g_sensor_array.fillControlContext(ctrl_in.ctx);
      }
      if (g_hust_nav.isInsideHust())
        ctrl_in.ctx.in_post_loop_hust = true;
      if (hcmd.hints.slow_approach || (bypass_arm_now && tof_snap.near_caution))
        ctrl_in.ctx.junction_slow = true;
      bool inv_enter_edge = sensor_est.inverted_mode && !prev_inv_mode;
      bool inv_exit_edge = !sensor_est.inverted_mode && prev_inv_mode;
      bool is_gap_now = (sensor_est.state_suggestion == RobotState::GAP_BRIDGE);
      bool gear_gap_edge =
          is_gap_now && !prev_gap_bridge && ctrl_in.ctx.in_gear_zone;
      bool is_cross_now =
          (sensor_est.state_suggestion == RobotState::CROSSING_BLANK);
      bool cross_edge = is_cross_now && !prev_cross_blank;
      prev_inv_mode = sensor_est.inverted_mode;
      prev_gap_bridge = is_gap_now;
      prev_cross_blank = is_cross_now;

      if (g_map_learner.isLearning()) {
        uint8_t evt = MAP_EVT_NONE;
        if (inv_enter_edge)
          evt |= MAP_EVT_INV_ENTER;
        if (inv_exit_edge)
          evt |= MAP_EVT_INV_EXIT;
        if (gear_gap_edge)
          evt |= MAP_EVT_GEAR_GAP;
        if (cross_edge)
          evt |= MAP_EVT_CROSS;
        if (ctrl_in.ctx.corner_dir != 0)
          evt |= MAP_EVT_CORNER;
        if (ctrl_in.ctx.in_hex_zone || ctrl_in.ctx.in_maze)
          evt |= MAP_EVT_HEX;
        if (ctrl_in.ctx.in_gear_zone)
          evt |= MAP_EVT_GEAR;
        if (ctrl_in.ctx.in_post_loop_hust || g_hust_nav.isInsideHust())
          evt |= MAP_EVT_HUST;
        g_map_learner.recordStep(ds_step_mm, g_cascade_ctrl.getKappaFilt(), evt);
      } else if (g_map_learner.isPlaybackActive()) {
        float map_v_ref = V_WHEEL_SAT_MPS;
        bool map_brk = false;
        bool map_ok = g_map_learner.updatePlayback(
            ds_step_mm, inv_enter_edge, inv_exit_edge, gear_gap_edge, map_v_ref,
            map_brk);
        ctrl_in.map_profile_active = map_ok;
        ctrl_in.map_v_ref_mps = map_v_ref;
        ctrl_in.map_brake_ahead = map_brk;
      }

      if (sensor_est.state_suggestion == RobotState::FINISH_STOP) {
        if (g_map_learner.isLearning() && g_map_learner.finalizeProfile()) {
          portENTER_CRITICAL(&s_nvs_mux);
          s_map_nvs_snapshot = g_map_learner.getProfile();
          portEXIT_CRITICAL(&s_nvs_mux);
          portENTER_CRITICAL(&s_ctrl_cmd_mux);
          g_req_map_save = true;
          g_learn_mode = false;
          portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        } else {
          g_map_learner.stopRun();
        }
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::FINISH_STOP;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_motor_encoder.activeBrake();
        last_fsm_state = RobotState::IDLE;
        break;
      }
      if (sensor_est.state_suggestion == RobotState::EMERGENCY_STOP) {
        g_map_learner.stopRun();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::EMERGENCY_STOP;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_motor_encoder.activeBrake();
        last_fsm_state = RobotState::IDLE;
        break;
      }
      bool split_resync = g_sensor_array.consumeSplitCrossResync();
      if (sensor_est.state_suggestion != last_fsm_state || split_resync) {
        if (last_fsm_state == RobotState::LINE_LOST &&
            sensor_est.state_suggestion == RobotState::RUNNING) {
          g_cascade_ctrl.dampIntegrals(0.25f);
        }
        g_cascade_ctrl.resyncLinePosition(sensor_est.line_pos);
        last_fsm_state = sensor_est.state_suggestion;
      }
      ctrl_in.line_error = sensor_est.line_error;
      ctrl_in.line_pos = sensor_est.line_pos;
      ctrl_in.v_meas_L = v_meas_L;
      ctrl_in.v_meas_R = v_meas_R;
      ctrl_in.ds_L = g_motor_encoder.getLastDsL();
      ctrl_in.ds_R = g_motor_encoder.getLastDsR();
      ctrl_in.ds_step_mm = ds_step_mm;
      ctrl_in.bat_voltage = g_ui_display.getBatteryVoltage();
      ctrl_in.dt = dt;
      ctrl_in.fsm_state = sensor_est.state_suggestion;
      ctrl_in.inverted_mode = sensor_est.inverted_mode;
      ctrl_in.curr_pwm_L = g_motor_encoder.getCurrPwmL();
      ctrl_in.curr_pwm_R = g_motor_encoder.getCurrPwmR();
      ControlOutput ctrl_out = {};
      g_cascade_ctrl.update(ctrl_in, ctrl_out);
      pwmL = ctrl_out.pwm_L;
      pwmR = ctrl_out.pwm_R;
      v_base_cmd = ctrl_out.v_base_cmd;
      vL_cmd = ctrl_out.v_L_cmd;
      vR_cmd = ctrl_out.v_R_cmd;
      if (ctrl_out.release_corner_brake) {
        g_sensor_array.releaseCornerBrake();
      }
      g_motor_encoder.setOutput(pwmL, pwmR, dt, ctrl_out.eff_slew_rate,
                                ctrl_out.eff_diff_slew_rate);
      break;
    }
    case RobotState::FINISH_STOP:
    case RobotState::EMERGENCY_STOP:
    default:
      g_motor_encoder.activeBrake();
      last_fsm_state = RobotState::IDLE;
      break;
    }

    RobotTelemetry telem = {};
    telem.line_pos = sensor_est.line_pos;
    telem.line_error = sensor_est.line_error;
    telem.v_base_cmd = v_base_cmd;
    telem.v_L_cmd = vL_cmd;
    telem.v_R_cmd = vR_cmd;
    telem.v_L_meas = v_meas_L;
    telem.v_R_meas = v_meas_R;
    telem.total_dist_mm = g_motor_encoder.getTotalDistance();
    telem.bat_voltage = g_ui_display.getBatteryVoltage();
    telem.pwm_L = pwmL;
    telem.pwm_R = pwmR;
    for (int i = 0; i < 8; ++i)
      telem.sensor_norm[i] = sensor_est.norm_filtered[i];
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    telem.state = g_sys_state;
    telem.speed_mode = g_speed_mode;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    telem.loop_count = loop_counter;
    UIDisplay::publishTelemetry(telem);
  }
}

void Task_UI_And_Telemetry_Core0(void *pvParameters) {
  (void)pvParameters;
  const TickType_t xPollFreq = pdMS_TO_TICKS(TOF_TASK_DELAY_MS);
  uint32_t last_ui_ms = millis();
  bool arm_start_pending = false;
  uint32_t arm_start_until_ms = 0;
  for (;;) {
    vTaskDelay(xPollFreq);
    uint32_t now_ms = millis();
    bool do_tof_reset = false;
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    if (g_req_tof_reset) {
      g_req_tof_reset = false;
      do_tof_reset = true;
    }
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (do_tof_reset)
      g_tof_sensor.reset();
    g_tof_sensor.poll(now_ms);
    TofStatus tof_now = g_tof_sensor.getStatus();
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    if (!g_req_tof_reset)
      s_tof_snapshot = tof_now;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);

    if ((now_ms - last_ui_ms) < UI_DT_MS)
      continue;
    last_ui_ms = now_ms;
    g_ui_display.updateBatteryVoltage();
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    RobotState ui_sys_state = g_sys_state;
    SpeedMode ui_speed_mode = g_speed_mode;
    bool ui_log_mode = g_req_log_mode;
    if (ui_log_mode)
      g_req_log_mode = false;
    bool ui_log_calib = g_req_log_calib;
    if (ui_log_calib)
      g_req_log_calib = false;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (ui_log_mode) {
      logSpeedModeSerial(ui_speed_mode);
    }
    if (ui_log_calib) {
      printCalibSummarySerial();
    }
    bool is_idle = (ui_sys_state == RobotState::IDLE);
    bool is_stopped = isStoppedState(ui_sys_state);
    g_ui_display.scanButtons(is_idle, is_stopped);
    g_ui_display.updateStatusLed(ui_sys_state, ui_speed_mode, arm_start_pending);

    if (g_ui_display.wasStartPressed()) {
      if (is_idle) {
        arm_start_pending = !arm_start_pending;
        arm_start_until_ms = millis() + 250UL;
      } else {
        arm_start_pending = false;
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_req_stop_run = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      }
    }
    if (g_ui_display.wasCalibPressed() && is_idle) {
      arm_start_pending = false;
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      g_req_calib = true;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    }
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    bool mode_guard_ok = is_stopped && !arm_start_pending && !g_req_start_run &&
                         !g_req_calib;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (g_ui_display.wasModePressed() && mode_guard_ok) {
      uint8_t next_idx = (static_cast<uint8_t>(ui_speed_mode) + 1) % 4;
      requestSpeedModeFromUI(static_cast<SpeedMode>(next_idx), true);
    }
    if (g_ui_display.wasModeLongPressed() && mode_guard_ok) {
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      g_learn_mode = !g_learn_mode;
      bool lm = g_learn_mode;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      g_ui_display.triggerLearnBlink(lm);
      Serial.printf("[MAP_LOG] Learn=%s\n", lm ? "ON" : "OFF");
    }
    if (arm_start_pending) {
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      bool cancel_arm = (!is_idle || g_req_calib);
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      if (cancel_arm) {
        arm_start_pending = false;
      } else if ((int32_t)(millis() - arm_start_until_ms) >= 0) {
        arm_start_pending = false;
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_req_start_run = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      }
    }
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    bool allow_cli = is_stopped && !arm_start_pending && !g_req_start_run &&
                     !g_req_calib;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (allow_cli) {
      processSerialModeCLI();
    }
    bool do_nvs_save = false;
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    if (g_request_nvs_save && is_stopped && !arm_start_pending &&
        !g_req_start_run) {
      g_request_nvs_save = false;
      do_nvs_save = true;
    }
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (do_nvs_save) {
      NVS_ConfigPacket pkt;
      portENTER_CRITICAL(&s_nvs_mux);
      pkt = s_nvs_snapshot;
      portEXIT_CRITICAL(&s_nvs_mux);
      g_storage_nvs.save(pkt);
    }
    bool do_map_save = false;
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    if (g_req_map_save && is_stopped && !arm_start_pending &&
        !g_req_start_run) {
      g_req_map_save = false;
      do_map_save = true;
    }
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (do_map_save) {
      static MapProfilePacket mpkt;
      portENTER_CRITICAL(&s_nvs_mux);
      mpkt = s_map_nvs_snapshot;
      portEXIT_CRITICAL(&s_nvs_mux);
      if (g_storage_nvs.saveMapProfile(mpkt)) {
        Serial.printf("[MAP_LOG] Saved %u pts (%.0fmm) inv=%u/%u gaps=%u\n",
                      (unsigned)mpkt.count,
                      (float)mpkt.count * MAP_LOG_STEP_MM,
                      (unsigned)mpkt.lm_inv_enter_mm,
                      (unsigned)mpkt.lm_inv_exit_mm,
                      (unsigned)mpkt.lm_gear_gap_count);
      } else {
        Serial.println(F("[MAP_LOG] Save FAILED"));
      }
    }
    RobotTelemetry telem;
    UIDisplay::fetchTelemetry(telem);
    g_ui_display.renderOLED(telem);
    g_ui_display.streamTelemetryCSV(telem);
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);
  WiFi.mode(WIFI_OFF);
  btStop();
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  Serial.printf("[BOOT] FINAL-SV [LOG] Geom W=%.3f L=%.1f PCB=%.0fx%.0fmm Wing=%.0fx%.0fmm "
                "Holes=%.0fmm Pitch=%.1fmm Vbat=%.1fV\n",
                WHEEL_TRACK_MM, SENSOR_BAR_LENGTH_MM, PCB_WIDTH_MM,
                PCB_LENGTH_MM, ARC_WIDTH_MM, ARC_CURVATURE_MM,
                MOUNT_HOLE_PITCH_MM, SENSOR_PITCH_MM, V_BAT_NOMINAL);

  g_motor_encoder.init();
  g_sensor_array.init();
  g_cascade_ctrl.init();
  g_storage_nvs.init();
#if defined(USE_OLED_SSD1306) || ENABLE_VL53L0X
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
#endif
  g_ui_display.init();
  bool tof_ok = g_tof_sensor.init();
  if (tof_ok)
    g_tof_sensor.checkBootFovWarning();
  s_tof_snapshot = g_tof_sensor.getStatus();
  Serial.printf("[TOF] VL53L0X=%s (SDA=%u SCL=%u Addr=0x%02X Trig=%umm Off=%+d Bypass=RIGHT)\n",
                tof_ok ? "OK" : "ERR", (unsigned)PIN_OLED_SDA,
                (unsigned)PIN_OLED_SCL, (unsigned)TOF_I2C_ADDR,
                (unsigned)TOF_AVOID_TRIG_MM, (int)TOF_OFFSET_MM);

  NVS_ConfigPacket cfg;
  bool nvs_loaded = g_storage_nvs.load(cfg);
  bool calib_valid = false;
  if (nvs_loaded) {
    calib_valid = true;
    for (int i = 0; i < 8; i++) {
      if (cfg.adc_min[i] >= cfg.adc_max[i] || cfg.adc_max[i] > 4095 ||
          (uint16_t)(cfg.adc_max[i] - cfg.adc_min[i]) < CALIB_MIN_SPAN) {
        calib_valid = false;
        break;
      }
    }
  }
  if (calib_valid) {
    g_sensor_array.setCalibration(cfg.adc_min, cfg.adc_max);
  }
  // Luon nap SPEED_PROFILES & he so motor bien dich moi nhat, chi giu speed_mode tu NVS
  SpeedMode boot_mode =
      (nvs_loaded && cfg.speed_mode <= 3)
          ? static_cast<SpeedMode>(cfg.speed_mode)
          : DEFAULT_SPEED_MODE;
  applySpeedMode(boot_mode, false);
  printCalibSummarySerial();

  static MapProfilePacket map_pkt;
  if (g_storage_nvs.loadMapProfile(map_pkt)) {
    g_map_learner.loadFromPacket(map_pkt);
    Serial.printf("[MAP_LOG] Loaded %u pts (%.0fmm) inv=%u/%u gaps=%u\n",
                  (unsigned)map_pkt.count,
                  (float)map_pkt.count * MAP_LOG_STEP_MM,
                  (unsigned)map_pkt.lm_inv_enter_mm,
                  (unsigned)map_pkt.lm_inv_exit_mm,
                  (unsigned)map_pkt.lm_gear_gap_count);
  } else {
    Serial.println(F("[MAP_LOG] Empty (normal mode)"));
  }

  xTaskCreatePinnedToCore(Task_Realtime_Control_Core1, "Control_Core1", 6144,
                          NULL, 5, &g_handle_control_core1, 1);
  xTaskCreatePinnedToCore(Task_UI_And_Telemetry_Core0, "UI_Core0", 6144, NULL,
                          1, &g_handle_ui_core0, 0);
}

void loop() { vTaskDelete(NULL); }