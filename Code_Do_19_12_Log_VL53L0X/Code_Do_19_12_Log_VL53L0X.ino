// ==============================================================================
// Code Do 19/12 CLONE + RunLogger (NVS) + VL53L0X Obstacle Avoidance
// Clone tu Code_Do_19_12.ino (giu nguyen 100% bam line, PID, FF, calib 19/12)
// Bo sung:
//   - Cam bien vat can VL53L0X (ENABLE_VL53L0X=1, I2C SDA=23/SCL=15 @ 100kHz,
//     RangeStatus==0, medianOf3, debounce=4, ne PHAI thuan cam bien)
//   - Ghi/doc log hanh trinh luu NVS (50mm/mau, 420 mau, 'log', 'log dump', 'log clear')
//   - Lenh bench Serial khi dung yen: 'diag', 'tof', 'raw', 'calib', 'help'
// ==============================================================================
// Variant metadata tags parsed by the Web Simulator .ino compiler
#define QUAL_19_12_MODE 1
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

#ifndef ENABLE_VL53L0X
#define ENABLE_VL53L0X 1
#endif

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

// Thong so co khi & hinh hoc mach 8 mat canh cong dong bo tu HaiBui_Final
constexpr float WHEEL_TRACK_MM = 155.313f;     // Khoang cach tam 2 banh xe thuc te
constexpr float SENSOR_BAR_LENGTH_MM = 105.0f; // Truc banh -> hang 6 mat truoc S1..S6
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
// eye0/eye7 cach tam 42mm & lui 18mm -> bu canh tay don 105/87 => +/-4220
constexpr int32_t SENSOR_WEIGHTS[8] = {-4220, -2500, -1500, -500,
                                       500,   1500,  2500,  4220};
constexpr uint16_t SENSOR_NOISE_TH = 80;
constexpr uint32_t LINE_DETECT_SUM_TH = 180;
constexpr float LINE_LOSS_GAIN = 1.20f;

constexpr float CROSSING_BLANK_DIST_MM = 26.0f;
constexpr float CROSS_TAIL_HOLD_MM = 75.0f;
constexpr float OVERSHOOT_DAMP_DIST_MM = 65.0f;
constexpr float EMERGENCY_STOP_DIST_MM = 500.0f;
constexpr float FINISH_STRAIGHT_MIN_MM = 750.0f;
constexpr float POST_INV_GEAR_DIST_MM = 6200.0f;
constexpr float MAZE_WING_VBASE_CAP = 0.24f;
constexpr float MAZE_WING_REV_ALLOW = 0.38f;

// Tuned Cascade Parameters calibrated for real 1.65 m/s robot @ 10V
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
constexpr float MOTOR_INTEGRAL_LIMIT = 140.0f;

constexpr float MOTOR_DEADZONE_PWM = 140.0f;
constexpr int16_t CALIB_SPIN_PWM = 235;
constexpr float CALIB_SLEW_RATE = 3000.0f;
constexpr float LAUNCH_ACCEL_MPS2 = 3.4f;
constexpr float LAUNCH_PWM_SLEW_MAX = 4000.0f;
constexpr float LAUNCH_SLEW_HANDOFF_MPS = 0.35f;
constexpr float MOTOR_KV_FF = 535.0f;
constexpr float V_BAT_NOMINAL = 10.0f;
constexpr float V_BAT_MIN_SAFE = 6.5f;
constexpr float V_WHEEL_SAT_MPS = 1.65f;
constexpr uint32_t NVS_MAGIC_SIGNATURE = 0xA55A2036UL;

// Tham so VL53L0X (ne vat can thuan cam bien) & RunLogger (NVS)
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
constexpr float TOF_MOUNT_FWD_MM = 65.0f;
constexpr float OBS_RADIUS_MM = 15.0f;
constexpr int8_t BYPASS_SIDE_DIR = 1; // +1 = re phai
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

constexpr uint32_t RUN_LOG_MAGIC = 0x524C3139UL; // "RL19"
constexpr float RUN_LOG_STEP_MM = 50.0f;
constexpr uint16_t RUN_LOG_MAX_SAMPLES = 420;
enum RunLogFlags : uint8_t {
  RL_BYPASS_ACTIVE = 1 << 0,
  RL_AVOID_ACTIVE = 1 << 1,
  RL_NEAR_CAUTION = 1 << 2,
  RL_INVERTED = 1 << 3,
  RL_IN_MAZE = 1 << 4,
  RL_FINISHED = 1 << 5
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
struct TofStatus {
  bool sensor_ok;
  bool avoid_active;
  bool near_caution;
  uint16_t dist_mm;
  uint16_t trig_dist_mm;
};
struct BypassCmd {
  bool active;
  bool finished;
  bool abort;
  float v_L_cmd;
  float v_R_cmd;
};
struct RunLogSample {
  int16_t line_err;
  uint16_t s_cm;
  uint16_t tof_mm;
  uint8_t vL_cmps;
  uint8_t vR_cmps;
  int8_t kappa_x10;
  uint8_t state;
  uint8_t flags;
  uint8_t act_eyes;
};
struct RunLogPacket {
  uint32_t magic;
  uint16_t count;
  uint16_t bypass_cnt;
  uint32_t run_ms;
  uint32_t checksum;
  RunLogSample samples[RUN_LOG_MAX_SAMPLES];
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
  float edge_cap;
  float inv_cap;
  float sharp_pivot_diff;
};
constexpr SpeedMode DEFAULT_SPEED_MODE = SpeedMode::CHAM;
static const SpeedProfile SPEED_PROFILES[4] = {
    {"CHAM", 0.34f, 0.85f, 0.00024f, 0.000020f, 0.00020f, 2.7f, 230.0f, 155.0f,
     20000.0f, 0.50f, 0.72f, 0.50f, 0.44f, 0.75f, 0.58f},
    {"VUA", 0.36f, 1.08f, 0.00024f, 0.000020f, 0.00022f, 3.1f, 215.0f, 145.0f,
     24000.0f, 0.52f, 0.76f, 0.50f, 0.44f, 0.82f, 0.58f},
    {"NHANH", 0.42f, 1.32f, 0.00026f, 0.000023f, 0.00022f, 3.8f, 185.0f, 130.0f,
     24000.0f, 0.58f, 0.82f, 0.52f, 0.46f, 0.94f, 0.62f},
    {"MAX", 0.46f, 1.65f, 0.00028f, 0.000025f, 0.00020f, 4.6f, 155.0f, 110.0f,
     25000.0f, 0.64f, 0.86f, 0.52f, 0.48f, 1.08f, 0.65f},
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
  SensorContext ctx;
};

struct ControlOutput {
  int16_t pwm_L;
  int16_t pwm_R;
  float v_base_cmd;
  float v_L_cmd;
  float v_R_cmd;
  float eff_slew_rate;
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
      : m_hist_idx(0), m_filter_primed(false),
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
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = min_vals[i];
      m_adc_max[i] = max_vals[i];
    }
  }
  void getCalibration(uint16_t min_vals[8], uint16_t max_vals[8]) const {
    for (int i = 0; i < 8; ++i) {
      min_vals[i] = m_adc_min[i];
      max_vals[i] = m_adc_max[i];
    }
  }
  void resetCalibration() {
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = 350;
      m_adc_max[i] = 3600;
      m_temporal_history[i][0] = 350;
      m_temporal_history[i][1] = 350;
      m_temporal_history[i][2] = 350;
    }
    m_hist_idx = 0;
    m_filter_primed = false;
  }
  void beginManualCalibration() {
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = 4095;
      m_adc_max[i] = 0;
      m_temporal_history[i][0] = 350;
      m_temporal_history[i][1] = 350;
      m_temporal_history[i][2] = 350;
    }
    m_hist_idx = 0;
    m_filter_primed = false;
  }
  void finalizeCalibration() {
    for (int i = 0; i < 8; ++i) {
      if (m_adc_max[i] <= m_adc_min[i] || (m_adc_max[i] - m_adc_min[i]) < 150) {
        m_adc_min[i] = 350;
        m_adc_max[i] = 3600;
      }
    }
  }
  void resetFSM() {
    m_last_valid_err = 0.0f;
    m_lost_line_dist_mm = 0.0f;
    m_crossing_blank_dist_mm = 0.0f;
    m_overshoot_dist_mm = 0.0f;
    m_overshoot_flag = false;
    m_corner_dir = 0;
    m_corner_dist_mm = 0.0f;
    m_recent_cross_dist_mm = 999.0f;
    m_recent_lost_dist_mm = 999.0f;
    m_corner_brake_dist_mm = 999.0f;
    m_pre_lost_straight_dist_mm = 0.0f;
    m_recent_gap_dist_mm = 999.0f;
    m_recent_bump_dist_mm = 999.0f;
    m_avg_curve_err = 0.0f;
    m_block_gap_after_cross = false;
    m_lost_pivot_active = false;
    m_lost_pivot_dir = 0;
    m_lost_was_sharp_corner = false;
    m_total_dist_tracked_mm = 0.0f;
    m_in_maze = false;
    m_maze_clean_straight_mm = 0.0f;
    m_pre_cross_straight_mm = 0.0f;
    m_inverted_mode = false;
    m_inv_enter_ticks = 0;
    m_inv_exit_ticks = 0;
    m_recent_inv_exit_dist_mm = 999.0f;
    m_inv_straight_exit = false;
    m_passed_inv_zone = false;
    m_passed_gap_after_inv = false;
    m_gear_gap_count = 0;
    m_filter_primed = false;
    m_split_cross_resync = false;
    m_current_state = RobotState::RUNNING;
  }
  void sampleCalibrationStep() {
    for (int i = 0; i < 8; ++i) {
      uint16_t raw =
          (uint16_t)(((uint32_t)analogRead(SENSOR_PINS[i]) +
                      (uint32_t)analogRead(SENSOR_PINS[i])) >>
                     1);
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
  bool isAvoidArmed() const {
    return (m_total_dist_tracked_mm >= TOF_STARTUP_ARM_DIST_MM) && !m_in_maze &&
           !m_inverted_mode;
  }
  void resetAfterBypass() {
    m_current_state = RobotState::RUNNING;
    m_lost_line_dist_mm = 0.0f;
    m_corner_dir = 0;
    m_lost_pivot_active = false;
    m_lost_pivot_dir = 0;
    m_corner_brake_dist_mm = 999.0f;
    m_recent_lost_dist_mm = 999.0f;
    m_recent_gap_dist_mm = 999.0f;
    m_last_valid_err = 0.0f;
    m_avg_curve_err = 0.0f;
    m_filter_primed = false;
  }
  void readRawSnapshot(uint16_t raw[8]) const {
    for (int i = 0; i < 8; ++i)
      raw[i] = (uint16_t)analogRead(SENSOR_PINS[i]);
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
  }

  static inline uint16_t medianOf3(uint16_t a, uint16_t b, uint16_t c) {
    uint16_t mn = (a < b) ? a : b;
    uint16_t mx = (a > b) ? a : b;
    uint16_t mn2 = (mx < c) ? mx : c;
    return (mn > mn2) ? mn : mn2;
  }

  bool process(float ds_step_mm, float kappa_filt, SensorEstimate &out_est) {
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
      if (filtered[i] > 20 && filtered[i] < 4075) {
        if (filtered[i] < m_adc_min[i])
          m_adc_min[i] =
              (uint16_t)(((uint32_t)7 * m_adc_min[i] + filtered[i]) >> 3);
        if (filtered[i] > m_adc_max[i])
          m_adc_max[i] =
              (uint16_t)(((uint32_t)7 * m_adc_max[i] + filtered[i]) >> 3);
      }
      int32_t span = (int32_t)m_adc_max[i] - (int32_t)m_adc_min[i];
      int32_t scaled =
          (span > 100)
              ? constrain(((int32_t)(filtered[i] - m_adc_min[i]) * 1000) / span,
                          0, 1000)
              : 0;
      int32_t norm =
          (span > 100) ? (ACTIVE_ON_BLACK ? scaled : (1000 - scaled)) : 0;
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
    bool in_oblique_xcross_zone = inPostGearZone(560.0f, 710.0f);
    bool in_loop_corridor = inPostGearZone(710.0f);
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
    bool ldr_t_bar =
        (m_pre_lost_straight_dist_mm > 120.0f) && (front_bar_eyes >= 5) &&
        (out_est.norm_filtered[3] >= 450 || out_est.norm_filtered[4] >= 450) &&
        (eye1 >= 220 && eye6 >= 220) && (front_total_mass >= 2100) &&
        (front_left_mass >= 800 && front_right_mass >= 800) &&
        (abs(front_mass_diff) < 1200);
    bool sym_cross =
        !is_bump_strip && !is_inv_cand && !front_inv_cand &&
        !m_inverted_mode && !m_in_maze &&
        (m_recent_inv_exit_dist_mm >= 120.0f) &&
        ((!has_inner_white_gap && front_active >= 5 &&
          front_total_mass >= 3400 && front_left_mass >= 1200 &&
          front_right_mass >= 1200 && abs(front_mass_diff) < 1200 &&
          eye1 > 300 && eye6 > 300) ||
         ldr_t_bar);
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
      // On Vong Loai SV, HUST starts ~3460mm after mat_line gaps (via R218 circle)
      bool in_post_loop_hust =
          m_passed_gap_after_inv && m_recent_gap_dist_mm >= 3380.0f;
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
            m_block_gap_after_cross && (m_pre_cross_straight_mm > 120.0f);
        if (hit_dead_end_t)
          m_in_maze = true;
        m_lost_was_sharp_corner =
            (m_corner_dir != 0) || hit_dead_end_t || m_in_maze;
        m_pre_lost_straight_dist_mm = 0.0f;
        m_lost_pivot_active = true;
        m_lost_pivot_dir =
            hit_dead_end_t
                ? MAZE_TURN_PREF
                : ((m_corner_dir != 0) ? m_corner_dir
                                       : ((m_last_valid_err >= 0.0f) ? 1 : -1));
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
        } else if (in_loop_corridor) {
          // Stay right on Y/tangent forks; stay centered when center/left cluster meets extreme +4220 wing
          bool is_loop_right_split = (max_c <= 2800.0f) || (min_c >= 1500.0f);
          pos = is_loop_right_split
                    ? max_c
                    : ((min_abs < 1800.0f) ? center_pos : best_pos);
        } else if (in_pre_gear_approach && min_abs < 1500.0f) {
          // Keep centered straight on hex-to-gear approach across X-crossing (2840, 1584)
          pos = center_pos;
        } else if (m_in_maze) {
          m_maze_clean_straight_mm = 0.0f;
          pos = (MAZE_TURN_PREF > 0) ? max_c : min_c;
        } else {
          pos = best_pos;
        }
        m_corner_dir = 0;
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
  bool inPostGearZone(float min_dist_mm, float max_dist_mm = 3450.0f) const {
    return m_passed_gap_after_inv && !m_in_maze &&
           (m_recent_gap_dist_mm >= min_dist_mm) &&
           (m_recent_gap_dist_mm < max_dist_mm);
  }
  uint16_t m_adc_min[8], m_adc_max[8], m_temporal_history[8][3];
  uint8_t m_hist_idx;
  bool m_filter_primed;
  float m_last_valid_err, m_lost_line_dist_mm,
      m_crossing_blank_dist_mm, m_overshoot_dist_mm;
  float m_corner_dist_mm, m_recent_cross_dist_mm, m_recent_lost_dist_mm,
      m_corner_brake_dist_mm;
  float m_pre_lost_straight_dist_mm, m_recent_gap_dist_mm,
      m_recent_bump_dist_mm, m_avg_curve_err;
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
                 float slew_rate = PWM_SLEW_RATE_MAX) {
    if (!(dt > 0.0f))
      dt = CONTROL_DT_SEC;
    float max_chg = slew_rate * dt;
    m_curr_pwmL +=
        constrain((float)target_pwmL - m_curr_pwmL, -max_chg, max_chg);
    m_curr_pwmR +=
        constrain((float)target_pwmR - m_curr_pwmR, -max_chg, max_chg);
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
        m_abs_kappa_filt(0), m_bend_sev(0), m_launch_v(0), m_kwin_ds_diff_mm(0),
        m_kwin_ds_sum_mm(0), m_first_run(true), m_maxspeed_mode(false) {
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
        m_abs_kappa_filt =
            (k_abs >= m_abs_kappa_filt)
                ? (m_abs_kappa_filt + 0.55f * (k_abs - m_abs_kappa_filt))
                : (m_abs_kappa_filt + 0.14f * (k_abs - m_abs_kappa_filt));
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
      m_launch_v = fmaxf(0.0f, 0.5f * (in.v_meas_L + in.v_meas_R));
      m_first_run = false;
    }
    float pos_rate = (in.line_pos - m_prev_line_pos) / dt;
    m_prev_line_pos = in.line_pos;
    m_filtered_deriv = constrain(
        m_alpha_d * (m_kd_line * pos_rate) + (1.0f - m_alpha_d) * m_filtered_deriv,
        -0.42f, 0.42f);
    // Deadbanded, smoothed-attack / distance-based slow-release bend severity
    float sev_raw = constrain((abs_err - 250.0f) / 2150.0f, 0.0f, 1.0f);
    float sev_rel = constrain(in.ds_step_mm / 90.0f, 0.002f, 0.15f);
    float sev_alpha = (sev_raw >= m_bend_sev) ? 0.08f : sev_rel;
    m_bend_sev += sev_alpha * (sev_raw - m_bend_sev);
    if (in.ctx.overshoot_damped && abs_err < 1400.0f && m_bend_sev < 0.45f)
      kp_eff *= 0.78f;
    float delta_v_cmd =
        constrain(kp_eff * in.line_error + m_filtered_deriv, -1.15f, 1.15f);
    if (in.fsm_state != RobotState::LINE_LOST) {
      m_launch_v = fminf(m_v_max, m_launch_v + LAUNCH_ACCEL_MPS2 * dt);
    }
    float v_base;
    if (in.fsm_state == RobotState::LINE_LOST) {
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
      bool max_straight_sprint =
          m_maxspeed_mode && !in.ctx.in_maze && !in.inverted_mode &&
          in.ctx.pre_lost_straight_dist_mm > m_straight_release_mm &&
          abs_err < 420.0f && k_eff < 0.70f &&
          m_bend_sev < 0.22f && in.ctx.corner_dir == 0;
      float corner_brake_dist = in.ctx.corner_brake_dist_mm;
      if (in.ctx.pre_lost_straight_dist_mm > m_straight_release_mm &&
          abs_err < 650.0f && k_eff < 0.9f &&
          in.ctx.corner_dir == 0) {
        corner_brake_dist = 999.0f;
        out.release_corner_brake = true;
      }
      if (max_straight_sprint) {
        v_base = m_v_max;
      }
      if (in.ctx.in_maze) {
        float maze_lim = (m_v_min > m_maze_cap) ? m_v_min : m_maze_cap;
        if (maze_lim < v_base)
          v_base = maze_lim;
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
      if (in.ctx.corner_dir != 0 || corner_brake_dist < brake_window_mm) {
        float eff_corner_cap =
            (m_v_min > m_corner_cap) ? m_v_min : m_corner_cap;
        if (eff_corner_cap < v_base)
          v_base = eff_corner_cap;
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

    auto calc_ff = [](float v_ref) -> float {
      if (fabsf(v_ref) > 0.01f)
        return ((v_ref > 0.0f) ? 1.0f : -1.0f) * MOTOR_DEADZONE_PWM +
               MOTOR_KV_FF * v_ref;
      return 0.0f;
    };
    float run_slew_max =
        (m_launch_v < LAUNCH_SLEW_HANDOFF_MPS &&
         in.fsm_state != RobotState::LINE_LOST && !in.ctx.in_maze)
            ? fminf(m_pwm_slew_max, LAUNCH_PWM_SLEW_MAX)
            : m_pwm_slew_max;
    out.eff_slew_rate =
        (in.fsm_state == RobotState::LINE_LOST)
            ? (in.ctx.lost_was_sharp_corner ? 28000.0f : 24000.0f)
            : ((in.ctx.recent_lost_dist_mm < 60.0f || in.ctx.in_maze)
                   ? 24000.0f
                   : run_slew_max);
    float bat_comp = (in.bat_voltage >= V_BAT_MIN_SAFE)
                         ? (V_BAT_NOMINAL / in.bat_voltage)
                         : 1.0f;
    // Cap PID anti-windup at base slew so fast LINE_LOST/maze recovery does not wind up I
    float max_delta = run_slew_max * dt;
    float u_L = m_pid_vel_L.compute(v_L_target, in.v_meas_L, dt,
                                    calc_ff(v_L_target), in.curr_pwm_L - max_delta,
                                    in.curr_pwm_L + max_delta, bat_comp);
    float u_R = m_pid_vel_R.compute(v_R_target, in.v_meas_R, dt,
                                    calc_ff(v_R_target), in.curr_pwm_R - max_delta,
                                    in.curr_pwm_R + max_delta, bat_comp);
    out.pwm_L = (int16_t)constrain((int32_t)(u_L * bat_comp), -PWM_MAX_DUTY,
                                   PWM_MAX_DUTY);
    out.pwm_R = (int16_t)constrain((int32_t)(u_R * bat_comp), -PWM_MAX_DUTY,
                                   PWM_MAX_DUTY);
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
      m_corner_cap, m_gap_speed, m_maze_cap, m_edge_cap, m_inv_cap,
      m_sharp_pivot_diff;
  float m_prev_line_pos, m_filtered_deriv, m_kappa_filt, m_abs_kappa_filt,
      m_bend_sev, m_launch_v, m_kwin_ds_diff_mm, m_kwin_ds_sum_mm;
  bool m_first_run, m_maxspeed_mode;
  DiscretePID m_pid_vel_L, m_pid_vel_R;
};

static Preferences s_prefs;
class StorageNVS {
public:
  void init() { s_prefs.begin("line_bot_19vl", false); }
  static uint32_t fletcher32Bytes(const uint8_t *p, size_t len) {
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
    return fletcher32Bytes(reinterpret_cast<const uint8_t *>(&pkt),
                           offsetof(NVS_ConfigPacket, crc));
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
  bool loadRunLog(RunLogPacket &out) {
    if (s_prefs.getBytesLength("run_log") != sizeof(RunLogPacket))
      return false;
    if (s_prefs.getBytes("run_log", &out, sizeof(RunLogPacket)) !=
        sizeof(RunLogPacket))
      return false;
    if (out.magic != RUN_LOG_MAGIC || out.count > RUN_LOG_MAX_SAMPLES)
      return false;
    uint32_t crc = fletcher32Bytes(
        reinterpret_cast<const uint8_t *>(out.samples),
        (size_t)out.count * sizeof(RunLogSample));
    return crc == out.checksum;
  }
  void saveRunLog(RunLogPacket &pkt) {
    if (pkt.count > RUN_LOG_MAX_SAMPLES)
      pkt.count = RUN_LOG_MAX_SAMPLES;
    pkt.magic = RUN_LOG_MAGIC;
    pkt.checksum = fletcher32Bytes(
        reinterpret_cast<const uint8_t *>(pkt.samples),
        (size_t)pkt.count * sizeof(RunLogSample));
    s_prefs.putBytes("run_log", &pkt, sizeof(RunLogPacket));
  }
  void clearRunLog() { s_prefs.remove("run_log"); }
};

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
              "[TOF][WARN] Boot FoV=%umm (<%umm) - kiem tra day/nap truoc!\n",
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
      reset();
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
  bool m_ok, m_avoid_active;
  uint16_t m_dist_mm, m_trig_dist_mm, m_med_buf[3];
  uint8_t m_near_count, m_med_idx;
  uint32_t m_last_poll_ms, m_last_near_ms, m_last_valid_ms;
};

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
  BypassPhase getPhase() const { return m_phase; }
  BypassCmd update(bool avoid_armed, bool tof_ok, bool tof_trigger,
                   uint16_t trig_dist_mm, float ds_L_mm, float ds_R_mm,
                   bool line_seen) {
    BypassCmd cmd = {false, false, false, 0.0f, 0.0f};
    if (m_phase == BypassPhase::ABORT)
      return cmd;
    if (m_phase == BypassPhase::DONE) {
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
    float dtheta_rad = (ds_R_mm - ds_L_mm) / WHEEL_TRACK_MM;
    float mid_th_rad = m_theta_rel_rad + 0.5f * dtheta_rad;
    m_x_rel_mm += ds_avg_mm * cosf(mid_th_rad);
    m_y_rel_mm += ds_avg_mm * sinf(mid_th_rad);
    m_theta_rel_rad += dtheta_rad;
    m_seg_dist_mm += fabsf(ds_avg_mm);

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
        if (m_seg_dist_mm >= BYPASS_SEEK_CURVE_START_MM)
          set_turn(-1.0f, v_seek, BYPASS_SEEK_CURVE_DIFF);
        else {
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

class RunLogger {
public:
  RunLogger()
      : m_active(false), m_prev_bypass(false), m_start_ms(0),
        m_next_s_mm(0.0f) {
    clear();
  }
  void clear() {
    m_pkt.magic = 0;
    m_pkt.count = 0;
    m_pkt.bypass_cnt = 0;
    m_pkt.run_ms = 0;
    m_pkt.checksum = 0;
    m_active = false;
    m_prev_bypass = false;
    m_start_ms = 0;
    m_next_s_mm = 0.0f;
  }
  void beginRun(uint32_t now_ms) {
    clear();
    m_active = true;
    m_start_ms = now_ms;
  }
  void recordStep(uint32_t now_ms, float s_mm, float line_err, float v_L_mps,
                  float v_R_mps, float kappa, RobotState st,
                  const TofStatus &tof, bool bypass_active, bool inverted,
                  bool in_maze, uint8_t act_eyes, bool finished) {
    if (!m_active)
      return;
    if (bypass_active && !m_prev_bypass)
      m_pkt.bypass_cnt++;
    bool edge = (bypass_active != m_prev_bypass) || finished ||
                (st == RobotState::EMERGENCY_STOP);
    m_prev_bypass = bypass_active;
    if (!edge && s_mm < m_next_s_mm)
      return;
    if (m_pkt.count < RUN_LOG_MAX_SAMPLES) {
      RunLogSample &smp = m_pkt.samples[m_pkt.count++];
      smp.line_err = (int16_t)constrain((int)lroundf(line_err), -5000, 5000);
      smp.s_cm = (uint16_t)constrain((int)lroundf(s_mm * 0.1f), 0, 65535);
      smp.tof_mm = tof.dist_mm;
      smp.vL_cmps =
          (uint8_t)constrain((int)lroundf(fabsf(v_L_mps) * 100.0f), 0, 255);
      smp.vR_cmps =
          (uint8_t)constrain((int)lroundf(fabsf(v_R_mps) * 100.0f), 0, 255);
      smp.kappa_x10 = (int8_t)constrain((int)lroundf(kappa * 10.0f), -127, 127);
      smp.state = static_cast<uint8_t>(st);
      smp.flags = (bypass_active ? RL_BYPASS_ACTIVE : 0) |
                  (tof.avoid_active ? RL_AVOID_ACTIVE : 0) |
                  (tof.near_caution ? RL_NEAR_CAUTION : 0) |
                  (inverted ? RL_INVERTED : 0) | (in_maze ? RL_IN_MAZE : 0) |
                  (finished ? RL_FINISHED : 0);
      smp.act_eyes = act_eyes;
    }
    m_next_s_mm = s_mm + RUN_LOG_STEP_MM;
    m_pkt.run_ms = now_ms - m_start_ms;
  }
  uint16_t finishRun(uint32_t now_ms) {
    if (m_active) {
      m_pkt.run_ms = now_ms - m_start_ms;
      m_active = false;
    }
    return m_pkt.count;
  }
  RunLogPacket &packet() { return m_pkt; }
  const RunLogPacket &packet() const { return m_pkt; }
  uint16_t getCount() const { return m_pkt.count; }
  void printSummary() const {
    if (m_pkt.count == 0) {
      Serial.println("[LOG] Chua co du lieu luot chay.");
      return;
    }
    const RunLogSample &last = m_pkt.samples[m_pkt.count - 1];
    Serial.printf(
        "[LOG] count=%u run_ms=%lu bypass_cnt=%u end_s=%umm end_st=%u\n",
        (unsigned)m_pkt.count, (unsigned long)m_pkt.run_ms,
        (unsigned)m_pkt.bypass_cnt, (unsigned)last.s_cm * 10U,
        (unsigned)last.state);
  }
  void dumpSerial() const {
    if (m_pkt.count == 0) {
      Serial.println("[LOG] Trong (chua co du lieu).");
      return;
    }
    uint16_t n = (m_pkt.count <= RUN_LOG_MAX_SAMPLES) ? m_pkt.count
                                                      : RUN_LOG_MAX_SAMPLES;
    Serial.printf("# RUN_LOG_19_12 count=%u run_ms=%lu bypass_cnt=%u\n",
                  (unsigned)n, (unsigned long)m_pkt.run_ms,
                  (unsigned)m_pkt.bypass_cnt);
    Serial.println("idx,s_mm,err,vL,vR,kappa,tof_mm,st,eyes,byp,inv,maze,fin");
    for (uint16_t i = 0; i < n; ++i) {
      const RunLogSample &smp = m_pkt.samples[i];
      Serial.printf("%u,%u,%d,%.2f,%.2f,%.1f,%u,%u,%u,%u,%u,%u,%u\n",
                    (unsigned)i, (unsigned)smp.s_cm * 10U, (int)smp.line_err,
                    smp.vL_cmps * 0.01f, smp.vR_cmps * 0.01f,
                    smp.kappa_x10 * 0.1f, (unsigned)smp.tof_mm,
                    (unsigned)smp.state, (unsigned)smp.act_eyes,
                    (unsigned)((smp.flags & RL_BYPASS_ACTIVE) ? 1 : 0),
                    (unsigned)((smp.flags & RL_INVERTED) ? 1 : 0),
                    (unsigned)((smp.flags & RL_IN_MAZE) ? 1 : 0),
                    (unsigned)((smp.flags & RL_FINISHED) ? 1 : 0));
      if ((i & 15U) == 15U)
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    Serial.println("# END_RUN_LOG");
  }

private:
  RunLogPacket m_pkt;
  bool m_active, m_prev_bypass;
  uint32_t m_start_ms;
  float m_next_s_mm;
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
      : m_bat_voltage(10.0f), m_calib_state(HIGH), m_start_state(HIGH),
        m_mode_state(HIGH), m_last_debounce(0), m_start_press_ms(0),
        m_start_long_fired(false), m_wait_start_release(false),
        m_btn_calib(false), m_btn_start(false), m_btn_mode(false),
        m_oled_ok(false), m_mode_blink_count(0), m_mode_blink_start_ms(0),
        m_last_oled_ms(0), m_last_oled_state(RobotState::EMERGENCY_STOP) {}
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
    Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
    Wire.setClock(400000);
    Wire.setTimeOut(20);
    m_oled_ok = s_display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
    if (!m_oled_ok)
      m_oled_ok = s_display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
    if (m_oled_ok) {
      s_display.setTextWrap(false);
      s_display.clearDisplay();
      s_display.setTextColor(SSD1306_WHITE);
      s_display.setTextSize(1);
      s_display.setCursor(6, 20);
      s_display.println(F("19/12 CASCADE 1kHz"));
      s_display.setCursor(16, 36);
      s_display.println(F("HAIBUI HW READY"));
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
    if (is_stopped && m_mode_state == LOW && m == HIGH)
      m_btn_mode = true;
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
    s_display.printf("19/12 %-5s [%s]", spd_str, st_str);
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
    if (isStoppedState(telem.state))
      return;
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
  uint32_t m_last_debounce, m_start_press_ms;
  bool m_start_long_fired, m_wait_start_release;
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
static TofObstacleSensor g_tof_sensor;
static ObstacleBypassController g_obstacle_bypass;
static RunLogger g_run_logger;

static volatile RobotState g_sys_state = RobotState::IDLE;
static volatile SpeedMode g_speed_mode = DEFAULT_SPEED_MODE;
static SpeedMode g_pending_speed_mode = DEFAULT_SPEED_MODE;
static bool g_req_start_run = false;
static bool g_req_stop_run = false;
static bool g_req_calib = false;
static bool g_req_apply_mode = false;
static bool g_req_save_mode = false;
static bool g_req_log_mode = false;
static bool g_request_nvs_save = false;
static bool g_req_runlog_save = false;
static TofStatus s_tof_snapshot = {false, false, false, TOF_INVALID_DIST_MM,
                                   TOF_INVALID_DIST_MM};
static BypassPhase s_bypass_phase_snapshot = BypassPhase::IDLE;
static portMUX_TYPE s_ctrl_cmd_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_nvs_mux = portMUX_INITIALIZER_UNLOCKED;
static NVS_ConfigPacket s_nvs_snapshot = {};
static uint32_t g_calib_start_ms = 0;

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
      } else if (strcmp(cmd, "status") == 0 || strcmp(cmd, "diag") == 0) {
        RobotTelemetry t_snap = {};
        UIDisplay::fetchTelemetry(t_snap);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        SpeedMode cur_or_pending =
            g_req_apply_mode ? g_pending_speed_mode : g_speed_mode;
        TofStatus ts = s_tof_snapshot;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        const SpeedProfile &prof =
            SPEED_PROFILES[static_cast<uint8_t>(cur_or_pending)];
        Serial.printf("[STATUS] 19_12_LOG_VL | Speed=%s vMin=%.2f vMax=%.2f "
                      "State=%u | log=%u\n",
                      prof.name, prof.v_min, prof.v_max, (unsigned)t_snap.state,
                      (unsigned)g_run_logger.getCount());
        Serial.printf("[TOF] ok=%d dist=%umm trig=%umm avoid=%d caution=%d\n",
                      (int)ts.sensor_ok, (unsigned)ts.dist_mm,
                      (unsigned)ts.trig_dist_mm, (int)ts.avoid_active,
                      (int)ts.near_caution);
      } else if (strcmp(cmd, "tof") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        TofStatus ts = s_tof_snapshot;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        Serial.printf("[TOF] ok=%d dist=%umm trig=%umm avoid=%d caution=%d\n",
                      (int)ts.sensor_ok, (unsigned)ts.dist_mm,
                      (unsigned)ts.trig_dist_mm, (int)ts.avoid_active,
                      (int)ts.near_caution);
      } else if (strcmp(cmd, "raw") == 0) {
        uint16_t raw[8];
        g_sensor_array.readRawSnapshot(raw);
        Serial.printf("[RAW] %u %u %u %u %u %u %u %u\n", raw[0], raw[1], raw[2],
                      raw[3], raw[4], raw[5], raw[6], raw[7]);
      } else if (strcmp(cmd, "calib") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_req_calib = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        Serial.println("[CMD] CALIB");
      } else if (strcmp(cmd, "log") == 0 || strcmp(cmd, "log info") == 0) {
        g_run_logger.printSummary();
      } else if (strcmp(cmd, "log dump") == 0) {
        g_run_logger.dumpSerial();
      } else if (strcmp(cmd, "log clear") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_req_runlog_save = false;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_run_logger.clear();
        g_storage_nvs.clearRunLog();
        Serial.println("[LOG] Da xoa log trong RAM va NVS.");
      } else if (strcmp(cmd, "help") == 0) {
        Serial.println("Commands: mode1..4 | save | status | diag | tof | raw | calib | log | log dump | log clear");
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
        g_sensor_array.finalizeCalibration();
      }
      bool save_log = (cur_state_snap == RobotState::RUNNING) &&
                      (g_run_logger.finishRun(millis()) >= 5U);
      g_obstacle_bypass.reset();
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      g_sys_state = RobotState::IDLE;
      s_bypass_phase_snapshot = BypassPhase::IDLE;
      if (save_log)
        g_req_runlog_save = true;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      g_motor_encoder.coast();
      g_cascade_ctrl.reset();
      last_fsm_state = RobotState::IDLE;
    } else {
      if (do_apply_mode) {
        applySpeedMode(req_mode, do_save_mode, false);
      }
      if (do_calib) {
        g_sensor_array.beginManualCalibration();
        g_calib_start_ms = millis();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::CALIBRATING;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      } else if (do_start) {
        g_motor_encoder.resetOdometry();
        g_cascade_ctrl.reset();
        g_sensor_array.resetFSM();
        g_obstacle_bypass.reset();
        g_run_logger.beginRun(millis());
        last_fsm_state = RobotState::IDLE;
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        s_bypass_phase_snapshot = BypassPhase::IDLE;
        g_sys_state = RobotState::RUNNING;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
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
      last_fsm_state = RobotState::IDLE;
      break;
    case RobotState::CALIBRATING: {
      last_fsm_state = RobotState::IDLE;
      uint32_t elapsed = millis() - g_calib_start_ms;
      g_sensor_array.sampleCalibrationStep();
      if (elapsed < 450)
        g_motor_encoder.setOutput(-CALIB_SPIN_PWM, CALIB_SPIN_PWM, dt,
                                  CALIB_SLEW_RATE);
      else if (elapsed < 1350)
        g_motor_encoder.setOutput(CALIB_SPIN_PWM, -CALIB_SPIN_PWM, dt,
                                  CALIB_SLEW_RATE);
      else if (elapsed < 1800)
        g_motor_encoder.setOutput(-CALIB_SPIN_PWM, CALIB_SPIN_PWM, dt,
                                  CALIB_SLEW_RATE);
      else if (elapsed < 2400)
        g_motor_encoder.coast();
      else {
        g_motor_encoder.activeBrake();
        g_sensor_array.finalizeCalibration();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::IDLE;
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
                             sensor_est);
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      TofStatus tof_snap = s_tof_snapshot;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      bool line_seen_now = (sensor_est.total_mass >= LINE_DETECT_SUM_TH) &&
                           (sensor_est.active_count >= 1);
      bool bypass_arm_now =
          g_sensor_array.isAvoidArmed() &&
          (fabsf(g_cascade_ctrl.getKappaFilt()) <= TOF_DISARM_KAPPA_MAX);
      BypassCmd bcmd = g_obstacle_bypass.update(
          bypass_arm_now, tof_snap.sensor_ok, tof_snap.avoid_active,
          tof_snap.trig_dist_mm, g_motor_encoder.getLastDsL(),
          g_motor_encoder.getLastDsR(), line_seen_now);
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      s_bypass_phase_snapshot = g_obstacle_bypass.getPhase();
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      if (bcmd.abort) {
        g_run_logger.recordStep(
            millis(), g_motor_encoder.getTotalDistance(), sensor_est.line_error,
            v_meas_L, v_meas_R, g_cascade_ctrl.getKappaFilt(),
            RobotState::EMERGENCY_STOP, tof_snap, false,
            sensor_est.inverted_mode, g_sensor_array.getInMaze(),
            sensor_est.active_count, false);
        g_run_logger.finishRun(millis());
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::EMERGENCY_STOP;
        g_req_runlog_save = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_motor_encoder.activeBrake();
        last_fsm_state = RobotState::IDLE;
        break;
      }
      if (bcmd.active) {
        vL_cmd = bcmd.v_L_cmd;
        vR_cmd = bcmd.v_R_cmd;
        v_base_cmd = 0.5f * (vL_cmd + vR_cmd);
        g_cascade_ctrl.computeWheelPwmOnly(
            vL_cmd, vR_cmd, v_meas_L, v_meas_R, g_motor_encoder.getCurrPwmL(),
            g_motor_encoder.getCurrPwmR(), g_ui_display.getBatteryVoltage(), dt,
            BYPASS_SLEW_RATE, pwmL, pwmR);
        g_motor_encoder.setOutput(pwmL, pwmR, dt, BYPASS_SLEW_RATE);
        g_run_logger.recordStep(
            millis(), g_motor_encoder.getTotalDistance(), sensor_est.line_error,
            v_meas_L, v_meas_R, g_cascade_ctrl.getKappaFilt(),
            RobotState::RUNNING, tof_snap, true, sensor_est.inverted_mode,
            g_sensor_array.getInMaze(), sensor_est.active_count, false);
        break;
      }
      if (bcmd.finished) {
        g_sensor_array.resetAfterBypass();
        g_sensor_array.process(0.0f, 0.0f, sensor_est);
        g_cascade_ctrl.resyncLinePosition(sensor_est.line_pos);
      }
      if (sensor_est.state_suggestion == RobotState::FINISH_STOP) {
        g_run_logger.recordStep(
            millis(), g_motor_encoder.getTotalDistance(), sensor_est.line_error,
            v_meas_L, v_meas_R, g_cascade_ctrl.getKappaFilt(),
            RobotState::FINISH_STOP, tof_snap, false, sensor_est.inverted_mode,
            g_sensor_array.getInMaze(), sensor_est.active_count, true);
        g_run_logger.finishRun(millis());
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::FINISH_STOP;
        g_req_runlog_save = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_motor_encoder.activeBrake();
        last_fsm_state = RobotState::IDLE;
        break;
      }
      if (sensor_est.state_suggestion == RobotState::EMERGENCY_STOP) {
        g_run_logger.recordStep(
            millis(), g_motor_encoder.getTotalDistance(), sensor_est.line_error,
            v_meas_L, v_meas_R, g_cascade_ctrl.getKappaFilt(),
            RobotState::EMERGENCY_STOP, tof_snap, false,
            sensor_est.inverted_mode, g_sensor_array.getInMaze(),
            sensor_est.active_count, false);
        g_run_logger.finishRun(millis());
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::EMERGENCY_STOP;
        g_req_runlog_save = true;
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
      ControlInput ctrl_in = {};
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
      g_sensor_array.fillControlContext(ctrl_in.ctx);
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
      g_motor_encoder.setOutput(pwmL, pwmR, dt, ctrl_out.eff_slew_rate);
      g_run_logger.recordStep(
          millis(), g_motor_encoder.getTotalDistance(), sensor_est.line_error,
          v_meas_L, v_meas_R, g_cascade_ctrl.getKappaFilt(),
          sensor_est.state_suggestion, tof_snap, false,
          sensor_est.inverted_mode, g_sensor_array.getInMaze(),
          sensor_est.active_count, false);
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
  bool arm_start_pending = false;
  uint32_t arm_start_until_ms = 0;
  uint32_t last_ui_ms = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(TOF_TASK_DELAY_MS));
    uint32_t now_ms = millis();
    // Poll VL53L0X non-blocking moi 10 ms tren Core 0 de khong chan vong 1 kHz Core 1
    g_tof_sensor.poll(now_ms);
    TofStatus t_now = g_tof_sensor.getStatus();
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    s_tof_snapshot = t_now;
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
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (ui_log_mode) {
      logSpeedModeSerial(ui_speed_mode);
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
    bool do_runlog_save = false;
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    if (g_request_nvs_save && is_stopped && !arm_start_pending &&
        !g_req_start_run) {
      g_request_nvs_save = false;
      do_nvs_save = true;
    }
    if (g_req_runlog_save && is_stopped) {
      g_req_runlog_save = false;
      do_runlog_save = true;
    }
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (do_nvs_save) {
      NVS_ConfigPacket pkt;
      portENTER_CRITICAL(&s_nvs_mux);
      pkt = s_nvs_snapshot;
      portEXIT_CRITICAL(&s_nvs_mux);
      g_storage_nvs.save(pkt);
    }
    if (do_runlog_save) {
      g_storage_nvs.saveRunLog(g_run_logger.packet());
      Serial.printf("[LOG] Da luu %u mau vao NVS (go 'log dump' de doc)\n",
                    (unsigned)g_run_logger.getCount());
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
  Serial.printf("[BOOT] Geom W=%.3f L=%.1f PCB=%.0fx%.0fmm Wing=%.0fx%.0fmm "
                "Holes=%.0fmm Pitch=%.1fmm Vbat=%.1fV\n",
                WHEEL_TRACK_MM, SENSOR_BAR_LENGTH_MM, PCB_WIDTH_MM,
                PCB_LENGTH_MM, ARC_WIDTH_MM, ARC_CURVATURE_MM,
                MOUNT_HOLE_PITCH_MM, SENSOR_PITCH_MM, V_BAT_NOMINAL);

  g_motor_encoder.init();
  g_sensor_array.init();
  g_cascade_ctrl.init();
  g_storage_nvs.init();
  g_ui_display.init();

#if defined(USE_OLED_SSD1306) || ENABLE_VL53L0X
  // BAT BUOC goi Wire.begin(23,15) TRUOC g_tof_sensor.init() de khong cham GPIO21/22 motor
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  Wire.setClock(100000);
#endif
#if ENABLE_VL53L0X
  if (g_tof_sensor.init()) {
    Serial.printf("[TOF] VL53L0X OK @ 0x%02X (trig=%umm offset=%dmm)\n",
                  TOF_I2C_ADDR, (unsigned)TOF_AVOID_TRIG_MM,
                  (int)TOF_OFFSET_MM);
    g_tof_sensor.checkBootFovWarning();
  } else {
    Serial.println("[TOF][WARN] VL53L0X init FAILED - chi chay bam line!");
  }
#endif
  if (g_storage_nvs.loadRunLog(g_run_logger.packet())) {
    Serial.printf("[LOG] Da tai log cu tu NVS (%u mau, %lu ms)\n",
                  (unsigned)g_run_logger.getCount(),
                  (unsigned long)g_run_logger.packet().run_ms);
  }

  NVS_ConfigPacket cfg;
  bool nvs_loaded = g_storage_nvs.load(cfg);
  bool calib_valid = true;
  if (nvs_loaded) {
    for (int i = 0; i < 8; i++) {
      if (cfg.adc_min[i] >= cfg.adc_max[i] || cfg.adc_max[i] > 4095) {
        calib_valid = false;
        break;
      }
    }
  }
  bool nvs_valid = nvs_loaded && calib_valid && isfinite(cfg.kp_base) &&
                   cfg.kp_base > 0.0f && isfinite(cfg.kp_nonlin) &&
                   cfg.kp_nonlin >= 0.0f && isfinite(cfg.kd_line) &&
                   cfg.kd_line >= 0.0f && isfinite(cfg.kp_motor) &&
                   cfg.kp_motor >= 0.0f && isfinite(cfg.ki_motor) &&
                   cfg.ki_motor >= 0.0f && isfinite(cfg.v_min) &&
                   isfinite(cfg.v_max) && isfinite(cfg.k_curve_spd) &&
                   cfg.k_curve_spd >= 0.0f && cfg.v_min >= 0.1f &&
                   cfg.v_max >= cfg.v_min && cfg.v_max <= V_WHEEL_SAT_MPS &&
                   cfg.speed_mode <= 3;
  if (nvs_valid) {
    g_sensor_array.setCalibration(cfg.adc_min, cfg.adc_max);
    g_cascade_ctrl.setOuterGains(cfg.kp_base, cfg.kp_nonlin, cfg.kd_line,
                                 DEFAULT_ALPHA_EMA_D);
    g_cascade_ctrl.setInnerGains(cfg.kp_motor, cfg.ki_motor);
    g_cascade_ctrl.setSpeedLimits(cfg.v_min, cfg.v_max);
    g_cascade_ctrl.setKCurveSpd(cfg.k_curve_spd);
    g_speed_mode = (cfg.speed_mode <= 3)
                       ? static_cast<SpeedMode>(cfg.speed_mode)
                       : DEFAULT_SPEED_MODE;
    const SpeedProfile &prof =
        SPEED_PROFILES[static_cast<uint8_t>(g_speed_mode)];
    g_cascade_ctrl.applyDynamicProfile(prof);
    g_cascade_ctrl.setMaxspeedMode(g_speed_mode == SpeedMode::MAX);
  } else {
    applySpeedMode(DEFAULT_SPEED_MODE, false);
  }

  xTaskCreatePinnedToCore(Task_Realtime_Control_Core1, "Control_Core1", 6144,
                          NULL, 5, &g_handle_control_core1, 1);
  xTaskCreatePinnedToCore(Task_UI_And_Telemetry_Core0, "UI_Core0", 6144, NULL,
                          1, &g_handle_ui_core0, 0);
}

void loop() { vTaskDelete(NULL); }