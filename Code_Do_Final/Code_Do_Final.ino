// ==============================================================================
// Code Do Final (HRC 2026 & Da nang) — ESP32 1000 Hz Cascade PD-PI + Centripetal Velocity Profile
// SpeedMode=VUA | kpBase=0.00022f, kdLine=0.000027f, vMin=0.62f, vMax=1.50f, kCurveSpd=0.00011f, kpMotor=220.0f, kiMotor=600.0f
// CAD Geometry: W=150 mm, L=168.5 mm, CurvedWing=74x17 mm, MountHoles=20mm, SensorPitch=12mm (10.0V Nominal)
// ==============================================================================
// Variant metadata tags parsed by the Web Simulator .ino compiler
#define QUAL_19_12_MODE 0
#define GENERIC_TRACK_MODE 0
#define MAZE_TURN_PREF 1
#define GENERIC_GAP_MAX_MM 95.0f
#define FINISH_STOP_ENABLED 1
#define FINISH_MIN_TRACK_DIST_MM 12000.0f
#define FINISH_BOX_LOST_MM 215.0f
#define BTN_START_HOLD_CALIB 1

#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <driver/pcnt.h>
#include <esp_arduino_version.h>
#include <soc/gpio_reg.h>
#include <math.h>
#include <string.h>

// Uncomment to enable SSD1306 I2C OLED display (requires Adafruit_GFX & Adafruit_SSD1306)
// #define USE_OLED_SSD1306
#ifdef USE_OLED_SSD1306
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#endif

// ==============================================================================
// 1. PINOUT & MECHANICAL CONFIGURATION (1 = Xe thuc te, 0 = Mach PCNT cu)
// ==============================================================================
#ifndef USE_REAL_ROBOT_PINOUT
#define USE_REAL_ROBOT_PINOUT 1
#endif

constexpr uint8_t SENSOR_PINS[8]  = {36, 39, 34, 35, 32, 33, 25, 26};
#if USE_REAL_ROBOT_PINOUT
#define ACTIVE_ON_BLACK 0
#define ENABLE_BAT_ADC  0
#if ENABLE_BAT_ADC
#error "PIN_BAT_ADC (GPIO27) xung dot voi PIN_PWMB (GPIO27) khi USE_REAL_ROBOT_PINOUT=1"
#endif
constexpr uint8_t PIN_AIN1        = 18;
constexpr uint8_t PIN_AIN2        = 21;
constexpr uint8_t PIN_PWMA        = 14;
constexpr uint8_t PIN_BIN1        = 22;
constexpr uint8_t PIN_BIN2        = 19;
constexpr uint8_t PIN_PWMB        = 27;
#ifdef USE_OLED_SSD1306
constexpr int8_t  PIN_STBY        = -1; // GPIO23 dung cho OLED SDA; STBY noi cung 3.3V
#else
constexpr int8_t  PIN_STBY        = 23;
#endif
constexpr uint8_t PIN_ENC_L_A     = 4;
constexpr uint8_t PIN_ENC_L_B     = 5;
constexpr uint8_t PIN_ENC_R_A     = 16;
constexpr uint8_t PIN_ENC_R_B     = 17;
constexpr int8_t  ENC_L_SIGN      = -1;
constexpr int8_t  ENC_R_SIGN      = 1;
constexpr uint8_t PIN_BAT_ADC     = 27;
constexpr uint8_t PIN_OLED_SDA    = 23;
constexpr uint8_t PIN_OLED_SCL    = 15;
constexpr uint8_t PIN_BTN_CALIB   = 0;
constexpr uint8_t PIN_BTN_START   = 13;
constexpr uint8_t PIN_BTN_MODE    = 12; // CANH BAO GPIO12/MTDI (strapping): KHONG keo HIGH hoac giu nut khi bat nguon
constexpr int8_t  PIN_LED         = 2;
constexpr float WHEEL_DIAMETER_MM = 68.0f;
constexpr float ENCODER_PPR_4X    = 408.3f;
#else
#define ACTIVE_ON_BLACK 1
#define ENABLE_BAT_ADC  1
constexpr uint8_t PIN_AIN1        = 12;
constexpr uint8_t PIN_AIN2        = 15;
constexpr uint8_t PIN_PWMA        = 4;
constexpr uint8_t PIN_BIN1        = 23;
constexpr uint8_t PIN_BIN2        = 2;
constexpr uint8_t PIN_PWMB        = 5;
constexpr int8_t  PIN_STBY        = -1;
constexpr uint8_t PIN_ENC_L_A     = 16;
constexpr uint8_t PIN_ENC_L_B     = 17;
constexpr uint8_t PIN_ENC_R_A     = 18;
constexpr uint8_t PIN_ENC_R_B     = 19;
constexpr int8_t  ENC_L_SIGN      = 1;
constexpr int8_t  ENC_R_SIGN      = 1;
constexpr uint8_t PIN_BAT_ADC     = 27;
constexpr uint8_t PIN_OLED_SDA    = 21;
constexpr uint8_t PIN_OLED_SCL    = 22;
constexpr uint8_t PIN_BTN_CALIB   = 0;
constexpr uint8_t PIN_BTN_START   = 13;
constexpr uint8_t PIN_BTN_MODE    = 14;
constexpr int8_t  PIN_LED         = -1; // GPIO2 trung PIN_BIN2 tren mach PCNT cu -> tat LED
constexpr float WHEEL_DIAMETER_MM = 65.0f;
constexpr float ENCODER_PPR_4X    = 880.0f;
#endif
constexpr float WHEEL_TRACK_MM          = 150.0f;
constexpr float SENSOR_BAR_LENGTH_MM    = 168.5f;
constexpr float ARC_WIDTH_MM            = 74.0f;
constexpr float ARC_CURVATURE_MM        = 17.0f;
constexpr float MOUNT_HOLE_PITCH_MM     = 20.0f;
constexpr float SENSOR_PITCH_MM         = 12.0f;
constexpr float MM_PER_PULSE_4X         = (3.141592653589793f * WHEEL_DIAMETER_MM) / ENCODER_PPR_4X;

constexpr uint32_t CONTROL_FREQ_HZ      = 1000;
constexpr float CONTROL_DT_SEC          = 1.0f / (float)CONTROL_FREQ_HZ;
constexpr uint32_t UI_FREQ_HZ           = 20;
constexpr uint32_t UI_DT_MS             = 1000 / UI_FREQ_HZ;

constexpr uint32_t PWM_FREQ_HZ          = 20000;
constexpr uint8_t  PWM_RES_BITS         = 10;
constexpr int32_t  PWM_MAX_DUTY         = 1023;
constexpr uint8_t  LEDC_CH_LEFT         = 0;
constexpr uint8_t  LEDC_CH_RIGHT        = 1;
constexpr float    PWM_SLEW_RATE_MAX    = 7500.0f;

constexpr int32_t  SENSOR_WEIGHTS[8]    = {-3100, -2500, -1500, -500, 500, 1500, 2500, 3100};
constexpr uint16_t SENSOR_NOISE_TH      = 80;
constexpr uint32_t LINE_DETECT_SUM_TH   = 180;
constexpr float    LINE_LOSS_GAIN       = 1.20f;

constexpr float CROSSING_BLANK_DIST_MM  = 35.0f;
constexpr float OVERSHOOT_DAMP_DIST_MM  = 65.0f;
constexpr float EMERGENCY_STOP_DIST_MM  = 500.0f;

// Tuned Cascade Parameters synced from Simulator UI
constexpr float DEFAULT_KP_BASE         = 0.00022f;
constexpr float DEFAULT_KP_NONLIN       = 0.000010f;
constexpr float DEFAULT_KD_LINE         = 0.000027f;
constexpr float DEFAULT_ALPHA_EMA_D     = 0.22f;

constexpr float DEFAULT_V_MAX           = 1.50f;
constexpr float DEFAULT_V_MIN           = 0.62f;
constexpr float DEFAULT_K_CURVE_SPD     = 0.00011f;
constexpr float DEFAULT_K_RATE_SPD      = 0.00004f;
constexpr float V_CORNER_MAX            = 0.72f;
constexpr float V_PIVOT_BASE            = 0.28f;
constexpr float V_PIVOT_DIFF            = 0.72f;

constexpr float DEFAULT_KP_MOTOR        = 220.0f;
constexpr float DEFAULT_KI_MOTOR        = 600.0f;
constexpr float MOTOR_INTEGRAL_LIMIT    = 300.0f;

constexpr float MOTOR_DEADZONE_PWM      = 107.0f;
constexpr float MOTOR_KV_FF             = 289.0f;
constexpr float V_BAT_NOMINAL           = 10.0f;
constexpr float V_BAT_MIN_SAFE          = 6.5f;
constexpr uint32_t NVS_MAGIC_SIGNATURE  = 0xA55A2031UL;

enum class SpeedMode : uint8_t { CHAM = 0, VUA = 1, NHANH = 2 };
struct SpeedProfile {
    const char* name;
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
};
constexpr SpeedMode DEFAULT_SPEED_MODE = SpeedMode::VUA;
static const SpeedProfile SPEED_PROFILES[3] = {
    {"CHAM", 0.58f, 1.35f, 0.00022f, 0.000027f, 0.00011f, 6.0f, 260.0f, 170.0f, 7000.0f, 0.90f, 1.15f, 0.86f},
    {"VUA", 0.62f, 1.50f, 0.00022f, 0.000027f, 0.00011f, 6.0f, 240.0f, 160.0f, 7500.0f, 0.94f, 1.20f, 0.90f},
    {"NHANH", 0.78f, 2.15f, 0.00024f, 0.000035f, 0.00014f, 5.9f, 200.0f, 130.0f, 9500.0f, 1.02f, 1.40f, 1.02f},
};

// ==============================================================================
// 2. DATA STRUCTURES
// ==============================================================================
enum class RobotState : uint8_t {
    IDLE = 0, CALIBRATING = 1, RUNNING = 2, CROSSING_BLANK = 3, LINE_LOST = 4, EMERGENCY_STOP = 5, GAP_BRIDGE = 6, FINISH_STOP = 7
};

struct SensorEstimate {
    float    line_pos;
    float    line_error;
    uint16_t norm_raw[8];
    uint16_t norm_filtered[8];
    uint32_t total_mass;
    uint8_t  active_count;
    bool     inverted_mode;
    RobotState state_suggestion;
};

struct RobotTelemetry {
    float       line_pos;
    float       line_error;
    float       v_base_cmd;
    float       v_L_cmd;
    float       v_R_cmd;
    float       v_L_meas;
    float       v_R_meas;
    float       total_dist_mm;
    float       bat_voltage;
    int16_t     pwm_L;
    int16_t     pwm_R;
    uint16_t    sensor_norm[8];
    RobotState  state;
    SpeedMode   speed_mode;
    uint32_t    loop_count;
};

#pragma pack(push, 1)
struct NVS_ConfigPacket {
    uint32_t magic;
    uint16_t adc_min[8];
    uint16_t adc_max[8];
    float    kp_base;
    float    kp_nonlin;
    float    kd_line;
    float    kp_motor;
    float    ki_motor;
    float    v_max;
    float    v_min;
    float    k_curve_spd;
    uint8_t  speed_mode;
    uint8_t  reserved[3];
    uint32_t crc;
};
#pragma pack(pop)
static_assert(sizeof(NVS_ConfigPacket) == 76, "NVS_ConfigPacket must be 76 bytes");

// ==============================================================================
// 3. SUBSYSTEM CLASSES (DiscretePID, SensorArray, MotorEncoder, Cascade, NVS, UI)
// ==============================================================================
class DiscretePID {
public:
    DiscretePID()
        : m_kp(0.0f), m_ki(0.0f), m_kd(0.0f), m_alpha_d(0.25f), m_out_min(-1023.0f), m_out_max(1023.0f),
          m_int_limit(300.0f), m_integral(0.0f), m_prev_meas(0.0f), m_filtered_d(0.0f), m_first_run(true) {}

    void init(float kp, float ki, float kd, float alpha_d, float out_min, float out_max, float int_limit) {
        m_kp = kp; m_ki = ki; m_kd = kd; m_alpha_d = alpha_d;
        m_out_min = out_min; m_out_max = out_max; m_int_limit = int_limit;
        reset();
    }
    void reset() { m_integral = 0; m_prev_meas = 0; m_filtered_d = 0; m_first_run = true; }
    void setGains(float kp, float ki, float kd) { m_kp = kp; m_ki = ki; m_kd = kd; }
    float getKp() const { return m_kp; }
    float getKi() const { return m_ki; }
    float getIntegral() const { return m_integral; }
    void setIntegral(float val) { m_integral = constrain(val, -m_int_limit, m_int_limit); }

    float compute(float target, float measured, float dt, float ff = 0.0f, float slew_lo = -PWM_MAX_DUTY, float slew_hi = PWM_MAX_DUTY, float bat_comp = 1.0f) {
        if (dt <= 0.0f) dt = 0.001f;
        float error = target - measured;
        if (m_first_run) { m_prev_meas = measured; m_filtered_d = 0.0f; m_first_run = false; }
        float meas_rate = (measured - m_prev_meas) / dt;
        m_prev_meas = measured;
        float d_raw = -m_kd * meas_rate;
        m_filtered_d = m_alpha_d * d_raw + (1.0f - m_alpha_d) * m_filtered_d;
        float p_term = m_kp * error;
        float u_unsat_scaled = (ff + p_term + m_integral + m_filtered_d) * bat_comp;
        float hi_lim = (slew_hi < m_out_max) ? slew_hi : m_out_max;
        float lo_lim = (slew_lo > m_out_min) ? slew_lo : m_out_min;
        bool sat_hi = (u_unsat_scaled >= m_out_max || u_unsat_scaled >= hi_lim) && (error > 0.0f);
        bool sat_lo = (u_unsat_scaled <= m_out_min || u_unsat_scaled <= lo_lim) && (error < 0.0f);
        if (!sat_hi && !sat_lo) {
            m_integral += m_ki * error * dt;
            m_integral = constrain(m_integral, -m_int_limit, m_int_limit);
        }
        return ff + p_term + m_integral + m_filtered_d;
    }
private:
    float m_kp, m_ki, m_kd, m_alpha_d, m_out_min, m_out_max, m_int_limit;
    float m_integral, m_prev_meas, m_filtered_d;
    bool  m_first_run;
};

class SensorArray {
public:
    SensorArray()
        : m_hist_idx(0), m_filter_primed(false), m_last_valid_pos(0.0f), m_last_valid_err(0.0f), m_lost_line_dist_mm(0.0f),
          m_crossing_blank_dist_mm(0.0f), m_overshoot_dist_mm(0.0f), m_corner_dist_mm(0.0f), m_recent_cross_dist_mm(999.0f),
          m_recent_lost_dist_mm(999.0f), m_corner_brake_dist_mm(999.0f),
          m_pre_lost_straight_dist_mm(0.0f),
          m_recent_gap_dist_mm(999.0f), m_recent_bump_dist_mm(999.0f), m_avg_curve_err(0.0f),
          m_overshoot_flag(false), m_inverted_mode(false), m_lost_pivot_active(false),
          m_block_gap_after_cross(false),
          m_corner_dir(0), m_lost_pivot_dir(0), m_inv_enter_ticks(0), m_inv_exit_ticks(0), m_recent_inv_exit_dist_mm(999.0f), m_current_state(RobotState::RUNNING) {
        resetCalibration();
    }
    void init() {
        for (int i = 0; i < 8; ++i) pinMode(SENSOR_PINS[i], INPUT);
        resetCalibration();
        resetFSM();
    }
    void setCalibration(const uint16_t min_vals[8], const uint16_t max_vals[8]) {
        for (int i = 0; i < 8; ++i) { m_adc_min[i] = min_vals[i]; m_adc_max[i] = max_vals[i]; }
    }
    void getCalibration(uint16_t min_vals[8], uint16_t max_vals[8]) const {
        for (int i = 0; i < 8; ++i) { min_vals[i] = m_adc_min[i]; max_vals[i] = m_adc_max[i]; }
    }
    void resetCalibration() {
        for (int i = 0; i < 8; ++i) {
            m_adc_min[i] = 350; m_adc_max[i] = 3600;
            m_temporal_history[i][0] = 350; m_temporal_history[i][1] = 350; m_temporal_history[i][2] = 350;
        }
        m_hist_idx = 0;
        m_filter_primed = false;
    }
    void beginManualCalibration() {
        for (int i = 0; i < 8; ++i) {
            m_adc_min[i] = 4095; m_adc_max[i] = 0;
            m_temporal_history[i][0] = 350; m_temporal_history[i][1] = 350; m_temporal_history[i][2] = 350;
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
        m_last_valid_pos = 0.0f; m_last_valid_err = 0.0f; m_lost_line_dist_mm = 0.0f;
        m_crossing_blank_dist_mm = 0.0f; m_overshoot_dist_mm = 0.0f; m_overshoot_flag = false;
        m_corner_dir = 0; m_corner_dist_mm = 0.0f; m_recent_cross_dist_mm = 999.0f;
        m_recent_lost_dist_mm = 999.0f; m_corner_brake_dist_mm = 999.0f;
        m_pre_lost_straight_dist_mm = 0.0f;
        m_recent_gap_dist_mm = 999.0f; m_recent_bump_dist_mm = 999.0f; m_avg_curve_err = 0.0f;
        m_block_gap_after_cross = false;
        m_lost_pivot_active = false; m_lost_pivot_dir = 0;
        m_lost_was_sharp_corner = false; m_total_dist_tracked_mm = 0.0f;
        m_in_maze = false; m_maze_clean_straight_mm = 0.0f; m_pre_cross_straight_mm = 0.0f;
        m_inverted_mode = false; m_inv_enter_ticks = 0; m_inv_exit_ticks = 0; m_recent_inv_exit_dist_mm = 999.0f;
        m_inv_straight_exit = false; m_bump_cluster_count = 0; m_last_bump_pulse_dist_mm = 999.0f;
        m_bump_tech_mode = false; m_tech_clean_straight_mm = 0.0f;
        m_passed_inv_zone = false; m_passed_gap_after_inv = false; m_gear_gap_count = 0;
        m_shortcut_branch_lock_mm = 999.0f; m_shortcut_punch_dist_mm = 9999.0f;
        m_filter_primed = false;
        m_split_cross_resync = false;
        m_current_state = RobotState::RUNNING;
    }
    void sampleCalibrationStep() {
        for (int i = 0; i < 8; ++i) {
            uint16_t raw = analogRead(SENSOR_PINS[i]);
            if (raw < m_adc_min[i]) m_adc_min[i] = raw;
            if (raw > m_adc_max[i]) m_adc_max[i] = raw;
        }
    }
    void releaseCornerBrake() { m_corner_brake_dist_mm = 999.0f; }
    float getPreLostStraightDist() const { return m_pre_lost_straight_dist_mm; }
    bool isOvershootDamping() const { return m_overshoot_flag; }
    int8_t getCornerDir() const { return m_corner_dir; }
    float getCornerBrakeDist() const { return m_corner_brake_dist_mm; }
    float getRecentLostDist() const { return m_recent_lost_dist_mm; }
    float getRecentGapDist() const { return m_recent_gap_dist_mm; }
    float getRecentBumpDist() const { return m_recent_bump_dist_mm; }
    bool consumeSplitCrossResync() { bool v = m_split_cross_resync; m_split_cross_resync = false; return v; }
    bool getLostWasSharpCorner() const { return m_lost_was_sharp_corner; }
    bool getInMaze() const { return m_in_maze; }
    bool getInvStraightExit() const { return m_inv_straight_exit; }
    float getRecentInvExitDist() const { return m_recent_inv_exit_dist_mm; }
    bool getBumpTechMode() const { return m_bump_tech_mode; }
    bool getPassedGapAfterInv() const { return m_passed_gap_after_inv; }
    float getShortcutPunchDist() const { return m_shortcut_punch_dist_mm; }
    float getAvgCurveErr() const { return m_avg_curve_err; }
    float getLastValidErr() const { return m_last_valid_err; }

    static inline uint16_t medianOf3(uint16_t a, uint16_t b, uint16_t c) {
        uint16_t mn = (a < b) ? a : b;
        uint16_t mx = (a > b) ? a : b;
        uint16_t mn2 = (mx < c) ? mx : c;
        return (mn > mn2) ? mn : mn2;
    }

    bool process(float ds_step_mm, float kappa_filt, SensorEstimate& out_est) {
        uint16_t raw_readings[8];
        for (int i = 0; i < 8; ++i) raw_readings[i] = analogRead(SENSOR_PINS[i]);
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
            for (int i = 0; i < 8; ++i) m_temporal_history[i][m_hist_idx] = raw_readings[i];
        }
        uint16_t filtered[8];
        uint8_t darkCount = 0, whiteCount = 0, innerWhiteCount = 0, innerDarkCount = 0;
        for (int i = 0; i < 8; ++i) {
            filtered[i] = medianOf3(m_temporal_history[i][0], m_temporal_history[i][1], m_temporal_history[i][2]);
            if (filtered[i] > 20 && filtered[i] < 4075) {
                if (filtered[i] < m_adc_min[i]) m_adc_min[i] = (uint16_t)(((uint32_t)7 * m_adc_min[i] + filtered[i]) >> 3);
                if (filtered[i] > m_adc_max[i]) m_adc_max[i] = (uint16_t)(((uint32_t)7 * m_adc_max[i] + filtered[i]) >> 3);
            }
            int32_t span = (int32_t)m_adc_max[i] - (int32_t)m_adc_min[i];
            int32_t scaled = (span > 100) ? constrain(((int32_t)(filtered[i] - m_adc_min[i]) * 1000) / span, 0, 1000) : 0;
            int32_t norm = (span > 100) ? (ACTIVE_ON_BLACK ? scaled : (1000 - scaled)) : 0;
            out_est.norm_raw[i] = norm;
            if (norm > 650) darkCount++;
            if (norm < 350) whiteCount++;
            if (i >= 1 && i <= 6) {
                if (norm < 450) innerWhiteCount++;
                if (norm > 550) innerDarkCount++;
            }
        }

        // Break false CROSSING_BLANK lock only when solid dark edges wrap a narrow 1-eye white center stripe (inv_350 entry)
        bool has_inner_white_gap = (innerWhiteCount >= 1);
        bool inv_plate_pattern = out_est.norm_raw[0] > 700 && out_est.norm_raw[7] > 700 &&
                                 has_inner_white_gap && darkCount >= 5 && whiteCount <= 2;
        if (m_current_state == RobotState::CROSSING_BLANK && inv_plate_pattern && whiteCount == 1) {
            m_current_state = RobotState::RUNNING;
            m_crossing_blank_dist_mm = CROSSING_BLANK_DIST_MM;
            m_recent_cross_dist_mm = 60.0f;
            m_block_gap_after_cross = false;
        }
        bool is_inv_cand = (m_current_state != RobotState::CROSSING_BLANK) && (m_recent_cross_dist_mm >= 50.0f) && inv_plate_pattern;
        if (!m_inverted_mode) {
            if (is_inv_cand) {
                m_inv_exit_ticks = 0;
                if (++m_inv_enter_ticks >= 4) { m_inverted_mode = true; m_inv_straight_exit = false; m_inv_enter_ticks = 0; }
            } else { m_inv_enter_ticks = 0; }
        } else {
            uint8_t front_white_cnt = 0;
            for (int i = 1; i <= 6; ++i) {
                if (out_est.norm_raw[i] < 350) front_white_cnt++;
            }
            // Early front-tip exit on curved wings when body curvature is straight (|kappa_filt| < 1.6 rad/m)
            bool straight_front_exit = (fabsf(kappa_filt) < 1.6f) &&
                                       ((out_est.norm_raw[2] < 320 && out_est.norm_raw[5] < 320 &&
                                         (out_est.norm_raw[3] > 520 || out_est.norm_raw[4] > 520)) ||
                                        (front_white_cnt >= 3 && innerDarkCount >= 1));
            bool full_exit = (out_est.norm_raw[0] < 300 && out_est.norm_raw[7] < 300 && innerDarkCount >= 1 && whiteCount >= 5) || whiteCount >= 7;
            if (full_exit || straight_front_exit) {
                m_inv_enter_ticks = 0;
                uint8_t need_exit_ticks = straight_front_exit ? 2 : 4;
                if (++m_inv_exit_ticks >= need_exit_ticks) {
                    m_inverted_mode = false;
                    m_inv_straight_exit = straight_front_exit;
                    m_recent_inv_exit_dist_mm = 0.0f;
                    m_inv_exit_ticks = 0;
                }
            } else { m_inv_exit_ticks = 0; }
        }
        out_est.inverted_mode = m_inverted_mode;
        bool trans_hold = (!m_inverted_mode && m_inv_enter_ticks > 0) || (m_inverted_mode && m_inv_exit_ticks > 0);
        float ds_pos = (ds_step_mm > 0.0f) ? ds_step_mm : 0.0f;
        m_total_dist_tracked_mm += ds_pos;
        m_recent_cross_dist_mm += ds_pos;
        if (m_inverted_mode) m_recent_inv_exit_dist_mm = 0.0f;
        else m_recent_inv_exit_dist_mm += ds_pos;
        m_recent_lost_dist_mm += ds_pos;
        m_recent_gap_dist_mm += ds_pos;
        m_corner_brake_dist_mm += ds_pos;
        m_recent_bump_dist_mm += ds_pos;
        m_last_bump_pulse_dist_mm += ds_pos;
        m_shortcut_branch_lock_mm += ds_pos;
        m_shortcut_punch_dist_mm += ds_pos;
        if (m_inverted_mode) m_passed_inv_zone = true;
        // Clear post-gear window once well past the gear/shortcut region (>= 1800 mm) so later gaps cannot keep it armed
        if (m_passed_gap_after_inv && m_recent_gap_dist_mm >= 1800.0f) {
            m_passed_gap_after_inv = false;
            m_gear_gap_count = 0;
        }

        uint8_t active_eyes = 0, left_count = 0, right_count = 0;
        uint32_t total_mass = 0, left_mass = 0, right_mass = 0;
        uint16_t eye0 = 0, eye7 = 0;
        int64_t weighted_sum = 0;
        uint32_t inner_line_mass = 0;
        if (!m_inverted_mode && m_inv_straight_exit && m_recent_inv_exit_dist_mm < 85.0f) {
            for (int k = 1; k <= 6; ++k) {
                if (out_est.norm_raw[k] >= SENSOR_NOISE_TH) inner_line_mass += out_est.norm_raw[k];
            }
        }
        bool mask_exit_tips = !m_inverted_mode && m_inv_straight_exit &&
                              (m_recent_inv_exit_dist_mm < 85.0f) && (inner_line_mass >= LINE_DETECT_SUM_TH);
        for (int i = 0; i < 8; ++i) {
            uint16_t n = m_inverted_mode ? (1000 - out_est.norm_raw[i]) : out_est.norm_raw[i];
            if (mask_exit_tips && (i == 0 || i == 7)) n = 0;
            uint16_t n_clean = (n < SENSOR_NOISE_TH) ? 0 : n;
            out_est.norm_filtered[i] = n_clean;
            if (i == 0) eye0 = n_clean;
            if (i == 7) eye7 = n_clean;
            if (n_clean > 300) {
                active_eyes++;
                if (i < 4) left_count++; else right_count++;
            }
            if (i < 4) left_mass += n_clean; else right_mass += n_clean;
            total_mass += n_clean;
            weighted_sum += (int64_t)n_clean * SENSOR_WEIGHTS[i];
        }
        out_est.total_mass = total_mass;
        out_est.active_count = active_eyes;

        if (trans_hold) {
            out_est.line_pos = 0; out_est.line_error = 0;
            m_lost_line_dist_mm = 0; m_corner_dir = 0; m_lost_pivot_active = false;
            m_lost_was_sharp_corner = false;
            out_est.state_suggestion = RobotState::RUNNING;
            m_current_state = RobotState::RUNNING;
            return true;
        }

        int32_t mass_diff = (int32_t)left_mass - (int32_t)right_mass;
        bool is_bump_strip = !is_inv_cand && !m_inverted_mode && active_eyes >= 5 &&
                             left_count >= 2 && right_count >= 2 && left_mass >= 1100 && right_mass >= 1100 &&
                             abs(mass_diff) < 1500 &&
                             !m_in_maze && m_pre_lost_straight_dist_mm > 100.0f && (eye0 < 350 || eye7 < 350);
        bool sym_cross = !is_bump_strip && !is_inv_cand && !m_inverted_mode && !has_inner_white_gap &&
                         (m_recent_inv_exit_dist_mm >= 120.0f) && active_eyes >= 6 && total_mass >= 4000 &&
                         left_mass >= 1300 && right_mass >= 1300 && abs(mass_diff) < 1200 &&
                         eye0 > 250 && eye7 > 250;
        if (sym_cross) {
            if (m_current_state != RobotState::CROSSING_BLANK) m_pre_cross_straight_mm = m_pre_lost_straight_dist_mm;
            m_current_state = RobotState::CROSSING_BLANK;
            m_crossing_blank_dist_mm = 0.0f;
            m_recent_cross_dist_mm = 0.0f;
            m_lost_line_dist_mm = 0.0f;
            m_block_gap_after_cross = true;
            m_corner_dir = 0;
            m_maze_clean_straight_mm = 0.0f;
            m_corner_dist_mm = 0.0f;
            m_pre_lost_straight_dist_mm = 0.0f;
        }
        if (m_current_state == RobotState::CROSSING_BLANK) {
            m_crossing_blank_dist_mm += ds_pos;
            if (m_crossing_blank_dist_mm < CROSSING_BLANK_DIST_MM) {
                out_est.line_pos = 0; out_est.line_error = 0;
                out_est.state_suggestion = RobotState::CROSSING_BLANK;
                return true;
            }
            m_current_state = RobotState::RUNNING;
        }
        // Hold pivot spin against wrong-side ghost bars inside technical HUST letter zones
        bool anti_wiper_hold = false;
        if (m_bump_tech_mode && m_lost_pivot_active && total_mass >= LINE_DETECT_SUM_TH && active_eyes > 0) {
            float raw_pos = (float)weighted_sum / (float)total_mass;
            if ((raw_pos * (float)m_lost_pivot_dir) < -1200.0f) anti_wiper_hold = true;
        }
        if (total_mass < LINE_DETECT_SUM_TH || active_eyes == 0 || anti_wiper_hold) {
            m_lost_line_dist_mm += ds_pos;
            if (FINISH_STOP_ENABLED && m_total_dist_tracked_mm >= FINISH_MIN_TRACK_DIST_MM &&
                m_pre_lost_straight_dist_mm > 250.0f && fabsf(m_last_valid_err) < 700.0f &&
                m_corner_dir == 0 && m_lost_line_dist_mm >= FINISH_BOX_LOST_MM) {
                out_est.state_suggestion = RobotState::FINISH_STOP;
                m_current_state = RobotState::FINISH_STOP;
                return false;
            }
            if (m_lost_line_dist_mm > EMERGENCY_STOP_DIST_MM) {
                out_est.state_suggestion = RobotState::EMERGENCY_STOP;
                m_current_state = RobotState::EMERGENCY_STOP;
                return false;
            }
            bool in_post_shortcut_hust = m_passed_gap_after_inv && m_recent_gap_dist_mm > 900.0f;
            bool is_straight_roll_gap = m_pre_lost_straight_dist_mm > 250.0f && fabsf(m_last_valid_err) < 700.0f;
            bool allow_mid_gap = is_straight_roll_gap || !in_post_shortcut_hust;
            float gap_cap = is_straight_roll_gap ? 230.0f : GENERIC_GAP_MAX_MM;
            float max_edge_weight = (float)((abs(SENSOR_WEIGHTS[0]) > abs(SENSOR_WEIGHTS[7])) ? abs(SENSOR_WEIGHTS[0]) : abs(SENSOR_WEIGHTS[7]));
            float err_gap_lim = (m_recent_gap_dist_mm < 220.0f) ? (max_edge_weight * 1.05f > 3200.0f ? max_edge_weight * 1.05f : 3200.0f) : 1200.0f;
            if (allow_mid_gap && !m_bump_tech_mode && !m_block_gap_after_cross && !m_lost_pivot_active && m_corner_dir == 0 && fabsf(m_last_valid_err) < err_gap_lim && m_lost_line_dist_mm < gap_cap) {
                if (m_passed_inv_zone && m_recent_inv_exit_dist_mm > 4600.0f && m_recent_gap_dist_mm > 45.0f) {
                    if (m_recent_gap_dist_mm < 260.0f) {
                        if (m_gear_gap_count < 255) m_gear_gap_count++;
                    } else {
                        m_gear_gap_count = 1;
                    }
                    if (m_gear_gap_count >= 2) m_passed_gap_after_inv = true;
                }
                m_recent_gap_dist_mm = 0.0f;
                out_est.line_pos = 0; out_est.line_error = 0;
                out_est.state_suggestion = RobotState::GAP_BRIDGE;
                return true;
            }
            m_overshoot_flag = true; m_overshoot_dist_mm = 0.0f;
            m_recent_lost_dist_mm = 0.0f; m_corner_brake_dist_mm = 0.0f;
            m_maze_clean_straight_mm = 0.0f;
            m_tech_clean_straight_mm = 0.0f;
            if (!m_lost_pivot_active) {
                bool hit_dead_end_t = m_block_gap_after_cross && (m_pre_cross_straight_mm > 120.0f);
                if (hit_dead_end_t) m_in_maze = true;
                m_lost_was_sharp_corner = (m_corner_dir != 0) || hit_dead_end_t || m_in_maze || m_bump_tech_mode;
                m_pre_lost_straight_dist_mm = 0.0f;
                m_lost_pivot_active = true;
                float pivot_ref = (m_bump_tech_mode && fabsf(m_last_valid_err) < 2200.0f && fabsf(m_avg_curve_err) > 300.0f) ? m_avg_curve_err : m_last_valid_err;
                m_lost_pivot_dir = hit_dead_end_t ? MAZE_TURN_PREF : ((m_corner_dir != 0) ? m_corner_dir : ((pivot_ref >= 0.0f) ? 1 : -1));
            }
            float max_edge_w = (float)((abs(SENSOR_WEIGHTS[0]) > abs(SENSOR_WEIGHTS[7])) ? abs(SENSOR_WEIGHTS[0]) : abs(SENSOR_WEIGHTS[7]));
            float lost_val = (float)m_lost_pivot_dir * max_edge_w * LINE_LOSS_GAIN;
            out_est.line_pos = lost_val; out_est.line_error = lost_val;
            out_est.state_suggestion = RobotState::LINE_LOST;
            m_current_state = RobotState::LINE_LOST;
            return false;
        }

        m_lost_line_dist_mm = 0.0f;
        m_lost_pivot_active = false;
        m_lost_was_sharp_corner = false;
        m_block_gap_after_cross = false;
        float pos = is_bump_strip ? 0.0f : ((float)weighted_sum / (float)total_mass);
        bool saw_fork = false;
        bool is_bump_pulse = !is_inv_cand && !m_inverted_mode && !m_in_maze &&
                             m_recent_inv_exit_dist_mm > 180.0f &&
                             m_pre_lost_straight_dist_mm > 200.0f && fabsf(kappa_filt) < 0.70f && fabsf(m_last_valid_err) < 650.0f &&
                             out_est.norm_raw[2] > 480 && out_est.norm_raw[3] > 480 && out_est.norm_raw[4] > 480 && out_est.norm_raw[5] > 480 &&
                             out_est.norm_raw[0] < 240 && out_est.norm_raw[1] < 280 && out_est.norm_raw[6] < 280 && out_est.norm_raw[7] < 240;
        if (is_bump_pulse) {
            if (m_last_bump_pulse_dist_mm >= 55.0f && m_last_bump_pulse_dist_mm <= 145.0f) {
                if (++m_bump_cluster_count >= 2) {
                    m_bump_tech_mode = true;
                    m_tech_clean_straight_mm = 0.0f;
                }
            } else if (m_last_bump_pulse_dist_mm > 145.0f) {
                m_bump_cluster_count = 1;
            }
            m_last_bump_pulse_dist_mm = 0.0f;
        }
        if (is_bump_strip) {
            m_recent_bump_dist_mm = 0.0f;
            m_corner_dir = 0;
            m_split_cross_resync = true;
        } else if (!m_inverted_mode && !is_inv_cand) {
            int num_clusters = 0;
            float min_c = 1e9f, max_c = -1e9f, min_abs = 1e9f;
            float best_pos = pos, best_dist = 1e9f;
            float ref_pos = m_last_valid_err;
            int ci = 0;
            while (ci < 8) {
                if (out_est.norm_raw[ci] >= 300) {
                    num_clusters++;
                    int32_t cm = 0; int64_t cw = 0;
                    while (ci < 8 && out_est.norm_raw[ci] >= 200) {
                        cm += out_est.norm_raw[ci];
                        cw += (int64_t)out_est.norm_raw[ci] * SENSOR_WEIGHTS[ci];
                        ci++;
                    }
                    if (cm > 0) {
                        float cp0 = (float)cw / (float)cm;
                        if (cp0 < min_c) min_c = cp0;
                        if (cp0 > max_c) max_c = cp0;
                        if (fabsf(cp0) < min_abs) min_abs = fabsf(cp0);
                        float dd = fabsf(cp0 - ref_pos);
                        if (dd < best_dist) { best_dist = dd; best_pos = cp0; }
                    }
                } else { ci++; }
            }
            if (num_clusters >= 2) {
                saw_fork = true;
                // Block Y-fork maze lock at pre-gear approach_721 crossing & immediately post-gear fork; hold Shortcut left branch for 280mm past fork
                bool in_pre_gear_approach = m_passed_inv_zone && !m_passed_gap_after_inv && (m_recent_inv_exit_dist_mm > 2800.0f);
                bool in_post_gear_fork_zone = m_passed_gap_after_inv && !m_bump_tech_mode && !m_in_maze &&
                    (m_recent_gap_dist_mm > 150.0f) && (m_recent_gap_dist_mm < 1200.0f);
                bool is_left_shortcut_fork = in_post_gear_fork_zone &&
                    (min_c < -750.0f) && (min_c >= -2900.0f) &&
                    (max_c > -250.0f) && ((max_c - min_c) >= 1400.0f) && ((max_c - min_c) <= 4100.0f);
                bool keep_shortcut_left = m_passed_gap_after_inv && !m_bump_tech_mode && !m_in_maze &&
                    (m_shortcut_branch_lock_mm < 280.0f) && (min_c < -400.0f);
                bool is_y_fork = !in_pre_gear_approach && !in_post_gear_fork_zone && !keep_shortcut_left && (min_c < -850.0f) && (max_c > 850.0f) && (min_abs > 1250.0f) && (m_recent_lost_dist_mm > 100.0f) && (m_recent_inv_exit_dist_mm > 120.0f);
                if (is_y_fork) m_in_maze = true;
                if (is_left_shortcut_fork || keep_shortcut_left) {
                    if (is_left_shortcut_fork && m_shortcut_branch_lock_mm >= 280.0f) {
                        m_shortcut_branch_lock_mm = 0.0f;
                        m_shortcut_punch_dist_mm = 0.0f;
                    }
                    pos = min_c;
                } else if (m_in_maze || m_bump_tech_mode) {
                    m_maze_clean_straight_mm = 0.0f;
                    m_tech_clean_straight_mm = 0.0f;
                    pos = (MAZE_TURN_PREF > 0) ? max_c : min_c;
                } else {
                    pos = best_pos;
                }
                m_corner_dir = 0;
                m_split_cross_resync = true;
            }
        }
        out_est.line_pos = pos; out_est.line_error = pos;
        m_last_valid_pos = pos; m_last_valid_err = pos;
        m_avg_curve_err = 0.94f * m_avg_curve_err + 0.06f * pos;
        m_pre_lost_straight_dist_mm += ds_pos;
        if (m_in_maze) {
            if (!saw_fork && active_eyes <= 3 && fabsf(pos) < 1600.0f) {
                m_maze_clean_straight_mm += ds_pos;
                if (m_maze_clean_straight_mm > 220.0f) m_in_maze = false;
            } else {
                m_maze_clean_straight_mm = 0.0f;
            }
        }
        if (m_bump_tech_mode) {
            if (!saw_fork && !is_bump_pulse && active_eyes <= 2 && fabsf(pos) < 900.0f && fabsf(kappa_filt) < 1.2f) {
                m_tech_clean_straight_mm += ds_pos;
                if (m_tech_clean_straight_mm > 420.0f) {
                    m_bump_tech_mode = false;
                    m_bump_cluster_count = 0;
                }
            } else if (saw_fork || is_bump_pulse || active_eyes >= 4 || fabsf(pos) >= 1400.0f) {
                m_tech_clean_straight_mm = 0.0f;
            }
        }
        out_est.state_suggestion = RobotState::RUNNING;
        m_current_state = RobotState::RUNNING;

        if (is_bump_strip) {
            m_corner_dir = 0;
        } else if (active_eyes >= 4 && left_count >= 3 && eye0 > 350 && eye7 < 200 && mass_diff >= 1400) {
            m_corner_dir = -1; m_corner_dist_mm = 0.0f; m_corner_brake_dist_mm = 0.0f;
        } else if (active_eyes >= 4 && right_count >= 3 && eye7 > 350 && eye0 < 200 && (-mass_diff) >= 1400) {
            m_corner_dir = 1; m_corner_dist_mm = 0.0f; m_corner_brake_dist_mm = 0.0f;
        } else if (m_corner_dir != 0) {
            m_corner_dist_mm += ds_pos;
            if (m_corner_dist_mm > 95.0f || (active_eyes <= 2 && pos * (float)m_corner_dir < -1800.0f)) {
                m_corner_dir = 0;
            } else if (active_eyes <= 2 && fabsf(pos) < 1250.0f && m_corner_dist_mm > 40.0f) {
                m_corner_dir = 0;
            } else if (active_eyes <= 3 && fabsf(pos) < 600.0f && m_corner_dist_mm > 40.0f) {
                m_corner_dir = 0;
            }
        }
        if (m_overshoot_flag) {
            m_overshoot_dist_mm += ds_pos;
            if (m_overshoot_dist_mm >= OVERSHOOT_DAMP_DIST_MM || fabsf(pos) < 700.0f) m_overshoot_flag = false;
        }
        return true;
    }
private:
    uint16_t m_adc_min[8], m_adc_max[8], m_temporal_history[8][3];
    uint8_t  m_hist_idx;
    bool     m_filter_primed;
    float    m_last_valid_pos, m_last_valid_err, m_lost_line_dist_mm, m_crossing_blank_dist_mm, m_overshoot_dist_mm;
    float    m_corner_dist_mm, m_recent_cross_dist_mm, m_recent_lost_dist_mm, m_corner_brake_dist_mm;
    float    m_pre_lost_straight_dist_mm, m_recent_gap_dist_mm, m_recent_bump_dist_mm, m_avg_curve_err;
    bool     m_overshoot_flag, m_inverted_mode, m_lost_pivot_active, m_block_gap_after_cross, m_split_cross_resync = false, m_lost_was_sharp_corner = false, m_in_maze = false, m_inv_straight_exit = false, m_bump_tech_mode = false, m_passed_inv_zone = false, m_passed_gap_after_inv = false;
    float    m_total_dist_tracked_mm = 0.0f, m_maze_clean_straight_mm = 0.0f, m_pre_cross_straight_mm = 0.0f, m_last_bump_pulse_dist_mm = 999.0f, m_tech_clean_straight_mm = 0.0f, m_shortcut_branch_lock_mm = 999.0f, m_shortcut_punch_dist_mm = 9999.0f;
    int8_t   m_corner_dir, m_lost_pivot_dir;
    uint8_t  m_inv_enter_ticks, m_inv_exit_ticks, m_bump_cluster_count = 0, m_gear_gap_count = 0;
    float    m_recent_inv_exit_dist_mm;
    RobotState m_current_state;
};

#if USE_REAL_ROBOT_PINOUT
static_assert(PIN_ENC_L_A < 32 && PIN_ENC_L_B < 32 && PIN_ENC_R_A < 32 && PIN_ENC_R_B < 32, "QEM GPIO_IN_REG requires pins < 32");
static volatile int32_t s_qem_cnt_L = 0, s_qem_cnt_R = 0;
static volatile uint8_t s_qem_state_L = 0, s_qem_state_R = 0;
static portMUX_TYPE s_qem_mux = portMUX_INITIALIZER_UNLOCKED;
DRAM_ATTR static const int8_t QEM_LUT[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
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
    MotorEncoder() : m_v_meas_L(0), m_v_meas_R(0), m_last_ds_L(0), m_last_ds_R(0), m_total_dist_mm(0), m_curr_pwmL(0), m_curr_pwmR(0) {}
    void init() {
        pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
        pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
        pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
        if (PIN_STBY >= 0) { pinMode((uint8_t)PIN_STBY, OUTPUT); digitalWrite((uint8_t)PIN_STBY, HIGH); }
        digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
        digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
        ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
#else
        ledcSetup(LEDC_CH_LEFT, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcSetup(LEDC_CH_RIGHT, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttachPin(PIN_PWMA, LEDC_CH_LEFT);
        ledcAttachPin(PIN_PWMB, LEDC_CH_RIGHT);
#endif
#if USE_REAL_ROBOT_PINOUT
        pinMode(PIN_ENC_L_A, INPUT_PULLUP); pinMode(PIN_ENC_L_B, INPUT_PULLUP);
        pinMode(PIN_ENC_R_A, INPUT_PULLUP); pinMode(PIN_ENC_R_B, INPUT_PULLUP);
        s_qem_state_L = (uint8_t)((digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B));
        s_qem_state_R = (uint8_t)((digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B));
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
        portENTER_CRITICAL(&s_qem_mux); s_qem_cnt_L = 0; s_qem_cnt_R = 0; portEXIT_CRITICAL(&s_qem_mux);
#else
        pcnt_counter_clear(PCNT_UNIT_0); pcnt_counter_clear(PCNT_UNIT_1);
#endif
        m_v_meas_L = 0; m_v_meas_R = 0; m_last_ds_L = 0; m_last_ds_R = 0; m_total_dist_mm = 0; m_curr_pwmL = 0; m_curr_pwmR = 0;
    }
    void readOdometry(float dt, float& out_vL, float& out_vR, float& out_ds) {
        if (dt <= 0.0f) dt = CONTROL_DT_SEC;
        int16_t pulses_L = 0, pulses_R = 0;
#if USE_REAL_ROBOT_PINOUT
        portENTER_CRITICAL(&s_qem_mux);
        pulses_L = (int16_t)(s_qem_cnt_L * ENC_L_SIGN);
        pulses_R = (int16_t)(s_qem_cnt_R * ENC_R_SIGN);
        s_qem_cnt_L = 0; s_qem_cnt_R = 0;
        portEXIT_CRITICAL(&s_qem_mux);
#else
        pcnt_get_counter_value(PCNT_UNIT_0, &pulses_L); pcnt_counter_clear(PCNT_UNIT_0);
        pcnt_get_counter_value(PCNT_UNIT_1, &pulses_R); pcnt_counter_clear(PCNT_UNIT_1);
        pulses_L *= ENC_L_SIGN; pulses_R *= ENC_R_SIGN;
#endif
        float ds_L = (float)pulses_L * MM_PER_PULSE_4X;
        float ds_R = (float)pulses_R * MM_PER_PULSE_4X;
        m_last_ds_L = ds_L; m_last_ds_R = ds_R;
        m_v_meas_L = 0.70f * m_v_meas_L + 0.30f * ((ds_L * 0.001f) / dt);
        m_v_meas_R = 0.70f * m_v_meas_R + 0.30f * ((ds_R * 0.001f) / dt);
        out_vL = m_v_meas_L; out_vR = m_v_meas_R;
        out_ds = (ds_L + ds_R) * 0.5f;
        m_total_dist_mm += out_ds;
    }
    float getLastDsL() const { return m_last_ds_L; }
    float getLastDsR() const { return m_last_ds_R; }
    void setOutput(int16_t target_pwmL, int16_t target_pwmR, float dt, float slew_rate = PWM_SLEW_RATE_MAX) {
        if (dt <= 0.0f) dt = CONTROL_DT_SEC;
        float max_chg = slew_rate * dt;
        m_curr_pwmL += constrain((float)target_pwmL - m_curr_pwmL, -max_chg, max_chg);
        m_curr_pwmR += constrain((float)target_pwmR - m_curr_pwmR, -max_chg, max_chg);
        setMotorRaw(PIN_AIN1, PIN_AIN2, LEDC_CH_LEFT,  (int16_t)constrain((int32_t)m_curr_pwmL, -PWM_MAX_DUTY, PWM_MAX_DUTY));
        setMotorRaw(PIN_BIN1, PIN_BIN2, LEDC_CH_RIGHT, (int16_t)constrain((int32_t)m_curr_pwmR, -PWM_MAX_DUTY, PWM_MAX_DUTY));
    }
    void activeBrake() {
        m_curr_pwmL = 0; m_curr_pwmR = 0;
        digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
        digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
        ledcWrite(PIN_PWMA, PWM_MAX_DUTY); ledcWrite(PIN_PWMB, PWM_MAX_DUTY);
#else
        ledcWrite(LEDC_CH_LEFT, PWM_MAX_DUTY); ledcWrite(LEDC_CH_RIGHT, PWM_MAX_DUTY);
#endif
    }
    void coast() {
        m_curr_pwmL = 0; m_curr_pwmR = 0;
        digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
        digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
        ledcWrite(PIN_PWMA, 0); ledcWrite(PIN_PWMB, 0);
#else
        ledcWrite(LEDC_CH_LEFT, 0); ledcWrite(LEDC_CH_RIGHT, 0);
#endif
    }
    float getTotalDistance() const { return m_total_dist_mm; }
    float getCurrPwmL() const { return m_curr_pwmL; }
    float getCurrPwmR() const { return m_curr_pwmR; }
private:
    void initPCNTUnit(uint8_t unit_id, int pinA, int pinB) {
        pcnt_unit_t unit = (pcnt_unit_t)unit_id;
        pcnt_config_t cfg0 = {};
        cfg0.pulse_gpio_num = pinA; cfg0.ctrl_gpio_num = pinB;
        cfg0.channel = PCNT_CHANNEL_0; cfg0.unit = unit;
        cfg0.pos_mode = PCNT_COUNT_DEC; cfg0.neg_mode = PCNT_COUNT_INC;
        cfg0.lctrl_mode = PCNT_MODE_KEEP; cfg0.hctrl_mode = PCNT_MODE_REVERSE;
        cfg0.counter_h_lim = 30000; cfg0.counter_l_lim = -30000;
        pcnt_unit_config(&cfg0);

        pcnt_config_t cfg1 = {};
        cfg1.pulse_gpio_num = pinB; cfg1.ctrl_gpio_num = pinA;
        cfg1.channel = PCNT_CHANNEL_1; cfg1.unit = unit;
        cfg1.pos_mode = PCNT_COUNT_INC; cfg1.neg_mode = PCNT_COUNT_DEC;
        cfg1.lctrl_mode = PCNT_MODE_KEEP; cfg1.hctrl_mode = PCNT_MODE_REVERSE;
        cfg1.counter_h_lim = 30000; cfg1.counter_l_lim = -30000;
        pcnt_unit_config(&cfg1);

        pcnt_set_filter_value(unit, 100); pcnt_filter_enable(unit);
        pcnt_counter_pause(unit); pcnt_counter_clear(unit); pcnt_counter_resume(unit);
    }
    void setMotorRaw(uint8_t in1, uint8_t in2, uint8_t ledc_ch, int16_t pwm_val) {
        uint8_t pwm_pin = (ledc_ch == LEDC_CH_LEFT) ? PIN_PWMA : PIN_PWMB;
        (void)pwm_pin; (void)ledc_ch;
        uint32_t duty = (uint32_t)abs(pwm_val);
        if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;
        if (pwm_val > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
        else if (pwm_val < 0) { digitalWrite(in1, LOW); digitalWrite(in2, HIGH); }
        else { digitalWrite(in1, LOW); digitalWrite(in2, LOW); duty = 0; }
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
        ledcWrite(pwm_pin, duty);
#else
        ledcWrite(ledc_ch, duty);
#endif
    }
    float m_v_meas_L, m_v_meas_R, m_last_ds_L, m_last_ds_R, m_total_dist_mm, m_curr_pwmL, m_curr_pwmR;
};

class CascadeController {
public:
    CascadeController()
        : m_kp_base(DEFAULT_KP_BASE), m_kp_nonlin(DEFAULT_KP_NONLIN), m_kd_line(DEFAULT_KD_LINE),
          m_alpha_d(DEFAULT_ALPHA_EMA_D), m_v_max(DEFAULT_V_MAX), m_v_min(DEFAULT_V_MIN),
          m_k_curve_spd(DEFAULT_K_CURVE_SPD), m_k_rate_spd(DEFAULT_K_RATE_SPD),
          m_a_lat_max(6.0f), m_brake_win_mm(240.0f),
          m_straight_release_mm(160.0f), m_pwm_slew_max(7500.0f),
          m_corner_cap(0.94f), m_gap_speed(1.20f),
          m_maze_cap(0.90f),
          m_prev_line_pos(0), m_filtered_deriv(0), m_kappa_filt(0), m_first_run(true) {}

    void init() {
        m_pid_vel_L.init(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR, 0, 1.0f, -PWM_MAX_DUTY, PWM_MAX_DUTY, MOTOR_INTEGRAL_LIMIT);
        m_pid_vel_R.init(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR, 0, 1.0f, -PWM_MAX_DUTY, PWM_MAX_DUTY, MOTOR_INTEGRAL_LIMIT);
        reset();
    }
    void reset() { m_prev_line_pos = 0; m_filtered_deriv = 0; m_kappa_filt = 0; m_first_run = true; m_pid_vel_L.reset(); m_pid_vel_R.reset(); }
    void resyncLinePosition(float pos) { m_prev_line_pos = pos; m_filtered_deriv = 0; m_first_run = false; }
    void dampIntegrals(float scale) { m_pid_vel_L.setIntegral(m_pid_vel_L.getIntegral() * scale); m_pid_vel_R.setIntegral(m_pid_vel_R.getIntegral() * scale); }
    void setOuterGains(float kp_base, float kp_nonlin, float kd_line, float alpha_d) {
        m_kp_base = kp_base; m_kp_nonlin = kp_nonlin; m_kd_line = kd_line; m_alpha_d = alpha_d;
    }
    void setInnerGains(float kp_motor, float ki_motor) {
        m_pid_vel_L.setGains(kp_motor, ki_motor, 0); m_pid_vel_R.setGains(kp_motor, ki_motor, 0);
    }
    void setSpeedLimits(float v_min, float v_max) { m_v_min = v_min; m_v_max = v_max; }
    void setKCurveSpd(float k_curve) { m_k_curve_spd = k_curve; }
    void setDynamicProfile(float a_lat_max, float brake_win_mm, float straight_release_mm, float pwm_slew_max, float corner_cap, float gap_speed, float maze_cap) {
        m_a_lat_max = a_lat_max; m_brake_win_mm = brake_win_mm; m_straight_release_mm = straight_release_mm;
        m_pwm_slew_max = pwm_slew_max; m_corner_cap = corner_cap; m_gap_speed = gap_speed; m_maze_cap = maze_cap;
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

    void update(float line_error, float line_pos, float v_meas_L, float v_meas_R, float ds_L, float ds_R, float ds_step_mm,
                float bat_voltage, float dt, bool overshoot_damped, RobotState fsm_state,
                float curr_pwm_L, float curr_pwm_R, int8_t corner_dir, float corner_brake_dist_mm,
                float pre_lost_straight_dist_mm, float avg_curve_err, float last_valid_err,
                float recent_gap_dist_mm, float recent_bump_dist_mm,
                bool lost_was_sharp_corner, bool in_maze,
                bool inv_mode, bool inv_straight_exit, float recent_inv_exit_dist_mm, bool bump_tech_mode,
                bool passed_gap_after_inv, float shortcut_punch_dist_mm,
                bool& out_release_corner_brake,
                int16_t& out_pwmL, int16_t& out_pwmR, float& out_v_base, float& out_vL_cmd, float& out_vR_cmd) {
        out_release_corner_brake = false;
        if (dt <= 0.0f) dt = CONTROL_DT_SEC;
        if (fsm_state == RobotState::RUNNING && ds_step_mm > 0.25f && (v_meas_L + v_meas_R) > 0.30f) {
            float k_inst = constrain(((ds_L - ds_R) / WHEEL_TRACK_MM) / (ds_step_mm * 0.001f), -15.0f, 15.0f);
            m_kappa_filt = 0.92f * m_kappa_filt + 0.08f * k_inst;
        } else if (fsm_state == RobotState::LINE_LOST) {
            m_kappa_filt *= 0.96f;
        }

        float e_norm = line_error * 0.001f;
        float kp_eff = m_kp_base + m_kp_nonlin * (e_norm * e_norm);
        if (overshoot_damped) kp_eff *= 0.65f;
        if (m_first_run) { m_prev_line_pos = line_pos; m_filtered_deriv = 0; m_first_run = false; }
        float pos_rate = (line_pos - m_prev_line_pos) / dt;
        m_prev_line_pos = line_pos;
        m_filtered_deriv = m_alpha_d * (m_kd_line * pos_rate) + (1.0f - m_alpha_d) * m_filtered_deriv;
        float delta_v_cmd = constrain(kp_eff * line_error + m_filtered_deriv, -0.85f, 0.85f);
        float v_base;
        if (fsm_state == RobotState::LINE_LOST) {
            v_base = lost_was_sharp_corner ? -0.05f : V_PIVOT_BASE;
            float v_piv = lost_was_sharp_corner ? 0.78f : V_PIVOT_DIFF;
            delta_v_cmd = ((line_pos >= 0.0f) ? 1.0f : -1.0f) * v_piv;
        } else if (fsm_state == RobotState::CROSSING_BLANK || fsm_state == RobotState::GAP_BRIDGE) {
            m_filtered_deriv = 0.0f;
            delta_v_cmd = (fsm_state == RobotState::GAP_BRIDGE)
                ? constrain(0.00018f * (0.5f * avg_curve_err + 0.5f * last_valid_err), -0.18f, 0.18f)
                : 0.0f;
            float avg_int = 0.5f * (m_pid_vel_L.getIntegral() + m_pid_vel_R.getIntegral());
            m_pid_vel_L.setIntegral(avg_int);
            m_pid_vel_R.setIntegral(avg_int);
            v_base = (fsm_state == RobotState::GAP_BRIDGE)
                ? constrain(m_gap_speed, m_v_min, m_v_max)
                : constrain(m_v_max * 0.85f, m_v_min, m_v_max);
        } else {
            v_base = constrain(m_v_max - m_k_curve_spd * fabsf(line_error) - m_k_rate_spd * fabsf(m_filtered_deriv), m_v_min, m_v_max);
            if (fabsf(m_kappa_filt) > 1.2f) {
                float v_curve_cap = sqrtf(m_a_lat_max / fabsf(m_kappa_filt));
                float eff_cap = (m_v_min > v_curve_cap) ? m_v_min : v_curve_cap;
                if (eff_cap < v_base) v_base = eff_cap;
            }
            // Release corner brake and boost along straight Shortcut approach ahead of D325 bonus block (disabled on 19/12)
            bool post_gear_straight_boost = (QUAL_19_12_MODE == 0) && passed_gap_after_inv && !bump_tech_mode && !in_maze &&
                (recent_gap_dist_mm > 480.0f && recent_gap_dist_mm < 880.0f) &&
                ((shortcut_punch_dist_mm > 60.0f && shortcut_punch_dist_mm < 460.0f) || pre_lost_straight_dist_mm > 140.0f) &&
                fabsf(line_error) < 650.0f && fabsf(m_kappa_filt) < 0.85f && corner_dir == 0;
            if (post_gear_straight_boost ||
                (pre_lost_straight_dist_mm > m_straight_release_mm && fabsf(line_error) < 650.0f && fabsf(m_kappa_filt) < 0.9f && corner_dir == 0)) {
                corner_brake_dist_mm = 999.0f;
                out_release_corner_brake = true;
            }
            if (post_gear_straight_boost) {
                v_base = m_v_max;
            }
            if (in_maze) {
                float maze_lim = (m_v_min > m_maze_cap) ? m_v_min : m_maze_cap;
                if (maze_lim < v_base) v_base = maze_lim;
            }
            if (fabsf(line_error) > 2600.0f && V_CORNER_MAX < v_base) v_base = V_CORNER_MAX;
            if (recent_bump_dist_mm < 130.0f) {
                float bump_cap = (m_v_min > 0.98f) ? m_v_min : 0.98f;
                if (bump_cap < v_base) v_base = bump_cap;
            }
            if ((inv_mode && fabsf(m_kappa_filt) < 1.6f) || (inv_straight_exit && recent_inv_exit_dist_mm < 140.0f)) {
                float inv_cap = (m_v_min > 1.15f) ? m_v_min : 1.15f;
                if (inv_cap < v_base) v_base = inv_cap;
            }
            if (bump_tech_mode && 0.56f < v_base) {
                v_base = 0.56f;
            }
            float brake_window_mm = (recent_gap_dist_mm < 900.0f) ? 140.0f : m_brake_win_mm;
            if (corner_dir != 0 || corner_brake_dist_mm < brake_window_mm) {
                float eff_corner_cap = (m_v_min > m_corner_cap) ? m_v_min : m_corner_cap;
                if (eff_corner_cap < v_base) v_base = eff_corner_cap;
            }
            float max_diff_track = (v_base > 0.02f) ? (v_base - 0.02f) : 0.0f;
            delta_v_cmd = constrain(delta_v_cmd, -max_diff_track, max_diff_track);
        }
        out_v_base = v_base;
        float v_L_target = v_base + delta_v_cmd;
        float v_R_target = v_base - delta_v_cmd;
        out_vL_cmd = v_L_target; out_vR_cmd = v_R_target;

        auto calc_ff = [](float v_ref) -> float {
            if (fabsf(v_ref) > 0.01f) return ((v_ref > 0.0f) ? 1.0f : -1.0f) * MOTOR_DEADZONE_PWM + MOTOR_KV_FF * v_ref;
            return 0.0f;
        };
        float bat_comp = (bat_voltage >= V_BAT_MIN_SAFE) ? (V_BAT_NOMINAL / bat_voltage) : 1.0f;
        float max_delta = m_pwm_slew_max * dt;
        float u_L = m_pid_vel_L.compute(v_L_target, v_meas_L, dt, calc_ff(v_L_target), curr_pwm_L - max_delta, curr_pwm_L + max_delta, bat_comp);
        float u_R = m_pid_vel_R.compute(v_R_target, v_meas_R, dt, calc_ff(v_R_target), curr_pwm_R - max_delta, curr_pwm_R + max_delta, bat_comp);
        out_pwmL = (int16_t)constrain((int32_t)(u_L * bat_comp), -PWM_MAX_DUTY, PWM_MAX_DUTY);
        out_pwmR = (int16_t)constrain((int32_t)(u_R * bat_comp), -PWM_MAX_DUTY, PWM_MAX_DUTY);
    }
private:
    float m_kp_base, m_kp_nonlin, m_kd_line, m_alpha_d, m_v_max, m_v_min, m_k_curve_spd, m_k_rate_spd;
    float m_a_lat_max, m_brake_win_mm, m_straight_release_mm, m_pwm_slew_max, m_corner_cap, m_gap_speed, m_maze_cap;
    float m_prev_line_pos, m_filtered_deriv, m_kappa_filt;
    bool  m_first_run;
    DiscretePID m_pid_vel_L, m_pid_vel_R;
};

static Preferences s_prefs;
class StorageNVS {
public:
    void init() { s_prefs.begin("line_bot", false); }
    static uint32_t calculateChecksum(const NVS_ConfigPacket& pkt) {
        const uint8_t* p = reinterpret_cast<const uint8_t*>(&pkt);
        size_t len = offsetof(NVS_ConfigPacket, crc);
        uint32_t sum1 = 0xffff, sum2 = 0xffff;
        while (len) {
            size_t tlen = len > 359 ? 359 : len;
            len -= tlen;
            do { sum1 += *p++; sum2 += sum1; } while (--tlen);
            sum1 = (sum1 & 0xffff) + (sum1 >> 16);
            sum2 = (sum2 & 0xffff) + (sum2 >> 16);
        }
        sum1 = (sum1 & 0xffff) + (sum1 >> 16);
        sum2 = (sum2 & 0xffff) + (sum2 >> 16);
        return (sum2 << 16) | sum1;
    }
    void getDefaults(NVS_ConfigPacket& pkt) {
        memset(&pkt, 0, sizeof(pkt));
        pkt.magic = NVS_MAGIC_SIGNATURE;
        for (int i = 0; i < 8; ++i) { pkt.adc_min[i] = 350; pkt.adc_max[i] = 3600; }
        pkt.kp_base = DEFAULT_KP_BASE; pkt.kp_nonlin = DEFAULT_KP_NONLIN; pkt.kd_line = DEFAULT_KD_LINE;
        pkt.kp_motor = DEFAULT_KP_MOTOR; pkt.ki_motor = DEFAULT_KI_MOTOR;
        pkt.v_max = DEFAULT_V_MAX; pkt.v_min = DEFAULT_V_MIN;
        pkt.k_curve_spd = DEFAULT_K_CURVE_SPD;
        pkt.speed_mode = static_cast<uint8_t>(DEFAULT_SPEED_MODE);
        pkt.crc = calculateChecksum(pkt);
    }
    bool load(NVS_ConfigPacket& pkt) {
        if (!s_prefs.isKey("config_pkt")) { getDefaults(pkt); return false; }
        NVS_ConfigPacket loaded;
        if (s_prefs.getBytes("config_pkt", &loaded, sizeof(loaded)) != sizeof(loaded) ||
            loaded.magic != NVS_MAGIC_SIGNATURE || loaded.crc != calculateChecksum(loaded)) {
            getDefaults(pkt); return false;
        }
        pkt = loaded; return true;
    }
    bool save(const NVS_ConfigPacket& pkt) {
        NVS_ConfigPacket to_save = pkt;
        to_save.magic = NVS_MAGIC_SIGNATURE;
        to_save.crc = calculateChecksum(to_save);
        return s_prefs.putBytes("config_pkt", &to_save, sizeof(to_save)) == sizeof(to_save);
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
    UIDisplay() : m_bat_voltage(10.0f), m_calib_state(HIGH), m_start_state(HIGH), m_mode_state(HIGH),
                  m_last_debounce(0), m_start_press_ms(0), m_start_long_fired(false), m_wait_start_release(false),
                  m_btn_calib(false), m_btn_start(false), m_btn_mode(false), m_oled_ok(false) {}
    void init() {
        pinMode(PIN_BTN_CALIB, INPUT_PULLUP);
        pinMode(PIN_BTN_START, INPUT_PULLUP);
        pinMode(PIN_BTN_MODE,  INPUT_PULLUP);
        if (PIN_LED >= 0) { pinMode((uint8_t)PIN_LED, OUTPUT); digitalWrite((uint8_t)PIN_LED, LOW); }
#if ENABLE_BAT_ADC
        pinMode(PIN_BAT_ADC,   INPUT);
#endif
#ifdef USE_OLED_SSD1306
        Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL, 400000);
        if (s_display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
            m_oled_ok = true;
            s_display.clearDisplay();
            s_display.setTextColor(SSD1306_WHITE);
            s_display.setTextSize(1);
            s_display.setCursor(10, 24);
            s_display.println(F("CASCADE 1kHz READY"));
            s_display.display();
        }
#endif
    }
    static void publishTelemetry(const RobotTelemetry& data) {
        portENTER_CRITICAL(&s_telem_mux); s_telem_snapshot = data; portEXIT_CRITICAL(&s_telem_mux);
    }
    static void fetchTelemetry(RobotTelemetry& out) {
        portENTER_CRITICAL(&s_telem_mux); out = s_telem_snapshot; portEXIT_CRITICAL(&s_telem_mux);
    }
    float updateBatteryVoltage() {
#if ENABLE_BAT_ADC
        uint32_t mv = analogReadMilliVolts(PIN_BAT_ADC);
        float v_inst = ((float)mv * 3.0f) * 0.001f;
        if (v_inst > 5.0f && v_inst < 14.0f) m_bat_voltage = 0.90f * m_bat_voltage + 0.10f * v_inst;
#endif
        return m_bat_voltage;
    }
    float getBatteryVoltage() const { return m_bat_voltage; }
    void scanButtons(bool is_idle) {
        uint32_t now = millis();
        if (now - m_last_debounce < 30) return;
        m_last_debounce = now;
        uint8_t c = digitalRead(PIN_BTN_CALIB), s = digitalRead(PIN_BTN_START), m = digitalRead(PIN_BTN_MODE);
        if (is_idle && m_calib_state == HIGH && c == LOW) m_btn_calib = true;
        if (!is_idle) {
            if (m_start_state == HIGH && s == LOW) {
                m_btn_start = true;
                m_wait_start_release = true;
            }
            m_start_long_fired = false;
        } else if (m_wait_start_release) {
            if (s == HIGH) m_wait_start_release = false;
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
        if (m_mode_state == LOW && m == HIGH) m_btn_mode = true;
        m_calib_state = c; m_start_state = s; m_mode_state = m;
    }
    void updateStatusLed(RobotState state, SpeedMode spd, bool arming = false) {
        if (PIN_LED < 0) return;
        uint32_t now = millis();
        if (arming || state == RobotState::CALIBRATING) {
            digitalWrite((uint8_t)PIN_LED, ((now / 90UL) % 2) ? HIGH : LOW);
        } else if (state == RobotState::EMERGENCY_STOP) {
            digitalWrite((uint8_t)PIN_LED, ((now / 250UL) % 2) ? HIGH : LOW);
        } else if (state == RobotState::IDLE || state == RobotState::FINISH_STOP) {
            uint32_t period = (spd == SpeedMode::CHAM) ? 1200UL : ((spd == SpeedMode::NHANH) ? 400UL : 800UL);
            digitalWrite((uint8_t)PIN_LED, ((now % period) < 120UL) ? HIGH : LOW);
        } else {
            digitalWrite((uint8_t)PIN_LED, HIGH);
        }
    }
    bool wasCalibPressed()    { bool ev = m_btn_calib;     m_btn_calib = false;     return ev; }
    bool wasStartPressed()    { bool ev = m_btn_start;     m_btn_start = false;     return ev; }
    bool wasModePressed()     { bool ev = m_btn_mode;      m_btn_mode = false;      return ev; }
    void renderOLED(const RobotTelemetry& telem) {
#ifdef USE_OLED_SSD1306
        if (!m_oled_ok) return;
        s_display.clearDisplay();
        s_display.setTextSize(1);
        s_display.setTextColor(SSD1306_WHITE);
        s_display.setCursor(0, 0);
        const char spd_ch = (telem.speed_mode == SpeedMode::CHAM) ? 'C' : ((telem.speed_mode == SpeedMode::NHANH) ? 'N' : 'V');
        s_display.printf("SPD:%c E:%+4.0f %.1fV", spd_ch, telem.line_error, telem.bat_voltage);
        s_display.setCursor(0, 12);
        s_display.printf("S:%.2f D:%.0fmm", telem.v_base_cmd, telem.total_dist_mm);
        s_display.display();
#else
        (void)telem;
#endif
    }
    void streamTelemetryCSV(const RobotTelemetry& telem) {
        Serial.printf("CSV,%lu,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%.2f,%u\n",
                      (unsigned long)telem.loop_count, telem.total_dist_mm, telem.line_error,
                      telem.v_base_cmd, telem.v_L_cmd, telem.v_R_cmd, telem.v_L_meas, telem.v_R_meas,
                      (int)telem.pwm_L, (int)telem.pwm_R, telem.bat_voltage, (unsigned)telem.state);
    }
private:
    float m_bat_voltage;
    uint8_t m_calib_state, m_start_state, m_mode_state;
    uint32_t m_last_debounce, m_start_press_ms;
    bool m_start_long_fired, m_wait_start_release;
    bool m_btn_calib, m_btn_start, m_btn_mode, m_oled_ok;
};

static SensorArray       g_sensor_array;
static MotorEncoder      g_motor_encoder;
static CascadeController g_cascade_ctrl;
static StorageNVS        g_storage_nvs;
static UIDisplay         g_ui_display;

static volatile RobotState g_sys_state = RobotState::IDLE;
static volatile SpeedMode  g_speed_mode = DEFAULT_SPEED_MODE;
static volatile SpeedMode  g_pending_speed_mode = DEFAULT_SPEED_MODE;
static volatile bool       g_req_start_run = false;
static volatile bool       g_req_stop_run  = false;
static volatile bool       g_req_calib     = false;
static volatile bool       g_req_apply_mode = false;
static volatile bool       g_req_save_mode  = false;
static volatile bool       g_request_nvs_save = false;
static portMUX_TYPE        s_nvs_mux = portMUX_INITIALIZER_UNLOCKED;
static NVS_ConfigPacket    s_nvs_snapshot = {};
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
    pkt.speed_mode = static_cast<uint8_t>(g_speed_mode);
    portENTER_CRITICAL(&s_nvs_mux);
    s_nvs_snapshot = pkt;
    portEXIT_CRITICAL(&s_nvs_mux);
}

static void applySpeedMode(SpeedMode mode, bool save_nvs = false) {
    uint8_t idx = (static_cast<uint8_t>(mode) <= 2) ? static_cast<uint8_t>(mode) : static_cast<uint8_t>(SpeedMode::VUA);
    g_speed_mode = static_cast<SpeedMode>(idx);
    const SpeedProfile& prof = SPEED_PROFILES[idx];
    g_cascade_ctrl.setOuterGains(prof.kp_base, DEFAULT_KP_NONLIN, prof.kd_line, DEFAULT_ALPHA_EMA_D);
    g_cascade_ctrl.setSpeedLimits(prof.v_min, prof.v_max);
    g_cascade_ctrl.setKCurveSpd(prof.k_curve_spd);
    g_cascade_ctrl.setDynamicProfile(prof.a_lat_max, prof.brake_win_mm, prof.straight_release_mm, prof.pwm_slew_max, prof.corner_cap, prof.gap_speed, prof.maze_cap);
    Serial.printf("[MODE] Speed=%s (vMin=%.2f, vMax=%.2f, Kp=%.5f, Kd=%.6f, Kcurv=%.5f)\n",
                  prof.name, prof.v_min, prof.v_max, prof.kp_base, prof.kd_line, prof.k_curve_spd);
    if (save_nvs) {
        captureNvsSnapshot();
        g_request_nvs_save = true;
    }
}

static void requestSpeedModeFromUI(SpeedMode mode, bool save_nvs) {
    g_pending_speed_mode = mode;
    g_req_save_mode = save_nvs;
    g_req_apply_mode = true;
}

static void processSerialModeCLI() {
    static char cli_buf[32];
    static uint8_t cli_len = 0;
    while (Serial.available() > 0) {
        char ch = static_cast<char>(Serial.read());
        if (ch == '\r' || ch == '\n') {
            if (cli_len == 0) continue;
            cli_buf[cli_len] = '\0';
            uint8_t start = 0;
            while (start < cli_len && (cli_buf[start] == ' ' || cli_buf[start] == '\t')) start++;
            int end = static_cast<int>(cli_len) - 1;
            while (end >= static_cast<int>(start) && (cli_buf[end] == ' ' || cli_buf[end] == '\t')) {
                cli_buf[end--] = '\0';
            }
            for (uint8_t i = start; cli_buf[i] != '\0'; i++) {
                if (cli_buf[i] >= 'A' && cli_buf[i] <= 'Z') cli_buf[i] = static_cast<char>(cli_buf[i] + 32);
            }
            const char* cmd = &cli_buf[start];
            if (strcmp(cmd, "mode1") == 0 || strcmp(cmd, "cham") == 0) requestSpeedModeFromUI(SpeedMode::CHAM, true);
            else if (strcmp(cmd, "mode2") == 0 || strcmp(cmd, "vua") == 0) requestSpeedModeFromUI(SpeedMode::VUA, true);
            else if (strcmp(cmd, "mode3") == 0 || strcmp(cmd, "nhanh") == 0) requestSpeedModeFromUI(SpeedMode::NHANH, true);
            else if (strcmp(cmd, "save") == 0) requestSpeedModeFromUI(g_speed_mode, true);
            else if (strcmp(cmd, "status") == 0) {
                RobotTelemetry t_snap = {};
                UIDisplay::fetchTelemetry(t_snap);
                const SpeedProfile& prof = SPEED_PROFILES[static_cast<uint8_t>(g_speed_mode)];
                Serial.printf("[STATUS] Speed=%s vMin=%.2f vMax=%.2f Kp=%.5f Kd=%.6f Kcurv=%.5f State=%u\n",
                              prof.name, prof.v_min, prof.v_max, prof.kp_base, prof.kd_line, prof.k_curve_spd, (unsigned)t_snap.state);
            }
            cli_len = 0;
        } else if (cli_len < (sizeof(cli_buf) - 1)) {
            cli_buf[cli_len++] = ch;
        }
    }
}

static TaskHandle_t g_handle_control_core1 = NULL;
static TaskHandle_t g_handle_ui_core0      = NULL;

void Task_Realtime_Control_Core1(void* pvParameters) {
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
        dt = (elapsed_us > 0U) ? constrain((float)elapsed_us * 1e-6f, 0.0005f, 0.010f) : CONTROL_DT_SEC;
        prev_us = now_us;
        loop_counter++;
        if (g_req_stop_run) {
            g_req_stop_run = false;
            g_sys_state = RobotState::IDLE;
            g_motor_encoder.coast();
            g_cascade_ctrl.reset();
            last_fsm_state = RobotState::IDLE;
        } else if (g_sys_state == RobotState::IDLE) {
            if (g_req_apply_mode) {
                g_req_apply_mode = false;
                bool do_save = g_req_save_mode;
                g_req_save_mode = false;
                applySpeedMode(g_pending_speed_mode, do_save);
            }
            if (g_req_calib) {
                g_req_calib = false;
                g_sensor_array.beginManualCalibration();
                g_calib_start_ms = millis();
                g_sys_state = RobotState::CALIBRATING;
            } else if (g_req_start_run) {
                g_req_start_run = false;
                g_motor_encoder.resetOdometry();
                g_cascade_ctrl.reset();
                g_sensor_array.resetFSM();
                last_fsm_state = RobotState::IDLE;
                g_sys_state = RobotState::RUNNING;
            }
        }
        float v_meas_L = 0, v_meas_R = 0, ds_step_mm = 0;
        g_motor_encoder.readOdometry(dt, v_meas_L, v_meas_R, ds_step_mm);

        SensorEstimate sensor_est = {};
        RobotState current_state = g_sys_state;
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
                if (elapsed < 450) g_motor_encoder.setOutput(-320, 320, dt);
                else if (elapsed < 1350) g_motor_encoder.setOutput(320, -320, dt);
                else if (elapsed < 1800) g_motor_encoder.setOutput(-320, 320, dt);
                else if (elapsed < 2400) g_motor_encoder.coast();
                else {
                    g_motor_encoder.activeBrake();
                    g_sensor_array.finalizeCalibration();
                    g_sys_state = RobotState::IDLE;
                    captureNvsSnapshot();
                    g_request_nvs_save = true;
                }
                break;
            }
            case RobotState::RUNNING:
            case RobotState::CROSSING_BLANK:
            case RobotState::GAP_BRIDGE:
            case RobotState::LINE_LOST: {
                g_sensor_array.process(ds_step_mm, g_cascade_ctrl.getKappaFilt(), sensor_est);
                if (sensor_est.state_suggestion == RobotState::FINISH_STOP) {
                    g_sys_state = RobotState::FINISH_STOP;
                    g_motor_encoder.activeBrake();
                    last_fsm_state = RobotState::IDLE;
                    break;
                }
                if (sensor_est.state_suggestion == RobotState::EMERGENCY_STOP) {
                    g_sys_state = RobotState::EMERGENCY_STOP;
                    g_motor_encoder.activeBrake();
                    last_fsm_state = RobotState::IDLE;
                    break;
                }
                bool split_resync = g_sensor_array.consumeSplitCrossResync();
                if (sensor_est.state_suggestion != last_fsm_state || split_resync) {
                    if (last_fsm_state == RobotState::LINE_LOST && sensor_est.state_suggestion == RobotState::RUNNING) {
                        g_cascade_ctrl.dampIntegrals(0.25f);
                    }
                    g_cascade_ctrl.resyncLinePosition(sensor_est.line_pos);
                    last_fsm_state = sensor_est.state_suggestion;
                }
                bool release_corner_brake = false;
                g_cascade_ctrl.update(
                    sensor_est.line_error, sensor_est.line_pos, v_meas_L, v_meas_R,
                    g_motor_encoder.getLastDsL(), g_motor_encoder.getLastDsR(), ds_step_mm,
                    g_ui_display.getBatteryVoltage(), dt, g_sensor_array.isOvershootDamping(),
                    sensor_est.state_suggestion, g_motor_encoder.getCurrPwmL(), g_motor_encoder.getCurrPwmR(),
                    g_sensor_array.getCornerDir(), g_sensor_array.getCornerBrakeDist(),
                    g_sensor_array.getPreLostStraightDist(), g_sensor_array.getAvgCurveErr(), g_sensor_array.getLastValidErr(),
                    g_sensor_array.getRecentGapDist(), g_sensor_array.getRecentBumpDist(),
                    g_sensor_array.getLostWasSharpCorner(), g_sensor_array.getInMaze(),
                    sensor_est.inverted_mode, g_sensor_array.getInvStraightExit(), g_sensor_array.getRecentInvExitDist(), g_sensor_array.getBumpTechMode(),
                    g_sensor_array.getPassedGapAfterInv(), g_sensor_array.getShortcutPunchDist(),
                    release_corner_brake,
                    pwmL, pwmR, v_base_cmd, vL_cmd, vR_cmd
                );
                if (release_corner_brake) {
                    g_sensor_array.releaseCornerBrake();
                }
                float eff_slew = (sensor_est.state_suggestion == RobotState::LINE_LOST)
                    ? (g_sensor_array.getLostWasSharpCorner() ? 28000.0f : 24000.0f)
                    : ((g_sensor_array.getRecentLostDist() < 60.0f || g_sensor_array.getInMaze()) ? 24000.0f : g_cascade_ctrl.getPwmSlewMax());
                g_motor_encoder.setOutput(pwmL, pwmR, dt, eff_slew);
                break;
            }
            case RobotState::FINISH_STOP:
            case RobotState::EMERGENCY_STOP:
                g_motor_encoder.activeBrake();
                last_fsm_state = RobotState::IDLE;
                break;
        }

        RobotTelemetry telem = {};
        telem.line_pos = sensor_est.line_pos;
        telem.line_error = sensor_est.line_error;
        telem.v_base_cmd = v_base_cmd;
        telem.v_L_cmd = vL_cmd; telem.v_R_cmd = vR_cmd;
        telem.v_L_meas = v_meas_L; telem.v_R_meas = v_meas_R;
        telem.total_dist_mm = g_motor_encoder.getTotalDistance();
        telem.bat_voltage = g_ui_display.getBatteryVoltage();
        telem.pwm_L = pwmL; telem.pwm_R = pwmR;
        for (int i = 0; i < 8; ++i) telem.sensor_norm[i] = sensor_est.norm_filtered[i];
        telem.state = g_sys_state; telem.speed_mode = g_speed_mode; telem.loop_count = loop_counter;
        UIDisplay::publishTelemetry(telem);
    }
}

void Task_UI_And_Telemetry_Core0(void* pvParameters) {
    (void)pvParameters;
    const TickType_t xFrequency = pdMS_TO_TICKS(UI_DT_MS);
    bool arm_start_pending = false;
    uint32_t arm_start_until_ms = 0;
    for (;;) {
        vTaskDelay(xFrequency);
        g_ui_display.updateBatteryVoltage();
        g_ui_display.scanButtons(g_sys_state == RobotState::IDLE);
        g_ui_display.updateStatusLed(g_sys_state, g_speed_mode, arm_start_pending);

        if (g_ui_display.wasStartPressed()) {
            if (g_sys_state == RobotState::IDLE) {
                arm_start_pending = !arm_start_pending;
                arm_start_until_ms = millis() + 250UL;
            } else {
                arm_start_pending = false;
                g_req_stop_run = true;
            }
        }
        if (arm_start_pending) {
            if (g_sys_state != RobotState::IDLE || g_req_calib) {
                arm_start_pending = false;
            } else if ((int32_t)(millis() - arm_start_until_ms) >= 0) {
                arm_start_pending = false;
                g_req_start_run = true;
            }
        }
        if (g_ui_display.wasCalibPressed() && g_sys_state == RobotState::IDLE) {
            g_req_calib = true;
        }
        if (g_sys_state == RobotState::IDLE) {
            processSerialModeCLI();
        }
        if (g_ui_display.wasModePressed() && g_sys_state == RobotState::IDLE) {
            uint8_t next_idx = (static_cast<uint8_t>(g_speed_mode) + 1) % 3;
            requestSpeedModeFromUI(static_cast<SpeedMode>(next_idx), true);
        }
        if (g_request_nvs_save) {
            g_request_nvs_save = false;
            NVS_ConfigPacket pkt;
            portENTER_CRITICAL(&s_nvs_mux);
            pkt = s_nvs_snapshot;
            portEXIT_CRITICAL(&s_nvs_mux);
            g_storage_nvs.save(pkt);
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
    Serial.printf("[BOOT] Geom W=%.1f L=%.1f Wing=%.0fx%.0fmm Holes=%.0fmm Pitch=%.0fmm Vbat=%.1fV\n",
                  WHEEL_TRACK_MM, SENSOR_BAR_LENGTH_MM, ARC_WIDTH_MM, ARC_CURVATURE_MM, MOUNT_HOLE_PITCH_MM, SENSOR_PITCH_MM, V_BAT_NOMINAL);

    g_motor_encoder.init();
    g_sensor_array.init();
    g_cascade_ctrl.init();
    g_storage_nvs.init();
    g_ui_display.init();

    NVS_ConfigPacket cfg;
    if (g_storage_nvs.load(cfg)) {
        g_sensor_array.setCalibration(cfg.adc_min, cfg.adc_max);
        g_cascade_ctrl.setOuterGains(cfg.kp_base, cfg.kp_nonlin, cfg.kd_line, DEFAULT_ALPHA_EMA_D);
        g_cascade_ctrl.setInnerGains(cfg.kp_motor, cfg.ki_motor);
        g_cascade_ctrl.setSpeedLimits(cfg.v_min, cfg.v_max);
        g_cascade_ctrl.setKCurveSpd(cfg.k_curve_spd);
        g_speed_mode = (cfg.speed_mode <= 2) ? static_cast<SpeedMode>(cfg.speed_mode) : DEFAULT_SPEED_MODE;
        const SpeedProfile& prof = SPEED_PROFILES[static_cast<uint8_t>(g_speed_mode)];
        g_cascade_ctrl.setDynamicProfile(prof.a_lat_max, prof.brake_win_mm, prof.straight_release_mm, prof.pwm_slew_max, prof.corner_cap, prof.gap_speed, prof.maze_cap);
    } else {
        applySpeedMode(DEFAULT_SPEED_MODE, false);
    }

    xTaskCreatePinnedToCore(Task_Realtime_Control_Core1, "Control_Core1", 4096, NULL, 5, &g_handle_control_core1, 1);
    xTaskCreatePinnedToCore(Task_UI_And_Telemetry_Core0, "UI_Core0", 4096, NULL, 1, &g_handle_ui_core0, 0);
}

void loop() {
    vTaskDelete(NULL);
}
