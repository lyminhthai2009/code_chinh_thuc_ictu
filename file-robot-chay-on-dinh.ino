/*
 * ESP32-C3 4-IR Line Follower — 1000Hz Ultra-Smooth & Max-Speed LADRC + 100Hz Blackbox
 * Tuned directly from real-track Blackbox telemetry (bb-1, bb2, bb3 — Tan Cuong 2026)
 *
 * Key Upgrades over baseline LADRC:
 *  1. Fixed wing_fade damping-collapse bug (was cutting 81% of damping during return -> +/-75 slalom)
 *  2. Raised z2 LSEF clamp (8.2 -> 14.0), softened wing_boost (0.72 -> 0.30), faster z3 reversal flush
 *  3. Tuned b0/wc/wo/max_z3 to stop inner-wheel 0<->146 pumping inside Loop 1 & Triple-S (+15-20% corner speed)
 *  4. Upgraded Loop 2 Shortcut: early S4/S3 capture, dynamic H-H brake (fixes bb3 L=0,R=0 stall),
 *     higher current budget (205 -> 320, fixes bb2 Ilimit=1), zero post-shortcut +/-78 fishtail!
 *  5. Auto USB Inspect Mode (usb_serial_jtag_is_connected()): motors 100% disarmed on USB,
 *     's'/'b'/'d'/'c' work IMMEDIATELY! Battery-only boot launches in 450 ms (flip S1 on "GO").
 *  6. Reliable Lift-Off Auto-Stop in ANY room lighting (all 4 dark >= 500 ms) -> auto-saves Blackbox!
 *
 * Arduino IDE Settings:
 * - Board:            "ESP32C3 Dev Module" (Arduino ESP32 Core 3.x)
 * - USB CDC On Boot:  "Enabled"
 * - CPU Frequency:    "160MHz (WiFi)"
 * - Partition Scheme: "Default 4MB with spiffs"
 */

#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>
#include <driver/usb_serial_jtag.h>
#include <cmath>
#include <cstdint>

// ============================================================================
// 0. PINOUT CONTRACT (Verified on COBOT KM-11-102 + KMM-11-100)
// ============================================================================

static constexpr uint8_t PIN_IR_S1      = 0;  // ADC1_CH0 (Left outer,  -20.00 mm)
static constexpr uint8_t PIN_IR_S2      = 1;  // ADC1_CH1 (Left inner,  -11.25 mm)
static constexpr uint8_t PIN_IR_S3      = 3;  // ADC1_CH3 (Right inner, +11.25 mm)
static constexpr uint8_t PIN_IR_S4      = 4;  // ADC1_CH4 (Right outer, +20.00 mm)
static constexpr uint8_t PIN_IR_ON      = 21; // IR emitter MOSFET gate (HIGH = ON)
static constexpr uint8_t PIN_UNUSED_LED = 20; // Unused white-LED MOSFET gate (keep LOW)
static constexpr uint8_t PIN_BOOT_BTN   = 9;  // DNP on real PCB (kept INPUT_PULLUP)

static constexpr uint8_t PIN_L_A        = 2;  // Left Motor INA1
static constexpr uint8_t PIN_L_B        = 10; // Left Motor INB1 (external 10k pull-up R6!)
static constexpr uint8_t PIN_R_A        = 6;  // Right Motor INB2
static constexpr uint8_t PIN_R_B        = 5;  // Right Motor INA2

// ============================================================================
// 1. LOOP TIMING, POLARITY & MOTOR DRIVE CONFIG (160 MHz / 1000 Hz)
// ============================================================================

static constexpr uint32_t CPU_FREQ_MHZ     = 160;
static constexpr uint32_t LOOP_FREQ_HZ     = 1000;
static constexpr float    DT_SEC           = 1.0f / static_cast<float>(LOOP_FREQ_HZ);
static constexpr uint32_t LOOP_PERIOD_US   = 1000000UL / LOOP_FREQ_HZ;

static constexpr bool  SWAP_MOTORS_LR      = false;
static constexpr bool  INVERT_LEFT_MOTOR   = false;
static constexpr bool  INVERT_RIGHT_MOTOR  = false;
static constexpr float RIGHT_MOTOR_TRIM    = 1.00f; // Full 255/255 outer-wheel speed in Loop 1 & U-turns!

// 100% PURE FAST-DECAY (A=duty, B=0) @ 2000 Hz during ALL tracking (proven smoothest on MX1508 + N20;
// H-H dynamic brake is ONLY used inside ShortcutBrake where it is verified 10/10!)
static constexpr bool     ENABLE_SLOW_DECAY_BRAKE         = false;
static constexpr bool     ENABLE_ZERO_CMD_STATIC_BRAKE    = false;
static constexpr bool     ENABLE_WING_EMERGENCY_DYN_BRAKE = false;
static constexpr bool     ENABLE_STEER_PRIORITY_SHIELD    = true;
static constexpr bool     ENABLE_VARIABLE_BW_NL_ADRC      = false;

static constexpr float    DYN_BRAKE_WING_POS_TH = 0.58f;
static constexpr float    DYN_BRAKE_MIN_OMEGA   = 90.0f;
static constexpr float    DYN_BRAKE_CMD_MAX     = 4.0f;
static constexpr uint32_t DYN_BRAKE_MAX_DUTY    = 125;

static constexpr uint32_t PWM_FREQ_HZ         = 2000;
static constexpr uint8_t  PWM_RES_BITS        = 8;
static constexpr uint32_t PWM_HW_MAX          = 255;
static constexpr float    PWM_MAX             = 255.0f;

static constexpr bool  IR_WHITE_IS_HIGH       = true;
static constexpr float INIT_WHITE_ADC         = 4095.0f;
static constexpr float INIT_BLACK_ADC         = 1200.0f;
static constexpr bool  MIRROR_SENSORS_LR      = false;

// ============================================================================
// 2. LINEARIZED 4-IR TRAPEZOID SENSOR GEOMETRY
// ============================================================================

static constexpr float SENSOR_POS_NORM[4]       = {-1.0000f, -0.5625f, 0.5625f, 1.0000f};
static constexpr float SENSOR_DENOM_FLOOR       = 0.95f;
static constexpr float SENSOR_OUTER_DENOM_FLOOR = 0.15f;
static constexpr float SENSOR_INNER_POS         = 0.5625f;
static constexpr float SENSOR_CENTER_SLOPE      = 0.62f; // Slightly calmer dead-center
static constexpr float SENSOR_OUTER_EXT         = 0.35f;
static constexpr float SENSOR_MAX_POS           = 1.35f;

// ============================================================================
// 3. PER-SENSOR ONLINE CALIBRATION & OBSTACLE THRESHOLDS (Verified on bb-1/2/3)
// ============================================================================

static constexpr float    MIN_CAL_SPAN             = 450.0f;
static constexpr float    CAL_WHITE_UP_ALPHA_500   = 0.16f;
static constexpr float    CAL_WHITE_TRIM_ALPHA_500 = 0.010f;
static constexpr float    CAL_BLACK_DN_ALPHA_500   = 0.14f;
static constexpr uint32_t CAL_WHITE_GLARE_MS       = 4;

static constexpr float BLACK_NOISE_FLOOR           = 0.05f;
static constexpr float BLACK_SAT_CEIL              = 0.94f;
static constexpr float BG_SUBTRACT_LO              = 0.45f;
static constexpr float BG_SUBTRACT_HI              = 0.75f;
static constexpr float LINE_PRESENT_SUM            = 0.18f;

// Verified 3/3 perfect X-crossing accuracy across bb-1, bb2, bb3!
static constexpr float    CROSSING_MIN_ALL_BLACK          = 0.74f;
static constexpr float    CROSSING_MIN_SUM                = 3.30f;
static constexpr float    CROSSING_MAX_SPREAD_RATIO       = 0.26f;
static constexpr float    CROSSING_LATCH_MIN_BLACK        = 0.75f;
static constexpr float    CROSSING_LATCH_MIN_SUM          = 3.32f;
static constexpr float    CROSSING_LATCH_MAX_SPREAD       = 0.25f;
static constexpr float    CROSSING_LATCH_CURR_SUM         = 2.95f;
static constexpr uint32_t CROSSING_LATCH_WINDOW_MS        = 14;
static constexpr uint32_t CROSSING_LATCH_MIN_MS           = 4;

static constexpr float CROSSING_MAX_RAW_FMAX              = 1150.0f;
static constexpr float CROSSING_MAX_RAW_AVG               = 820.0f;
static constexpr float CROSSING_MAX_RAW_SPREAD            = 560.0f;
static constexpr float CROSSING_STAGGER_RAW_MARGIN        = 90.0f;
static constexpr float CROSSING_DARK_FLOOR_ADC            = 100.0f;
static constexpr float CROSSING_MAX_CONTRAST_RATIO        = 2.40f;
static constexpr float CROSSING_STAGGER_CONTRAST_RATIO    = 2.65f;
static constexpr float BLACK_REF_MIN_FLOOR_ADC            = 480.0f;

static constexpr float BUMP_PEAK_LO_ADC                   = 1155.0f;
static constexpr float BUMP_PEAK_HI_ADC                   = 2350.0f;

// Lift-off detection:
//   Fast coast: very dark (< 380 ADC) for 240 ms
//   Universal bright-room lift-off: ALL 4 sensors dark (< 950 ADC, min_b >= 0.72) for >= 480 ms
//   (A real X-bar lasts <= 65 ms, so >= 480 ms is 100% unambiguously picked up into open air!)
static constexpr float    AIR_MIN_ALL_BLACK      = 0.85f;
static constexpr float    AIR_MAX_SPREAD_RATIO   = 0.14f;
static constexpr float    AIR_MAX_RAW_ADC        = 380.0f;
static constexpr uint32_t AIR_FAST_COAST_MS      = 20;
static constexpr uint32_t LIFTED_STOP_MS         = 240;
static constexpr uint32_t UNIVERSAL_LIFT_STOP_MS = 480;
static constexpr float    UNIVERSAL_LIFT_MAX_ADC = 950.0f;
static constexpr uint32_t LIFTED_PLACE_SETTLE_MS = 650;

static constexpr uint32_t CROSS_CONFIRM_MS       = 5;
static constexpr uint32_t CROSS_AIR_GUARD_MS     = 45;
static constexpr uint32_t CROSS_COOLDOWN_MS      = 320;
static constexpr uint32_t MAX_CROSS_LOCK_MS      = 60;

enum class CrossingAction : uint8_t {
    Straight,
    ShortcutRight,
    ShortcutLeft,
};

static constexpr CrossingAction CROSSING_PLAN[6] = {
    CrossingAction::Straight,       // X#1: Loop 1 Entry (MANDATORY STRAIGHT)
    CrossingAction::Straight,       // X#2: Loop 1 Exit  (MANDATORY STRAIGHT)
    CrossingAction::ShortcutRight,  // X#3: Loop 2 Entry (LEGAL 90-DEG RIGHT SHORTCUT!)
    CrossingAction::Straight,
    CrossingAction::Straight,
    CrossingAction::Straight,
};

// Multi-evidence safety gate for X#3 Loop 2 shortcut (prevents illegal Loop 1 shortcut on any field!)
static constexpr bool     ENABLE_LOOP2_SAFETY_GATE = true;
static constexpr uint32_t GATE_LOOP1_MIN_LEFT_MS   = 450;  // Must have seen Loop 1 CCW left curve
static constexpr uint32_t GATE_POST_X2_MIN_MS      = 1500; // Scale-invariant (works on 1x4A0 & 2x4A0)

// UPGRADED LOOP 2 SHORTCUT (Fixes bb2 Ilimit=1, bb3 L=0 R=0 stall, and +/-78 post-shortcut fishtail!)
static constexpr float    SHORTCUT_BRAKE_OUTER_PWM      = 220.0f;
static constexpr uint32_t SHORTCUT_BRAKE_MS             = 8;      // Was 18 ms -> snappier pivot entry
static constexpr float    SHORTCUT_OUTER_PWM            = 255.0f; // Full outer punch (was 240)
static constexpr float    SHORTCUT_INNER_REV_PWM        = 135.0f; // Faster pivot (was 120)
static constexpr float    SHORTCUT_COUNTER_BRAKE_PWM      = 160.0f; // Clean inner forward catch
static constexpr uint32_t SHORTCUT_DYN_BRAKE_OUTER_DUTY   = 160;    // Smooth H-H brake on outer wheel
static constexpr uint32_t SHORTCUT_COUNTER_BRAKE_MIN_MS   = 10;     // Hold brake cleanly to kill rotational inertia
static constexpr uint32_t SHORTCUT_COUNTER_BRAKE_MAX_MS   = 35;     // Midpoint cap (Run 2 was 40, Run 3 was 25)
static constexpr float    SHORTCUT_ANTI_PLUG_TH           = 150.0f; // Was 105 -> enter reverse pivot faster
static constexpr float    SHORTCUT_BRAKE_ANTI_PLUG_TH     = 200.0f; // Fixes LOG1 13583 R=0 antiPlug stall!
static constexpr float    SHORTCUT_CURRENT_BUDGET         = 320.0f; // Was 205 -> eliminates bb2 Ilimit=1!
static constexpr uint32_t SHORTCUT_LEAVE_MIN_MS           = 20;
static constexpr uint32_t SHORTCUT_LEAVE_WHITE_MS         = 5;
static constexpr uint32_t SHORTCUT_LEAVE_MAX_MS           = 260;
static constexpr uint32_t SHORTCUT_ACQUIRE_MAX_MS         = 340;
static constexpr float    SHORTCUT_ACQUIRE_LEAD_TH        = 0.85f;  // Monotonic rising edge (~11ms later than Run 2, ~10ms earlier than Run 4)
static constexpr float    SHORTCUT_ACQUIRE_FAR_TH         = 0.25f;  // Or far inner sensor catches branch

// Straddle / Dashed-line / Color-marker bridging
static constexpr float    STRADDLE_POS_LIMIT   = 0.58f;
static constexpr float    STRADDLE_VEL_LIMIT   = 16.0f;
static constexpr uint32_t OUTER_RECENT_LOCK_MS = 35;
static constexpr uint32_t MAX_STRADDLE_MS      = 500;
static constexpr uint32_t LOST_SAFETY_STOP_MS  = 2000;

// ============================================================================
// 4. 2ND-ORDER ESO LADRC PROFILES (TELEMETRY-OPTIMIZED FOR ZERO SLALOM + MAX SPEED)
// ============================================================================

struct TuningProfile {
    float v_max;
    float v_curve_min;
    float max_wheel_pwm;
    float v_crossing;
    float v_straddle;
    float wc;
    float wo;
    float b0;
    float zeta;
    float max_z3_pwm;
    float wing_boost_slope;
    float curve_entry_boost;
    float max_steer_pwm;
    float max_reverse_tracking;
    float recovery_outer_pwm;
    float recovery_inner_pwm;
};

// SAFE BANKER: Ultra-calm, rock solid on any new arena (full Loop 2 if desired)
static constexpr TuningProfile PROFILE_SAFE = {
    245.0f, 230.0f, 255.0f, 245.0f, 245.0f,
    22.5f,  44.0f,  9.4f,   1.50f,  92.0f,
    0.24f,  0.06f,  255.0f, 0.0f,   240.0f, -40.0f,
};

// SILK-PURE MAX SPEED (100% Pure Fast-Decay foundation from bb-1 + zero-wobble straights + smooth curves!):
//   - Restores bb-1's proven natural ESO z3 charging (z3=-82/+90 -> |pos|<20) & GA12-N20 motor curve (+0.16, dz=18)
//   - Removes Wing DynBrake kicks (Loop 1 |z2| drops 60 -> ~22!) & adds gentle 35% 22ms-LPF true-D damping
//   - Straight-only small deadband (gated OFF in curves!) -> laser straight + silky inner wheel in Loop 1 & Triple-S
static constexpr TuningProfile PROFILE_APEX_MAX = {
    255.0f, 255.0f, 255.0f, 255.0f, 255.0f,
    26.8f,  52.0f,  8.1f,   1.65f,  128.0f,
    0.32f,  0.12f,  255.0f, 0.0f,   255.0f, -75.0f,
};

// QUALIFIER SEND: Maximum aggressiveness for fresh 6.2V Alkaline batteries
static constexpr TuningProfile PROFILE_QUALIFIER = {
    255.0f, 255.0f, 255.0f, 255.0f, 255.0f,
    28.0f,  54.0f,  7.9f,   1.60f,  115.0f,
    0.72f,  0.12f,  255.0f, 0.0f,   255.0f, -80.0f,
};

static constexpr TuningProfile ACTIVE_PROFILE = PROFILE_APEX_MAX;

// SILK-PURE LADRC CONSTANTS (Refined directly from bb-1, Log2, and Run 1/2 real telemetry!):
static constexpr float LADRC_E_DEADBAND            = 0.025f; // Tiny straight-only deadband (gated OFF in curves!)
static constexpr float LADRC_DE_DEADBAND           = 1.0f;   // Eliminates straight deadband wobble without amplifying noise
static constexpr float LADRC_Z2_LSEF_CLAMP         = 13.5f;  // Was 8.2 -> allow enough D-brake on wing return
static constexpr float LADRC_RETURN_ZETA_SCALE     = 0.84f;  // Proven bb-1 return speed
static constexpr float LADRC_WING_FADE_MAX         = 0.18f;  // Was 0.40 -> keep damping intact during wing return
static constexpr float LADRC_RETURN_MIN_VEL        = 1.0f;   // Return-mode damping cut only fades in for |d_vel| 1..3 pos/s
static constexpr float LADRC_RETURN_FULL_VEL       = 3.0f;   // (prevents tiny/biased velocity from cutting damping in curves)
// ESO z3 leak (per 2 ms). OLD 0.9965/0.994 leaked ~1.75%/ms*z3 -> in a sustained curve the ESO had to
// hold a phantom z2 = +/-2.5 pos/s (seen in blackbox: z2 ~ +25 in left loop, ~ -25 in right loop) which
// (a) pushed the robot to the outer wing (|pos| 0.2..0.65), (b) kept the LSEF in permanent "return" mode
// with reduced damping -> inner wheel pumping 0 <-> 200 = the "giat lac" in curves.
static constexpr float LADRC_Z3_LEAK_NORM_500      = 0.9995f;
static constexpr float LADRC_Z3_LEAK_SAT_500       = 0.9990f;
static constexpr bool  LADRC_ESO_SAT_FREEZE        = false;  // false = z3 always integrates (unbiased ESO in curves)
static constexpr float LADRC_Z3_REVERSAL_FLUSH_500 = 0.85f;  // Clean S-curve curvature reversal
static constexpr float LADRC_POS_LPF_TAU_S         = 0.005f; // 5 ms clean sensor smoothing for true-D
static constexpr float LADRC_TRUE_D_TAU_S          = 0.022f; // 22 ms silky model-free velocity LPF (no HF chatter!)
static constexpr float LADRC_D_BLEND               = 0.35f;  // 65% ESO z2 lead + 35% silky true velocity df_
static constexpr float APEX_BIAS_MAX               = 0.04f;  // Ultra-gentle apex cut without R=0 pumping!
static constexpr float ESO_VB_WO_BOOST             = 1.25f;
static constexpr float NL_FAL_DELTA                = 0.16f;
static constexpr float NL_FAL_BLEND                = 0.0f;

// ============================================================================
// 5. 4x AA ZERO-BROWNOUT POWER SHIELD (STEERING-PRIORITY + HIGH-PUNCH)
// ============================================================================

static constexpr uint32_t SOFT_START_MS           = 55;
static constexpr float    MOTOR_TAU_CCM_S         = 0.048f;
static constexpr float    MOTOR_TAU_DRIVE_S       = 0.066f;
static constexpr float    MOTOR_TAU_COAST_S       = 0.095f;

static constexpr float COMMON_ACCEL_PWM_PER_SEC   = 6200.0f; // Snappier re-accel out of hairpins
static constexpr float COMMON_BRAKE_PWM_PER_SEC   = 7000.0f;

static constexpr float BATTERY_CURRENT_BUDGET     = 410.0f;  // bb-1/2/3 had 0% Ilimit at 375 -> safe headroom!
static constexpr float MAX_TOTAL_PWM              = 510.0f;
static constexpr float ANTI_PLUG_OMEGA_TH         = 38.0f;
static constexpr float LOST_ANTI_PLUG_TH          = 46.0f;
static constexpr float MOTOR_DEADZONE_PWM         = 18.0f;   // Proven real GA12-N20 rolling-friction trim!
static constexpr float MOTOR_FD_LINEARIZE_K       = 0.16f;   // Proven real GA12-N20 mid-low torque curve!

// ============================================================================
// 6. STARTUP, USB SAFETY, TELEMETRY & BLACKBOX CONFIG
// ============================================================================

// Competition start delay on battery-only boot (flip S1 on referee "GO"!):
// When USB is plugged into laptop, firmware AUTOMATICALLY locks in Inspect Mode (0 motor spin!).
static constexpr uint32_t START_DELAY_MS          = 450;
static constexpr bool     AUTO_USB_INSPECT_MODE   = true;
static constexpr uint32_t STARTUP_SETTLE_MS       = 100;

static constexpr bool     ENABLE_TELEMETRY        = false;
static constexpr uint32_t TELEMETRY_INTERVAL_MS   = 100;
static constexpr bool     ENABLE_RUN_STATS        = true;

// Blackbox: 100 Hz (10 ms/frame), 2500 frames = 25 seconds (~70 KB RAM & Flash)
static constexpr bool        ENABLE_BLACKBOX    = true;
static constexpr uint32_t    BB_DIVIDER         = (LOOP_FREQ_HZ >= 100) ? (LOOP_FREQ_HZ / 100) : 1;
static constexpr uint32_t    BB_MAX_FRAMES      = 2500;
static constexpr uint32_t    BB_MIN_SAVE_FRAMES = 50;
static constexpr uint32_t    BB_MIN_TRK_FRAMES  = 40; // Refuse to overwrite Flash with off-line LST-only junk!
static constexpr uint32_t    BB_SAVE_DELAY_MS   = 250;
static constexpr const char* BB_FILE_PATH       = "/blackbox.bin";

// ============================================================================
// HELPERS
// ============================================================================

static inline float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline int16_t clamp_i16(float x) {
    if (x > 32767.0f) return 32767;
    if (x < -32768.0f) return -32768;
    return static_cast<int16_t>(x);
}

static inline float smoothstep(float edge0, float edge1, float x) {
    float t = clampf((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

static inline float alphaFrom500Hz(float alpha_500) {
    return 1.0f - powf(clampf(1.0f - alpha_500, 0.0f, 1.0f), DT_SEC * 500.0f);
}

static inline float decayFrom500Hz(float decay_500) {
    return powf(clampf(decay_500, 0.0f, 1.0f), DT_SEC * 500.0f);
}

// ============================================================================
// SENSOR PROCESSOR (4-IR Trapezoid Geometry & Obstacle Classifier)
// ============================================================================

enum class LineKind : uint8_t {
    Tracking,
    Crossing,
    CenterStraddle,
    Lost,
    Lifted,
};

struct LineState {
    LineKind kind = LineKind::Tracking;
    float    pos = 0.0f;
    float    strength = 0.0f;
    float    dir = 1.0f;
    uint32_t elapsed_ms = 0;
    bool     is_new_event = false;
    bool     wings_clear = false;
};

static inline void readIrMedian3(uint16_t out[4]) {
    uint16_t s[4][3];
    for (int k = 0; k < 3; ++k) {
        s[0][k] = static_cast<uint16_t>(analogRead(PIN_IR_S1));
        s[1][k] = static_cast<uint16_t>(analogRead(PIN_IR_S2));
        s[2][k] = static_cast<uint16_t>(analogRead(PIN_IR_S3));
        s[3][k] = static_cast<uint16_t>(analogRead(PIN_IR_S4));
    }
    for (int i = 0; i < 4; ++i) {
        uint16_t a = s[i][0], b = s[i][1], c = s[i][2];
        uint16_t max_ab = (a > b) ? a : b;
        uint16_t min_ab = (a < b) ? a : b;
        out[i] = (c > max_ab) ? max_ab : ((c < min_ab) ? min_ab : c);
    }
}

class SensorProcessor {
public:
    SensorProcessor() {
        cal_white_up_alpha_   = alphaFrom500Hz(CAL_WHITE_UP_ALPHA_500);
        cal_white_trim_alpha_ = alphaFrom500Hz(CAL_WHITE_TRIM_ALPHA_500);
        cal_black_dn_alpha_   = alphaFrom500Hz(CAL_BLACK_DN_ALPHA_500);
        width_ema_alpha_      = alphaFrom500Hz(0.04f);
        resetAll();
    }

    void resetAll() {
        for (int i = 0; i < 4; ++i) {
            white_ref_[i]          = INIT_WHITE_ADC;
            black_ref_[i]          = INIT_BLACK_ADC;
            white_glare_streak_[i] = 0;
            weights_[i]            = 0.0f;
            raw_black_glob_[i]     = 0.0f;
            last_raw_[i]           = static_cast<uint16_t>(INIT_WHITE_ADC);
        }
        resetCrossingLatchChannels();
        arena_seeded_         = false;
        early_run_ticks_      = 0;
        early_min_black_      = 4095.0f;
        early_black_locked_   = false;
        last_valid_pos_       = 0.0f;
        last_side_            = 1.0f;
        line_width_ema_       = 1.0f;
        all_dark_ticks_       = 0;
        univ_lift_ticks_      = 0;
        air_guard_ticks_      = 0;
        cross_confirm_ticks_  = 0;
        cross_cooldown_ticks_ = 0;
        outer_recent_ticks_   = 0;
        straddle_ticks_       = 0;
        lost_ticks_           = 0;
    }

    static float computePos(const float w[4], float last_valid_pos) {
        float sum_w = w[0] + w[1] + w[2] + w[3];
        float weighted_sum = w[0] * SENSOR_POS_NORM[0] + w[1] * SENSOR_POS_NORM[1] +
                             w[2] * SENSOR_POS_NORM[2] + w[3] * SENSOR_POS_NORM[3];

        float outer_w      = fmaxf(w[0], w[3]);
        float outer_active = smoothstep(0.08f, 0.45f, outer_w);
        float denom_floor  = SENSOR_DENOM_FLOOR * (1.0f - outer_active)
                           + SENSOR_OUTER_DENOM_FLOOR * outer_active;
        float pos = weighted_sum / fmaxf(sum_w, denom_floor);

        float abs_p = fabsf(pos);
        if (abs_p < SENSOR_INNER_POS) {
            float u = abs_p / SENSOR_INNER_POS;
            float s = (pos >= 0.0f) ? 1.0f : -1.0f;
            float center_pos =
                s * SENSOR_INNER_POS * (SENSOR_CENTER_SLOPE * u + (1.0f - SENSOR_CENTER_SLOPE) * u * u);
            pos = center_pos * (1.0f - outer_active) + pos * outer_active;
        }

        float r_mem = smoothstep(0.35f, 0.70f, fmaxf(last_valid_pos, pos));
        float r_clr = clampf((0.28f - w[2]) / 0.28f, 0.0f, 1.0f) *
                      clampf((0.12f - w[1]) / 0.12f, 0.0f, 1.0f) *
                      clampf((0.12f - w[0]) / 0.12f, 0.0f, 1.0f);
        if (w[3] > 0.03f && w[3] > w[0]) {
            pos = fmaxf(pos, r_clr + pos * (1.0f - r_clr));
            pos += r_mem * r_clr * clampf(1.0f - w[3], 0.0f, 1.0f) * SENSOR_OUTER_EXT;
        }

        float l_mem = smoothstep(0.35f, 0.70f, fmaxf(-last_valid_pos, -pos));
        float l_clr = clampf((0.28f - w[1]) / 0.28f, 0.0f, 1.0f) *
                      clampf((0.12f - w[2]) / 0.12f, 0.0f, 1.0f) *
                      clampf((0.12f - w[3]) / 0.12f, 0.0f, 1.0f);
        if (w[0] > 0.03f && w[0] > w[3]) {
            pos = fminf(pos, -l_clr + pos * (1.0f - l_clr));
            pos -= l_mem * l_clr * clampf(1.0f - w[0], 0.0f, 1.0f) * SENSOR_OUTER_EXT;
        }

        return clampf(pos, -SENSOR_MAX_POS, SENSOR_MAX_POS);
    }

    void seedStartupSample(const uint16_t raw_gpio[4]) {
        uint16_t ordered[4];
        orderChannels(raw_gpio, ordered);
        for (int i = 0; i < 4; ++i) last_raw_[i] = ordered[i];

        uint16_t brightest = 0;
        uint16_t darkest   = 4095;
        for (int i = 0; i < 4; ++i) {
            if (ordered[i] > brightest) brightest = ordered[i];
            if (ordered[i] < darkest)   darkest   = ordered[i];
        }
        float b_f = static_cast<float>(brightest);
        float d_f = static_cast<float>(darkest);

        if (IR_WHITE_IS_HIGH && b_f > 1400.0f) {
            bool has_span = (b_f - d_f) > MIN_CAL_SPAN;
            if (!arena_seeded_) {
                float init_black = has_span ? d_f : INIT_BLACK_ADC;
                for (int i = 0; i < 4; ++i) {
                    float v = static_cast<float>(ordered[i]);
                    white_ref_[i] = ((b_f - v) < 360.0f) ? v : (b_f - 80.0f);
                    black_ref_[i] = init_black;
                }
                early_black_locked_ = has_span;
                arena_seeded_       = true;
            } else {
                for (int i = 0; i < 4; ++i) {
                    float v = static_cast<float>(ordered[i]);
                    if (v > white_ref_[i]) {
                        white_ref_[i] = 0.74f * white_ref_[i] + 0.26f * v;
                    } else if ((b_f - v) < 320.0f) {
                        white_ref_[i] = 0.90f * white_ref_[i] + 0.10f * v;
                    }
                    if (has_span) {
                        float target_black = (v < b_f - 0.55f * (b_f - d_f)) ? v : d_f;
                        black_ref_[i] = 0.80f * black_ref_[i] + 0.20f * target_black;
                        early_black_locked_ = true;
                    }
                }
            }
        }
    }

    LineState update(const uint16_t raw_gpio[4], float vel_hint, bool suppress_crossing = false) {
        uint16_t ordered[4];
        orderChannels(raw_gpio, ordered);
        for (int i = 0; i < 4; ++i) last_raw_[i] = ordered[i];

        uint16_t frame_max = ordered[0];
        uint16_t frame_min = ordered[0];
        for (int i = 1; i < 4; ++i) {
            if (ordered[i] > frame_max) frame_max = ordered[i];
            if (ordered[i] < frame_min) frame_min = ordered[i];
        }
        float fmax   = static_cast<float>(frame_max);
        float fmin   = static_cast<float>(frame_min);
        float spread = fmax - fmin;

        if (IR_WHITE_IS_HIGH && !arena_seeded_ && fmax > 2200.0f && spread > MIN_CAL_SPAN) {
            for (int i = 0; i < 4; ++i) {
                float v = static_cast<float>(ordered[i]);
                white_ref_[i] = ((fmax - v) < 360.0f) ? v : (fmax - 80.0f);
                black_ref_[i] = fmin;
            }
            arena_seeded_       = true;
            early_black_locked_ = true;
        }

        bool  has_valid_surface_contrast = IR_WHITE_IS_HIGH && fmax > 2200.0f && spread > MIN_CAL_SPAN;
        float avg_white_prev = 0.25f * (white_ref_[0] + white_ref_[1] + white_ref_[2] + white_ref_[3]);

        uint32_t tick_ms = 1000 / LOOP_FREQ_HZ;
        if (tick_ms < 1) tick_ms = 1;
        uint32_t glare_ticks_needed = CAL_WHITE_GLARE_MS / tick_ms;
        if (glare_ticks_needed < 1) glare_ticks_needed = 1;

        float raw_black_glob[4];
        float avg_span = 0.0f;
        for (int i = 0; i < 4; ++i) {
            float v = static_cast<float>(ordered[i]);
            if (v > white_ref_[i]) {
                if (white_glare_streak_[i] < UINT32_MAX) white_glare_streak_[i]++;
                if (white_glare_streak_[i] >= glare_ticks_needed) {
                    white_ref_[i] += cal_white_up_alpha_ * (v - white_ref_[i]);
                }
            } else {
                white_glare_streak_[i] = 0;
                if (has_valid_surface_contrast && fmax >= 0.90f * avg_white_prev &&
                    v > fmin + 0.78f * spread && v > 2600.0f &&
                    (white_ref_[i] - black_ref_[i]) > 650.0f) {
                    white_ref_[i] += cal_white_trim_alpha_ * (v - white_ref_[i]);
                }
            }

            if (has_valid_surface_contrast && fmax >= 0.86f * avg_white_prev) {
                bool is_dark_ch = v < (fmax - 0.65f * spread);
                if (is_dark_ch && v < black_ref_[i] && v >= BLACK_REF_MIN_FLOOR_ADC) {
                    black_ref_[i] += cal_black_dn_alpha_ * (v - black_ref_[i]);
                }
            }

            float span = fmaxf(white_ref_[i] - black_ref_[i], MIN_CAL_SPAN);
            avg_span += span;
            raw_black_glob[i] = clampf((white_ref_[i] - v) / span, 0.0f, 1.0f);
            raw_black_glob_[i] = raw_black_glob[i];
        }
        avg_span *= 0.25f;
        float avg_raw = 0.25f * static_cast<float>(
            static_cast<uint32_t>(ordered[0]) + ordered[1] + ordered[2] + ordered[3]);

        uint32_t early_lock_ticks = (120 * LOOP_FREQ_HZ) / 1000;
        if (!early_black_locked_ && has_valid_surface_contrast && fmax >= 0.88f * avg_white_prev) {
            if (fmin < early_min_black_) early_min_black_ = fmin;
            if (early_run_ticks_ < UINT32_MAX) early_run_ticks_++;
            if (early_run_ticks_ >= early_lock_ticks) {
                if (early_min_black_ < avg_white_prev - MIN_CAL_SPAN) {
                    for (int i = 0; i < 4; ++i) {
                        if (early_min_black_ > black_ref_[i] + 60.0f) {
                            black_ref_[i] = early_min_black_;
                        }
                    }
                }
                early_black_locked_ = true;
            }
        }

        uint32_t confirm_needed      = (CROSS_CONFIRM_MS / tick_ms) > 0 ? (CROSS_CONFIRM_MS / tick_ms) : 1;
        uint32_t cooldown_ticks_max  = (CROSS_COOLDOWN_MS / tick_ms) > 0 ? (CROSS_COOLDOWN_MS / tick_ms) : 1;
        uint32_t latch_window_ticks  = (CROSSING_LATCH_WINDOW_MS / tick_ms) > 0 ? (CROSSING_LATCH_WINDOW_MS / tick_ms) : 1;
        uint32_t latch_min_ticks     = (CROSSING_LATCH_MIN_MS / tick_ms) > 0 ? (CROSSING_LATCH_MIN_MS / tick_ms) : 1;
        uint32_t air_guard_max_ticks = (CROSS_AIR_GUARD_MS / tick_ms) > 0 ? (CROSS_AIR_GUARD_MS / tick_ms) : 1;

        float raw_sum_glob = raw_black_glob[0] + raw_black_glob[1] + raw_black_glob[2] + raw_black_glob[3];
        if (cross_cooldown_ticks_ > 0) cross_cooldown_ticks_--;

        float min_b_glob = fminf(fminf(raw_black_glob[0], raw_black_glob[1]),
                                 fminf(raw_black_glob[2], raw_black_glob[3]));
        float max_b_glob = fmaxf(fmaxf(raw_black_glob[0], raw_black_glob[1]),
                                 fmaxf(raw_black_glob[2], raw_black_glob[3]));

        bool is_air_dark = (min_b_glob >= AIR_MIN_ALL_BLACK) &&
                           ((max_b_glob - min_b_glob) <= AIR_MAX_SPREAD_RATIO) &&
                           (spread <= (AIR_MAX_SPREAD_RATIO + 0.08f) * avg_span) &&
                           (fmax < AIR_MAX_RAW_ADC);

        // Universal bright-room lift-off: ALL 4 sensors dark < 950 ADC continuously >= 480 ms
        bool is_univ_dark = (min_b_glob >= 0.72f) && (fmax < UNIVERSAL_LIFT_MAX_ADC);
        if (is_univ_dark) {
            if (univ_lift_ticks_ < UINT32_MAX) univ_lift_ticks_++;
        } else {
            univ_lift_ticks_ = 0;
        }

        if (is_air_dark) {
            air_guard_ticks_ = air_guard_max_ticks;
        } else if (air_guard_ticks_ > 0) {
            air_guard_ticks_--;
        }
        bool air_blocked = is_air_dark || (air_guard_ticks_ > 0);

        auto contrastRatioOk = [](float hi_adc, float lo_adc, float max_ratio) -> bool {
            float hi_sig = fmaxf(hi_adc - CROSSING_DARK_FLOOR_ADC, 40.0f);
            float lo_sig = fmaxf(lo_adc - CROSSING_DARK_FLOOR_ADC, 40.0f);
            return hi_sig <= max_ratio * lo_sig;
        };

        bool on_bump_crest = (fmax >= BUMP_PEAK_LO_ADC) &&
                             (fmax <= BUMP_PEAK_HI_ADC) &&
                             (fmax < 0.72f * avg_white_prev) &&
                             (spread >= 340.0f);

        bool is_crossing_staggered = false;
        bool is_crossing_raw       = false;

        if (air_blocked || suppress_crossing) {
            cross_confirm_ticks_ = 0;
            resetCrossingLatchChannels();
            if (suppress_crossing) {
                cross_cooldown_ticks_ = cooldown_ticks_max;
            }
        } else {
            for (int i = 0; i < 4; ++i) {
                bool valid_black_ch = (raw_black_glob[i] >= CROSSING_LATCH_MIN_BLACK) &&
                                      (static_cast<float>(ordered[i]) <= CROSSING_MAX_RAW_FMAX);
                if (valid_black_ch) {
                    if (cross_dark_streak_[i] < UINT32_MAX) cross_dark_streak_[i]++;
                    if (cross_dark_streak_[i] >= latch_min_ticks) {
                        bool fresh_latch = (cross_latch_ticks_[i] == 0);
                        cross_latch_ticks_[i] = latch_window_ticks;
                        if (fresh_latch || raw_black_glob[i] >= cross_latch_peak_[i]) {
                            cross_latch_peak_[i] = raw_black_glob[i];
                            cross_latch_raw_[i]  = ordered[i];
                        }
                    }
                } else {
                    cross_dark_streak_[i] = 0;
                    if (cross_latch_ticks_[i] > 0) {
                        cross_latch_ticks_[i]--;
                        if (cross_latch_ticks_[i] == 0) {
                            cross_latch_peak_[i] = 0.0f;
                            cross_latch_raw_[i]  = 4095;
                        }
                    }
                }
            }

            bool all_four_latched = cross_latch_ticks_[0] > 0 && cross_latch_ticks_[1] > 0 &&
                                    cross_latch_ticks_[2] > 0 && cross_latch_ticks_[3] > 0;
            if (all_four_latched && raw_sum_glob >= CROSSING_LATCH_CURR_SUM) {
                bool curr_raw_ok =
                    (avg_raw <= CROSSING_MAX_RAW_AVG &&
                     fmax <= (CROSSING_MAX_RAW_FMAX + CROSSING_STAGGER_RAW_MARGIN) &&
                     spread <= (CROSSING_MAX_RAW_SPREAD + CROSSING_STAGGER_RAW_MARGIN) &&
                     contrastRatioOk(fmax, fmin, CROSSING_STAGGER_CONTRAST_RATIO));

                uint16_t l_min = cross_latch_raw_[0];
                uint16_t l_max = cross_latch_raw_[0];
                uint32_t l_sum = cross_latch_raw_[0];
                for (int i = 1; i < 4; ++i) {
                    if (cross_latch_raw_[i] < l_min) l_min = cross_latch_raw_[i];
                    if (cross_latch_raw_[i] > l_max) l_max = cross_latch_raw_[i];
                    l_sum += cross_latch_raw_[i];
                }
                float latched_fmax = static_cast<float>(l_max);
                float latched_fmin = static_cast<float>(l_min);
                float latched_avg  = 0.25f * static_cast<float>(l_sum);
                bool latched_raw_ok = (latched_fmax <= CROSSING_MAX_RAW_FMAX) &&
                                      (latched_avg <= CROSSING_MAX_RAW_AVG) &&
                                      ((latched_fmax - latched_fmin) <= CROSSING_MAX_RAW_SPREAD) &&
                                      contrastRatioOk(latched_fmax, latched_fmin, CROSSING_MAX_CONTRAST_RATIO);

                if (curr_raw_ok && latched_raw_ok) {
                    float min_pk = fminf(fminf(cross_latch_peak_[0], cross_latch_peak_[1]),
                                         fminf(cross_latch_peak_[2], cross_latch_peak_[3]));
                    float max_pk = fmaxf(fmaxf(cross_latch_peak_[0], cross_latch_peak_[1]),
                                         fmaxf(cross_latch_peak_[2], cross_latch_peak_[3]));
                    float sum_pk = cross_latch_peak_[0] + cross_latch_peak_[1] + cross_latch_peak_[2] + cross_latch_peak_[3];
                    is_crossing_staggered = (min_pk >= CROSSING_LATCH_MIN_BLACK) &&
                                            (sum_pk >= CROSSING_LATCH_MIN_SUM) &&
                                            ((max_pk - min_pk) <= CROSSING_LATCH_MAX_SPREAD);
                }
            }

            bool is_raw_true_black_cross =
                (fmax <= CROSSING_MAX_RAW_FMAX &&
                 avg_raw <= CROSSING_MAX_RAW_AVG &&
                 spread <= CROSSING_MAX_RAW_SPREAD &&
                 contrastRatioOk(fmax, fmin, CROSSING_MAX_CONTRAST_RATIO));

            is_crossing_raw = is_raw_true_black_cross &&
                              (min_b_glob >= CROSSING_MIN_ALL_BLACK) &&
                              (raw_sum_glob >= CROSSING_MIN_SUM) &&
                              ((max_b_glob - min_b_glob) <= CROSSING_MAX_SPREAD_RATIO);
        }

        // Bump-immune tracking weights
        float track_b[4];
        float track_min_b = min_b_glob;
        if (on_bump_crest) {
            float bump_blend = smoothstep(0.72f, 0.50f, fmax / fmaxf(avg_white_prev, 2400.0f)) *
                               smoothstep(340.0f, 540.0f, spread);
            if (bump_blend > 0.0f) {
                track_min_b = 1.0f;
                float inv_sp = 1.0f / fmaxf(spread, 200.0f);
                for (int i = 0; i < 4; ++i) {
                    float local_b = clampf((fmax - static_cast<float>(ordered[i])) * inv_sp, 0.0f, 1.0f);
                    track_b[i] = raw_black_glob[i] * (1.0f - bump_blend) + local_b * bump_blend;
                    if (track_b[i] < track_min_b) track_min_b = track_b[i];
                }
            } else {
                for (int i = 0; i < 4; ++i) track_b[i] = raw_black_glob[i];
            }
        } else {
            for (int i = 0; i < 4; ++i) track_b[i] = raw_black_glob[i];
        }

        float smooth_keep = 1.0f - smoothstep(BG_SUBTRACT_LO, BG_SUBTRACT_HI, track_min_b);
        float bg_floor    = track_min_b * smooth_keep;
        float denom_clean = fmaxf(BLACK_SAT_CEIL - bg_floor, 0.35f) - BLACK_NOISE_FLOOR;
        float inv_clean   = 1.0f / fmaxf(denom_clean, 0.10f);
        float sum_w       = 0.0f;
        for (int i = 0; i < 4; ++i) {
            float clean = clampf((track_b[i] - bg_floor - BLACK_NOISE_FLOOR) * inv_clean, 0.0f, 1.0f);
            weights_[i] = clean;
            sum_w += clean;
        }

        uint32_t outer_lock_ticks = (OUTER_RECENT_LOCK_MS / tick_ms) > 0 ? (OUTER_RECENT_LOCK_MS / tick_ms) : 1;
        if (min_b_glob < 0.70f && (weights_[0] > 0.25f || weights_[3] > 0.25f)) {
            outer_recent_ticks_ = outer_lock_ticks;
        } else if (outer_recent_ticks_ > 0) {
            outer_recent_ticks_--;
        }

        // Lift-off check (fast dark OR universal bright-room lift-off >= 480 ms)
        if (is_air_dark) {
            if (all_dark_ticks_ < UINT32_MAX) all_dark_ticks_++;
        } else {
            all_dark_ticks_ = 0;
        }
        uint32_t dark_ms      = all_dark_ticks_ * tick_ms;
        uint32_t univ_lift_ms = univ_lift_ticks_ * tick_ms;
        if (dark_ms >= LIFTED_STOP_MS || univ_lift_ms >= UNIVERSAL_LIFT_STOP_MS) {
            cross_confirm_ticks_  = 0;
            cross_cooldown_ticks_ = 0;
            air_guard_ticks_      = 0;
            outer_recent_ticks_   = 0;
            straddle_ticks_       = 0;
            lost_ticks_           = 0;
            arena_seeded_         = false;
            early_black_locked_   = false;
            early_run_ticks_      = 0;
            early_min_black_      = 4095.0f;
            for (int i = 0; i < 4; ++i) {
                white_glare_streak_[i] = 0;
                weights_[i]            = 0.0f;
            }
            resetCrossingLatchChannels();
            LineState st;
            st.kind       = LineKind::Lifted;
            st.elapsed_ms = (dark_ms >= LIFTED_STOP_MS) ? dark_ms : univ_lift_ms;
            return st;
        }
        if (is_air_dark && dark_ms >= AIR_FAST_COAST_MS) {
            for (int i = 0; i < 4; ++i) weights_[i] = 0.0f;
            LineState st;
            st.kind       = LineKind::CenterStraddle;
            st.pos        = 0.0f;
            st.elapsed_ms = dark_ms;
            return st;
        }

        if (is_crossing_raw) {
            if (cross_confirm_ticks_ < UINT32_MAX) cross_confirm_ticks_++;
        } else {
            cross_confirm_ticks_ = 0;
        }

        bool crossing_confirmed = (cross_confirm_ticks_ >= confirm_needed) || is_crossing_staggered;
        if (crossing_confirmed) {
            straddle_ticks_ = 0;
            lost_ticks_     = 0;
            bool is_new     = false;
            if (cross_cooldown_ticks_ == 0) {
                cross_cooldown_ticks_ = cooldown_ticks_max;
                resetCrossingLatchChannels();
                is_new = true;
            }
            uint32_t cross_ms    = (cross_confirm_ticks_ > 0) ? (cross_confirm_ticks_ * tick_ms) : CROSS_CONFIRM_MS;
            bool     wings_clear = (weights_[0] < 0.25f) && (weights_[3] < 0.25f);
            LineState st;
            st.kind         = LineKind::Crossing;
            st.elapsed_ms   = cross_ms;
            st.is_new_event = is_new;
            st.wings_clear  = wings_clear;
            return st;
        }

        if (sum_w >= LINE_PRESENT_SUM) {
            straddle_ticks_ = 0;
            lost_ticks_     = 0;
            float pos = computePos(weights_, last_valid_pos_);
            line_width_ema_ += width_ema_alpha_ * (sum_w - line_width_ema_);
            last_valid_pos_ = pos;
            if (pos > 0.20f)       last_side_ = 1.0f;
            else if (pos < -0.20f) last_side_ = -1.0f;

            LineState st;
            st.kind     = LineKind::Tracking;
            st.pos      = pos;
            st.strength = sum_w;
            return st;
        }

        if (outer_recent_ticks_ == 0 && fabsf(last_valid_pos_) < STRADDLE_POS_LIMIT &&
            fabsf(vel_hint) < STRADDLE_VEL_LIMIT && straddle_ticks_ * tick_ms < MAX_STRADDLE_MS) {
            if (straddle_ticks_ < UINT32_MAX) straddle_ticks_++;
            LineState st;
            st.kind       = LineKind::CenterStraddle;
            st.pos        = last_valid_pos_ * 0.65f;
            st.elapsed_ms = straddle_ticks_ * tick_ms;
            return st;
        }

        if (lost_ticks_ < UINT32_MAX) lost_ticks_++;
        float dir;
        if (outer_recent_ticks_ > 0 || fabsf(last_valid_pos_) >= STRADDLE_POS_LIMIT) {
            dir = (last_valid_pos_ >= 0.0f) ? 1.0f : -1.0f;
        } else if (fabsf(vel_hint) > 0.30f) {
            dir = (vel_hint >= 0.0f) ? 1.0f : -1.0f;
        } else {
            dir = last_side_;
        }

        LineState st;
        st.kind       = LineKind::Lost;
        st.dir        = dir;
        st.elapsed_ms = lost_ticks_ * tick_ms;
        return st;
    }

    const float*    weights() const { return weights_; }
    const uint16_t* lastRaw() const { return last_raw_; }

private:
    void resetCrossingLatchChannels() {
        for (int i = 0; i < 4; ++i) {
            cross_dark_streak_[i] = 0;
            cross_latch_ticks_[i] = 0;
            cross_latch_peak_[i]  = 0.0f;
            cross_latch_raw_[i]   = 4095;
        }
    }

    static void orderChannels(const uint16_t raw_gpio[4], uint16_t out[4]) {
        if (MIRROR_SENSORS_LR) {
            out[0] = raw_gpio[3];
            out[1] = raw_gpio[2];
            out[2] = raw_gpio[1];
            out[3] = raw_gpio[0];
        } else {
            for (int i = 0; i < 4; ++i) out[i] = raw_gpio[i];
        }
    }

    float    cal_white_up_alpha_;
    float    cal_white_trim_alpha_;
    float    cal_black_dn_alpha_;
    float    width_ema_alpha_;
    float    white_ref_[4];
    float    black_ref_[4];
    uint32_t white_glare_streak_[4];
    bool     arena_seeded_;
    uint32_t early_run_ticks_;
    float    early_min_black_;
    bool     early_black_locked_;
    float    weights_[4];
    float    raw_black_glob_[4];
    uint16_t last_raw_[4];
    float    last_valid_pos_;
    float    last_side_;
    float    line_width_ema_;
    uint32_t all_dark_ticks_;
    uint32_t univ_lift_ticks_;
    uint32_t air_guard_ticks_;
    uint32_t cross_confirm_ticks_;
    uint32_t cross_cooldown_ticks_;
    uint32_t cross_dark_streak_[4];
    uint32_t cross_latch_ticks_[4];
    float    cross_latch_peak_[4];
    uint16_t cross_latch_raw_[4];
    uint32_t outer_recent_ticks_;
    uint32_t straddle_ticks_;
    uint32_t lost_ticks_;
};

// ============================================================================
// 2ND-ORDER DISCRETE ESO LADRC CONTROLLER (ANTI-SLALOM OPTIMIZED)
// ============================================================================

struct LadrcOutput {
    float steer_pwm;
    float e_f;
    float de_f;
    float z3_pwm;
};

class LadrcController {
public:
    explicit LadrcController(const TuningProfile& profile) : profile_(profile) {
        computeEsoGains(profile.wo, l1_lo_, l2_lo_, l3_lo_);
        computeEsoGains(profile.wo * ESO_VB_WO_BOOST, l1_hi_, l2_hi_, l3_hi_);
        z3_leak_norm_        = decayFrom500Hz(LADRC_Z3_LEAK_NORM_500);
        z3_leak_sat_         = decayFrom500Hz(LADRC_Z3_LEAK_SAT_500);
        reversal_flush_gain_ = decayFrom500Hz(LADRC_Z3_REVERSAL_FLUSH_500);
        hold_z1_alpha_       = alphaFrom500Hz(0.25f);
        hold_z2_decay_       = decayFrom500Hz(0.80f);
        hold_z3_cross_decay_ = decayFrom500Hz(0.90f);
        hold_z3_str_decay_   = decayFrom500Hz(0.96f);
        lost_z1_alpha_       = alphaFrom500Hz(0.12f);
        lost_z2_decay_       = decayFrom500Hz(0.85f);
        lost_z3_decay_       = decayFrom500Hz(0.88f);
        pos_lpf_alpha_       = DT_SEC / (LADRC_POS_LPF_TAU_S + DT_SEC);
        true_d_alpha_        = DT_SEC / (LADRC_TRUE_D_TAU_S + DT_SEC);
        reset();
    }

    void reset() {
        z1_ = 0.0f;
        z2_ = 0.0f;
        z3_ = 0.0f;
        pf_ = 0.0f;
        pf_prev_ = 0.0f;
        df_ = 0.0f;
        u_cmd_ = 0.0f;
        u_applied_ = 0.0f;
        saturated_dir_ = 0.0f;
        b0_eff_last_ = profile_.b0;
        open_loop_override_ = false;
    }

    void resetToPos(float pos) {
        z1_ = pos;
        z2_ = 0.0f;
        z3_ = 0.0f;
        pf_ = pos;
        pf_prev_ = pos;
        df_ = 0.0f;
        u_cmd_ = 0.0f;
        u_applied_ = 0.0f;
        saturated_dir_ = 0.0f;
        b0_eff_last_ = profile_.b0;
        open_loop_override_ = false;
    }

    void feedbackAppliedSteer(float applied_steer_pwm) {
        u_applied_ = applied_steer_pwm;
        if (open_loop_override_) {
            u_cmd_ = applied_steer_pwm;
            saturated_dir_ = 0.0f;
            open_loop_override_ = false;
            return;
        }
        float sat_err = u_cmd_ - applied_steer_pwm;
        if (sat_err > 5.0f)       saturated_dir_ = 1.0f;
        else if (sat_err < -5.0f) saturated_dir_ = -1.0f;
        else                      saturated_dir_ = 0.0f;
    }

    LadrcOutput step(float e_meas, float est_forward_speed) {
        float h = DT_SEC;
        float b0_eff = effectiveB0(est_forward_speed);
        b0_eff_last_ = b0_eff;

        // Clean model-free filtered velocity df_ (never corrupted by -b0*u!)
        pf_ += pos_lpf_alpha_ * (e_meas - pf_);
        float raw_d = (pf_ - pf_prev_) / h;
        pf_prev_ = pf_;
        df_ += true_d_alpha_ * (raw_d - df_);

        float acc  = z3_ - b0_eff * u_applied_;
        float z1_p = z1_ + h * z2_ + 0.5f * h * h * acc;
        float z2_p = z2_ + h * acc;
        float z3_p = z3_;

        float e_o = e_meas - z1_p;

        float l1 = l1_lo_;
        float l2 = l2_lo_;
        float l3 = l3_lo_;
        if (ENABLE_VARIABLE_BW_NL_ADRC) {
            float bw_t = smoothstep(0.10f, 0.42f, fabsf(e_o));
            l1 += bw_t * (l1_hi_ - l1_lo_);
            l2 += bw_t * (l2_hi_ - l2_lo_);
            l3 += bw_t * (l3_hi_ - l3_lo_);
        }

        z1_ = z1_p + l1 * e_o;
        z2_ = clampf(z2_p + l2 * e_o, -45.0f, 45.0f);

        // Full natural ESO curvature tracking (never starved during sustained curves!)
        float dz3 = l3 * e_o;
        // NOTE: the ESO is fed the REAL applied (saturated) steer u_applied_, so it is already windup-free.
        // The old "freeze z3 while saturated" blocked z3 from reaching the true curvature whenever the inner
        // wheel hit 0 (19-35% of curve time) -> blackbox: applied steer = z3 + 20..29 PWM, ESO z2 biased
        // +/-3.5 pos/s, robot parked on the outer wing (|pos| 0.3) and D fought P = inner-wheel pumping.
        if (!LADRC_ESO_SAT_FREEZE || saturated_dir_ * dz3 <= 0.0f) {
            z3_ = z3_p * z3_leak_norm_ + dz3;
        } else {
            z3_ = z3_p * z3_leak_sat_;
        }

        float z3_lim = b0_eff * profile_.max_z3_pwm;
        z3_ = clampf(z3_, -z3_lim, z3_lim);
        if (z1_ * z3_ < 0.0f && fabsf(z1_) > 0.28f) {
            float flush_w = smoothstep(0.28f, 0.70f, fabsf(z1_));
            z3_ *= (1.0f - flush_w * (1.0f - reversal_flush_gain_));
        }

        return computeLsef(b0_eff);
    }

    LadrcOutput stepHoldDisturbance(float e_target, float est_forward_speed, bool is_straddle) {
        float b0_eff = effectiveB0(est_forward_speed);
        b0_eff_last_ = b0_eff;
        z1_ += hold_z1_alpha_ * (e_target - z1_);
        pf_ = z1_;
        pf_prev_ = z1_;
        z2_ *= hold_z2_decay_;
        df_ *= hold_z2_decay_;
        z3_ *= is_straddle ? hold_z3_str_decay_ : hold_z3_cross_decay_;
        return computeLsef(b0_eff);
    }

    void coastDuringLost(float lost_dir) {
        z1_ += lost_z1_alpha_ * (lost_dir * 1.30f - z1_);
        pf_ = z1_;
        pf_prev_ = z1_;
        z2_ *= lost_z2_decay_;
        df_ *= lost_z2_decay_;
        z3_ *= lost_z3_decay_;
        u_cmd_ = 0.0f;
        saturated_dir_ = 0.0f;
        open_loop_override_ = true;
    }

    void notifyOpenLoopOverride() {
        u_cmd_ = 0.0f;
        saturated_dir_ = 0.0f;
        open_loop_override_ = true;
    }

    float velocityHint() const { return (1.0f - LADRC_D_BLEND) * z2_ + LADRC_D_BLEND * df_; }
    float z3PwmEst() const { return z3_ / fmaxf(b0_eff_last_, 0.1f); }

private:
    static void computeEsoGains(float wo, float& l1, float& l2, float& l3) {
        float beta = expf(-wo * DT_SEC);
        float q    = 1.0f - beta;
        l1 = 1.0f - beta * beta * beta;
        l2 = (1.5f / DT_SEC) * q * q * (1.0f + beta);
        l3 = (1.0f / (DT_SEC * DT_SEC)) * q * q * q;
    }

    float effectiveB0(float est_forward_speed) const {
        float v_norm = clampf(est_forward_speed / PWM_MAX, 0.40f, 1.0f);
        return profile_.b0 * (0.72f + 0.28f * v_norm);
    }

    LadrcOutput computeLsef(float b0_eff) {
        float abs_e = fabsf(z1_);

        // Smooth Partial-Smith velocity blend: 65% ESO z2 (motor-lag lead) + 35% 22ms-LPF true velocity df_
        float d_vel  = (1.0f - LADRC_D_BLEND) * z2_ + LADRC_D_BLEND * df_;
        float abs_de = fabsf(d_vel);

        // Gentle apex hugging inside sustained curves
        float curv_est      = z3_ / b0_eff;
        float apex_mag      = APEX_BIAS_MAX * smoothstep(42.0f, 84.0f, fabsf(curv_est));
        float curv_sign     = (curv_est >= 0.0f) ? 1.0f : -1.0f;
        float inside_margin = -curv_sign * z1_;
        float inside_guard  = 1.0f - smoothstep(0.18f, 0.36f, inside_margin);
        float z1_ctrl       = z1_ + curv_sign * apex_mag * inside_guard;

        float entering_curve = (z1_ * d_vel > 0.0f)
            ? smoothstep(0.45f, 0.95f, abs_e) * smoothstep(1.5f, 7.0f, abs_de)
            : 0.0f;

        float wing_excess = fmaxf(abs_e - 0.50f, 0.0f);
        float wc_mult     = 1.0f + profile_.wing_boost_slope * wing_excess
                          + profile_.curve_entry_boost * entering_curve;
        float wc_eff      = profile_.wc * fminf(wc_mult, 1.50f);

        // Gate straight-line deadband OFF inside curves (|z3| > 25) so P/D NEVER drops out when crossing pos=0!
        float in_curve = smoothstep(25.0f, 60.0f, fabsf(curv_est));
        float straight = (1.0f - smoothstep(0.05f, 0.16f, abs_e)) * (1.0f - in_curve);
        float g_e      = (LADRC_E_DEADBAND > 0.0f)
                       ? smoothstep(0.5f * LADRC_E_DEADBAND, 1.5f * LADRC_E_DEADBAND, abs_e) : 1.0f;
        float g_de     = (LADRC_DE_DEADBAND > 0.0f)
                       ? smoothstep(0.5f * LADRC_DE_DEADBAND, 1.5f * LADRC_DE_DEADBAND, abs_de) : 1.0f;
        float z1_use   = z1_ctrl * (1.0f - straight * (1.0f - g_e));
        float z2_use   = d_vel * (1.0f - straight * (1.0f - g_de));
        z2_use         = clampf(z2_use, -LADRC_Z2_LSEF_CLAMP, LADRC_Z2_LSEF_CLAMP);

        float zeta_eff = profile_.zeta;
        if (z1_ * d_vel < 0.0f) {
            float wing_fade = 1.0f - LADRC_WING_FADE_MAX * smoothstep(0.50f, 0.78f, abs_e);
            float ret_w     = smoothstep(LADRC_RETURN_MIN_VEL, LADRC_RETURN_FULL_VEL, abs_de);
            float ret_scale = LADRC_RETURN_ZETA_SCALE * wing_fade;
            zeta_eff = profile_.zeta * (1.0f - ret_w * (1.0f - ret_scale));
        }
        float u0        = wc_eff * wc_eff * z1_use + 2.0f * zeta_eff * wc_eff * z2_use;
        float u_raw     = (u0 + z3_) / b0_eff;
        u_cmd_          = u_raw;
        float steer_pwm = clampf(u_raw, -profile_.max_steer_pwm, profile_.max_steer_pwm);

        return {steer_pwm, z1_, d_vel, z3_ / b0_eff};
    }

    float z1_, z2_, z3_;
    float pf_, pf_prev_, df_;
    float pos_lpf_alpha_, true_d_alpha_;
    float u_cmd_, u_applied_, saturated_dir_;
    float b0_eff_last_;
    float l1_lo_, l2_lo_, l3_lo_;
    float l1_hi_, l2_hi_, l3_hi_;
    float z3_leak_norm_, z3_leak_sat_, reversal_flush_gain_;
    float hold_z1_alpha_, hold_z2_decay_, hold_z3_cross_decay_, hold_z3_str_decay_;
    float lost_z1_alpha_, lost_z2_decay_, lost_z3_decay_;
    bool  open_loop_override_ = false;
    TuningProfile profile_;
};

// ============================================================================
// MOTION PLANNER (Velocity & Zero-Overshoot Loop 2 Shortcut State Machine)
// ============================================================================

struct DriveCommand {
    float    base_speed;
    float    steer_cmd;
    float    max_reverse_pwm;
    bool     instant_snap;
    float    anti_plug_th;
    bool     safety_stopped;
    uint32_t force_dyn_brake_l; // Direct H-H brake duty on Left wheel (0 = disabled)
    uint32_t force_dyn_brake_r; // Direct H-H brake duty on Right wheel (0 = disabled)
    bool     allow_wing_dyn_brake = false; // True ONLY when pushed onto outer wing (|pos|>0.58)
};

class MotionPlanner {
public:
    explicit MotionPlanner(const TuningProfile& profile) : profile_(profile) {
        lpf_track_alpha_   = alphaFrom500Hz(0.25f);
        lpf_cross_alpha_   = alphaFrom500Hz(0.28f);
        recovery_ramp_step_ = 0.24f * (DT_SEC * 500.0f);
        reset();
    }

    void reset() {
        base_speed_lpf_    = profile_.v_curve_min;
        recovery_ramp_     = 0.0f;
        cross_count_       = 0;
        cross_mode_        = CrossMode::None;
        cross_dir_sign_    = 1;
        cross_ticks_       = 0;
        cross_white_ticks_ = 0;
        loop1_left_ms_     = 0;
        post_x2_ms_        = 0;
        post_x2_active_    = false;
    }

    size_t crossCount() const { return cross_count_; }

    bool isInShortcut() const {
        return cross_mode_ == CrossMode::ShortcutLeave ||
               cross_mode_ == CrossMode::ShortcutAcquire ||
               cross_mode_ == CrossMode::ShortcutBrake;
    }

    bool isStraightLock() const {
        return cross_mode_ == CrossMode::StraightLock;
    }

    bool isCrossingActive() const {
        return cross_mode_ != CrossMode::None;
    }

    DriveCommand compute(
        const LineState& line_state,
        const float sensor_weights[4],
        LadrcController& ctrl,
        float est_forward_speed
    ) {
        uint32_t tick_ms = 1000 / LOOP_FREQ_HZ;
        if (tick_ms < 1) tick_ms = 1;
        uint32_t leave_white_needed = (SHORTCUT_LEAVE_WHITE_MS / tick_ms) > 0
                                      ? (SHORTCUT_LEAVE_WHITE_MS / tick_ms) : 1;

        if (line_state.kind == LineKind::Lifted) {
            reset();
            ctrl.reset();
            return {0.0f, 0.0f, 0.0f, false, ANTI_PLUG_OMEGA_TH, true, 0, 0};
        }

        // Accumulate Loop 1 CCW & post-X#2 corridor evidence
        if (cross_mode_ == CrossMode::None) {
            if (cross_count_ == 1 && line_state.kind == LineKind::Tracking &&
                (line_state.pos < -0.15f || ctrl.z3PwmEst() < -35.0f)) {
                loop1_left_ms_ += tick_ms;
            }
            if (post_x2_active_) {
                post_x2_ms_ += tick_ms;
            }
        }

        if (cross_mode_ == CrossMode::None &&
            line_state.kind == LineKind::Crossing &&
            line_state.is_new_event) {
            size_t idx = cross_count_;
            cross_count_++;
            CrossingAction action = (idx < 6) ? CROSSING_PLAN[idx] : CrossingAction::Straight;

            // Multi-evidence safety gate for Loop 2 shortcut: guarantees ZERO illegal Loop 1 shortcut!
            if (ENABLE_LOOP2_SAFETY_GATE && action != CrossingAction::Straight) {
                bool loop1_ok = (loop1_left_ms_ >= GATE_LOOP1_MIN_LEFT_MS);
                bool time_ok  = (post_x2_active_ && post_x2_ms_ >= GATE_POST_X2_MIN_MS);
                if (!loop1_ok || !time_ok) {
                    action = CrossingAction::Straight;
                }
            }

            ctrl.reset();
            recovery_ramp_     = 0.0f;
            cross_ticks_       = 0;
            cross_white_ticks_ = 0;
            if (action == CrossingAction::Straight) {
                cross_mode_ = CrossMode::StraightLock;
            } else if (action == CrossingAction::ShortcutRight) {
                cross_mode_     = CrossMode::ShortcutLeave;
                cross_dir_sign_ = 1;
            } else {
                cross_mode_     = CrossMode::ShortcutLeave;
                cross_dir_sign_ = -1;
            }
        }

        switch (cross_mode_) {
            case CrossMode::StraightLock: {
                cross_ticks_++;
                uint32_t elapsed = cross_ticks_ * tick_ms;
                bool wings_clear    = (sensor_weights[0] < 0.25f) && (sensor_weights[3] < 0.25f);
                bool still_crossing = (line_state.kind == LineKind::Crossing);
                if ((elapsed >= 20 && !still_crossing && wings_clear) || elapsed >= MAX_CROSS_LOCK_MS) {
                    cross_mode_ = CrossMode::None;
                    if (cross_count_ == 2) {
                        post_x2_active_ = true;
                        post_x2_ms_     = 0;
                    }
                } else {
                    ctrl.notifyOpenLoopOverride();
                    base_speed_lpf_ += lpf_cross_alpha_ * (profile_.v_crossing - base_speed_lpf_);
                    return {base_speed_lpf_, 0.0f, 0.0f, false, ANTI_PLUG_OMEGA_TH, false, 0, 0};
                }
                break;
            }

            case CrossMode::ShortcutLeave: {
                cross_ticks_++;
                uint32_t elapsed = cross_ticks_ * tick_ms;
                bool old_line_cleared = (cross_dir_sign_ > 0)
                    ? (sensor_weights[0] < 0.25f && sensor_weights[1] < 0.25f && sensor_weights[2] < 0.25f)
                    : (sensor_weights[1] < 0.25f && sensor_weights[2] < 0.25f && sensor_weights[3] < 0.25f);

                if (elapsed >= SHORTCUT_LEAVE_MIN_MS && old_line_cleared) {
                    cross_white_ticks_++;
                } else {
                    cross_white_ticks_ = 0;
                }

                if (cross_white_ticks_ >= leave_white_needed || elapsed >= SHORTCUT_LEAVE_MAX_MS) {
                    cross_mode_  = CrossMode::ShortcutAcquire;
                    cross_ticks_ = 0;
                }

                ctrl.notifyOpenLoopOverride();
                float outer     = (elapsed < SHORTCUT_BRAKE_MS) ? SHORTCUT_BRAKE_OUTER_PWM : SHORTCUT_OUTER_PWM;
                float inner_rev = (elapsed < SHORTCUT_BRAKE_MS) ? 0.0f : SHORTCUT_INNER_REV_PWM;
                float plug_th   = (elapsed < SHORTCUT_BRAKE_MS) ? ANTI_PLUG_OMEGA_TH : SHORTCUT_ANTI_PLUG_TH;
                float base      = 0.5f * (outer - inner_rev);
                float steer     = static_cast<float>(cross_dir_sign_) * 0.5f * (outer + inner_rev);
                base_speed_lpf_ = base;
                return {base, steer, inner_rev, true, plug_th, false, 0, 0};
            }

            case CrossMode::ShortcutAcquire: {
                cross_ticks_++;
                uint32_t elapsed = cross_ticks_ * tick_ms;
                // Trigger cleanly on monotonic rising edge of leading inner sensor (S3 for right turn)
                // or far inner sensor (S2) without waiting for outer sensor to clear.
                float lead_inner_w = (cross_dir_sign_ > 0) ? sensor_weights[2] : sensor_weights[1];
                float far_inner_w  = (cross_dir_sign_ > 0) ? sensor_weights[1] : sensor_weights[2];
                bool  branch_hit   = (lead_inner_w >= SHORTCUT_ACQUIRE_LEAD_TH) ||
                                     (far_inner_w >= SHORTCUT_ACQUIRE_FAR_TH);

                ctrl.notifyOpenLoopOverride();
                if (branch_hit || elapsed >= SHORTCUT_ACQUIRE_MAX_MS) {
                    cross_mode_  = CrossMode::ShortcutBrake;
                    cross_ticks_ = 0;
                    uint32_t brk_l = (cross_dir_sign_ > 0) ? SHORTCUT_DYN_BRAKE_OUTER_DUTY : 0;
                    uint32_t brk_r = (cross_dir_sign_ > 0) ? 0 : SHORTCUT_DYN_BRAKE_OUTER_DUTY;
                    float base     = 0.5f * SHORTCUT_COUNTER_BRAKE_PWM;
                    float steer    = -static_cast<float>(cross_dir_sign_) * 0.5f * SHORTCUT_COUNTER_BRAKE_PWM;
                    base_speed_lpf_ = base;
                    return {base, steer, 0.0f, true, SHORTCUT_BRAKE_ANTI_PLUG_TH, false, brk_l, brk_r};
                } else {
                    float base  = 0.5f * (SHORTCUT_OUTER_PWM - SHORTCUT_INNER_REV_PWM);
                    float steer = static_cast<float>(cross_dir_sign_) * 0.5f *
                                  (SHORTCUT_OUTER_PWM + SHORTCUT_INNER_REV_PWM);
                    base_speed_lpf_ = base;
                    return {base, steer, SHORTCUT_INNER_REV_PWM, true, SHORTCUT_ANTI_PLUG_TH, false, 0, 0};
                }
            }

            case CrossMode::ShortcutBrake: {
                cross_ticks_++;
                uint32_t elapsed = cross_ticks_ * tick_ms;
                bool centered = (sensor_weights[1] >= 0.30f && sensor_weights[2] >= 0.30f) ||
                                ((cross_dir_sign_ > 0) ? (sensor_weights[1] >= 0.40f) : (sensor_weights[2] >= 0.40f));

                if ((elapsed >= SHORTCUT_COUNTER_BRAKE_MIN_MS && centered) ||
                    elapsed >= SHORTCUT_COUNTER_BRAKE_MAX_MS) {
                    cross_mode_ = CrossMode::None;
                    float sum_w = sensor_weights[0] + sensor_weights[1] + sensor_weights[2] + sensor_weights[3];
                    float pos   = (sum_w >= LINE_PRESENT_SUM) ? SensorProcessor::computePos(sensor_weights, 0.0f) : 0.0f;
                    ctrl.resetToPos(pos);
                    base_speed_lpf_ = profile_.v_curve_min;
                } else {
                    ctrl.notifyOpenLoopOverride();
                    uint32_t brk_l = (cross_dir_sign_ > 0) ? SHORTCUT_DYN_BRAKE_OUTER_DUTY : 0;
                    uint32_t brk_r = (cross_dir_sign_ > 0) ? 0 : SHORTCUT_DYN_BRAKE_OUTER_DUTY;
                    float base     = 0.5f * SHORTCUT_COUNTER_BRAKE_PWM;
                    float steer    = -static_cast<float>(cross_dir_sign_) * 0.5f * SHORTCUT_COUNTER_BRAKE_PWM;
                    base_speed_lpf_ = base;
                    return {base, steer, 0.0f, true, SHORTCUT_BRAKE_ANTI_PLUG_TH, false, brk_l, brk_r};
                }
                break;
            }

            case CrossMode::None:
                break;
        }

        switch (line_state.kind) {
            case LineKind::Tracking: {
                recovery_ramp_ = 0.0f;
                LadrcOutput out = ctrl.step(line_state.pos, est_forward_speed);
                float curve_frac  = smoothstep(0.62f, 1.18f, fabsf(out.e_f));
                float target_base = profile_.v_max - (profile_.v_max - profile_.v_curve_min) * curve_frac;
                base_speed_lpf_ += lpf_track_alpha_ * (target_base - base_speed_lpf_);
                bool wing_brk = (fabsf(line_state.pos) > DYN_BRAKE_WING_POS_TH);
                return {base_speed_lpf_, out.steer_pwm, profile_.max_reverse_tracking, false, ANTI_PLUG_OMEGA_TH, false, 0, 0, wing_brk};
            }

            case LineKind::Crossing: {
                recovery_ramp_ = 0.0f;
                LadrcOutput out = ctrl.stepHoldDisturbance(0.0f, est_forward_speed, false);
                ctrl.notifyOpenLoopOverride();
                base_speed_lpf_ += lpf_cross_alpha_ * (profile_.v_crossing - base_speed_lpf_);
                return {base_speed_lpf_, clampf(out.steer_pwm * 0.15f, -22.0f, 22.0f), 0.0f, false, ANTI_PLUG_OMEGA_TH, false, 0, 0};
            }

            case LineKind::CenterStraddle: {
                recovery_ramp_ = 0.0f;
                LadrcOutput out = ctrl.stepHoldDisturbance(line_state.pos, est_forward_speed, true);
                ctrl.notifyOpenLoopOverride();
                base_speed_lpf_ += lpf_cross_alpha_ * (profile_.v_straddle - base_speed_lpf_);
                return {base_speed_lpf_, clampf(out.steer_pwm, -80.0f, 80.0f), 0.0f, false, ANTI_PLUG_OMEGA_TH, false, 0, 0};
            }

            case LineKind::Lost: {
                if (line_state.elapsed_ms >= LOST_SAFETY_STOP_MS) {
                    base_speed_lpf_ = 0.0f;
                    recovery_ramp_  = 0.0f;
                    return {0.0f, 0.0f, 0.0f, false, ANTI_PLUG_OMEGA_TH, true, 0, 0};
                }
                ctrl.coastDuringLost(line_state.dir);
                recovery_ramp_ = fminf(recovery_ramp_ + recovery_ramp_step_, 1.0f);
                float outer = profile_.v_curve_min +
                              recovery_ramp_ * (profile_.recovery_outer_pwm - profile_.v_curve_min);
                float inner = (line_state.elapsed_ms < 24)
                    ? 0.0f
                    : fminf(static_cast<float>(line_state.elapsed_ms - 24) / 36.0f, 1.0f) *
                          profile_.recovery_inner_pwm;
                float base  = 0.5f * (outer + inner);
                float steer = line_state.dir * 0.5f * (outer - inner);
                base_speed_lpf_ = profile_.v_curve_min;
                return {base, steer, fabsf(profile_.recovery_inner_pwm), false, LOST_ANTI_PLUG_TH, false, 0, 0};
            }

            case LineKind::Lifted:
                return {0.0f, 0.0f, 0.0f, false, ANTI_PLUG_OMEGA_TH, true, 0, 0};
        }

        return {0.0f, 0.0f, 0.0f, false, ANTI_PLUG_OMEGA_TH, true, 0, 0};
    }

private:
    enum class CrossMode : uint8_t {
        None,
        StraightLock,
        ShortcutLeave,
        ShortcutAcquire,
        ShortcutBrake,
    };

    TuningProfile profile_;
    float         lpf_track_alpha_;
    float         lpf_cross_alpha_;
    float         recovery_ramp_step_;
    float         base_speed_lpf_;
    float         recovery_ramp_;
    size_t        cross_count_;
    CrossMode     cross_mode_;
    int8_t        cross_dir_sign_;
    uint32_t      cross_ticks_;
    uint32_t      cross_white_ticks_;
    uint32_t      loop1_left_ms_;
    uint32_t      post_x2_ms_;
    bool          post_x2_active_;
};

// ============================================================================
// MOTOR POWER CONTROLLER (Fast-Decay 2000Hz + Selective Dynamic Brake + 4xAA Shield)
// ============================================================================

struct AppliedDrive {
    float left_pwm;
    float right_pwm;
    float applied_steer;
    float est_forward_speed;
    bool  current_limited;
};

class MotorPowerController {
public:
    MotorPowerController()
        : applied_base_(0.0f),
          omega_hat_l_(0.0f),
          omega_hat_r_(0.0f),
          run_ticks_(0),
          ledc_attached_(false) {}

    void begin() {
        ledcAttach(PIN_L_A, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttach(PIN_L_B, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttach(PIN_R_A, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttach(PIN_R_B, PWM_FREQ_HZ, PWM_RES_BITS);
        ledc_attached_ = true;
        coastStop();
    }

    void reset() {
        run_ticks_    = 0;
        applied_base_ = 0.0f;
        omega_hat_l_  = 0.0f;
        omega_hat_r_  = 0.0f;
        coastStop();
    }

    void coastStop() {
        if (ledc_attached_) {
            ledcWrite(PIN_L_A, 0);
            ledcWrite(PIN_L_B, 0);
            ledcWrite(PIN_R_A, 0);
            ledcWrite(PIN_R_B, 0);
        }
        applied_base_ = 0.0f;
        float alpha_c = DT_SEC / (MOTOR_TAU_COAST_S + DT_SEC);
        omega_hat_l_ += alpha_c * (0.0f - omega_hat_l_);
        omega_hat_r_ += alpha_c * (0.0f - omega_hat_r_);
    }

    AppliedDrive apply(const DriveCommand& cmd) {
        uint32_t soft_ticks = (SOFT_START_MS * LOOP_FREQ_HZ) / 1000;
        if (soft_ticks < 1) soft_ticks = 1;
        if (run_ticks_ < UINT32_MAX) run_ticks_++;

        float soft_scale = 1.0f;
        if (run_ticks_ < soft_ticks) {
            float t = static_cast<float>(run_ticks_) / static_cast<float>(soft_ticks);
            soft_scale = t * t * (3.0f - 2.0f * t);
        }

        float target_base = clampf(cmd.base_speed * soft_scale, -PWM_MAX, PWM_MAX);
        float steer       = clampf(cmd.steer_cmd * soft_scale, -PWM_MAX, PWM_MAX);

        float base;
        if (cmd.instant_snap) {
            base = target_base;
        } else {
            float max_base_up = COMMON_ACCEL_PWM_PER_SEC * DT_SEC;
            float max_base_dn = COMMON_BRAKE_PWM_PER_SEC * DT_SEC;
            float base_diff   = target_base - applied_base_;
            float base_step   = (base_diff > 0.0f) ? fminf(base_diff, max_base_up) : fmaxf(base_diff, -max_base_dn);
            base = applied_base_ + base_step;
        }
        applied_base_ = base;

        float max_w   = ACTIVE_PROFILE.max_wheel_pwm;
        float min_pwm = -cmd.max_reverse_pwm;
        float l = base + steer;
        float r = base - steer;
        if (l > max_w) {
            float over = l - max_w;
            l = max_w;
            r -= over;
        } else if (r > max_w) {
            float over = r - max_w;
            r = max_w;
            l -= over;
        }
        l = clampf(l, min_pwm, max_w);
        r = clampf(r, min_pwm, max_w);

        float sum_abs = fabsf(l) + fabsf(r);
        if (sum_abs > MAX_TOTAL_PWM) {
            float scale = MAX_TOTAL_PWM / sum_abs;
            l *= scale;
            r *= scale;
        }

        l = antiPlugGuard(l, omega_hat_l_, cmd.anti_plug_th);
        r = antiPlugGuard(r, omega_hat_r_, cmd.anti_plug_th);

        float current_budget = cmd.instant_snap ? SHORTCUT_CURRENT_BUDGET : BATTERY_CURRENT_BUDGET;
        float draw_l         = (cmd.force_dyn_brake_l > 0) ? 0.0f : batteryDraw(l, omega_hat_l_);
        float draw_r         = (cmd.force_dyn_brake_r > 0) ? 0.0f : batteryDraw(r, omega_hat_r_);
        float total_draw     = draw_l + draw_r;
        bool current_limited = (total_draw > current_budget);
        if (current_limited) {
            if (ENABLE_STEER_PRIORITY_SHIELD) {
                float base_cur  = 0.5f * (l + r);
                float steer_cur = 0.5f * (l - r);
                float base_lo   = fmaxf(0.0f, min_pwm + fabsf(steer_cur));
                if (base_lo < base_cur) {
                    float l_lo    = clampf(base_lo + steer_cur, min_pwm, max_w);
                    float r_lo    = clampf(base_lo - steer_cur, min_pwm, max_w);
                    float draw_lo = batteryDraw(l_lo, omega_hat_l_) + batteryDraw(r_lo, omega_hat_r_);
                    if (draw_lo <= current_budget) {
                        float lo = base_lo;
                        float hi = base_cur;
                        for (int it = 0; it < 5; ++it) {
                            float mid = 0.5f * (lo + hi);
                            float lm  = clampf(mid + steer_cur, min_pwm, max_w);
                            float rm  = clampf(mid - steer_cur, min_pwm, max_w);
                            float dm  = batteryDraw(lm, omega_hat_l_) + batteryDraw(rm, omega_hat_r_);
                            if (dm <= current_budget) lo = mid;
                            else                      hi = mid;
                        }
                        l = clampf(lo + steer_cur, min_pwm, max_w);
                        r = clampf(lo - steer_cur, min_pwm, max_w);
                    } else {
                        l = l_lo;
                        r = r_lo;
                        float dl = batteryDraw(l, omega_hat_l_);
                        float dr = batteryDraw(r, omega_hat_r_);
                        float td = dl + dr;
                        if (td > current_budget && td > 1e-3f) {
                            float sc = current_budget / td;
                            if (dl > 0.0f) l = scaleMotorDraw(l, omega_hat_l_, dl * sc);
                            if (dr > 0.0f) r = scaleMotorDraw(r, omega_hat_r_, dr * sc);
                            l = clampf(l, min_pwm, max_w);
                            r = clampf(r, min_pwm, max_w);
                        }
                    }
                } else {
                    float scale = current_budget / total_draw;
                    if (draw_l > 0.0f) l = scaleMotorDraw(l, omega_hat_l_, draw_l * scale);
                    if (draw_r > 0.0f) r = scaleMotorDraw(r, omega_hat_r_, draw_r * scale);
                    l = clampf(l, min_pwm, max_w);
                    r = clampf(r, min_pwm, max_w);
                }
            } else {
                float scale = current_budget / total_draw;
                if (draw_l > 0.0f) l = scaleMotorDraw(l, omega_hat_l_, draw_l * scale);
                if (draw_r > 0.0f) r = scaleMotorDraw(r, omega_hat_r_, draw_r * scale);
                l = clampf(l, min_pwm, max_w);
                r = clampf(r, min_pwm, max_w);
            }
        }

        // Wing-Only Emergency Dynamic Braking (A=d, B=d -> 0 mA battery draw; NEVER touches mid-curve tracking!)
        float    brake_frac_l = computeDynBrakeFrac(l, omega_hat_l_, cmd.allow_wing_dyn_brake);
        float    brake_frac_r = computeDynBrakeFrac(r, omega_hat_r_, cmd.allow_wing_dyn_brake);
        uint32_t dyn_duty_l   = (cmd.force_dyn_brake_l > 0)
                                ? cmd.force_dyn_brake_l
                                : static_cast<uint32_t>(brake_frac_l * 255.0f + 0.5f);
        uint32_t dyn_duty_r   = (cmd.force_dyn_brake_r > 0)
                                ? cmd.force_dyn_brake_r
                                : static_cast<uint32_t>(brake_frac_r * 255.0f + 0.5f);
        if (cmd.force_dyn_brake_l == 0 && dyn_duty_l > DYN_BRAKE_MAX_DUTY) dyn_duty_l = DYN_BRAKE_MAX_DUTY;
        if (cmd.force_dyn_brake_r == 0 && dyn_duty_r > DYN_BRAKE_MAX_DUTY) dyn_duty_r = DYN_BRAKE_MAX_DUTY;
        if (cmd.force_dyn_brake_l > 0) { l = 0.0f; brake_frac_l = static_cast<float>(dyn_duty_l) / 255.0f; }
        if (cmd.force_dyn_brake_r > 0) { r = 0.0f; brake_frac_r = static_cast<float>(dyn_duty_r) / 255.0f; }

        float tau_l = ENABLE_SLOW_DECAY_BRAKE ? MOTOR_TAU_CCM_S : computeWheelTau(l, omega_hat_l_, brake_frac_l);
        float tau_r = ENABLE_SLOW_DECAY_BRAKE ? MOTOR_TAU_CCM_S : computeWheelTau(r, omega_hat_r_, brake_frac_r);
        omega_hat_l_ += (DT_SEC / (tau_l + DT_SEC)) * (l - omega_hat_l_);
        omega_hat_r_ += (DT_SEC / (tau_r + DT_SEC)) * (r - omega_hat_r_);

        writeHardware(l, r, true, dyn_duty_l, dyn_duty_r);

        return {
            l,
            r,
            0.5f * (l - r),
            fmaxf(0.5f * (omega_hat_l_ + omega_hat_r_), 0.0f),
            current_limited,
        };
    }

private:
    static float computeDynBrakeFrac(float cmd, float omega_hat, bool wing_ok) {
        if (!ENABLE_WING_EMERGENCY_DYN_BRAKE || ENABLE_SLOW_DECAY_BRAKE || !wing_ok) return 0.0f;
        if (cmd < -0.5f || cmd > DYN_BRAKE_CMD_MAX || omega_hat <= DYN_BRAKE_MIN_OMEGA) return 0.0f;
        float max_frac = static_cast<float>(DYN_BRAKE_MAX_DUTY) / 255.0f;
        return clampf((omega_hat - DYN_BRAKE_MIN_OMEGA) / 140.0f, 0.0f, 1.0f) * max_frac;
    }

    static float computeWheelTau(float cmd, float omega_hat, float brake_frac) {
        if (brake_frac > 0.0f) {
            return MOTOR_TAU_COAST_S + brake_frac * (MOTOR_TAU_CCM_S - MOTOR_TAU_COAST_S);
        }
        if (ENABLE_ZERO_CMD_STATIC_BRAKE && fabsf(cmd) <= 0.5f) return MOTOR_TAU_CCM_S;
        return isCoasting(cmd, omega_hat) ? MOTOR_TAU_COAST_S : MOTOR_TAU_DRIVE_S;
    }

    static bool isCoasting(float cmd, float omega_hat) {
        return fabsf(cmd) < 1.0f || (cmd * omega_hat >= 0.0f && fabsf(cmd) < fabsf(omega_hat));
    }

    static float batteryDraw(float cmd, float omega_hat) {
        float abs_cmd = fabsf(cmd);
        if (abs_cmd < 1.0f) return 0.0f;
        if (cmd * omega_hat >= 0.0f) return fmaxf(abs_cmd - fabsf(omega_hat), 0.0f);
        return abs_cmd + fabsf(omega_hat);
    }

    static float scaleMotorDraw(float cmd, float omega_hat, float allowed_draw) {
        if (cmd < 0.0f && omega_hat > 0.0f) return -fmaxf(allowed_draw - omega_hat, 0.0f);
        if (cmd > 0.0f && omega_hat < 0.0f) return fmaxf(allowed_draw + omega_hat, 0.0f);
        if (cmd >= 0.0f) return fmaxf(omega_hat, 0.0f) + allowed_draw;
        return fminf(omega_hat, 0.0f) - allowed_draw;
    }

    static float antiPlugGuard(float cmd, float omega_hat, float thresh) {
        if ((omega_hat > thresh && cmd < -10.0f) || (omega_hat < -thresh && cmd > 10.0f)) {
            return 0.0f;
        }
        return cmd;
    }

    static float compensateDeadzone(float pwm) {
        float abs_v = fabsf(pwm);
        if (abs_v < 1.0f) return 0.0f;
        float sign   = (pwm >= 0.0f) ? 1.0f : -1.0f;
        float dz     = MOTOR_DEADZONE_PWM * fminf(abs_v / 16.0f, 1.0f);
        float u      = clampf(abs_v / PWM_MAX, 0.0f, 1.0f);
        float u_lin  = u + MOTOR_FD_LINEARIZE_K * u * (1.0f - u);
        float mapped = dz + u_lin * (PWM_MAX - MOTOR_DEADZONE_PWM);
        return sign * clampf(mapped, 0.0f, PWM_MAX);
    }

    void writeHardware(float logical_l, float logical_r, bool allow_static_brake,
                       uint32_t dyn_duty_l, uint32_t dyn_duty_r) {
        float    l  = compensateDeadzone(logical_l);
        float    r  = compensateDeadzone(logical_r * RIGHT_MOTOR_TRIM);
        uint32_t dl = dyn_duty_l;
        uint32_t dr = dyn_duty_r;
        if (SWAP_MOTORS_LR) {
            float tmp = l; l = r; r = tmp;
            uint32_t dtmp = dl; dl = dr; dr = dtmp;
        }
        if (INVERT_LEFT_MOTOR)  l = -l;
        if (INVERT_RIGHT_MOTOR) r = -r;
        setMotorPair(PIN_L_A, PIN_L_B, l, allow_static_brake, dl);
        setMotorPair(PIN_R_A, PIN_R_B, r, allow_static_brake, dr);
    }

    static void setMotorPair(uint8_t pin_a, uint8_t pin_b, float signed_pwm,
                             bool allow_static_brake, uint32_t dyn_brake_duty) {
        if (dyn_brake_duty > 0 && !ENABLE_SLOW_DECAY_BRAKE) {
            uint32_t d = (dyn_brake_duty > PWM_HW_MAX) ? PWM_HW_MAX : dyn_brake_duty;
            ledcWrite(pin_a, d);
            ledcWrite(pin_b, d);
            return;
        }

        float    abs_v = fabsf(signed_pwm);
        uint32_t duty  = (abs_v >= 254.5f) ? PWM_HW_MAX : static_cast<uint32_t>(abs_v + 0.5f);
        if (duty > PWM_HW_MAX) duty = PWM_HW_MAX;

        if (signed_pwm > 0.5f) {
            ledcWrite(pin_b, 0);
            ledcWrite(pin_a, duty);
        } else if (signed_pwm < -0.5f) {
            ledcWrite(pin_a, 0);
            ledcWrite(pin_b, duty);
        } else if (allow_static_brake && ENABLE_ZERO_CMD_STATIC_BRAKE) {
            ledcWrite(pin_a, PWM_HW_MAX);
            ledcWrite(pin_b, PWM_HW_MAX);
        } else {
            ledcWrite(pin_a, 0);
            ledcWrite(pin_b, 0);
        }
    }

    float    applied_base_;
    float    omega_hat_l_;
    float    omega_hat_r_;
    uint32_t run_ticks_;
    bool     ledc_attached_ = false;
};

// ============================================================================
// FLIGHT BLACKBOX (100Hz RAM Ring Buffer + Auto-Save to LittleFS Flash)
// ============================================================================

struct BlackboxFrame {
    uint16_t t_ms;
    uint16_t raw[4];
    int16_t  pos_x100;
    int16_t  z2_x10;
    int16_t  z3_pwm;
    int16_t  steer;
    int16_t  l_pwm;
    int16_t  r_pwm;
    uint8_t  w[4];
    uint8_t  state;
    uint8_t  flags;
};

struct BlackboxHeader {
    uint32_t magic;
    uint32_t count;
    uint32_t sample_ms;
    uint32_t total_ms;
};

static constexpr uint32_t BB_MAGIC = 0xBB10C301UL;

class BlackboxRecorder {
public:
    void begin() {
        fs_ready_ = LittleFS.begin(true);
        if (!ENABLE_BLACKBOX) return;
        if (fs_ready_) {
            loadFromFlash();
        }
    }

    void beginRun() {
        if (!ENABLE_BLACKBOX) return;
        head_         = 0;
        count_        = 0;
        trk_count_    = 0;
        tick_div_     = 0;
        run_start_ms_ = millis();
        recording_    = true;
        unsaved_      = false;
    }

    bool     isRecording() const   { return recording_; }
    bool     hasUnsavedRun() const { return unsaved_ && count_ >= BB_MIN_SAVE_FRAMES && trk_count_ >= BB_MIN_TRK_FRAMES; }
    uint32_t frameCount() const    { return count_; }

    void record(
        const LineState& ls,
        const uint16_t raw[4],
        const float w[4],
        const AppliedDrive& app,
        float z2,
        float z3_pwm,
        uint8_t st,
        size_t cross_cnt
    ) {
        if (!ENABLE_BLACKBOX) return;
        if (!recording_) beginRun();
        if ((tick_div_++ % BB_DIVIDER) != 0) return;

        uint32_t dt = static_cast<uint32_t>(millis() - run_start_ms_);
        BlackboxFrame fr;
        fr.t_ms = (dt > 65535UL) ? 65535 : static_cast<uint16_t>(dt);
        for (int i = 0; i < 4; ++i) {
            fr.raw[i] = raw[i];
            fr.w[i]   = static_cast<uint8_t>(clampf(w[i] * 100.0f + 0.5f, 0.0f, 100.0f));
        }
        float pos_val = (ls.kind == LineKind::Lost) ? (ls.dir * 1.35f) : ls.pos;
        fr.pos_x100   = clamp_i16(pos_val * 100.0f);
        fr.z2_x10     = clamp_i16(z2 * 10.0f);
        fr.z3_pwm     = clamp_i16(z3_pwm);
        fr.steer      = clamp_i16(app.applied_steer);
        fr.l_pwm      = clamp_i16(app.left_pwm);
        fr.r_pwm      = clamp_i16(app.right_pwm);
        fr.state      = st;
        uint8_t crs_clamped = (cross_cnt > 127) ? 127 : static_cast<uint8_t>(cross_cnt);
        fr.flags = static_cast<uint8_t>((crs_clamped << 1) | (app.current_limited ? 1U : 0U));

        frames_[head_] = fr;
        head_ = (head_ + 1) % BB_MAX_FRAMES;
        if (count_ < BB_MAX_FRAMES) count_++;
        if (st == 0) trk_count_++;
        unsaved_ = true;
    }

    void finishRunAndSave() {
        recording_ = false;
        if (!ENABLE_BLACKBOX) { unsaved_ = false; return; }
        if (!unsaved_ || count_ < BB_MIN_SAVE_FRAMES || trk_count_ < BB_MIN_TRK_FRAMES) {
            unsaved_ = false;
            if (fs_ready_) { count_ = 0; head_ = 0; trk_count_ = 0; loadFromFlash(); }
            return;
        }
        unsaved_ = false;
        if (!fs_ready_) return;

        uint32_t t0 = millis();
        File f = LittleFS.open(BB_FILE_PATH, FILE_WRITE);
        if (!f) {
            Serial.println("[BB] Loi mo file Flash!");
            return;
        }

        BlackboxHeader hdr;
        hdr.magic     = BB_MAGIC;
        hdr.count     = count_;
        hdr.sample_ms = (1000UL * BB_DIVIDER) / LOOP_FREQ_HZ;
        hdr.total_ms  = (count_ > 0) ? frameAt(count_ - 1).t_ms : 0;

        f.write(reinterpret_cast<const uint8_t*>(&hdr), sizeof(hdr));
        if (count_ < BB_MAX_FRAMES || head_ == 0) {
            f.write(reinterpret_cast<const uint8_t*>(frames_), count_ * sizeof(BlackboxFrame));
        } else {
            uint32_t tail_n = BB_MAX_FRAMES - head_;
            f.write(reinterpret_cast<const uint8_t*>(&frames_[head_]), tail_n * sizeof(BlackboxFrame));
            f.write(reinterpret_cast<const uint8_t*>(&frames_[0]), head_ * sizeof(BlackboxFrame));
        }
        f.close();

        Serial.printf("[BB] Saved %lu frames (%.1fs) in %lums! Send 's'=summary, 'b'=10Hz, 'd'=100Hz\n",
                      static_cast<unsigned long>(count_),
                      static_cast<double>(hdr.total_ms) / 1000.0,
                      static_cast<unsigned long>(millis() - t0));
    }

    void printStartupHint(bool usb_locked) const {
        if (!ENABLE_BLACKBOX) return;
        Serial.println("\n=== LADRC SILK-PURE (1000Hz Pure Fast-Decay + Blackbox) ===");
        if (usb_locked) {
            Serial.println("[USB] Auto Inspect Mode (MOTORS DISARMED). Commands: s=summary, b=10Hz, d=100Hz, c=clear, g=run");
        }
        if (count_ > 0) {
            uint32_t dur_ms = frameAt(count_ - 1).t_ms;
            Serial.printf("[BB] Stored run: %lu frames (%.1fs)\n",
                          static_cast<unsigned long>(count_),
                          static_cast<double>(dur_ms) / 1000.0);
        } else {
            Serial.println("[BB] Empty (ready to record 100Hz / 25s on battery run).");
        }
    }

    void pollSerial(bool& inspect_mode) {
        while (Serial.available() > 0) {
            char c = static_cast<char>(Serial.read());
            if (c == '\r' || c == '\n' || c == ' ') continue;
            if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');

            if (c == 's') {
                inspect_mode = true;
                printSummary();
            } else if (c == 'b') {
                inspect_mode = true;
                dumpCsv(10);
            } else if (c == 'd') {
                inspect_mode = true;
                dumpCsv(1);
            } else if (c == 'c') {
                inspect_mode = true;
                clearAll();
            } else if (c == 'p') {
                inspect_mode = true;
                Serial.println("[BB] Inspect Mode ON (disarmed). Send 's'/'b'/'d'/'c', or 'g' to run.");
            } else if (c == 'g') {
                inspect_mode = false;
                Serial.println("[BB] Exiting Inspect Mode -> RUNNING!");
            }
        }
    }

    void printSummary() const {
        if (count_ == 0) {
            Serial.println("[BB] Empty!");
            return;
        }
        double sum_l = 0, sum_r = 0, sum_steer = 0, sum_abs_steer = 0;
        double sum_z3 = 0, sum_abs_z3 = 0, sum_pos = 0, sum_abs_pos = 0;
        uint32_t raw_min[4] = {4095, 4095, 4095, 4095};
        uint32_t raw_max[4] = {0, 0, 0, 0};
        uint64_t raw_sum[4] = {0, 0, 0, 0};
        uint32_t both250 = 0, zero_in = 0, ilim = 0;
        uint32_t st_cnt[5] = {0, 0, 0, 0, 0};

        for (uint32_t i = 0; i < count_; ++i) {
            const BlackboxFrame& fr = frameAt(i);
            sum_l += fr.l_pwm;
            sum_r += fr.r_pwm;
            sum_steer += fr.steer;
            sum_abs_steer += fabs(static_cast<double>(fr.steer));
            sum_z3 += fr.z3_pwm;
            sum_abs_z3 += fabs(static_cast<double>(fr.z3_pwm));
            sum_pos += fr.pos_x100;
            sum_abs_pos += fabs(static_cast<double>(fr.pos_x100));
            if (fr.l_pwm >= 250 && fr.r_pwm >= 250) both250++;
            if (fr.l_pwm <= 2 || fr.r_pwm <= 2)     zero_in++;
            if (fr.flags & 1U) ilim++;
            if (fr.state < 5) st_cnt[fr.state]++;
            for (int k = 0; k < 4; ++k) {
                if (fr.raw[k] < raw_min[k]) raw_min[k] = fr.raw[k];
                if (fr.raw[k] > raw_max[k]) raw_max[k] = fr.raw[k];
                raw_sum[k] += fr.raw[k];
            }
        }
        double n = static_cast<double>(count_);
        auto pct = [n](uint32_t v) -> int { return static_cast<int>((static_cast<double>(v) * 100.0) / n); };
        uint32_t dur_ms = frameAt(count_ - 1).t_ms;

        Serial.println("================ BLACKBOX SUMMARY ================");
        Serial.printf("Frames=%lu (%.2fs) | L=%d R=%d avgPWM=%d | both>=250=%d%% | inner==0=%d%% | Ilimit=%d%%\n",
                      static_cast<unsigned long>(count_),
                      static_cast<double>(dur_ms) / 1000.0,
                      static_cast<int>(sum_l / n),
                      static_cast<int>(sum_r / n),
                      static_cast<int>(0.5 * (sum_l + sum_r) / n),
                      pct(both250), pct(zero_in), pct(ilim));
        Serial.printf("steer=%+d (|steer|=%d) | z3=%+d (|z3|=%d) | pos=%+d (|pos|=%d)\n",
                      static_cast<int>(sum_steer / n), static_cast<int>(sum_abs_steer / n),
                      static_cast<int>(sum_z3 / n),    static_cast<int>(sum_abs_z3 / n),
                      static_cast<int>(sum_pos / n),   static_cast<int>(sum_abs_pos / n));
        Serial.printf("State: TRK=%d%% CRS=%d%% STR=%d%% LST=%d%% SHRT=%d%%\n",
                      pct(st_cnt[0]), pct(st_cnt[1]), pct(st_cnt[2]), pct(st_cnt[3]), pct(st_cnt[4]));
        for (int k = 0; k < 4; ++k) {
            Serial.printf("IR S%d: min=%4lu avg=%4lu max=%4lu (span=%4lu)\n",
                          k + 1,
                          static_cast<unsigned long>(raw_min[k]),
                          static_cast<unsigned long>(raw_sum[k] / count_),
                          static_cast<unsigned long>(raw_max[k]),
                          static_cast<unsigned long>(raw_max[k] - raw_min[k]));
        }
        Serial.println("==================================================");
    }

    void dumpCsv(uint32_t step) const {
        if (count_ == 0) { Serial.println("[BB] Empty!"); return; }
        if (step < 1) step = 1;
        static const char* ST_NAME[5] = {"TRK", "CRS", "STR", "LST", "SHRT"};
        Serial.println("t_ms,st,crs,s1,s2,s3,s4,w1,w2,w3,w4,pos,z2,z3,steer,L,R,ilim");
        uint32_t printed = 0;
        for (uint32_t i = 0; i < count_; i += step) {
            const BlackboxFrame& fr = frameAt(i);
            const char* st  = (fr.state < 5) ? ST_NAME[fr.state] : "AIR";
            uint8_t     crs = fr.flags >> 1;
            uint8_t     ilm = fr.flags & 1U;
            Serial.printf("%u,%s,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%u\n",
                          fr.t_ms, st, crs,
                          fr.raw[0], fr.raw[1], fr.raw[2], fr.raw[3],
                          fr.w[0], fr.w[1], fr.w[2], fr.w[3],
                          fr.pos_x100, fr.z2_x10, fr.z3_pwm, fr.steer, fr.l_pwm, fr.r_pwm, ilm);
            if ((++printed & 31U) == 0) delay(2);
        }
        Serial.printf("--- END BLACKBOX (%lu lines, step=%lu) ---\n",
                      static_cast<unsigned long>(printed),
                      static_cast<unsigned long>(step));
    }

    void clearAll() {
        head_ = 0; count_ = 0; trk_count_ = 0; unsaved_ = false; recording_ = false;
        if (fs_ready_ && LittleFS.exists(BB_FILE_PATH)) LittleFS.remove(BB_FILE_PATH);
        Serial.println("[BB] Cleared!");
    }

private:
    const BlackboxFrame& frameAt(uint32_t logical_idx) const {
        if (count_ < BB_MAX_FRAMES) return frames_[logical_idx];
        return frames_[(head_ + logical_idx) % BB_MAX_FRAMES];
    }

    void loadFromFlash() {
        if (!LittleFS.exists(BB_FILE_PATH)) return;
        File f = LittleFS.open(BB_FILE_PATH, FILE_READ);
        if (!f) return;
        BlackboxHeader hdr;
        if (f.read(reinterpret_cast<uint8_t*>(&hdr), sizeof(hdr)) == sizeof(hdr) &&
            hdr.magic == BB_MAGIC && hdr.count > 0 && hdr.count <= BB_MAX_FRAMES) {
            size_t need = hdr.count * sizeof(BlackboxFrame);
            if (f.read(reinterpret_cast<uint8_t*>(frames_), need) == need) {
                count_ = hdr.count;
                head_  = count_ % BB_MAX_FRAMES;
            }
        }
        f.close();
    }

    BlackboxFrame frames_[BB_MAX_FRAMES];
    uint32_t      head_         = 0;
    uint32_t      count_        = 0;
    uint32_t      trk_count_    = 0;
    uint32_t      tick_div_     = 0;
    uint32_t      run_start_ms_ = 0;
    bool          recording_    = false;
    bool          unsaved_      = false;
    bool          fs_ready_     = false;
};

// ============================================================================
// RUN STATS & GLOBAL INSTANCES
// ============================================================================

struct RunStats {
    uint32_t ticks = 0;
    float    sum_l = 0.0f, sum_r = 0.0f, sum_abs_steer = 0.0f, sum_abs_z3 = 0.0f, sum_speed = 0.0f;
    uint32_t full_both = 0, limited = 0;
    uint32_t state[5] = {0, 0, 0, 0, 0};
    uint64_t loop_sum_us = 0;
    uint32_t loop_max_us = 0, overruns = 0;

    void reset() { *this = RunStats(); }

    void add(const AppliedDrive& a, size_t st, float z3_pwm) {
        ticks++;
        sum_l         += a.left_pwm;
        sum_r         += a.right_pwm;
        sum_abs_steer += fabsf(a.applied_steer);
        sum_abs_z3    += fabsf(z3_pwm);
        sum_speed     += 0.5f * (a.left_pwm + a.right_pwm);
        if (a.left_pwm >= 250.0f && a.right_pwm >= 250.0f) full_both++;
        if (a.current_limited) limited++;
        if (st < 5) state[st]++;
    }

    void addLoopTime(uint32_t us) {
        loop_sum_us += us;
        if (us > loop_max_us) loop_max_us = us;
        if (us > LOOP_PERIOD_US) overruns++;
    }

    void print() const {
        float n = static_cast<float>(ticks > 0 ? ticks : 1);
        auto pct = [n](uint32_t c) -> int { return static_cast<int>((static_cast<float>(c) * 100.0f) / n); };
        Serial.printf(
            "[STATS] ticks=%lu | loop avg=%luus max=%luus ovr=%d%% | L=%d R=%d avg=%d |str|=%d |z3|=%d | >=250:%d%% Ilim:%d%%\n",
            static_cast<unsigned long>(ticks),
            static_cast<unsigned long>(loop_sum_us / (ticks > 0 ? ticks : 1)),
            static_cast<unsigned long>(loop_max_us),
            pct(overruns),
            static_cast<int>(sum_l / n), static_cast<int>(sum_r / n), static_cast<int>(sum_speed / n),
            static_cast<int>(sum_abs_steer / n), static_cast<int>(sum_abs_z3 / n),
            pct(full_both), pct(limited));
    }
};

static SensorProcessor      g_sensors;
static LadrcController      g_ctrl(ACTIVE_PROFILE);
static MotionPlanner        g_planner(ACTIVE_PROFILE);
static MotorPowerController g_motors;
static RunStats             g_stats;
static BlackboxRecorder     g_bb;

static uint32_t g_tick_counter       = 0;
static float    g_est_forward_speed  = 0.0f;
static uint32_t g_stopped_ticks      = 0;
static bool     g_inspect_mode       = false;
static bool     g_usb_was_connected  = false;
static bool     g_stats_printed      = false;
static bool     g_lifted_armed       = false;
static uint32_t g_place_settle_ticks = 0;

// ============================================================================
// ARDUINO SETUP & 1000 HZ SUPER-SPEED REAL-TIME LOOP
// ============================================================================

void setup() {
    // 1. IMMEDIATE BOOT SAFETY: defeat R6=10K pull-up on GPIO10 before anything else!
    pinMode(PIN_L_A, OUTPUT);
    pinMode(PIN_L_B, OUTPUT);
    pinMode(PIN_R_A, OUTPUT);
    pinMode(PIN_R_B, OUTPUT);
    digitalWrite(PIN_L_A, LOW);
    digitalWrite(PIN_L_B, LOW);
    digitalWrite(PIN_R_A, LOW);
    digitalWrite(PIN_R_B, LOW);

    pinMode(PIN_IR_ON, OUTPUT);
    digitalWrite(PIN_IR_ON, HIGH);
    pinMode(PIN_UNUSED_LED, OUTPUT);
    digitalWrite(PIN_UNUSED_LED, LOW);
    pinMode(PIN_BOOT_BTN, INPUT_PULLUP);

    setCpuFrequencyMhz(CPU_FREQ_MHZ);
    Serial.begin(115200);
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    g_motors.begin();
    g_bb.begin();
    g_sensors.resetAll();

    // Wait 60 ms for native USB SOF enumeration
    delay(60);
    const bool usb_connected = usb_serial_jtag_is_connected();
    g_usb_was_connected      = usb_connected;

    if (AUTO_USB_INSPECT_MODE && usb_connected) {
        // USB HOST CONNECTED -> AUTOMATICALLY LOCK IN INSPECT MODE (ZERO DESK SPIN!)
        g_inspect_mode = true;
        delay(200);
        g_bb.printStartupHint(true);
    } else {
        g_inspect_mode = false;
        uint32_t start_ms     = millis();
        uint32_t settle_ticks = (STARTUP_SETTLE_MS * LOOP_FREQ_HZ) / 1000;
        for (uint32_t t = 0; t < settle_ticks; ++t) {
            uint32_t tick_start = micros();
            uint16_t raw[4];
            readIrMedian3(raw);
            g_sensors.seedStartupSample(raw);
            while (static_cast<uint32_t>(micros() - tick_start) < LOOP_PERIOD_US) {}
            if ((t & 15U) == 0) yield();
        }
        while (static_cast<uint32_t>(millis() - start_ms) < START_DELAY_MS) {
            uint16_t raw[4];
            readIrMedian3(raw);
            g_sensors.seedStartupSample(raw);
            delay(2);
        }
    }

    g_ctrl.reset();
    g_planner.reset();
    g_stopped_ticks      = 0;
    g_stats_printed      = false;
    g_lifted_armed       = false;
    g_place_settle_ticks = 0;
}

void loop() {
    if (g_inspect_mode) {
        g_motors.coastStop();
        g_bb.pollSerial(g_inspect_mode);
        delay(5);
        return;
    }

    // Live USB plug-in protection (rising edge): plugging USB while S1 is ON saves any valid run & disarms!
    if (AUTO_USB_INSPECT_MODE && ((g_tick_counter & 63U) == 0)) {
        bool usb_now = usb_serial_jtag_is_connected();
        if (usb_now && !g_usb_was_connected) {
            g_usb_was_connected = true;
            g_motors.coastStop();
            if (ENABLE_BLACKBOX && g_bb.hasUnsavedRun()) {
                g_bb.finishRunAndSave();
            }
            g_inspect_mode = true;
            g_bb.printStartupHint(true);
            return;
        }
        g_usb_was_connected = usb_now;
    }

    uint32_t tick_start = micros();

    uint16_t raw[4];
    readIrMedian3(raw);

    LineState line_state = g_sensors.update(raw, g_ctrl.velocityHint(), g_planner.isCrossingActive());

    bool hold_place_wait = false;
    if (line_state.kind == LineKind::Lifted) {
        g_lifted_armed       = true;
        g_place_settle_ticks = 0;
    } else if (g_lifted_armed) {
        uint32_t place_needed = (LIFTED_PLACE_SETTLE_MS * LOOP_FREQ_HZ) / 1000;
        if (place_needed < 1) place_needed = 1;
        if (line_state.kind == LineKind::Tracking) {
            if (g_place_settle_ticks < place_needed) {
                g_place_settle_ticks++;
                hold_place_wait = true;
            } else {
                g_lifted_armed       = false;
                g_place_settle_ticks = 0;
            }
        } else {
            g_place_settle_ticks = 0;
            hold_place_wait      = true;
        }
    }

    DriveCommand drive_cmd;
    if (hold_place_wait) {
        g_ctrl.resetToPos(line_state.kind == LineKind::Tracking ? line_state.pos : 0.0f);
        g_planner.reset();
        drive_cmd = {0.0f, 0.0f, 0.0f, false, ANTI_PLUG_OMEGA_TH, true, 0, 0};
    } else {
        drive_cmd = g_planner.compute(line_state, g_sensors.weights(), g_ctrl, g_est_forward_speed);
    }

    bool         has_applied = false;
    AppliedDrive applied     = {0.0f, 0.0f, 0.0f, 0.0f, false};

    if (drive_cmd.safety_stopped) {
        if (line_state.kind == LineKind::Lifted || hold_place_wait) {
            g_motors.reset();
        } else {
            g_motors.coastStop();
        }
        g_ctrl.feedbackAppliedSteer(0.0f);
        g_est_forward_speed = 0.0f;
    } else {
        if (g_stopped_ticks > 0) {
            if (ENABLE_BLACKBOX && g_bb.hasUnsavedRun()) {
                g_bb.finishRunAndSave();
                tick_start = micros();
            }
            g_ctrl.resetToPos(line_state.kind == LineKind::Tracking ? line_state.pos : 0.0f);
            g_planner.reset();
            g_motors.reset();
            g_stats.reset();
            g_stats_printed = false;
            g_bb.beginRun();
            g_stopped_ticks = 0;
            drive_cmd = g_planner.compute(line_state, g_sensors.weights(), g_ctrl, 0.0f);
        }
        applied = g_motors.apply(drive_cmd);
        g_ctrl.feedbackAppliedSteer(applied.applied_steer);
        g_est_forward_speed = applied.est_forward_speed;
        has_applied         = true;
    }

    size_t cur_cross_cnt   = g_planner.crossCount();
    bool   cur_in_shortcut = g_planner.isInShortcut();
    size_t st              = 0;
    if (cur_in_shortcut) {
        st = 4;
    } else if (g_planner.isStraightLock()) {
        st = 1;
    } else {
        switch (line_state.kind) {
            case LineKind::Tracking:       st = 0; break;
            case LineKind::Crossing:       st = 1; break;
            case LineKind::CenterStraddle: st = 2; break;
            case LineKind::Lost:
            case LineKind::Lifted:         st = 3; break;
        }
    }

    if (has_applied) {
        if (ENABLE_RUN_STATS) g_stats.add(applied, st, g_ctrl.z3PwmEst());
        if (ENABLE_BLACKBOX) {
            g_bb.record(line_state, g_sensors.lastRaw(), g_sensors.weights(),
                        applied, g_ctrl.velocityHint(), g_ctrl.z3PwmEst(),
                        static_cast<uint8_t>(st), cur_cross_cnt);
        }
    } else {
        if (g_stopped_ticks < UINT32_MAX) g_stopped_ticks++;
        uint32_t save_ticks = (BB_SAVE_DELAY_MS * LOOP_FREQ_HZ) / 1000;
        if (g_stopped_ticks == save_ticks) {
            if (ENABLE_BLACKBOX && g_bb.isRecording()) {
                g_bb.finishRunAndSave();
                tick_start = micros();
            }
        }
        uint32_t serial_div = (20 * LOOP_FREQ_HZ) / 1000;
        if (serial_div < 1) serial_div = 1;
        if (ENABLE_BLACKBOX && (g_stopped_ticks % serial_div) == 0) {
            g_bb.pollSerial(g_inspect_mode);
        }
        if (ENABLE_RUN_STATS && !g_stats_printed && g_stats.ticks > 0 && g_stopped_ticks >= save_ticks) {
            g_stats.print();
            g_stats_printed = true;
        }
    }

    g_tick_counter++;
    if (ENABLE_RUN_STATS && g_stopped_ticks == 0) {
        g_stats.addLoopTime(static_cast<uint32_t>(micros() - tick_start));
    }
    if ((g_tick_counter & 31U) == 0) {
        yield();
    }
    while (static_cast<uint32_t>(micros() - tick_start) < LOOP_PERIOD_US) {}
}
