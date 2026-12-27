/**
 * SmartTHC - Configuration
 *
 * Centralizes all constants, pins and default values
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

constexpr char FIRMWARE_VERSION[] = "2.9.0";

// ============================================================================
// PINS - Arduino Uno R4 Minima
// ============================================================================

// Plasma & THC I/O
#define PLASMA_PIN      12  // Input: plasma arc OK signal
#define ENABLE_PIN      10  // Input: THC enable (pull-up)
#define THC_OFF_PIN     11  // Input: THC off signal
#define PLASMA_VOLTAGE  A0  // ADC: plasma voltage

// ARC_OK handling: 1 = read PLASMA_PIN, 0 = derive arc OK from plasma voltage
#ifndef ARC_OK_PIN
#define ARC_OK_PIN 1
#endif

#ifndef ARC_OK_FALLBACK_VOLTAGE
#define ARC_OK_FALLBACK_VOLTAGE 50.0f
#endif

// Z motor control
#define DIR_PIN         8   // Direction
#define STEP_PIN        6   // Step
#define SWITCH1         9   // Output switch 1
#define SWITCH2         13  // Output switch 2

// Rotary encoder KY-040
#define ENCODER_PIN_A   4   // CLK
#define ENCODER_PIN_B   5   // DT
#define BUTTON_PIN      7   // SW (button)

// X/Y speed interrupts
#define STEP_X_PIN      2   // X interrupt
#define STEP_Y_PIN      3   // Y interrupt

// ============================================================================
// MECHANICAL PARAMETERS
// ============================================================================

#ifndef STEPS_PER_MM_X
#define STEPS_PER_MM_X  200.0
#endif

#ifndef STEPS_PER_MM_Y
#define STEPS_PER_MM_Y  200.0
#endif

#ifndef STEPS_PER_MM_Z
#define STEPS_PER_MM_Z  50.0
#endif

#ifndef ANTI_DIVE_LIFT_MM
#define ANTI_DIVE_LIFT_MM  3.0
#endif

// Z direction polarity. 0 = positive PID output / positive lift offset move
// the torch UP (default wiring). 1 = same logical semantics but the DIR pin
// output is inverted at the driver — set this if your Z stepper turns the
// wrong way on bench test. Affects PID and anti-dive lift simultaneously.
#ifndef Z_DIR_INVERT
#define Z_DIR_INVERT 0
#endif

#ifndef DEFAULT_VOLTAGEDIVIDER
#define DEFAULT_VOLTAGEDIVIDER  50.0
#endif

#define MM_PER_INCH     25.4

// ============================================================================
// UNITS (IMPERIAL vs METRIC)
// ============================================================================

#if USE_IMPERIAL
    const float DEFAULT_CUT_SPEED = 51.0f;      // ~1300 mm/min in IPM
    #ifndef MAX_CUT_SPEED
    #define MAX_CUT_SPEED 400.0f
    #endif
    const float CUT_SPEED_ADJUST_STEP = 5.0f;
    const float DIST_PER_STEP_X = (1.0f / STEPS_PER_MM_X) / MM_PER_INCH;
    const float DIST_PER_STEP_Y = (1.0f / STEPS_PER_MM_Y) / MM_PER_INCH;
    const char* const SPEED_UNIT_LONG = "Inches/min";
#else
    const float DEFAULT_CUT_SPEED = 1300.0f;
    #ifndef MAX_CUT_SPEED
    #define MAX_CUT_SPEED 10000.0f
    #endif
    const float CUT_SPEED_ADJUST_STEP = 100.0f;
    const float DIST_PER_STEP_X = 1.0f / STEPS_PER_MM_X;
    const float DIST_PER_STEP_Y = 1.0f / STEPS_PER_MM_Y;
    const char* const SPEED_UNIT_LONG = "mm/min";
#endif

// Z axis always in mm
const long ANTI_DIVE_LIFT_STEPS = (long)(ANTI_DIVE_LIFT_MM * STEPS_PER_MM_Z);

// Fixed bench move. Keep its speed and ramp independent of the cutting profile.
constexpr int Z_TEST_MM = 5;
constexpr long Z_TEST_STEPS = static_cast<long>(Z_TEST_MM * STEPS_PER_MM_Z + 0.5);
static_assert(Z_TEST_STEPS > 0, "Z test requires a positive step count");
constexpr float Z_TEST_SPEED = 2.0f * STEPS_PER_MM_Z;   // 2 mm/s
constexpr float Z_TEST_ACCEL = 10.0f * STEPS_PER_MM_Z;  // 10 mm/s²
constexpr uint32_t Z_TEST_TIMEOUT_MS = 5000;
constexpr uint32_t Z_TEST_RX_TIMEOUT_MS = 2000;  // Maximum idle gap before LF

// ============================================================================
// PID DEFAULT VALUES
// ============================================================================

const float DEFAULT_SETPOINT = 110.0f;
const float DEFAULT_CORRECTION_FACTOR = 1.0f;
const float DEFAULT_THRESHOLD_RATIO = 0.8f;
const float DEFAULT_KP = 30.0f;
const float DEFAULT_KI = 7.5f;
const float DEFAULT_KD = 2.0f;

// ============================================================================
// EEPROM ADDRESSES
//
// !!! LAYOUT NOTE — DO NOT RE-USE THESE SLOTS WITHOUT READING THIS !!!
//
// On the Uno R3 (AVR) a `double` is 4 bytes. On the Uno R4 Minima (Renesas
// RA4M1 / ARM Cortex-M4, gnu++17) a `double` is 8 bytes (IEEE 754 binary64),
// the same as `float`-vs-`double` promotion implies on a hard-FPU ARM target.
// The PID gains Kp/Ki/Kd are stored as `double`, so each one occupies 8 bytes.
//
// v2.5.1 and earlier spaced these slots 4 bytes apart (an AVR-era leftover),
// so Kp/Ki/Kd overlapped each other in flash and the init flag sat on top of
// the upper bytes of Kd. That is why those versions could not persist Kp/Ki
// (they read back as 0.0, which passed the `>= 0` validation and was never
// replaced with the default). v2.5.2 spaces every `double` slot 8 bytes apart.
//
// The init flag was also moved to address 40 (previously virgin flash) AND its
// magic value bumped 0xAA -> 0xAB. Both changes force every board flashed with
// a v2.5.1-or-earlier layout to re-initialize on first boot with v2.5.2, so the
// corrupted Kp/Ki/Kd slots are cleanly overwritten with defaults. Re-tune from
// the LCD/serial after upgrading.
// ============================================================================

#define EEPROM_SETPOINT_ADDR            0
#define EEPROM_CORRECTION_FACTOR_ADDR   4
#define EEPROM_CUT_SPEED_ADDR           8
#define EEPROM_THRESHOLD_RATIO_ADDR     12
#define EEPROM_KP_ADDR                  16   // double = 8 bytes -> 16..23
#define EEPROM_KI_ADDR                  24   // double = 8 bytes -> 24..31
#define EEPROM_KD_ADDR                  32   // double = 8 bytes -> 32..39
#define EEPROM_INITIALIZED_FLAG         40

const byte EEPROM_INIT_FLAG_VALUE = 0xAB;

// ============================================================================
// TIMINGS & INTERVALS
// ============================================================================

const unsigned long DISPLAY_INTERVAL = 250;         // ms - LCD refresh
const unsigned long SPEED_INTERVAL = 50;            // ms - speed calculation
const unsigned long LOG_INTERVAL = 150;             // ms - serial logging
const unsigned long LOOP_LOG_INTERVAL = 10000;      // ms - loop stats
const unsigned long EEPROM_WRITE_INTERVAL = 1000;   // ms - EEPROM save
const unsigned long STABILIZATION_DELAY = 750;      // ms - plasma stabilization delay
const unsigned long THC_ON_RESTAB_DELAY = 300;      // ms - re-stabilization delay after THC_OFF -> THC_ON
const unsigned long STEP_TIMEOUT = 500;             // ms - step timeout
const unsigned long DEBOUNCE_US = 3;                // us - interrupt debounce

const unsigned long CUT_MOTION_CONFIRM_DELAY = 200;
const unsigned long THC_AFTER_CUT_START_DELAY = 500;
const float CUT_SPEED_HYSTERESIS_RATIO = 0.1f;

// PID timing
const unsigned long PID_INTERVAL_US = 1000;         // us - 1kHz
const uint32_t PID_MAX_SAMPLE_GAP_US = 10000;        // Restart I/D history after a control interruption
const uint32_t Z_RELAY_SETTLE_MS = 20;               // Minimum time for either relay transition

// ============================================================================
// ANTI-DIVE PARAMETERS
// ============================================================================

const unsigned long MAX_ANTI_DIVE_DURATION = 1000;  // ms - stop lift travel and hold after timeout

// Anti-dive activation threshold. Relative to the voltage setpoint so the
// gate scales naturally with plasma cutters that run at higher arc voltages
// (e.g. Hypertherm 45A Sync). A hard minimum keeps small-setpoint setups safe.
const float ANTI_DIVE_THRESHOLD_RATIO = 0.05f;      // 5 % of setpoint
const float ANTI_DIVE_THRESHOLD_MIN   = 5.0f;       // absolute minimum (V)
const uint32_t SPIKE_HOLD_RETURN_MS = 30;           // Continuous time clear of the spike before PID resumes
const float RETURN_THRESHOLD = 3.0f;                // V - deactivation threshold
const uint32_t ANTI_DIVE_RETURN_CONFIRM_MS = 30;     // Require a sustained voltage return
const uint32_t ANTI_DIVE_ARC_OFF_CONFIRM_MS = 300;   // Discard the latch after a confirmed arc end

// Temporal confirmation: ignore short pierce/kerf spikes. 30 ms was too short
// for the energetic pierce transient of a 45 A plasma.
const unsigned long ANTI_DIVE_CONFIRM_MS = 100;     // ms (was 30 ms)

// Emergency Z retract envelope used during anti-dive. Deliberately faster
// than the PID envelope (STEPPER_MAX_SPEED / STEPPER_ACCELERATION) so the
// lift completes in tens of milliseconds — the whole point of anti-dive
// is to outrun the dive itself. The lift HEIGHT is exposed as a build
// flag (ANTI_DIVE_LIFT_MM); speed/accel stay fixed because they are
// safety-critical and shouldn't drift with user tuning.
const float ANTI_DIVE_LIFT_SPEED = 5000.0f;         // steps/s - emergency retract speed
const float ANTI_DIVE_LIFT_ACCEL = 20000.0f;        // steps/s² - aggressive ramp for snappy retract

// Slow-filter convergence gate: number of samples after plasma stabilization
// that must be integrated before anti-dive can arm. 50 * 10 ms = 500 ms.
const int SLOW_FILTER_CONVERGE_SAMPLES = 50;

// Anti-dive ignore period after THC becomes active. The first seconds after
// arc transfer contain energetic pierce/kerf transients and the slow filter
// is still settling; disabling anti-dive during this window avoids false
// lifts. A voltage spike can still hold Z during this window.
const unsigned long ANTI_DIVE_IGNORE_AFTER_START_MS = 2000;  // ms

// ============================================================================
// ANTI-DIVE DISPLAY PARAMETERS
// ============================================================================

const unsigned long ANTI_DIVE_DISPLAY_DURATION = 5000;  // ms - message duration
const unsigned long ANTI_DIVE_BLINK_INTERVAL = 250;     // ms - blink interval

// ============================================================================
// THRESHOLDS & LIMITS
// ============================================================================

const float ARC_THRESHOLD = 10.0f;                  // V - arc detection
const int VOLTAGE_ADC_BITS = 14;
const int VOLTAGE_ADC_MAX = (1 << VOLTAGE_ADC_BITS) - 1;
const float SPEED_CORRECTION = 1.0f;
const unsigned long MIN_STEPS = 20;

// PID limits
const double PID_OUTPUT_MIN = -2500.0;
const double PID_OUTPUT_MAX = 2500.0;
const double PID_WINDUP_MIN = -100.0;
const double PID_WINDUP_MAX = 100.0;

// Parameter limits
const float SETPOINT_MIN = 50.0f;
const float SETPOINT_MAX = 200.0f;
const float CORRECTION_FACTOR_MIN = 0.5f;
const float CORRECTION_FACTOR_MAX = 2.0f;
const float THRESHOLD_RATIO_MIN = 0.0f;
const float THRESHOLD_RATIO_MAX = 1.0f;
const double KP_MAX = 1500.0;
const double KI_MAX = 50.0;
const double KD_MAX = 100.0;

// ============================================================================
// MOTOR PARAMETERS
//
// !!! WARNING !!! READ BEFORE OVERRIDING STEPPER_MAX_SPEED / STEPPER_ACCELERATION
//
// These are NOT generic stepper-tuning numbers. They define the THC's correction
// authority — how fast the Z axis is allowed to chase a plasma voltage transient
// (kerf crossings, edge effects, plate warp). They are intentionally HIGHER than
// the values you would use for a basic Z move (e.g. FluidNC homing/jogging),
// because the THC must out-run normal motion to keep the torch on target.
//
// PID gains (KP / KI / KD) are TIGHTLY COUPLED to these values. If you change
// STEPPER_MAX_SPEED or STEPPER_ACCELERATION, you MUST re-tune the PID from
// scratch. Lowering them caps PID output → the loop saturates → response
// degrades, oscillation, or torch dive. Raising them without retuning Kp can
// produce overshoot and chatter.
//
// A direct 1.8° motor at half step and 8 mm lead uses 50 pulses/mm.
// The same motor at 1/8 step uses 200 pulses/mm. If your Z drive matches the envelope,
// LEAVE THESE ALONE. If you override via build flags, plan a full PID re-tune
// session immediately afterwards — there is no shortcut.
//
// MAX_CUT_SPEED is unit-aware: if you override it, set a value consistent with
// USE_IMPERIAL (IPM vs mm/min). Default is 10000 mm/min or 400 IPM.
// ============================================================================

#ifndef STEPPER_MAX_SPEED
#define STEPPER_MAX_SPEED 5000.0f
#endif

#ifndef STEPPER_ACCELERATION
#define STEPPER_ACCELERATION 5000.0f
#endif

const float STEPPER_DEADZONE = 1.0f;                // V - PID dead zone

// ============================================================================
// FILTERING
// ============================================================================

const int SPEED_FILTER_SIZE = 1;
const int FAST_AVERAGE_SIZE = 15;                   // Rolling-average window for PID input
const int FAST_AVERAGE_TRIM = 2;                    // Reject this many min/max samples from the fast window
const int SLOW_AVERAGE_SIZE = 10;                   // Rolling-average window for slow-filter input
const unsigned long SLOW_SAMPLE_INTERVAL_MS = 10;   // 100 Hz update rate for slow filter
const float INPUT_ALPHA = 0.95f;                    // Fast low-pass
const float ALPHA_SLOW = 0.8f;                      // Slow low-pass
const int N_SLOW = 200;                             // Slow average

// ============================================================================
// LCD
// ============================================================================

#define LCD_I2C_ADDRESS 0x27
#define LCD_COLUMNS 16
#define LCD_ROWS 2
const unsigned long LCD_RECOVERY_HOLD_MS = 2000;

// Custom characters
#define CHAR_ARROW_RIGHT  0   // → drawn after "Act"/"Tgt" when THC is active

// ============================================================================
// NUMBER OF SCREENS
// ============================================================================

const int NB_SCREENS = 8;

#endif // CONFIG_H
