#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <esp_sleep.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <ctype.h>
#include <time.h>
#include <sys/time.h>

// ==================== TUNABLE CONFIGURATION ====================

// Onboard NeoPixel & Hardware I2C Pins (ESP32-H2 SuperMini)
static const uint8_t NEOPIXEL_PIN           = 8;
static const uint8_t I2C_SDA_PIN            = 13;
static const uint8_t I2C_SCL_PIN            = 14;
static const uint32_t I2C_CLOCK_HZ          = 100000UL;
static const uint8_t OLED_I2C_ADDR_7BIT     = 0x3C;
static const uint8_t OLED_CONTRAST_DEFAULT  = 85;
static const uint8_t MPU_ADDR_PRIMARY       = 0x74;
static const uint8_t MPU_ADDR_SECONDARY     = 0x68;

// Mounting Orientation (180 deg rotation in the XY plane)
static const bool ROTATE_IMU_XY_180         = true;

// Power & Loop Rates
static const uint32_t CPU_FREQ_MHZ          = 96;
static const bool ENABLE_LIGHT_SLEEP        = false;
static const float SENSOR_SAMPLE_HZ         = 100.0f;
static const uint32_t SENSOR_PERIOD_US      = (uint32_t)(1000000.0f / SENSOR_SAMPLE_HZ);
static const uint8_t TARGET_FPS             = 30;
static const uint32_t FRAME_PERIOD_MS       = 1000UL / TARGET_FPS;
static const uint32_t SERIAL_DEBUG_MS       = 300UL;

// Calibration & Sensor Fusion
static const uint16_t CALIBRATION_SAMPLES   = 150;
static const uint16_t CALIBRATION_DELAY_MS  = 10;
static const float GRAVITY_MPS2             = 9.80665f;
static const float ACCEL_LSB_PER_G_4G       = 8192.0f;   // +/- 4G range
static const float GYRO_LSB_PER_DPS_500     = 65.5f;     // +/- 500 deg/s range
static const float DEG_TO_RAD_F             = 0.0174532925f;
static const float ACCEL_LPF_ALPHA          = 0.16f;
static const float TILT_ACCEL_ALPHA         = 0.018f;
static const float COMPLEMENTARY_ALPHA      = 0.968f;
static const float SHOCK_LPF_ALPHA          = 0.28f;


// Adaptive engine-vibration learning/filter (MPU6050, 100 Hz host sampling).
// The learner looks for sustained periodic acceleration in roughly 5.5-33 Hz.
static const uint8_t MPU_DLPF_CONFIG             = 0x03;  // 42 Hz gyro / 44 Hz accel
static const uint8_t VIBE_WINDOW_SAMPLES         = 64;
static const uint8_t VIBE_ANALYSE_EVERY          = 10;    // analyse every 100 ms
static const uint8_t VIBE_LAG_MIN                = 3;     // ~33 Hz at 100 Hz sampling
static const uint8_t VIBE_LAG_MAX                = 18;    // ~5.6 Hz at 100 Hz sampling
static const float VIBE_BASELINE_ALPHA           = 0.12f;
static const float VIBE_MIN_RMS_MPS2             = 0.045f;
static const float VIBE_MIN_AUTOCORRELATION      = 0.52f;
static const float VIBE_NOTCH_Q                  = 3.0f;

// Longitudinal acceleration integration for a persistent cruise-speed effect.
// This is a relative speed estimate (m/s), not a substitute for GPS/wheel speed.
static const float SPEED_ACCEL_FILTER_RATE       = 18.0f;   // smooth residual vibration/noise
static const float SPEED_ACCEL_DEADBAND_MPS2     = 0.10f;   // suppress integration of tiny residuals
static const float SPEED_BIAS_LEARN_RATE         = 0.18f;   // learn bias only when near a stop
static const float SPEED_BIAS_LEARN_MAX_MPS2     = 0.20f;
static const float SPEED_STATIONARY_MAX_MPS      = 0.55f;
static const float SPEED_MAX_ESTIMATE_MPS        = 60.0f;
static const float SPEED_MEMORY_LEAK_PER_SEC     = 0.0008f; // slow drift control during steady cruise
static const float SPEED_VISUAL_START_MPS        = 0.8f;
static const float SPEED_VISUAL_FULL_MPS         = 18.0f;

// Tuned Thresholds (Master Sens: 1.70x | Bubble Hold: 1.8x)
static const float CORNERING_DEADBAND_G     = 0.014f;
static const float CORNERING_FULL_G         = 0.033f;
static const float BEND_EYE_HIT_MIN_INT     = 0.080f;
static const float SHARP_CORNER_TRIG_G      = 0.07f;
static const float SHARP_CORNER_REL_G       = 0.06f;

static const float BRAKE_START_G            = 0.017f;
static const float BRAKE_FULL_G             = 0.056f;
static const float HIGH_BRAKE_TRIG_G        = 0.073f;
static const float SUDDEN_BRAKE_REL_G       = 0.06f;

static const float ACCEL_START_G            = 0.014f;
static const float ACCEL_FULL_G             = 0.035f;
static const float HIGH_ACCEL_TRIG_G        = 0.065f;
static const float ACCEL_REL_G              = 0.02f;

static const float BUMP_SHOCK_TRIG_MPS2     = 2.471f;
static const float BUMP_SHOCK_REL_MPS2      = 1.235f;

// Bubble Hold Multiplier
static const float BUBBLE_HOLD_MUL          = 1.8f;

// Motion Sickness
static const float SICKNESS_GAIN_PER_SEC    = 0.14f;
static const float SICKNESS_DECAY_PER_SEC   = 0.060f;
static const float SICKNESS_DIZZY_TRIG      = 0.56f;
static const float SICKNESS_DIZZY_REL       = 0.34f;
static const float SICKNESS_RECOVER_NOTE    = 0.14f;

// Dust, Leaves & Pet Head Shake ("bl bl bl")
static const uint8_t MAX_DEBRIS_COUNT       = 7;
static const float STEADY_SPAWN_MIN_SEC     = 1.40f;
static const float STEADY_SPAWN_MAX_SEC     = 2.50f;
static const float BEND_SPAWN_MIN_SEC       = 0.34f;
static const float BEND_SPAWN_MAX_SEC       = 0.68f;
static const float EYE_HIT_RADIUS_PX        = 15.0f;
static const float PET_SHAKE_DECAY_RATE     = 3.7f;
static const float PET_SHAKE_FREQ_RAD_S     = 62.0f;

// Wake-Up Sequence Timing
static const float WAKE_DURATION_SEC        = 4.20f;

// Debounce & Cooldown Timers (ms)
static const uint32_t COOLDOWN_BUMP_MS        = 1200UL;
static const uint32_t COOLDOWN_BRAKE_MS       = 1450UL;
static const uint32_t COOLDOWN_ACCEL_MS       = 1500UL;
static const uint32_t COOLDOWN_SHARP_TURN_MS  = 1700UL;
static const uint32_t COOLDOWN_BUBBLE_MS      = 2050UL;
static const uint32_t COOLDOWN_HEAD_SHAKE_MS  = 2500UL;
static const uint32_t COOLDOWN_EYE_HIT_MS     = 620UL;
static const uint32_t COOLDOWN_WAKE_MS        = 4500UL;

// Niko Companion BLE identity
static const char* NIKO_DEVICE_NAME          = "Niko";

// Master switch temporarily bypassed for this build.
// Set NIKO_POWER_SWITCH_ENABLED to 1 when the physical switch is installed.
#define NIKO_POWER_SWITCH_ENABLED 0
static const uint8_t NIKO_POWER_SWITCH_PIN   = 10;
static const uint32_t NIKO_SWITCH_DEBOUNCE_MS = 700UL;
static const uint32_t NIKO_DESK_RETURN_MS    = 10000UL; // Car -> desk after 10 s without vehicle evidence
static const uint32_t NIKO_MODE_SCALE_MS     = 520UL;   // Smooth desk/car face-size transition
// Desk interaction thresholds (gyro in rad/s, linear acceleration in m/s^2).
// Values below the engage thresholds are treated as sensor noise.
static const float NIKO_DESK_GYRO_ENGAGE_RAD  = 0.10f;
static const float NIKO_DESK_ACCEL_ENGAGE     = 0.30f;
static const float NIKO_CAR_GYRO_TRIGGER_RAD  = 0.72f;
static const float NIKO_CAR_ACCEL_TRIGGER     = 2.60f;
static const float NIKO_CAR_MOTION_GYRO_RAD   = 0.18f;
static const float NIKO_CAR_MOTION_ACCEL      = 0.62f;
static const uint32_t NIKO_CAR_TRIGGER_HOLD_MS = 110UL;

// ==================== RANDOMIZED PHRASE POOLS ====================

static const char* const PHRASES_HIGH_BRAKE[] = {
  "ooh it was hard",
  "whoa hard stop!",
  "oof that braked!",
  "hold on tight!"
};
static const uint8_t COUNT_HIGH_BRAKE = sizeof(PHRASES_HIGH_BRAKE) / sizeof(PHRASES_HIGH_BRAKE[0]);

static const char* const PHRASES_SOFT_BRAKE[] = {
  "slowing down!",
  "easy on brakes",
  "ohh we stopping?"
};
static const uint8_t COUNT_SOFT_BRAKE = sizeof(PHRASES_SOFT_BRAKE) / sizeof(PHRASES_SOFT_BRAKE[0]);

static const char* const PHRASES_HIGH_ACCEL[] = {
  "need for speed!",
  "zoom zoom zoom!",
  "rocket mode on!",
  "we flying now!!"
};
static const uint8_t COUNT_HIGH_ACCEL = sizeof(PHRASES_HIGH_ACCEL) / sizeof(PHRASES_HIGH_ACCEL[0]);

static const char* const PHRASES_SOFT_ACCEL[] = {
  "here we go!",
  "ohhh moving!",
  "off we roll~"
};
static const uint8_t COUNT_SOFT_ACCEL = sizeof(PHRASES_SOFT_ACCEL) / sizeof(PHRASES_SOFT_ACCEL[0]);

static const char* const PHRASES_SHARP_TURN[] = {
  "ahhhh bendy!!",
  "leaning hard!",
  "sidways we go!",
  "woah sharp turn!"
};
static const uint8_t COUNT_SHARP_TURN = sizeof(PHRASES_SHARP_TURN) / sizeof(PHRASES_SHARP_TURN[0]);

static const char* const PHRASES_BUMP[] = {
  "boing!!",
  "bumbly road!",
  "hop hop hop!",
  "thump!"
};
static const uint8_t COUNT_BUMP = sizeof(PHRASES_BUMP) / sizeof(PHRASES_BUMP[0]);

static const char* const PHRASES_DIZZY[] = {
  "spinning mood...",
  "wobbly head...",
  "too much twist!"
};
static const uint8_t COUNT_DIZZY = sizeof(PHRASES_DIZZY) / sizeof(PHRASES_DIZZY[0]);

static const char* const PHRASES_RECOVER[] = {
  "back on track!",
  "im okay now~",
  "steady again!"
};
static const uint8_t COUNT_RECOVER = sizeof(PHRASES_RECOVER) / sizeof(PHRASES_RECOVER[0]);

static const char* const PHRASES_EYE_HIT[] = {
  "leaf in eye!",
  "dust poke!!",
  "watch the wind!",
  "hey! my eye!"
};
static const uint8_t COUNT_EYE_HIT = sizeof(PHRASES_EYE_HIT) / sizeof(PHRASES_EYE_HIT[0]);

static const char* const PHRASES_HEAD_SHAKE[] = {
  "bl bl bl!",
  "brrr shake!",
  "blblblbl!"
};
static const uint8_t COUNT_HEAD_SHAKE = sizeof(PHRASES_HEAD_SHAKE) / sizeof(PHRASES_HEAD_SHAKE[0]);

static const char* const PHRASES_WAKE_UP[] = {
  "good morning!",
  "up and at em!",
  "mmh.. awake!",
  "let's roll!"
};
static const uint8_t COUNT_WAKE_UP = sizeof(PHRASES_WAKE_UP) / sizeof(PHRASES_WAKE_UP[0]);

static const char* const PHRASES_IDLE_HAPPY[] = {
  "yayyy!",
  "so cozy~",
  "good vibes!",
  "whee!"
};
static const uint8_t COUNT_IDLE_HAPPY = sizeof(PHRASES_IDLE_HAPPY) / sizeof(PHRASES_IDLE_HAPPY[0]);

// ==================== HARDWARE & STATE ====================

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);
// Niko Companion V1: private BLE UART-like service (no Chronos dependency).
static const char* NIKO_BLE_SERVICE_UUID = "7b7e0001-7a5d-4f3b-9d1a-6c8e2f4a1000";
static const char* NIKO_BLE_RX_UUID      = "7b7e0002-7a5d-4f3b-9d1a-6c8e2f4a1000";
static BLEServer* nikoBleServer = nullptr;
static BLECharacteristic* nikoBleRx = nullptr;
static bool nikoBleAdvertisingRestart = false;
bool mpuAvailable = false;
uint8_t mpuActiveAddr = 0;
uint8_t mpuChipId = 0xFF;
bool oledAvailable = false;
uint32_t mpuReadErrors = 0;
uint32_t mpuConsecutiveErrors = 0;

enum PokeMochiMood : uint8_t {
  MOOD_CALM = 0,
  MOOD_HAPPY,
  MOOD_JOY,
  MOOD_CURIOUS,
  MOOD_CONFUSED,
  MOOD_SURPRISED,
  MOOD_SLEEPY,
  MOOD_GRUMPY,
  MOOD_DIZZY,
  MOOD_SCARED,
  MOOD_EXCITED,
  MOOD_RECOVERING,
  MOOD_WAKING
};

enum DebrisType : uint8_t {
  DEBRIS_DUST = 0,
  DEBRIS_LEAF
};

enum NikoBleAlertType : uint8_t {
  NKO_ALERT_NONE = 0,
  NKO_ALERT_CALL,
  NKO_ALERT_WA,
  NKO_ALERT_SMS,
  NKO_ALERT_TELEGRAM,
  NKO_ALERT_MESSENGER,
  NKO_ALERT_INSTAGRAM,
  NKO_ALERT_DISCORD,
  NKO_ALERT_APP
};

enum NikoTakeoverPhase : uint8_t {
  NKO_PHASE_NONE = 0,
  NKO_PHASE_FADE_OUT,
  NKO_PHASE_ICON_SPLASH,
  NKO_PHASE_FADE_TO_ALERT,
  NKO_PHASE_ALERT_ACTIVE,
  NKO_PHASE_ALERT_FADE_OUT,
  NKO_PHASE_CALL_CONNECTED,
  NKO_PHASE_CALL_ENDED,
  NKO_PHASE_FADE_RETURN
};

struct NikoBleAlertItem {
  NikoBleAlertType type = NKO_ALERT_NONE;
  char sender[24];
  char msg[64];
};

struct NikoTakeoverState {
  bool active = false;
  NikoTakeoverPhase phase = NKO_PHASE_NONE;
  float phaseAge = 0.0f;
  float holdSec = 3.4f;
  float marquee = 0.0f;
  NikoBleAlertItem current;
  NikoBleAlertItem queue[5];
  uint8_t queueCount = 0;
};

struct NikoTuneCfg {
  float overall    = 1.0f;             // 'o' overall sensitivity multiplier
  float accelTrig  = HIGH_ACCEL_TRIG_G;    // 'a' acceleration trigger G
  float brakeTrig  = HIGH_BRAKE_TRIG_G;    // 'b' brake trigger G
  float bendFull   = CORNERING_FULL_G;     // 'c' bend/cornering full G
  float sharpTrig  = SHARP_CORNER_TRIG_G;  // 's' sharp bend trigger G
  float bumpTrig   = BUMP_SHOCK_TRIG_MPS2; // 'u' bump shock m/s^2
  float bubbleHold = BUBBLE_HOLD_MUL;      // 'd' speech bubble delay multiplier
  float alertHold  = 3.4f;                 // 't' notification hold seconds
};

struct RawIMU {
  float ax = 0.0f, ay = 0.0f, az = GRAVITY_MPS2;
  float gx = 0.0f, gy = 0.0f, gz = 0.0f;
  bool valid = false;
};


// Online engine-vibration profile and adaptive notch-filter history.
// It learns a recurring vibration frequency at runtime; no training file or
// extra library is required. Global storage is zero-initialized at boot.
struct AdaptiveVibrationFilter {
  struct BiquadState {
    float x1, x2, y1, y2;
  };

  struct BiquadCoeffs {
    float b0, b1, b2, a1, a2;
    bool valid;
  };

  bool seeded;
  bool active;
  float baselineX, baselineY, baselineZ;
  float hpX[VIBE_WINDOW_SAMPLES];
  float hpY[VIBE_WINDOW_SAMPLES];
  float hpZ[VIBE_WINDOW_SAMPLES];
  uint8_t writeIndex;
  uint8_t sampleCount;
  uint8_t analyseDivider;
  uint8_t pendingWindows;
  float pendingFreqHz;
  float learnedFreqHz;
  float confidence;
  float vibrationRms;
  BiquadState fundamental[6];
  BiquadState harmonic[6];
};

struct MotionState {
  float biasAx = 0.0f, biasAy = 0.0f, biasAz = 0.0f;
  float biasGx = 0.0f, biasGy = 0.0f, biasGz = 0.0f;
  float pitchRad = 0.0f;
  float rollRad = 0.0f;
  float lpfAx = 0.0f, lpfAy = 0.0f, lpfAz = GRAVITY_MPS2;
  float zFastBase = GRAVITY_MPS2;
  float lateralG = 0.0f;
  float longitudinalG = 0.0f;
  float verticalShockMps2 = 0.0f;
  float corneringIntensity = 0.0f;
  float brakingIntensity = 0.0f;
  float accelIntensity = 0.0f;          // combined acceleration/cruise visual intensity
  float accelEventIntensity = 0.0f;     // acceleration-only intensity for event detection
  float speedAccelFilteredMps2 = 0.0f;
  float speedAccelBiasMps2 = 0.0f;
  float speedAccelPreviousMps2 = 0.0f;
  float estimatedSpeedMps = 0.0f;        // integrated forward-speed estimate
  float speedVisualIntensity = 0.0f;
  bool speedIntegratorSeeded = false;
  float motionSickness = 0.0f;
  bool sharpTurnLatched = false;
  bool suddenBrakeLatched = false;
  bool highAccelLatched = false;
  bool bumpLatched = false;
  bool dizzyLatched = false;
};

struct DebrisMote {
  bool active = false;
  DebrisType type = DEBRIS_DUST;
  float x = 0.0f, y = 0.0f;
  float vx = 0.0f, vy = 0.0f;
  float phase = 0.0f, rate = 4.6f;
  int8_t targetEye = 0;
  bool canHitEye = false;
};

struct BubbleNote {
  bool active = false;
  char text[22];
  float progress = 0.0f;
  float ageSec = 0.0f;
  float durationSec = 1.6f;
  float bobPhase = 0.0f;
  int8_t sideSign = 1;
};

struct PokeMochiRig {
  PokeMochiMood mood = MOOD_CALM;
  uint32_t moodUntilMs = 0;

  bool wakingUp = false;
  float wakeAgeSec = 0.0f;

  float eyeOpenL = 1.0f, eyeOpenR = 1.0f;
  float gazeX = 0.0f, gazeY = 0.0f;
  float joyArcL = 0.0f, joyArcR = 0.0f;
  float browRaise = 0.0f;
  float cheekPuff = 0.0f;
  float mouthOpen = 0.14f, mouthSmile = 0.45f, mouthRound = 0.0f, mouthWidth = 0.72f;
  float mouthAnimPhase = 0.0f;

  float shiftX = 0.0f, shiftY = 0.0f;
  float faceScale = 1.0f;
  float squash = 0.0f;
  float earTiltL = 0.0f, earTiltR = 0.0f;
  float bouncePhase = 0.0f, bounceAmp = 0.0f;
  float breathPhase = 0.0f;
  float dizzySpin = 0.0f;

  bool shaking = false;
  float shakePhase = 0.0f;
  float shakeAmp = 0.0f;
  uint8_t bendHits = 0;
  float hitTimerL = 0.0f, hitTimerR = 0.0f;

  bool blinking = false;
  float blinkTimerSec = 2.8f;
  float blinkProg = 0.0f;
  bool doubleBlink = false;

  float lookTimerSec = 1.5f;
  uint8_t lookStep = 0;
  float targetGazeX = 0.0f, targetGazeY = 0.0f;
  float idleTimerSec = 3.5f;
  float debrisTimerSec = 1.2f;

  DebrisMote debris[MAX_DEBRIS_COUNT];
  BubbleNote bubble;

  uint32_t lastBumpMs = 0;
  uint32_t lastBrakeMs = 0;
  uint32_t lastAccelMs = 0;
  uint32_t lastSharpMs = 0;
  uint32_t lastBubbleMs = 0;
  uint32_t lastShakeMs = 0;
  uint32_t lastHitMs = 0;
  uint32_t lastWakeMs = 0;
};

RawIMU rawImu;
AdaptiveVibrationFilter imuNoise;
MotionState motion;
PokeMochiRig rig;
NikoTakeoverState nikoTakeover;
NikoTuneCfg nikoCfg;
Preferences nikoPrefs;
#include "niko_vibes.h"
bool nikoShowCommand(const char* c);
bool nikoShowFace(int cx, int cy, float sc);

enum NikoOperatingMode : uint8_t { NIKO_MODE_DESK = 0, NIKO_MODE_VEHICLE };
static NikoOperatingMode nikoMode = NIKO_MODE_DESK;
static uint32_t nikoModeSinceMs = 0;
static uint32_t nikoLastVehicleEvidenceMs = 0;
static bool nikoVehicleEvidenceSeen = false;
static float nikoModeScaleFrom = 0.70f;
static float nikoModeScaleTo = 0.70f;
static uint32_t nikoModeScaleStartMs = 0;
static uint32_t nikoSwitchHighSinceMs = 0;
static uint32_t nikoDeskPageSinceMs = 0;
static uint32_t nikoDeskMoodAtMs = 0;
static uint8_t nikoDeskPage = 0; // 0 = clock, 1 = existing animated face
static float nikoMotionEnergy = 0.0f;
static float nikoGyroEnergy = 0.0f;
static float nikoDeskInteractionBoost = 0.0f;
static float nikoDeskGestureX = 0.0f;
static float nikoDeskGestureY = 0.0f;
static uint32_t nikoCarTriggerSinceMs = 0;
static bool nikoClockValid = false;
static const char* NIKO_PREF_NAMESPACE = "nikoTune";
static const uint32_t NIKO_PREF_VERSION = 1UL;

bool nikoBleConnected = false;
String nikoBleRxLine;
bool nikoHudEnabled = false;
char serialLineBuf[160];
size_t serialLineLen = 0;

uint32_t lastSensorUs = 0;
uint32_t lastFrameMs = 0;
uint32_t lastSerialMs = 0;
uint32_t rng = 0x504F4B45u;

static const uint8_t NIKO_BAYER4[4][4] = {
  {  0,  8,  2, 10 },
  { 12,  4, 14,  6 },
  {  3, 11,  1,  9 },
  { 15,  7, 13,  5 }
};

// ==================== HELPERS & DIAGNOSTICS ====================

static inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static inline int clampi(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static inline float lerpf(float a, float b, float t) {
  return a + (b - a) * t;
}

static inline float smooth01(float x) {
  x = clampf(x, 0.0f, 1.0f);
  return x * x * (3.0f - 2.0f * x);
}

static inline float expAlpha(float ratePerSec, float dtSec) {
  if (dtSec <= 0.0f) return 0.0f;
  return 1.0f - expf(-ratePerSec * dtSec);
}

static inline int sx(int center, float offset, float scale) {
  return center + (int)roundf(offset * scale);
}

static inline float nikoEff(float baseVal, float baseTrig, float cfgTrig) {
  float ov = fmaxf(nikoCfg.overall, 0.25f);
  float ratio = cfgTrig / fmaxf(baseTrig, 0.0001f);
  return (baseVal * ratio) / ov;
}

static uint32_t nextRand() {
  rng ^= rng << 13;
  rng ^= rng >> 17;
  rng ^= rng << 5;
  return rng;
}

static float randRange(float lo, float hi) {
  float u = (float)(nextRand() & 0x00FFFFFFu) / (float)0x01000000u;
  return lo + (hi - lo) * u;
}

static const char* pickRandomPhrase(const char* const* pool, uint8_t count) {
  if (!pool || count == 0) return "";
  return pool[nextRand() % count];
}

static bool isBendingNow() {
  return mpuAvailable && (motion.corneringIntensity >= BEND_EYE_HIT_MIN_INT);
}

static const char* i2cErrorStr(uint8_t err) {
  switch (err) {
    case 0: return "OK (ACK)";
    case 1: return "ERR: Data too long";
    case 2: return "ERR: NACK on address";
    case 3: return "ERR: NACK on data";
    case 4: return "ERR: Other/Bus fault";
    case 5: return "ERR: Timeout";
    default: return "ERR: Unknown";
  }
}

void scanI2CBus() {
  Serial.println(F("\n[I2C] === Scanning I2C Bus ==="));
  Serial.print(F("[I2C] SDA: GPIO "));
  Serial.print(I2C_SDA_PIN);
  Serial.print(F(" | SCL: GPIO "));
  Serial.print(I2C_SCL_PIN);
  Serial.print(F(" | Clock: "));
  Serial.print(I2C_CLOCK_HZ / 1000UL);
  Serial.println(F(" kHz"));

  uint8_t foundCount = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      Serial.print(F("[I2C] Found device at 0x"));
      if (addr < 16) Serial.print('0');
      Serial.print(addr, HEX);
      if (addr == OLED_I2C_ADDR_7BIT) Serial.print(F(" (SH1106 OLED Display)"));
      else if (addr == MPU_ADDR_PRIMARY) Serial.print(F(" (IMU Primary)"));
      else if (addr == MPU_ADDR_SECONDARY) Serial.print(F(" (IMU Secondary)"));
      Serial.println();
      foundCount++;
    }
  }
  Serial.print(F("[I2C] Devices found: "));
  Serial.println(foundCount);
  Serial.println(F("[I2C] =========================\n"));
}

bool verifyOLED() {
  Wire.beginTransmission(OLED_I2C_ADDR_7BIT);
  uint8_t err = Wire.endTransmission();
  Serial.print(F("[I2C-OLED] Ping 0x"));
  Serial.print(OLED_I2C_ADDR_7BIT, HEX);
  Serial.print(F(" -> "));
  Serial.println(i2cErrorStr(err));
  return (err == 0);
}

static inline void safePixel(int x, int y, uint8_t col = 1) {
  if (x >= 0 && x < 128 && y >= 0 && y < 64) {
    u8g2.setDrawColor(col);
    u8g2.drawPixel(x, y);
    u8g2.setDrawColor(1);
  }
}

static void drawCleanRect(int x, int y, int w, int h, bool fill, uint8_t col = 1) {
  if (w <= 0 || h <= 0) return;
  if (x >= 128 || y >= 64 || (x + w) <= 0 || (y + h) <= 0) return;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > 128) w = 128 - x;
  if (y + h > 64) h = 64 - y;
  if (w <= 0 || h <= 0) return;

  u8g2.setDrawColor(col);
  if (fill) u8g2.drawBox(x, y, w, h);
  else u8g2.drawFrame(x, y, w, h);
  u8g2.setDrawColor(1);
}

static void drawAALine(int x0, int y0, int x1, int y1, uint8_t col = 1, bool softEdges = true) {
  u8g2.setDrawColor(col);
  int dx = abs(x1 - x0);
  int sxStep = (x0 < x1) ? 1 : -1;
  int dy = -abs(y1 - y0);
  int syStep = (y0 < y1) ? 1 : -1;
  int err = dx + dy;
  int step = 0;

  while (true) {
    if (x0 >= 0 && x0 < 128 && y0 >= 0 && y0 < 64) {
      u8g2.drawPixel(x0, y0);
      if (softEdges && ((step & 1) == 0)) {
        if (abs(dy) > dx) {
          if (x0 + 1 < 128) u8g2.drawPixel(x0 + 1, y0);
        } else {
          if (y0 + 1 < 64) u8g2.drawPixel(x0, y0 + 1);
        }
      }
    }
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sxStep;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += syStep;
    }
    step++;
  }
  u8g2.setDrawColor(1);
}

static void drawAACurve(float x0, float y0, float cx, float cy, float x1, float y1, int thickness = 1) {
  u8g2.setDrawColor(1);
  const int steps = 15;
  int prevX = clampi((int)roundf(x0), 0, 127);
  int prevY = clampi((int)roundf(y0), 0, 63);

  for (int i = 1; i <= steps; i++) {
    float t = (float)i / (float)steps;
    float u = 1.0f - t;
    float px = u * u * x0 + 2.0f * u * t * cx + t * t * x1;
    float py = u * u * y0 + 2.0f * u * t * cy + t * t * y1;
    int ix = clampi((int)roundf(px), 0, 127);
    int iy = clampi((int)roundf(py), 0, 63);

    u8g2.drawLine(prevX, prevY, ix, iy);
    if (thickness >= 2 && iy + 1 < 64) {
      u8g2.drawLine(prevX, min(prevY + 1, 63), ix, iy + 1);
      if ((i & 1) == 0 && iy - 1 >= 0) {
        u8g2.drawPixel(ix, iy - 1);
      }
    } else if ((i & 1) == 1 && iy + 1 < 64) {
      u8g2.drawPixel(ix, iy + 1);
    }

    prevX = ix;
    prevY = iy;
  }
}

static const char* moodLabel(PokeMochiMood m) {
  switch (m) {
    case MOOD_CALM:       return "CALM";
    case MOOD_HAPPY:      return "HAPPY";
    case MOOD_JOY:        return "JOY";
    case MOOD_CURIOUS:    return "CURIOUS";
    case MOOD_CONFUSED:   return "CONFUSED";
    case MOOD_SURPRISED:  return "SURPRISED";
    case MOOD_SLEEPY:     return "SLEEPY";
    case MOOD_GRUMPY:     return "GRUMPY";
    case MOOD_DIZZY:      return "DIZZY";
    case MOOD_SCARED:     return "SCARED";
    case MOOD_EXCITED:    return "EXCITED";
    case MOOD_RECOVERING: return "RECOVERING";
    case MOOD_WAKING:     return "WAKING";
    default:              return "CALM";
  }
}

// ==================== THOUGHT BUBBLES & REACTIONS ====================

void showBubble(const char* txt, float durSec, uint32_t nowMs, bool force = false) {
  if (!txt || txt[0] == '\0') return;
  if (!force && (nowMs - rig.lastBubbleMs) < COOLDOWN_BUBBLE_MS) return;

  strlcpy(rig.bubble.text, txt, sizeof(rig.bubble.text));
  rig.bubble.durationSec = durSec * nikoCfg.bubbleHold;
  rig.bubble.ageSec = 0.0f;
  rig.bubble.progress = 0.09f;
  rig.bubble.active = true;
  rig.bubble.sideSign = (rig.shiftX > 1.5f) ? -1 : ((rig.shiftX < -1.5f) ? 1 : ((nextRand() & 1u) ? 1 : -1));
  rig.lastBubbleMs = nowMs;

  Serial.print(F("[BUBBLE] \""));
  Serial.print(rig.bubble.text);
  Serial.print(F("\" ("));
  Serial.print(rig.bubble.durationSec, 1);
  Serial.println(F("s)"));
}

void updateBubble(float dtSec) {
  if (!rig.bubble.active) return;
  rig.bubble.ageSec += dtSec;
  rig.bubble.bobPhase += dtSec * 1.9f;

  const float popSec = 0.22f;
  const float fadeSec = 0.34f;
  float tot = rig.bubble.durationSec;

  if (rig.bubble.ageSec < popSec) {
    rig.bubble.progress = clampf(smooth01(rig.bubble.ageSec / popSec), 0.0f, 1.0f);
  } else if (rig.bubble.ageSec > (tot - fadeSec)) {
    rig.bubble.progress = smooth01((tot - rig.bubble.ageSec) / fadeSec);
  } else {
    rig.bubble.progress = 1.0f;
  }

  if (rig.bubble.ageSec >= tot) {
    rig.bubble.active = false;
    rig.bubble.progress = 0.0f;
  }
}

void setMood(PokeMochiMood nextMood, uint32_t holdMs, uint32_t nowMs) {
  if (rig.mood != nextMood) {
    Serial.print(F("[STATE] Mood: "));
    Serial.print(moodLabel(rig.mood));
    Serial.print(F(" -> "));
    Serial.print(moodLabel(nextMood));
    Serial.print(F(" (hold "));
    Serial.print(holdMs);
    Serial.println(F("ms)"));
  }
  if (rig.mood != nextMood || (nowMs + holdMs) > rig.moodUntilMs) {
    rig.mood = nextMood;
    rig.moodUntilMs = nowMs + holdMs;
  }
}

void startWakeUpAnimation(uint32_t nowMs, bool force = false) {
  if (!force && (nowMs - rig.lastWakeMs) < COOLDOWN_WAKE_MS) return;
  rig.wakingUp = true;
  rig.wakeAgeSec = 0.0f;
  rig.lastWakeMs = nowMs;
  rig.eyeOpenL = 0.12f;
  rig.eyeOpenR = 0.12f;
  Serial.println(F("[EVENT] Wake-up sequence started"));
  setMood(MOOD_WAKING, (uint32_t)(WAKE_DURATION_SEC * 1000.0f) + 300UL, nowMs);
  showBubble(pickRandomPhrase(PHRASES_WAKE_UP, COUNT_WAKE_UP), 2.10f, nowMs, true);
}

void startPetHeadShake(float amp, uint32_t nowMs, bool force = false) {
  if (!force && (nowMs - rig.lastShakeMs) < COOLDOWN_HEAD_SHAKE_MS) return;
  rig.wakingUp = false;
  rig.shaking = true;
  rig.shakePhase = 0.0f;
  rig.shakeAmp = clampf(amp, 0.65f, 1.15f);
  rig.bendHits = 0;
  rig.lastShakeMs = nowMs;

  Serial.print(F("[EVENT] Pet head shake triggered (amp="));
  Serial.print(rig.shakeAmp, 2);
  Serial.println(F(")"));

  setMood(MOOD_CONFUSED, 950UL, nowMs);
  showBubble(pickRandomPhrase(PHRASES_HEAD_SHAKE, COUNT_HEAD_SHAKE), 1.25f, nowMs, true);
}

void onBendDebrisEyeHit(int8_t eyeSign, uint32_t nowMs) {
  if (eyeSign < 0) rig.hitTimerL = 0.36f;
  else rig.hitTimerR = 0.36f;

  rig.bendHits++;
  rig.blinking = true;
  rig.blinkProg = 0.16f;

  Serial.print(F("[EVENT] Debris hit "));
  Serial.print((eyeSign < 0) ? F("LEFT") : F("RIGHT"));
  Serial.print(F(" eye (hits="));
  Serial.print(rig.bendHits);
  Serial.println(F(")"));

  if ((nowMs - rig.lastHitMs) >= COOLDOWN_EYE_HIT_MS) {
    rig.lastHitMs = nowMs;
    setMood((motion.corneringIntensity > 0.65f) ? MOOD_SCARED : MOOD_SURPRISED, 820UL, nowMs);
    showBubble(pickRandomPhrase(PHRASES_EYE_HIT, COUNT_EYE_HIT), 1.20f, nowMs);
  }

  if (rig.bendHits >= 2) {
    startPetHeadShake(1.0f, nowMs, false);
  }
}

// ==================== DUST & LEAVES STREAM ====================

void spawnDebris(bool bending) {
  for (uint8_t i = 0; i < MAX_DEBRIS_COUNT; i++) {
    if (!rig.debris[i].active) {
      bool fromLeft = ((nextRand() & 1u) == 0u);
      bool leaf = ((nextRand() % 100u) < 48u);
      bool hitEye = bending && ((nextRand() % 100u) < 68u);

      rig.debris[i].active = true;
      rig.debris[i].type = leaf ? DEBRIS_LEAF : DEBRIS_DUST;
      rig.debris[i].x = fromLeft ? -3.0f : 130.0f;

      if (hitEye) {
        rig.debris[i].y = randRange(27.0f, 40.0f);
        rig.debris[i].targetEye = (motion.lateralG >= 0.0f) ? -1 : 1;
        rig.debris[i].canHitEye = true;
      } else {
        rig.debris[i].y = (nextRand() & 1u) ? randRange(2.0f, 9.0f) : randRange(56.0f, 62.0f);
        rig.debris[i].targetEye = 0;
        rig.debris[i].canHitEye = false;
      }

      float spd = bending ? randRange(32.0f, 52.0f) : randRange(13.0f, 24.0f);
      rig.debris[i].vx = fromLeft ? spd : -spd;
      rig.debris[i].vy = randRange(-2.2f, 2.2f);
      rig.debris[i].phase = randRange(0.0f, 6.2831853f);
      rig.debris[i].rate = bending ? randRange(8.0f, 12.5f) : randRange(3.6f, 6.0f);
      return;
    }
  }
}

void updateDebris(float dtSec, uint32_t nowMs) {
  bool bending = isBendingNow();

  rig.debrisTimerSec -= dtSec;
  if (rig.debrisTimerSec <= 0.0f) {
    rig.debrisTimerSec = bending
                           ? randRange(BEND_SPAWN_MIN_SEC, BEND_SPAWN_MAX_SEC)
                           : randRange(STEADY_SPAWN_MIN_SEC, STEADY_SPAWN_MAX_SEC);
    spawnDebris(bending);
  }

  float cx = 64.0f + rig.shiftX;
  float cy = 38.0f + rig.shiftY;
  float leftEyeX = cx - 16.0f * rig.faceScale;
  float rightEyeX = cx + 16.0f * rig.faceScale;
  float eyeY = cy - 2.0f * rig.faceScale;

  for (uint8_t i = 0; i < MAX_DEBRIS_COUNT; i++) {
    DebrisMote &d = rig.debris[i];
    if (!d.active) continue;

    if (!bending) {
      d.canHitEye = false;
      d.targetEye = 0;
    }

    d.phase += d.rate * dtSec;

    if (d.canHitEye && d.targetEye != 0) {
      float tx = (d.targetEye < 0) ? leftEyeX : rightEyeX;
      if (fabsf(tx - d.x) < 42.0f && fabsf(tx - d.x) > 2.0f) {
        d.vy = lerpf(d.vy, (eyeY - d.y) * 2.7f, expAlpha(5.6f, dtSec));
      }
    }

    float waveY = sinf(d.phase) * (bending ? 8.5f : 3.0f);
    d.x += d.vx * dtSec;
    d.y += (d.vy + waveY) * dtSec;

    if (d.canHitEye && bending) {
      if (hypotf(d.x - leftEyeX, d.y - eyeY) <= EYE_HIT_RADIUS_PX) {
        d.canHitEye = false;
        d.vx = fabsf(d.vx) * 0.58f + 12.0f;
        d.vy = -14.0f;
        onBendDebrisEyeHit(-1, nowMs);
      } else if (hypotf(d.x - rightEyeX, d.y - eyeY) <= EYE_HIT_RADIUS_PX) {
        d.canHitEye = false;
        d.vx = -(fabsf(d.vx) * 0.58f + 12.0f);
        d.vy = -14.0f;
        onBendDebrisEyeHit(1, nowMs);
      }
    }

    if (d.x < -8.0f || d.x > 135.0f || d.y < -8.0f || d.y > 71.0f) {
      d.active = false;
    }
  }
}

// ==================== DIRECT WIRE MPU6050 / COMPATIBLE IMU PIPELINE ====================

bool writeMpuReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

uint8_t readMpuReg(uint8_t addr, uint8_t reg, uint8_t &err) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  err = Wire.endTransmission(false);
  if (err != 0) return 0xFF;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) {
    err = 6;
    return 0xFF;
  }
  return Wire.read();
}

bool readRawMpuBurst(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(mpuActiveAddr);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom(mpuActiveAddr, (uint8_t)14) != 14) return false;

  int16_t rawAx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAy = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAz = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read(); // Skip temperature bytes
  int16_t rawGx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawGy = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawGz = (int16_t)((Wire.read() << 8) | Wire.read());

  ax = ((float)rawAx / ACCEL_LSB_PER_G_4G) * GRAVITY_MPS2;
  ay = ((float)rawAy / ACCEL_LSB_PER_G_4G) * GRAVITY_MPS2;
  az = ((float)rawAz / ACCEL_LSB_PER_G_4G) * GRAVITY_MPS2;

  gx = ((float)rawGx / GYRO_LSB_PER_DPS_500) * DEG_TO_RAD_F;
  gy = ((float)rawGy / GYRO_LSB_PER_DPS_500) * DEG_TO_RAD_F;
  gz = ((float)rawGz / GYRO_LSB_PER_DPS_500) * DEG_TO_RAD_F;

  // Apply 180-degree rotation in the XY plane (Z axis unchanged)
  if (ROTATE_IMU_XY_180) {
    ax = -ax;
    ay = -ay;
    gx = -gx;
    gy = -gy;
  }
  return true;
}

bool initSensor() {
  uint8_t addrs[2] = { MPU_ADDR_PRIMARY, MPU_ADDR_SECONDARY };
  for (uint8_t i = 0; i < 2; i++) {
    uint8_t err = 99;
    uint8_t who = readMpuReg(addrs[i], 0x75, err);
    Serial.print(F("[I2C-IMU] Probe 0x"));
    Serial.print(addrs[i], HEX);
    Serial.print(F(" -> "));
    Serial.print(i2cErrorStr(err));
    if (err == 0) {
      Serial.print(F(" | WHO_AM_I=0x"));
      Serial.println(who, HEX);

      if (!writeMpuReg(addrs[i], 0x6B, 0x01)) {
        delay(10);
        writeMpuReg(addrs[i], 0x6B, 0x00);
      }
      delay(20);

      writeMpuReg(addrs[i], 0x1A, MPU_DLPF_CONFIG);
      writeMpuReg(addrs[i], 0x1B, 0x08);
      writeMpuReg(addrs[i], 0x1C, 0x08);
      delay(10);

      mpuActiveAddr = addrs[i];
      mpuChipId = who;
      Serial.print(F("[I2C-IMU] Initialized OK at 0x"));
      Serial.print(mpuActiveAddr, HEX);
      Serial.print(F(" (ID=0x"));
      Serial.print(mpuChipId, HEX);
      Serial.print(F(", XY_180="));
      Serial.print(ROTATE_IMU_XY_180 ? F("ON") : F("OFF"));
      Serial.println(F(", +/-4G, 500dps, 42Hz gyro / 44Hz accel DLPF)"));
      return true;
    } else {
      Serial.println();
    }
  }
  Serial.println(F("[I2C-IMU] ERROR: IMU not detected at 0x74 or 0x68!"));
  return false;
}

void calibrateSensor() {
  if (!mpuAvailable) return;
  Serial.print(F("[I2C-IMU] Calibrating ("));
  Serial.print(CALIBRATION_SAMPLES);
  Serial.println(F(" samples)... Keep stationary."));

  float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;
  float sgx = 0.0f, sgy = 0.0f, sgz = 0.0f;
  uint16_t n = 0;

  for (uint16_t i = 0; i < CALIBRATION_SAMPLES; i++) {
    float ax, ay, az, gx, gy, gz;
    if (readRawMpuBurst(ax, ay, az, gx, gy, gz)) {
      sumX += ax; sumY += ay; sumZ += az;
      sgx += gx; sgy += gy; sgz += gz;
      n++;
    }
    delay(CALIBRATION_DELAY_MS);
  }

  if (n > 0) {
    float mx = sumX / (float)n;
    float my = sumY / (float)n;
    float mz = sumZ / (float)n;

    motion.rollRad  = atan2f(my, sqrtf(mx * mx + mz * mz));
    motion.pitchRad = atan2f(-mx, sqrtf(my * my + mz * mz));

    float gx0 = -GRAVITY_MPS2 * sinf(motion.pitchRad);
    float gy0 =  GRAVITY_MPS2 * sinf(motion.rollRad);
    float gz0 =  GRAVITY_MPS2 * cosf(motion.pitchRad) * cosf(motion.rollRad);

    motion.biasAx = mx - gx0;
    motion.biasAy = my - gy0;
    motion.biasAz = mz - gz0;
    motion.biasGx = sgx / (float)n;
    motion.biasGy = sgy / (float)n;
    motion.biasGz = sgz / (float)n;

    motion.lpfAx = gx0;
    motion.lpfAy = gy0;
    motion.lpfAz = gz0;
    motion.zFastBase = gz0;

    Serial.print(F("[I2C-IMU] Calibration OK ("));
    Serial.print(n);
    Serial.print(F("/"));
    Serial.print(CALIBRATION_SAMPLES);
    Serial.print(F(") | AccBias X:"));
    Serial.print(motion.biasAx, 2);
    Serial.print(F(" Y:"));
    Serial.print(motion.biasAy, 2);
    Serial.print(F(" Z:"));
    Serial.println(motion.biasAz, 2);
  } else {
    Serial.println(F("[I2C-IMU] WARNING: Calibration read 0 valid samples!"));
  }
}

// ---------------- Adaptive engine-vibration filter ----------------

static void makeNotchCoeffs(float centerHz, float q, AdaptiveVibrationFilter::BiquadCoeffs &c) {
  const float fs = SENSOR_SAMPLE_HZ;
  if (centerHz <= 1.0f || centerHz >= (fs * 0.45f)) {
    c.valid = false;
    return;
  }

  const float w0 = 6.28318530718f * centerHz / fs;
  const float cw = cosf(w0);
  const float sw = sinf(w0);
  const float alpha = sw / (2.0f * q);
  const float a0 = 1.0f + alpha;
  if (fabsf(a0) < 0.000001f) {
    c.valid = false;
    return;
  }

  c.b0 = 1.0f / a0;
  c.b1 = (-2.0f * cw) / a0;
  c.b2 = 1.0f / a0;
  c.a1 = (-2.0f * cw) / a0;
  c.a2 = (1.0f - alpha) / a0;
  c.valid = true;
}

static float runNotch(float x, AdaptiveVibrationFilter::BiquadState &s,
                      const AdaptiveVibrationFilter::BiquadCoeffs &c) {
  if (!c.valid) {
    s.x2 = s.x1; s.x1 = x;
    s.y2 = s.y1; s.y1 = x;
    return x;
  }

  const float y = c.b0 * x + c.b1 * s.x1 + c.b2 * s.x2
                - c.a1 * s.y1 - c.a2 * s.y2;
  s.x2 = s.x1; s.x1 = x;
  s.y2 = s.y1; s.y1 = y;
  return y;
}

static void syncNotchState(float x, AdaptiveVibrationFilter::BiquadState &s) {
  s.x1 = x; s.x2 = x;
  s.y1 = x; s.y2 = x;
}

static void analyseEngineVibration() {
  float sumSq = 0.0f;
  for (uint8_t i = 0; i < VIBE_WINDOW_SAMPLES; i++) {
    const float x = imuNoise.hpX[i];
    const float y = imuNoise.hpY[i];
    const float z = imuNoise.hpZ[i];
    sumSq += x * x + y * y + z * z;
  }
  const float rms = sqrtf(sumSq / (3.0f * (float)VIBE_WINDOW_SAMPLES));
  imuNoise.vibrationRms = lerpf(imuNoise.vibrationRms, rms, 0.25f);

  float corrByLag[VIBE_LAG_MAX + 2] = { 0.0f };
  float bestCorr = 0.0f;
  uint8_t bestLag = 0;
  const uint8_t oldest = imuNoise.writeIndex; // next write position is oldest sample

  // Vector autocorrelation avoids losing a vibration because it lies on a
  // different physical axis after the device is mounted in another orientation.
  // Include one guard lag on either side so the FIRST positive local peak is
  // selected. Choosing the global maximum can mistake a 30 Hz signal for its
  // 10 Hz repetition period when the sampling rate is 100 Hz.
  for (uint8_t lag = VIBE_LAG_MIN - 1; lag <= VIBE_LAG_MAX + 1; lag++) {
    float dot = 0.0f;
    float energyA = 0.0f;
    float energyB = 0.0f;
    const uint8_t usable = VIBE_WINDOW_SAMPLES - lag;

    for (uint8_t i = 0; i < usable; i++) {
      const uint8_t ia = (oldest + i) % VIBE_WINDOW_SAMPLES;
      const uint8_t ib = (oldest + i + lag) % VIBE_WINDOW_SAMPLES;
      const float ax = imuNoise.hpX[ia];
      const float ay = imuNoise.hpY[ia];
      const float az = imuNoise.hpZ[ia];
      const float bx = imuNoise.hpX[ib];
      const float by = imuNoise.hpY[ib];
      const float bz = imuNoise.hpZ[ib];
      dot += ax * bx + ay * by + az * bz;
      energyA += ax * ax + ay * ay + az * az;
      energyB += bx * bx + by * by + bz * bz;
    }

    const float denom = sqrtf(energyA * energyB);
    corrByLag[lag] = (denom > 0.000001f) ? (dot / denom) : 0.0f;
  }

  for (uint8_t lag = VIBE_LAG_MIN; lag <= VIBE_LAG_MAX; lag++) {
    const float corr = corrByLag[lag];
    if (corr >= VIBE_MIN_AUTOCORRELATION &&
        corr >= corrByLag[lag - 1] && corr >= corrByLag[lag + 1]) {
      bestCorr = corr;
      bestLag = lag;
      break; // first local peak corresponds to the shortest repeating period
    }
  }

  const bool periodicEngineLikeVibration =
      (bestLag != 0) &&
      (bestCorr >= VIBE_MIN_AUTOCORRELATION) &&
      (rms >= VIBE_MIN_RMS_MPS2);

  if (periodicEngineLikeVibration) {
    const float candidateHz = SENSOR_SAMPLE_HZ / (float)bestLag;

    // Require two consecutive, reasonably similar observations before
    // changing the learned frequency. This stops isolated bumps from training it.
    if (imuNoise.pendingWindows == 0 ||
        fabsf(candidateHz - imuNoise.pendingFreqHz) > 4.0f) {
      imuNoise.pendingFreqHz = candidateHz;
      imuNoise.pendingWindows = 1;
    } else {
      imuNoise.pendingFreqHz = lerpf(imuNoise.pendingFreqHz, candidateHz, 0.35f);
      if (imuNoise.pendingWindows < 255) imuNoise.pendingWindows++;
    }

    imuNoise.confidence = lerpf(imuNoise.confidence, bestCorr, 0.25f);
    if (imuNoise.pendingWindows >= 2 && imuNoise.confidence >= 0.50f) {
      if (imuNoise.learnedFreqHz <= 0.0f ||
          fabsf(imuNoise.pendingFreqHz - imuNoise.learnedFreqHz) > (imuNoise.learnedFreqHz * 0.35f)) {
        imuNoise.learnedFreqHz = imuNoise.pendingFreqHz;
      } else {
        imuNoise.learnedFreqHz = lerpf(imuNoise.learnedFreqHz, imuNoise.pendingFreqHz, 0.22f);
      }
      imuNoise.active = true;
    }
  } else {
    imuNoise.pendingWindows = 0;
    imuNoise.confidence *= 0.86f;
    if (imuNoise.confidence < 0.30f) {
      imuNoise.active = false;
    }
  }
}

static void filterEngineVibration(float &ax, float &ay, float &az,
                                  float &gx, float &gy, float &gz) {
  if (!imuNoise.seeded) {
    imuNoise.baselineX = ax;
    imuNoise.baselineY = ay;
    imuNoise.baselineZ = az;
    imuNoise.seeded = true;
  }

  // High-pass residual is used only for learning the vibration signature.
  // The original low-frequency movement path is retained for the existing rig.
  const float hpX = ax - imuNoise.baselineX;
  const float hpY = ay - imuNoise.baselineY;
  const float hpZ = az - imuNoise.baselineZ;
  imuNoise.baselineX += VIBE_BASELINE_ALPHA * (ax - imuNoise.baselineX);
  imuNoise.baselineY += VIBE_BASELINE_ALPHA * (ay - imuNoise.baselineY);
  imuNoise.baselineZ += VIBE_BASELINE_ALPHA * (az - imuNoise.baselineZ);

  imuNoise.hpX[imuNoise.writeIndex] = hpX;
  imuNoise.hpY[imuNoise.writeIndex] = hpY;
  imuNoise.hpZ[imuNoise.writeIndex] = hpZ;
  imuNoise.writeIndex = (imuNoise.writeIndex + 1) % VIBE_WINDOW_SAMPLES;
  if (imuNoise.sampleCount < VIBE_WINDOW_SAMPLES) imuNoise.sampleCount++;

  if (imuNoise.sampleCount >= VIBE_WINDOW_SAMPLES) {
    imuNoise.analyseDivider++;
    if (imuNoise.analyseDivider >= VIBE_ANALYSE_EVERY) {
      imuNoise.analyseDivider = 0;
      analyseEngineVibration();
    }
  }

  float values[6] = { ax, ay, az, gx, gy, gz };
  if (imuNoise.active && imuNoise.learnedFreqHz > 0.0f) {
    AdaptiveVibrationFilter::BiquadCoeffs fundamentalCoeffs;
    AdaptiveVibrationFilter::BiquadCoeffs harmonicCoeffs;
    makeNotchCoeffs(imuNoise.learnedFreqHz, VIBE_NOTCH_Q, fundamentalCoeffs);
    makeNotchCoeffs(imuNoise.learnedFreqHz * 2.0f, VIBE_NOTCH_Q, harmonicCoeffs);

    const float confidenceScale = clampf((imuNoise.confidence - 0.48f) / 0.32f, 0.0f, 1.0f);
    const float amplitudeScale = clampf(0.35f + (imuNoise.vibrationRms - VIBE_MIN_RMS_MPS2) * 4.0f, 0.35f, 1.0f);
    const float blend = 0.90f * confidenceScale * amplitudeScale;

    for (uint8_t axis = 0; axis < 6; axis++) {
      const float firstNotched = runNotch(values[axis], imuNoise.fundamental[axis], fundamentalCoeffs);
      const float secondNotched = runNotch(firstNotched, imuNoise.harmonic[axis], harmonicCoeffs);
      values[axis] = lerpf(values[axis], secondNotched, blend);
    }
  } else {
    // Keep the filter histories aligned with the live signal while inactive,
    // avoiding a stale-state transient when an engine signature is learned.
    for (uint8_t axis = 0; axis < 6; axis++) {
      syncNotchState(values[axis], imuNoise.fundamental[axis]);
      syncNotchState(values[axis], imuNoise.harmonic[axis]);
    }
  }

  ax = values[0]; ay = values[1]; az = values[2];
  gx = values[3]; gy = values[4]; gz = values[5];
}

// ------------------------------------------------------------------

void sampleSensor() {
  if (!mpuAvailable) {
    rawImu.valid = false;
    return;
  }

  float ax, ay, az, gx, gy, gz;
  if (!readRawMpuBurst(ax, ay, az, gx, gy, gz) || isnan(ax) || isnan(ay) || isnan(az)) {
    rawImu.valid = false;
    mpuReadErrors++;
    mpuConsecutiveErrors++;
    if (mpuConsecutiveErrors == 1 || (mpuConsecutiveErrors % 50) == 0) {
      Serial.print(F("[I2C-IMU] Read error! Consecutive: "));
      Serial.print(mpuConsecutiveErrors);
      Serial.print(F(" | Total: "));
      Serial.println(mpuReadErrors);
    }
    return;
  }

  if (mpuConsecutiveErrors > 0) {
    Serial.print(F("[I2C-IMU] Recovered after "));
    Serial.print(mpuConsecutiveErrors);
    Serial.println(F(" failed reads."));
    mpuConsecutiveErrors = 0;
  }

  rawImu.ax = ax - motion.biasAx;
  rawImu.ay = ay - motion.biasAy;
  rawImu.az = az - motion.biasAz;
  rawImu.gx = gx - motion.biasGx;
  rawImu.gy = gy - motion.biasGy;
  rawImu.gz = gz - motion.biasGz;

  // New input-conditioning layer only: all downstream motion/animation code
  // receives the filtered readings through the same RawIMU variables.
  filterEngineVibration(rawImu.ax, rawImu.ay, rawImu.az,
                        rawImu.gx, rawImu.gy, rawImu.gz);
  rawImu.valid = true;
}

void updateMotionPipeline(float dtSec, uint32_t nowMs) {
  if (!mpuAvailable || !rawImu.valid) {
    motion.corneringIntensity = lerpf(motion.corneringIntensity, 0.0f, expAlpha(4.8f, dtSec));
    motion.brakingIntensity = lerpf(motion.brakingIntensity, 0.0f, expAlpha(4.8f, dtSec));
    motion.accelEventIntensity = lerpf(motion.accelEventIntensity, 0.0f, expAlpha(4.8f, dtSec));
    motion.estimatedSpeedMps *= expf(-SPEED_MEMORY_LEAK_PER_SEC * dtSec);
    const float missingSpeedNorm = clampf(
        (motion.estimatedSpeedMps - SPEED_VISUAL_START_MPS) /
        (SPEED_VISUAL_FULL_MPS - SPEED_VISUAL_START_MPS), 0.0f, 1.0f);
    motion.speedVisualIntensity = smooth01(missingSpeedNorm);
    motion.accelIntensity = fmaxf(motion.accelEventIntensity, motion.speedVisualIntensity);
    motion.verticalShockMps2 = lerpf(motion.verticalShockMps2, 0.0f, expAlpha(7.5f, dtSec));
    motion.motionSickness = clampf(motion.motionSickness - SICKNESS_DECAY_PER_SEC * dtSec, 0.0f, 1.0f);
    return;
  }

  float gRoll  = rawImu.gx + tanf(motion.pitchRad) * (rawImu.gy * sinf(motion.rollRad) + rawImu.gz * cosf(motion.rollRad));
  float gPitch = rawImu.gy * cosf(motion.rollRad) - rawImu.gz * sinf(motion.rollRad);

  float aRoll  = atan2f(rawImu.ay, sqrtf(rawImu.ax * rawImu.ax + rawImu.az * rawImu.az));
  float aPitch = atan2f(-rawImu.ax, sqrtf(rawImu.ay * rawImu.ay + rawImu.az * rawImu.az));

  float pRoll  = motion.rollRad + gRoll * dtSec;
  float pPitch = motion.pitchRad + gPitch * dtSec;

  float magG  = sqrtf(rawImu.ax * rawImu.ax + rawImu.ay * rawImu.ay + rawImu.az * rawImu.az) / GRAVITY_MPS2;
  float tiltW = (fabsf(magG - 1.0f) < 0.16f) ? (1.0f - COMPLEMENTARY_ALPHA) : (TILT_ACCEL_ALPHA * 0.25f);

  motion.rollRad  = pRoll * (1.0f - tiltW) + aRoll * tiltW;
  motion.pitchRad = pPitch * (1.0f - tiltW) + aPitch * tiltW;

  float gx = -GRAVITY_MPS2 * sinf(motion.pitchRad);
  float gy =  GRAVITY_MPS2 * sinf(motion.rollRad);
  float gz =  GRAVITY_MPS2 * cosf(motion.pitchRad) * cosf(motion.rollRad);

  float linX = rawImu.ax - gx;
  float linY = rawImu.ay - gy;
  float linZ = rawImu.az - gz;

  motion.lpfAx = lerpf(motion.lpfAx, linX, ACCEL_LPF_ALPHA);
  motion.lpfAy = lerpf(motion.lpfAy, linY, ACCEL_LPF_ALPHA);
  motion.lpfAz = lerpf(motion.lpfAz, linZ, ACCEL_LPF_ALPHA);

  // Vehicle Frame Mapping (already rotated 180 deg in XY inside readRawMpuBurst)
  motion.longitudinalG = -motion.lpfAx / GRAVITY_MPS2;
  motion.lateralG = motion.lpfAy / GRAVITY_MPS2;

  float prevZ = motion.zFastBase;
  motion.zFastBase = lerpf(motion.zFastBase, linZ, SHOCK_LPF_ALPHA);
  motion.verticalShockMps2 = lerpf(motion.verticalShockMps2, fabsf(linZ - prevZ), 0.32f);

  float cDead = nikoEff(CORNERING_DEADBAND_G, CORNERING_FULL_G, nikoCfg.bendFull);
  float cFull = nikoEff(CORNERING_FULL_G, CORNERING_FULL_G, nikoCfg.bendFull);
  float absLat = fabsf(motion.lateralG);
  float cRaw = (absLat <= cDead)
                   ? 0.0f
                   : clampf((absLat - cDead) / fmaxf(cFull - cDead, 0.001f), 0.0f, 1.0f);
  motion.corneringIntensity = lerpf(motion.corneringIntensity, cRaw, expAlpha(12.0f, dtSec));

  float bStart = nikoEff(BRAKE_START_G, HIGH_BRAKE_TRIG_G, nikoCfg.brakeTrig);
  float bFull  = nikoEff(BRAKE_FULL_G,  HIGH_BRAKE_TRIG_G, nikoCfg.brakeTrig);
  float brkG = (motion.longitudinalG < -bStart) ? (-motion.longitudinalG) : 0.0f;
  float bRaw = (brkG <= bStart)
                   ? 0.0f
                   : clampf((brkG - bStart) / fmaxf(bFull - bStart, 0.001f), 0.0f, 1.0f);
  motion.brakingIntensity = lerpf(motion.brakingIntensity, bRaw, expAlpha(12.0f, dtSec));

  float aStart = nikoEff(ACCEL_START_G, HIGH_ACCEL_TRIG_G, nikoCfg.accelTrig);
  float aFull  = nikoEff(ACCEL_FULL_G,  HIGH_ACCEL_TRIG_G, nikoCfg.accelTrig);
  float fwdG = (motion.longitudinalG > aStart) ? motion.longitudinalG : 0.0f;
  float aRaw = (fwdG <= aStart)
                   ? 0.0f
                   : clampf((fwdG - aStart) / fmaxf(aFull - aStart, 0.001f), 0.0f, 1.0f);
  // Preserve acceleration-only intensity for event/bubble detection.
  // The combined accelIntensity below also includes the integrated cruise state,
  // allowing the EXISTING speed-line and driving animations to continue at speed.
  motion.accelEventIntensity = lerpf(motion.accelEventIntensity, aRaw, expAlpha(12.0f, dtSec));

  // Integrate filtered longitudinal acceleration to retain a relative speed
  // estimate after acceleration settles to zero. Trapezoidal integration reduces
  // sample-step error; a deadband and near-stop bias learner limit drift.
  const float measuredLongAccel = motion.longitudinalG * GRAVITY_MPS2;
  motion.speedAccelFilteredMps2 = lerpf(
      motion.speedAccelFilteredMps2,
      measuredLongAccel,
      expAlpha(SPEED_ACCEL_FILTER_RATE, dtSec));

  const float gyroMagnitude = sqrtf(rawImu.gx * rawImu.gx +
                                    rawImu.gy * rawImu.gy +
                                    rawImu.gz * rawImu.gz);
  const bool likelyStationary =
      (motion.estimatedSpeedMps < SPEED_STATIONARY_MAX_MPS) &&
      (fabsf(motion.speedAccelFilteredMps2) < SPEED_BIAS_LEARN_MAX_MPS2) &&
      (fabsf(motion.lateralG) < 0.04f) &&
      (motion.verticalShockMps2 < 0.35f) &&
      (gyroMagnitude < 0.10f);

  if (likelyStationary) {
    motion.speedAccelBiasMps2 = lerpf(
        motion.speedAccelBiasMps2,
        motion.speedAccelFilteredMps2,
        expAlpha(SPEED_BIAS_LEARN_RATE, dtSec));
  }

  float correctedLongAccel = motion.speedAccelFilteredMps2 - motion.speedAccelBiasMps2;
  if (correctedLongAccel > SPEED_ACCEL_DEADBAND_MPS2) {
    correctedLongAccel -= SPEED_ACCEL_DEADBAND_MPS2;
  } else if (correctedLongAccel < -SPEED_ACCEL_DEADBAND_MPS2) {
    correctedLongAccel += SPEED_ACCEL_DEADBAND_MPS2;
  } else {
    correctedLongAccel = 0.0f;
  }

  if (!motion.speedIntegratorSeeded) {
    motion.speedAccelPreviousMps2 = correctedLongAccel;
    motion.speedIntegratorSeeded = true;
  }
  motion.estimatedSpeedMps +=
      0.5f * (motion.speedAccelPreviousMps2 + correctedLongAccel) * dtSec;
  motion.speedAccelPreviousMps2 = correctedLongAccel;

  // The dashboard is forward-oriented: clamp reverse estimates to zero.
  motion.estimatedSpeedMps = clampf(
      motion.estimatedSpeedMps, 0.0f, SPEED_MAX_ESTIMATE_MPS);
  motion.estimatedSpeedMps *= expf(-SPEED_MEMORY_LEAK_PER_SEC * dtSec);
  if (motion.estimatedSpeedMps < 0.08f && fabsf(correctedLongAccel) < 0.03f) {
    motion.estimatedSpeedMps = 0.0f;
  }

  const float speedNorm = clampf(
      (motion.estimatedSpeedMps - SPEED_VISUAL_START_MPS) /
      (SPEED_VISUAL_FULL_MPS - SPEED_VISUAL_START_MPS), 0.0f, 1.0f);
  motion.speedVisualIntensity = smooth01(speedNorm);
  motion.accelIntensity = fmaxf(motion.accelEventIntensity, motion.speedVisualIntensity);

  if (nikoMode == NIKO_MODE_VEHICLE) {
  if (!rig.wakingUp && rig.mood == MOOD_SLEEPY &&
      (motion.corneringIntensity > 0.20f || motion.brakingIntensity > 0.20f ||
       motion.accelIntensity > 0.20f || motion.verticalShockMps2 > 2.2f)) {
    startWakeUpAnimation(nowMs, false);
  }

  if (motion.corneringIntensity > 0.28f) {
    motion.motionSickness = clampf(motion.motionSickness + SICKNESS_GAIN_PER_SEC * (motion.corneringIntensity - 0.22f) * dtSec, 0.0f, 1.0f);
  } else {
    motion.motionSickness = clampf(motion.motionSickness - SICKNESS_DECAY_PER_SEC * dtSec, 0.0f, 1.0f);
  }

  float sharpTrig = nikoEff(SHARP_CORNER_TRIG_G, SHARP_CORNER_TRIG_G, nikoCfg.sharpTrig);
  float sharpRel  = nikoEff(SHARP_CORNER_REL_G,  SHARP_CORNER_TRIG_G, nikoCfg.sharpTrig);
  if (motion.sharpTurnLatched && absLat < sharpRel) {
    motion.sharpTurnLatched = false;
    Serial.println(F("[MOTION] Sharp turn released"));
  }
  if (!motion.sharpTurnLatched && absLat >= sharpTrig) {
    motion.sharpTurnLatched = true;
    Serial.print(F("[MOTION] Sharp turn triggered (LatG="));
    Serial.print(motion.lateralG, 2);
    Serial.println(F(")"));
    if ((nowMs - rig.lastSharpMs) >= COOLDOWN_SHARP_TURN_MS) {
      rig.lastSharpMs = nowMs;
      setMood(MOOD_SCARED, 1000UL, nowMs);
      showBubble(pickRandomPhrase(PHRASES_SHARP_TURN, COUNT_SHARP_TURN), 1.40f, nowMs);
    }
  }

  float brakeTrig = nikoEff(HIGH_BRAKE_TRIG_G,  HIGH_BRAKE_TRIG_G, nikoCfg.brakeTrig);
  float brakeRel  = nikoEff(SUDDEN_BRAKE_REL_G, HIGH_BRAKE_TRIG_G, nikoCfg.brakeTrig);
  if (motion.suddenBrakeLatched && brkG < brakeRel) {
    motion.suddenBrakeLatched = false;
    Serial.println(F("[MOTION] Hard brake released"));
  }
  if (!motion.suddenBrakeLatched && brkG >= brakeTrig) {
    motion.suddenBrakeLatched = true;
    Serial.print(F("[MOTION] Hard brake triggered (BrkG="));
    Serial.print(brkG, 2);
    Serial.println(F(")"));
    if ((nowMs - rig.lastBrakeMs) >= COOLDOWN_BRAKE_MS) {
      rig.lastBrakeMs = nowMs;
      setMood(MOOD_SURPRISED, 950UL, nowMs);
      showBubble(pickRandomPhrase(PHRASES_HIGH_BRAKE, COUNT_HIGH_BRAKE), 1.45f, nowMs);
    }
  } else if (motion.brakingIntensity > 0.28f && (nowMs - rig.lastBrakeMs) >= COOLDOWN_BRAKE_MS) {
    rig.lastBrakeMs = nowMs;
    setMood(MOOD_SURPRISED, 760UL, nowMs);
    showBubble(pickRandomPhrase(PHRASES_SOFT_BRAKE, COUNT_SOFT_BRAKE), 1.30f, nowMs);
  }

  float accelTrig = nikoEff(HIGH_ACCEL_TRIG_G, HIGH_ACCEL_TRIG_G, nikoCfg.accelTrig);
  float accelRel  = nikoEff(ACCEL_REL_G,       HIGH_ACCEL_TRIG_G, nikoCfg.accelTrig);
  if (motion.highAccelLatched && fwdG < accelRel) {
    motion.highAccelLatched = false;
    Serial.println(F("[MOTION] High accel released"));
  }
  if (!motion.highAccelLatched && fwdG >= accelTrig && (nowMs - rig.lastAccelMs) >= COOLDOWN_ACCEL_MS) {
    motion.highAccelLatched = true;
    rig.lastAccelMs = nowMs;
    Serial.print(F("[MOTION] High acceleration triggered (FwdG="));
    Serial.print(fwdG, 2);
    Serial.println(F(")"));
    setMood(MOOD_EXCITED, 1000UL, nowMs);
    showBubble(pickRandomPhrase(PHRASES_HIGH_ACCEL, COUNT_HIGH_ACCEL), 1.45f, nowMs);
  } else if (motion.accelEventIntensity > 0.22f && (nowMs - rig.lastAccelMs) >= COOLDOWN_ACCEL_MS) {
    rig.lastAccelMs = nowMs;
    setMood(MOOD_CURIOUS, 950UL, nowMs);
    showBubble(pickRandomPhrase(PHRASES_SOFT_ACCEL, COUNT_SOFT_ACCEL), 1.35f, nowMs);
  }

  float bumpTrig = nikoEff(BUMP_SHOCK_TRIG_MPS2, BUMP_SHOCK_TRIG_MPS2, nikoCfg.bumpTrig);
  float bumpRel  = nikoEff(BUMP_SHOCK_REL_MPS2,  BUMP_SHOCK_TRIG_MPS2, nikoCfg.bumpTrig);
  if (motion.bumpLatched && motion.verticalShockMps2 < bumpRel) {
    motion.bumpLatched = false;
  }
  if (!motion.bumpLatched && motion.verticalShockMps2 >= bumpTrig) {
    motion.bumpLatched = true;
    Serial.print(F("[MOTION] Road bump triggered (Shock="));
    Serial.print(motion.verticalShockMps2, 2);
    Serial.println(F(" m/s^2)"));
    if ((nowMs - rig.lastBumpMs) >= COOLDOWN_BUMP_MS) {
      rig.lastBumpMs = nowMs;
      rig.bounceAmp = clampf(motion.verticalShockMps2 / 6.0f, 0.45f, 1.0f);
      rig.bouncePhase = 0.0f;
      setMood(MOOD_SURPRISED, 760UL, nowMs);
      showBubble(pickRandomPhrase(PHRASES_BUMP, COUNT_BUMP), 1.20f, nowMs);
    }
  }

  if (motion.dizzyLatched && motion.motionSickness < SICKNESS_DIZZY_REL) {
    motion.dizzyLatched = false;
    Serial.println(F("[MOTION] Motion sickness cleared"));
    if (motion.motionSickness <= SICKNESS_RECOVER_NOTE) {
      setMood(MOOD_RECOVERING, 1200UL, nowMs);
      showBubble(pickRandomPhrase(PHRASES_RECOVER, COUNT_RECOVER), 1.50f, nowMs);
    }
  }
  if (!motion.dizzyLatched && motion.motionSickness >= SICKNESS_DIZZY_TRIG) {
    motion.dizzyLatched = true;
    Serial.print(F("[MOTION] Motion sickness triggered (Sick="));
    Serial.print(motion.motionSickness, 2);
    Serial.println(F(")"));
    setMood(MOOD_DIZZY, 1600UL, nowMs);
    showBubble(pickRandomPhrase(PHRASES_DIZZY, COUNT_DIZZY), 1.60f, nowMs);
  }
  } // Vehicle-only event reactions; Desk mode stays autonomous.

}

// ==================== POKÉMON × DASAI MOCHI ANIMATION ENGINE ====================

void updatePokeMochiRig(float dtSec, uint32_t nowMs) {
  nikoVibeStep(dtSec);
  rig.breathPhase += dtSec * 1.45f * vibe.breathRate;
  rig.mouthAnimPhase += dtSec * 2.90f;
  updateDebris(dtSec, nowMs);
  updateBubble(dtSec);

  if (rig.hitTimerL > 0.0f) rig.hitTimerL = fmaxf(0.0f, rig.hitTimerL - dtSec);
  if (rig.hitTimerR > 0.0f) rig.hitTimerR = fmaxf(0.0f, rig.hitTimerR - dtSec);

  if (rig.wakingUp && (motion.corneringIntensity > 0.14f || motion.brakingIntensity > 0.14f || motion.accelIntensity > 0.14f)) {
    rig.wakingUp = false;
    rig.wakeAgeSec = 0.0f;
  }

  if (rig.wakingUp) {
    rig.wakeAgeSec += dtSec;
    if (rig.wakeAgeSec >= WAKE_DURATION_SEC) {
      rig.wakingUp = false;
      rig.wakeAgeSec = 0.0f;
      Serial.println(F("[EVENT] Wake-up sequence complete"));
      setMood(MOOD_HAPPY, 1450UL, nowMs);
    }
  }

  if (!rig.blinking && !rig.wakingUp) {
    rig.blinkTimerSec -= dtSec;
    if (rig.blinkTimerSec <= 0.0f) {
      rig.blinking = true;
      rig.blinkProg = 0.0f;
      rig.blinkTimerSec = rig.doubleBlink ? 0.24f : randRange(2.7f, 5.2f) * vibe.blinkGap;
      rig.doubleBlink = (!rig.doubleBlink && ((nextRand() % 6u) == 0u));
    }
  } else if (rig.blinking) {
    rig.blinkProg += dtSec * 5.8f * vibe.blinkSpeed;
    if (rig.blinkProg >= 1.0f) {
      rig.blinking = false;
      rig.blinkProg = 0.0f;
    }
  }

  rig.lookTimerSec -= dtSec / vibe.lookPace;
  if (rig.lookTimerSec <= 0.0f) {
    rig.lookStep = (rig.lookStep + 1u) % 6u;
    if (rig.lookStep == 0u)      { rig.targetGazeX = 0.0f;  rig.targetGazeY = 0.0f;  rig.lookTimerSec = randRange(1.3f, 2.1f); }
    else if (rig.lookStep == 1u) { rig.targetGazeX = -0.95f; rig.targetGazeY = randRange(-0.25f, 0.25f); rig.lookTimerSec = randRange(1.2f, 1.9f); }
    else if (rig.lookStep == 2u) { rig.targetGazeX = randRange(-0.45f, 0.45f); rig.targetGazeY = 0.95f; rig.lookTimerSec = randRange(1.2f, 1.9f); }
    else if (rig.lookStep == 3u) { rig.targetGazeX = 0.95f; rig.targetGazeY = randRange(-0.25f, 0.25f); rig.lookTimerSec = randRange(1.2f, 1.9f); }
    else if (rig.lookStep == 4u) { rig.targetGazeX = randRange(-0.45f, 0.45f); rig.targetGazeY = -0.90f; rig.lookTimerSec = randRange(1.1f, 1.8f); }
    else                         { rig.targetGazeX = randRange(-0.85f, 0.85f); rig.targetGazeY = randRange(0.45f, 0.90f); rig.lookTimerSec = randRange(1.2f, 1.8f); }
  }

  bool activeDrive = (motion.corneringIntensity > 0.10f) || (motion.brakingIntensity > 0.12f) ||
                     (motion.accelIntensity > 0.12f) || (motion.motionSickness > 0.35f) || rig.shaking;

  if (!rig.wakingUp && !activeDrive && nowMs >= rig.moodUntilMs) {
    rig.idleTimerSec -= dtSec;
    if (rig.idleTimerSec <= 0.0f) {
      rig.idleTimerSec = randRange(3.9f, 6.5f);
      uint32_t r = nextRand() % 100u;
      if (nikoVibeId != 0 && (nextRand() % 100u) < 55u) {
        setMood(vibe.favourite, 2600UL, nowMs);
      } else if (r < 32u) {
        setMood(MOOD_HAPPY, 1850UL, nowMs);
        if ((nextRand() % 4u) == 0u) showBubble(pickRandomPhrase(PHRASES_IDLE_HAPPY, COUNT_IDLE_HAPPY), 1.4f, nowMs);
      } else if (r < 44u) setMood(MOOD_JOY, 1650UL, nowMs);
      else if (r < 62u)   setMood(MOOD_CURIOUS, 1850UL, nowMs);
      else if (r < 74u)   setMood(MOOD_SLEEPY, 2350UL, nowMs);
      else if (r < 84u)   setMood(MOOD_CONFUSED, 1650UL, nowMs);
      else if (r < 92u)   setMood(MOOD_EXCITED, 1550UL, nowMs);
      else                setMood(MOOD_CALM, 2150UL, nowMs);
    }
  } else if (!rig.wakingUp && !activeDrive && nowMs >= rig.moodUntilMs && rig.mood != MOOD_CALM) {
    setMood(MOOD_CALM, 0UL, nowMs);
  }

  if (rig.bounceAmp > 0.01f) {
    rig.bouncePhase += dtSec * 15.0f;
    rig.bounceAmp = lerpf(rig.bounceAmp, 0.0f, expAlpha(5.2f, dtSec));
  } else {
    rig.bounceAmp = 0.0f;
  }

  float shakeX = 0.0f, shakeSquash = 0.0f, shakeEarL = 0.0f, shakeEarR = 0.0f;
  if (rig.shaking) {
    rig.shakePhase += dtSec * PET_SHAKE_FREQ_RAD_S;
    rig.shakeAmp = lerpf(rig.shakeAmp, 0.0f, expAlpha(PET_SHAKE_DECAY_RATE, dtSec));
    float sWave = sinf(rig.shakePhase);
    shakeX = sWave * 12.0f * rig.shakeAmp;
    shakeSquash = sWave * 0.34f * rig.shakeAmp;
    shakeEarL = sWave * 1.00f * rig.shakeAmp;
    shakeEarR = -sWave * 1.00f * rig.shakeAmp;

    if (rig.shakeAmp <= 0.04f) {
      rig.shaking = false;
      rig.shakeAmp = 0.0f;
      rig.bendHits = 0;
      Serial.println(F("[EVENT] Pet head shake finished"));
      setMood(MOOD_RECOVERING, 1100UL, nowMs);
      showBubble(pickRandomPhrase(PHRASES_RECOVER, COUNT_RECOVER), 1.40f, nowMs, true);
    }
  }

  if (motion.motionSickness > 0.15f || rig.mood == MOOD_DIZZY) {
    rig.dizzySpin += dtSec * (1.35f + motion.motionSickness * 3.6f);
    if (rig.dizzySpin > 6.2831853f) rig.dizzySpin -= 6.2831853f;
  }

  float mouthWave = sinf(rig.mouthAnimPhase);

  float tOpenL = 1.0f, tOpenR = 1.0f;
  float tGazeX = rig.targetGazeX, tGazeY = rig.targetGazeY;
  float tJoyL = 0.0f, tJoyR = 0.0f;
  float tBrow = 0.0f;
  float tCheek = 0.25f;
  float tMOpen = 0.15f + 0.07f * fmaxf(0.0f, mouthWave);
  float tMSmile = 0.56f + 0.10f * mouthWave;
  float tMRound = 0.0f;
  float tMWidth = 0.75f + 0.07f * mouthWave;
  float tShiftX = 0.0f, tSquash = 0.0f;
  float tEarL = 0.0f, tEarR = 0.0f;
  float tFaceScale = 1.0f;

  switch (rig.mood) {
    case MOOD_CALM:       tMSmile = 0.58f + 0.09f * mouthWave; tMOpen = 0.14f + 0.07f * fmaxf(0.0f, mouthWave); break;
    case MOOD_HAPPY:      tOpenL = tOpenR = 0.92f; tJoyL = tJoyR = 0.40f; tCheek = 0.65f; tMSmile = 0.90f; tMOpen = 0.32f + 0.10f * fabsf(mouthWave); tMWidth = 0.88f; tSquash = 0.22f; tEarL = tEarR = 0.42f; break;
    case MOOD_JOY:        tOpenL = tOpenR = 0.25f; tJoyL = tJoyR = 1.0f; tCheek = 0.85f; tMSmile = 1.0f; tMOpen = 0.54f + 0.12f * fabsf(mouthWave); tMWidth = 0.96f; tSquash = 0.30f; tEarL = tEarR = 0.70f; break;
    case MOOD_CURIOUS:    tOpenL = 1.16f; tOpenR = 0.95f; tBrow = 0.44f; tMRound = 0.65f; tMOpen = 0.28f + 0.08f * sinf(rig.mouthAnimPhase * 1.35f); tMSmile = 0.05f; tEarL = 0.70f; tEarR = -0.19f; break;
    case MOOD_CONFUSED:   tOpenL = 1.07f; tOpenR = 0.77f; tBrow = 0.34f; tMSmile = -0.24f + 0.12f * mouthWave; tMOpen = 0.21f; tShiftX = -4.0f; tEarL = 0.52f; tEarR = -0.52f; break;
    case MOOD_SURPRISED:  tOpenL = tOpenR = 1.26f; tBrow = 0.82f; tMRound = 0.85f; tMOpen = 0.58f; tMSmile = 0.0f; tSquash = -0.22f; tEarL = tEarR = 0.88f; break;
    case MOOD_SLEEPY:     tOpenL = tOpenR = 0.33f; tBrow = -0.24f; tGazeY = 0.65f; tSquash = 0.34f; tMOpen = 0.14f + 0.05f * fmaxf(0.0f, mouthWave); tMSmile = 0.25f; tEarL = tEarR = -0.70f; break;
    case MOOD_GRUMPY:     tOpenL = tOpenR = 0.77f; tBrow = -0.76f; tMSmile = -0.68f; tMOpen = 0.23f; tMWidth = 0.78f; tEarL = tEarR = -0.42f; break;
    case MOOD_DIZZY:      tOpenL = tOpenR = 1.07f; tMRound = 0.45f; tMOpen = 0.30f; tMSmile = -0.14f + 0.22f * mouthWave; tEarL = -0.38f; tEarR = 0.28f; break;
    case MOOD_SCARED:     tOpenL = tOpenR = 1.30f; tBrow = 0.92f; tMRound = 0.50f; tMOpen = 0.84f; tMSmile = -0.42f; tMWidth = 0.91f; tSquash = -0.26f; tEarL = tEarR = 0.94f; break;
    case MOOD_EXCITED:    tOpenL = tOpenR = 1.20f; tBrow = -0.32f; tJoyL = tJoyR = 0.35f; tCheek = 0.79f; tMSmile = 0.93f; tMOpen = 0.45f + 0.12f * fabsf(mouthWave); tMWidth = 0.91f; tEarL = tEarR = 0.78f; break;
    case MOOD_RECOVERING: tOpenL = tOpenR = 0.95f; tJoyL = tJoyR = 0.25f; tCheek = 0.45f; tMSmile = 0.65f; tMOpen = 0.21f; tEarL = tEarR = 0.19f; break;
    case MOOD_WAKING:     break;
  }

  if (rig.wakingUp) {
    float p = clampf(rig.wakeAgeSec / WAKE_DURATION_SEC, 0.0f, 1.0f);
    if (p < 0.25f) {
      float u = p / 0.25f;
      tOpenL = tOpenR = lerpf(0.12f, 0.36f, u);
      tGazeX = lerpf(-0.55f, 0.35f, u); tGazeY = 0.60f;
      tSquash = 0.28f; tEarL = tEarR = -0.68f;
      tMOpen = 0.12f; tMRound = 0.0f; tMSmile = 0.18f;
    } else if (p < 0.58f) {
      float yawnEnv = sinf(((p - 0.25f) / 0.33f) * 3.14159265f);
      tOpenL = tOpenR = lerpf(0.32f, 0.16f, yawnEnv);
      tJoyL = tJoyR = 0.88f * yawnEnv; tBrow = 0.38f * yawnEnv;
      tGazeY = lerpf(0.25f, -0.65f, yawnEnv);
      tSquash = lerpf(0.24f, -0.22f, yawnEnv); tFaceScale = lerpf(1.0f, 1.12f, yawnEnv);
      tEarL = tEarR = lerpf(-0.58f, 0.78f, yawnEnv);
      tMRound = 0.94f; tMOpen = lerpf(0.15f, 0.90f, yawnEnv); tMWidth = lerpf(0.75f, 0.92f, yawnEnv); tMSmile = 0.0f;
    } else if (p < 0.82f) {
      float sub = (p - 0.58f) / 0.24f;
      float blinkPulse = fabsf(sinf(sub * 2.0f * 3.14159265f));
      tOpenL = tOpenR = lerpf(1.12f, 0.12f, blinkPulse);
      tGazeX = sinf(sub * 2.0f * 3.14159265f) * 0.90f;
      tGazeY = cosf(sub * 3.14159265f) * 0.55f;
      tBrow = 0.42f; tSquash = -0.10f; tEarL = tEarR = 0.56f;
      tMRound = 0.0f; tMOpen = 0.22f; tMSmile = 0.72f; tCheek = 0.55f;
    } else {
      float u = (p - 0.82f) / 0.18f;
      tOpenL = tOpenR = lerpf(1.02f, 1.12f, u);
      tGazeX = lerpf(0.30f, 0.0f, u); tGazeY = lerpf(0.20f, 0.0f, u);
      tBrow = 0.18f * (1.0f - u); tSquash = lerpf(-0.06f, 0.14f, u);
      tEarL = tEarR = lerpf(0.56f, 0.38f, u);
      tMOpen = 0.28f; tMSmile = 0.90f; tCheek = 0.68f;
    }
  }

  float cInt = motion.corneringIntensity;
  float brk = motion.brakingIntensity;
  float acc = motion.accelIntensity;

  if (cInt > 0.01f) {
    float sLat = (motion.lateralG >= 0.0f) ? 1.0f : -1.0f;
    float bendWave = sinf(rig.mouthAnimPhase * 1.55f);

    if (sLat > 0.0f) {
      tOpenL = lerpf(0.85f, 0.42f, cInt);
      tOpenR = lerpf(1.16f, 1.38f, cInt);
      tJoyL = 0.75f * cInt; tJoyR = 0.0f;
    } else {
      tOpenL = lerpf(1.16f, 1.38f, cInt);
      tOpenR = lerpf(0.85f, 0.42f, cInt);
      tJoyL = 0.0f; tJoyR = 0.75f * cInt;
    }

    tBrow = lerpf(-0.22f, -0.75f, cInt) + 0.16f * bendWave * cInt;
    tCheek = fmaxf(tCheek, lerpf(0.45f, 0.95f, cInt));
    tGazeX = clampf(sLat * (0.65f + 0.35f * cInt), -1.0f, 1.0f);
    tGazeY = clampf(0.25f * sLat + 0.50f * bendWave * cInt, -1.0f, 1.0f);
    tShiftX = clampf(-sLat * (4.0f + 22.0f * cInt), -26.0f, 26.0f);
    tSquash = clampf(0.36f * cInt + 0.14f * bendWave * cInt, -0.35f, 0.52f);

    tMRound = 0.0f;
    tMWidth = lerpf(0.78f, 1.02f, cInt);
    tMOpen = lerpf(0.18f, 0.40f + 0.12f * fabsf(bendWave), cInt);
    tMSmile = clampf(lerpf(0.55f, 0.92f, cInt) * (0.45f + 0.55f * bendWave), -0.45f, 1.0f);

    tEarL = clampf(-sLat * (0.60f + 0.40f * cInt) + 0.15f * bendWave * cInt, -1.0f, 1.0f);
    tEarR = clampf(-sLat * (0.35f + 0.45f * cInt) - 0.15f * bendWave * cInt, -1.0f, 1.0f);
  }

  float brkPeak = sinf(clampf(brk, 0.0f, 1.0f) * 3.14159265f);
  tFaceScale = clampf(tFaceScale + (0.28f * brk + 0.08f * brkPeak) - (0.30f * acc), 0.68f, 1.32f);

  if (brk > 0.02f) {
    tOpenL = fmaxf(tOpenL, lerpf(1.12f, 1.40f, brk));
    tOpenR = fmaxf(tOpenR, lerpf(1.12f, 1.40f, brk));
    tJoyL = tJoyR = 0.0f;
    tBrow = fmaxf(tBrow, lerpf(0.52f, 1.0f, brk));
    tGazeY = lerpf(0.20f, 0.85f, brk);
    tMRound = fmaxf(tMRound, lerpf(0.70f, 0.98f, brk));
    tMOpen = fmaxf(tMOpen, lerpf(0.32f, 0.68f + 0.25f * brkPeak, brk));
    tMSmile = lerpf(tMSmile, -0.42f, brk);
    tSquash = lerpf(tSquash, -0.22f * brk, brk);
    tEarL = fmaxf(tEarL, 0.85f * brk);
    tEarR = fmaxf(tEarR, 0.85f * brk);
  }

  if (acc > 0.02f) {
    tOpenL = lerpf(tOpenL, 0.76f, acc * 0.85f);
    tOpenR = lerpf(tOpenR, 0.76f, acc * 0.85f);
    tBrow = lerpf(tBrow, -0.82f, acc);
    tCheek = fmaxf(tCheek, lerpf(0.65f, 0.98f, acc));
    tGazeY = lerpf(0.0f, -0.85f, acc);
    tMRound = lerpf(tMRound, 0.0f, acc);
    tMSmile = fmaxf(tMSmile, lerpf(0.84f, 1.0f, acc));
    tMWidth = fmaxf(tMWidth, lerpf(0.88f, 1.04f, acc));
    tMOpen = fmaxf(tMOpen, lerpf(0.34f, 0.64f + 0.10f * fabsf(mouthWave), acc));
    tSquash = lerpf(tSquash, 0.24f * acc, acc);
    tEarL = clampf(tEarL - 0.80f * acc, -1.0f, 1.0f);
    tEarR = clampf(tEarR - 0.80f * acc, -1.0f, 1.0f);
  }

  // Personality bias. Hard braking cancels the lid droop, so even sleepy jolts awake.
  float awake = clampf(brk * 1.6f, 0.0f, 1.0f);
  float openK = lerpf(vibe.open, 1.0f, awake);
  tOpenL *= openK;
  tOpenR *= openK;
  tMSmile = clampf(tMSmile + vibe.smile, -1.0f, 1.0f);
  tBrow = clampf(tBrow + vibe.brow * (1.0f - awake), -1.0f, 1.0f);
  tMOpen = clampf(tMOpen + vibe.mouth, 0.0f, 1.0f);
  tCheek = clampf(tCheek + vibe.cheek, 0.0f, 1.0f);
  tEarL = clampf(tEarL + vibe.ear * (1.0f - awake), -1.0f, 1.0f);
  tEarR = clampf(tEarR + vibe.ear * (1.0f - awake), -1.0f, 1.0f);
  tSquash += vibe.squash * (1.0f - awake);
  tGazeY = clampf(tGazeY + vibe.gazeY * (1.0f - awake), -1.0f, 1.0f);

  if (rig.hitTimerL > 0.0f) { tOpenL = 0.24f; tJoyL = 0.90f; tEarL = -0.55f; }
  if (rig.hitTimerR > 0.0f) { tOpenR = 0.24f; tJoyR = 0.90f; tEarR = -0.55f; }

  if (rig.shaking) {
    float flt = 0.5f + 0.5f * sinf(rig.shakePhase * 1.25f);
    tOpenL = lerpf(0.30f, 0.94f, flt);
    tOpenR = lerpf(0.94f, 0.30f, flt);
    tJoyL = tJoyR = 0.62f;
    tMOpen = lerpf(0.30f, 0.63f, fabsf(sinf(rig.shakePhase * 0.5f)));
    tMRound = 0.52f;
    tShiftX = shakeX;
    tSquash = shakeSquash;
    tEarL = clampf(shakeEarL, -1.0f, 1.0f);
    tEarR = clampf(shakeEarR, -1.0f, 1.0f);
  }

  if (rig.blinking) {
    float env = sinf(rig.blinkProg * 3.14159265f);
    tOpenL *= (1.0f - 0.90f * env);
    tOpenR *= (1.0f - 0.90f * env);
  }

  float kF = expAlpha(rig.shaking ? 18.0f : (rig.wakingUp ? 7.2f : 11.5f * lerpf(vibe.response, fmaxf(vibe.response, 1.0f), awake)), dtSec);
  float kM = expAlpha(rig.shaking ? 16.5f : (rig.wakingUp ? 6.2f : 12.0f * lerpf(vibe.response, fmaxf(vibe.response, 1.0f), awake)), dtSec);

  rig.eyeOpenL = lerpf(rig.eyeOpenL, tOpenL, kF);
  rig.eyeOpenR = lerpf(rig.eyeOpenR, tOpenR, kF);
  rig.gazeX = lerpf(rig.gazeX, tGazeX, kM);
  rig.gazeY = lerpf(rig.gazeY, tGazeY, kM);
  rig.joyArcL = lerpf(rig.joyArcL, tJoyL, kM);
  rig.joyArcR = lerpf(rig.joyArcR, tJoyR, kM);
  rig.browRaise = lerpf(rig.browRaise, tBrow, kM);
  rig.cheekPuff = lerpf(rig.cheekPuff, tCheek, kM);
  rig.mouthOpen = lerpf(rig.mouthOpen, tMOpen, kF);
  rig.mouthSmile = lerpf(rig.mouthSmile, tMSmile, kM);
  rig.mouthRound = lerpf(rig.mouthRound, tMRound, kM);
  rig.mouthWidth = lerpf(rig.mouthWidth, tMWidth, kM);
  rig.shiftX = lerpf(rig.shiftX, tShiftX, kM);
  rig.faceScale = lerpf(rig.faceScale, tFaceScale, kM);
  rig.squash = lerpf(rig.squash, tSquash, kM);
  rig.earTiltL = lerpf(rig.earTiltL, tEarL, kM);
  rig.earTiltR = lerpf(rig.earTiltR, tEarR, kM);

  float breathY = sinf(rig.breathPhase) * vibe.breathAmp
                  - fabsf(sinf(rig.breathPhase * 2.0f)) * vibe.hop;
  float bumpY = -sinf(rig.bouncePhase) * 6.5f * rig.bounceAmp;
  float wakeLiftY = rig.wakingUp ? (-sinf(clampf(rig.wakeAgeSec / WAKE_DURATION_SEC, 0.0f, 1.0f) * 3.14159265f) * 3.5f) : 0.0f;
  float brkLiftY = -brk * 7.5f;
  float accSinkY =  acc * 7.5f;
  rig.shiftY = clampf(breathY + bumpY + wakeLiftY + brkLiftY + accSinkY, -11.0f, 11.0f);
}

// ==================== POLISHED POKÉMON × DASAI MOCHI RENDERER ====================

void drawPokemonEar(int xInner, int xOuter, int yBase, float tilt, bool isLeft, float sc) {
  int dir = isLeft ? -1 : 1;
  int span = abs(xOuter - xInner);
  if (span < 6) return;

  int earH = clampi((int)roundf((10.5f + tilt * 2.6f) * sc), 6, 14);
  int flareOut = clampi((int)roundf((5.0f - tilt * 3.2f) * sc), 1, 8);

  float tipX = clampf((float)(xOuter + xInner) * 0.5f + dir * (float)flareOut, 1.0f, 126.0f);
  float tipY = clampf((float)(yBase - earH), 1.0f, 58.0f);

  float outBaseX = clampf((float)xOuter, 1.0f, 126.0f);
  float inBaseX = clampf((float)xInner, 1.0f, 126.0f);

  float outCtrlX = clampf(outBaseX + dir * (3.2f * sc), 1.0f, 126.0f);
  float outCtrlY = clampf((float)yBase - earH * 0.52f, 1.0f, 58.0f);

  float inCtrlX = clampf(inBaseX + dir * (1.5f * sc), 1.0f, 126.0f);
  float inCtrlY = clampf((float)yBase - earH * 0.56f, 1.0f, 58.0f);

  u8g2.setDrawColor(1);

  int minY = clampi((int)floorf(tipY) - 1, 1, 61);
  int maxY = clampi(yBase + 1, 2, 62);
  for (int y = minY; y <= maxY; y++) {
    float t = clampf((float)(yBase - y) / (float)max(1, earH), 0.0f, 1.0f);
    float u = 1.0f - t;

    float edgeA = u * u * outBaseX + 2.0f * u * t * outCtrlX + t * t * tipX;
    float edgeB = u * u * inBaseX  + 2.0f * u * t * inCtrlX  + t * t * tipX;

    int lx = clampi((int)floorf(fminf(edgeA, edgeB)), 1, 126);
    int rx = clampi((int)ceilf(fmaxf(edgeA, edgeB)), 1, 126);
    if (rx >= lx) {
      if (t > 0.66f) { // Solid filled Pikachu-style ear tips
        u8g2.drawHLine(lx, y, rx - lx + 1);
      } else {
        safePixel(lx, y, 1);
        safePixel(rx, y, 1);
      }
    }
  }

  drawAACurve(outBaseX, (float)yBase, outCtrlX, outCtrlY, tipX, tipY, 2);
  drawAACurve(inBaseX, (float)yBase, inCtrlX, inCtrlY, tipX, tipY, 2);
  safePixel((int)roundf(tipX), (int)roundf(tipY), 1);
}

void drawPokemonMochiBody(int cx, int cy, float sc) {
  int sq = (int)roundf(rig.squash * 4.5f);
  int w = clampi((int)roundf((68.0f + sq * 2.0f) * sc), 40, 106);
  int h = clampi((int)roundf((46.0f - sq) * sc), 28, 54);
  int x0 = clampi(cx - w / 2, 2, 125 - w);
  int y0 = clampi(cy - h / 2 + (int)roundf(4.0f * sc), 8, 61 - h);
  int x1 = x0 + w;
  int y1 = y0 + h;

  // Ground shadow that widens on squash and shrinks on jumps
  int lift = max(0, 56 - y1);
  int sw = clampi((int)roundf(w * 0.62f - lift * 2.0f), 14, 72);
  for (int i = -sw; i <= sw; i += 2) {
    safePixel(cx + (i / 2), 62, 1);
  }

  int earInsetInner = clampi((int)roundf(6.0f * sc), 4, 10);
  int earInsetOuter = clampi((int)roundf(18.0f * sc), 12, 24);
  int earBaseY = y0 + 2;

  drawPokemonEar(x0 + earInsetOuter, x0 + earInsetInner, earBaseY, rig.earTiltL, true, sc);
  drawPokemonEar(x1 - earInsetOuter, x1 - earInsetInner, earBaseY, rig.earTiltR, false, sc);

  u8g2.setDrawColor(1);

  // Soft squircle head silhouette
  int c = clampi((int)roundf(11.0f * sc), 6, w / 3);
  int cs = clampi((int)roundf(8.0f * sc), 4, h / 3);
  drawAALine(x0 + c, y0, x1 - c, y0, 1, true);
  drawAACurve((float)x0, (float)(y0 + cs), (float)(x0 + 1), (float)(y0 + 1), (float)(x0 + c), (float)y0, 1);
  drawAACurve((float)(x1 - c), (float)y0, (float)(x1 - 1), (float)(y0 + 1), (float)x1, (float)(y0 + cs), 1);
  u8g2.drawLine(x0, y0 + cs, x0, y1 - cs);
  u8g2.drawLine(x1, y0 + cs, x1, y1 - cs);
  drawAACurve((float)x0, (float)(y1 - cs), (float)(x0 + 1), (float)(y1 - 1), (float)(x0 + c + 2), (float)y1, 1);
  drawAACurve((float)(x1 - c - 2), (float)y1, (float)(x1 - 1), (float)(y1 - 1), (float)x1, (float)(y1 - cs), 1);
  drawAALine(x0 + c + 2, y1, x1 - c - 2, y1, 1, true);

  // "///" cheek blush hatching
  if (rig.cheekPuff > 0.42f) {
    int cheekY = clampi(cy + (int)roundf(6.0f * sc), y0 + 8, y1 - 5);
    int cheekIn = clampi((int)roundf(8.0f * sc), 5, 11);
    for (int k = -1; k <= 1; k++) {
      int bxL = x0 + cheekIn + k * 3;
      int bxR = x1 - cheekIn + k * 3;
      u8g2.drawLine(bxL - 1, cheekY + 1, bxL + 1, cheekY - 1);
      u8g2.drawLine(bxR - 1, cheekY + 1, bxR + 1, cheekY - 1);
    }
  }
}

void drawBrowAccent(int ex, int ey, int halfW, int halfH, float brow, bool isLeft, float sc) {
  if (fabsf(brow) < 0.15f) return;
  int dir = isLeft ? -1 : 1;
  int topY = clampi(ey - halfH - (int)roundf((2.0f + fmaxf(0.0f, brow) * 2.5f) * sc), 6, 60);
  int innerX = clampi(ex - dir * (int)roundf(halfW * 0.65f), 4, 123);
  int outerX = clampi(ex + dir * (int)roundf(halfW * 0.75f), 4, 123);

  int innerY = clampi(topY - (int)roundf(brow * 2.5f * sc), 6, 60);
  int outerY = clampi(topY + (int)roundf(brow * 1.5f * sc), 6, 60);
  drawAACurve((float)innerX, (float)innerY, (float)ex, (float)topY, (float)outerX, (float)outerY, 1);
}

void drawPokemonMochiEye(int ex, int ey, float open, float joyArc, float hitTimer, float brow, bool isLeft, float sc) {
  u8g2.setDrawColor(1);

  if (hitTimer > 0.02f) {
    int w = max(6, (int)roundf(8.5f * sc));
    int d = max(3, (int)roundf(5.0f * sc));
    drawAALine(ex - w, ey - d, ex, ey + 2, 1, true);
    drawAALine(ex, ey + 2, ex + w, ey - d, 1, true);
    return;
  }

  if (joyArc > 0.75f && open < 0.45f) {
    int w = max(7, (int)roundf(9.5f * sc));
    int h = max(5, (int)roundf(6.5f * sc));
    drawAACurve((float)(ex - w), (float)(ey + 2), (float)ex, (float)(ey - h), (float)(ex + w), (float)(ey + 2), 2);
    return;
  }

  if (motion.motionSickness > 0.38f || rig.mood == MOOD_DIZZY) {
    int r = max(7, (int)roundf(9.0f * sc));
    u8g2.drawCircle(ex, ey, r, U8G2_DRAW_ALL);
    float a = rig.dizzySpin;
    int ox = ex + (int)roundf(cosf(a) * (float)(r - 2));
    int oy = ey + (int)roundf(sinf(a) * (float)(r - 2));
    safePixel(ox, oy, 1);
    safePixel(ox + 1, oy, 1);
    safePixel(ox, oy + 1, 1);
    int bx = ex + (int)roundf(cosf(a + 2.4f) * (float)(r - 3));
    int by = ey + (int)roundf(sinf(a + 2.4f) * (float)(r - 3));
    safePixel(bx, by, 1);
    return;
  }

  int halfW = max(7, (int)roundf(10.5f * sc));
  int halfH = clampi((int)roundf(10.5f * open * sc), 1, 14);

  int maxEyeShiftX = max(4, (int)roundf(6.5f * sc));
  int maxEyeShiftY = max(3, (int)roundf(5.0f * sc));
  int px = clampi(ex + (int)roundf(rig.gazeX * (float)maxEyeShiftX), 6, 121);
  int py = clampi(ey + (int)roundf(rig.gazeY * (float)maxEyeShiftY), 10, 56);

  drawBrowAccent(px, py, halfW, halfH, brow, isLeft, sc);

  if (halfH <= 2) {
    drawAALine(px - halfW, py, px + halfW, py, 1, true);
    return;
  }

  drawCleanRect(px - halfW + 2, py - halfH, halfW * 2 - 4, halfH * 2, true, 1);
  drawCleanRect(px - halfW + 1, py - halfH + 1, halfW * 2 - 2, halfH * 2 - 2, true, 1);
  drawCleanRect(px - halfW, py - halfH + 2, halfW * 2, halfH * 2 - 4, true, 1);

  u8g2.setDrawColor(1);
  if (((px + py) & 1) == 0) {
    safePixel(px - halfW + 1, py - halfH, 1);
    safePixel(px + halfW - 2, py - halfH, 1);
  }

  if (halfH >= 4) {
    int sparkW = (sc >= 1.05f) ? 5 : 4;
    int sparkH = (halfH >= 7) ? 5 : 4;
    int spanX = max(1, (halfW * 2 - 2) - sparkW - 2);
    int spanY = max(1, (halfH * 2 - 2) - sparkH - 2);

    int baseX = px - halfW + 2;
    int baseY = py - halfH + 2;
    int sparkX = clampi(baseX + (int)roundf((rig.gazeX * 0.5f + 0.5f) * (float)spanX), px - halfW + 1, px + halfW - sparkW - 1);
    int sparkY = clampi(baseY + (int)roundf((rig.gazeY * 0.5f + 0.5f) * (float)spanY), py - halfH + 1, py + halfH - sparkH - 1);
    drawCleanRect(sparkX, sparkY, sparkW, sparkH, true, 0);

    if (halfH >= 6) {
      int subX = clampi(sparkX + sparkW + 1, px - halfW + 2, px + halfW - 3);
      int subY = clampi(sparkY + sparkH, py - halfH + 2, py + halfH - 3);
      drawCleanRect(subX, subY, 2, 2, true, 0);
    }
  }
}

void drawAnimatedCurvedMouth(int mx, int my, float sc) {
  u8g2.setDrawColor(1);
  float wHalf = clampf((7.0f * rig.mouthWidth + 1.3f * sinf(rig.mouthAnimPhase * 1.05f)) * sc, 3.5f, 13.0f);
  float curveDrop = clampf(rig.mouthSmile * 4.5f * sc, -6.0f, 6.0f);
  float openH = clampf((rig.mouthOpen * 8.0f + 0.9f * sinf(rig.mouthAnimPhase * 1.7f)) * sc, 0.0f, 9.0f);

  int safeMy = clampi(my, 16, 60);
  safePixel(mx, clampi(safeMy - (int)roundf(5.0f * sc), 12, 60), 1);

  if (rig.mouthRound > 0.55f && openH >= 3.0f) {
    int r = clampi((int)roundf(openH * 0.5f), 2, 5);
    u8g2.drawCircle(mx, safeMy + 1, r, U8G2_DRAW_ALL);
    if (r >= 3) {
      safePixel(mx + r, safeMy + 1, 1);
      safePixel(mx - r, safeMy + 1, 1);
    }
    return;
  }

  float xL = (float)mx - wHalf;
  float xR = (float)mx + wHalf;
  float baseY = (float)safeMy;

  if (openH <= 1.2f) {
    drawAACurve(xL, baseY, (float)mx, baseY + curveDrop, xR, baseY, 2);
    return;
  }

  float topY = baseY - openH * 0.35f;
  float botY = baseY + openH * 0.65f;
  float midCtrlY = baseY + curveDrop * 0.75f;

  drawAACurve(xL, topY, (float)mx, midCtrlY - openH * 0.25f, xR, topY, 1);
  drawAACurve(xL, topY + 1.0f, (float)mx, botY + curveDrop * 0.45f, xR, topY + 1.0f, 2);
}

// ==================== MANGA / ANIME MOTION FX ====================

void drawSpeedLines() {
  if (motion.accelIntensity < 0.25f) return;
  float strength = clampf((motion.accelIntensity - 0.25f) / 0.75f, 0.0f, 1.0f);
  int cx = 64 + (int)roundf(rig.shiftX * 0.5f);
  int cy = 32 + (int)roundf(rig.shiftY * 0.4f);
  int count = 8 + (int)roundf(strength * 10.0f);
  float t = (float)millis() * 0.004f;

  u8g2.setDrawColor(1);
  for (int i = 0; i < count; i++) {
    float angle = ((float)i / (float)count) * 6.2831853f + (float)(i & 1) * 0.14f;
    float phase = fmodf(t * (1.6f + (float)(i % 3) * 0.45f) + (float)i * 0.37f, 1.0f);

    float r0 = 26.0f + phase * 42.0f;
    float len = 8.0f + strength * 16.0f + phase * 10.0f;
    float r1 = r0 + len;

    int x0 = cx + (int)roundf(cosf(angle) * r0);
    int y0 = cy + (int)roundf(sinf(angle) * r0 * 0.62f);
    int x1 = cx + (int)roundf(cosf(angle) * r1);
    int y1 = cy + (int)roundf(sinf(angle) * r1 * 0.62f);

    drawAALine(x0, y0, x1, y1, 1, false);
  }
}

void drawBrakeEffect(int cx, int cy) {
  if (motion.brakingIntensity < 0.28f) return;
  float s = clampf((motion.brakingIntensity - 0.28f) / 0.72f, 0.0f, 1.0f);
  float t = (float)millis() * 0.018f;

  u8g2.setDrawColor(1);

  int pad = (int)roundf((1.0f - s) * 8.0f);
  int len = 6 + (int)roundf(s * 8.0f);
  int pulse = (sinf(t * 2.2f) > 0.0f) ? 0 : 1;
  u8g2.drawLine(pad + pulse, pad, pad + len, pad);
  u8g2.drawLine(pad, pad + pulse, pad, pad + len);
  u8g2.drawLine(127 - pad - len, pad, 127 - pad - pulse, pad);
  u8g2.drawLine(127 - pad, pad + pulse, 127 - pad, pad + len);
  u8g2.drawLine(pad + pulse, 63 - pad, pad + len, 63 - pad);
  u8g2.drawLine(pad, 63 - pad - len, pad, 63 - pad - pulse);
  u8g2.drawLine(127 - pad - len, 63 - pad, 127 - pad - pulse, 63 - pad);
  u8g2.drawLine(127 - pad, 63 - pad - len, 127 - pad, 63 - pad - pulse);

  for (int i = 0; i < 3; i++) {
    int sy = 60 + (i & 1) * 2;
    int w = 6 + (int)roundf(s * 10.0f);
    int bx = clampi(cx - 22 + (((int)(t * 3.0f) + i * 19) % 44), 4, 124 - w);
    u8g2.drawHLine(bx, sy, w);
  }

  if (s > 0.45f) {
    int ex = clampi(cx + 38, 10, 122);
    int ey = clampi(cy - 18 + (int)roundf(sinf(t * 2.5f) * 1.5f), 6, 30);
    u8g2.drawLine(ex, ey, ex, ey + 6);
    u8g2.drawLine(ex + 1, ey, ex + 1, ey + 6);
    drawCleanRect(ex, ey + 8, 2, 2, true, 1);
  }
}

void drawBendEffect(int cx, int cy) {
  if (motion.corneringIntensity < 0.25f) return;
  float s = clampf((motion.corneringIntensity - 0.25f) / 0.75f, 0.0f, 1.0f);
  int sLat = (motion.lateralG >= 0.0f) ? 1 : -1;
  int outDir = -sLat;
  float t = (float)millis() * 0.006f;

  u8g2.setDrawColor(1);

  int count = 2 + (int)roundf(s * 2.0f);
  for (int i = 0; i < count; i++) {
    float phase = fmodf(t * 2.0f + (float)i * 0.35f, 1.0f);
    float baseY = 14.0f + (float)i * 14.0f;
    float xStart = (outDir < 0) ? (6.0f + phase * 10.0f) : (121.0f - phase * 10.0f);
    float xMid   = xStart + (float)outDir * (6.0f + s * 6.0f);
    float yEnd   = baseY + 12.0f + roundf(s * 4.0f);
    drawAACurve(xStart, baseY, xMid, (baseY + yEnd) * 0.5f, xStart, yEnd, 1);
  }

  for (int p = 0; p < 3; p++) {
    float age = fmodf(t * 1.8f + (float)p * 0.33f, 1.0f);
    int px = clampi((int)roundf((float)cx + (float)outDir * (26.0f + age * 18.0f)), 4, 123);
    int py = clampi((int)roundf(58.0f - age * 16.0f), 12, 60);
    int r = (age < 0.55f) ? 2 : 1;
    u8g2.drawCircle(px, py, r, U8G2_DRAW_ALL);
  }

  if (s > 0.50f) {
    int dx = clampi(cx + sLat * 28, 6, 121);
    int dy = clampi(cy - 14 + ((int)(t * 6.0f) % 4), 6, 40);
    safePixel(dx, dy, 1);
    u8g2.drawHLine(dx - 1, dy + 1, 3);
    u8g2.drawHLine(dx - 1, dy + 2, 3);
    safePixel(dx, dy + 3, 1);
  }
}

static void drawLightDebrisHalo(int px, int py, uint8_t phaseTick, bool isLeaf) {
  int phase = phaseTick & 3;
  if (isLeaf) {
    safePixel(px, py - 2, 1);
    safePixel(px, py + 2, 1);
    if ((phase & 1) == 0) {
      safePixel(px - 2, py, 1);
      safePixel(px + 2, py + 1, 1);
    } else {
      safePixel(px - 2, py + 1, 1);
      safePixel(px + 2, py, 1);
    }
  } else {
    if (phase == 0)      { safePixel(px + 1, py, 1); safePixel(px, py - 1, 1); }
    else if (phase == 1) { safePixel(px, py + 1, 1); safePixel(px - 1, py, 1); }
    else if (phase == 2) { safePixel(px - 1, py, 1); safePixel(px, py - 1, 1); }
    else                 { safePixel(px + 1, py, 1); safePixel(px, py + 1, 1); }
  }
}

void drawDebrisMotes() {
  u8g2.setDrawColor(1);

  for (uint8_t i = 0; i < MAX_DEBRIS_COUNT; i++) {
    if (!rig.debris[i].active) continue;
    int px = (int)roundf(rig.debris[i].x);
    int py = (int)roundf(rig.debris[i].y);
    if (px < -3 || px > 130 || py < -3 || py > 66) continue;

    uint8_t tick = (uint8_t)(rig.debris[i].phase * 1.6f) + i;
    bool leaf = (rig.debris[i].type == DEBRIS_LEAF);
    drawLightDebrisHalo(px, py, tick, leaf);

    if (leaf) {
      int tilt = clampi((int)roundf(sinf(rig.debris[i].phase) * 2.0f), -2, 2);
      drawAALine(px - 2, py - tilt, px + 2, py + tilt, 1, true);
      safePixel(px, py - 1, 1);
    } else {
      safePixel(px, py, 1);
    }
  }
}

void drawBubbleOverlay(int cx, int cy) {
  (void)cy;
  if (!rig.bubble.active || rig.bubble.progress <= 0.08f) return;

  u8g2.setFont(u8g2_font_6x10_tr);
  int tw = u8g2.getStrWidth(rig.bubble.text);
  int bw = tw + 10;
  int bh = 13;

  int bob = (int)roundf(sinf(rig.bubble.bobPhase) * 0.8f);
  int bx = (rig.bubble.sideSign > 0) ? (126 - bw) : 2;
  int by = clampi(1 + bob, 0, 10);

  float s = rig.bubble.progress;
  int cw = max(10, (int)roundf(bw * s));
  int ch = max(8, (int)roundf(bh * s));
  int x0 = bx + (bw - cw) / 2;
  int y0 = by + (bh - ch) / 2;

  drawCleanRect(x0, y0, cw, ch, true, 0);
  u8g2.setDrawColor(1);
  u8g2.drawLine(x0 + 1, y0, x0 + cw - 2, y0);
  u8g2.drawLine(x0 + 1, y0 + ch - 1, x0 + cw - 2, y0 + ch - 1);
  u8g2.drawLine(x0, y0 + 1, x0, y0 + ch - 2);
  u8g2.drawLine(x0 + cw - 1, y0 + 1, x0 + cw - 1, y0 + ch - 2);

  if (s > 0.45f) {
    int tx = clampi(cx + rig.bubble.sideSign * 10, x0 + 4, x0 + cw - 6);
    u8g2.drawLine(tx - 2, y0 + ch, tx + 2, y0 + ch);
    safePixel(tx, y0 + ch + 1, 1);
    safePixel(tx + rig.bubble.sideSign, y0 + ch + 2, 1);
  }

  if (s > 0.72f) {
    u8g2.drawStr(x0 + (cw - tw) / 2, y0 + ch - 2, rig.bubble.text);
  }
}

void nikoFeedback(const char* txt);

// ==================== DESK COMPANION / MODE MANAGER ====================
// This layer is additive. Existing character drawing and vehicle animation
// functions below are intentionally left untouched.

static float nikoCurrentModeScale(uint32_t nowMs) {
  const float elapsed = (float)(nowMs - nikoModeScaleStartMs);
  const float t = clampf(elapsed / (float)NIKO_MODE_SCALE_MS, 0.0f, 1.0f);
  const float eased = t * t * (3.0f - 2.0f * t); // smoothstep
  return lerpf(nikoModeScaleFrom, nikoModeScaleTo, eased);
}

static const char* nikoModeName() {
  return nikoMode == NIKO_MODE_VEHICLE ? "CAR" : "DESK";
}

static void nikoSetMode(NikoOperatingMode next, uint32_t nowMs) {
  if (next == nikoMode) return;

  // Preserve the actual visible size, including a temporary desk hand-gesture
  // enlargement, then ease to the new mode's target size.
  nikoModeScaleFrom = nikoCurrentModeScale(nowMs);
  if (nikoMode == NIKO_MODE_DESK && next == NIKO_MODE_VEHICLE) {
    nikoModeScaleFrom = clampf(nikoModeScaleFrom + nikoDeskInteractionBoost, 0.70f, 0.98f);
  }
  nikoModeScaleTo = (next == NIKO_MODE_DESK) ? 0.70f : 1.0f;
  nikoModeScaleStartMs = nowMs;

  nikoMode = next;
  nikoModeSinceMs = nowMs;
  nikoDeskPage = 0;
  nikoDeskPageSinceMs = nowMs;
  if (next == NIKO_MODE_DESK) {
    motion.estimatedSpeedMps = 0.0f;
    motion.speedVisualIntensity = 0.0f;
    motion.accelIntensity = 0.0f;
  }
  Serial.print(F("[MODE] -> "));
  Serial.println(nikoModeName());
}

static void nikoUpdateMode(float dtSec, uint32_t nowMs) {
  if (!rawImu.valid || !mpuAvailable) return;

  const float gyroX = rawImu.gx;
  const float gyroY = rawImu.gy;
  const float gyroZ = rawImu.gz;
  const float gyroMag = sqrtf(gyroX * gyroX + gyroY * gyroY + gyroZ * gyroZ);
  const float linX = motion.lpfAx;
  const float linY = motion.lpfAy;
  const float linZ = motion.lpfAz;
  const float linMag = sqrtf(linX * linX + linY * linY + linZ * linZ);

  nikoGyroEnergy = lerpf(nikoGyroEnergy, gyroMag, expAlpha(5.0f, dtSec));
  nikoMotionEnergy = lerpf(nikoMotionEnergy, linMag, expAlpha(4.0f, dtSec));

  // A deliberately higher threshold is required to leave Desk mode. Small
  // hand movements only create a temporary proportional size response.
  const float gyroStrength = gyroMag / NIKO_DESK_GYRO_ENGAGE_RAD;
  const float accelStrength = linMag / NIKO_DESK_ACCEL_ENGAGE;
  const float rawStrength = fmaxf(gyroStrength, accelStrength);
  const bool aboveDeskNoise = rawStrength > 1.0f;
  const float gestureStrength = aboveDeskNoise
      ? clampf((rawStrength - 1.0f) / 5.0f, 0.0f, 1.0f) : 0.0f;

  if (nikoMode == NIKO_MODE_DESK) {
    const float targetBoost = 0.24f * gestureStrength;
    nikoDeskInteractionBoost = lerpf(nikoDeskInteractionBoost, targetBoost,
                                     expAlpha(aboveDeskNoise ? 12.0f : 4.0f, dtSec));

    // A subtle lean follows deliberate movement, but autonomous face animation
    // remains in charge when the sensor is quiet.
    const float targetGestureX = aboveDeskNoise
        ? clampf((-gyroX + 0.5f * linY) * 8.0f, -5.0f, 5.0f) : 0.0f;
    const float targetGestureY = aboveDeskNoise
        ? clampf((gyroY + 0.5f * linX) * 5.0f, -3.0f, 3.0f) : 0.0f;
    nikoDeskGestureX = lerpf(nikoDeskGestureX, targetGestureX,
                             expAlpha(aboveDeskNoise ? 9.0f : 3.0f, dtSec));
    nikoDeskGestureY = lerpf(nikoDeskGestureY, targetGestureY,
                             expAlpha(aboveDeskNoise ? 9.0f : 3.0f, dtSec));

    const bool strongCarGesture =
        (gyroMag >= NIKO_CAR_GYRO_TRIGGER_RAD) ||
        (linMag >= NIKO_CAR_ACCEL_TRIGGER);
    if (strongCarGesture) {
      if (nikoCarTriggerSinceMs == 0) nikoCarTriggerSinceMs = nowMs;
      if ((nowMs - nikoCarTriggerSinceMs) >= NIKO_CAR_TRIGGER_HOLD_MS) {
        nikoCarTriggerSinceMs = 0;
        nikoSetMode(NIKO_MODE_VEHICLE, nowMs);
        nikoDeskInteractionBoost = 0.0f;
        nikoDeskGestureX = 0.0f;
        nikoDeskGestureY = 0.0f;
        nikoLastVehicleEvidenceMs = nowMs;
        nikoVehicleEvidenceSeen = true;
      }
    } else {
      nikoCarTriggerSinceMs = 0;
    }
  } else {
    // In Car mode, only movement clearly above the idle/vibration floor resets
    // the return timer. Tiny engine/sensor noise cannot keep the display awake.
    const bool meaningfulCarMovement =
        (gyroMag >= NIKO_CAR_MOTION_GYRO_RAD) ||
        (linMag >= NIKO_CAR_MOTION_ACCEL);
    if (meaningfulCarMovement) {
      nikoLastVehicleEvidenceMs = nowMs;
      nikoVehicleEvidenceSeen = true;
    }

    if (nikoVehicleEvidenceSeen &&
        (nowMs - nikoLastVehicleEvidenceMs) >= NIKO_DESK_RETURN_MS) {
      nikoSetMode(NIKO_MODE_DESK, nowMs);
      nikoDeskInteractionBoost = 0.0f;
      nikoDeskGestureX = 0.0f;
      nikoDeskGestureY = 0.0f;
      nikoVehicleEvidenceSeen = false;
    }
  }

  // Crucial isolation: the desk character must not inherit the vehicle's
  // braking/cornering/bump reactions. The IMU is used above only for the
  // temporary desk size/lean interaction and the mode transition.
  if (nikoMode == NIKO_MODE_DESK) {
    motion.corneringIntensity = 0.0f;
    motion.brakingIntensity = 0.0f;
    motion.accelEventIntensity = 0.0f;
    motion.speedVisualIntensity = 0.0f;
    motion.accelIntensity = 0.0f;
    motion.motionSickness = 0.0f;
    motion.verticalShockMps2 = 0.0f;
    motion.longitudinalG = 0.0f;
    motion.lateralG = 0.0f;
    motion.estimatedSpeedMps = 0.0f;
    rig.shaking = false;
    rig.shakeAmp = 0.0f;
  }

  if (nikoMode == NIKO_MODE_DESK && nowMs >= nikoDeskMoodAtMs) {
    // Autonomous desk personality uses the existing rig and original renderer.
    const uint8_t pick = (uint8_t)(nextRand() % 8U);
    if (pick == 0) {
      setMood(MOOD_CURIOUS, 1500UL, nowMs);
      rig.targetGazeX = (nextRand() & 1U) ? 0.75f : -0.75f;
      rig.targetGazeY = -0.25f;
      rig.lookTimerSec = 0.05f;
    } else if (pick == 1) {
      setMood(MOOD_HAPPY, 1400UL, nowMs);
      rig.bounceAmp = fmaxf(rig.bounceAmp, 1.25f);
      rig.bouncePhase = 0.0f;
    } else if (pick == 2) {
      setMood(MOOD_SLEEPY, 1900UL, nowMs);
      rig.targetGazeY = 0.70f;
      rig.lookTimerSec = 0.05f;
    } else if (pick == 3) {
      rig.blinking = true;
      rig.doubleBlink = true;
      rig.blinkProg = 0.0f;
    } else if (pick == 4) {
      setMood(MOOD_EXCITED, 1250UL, nowMs);
      rig.bounceAmp = fmaxf(rig.bounceAmp, 1.55f);
      rig.bouncePhase = 0.0f;
    } else if (pick == 5) {
      setMood(MOOD_CONFUSED, 1450UL, nowMs);
      rig.targetGazeX = (nextRand() & 1U) ? -0.85f : 0.85f;
      rig.lookTimerSec = 0.05f;
    } else if (pick == 6) {
      rig.targetGazeX = randRange(-0.8f, 0.8f);
      rig.targetGazeY = randRange(-0.45f, 0.45f);
      rig.lookTimerSec = 0.05f;
    } else {
      rig.bounceAmp = fmaxf(rig.bounceAmp, 1.10f);
      rig.bouncePhase = 0.0f;
    }
    nikoDeskMoodAtMs = nowMs + 4500UL + (nextRand() % 4000UL);
  }
}

static void nikoUpdateDeskPage(uint32_t nowMs) {
  // The desk presentation is now a single persistent composition:
  // animated face behind, clock panel in the foreground. No page switching.
  (void)nowMs;
  nikoDeskPage = 0;
}

static void nikoDrawDeskComposite(uint32_t nowMs) {
  // Draw the existing animated character first. Its rig, expressions, eye
  // movement and timing are unchanged; only its desk-mode placement/scale differ.
  // Give the face more visible room to express itself above the clock.
  // The clock is painted afterwards, so any overlap is cleanly masked.
  const float modeScale = nikoCurrentModeScale(nowMs);
  const float deskScale = modeScale + nikoDeskInteractionBoost;
  const float deskMaxScale = 0.94f;
  const float sc = clampf(rig.faceScale * deskScale, 0.42f, deskMaxScale);
  // Keep the idle face completely above the clock mask. A little overlap is
  // allowed only while the user deliberately enlarges it with a hand gesture.
  const float carBlend = clampf((modeScale - 0.70f) / 0.30f, 0.0f, 1.0f);
  const int baseY = (int)roundf(13.0f + 25.0f * carBlend);
  const int cx = 64 + (int)roundf(rig.shiftX * 0.70f + nikoDeskGestureX);
  const int cy = baseY + (int)roundf(rig.shiftY * 0.62f + nikoDeskGestureY);
  const int tilt = 0;

  if (!nikoShowFace(cx, cy, sc)) {
  drawPokemonMochiBody(cx, cy, sc);
  drawPokemonMochiEye(sx(cx, -16.0f, sc), cy + (int)roundf(-2.0f * sc) + tilt,
                      rig.eyeOpenL, rig.joyArcL, rig.hitTimerL, rig.browRaise, true, sc);
  drawPokemonMochiEye(sx(cx, 16.0f, sc), cy + (int)roundf(-2.0f * sc) - tilt,
                      rig.eyeOpenR, rig.joyArcR, rig.hitTimerR, rig.browRaise, false, sc);
  drawAnimatedCurvedMouth(cx, cy + (int)roundf(14.0f * sc), sc);
  }
  drawDebrisMotes();
  drawBubbleOverlay(cx, cy);

  // Clear the left/right clock lanes and the bottom date strip. Keep the
  // character/eyes visible in the centre of the display.
  u8g2.setDrawColor(0);
  u8g2.drawBox(0, 23, 37, 26);
  u8g2.drawBox(91, 23, 37, 26);
  u8g2.drawBox(0, 51, 128, 13);
  u8g2.setDrawColor(1);

  int hourValue = -1;
  int minuteValue = -1;
  struct tm clockTm = {};
  if (nikoClockValid) {
    const time_t now = time(nullptr);
    if (localtime_r(&now, &clockTm)) {
      hourValue = clockTm.tm_hour;
      minuteValue = clockTm.tm_min;
    }
  }

  char hourBuf[3] = "--";
  char minuteBuf[3] = "--";
  char dateBuf[20] = "WAITING FOR PHONE";
  if (hourValue >= 0 && minuteValue >= 0) {
    snprintf(hourBuf, sizeof(hourBuf), "%02d", hourValue);
    snprintf(minuteBuf, sizeof(minuteBuf), "%02d", minuteValue);
    static const char* const weekdays[] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};
    static const char* const months[] = {"JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC"};
    snprintf(dateBuf, sizeof(dateBuf), "%s  %02d %s", weekdays[clockTm.tm_wday],
             clockTm.tm_mday, months[clockTm.tm_mon]);
  }

  // Oversized split clock: hours left, animated face/eyes in the middle,
  // minutes right. The centre is deliberately left free of clock glyphs.
  u8g2.setFont(u8g2_font_logisoso24_tn);
  u8g2.drawStr(2, 47, hourBuf);
  const int minuteWidth = u8g2.getStrWidth(minuteBuf);
  u8g2.drawStr(126 - minuteWidth, 47, minuteBuf);

  u8g2.setFont(u8g2_font_5x7_tf);
  const int dateWidth = u8g2.getStrWidth(dateBuf);
  u8g2.drawStr((128 - dateWidth) / 2, 63, dateBuf);

  (void)nowMs;
}

static void nikoSetClockFromCommand(const char* args) {
  int year, month, day, hour, minute;
  if (sscanf(args, "%d-%d-%d %d:%d", &year, &month, &day, &hour, &minute) != 5 ||
      year < 2024 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31 ||
      hour < 0 || hour > 23 || minute < 0 || minute > 59) {
    nikoFeedback("Use: clock YYYY-MM-DD HH:MM (24-hour)");
    return;
  }
  struct tm t = {};
  t.tm_year = year - 1900; t.tm_mon = month - 1; t.tm_mday = day;
  t.tm_hour = hour; t.tm_min = minute; t.tm_sec = 0; t.tm_isdst = -1;
  time_t epoch = mktime(&t);
  struct timeval tv;
  tv.tv_sec = epoch;
  tv.tv_usec = 0;
  settimeofday(&tv, nullptr);
  nikoClockValid = true;
  nikoFeedback("CLOCK SET; time continues through deep sleep while battery remains connected");
}

#if NIKO_POWER_SWITCH_ENABLED
static void nikoEnterDeepSleep() {
  Serial.println(F("[POWER] switch OFF -> preparing deep sleep"));
  if (oledAvailable) u8g2.setPowerSave(1);
  digitalWrite(NEOPIXEL_PIN, LOW);
  if (mpuAvailable) writeMpuReg(mpuActiveAddr, 0x6B, 0x40); // MPU6050 sleep bit
  delay(40);

  // GPIO10 is held high (switch open/OFF); wake when switch closes to GND/LOW.
  pinMode(NIKO_POWER_SWITCH_PIN, INPUT_PULLUP);
  // Leave RTC power-domain selection to the ESP32-H2 Arduino core defaults.
  esp_sleep_enable_ext1_wakeup(1ULL << NIKO_POWER_SWITCH_PIN, ESP_EXT1_WAKEUP_ANY_LOW);
  Serial.flush();
  esp_deep_sleep_start();
}

static void nikoCheckPowerSwitch(uint32_t nowMs) {
  const bool offLevel = (digitalRead(NIKO_POWER_SWITCH_PIN) == HIGH);
  if (!offLevel) {
    nikoSwitchHighSinceMs = 0;
    return;
  }
  if (nikoSwitchHighSinceMs == 0) nikoSwitchHighSinceMs = nowMs;
  if ((nowMs - nikoSwitchHighSinceMs) >= NIKO_SWITCH_DEBOUNCE_MS) nikoEnterDeepSleep();
}
#endif // NIKO_POWER_SWITCH_ENABLED

// ==================== END DESK COMPANION ADDITIONS ====================

// ==================== BLE TAKEOVER, ANIMATIONS & LIVE TUNING ====================

// The BLE receive path accepts newline-terminated commands from Niko Companion.
// generic text-UART transmit function. Feedback is therefore reported on USB Serial.
void nikoFeedback(const char* txt) {
  Serial.print(F("[NIKO] "));
  Serial.println(txt);
}

void nikoSendInfo() {
  Serial.printf(
    "[CFG] overall=%.2f accel=%.3fG brake=%.3fG bend=%.3fG sharp=%.3fG bump=%.2fm/s2 bubble=%.2fx notifHold=%.1fs HUD=%d NikoBLE=%d\n",
    nikoCfg.overall, nikoCfg.accelTrig, nikoCfg.brakeTrig, nikoCfg.bendFull,
    nikoCfg.sharpTrig, nikoCfg.bumpTrig, nikoCfg.bubbleHold, nikoCfg.alertHold,
    nikoHudEnabled ? 1 : 0, nikoBleConnected ? 1 : 0
  );
}

// Save/load only the live tuning values. OLED and animation state are not stored or changed.
bool nikoSaveSettings() {
  if (!nikoPrefs.begin(NIKO_PREF_NAMESPACE, false)) {
    nikoFeedback("NVS open failed; settings not saved");
    return false;
  }
  nikoPrefs.putUInt("version", NIKO_PREF_VERSION);
  nikoPrefs.putFloat("overall", nikoCfg.overall);
  nikoPrefs.putFloat("accel", nikoCfg.accelTrig);
  nikoPrefs.putFloat("brake", nikoCfg.brakeTrig);
  nikoPrefs.putFloat("bend", nikoCfg.bendFull);
  nikoPrefs.putFloat("sharp", nikoCfg.sharpTrig);
  nikoPrefs.putFloat("bump", nikoCfg.bumpTrig);
  nikoPrefs.putFloat("bubble", nikoCfg.bubbleHold);
  nikoPrefs.putFloat("hold", nikoCfg.alertHold);
  nikoPrefs.end();
  nikoFeedback("SETTINGS SAVED to this Niko's flash");
  nikoSendInfo();
  return true;
}

bool nikoLoadSettings() {
  if (!nikoPrefs.begin(NIKO_PREF_NAMESPACE, true)) {
    nikoFeedback("NVS open failed; defaults kept");
    return false;
  }
  const uint32_t version = nikoPrefs.getUInt("version", 0);
  if (version != NIKO_PREF_VERSION) {
    nikoPrefs.end();
    nikoFeedback("No saved settings; defaults kept");
    return false;
  }

  // Apply the same limits as live tuning commands to reject invalid stored values.
  nikoCfg.overall    = clampf(nikoPrefs.getFloat("overall", nikoCfg.overall), 0.25f, 3.00f);
  nikoCfg.accelTrig  = clampf(nikoPrefs.getFloat("accel", nikoCfg.accelTrig), 0.02f, 0.80f);
  nikoCfg.brakeTrig  = clampf(nikoPrefs.getFloat("brake", nikoCfg.brakeTrig), 0.02f, 0.80f);
  nikoCfg.bendFull   = clampf(nikoPrefs.getFloat("bend", nikoCfg.bendFull), 0.02f, 0.80f);
  nikoCfg.sharpTrig  = clampf(nikoPrefs.getFloat("sharp", nikoCfg.sharpTrig), 0.02f, 0.80f);
  nikoCfg.bumpTrig   = clampf(nikoPrefs.getFloat("bump", nikoCfg.bumpTrig), 0.30f, 15.0f);
  nikoCfg.bubbleHold = clampf(nikoPrefs.getFloat("bubble", nikoCfg.bubbleHold), 0.30f, 5.00f);
  nikoCfg.alertHold  = clampf(nikoPrefs.getFloat("hold", nikoCfg.alertHold), 1.00f, 15.00f);
  nikoPrefs.end();

  if (nikoTakeover.active && nikoTakeover.current.type != NKO_ALERT_CALL) {
    nikoTakeover.holdSec = nikoCfg.alertHold;
  }
  nikoFeedback("SAVED SETTINGS LOADED");
  nikoSendInfo();
  return true;
}

void nikoFactorySettings() {
  nikoCfg = NikoTuneCfg();
  if (nikoTakeover.active && nikoTakeover.current.type != NKO_ALERT_CALL) {
    nikoTakeover.holdSec = nikoCfg.alertHold;
  }
  nikoSaveSettings();
  nikoFeedback("FACTORY DEFAULTS RESTORED and saved");
}

void nikoApplyTuneValue(char key, float v) {
  switch (key) {
    case 'o': nikoCfg.overall    = clampf(v, 0.25f, 3.00f); break;
    case 'a': nikoCfg.accelTrig  = clampf(v, 0.02f, 0.80f); break;
    case 'b': nikoCfg.brakeTrig  = clampf(v, 0.02f, 0.80f); break;
    case 'c': nikoCfg.bendFull   = clampf(v, 0.02f, 0.80f); break;
    case 's': nikoCfg.sharpTrig  = clampf(v, 0.02f, 0.80f); break;
    case 'u': nikoCfg.bumpTrig   = clampf(v, 0.30f, 15.0f); break;
    case 'd': nikoCfg.bubbleHold = clampf(v, 0.30f, 5.00f); break;
    case 't':
      nikoCfg.alertHold = clampf(v, 1.00f, 15.0f);
      if (nikoTakeover.active && nikoTakeover.current.type != NKO_ALERT_CALL) {
        nikoTakeover.holdSec = nikoCfg.alertHold;
      }
      break;
    default: break;
  }
  nikoSendInfo();
}

void nikoStartTakeover(NikoBleAlertType type, const char* sender, const char* msg) {
  nikoTakeover.active = true;
  nikoTakeover.phase = NKO_PHASE_FADE_OUT;
  nikoTakeover.phaseAge = 0.0f;
  nikoTakeover.marquee = 0.0f;
  nikoTakeover.current.type = type;
  strlcpy(nikoTakeover.current.sender, (sender && sender[0]) ? sender : "Unknown", sizeof(nikoTakeover.current.sender));
  strlcpy(nikoTakeover.current.msg, msg ? msg : "", sizeof(nikoTakeover.current.msg));
  nikoTakeover.holdSec = (type == NKO_ALERT_CALL) ? 18.0f : nikoCfg.alertHold;
}

void nikoQueueAlert(NikoBleAlertType type, const char* sender, const char* msg) {
  if (type == NKO_ALERT_CALL) {
    nikoTakeover.queueCount = 0;
    nikoStartTakeover(NKO_ALERT_CALL, sender, msg);
    return;
  }
  if (!nikoTakeover.active) {
    nikoStartTakeover(type, sender, msg);
    return;
  }
  if (nikoTakeover.queueCount < 5) {
    NikoBleAlertItem &slot = nikoTakeover.queue[nikoTakeover.queueCount++];
    slot.type = type;
    strlcpy(slot.sender, (sender && sender[0]) ? sender : "Alert", sizeof(slot.sender));
    strlcpy(slot.msg, msg ? msg : "", sizeof(slot.msg));
  }
}

void nikoAnswerCall() {
  if (nikoTakeover.active && nikoTakeover.current.type == NKO_ALERT_CALL) {
    nikoTakeover.phase = NKO_PHASE_CALL_CONNECTED;
    nikoTakeover.phaseAge = 0.0f;
    nikoFeedback("CALL CONNECTED");
  }
}

void nikoDeclineCall() {
  if (nikoTakeover.active && nikoTakeover.current.type == NKO_ALERT_CALL) {
    nikoTakeover.phase = NKO_PHASE_CALL_ENDED;
    nikoTakeover.phaseAge = 0.0f;
    nikoFeedback("CALL ENDED");
  }
}

void nikoProcessCommand(const char* raw, uint32_t nowMs) {
  char cmd[160];
  strlcpy(cmd, raw, sizeof(cmd));
  size_t len = strlen(cmd);
  while (len > 0 && (cmd[len - 1] == '\r' || cmd[len - 1] == '\n' || cmd[len - 1] == ' ')) cmd[--len] = '\0';
  if (!len) return;

  if (strncasecmp(cmd, "show ", 5) == 0) { nikoShowCommand(cmd + 5); return; }
  if (strncasecmp(cmd, "vibe ", 5) == 0) { nikoVibeCommand(cmd + 5); return; }
  if (strncasecmp(cmd, "clock ", 6) == 0) { nikoSetClockFromCommand(cmd + 6); return; }
  if (strcasecmp(cmd, "mode") == 0) {
    Serial.printf("[MODE] %s | vibration=%d\n", nikoModeName(), imuNoise.active ? 1 : 0);
    return;
  }
  if (strcasecmp(cmd, "i") == 0 || strcasecmp(cmd, "info") == 0) {
    nikoSendInfo();
    return;
  }

  if (strcasecmp(cmd, "save") == 0) {
    nikoSaveSettings();
    return;
  }
  if (strcasecmp(cmd, "load") == 0) {
    nikoLoadSettings();
    return;
  }
  if (strcasecmp(cmd, "factory") == 0 || strcasecmp(cmd, "defaults") == 0) {
    nikoFactorySettings();
    return;
  }

  // Live tuning over USB Serial or Niko Companion BLE writes.
  // Accept compact keys (a/b/c/...) and readable aliases (accel/brake/corner/...).
  char tuneCmd[160];
  strlcpy(tuneCmd, cmd, sizeof(tuneCmd));
  char* separator = strpbrk(tuneCmd, " :=");
  if (separator) {
    *separator++ = '\0';
    while (*separator == ' ' || *separator == ':' || *separator == '=') separator++;

    char key = 0;
    if (!strcasecmp(tuneCmd, "o") || !strcasecmp(tuneCmd, "overall") || !strcasecmp(tuneCmd, "sensitivity") || !strcasecmp(tuneCmd, "sens")) key = 'o';
    else if (!strcasecmp(tuneCmd, "a") || !strcasecmp(tuneCmd, "accel") || !strcasecmp(tuneCmd, "acceleration") || !strcasecmp(tuneCmd, "acceltrig")) key = 'a';
    else if (!strcasecmp(tuneCmd, "b") || !strcasecmp(tuneCmd, "brake") || !strcasecmp(tuneCmd, "braking") || !strcasecmp(tuneCmd, "braketrig")) key = 'b';
    else if (!strcasecmp(tuneCmd, "c") || !strcasecmp(tuneCmd, "corner") || !strcasecmp(tuneCmd, "bend") || !strcasecmp(tuneCmd, "cornering")) key = 'c';
    else if (!strcasecmp(tuneCmd, "s") || !strcasecmp(tuneCmd, "sharp") || !strcasecmp(tuneCmd, "sharpturn")) key = 's';
    else if (!strcasecmp(tuneCmd, "u") || !strcasecmp(tuneCmd, "bump") || !strcasecmp(tuneCmd, "shock")) key = 'u';
    else if (!strcasecmp(tuneCmd, "d") || !strcasecmp(tuneCmd, "bubble") || !strcasecmp(tuneCmd, "bubblehold")) key = 'd';
    else if (!strcasecmp(tuneCmd, "t") || !strcasecmp(tuneCmd, "hold") || !strcasecmp(tuneCmd, "notificationhold")) key = 't';

    if (key) {
      char* valueEnd = nullptr;
      float value = strtof(separator, &valueEnd);
      while (valueEnd && (*valueEnd == ' ' || *valueEnd == '\t')) valueEnd++;
      if (valueEnd != separator && valueEnd && *valueEnd == '\0' && isfinite(value)) {
        nikoApplyTuneValue(key, value);
      } else {
        nikoFeedback("Invalid tuning value. Use: a 0.118, b 0.153, c 0.153, etc.");
      }
      return;
    }
  }

  if (strcasecmp(cmd, "ANS") == 0 || strcasecmp(cmd, "ANSWER") == 0) { nikoAnswerCall(); return; }
  if (strcasecmp(cmd, "DEC") == 0 || strcasecmp(cmd, "DECLINE") == 0) { nikoDeclineCall(); return; }
  if (strcasecmp(cmd, "Z") == 0 || strcasecmp(cmd, "ZERO") == 0) {
    nikoFeedback("CALIBRATING...");
    calibrateSensor();
    nikoFeedback("CAL OK");
    return;
  }
  if (strcasecmp(cmd, "HUD") == 0 || strcasecmp(cmd, "G") == 0) {
    nikoHudEnabled = !nikoHudEnabled;
    nikoFeedback(nikoHudEnabled ? "HUD ON" : "HUD OFF");
    return;
  }
  if (strcasecmp(cmd, "SENS+") == 0) { nikoApplyTuneValue('o', nikoCfg.overall + 0.15f); return; }
  if (strcasecmp(cmd, "SENS-") == 0) { nikoApplyTuneValue('o', nikoCfg.overall - 0.15f); return; }
  if (strncasecmp(cmd, "SENS:", 5) == 0) { nikoApplyTuneValue('o', strtof(cmd + 5, nullptr)); return; }
  if (strcasecmp(cmd, "P") == 0 || strcasecmp(cmd, "PRINT") == 0) {
    nikoSendInfo();
    Serial.println(F("\n// --- EXPORTED CONSTANTS ---"));
    Serial.printf("static const float CORNERING_DEADBAND_G = %.3ff;\n", nikoEff(CORNERING_DEADBAND_G, CORNERING_FULL_G, nikoCfg.bendFull));
    Serial.printf("static const float CORNERING_FULL_G     = %.3ff;\n", nikoEff(CORNERING_FULL_G,     CORNERING_FULL_G, nikoCfg.bendFull));
    Serial.printf("static const float SHARP_CORNER_TRIG_G  = %.3ff;\n", nikoEff(SHARP_CORNER_TRIG_G,  SHARP_CORNER_TRIG_G, nikoCfg.sharpTrig));
    Serial.printf("static const float SHARP_CORNER_REL_G   = %.3ff;\n", nikoEff(SHARP_CORNER_REL_G,   SHARP_CORNER_TRIG_G, nikoCfg.sharpTrig));
    Serial.printf("static const float BRAKE_START_G        = %.3ff;\n", nikoEff(BRAKE_START_G,        HIGH_BRAKE_TRIG_G, nikoCfg.brakeTrig));
    Serial.printf("static const float BRAKE_FULL_G         = %.3ff;\n", nikoEff(BRAKE_FULL_G,         HIGH_BRAKE_TRIG_G, nikoCfg.brakeTrig));
    Serial.printf("static const float HIGH_BRAKE_TRIG_G    = %.3ff;\n", nikoEff(HIGH_BRAKE_TRIG_G,    HIGH_BRAKE_TRIG_G, nikoCfg.brakeTrig));
    Serial.printf("static const float SUDDEN_BRAKE_REL_G   = %.3ff;\n", nikoEff(SUDDEN_BRAKE_REL_G,   HIGH_BRAKE_TRIG_G, nikoCfg.brakeTrig));
    Serial.printf("static const float ACCEL_START_G        = %.3ff;\n", nikoEff(ACCEL_START_G,        HIGH_ACCEL_TRIG_G, nikoCfg.accelTrig));
    Serial.printf("static const float ACCEL_FULL_G         = %.3ff;\n", nikoEff(ACCEL_FULL_G,         HIGH_ACCEL_TRIG_G, nikoCfg.accelTrig));
    Serial.printf("static const float HIGH_ACCEL_TRIG_G    = %.3ff;\n", nikoEff(HIGH_ACCEL_TRIG_G,    HIGH_ACCEL_TRIG_G, nikoCfg.accelTrig));
    Serial.printf("static const float ACCEL_REL_G          = %.3ff;\n", nikoEff(ACCEL_REL_G,          HIGH_ACCEL_TRIG_G, nikoCfg.accelTrig));
    Serial.printf("static const float BUMP_SHOCK_TRIG_MPS2 = %.3ff;\n", nikoEff(BUMP_SHOCK_TRIG_MPS2, BUMP_SHOCK_TRIG_MPS2, nikoCfg.bumpTrig));
    Serial.printf("static const float BUMP_SHOCK_REL_MPS2  = %.3ff;\n", nikoEff(BUMP_SHOCK_REL_MPS2,  BUMP_SHOCK_TRIG_MPS2, nikoCfg.bumpTrig));
    Serial.printf("static const float BUBBLE_HOLD_MUL      = %.2ff;\n", nikoCfg.bubbleHold);
    return;
  }
  if (strcasecmp(cmd, "HELP") == 0 || strcasecmp(cmd, "?") == 0) {
    nikoFeedback("i | o/a/b/c/s/u/d/t <val> | z | g | p | CALL:Name | WA:Name|Msg | ANS | DEC");
    return;
  }
  if (strcasecmp(cmd, "W") == 0) { startWakeUpAnimation(nowMs, true); return; }
  if (strcasecmp(cmd, "S") == 0) { startPetHeadShake(1.0f, nowMs, true); return; }
  if (strcasecmp(cmd, "L") == 0) { rig.targetGazeX = -0.95f; rig.targetGazeY = 0.0f; rig.lookTimerSec = 2.5f; return; }
  if (strcasecmp(cmd, "R") == 0) { rig.targetGazeX =  0.95f; rig.targetGazeY = 0.0f; rig.lookTimerSec = 2.5f; return; }
  if (strcasecmp(cmd, "U") == 0) { rig.targetGazeX =  0.0f;  rig.targetGazeY = -0.90f; rig.lookTimerSec = 2.5f; return; }
  if (strcasecmp(cmd, "D") == 0) { rig.targetGazeX =  0.0f;  rig.targetGazeY =  0.95f; rig.lookTimerSec = 2.5f; return; }
  if (strcasecmp(cmd, "C") == 0) { rig.targetGazeX =  0.0f;  rig.targetGazeY =  0.0f; rig.lookTimerSec = 2.5f; return; }
  if (strcmp(cmd, "1") == 0) { u8g2.setContrast(25); return; }
  if (strcmp(cmd, "2") == 0) { u8g2.setContrast(85); return; }
  if (strcmp(cmd, "3") == 0) { u8g2.setContrast(180); return; }

  auto split = [&](const char* src, char* sOut, size_t sLen, char* mOut, size_t mLen) {
    const char* p = strchr(src, '|');
    if (p) {
      size_t n = min((size_t)(p - src), sLen - 1);
      memcpy(sOut, src, n); sOut[n] = '\0';
      strlcpy(mOut, p + 1, mLen);
    } else {
      strlcpy(sOut, src, sLen); mOut[0] = '\0';
    }
  };

  char sender[24] = {0}, msg[64] = {0};
  if (strncasecmp(cmd, "CALL:", 5) == 0) { split(cmd + 5, sender, sizeof(sender), msg, sizeof(msg)); nikoQueueAlert(NKO_ALERT_CALL, sender, msg); }
  else if (strncasecmp(cmd, "WA:", 3) == 0) { split(cmd + 3, sender, sizeof(sender), msg, sizeof(msg)); nikoQueueAlert(NKO_ALERT_WA, sender, msg); }
  else if (strncasecmp(cmd, "SMS:", 4) == 0) { split(cmd + 4, sender, sizeof(sender), msg, sizeof(msg)); nikoQueueAlert(NKO_ALERT_SMS, sender, msg); }
  else if (strncasecmp(cmd, "APP:", 4) == 0) { split(cmd + 4, sender, sizeof(sender), msg, sizeof(msg)); nikoQueueAlert(NKO_ALERT_APP, sender, msg); }
}

// Niko Companion V1 BLE receive path. Commands are newline terminated ASCII.
class NikoServerCallbacks final : public BLEServerCallbacks {
  void onConnect(BLEServer* server) override {
    (void)server;
    nikoBleConnected = true;
    nikoBleRxLine = "";
    Serial.println(F("[NIKO BLE] Phone connected"));
  }
  void onDisconnect(BLEServer* server) override {
    (void)server;
    nikoBleConnected = false;
    nikoBleRxLine = "";
    nikoBleAdvertisingRestart = true;
    Serial.println(F("[NIKO BLE] Phone disconnected"));
  }
};

class NikoRxCallbacks final : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    std::string value = characteristic->getValue();
    for (size_t i = 0; i < value.size(); ++i) {
      const char c = value[i];
      if (c == '\r' || c == '\n') {
        if (nikoBleRxLine.length() > 0) {
          Serial.print(F("[NIKO BLE RX] "));
          Serial.println(nikoBleRxLine);
          nikoProcessCommand(nikoBleRxLine.c_str(), millis());
          nikoBleRxLine = "";
        }
      } else if (c >= 32 && c <= 126 && nikoBleRxLine.length() < 159) {
        nikoBleRxLine += c;
      }
    }
  }
};

static void nikoInitBle() {
  BLEDevice::init("Niko");
  nikoBleServer = BLEDevice::createServer();
  nikoBleServer->setCallbacks(new NikoServerCallbacks());
  BLEService* service = nikoBleServer->createService(NIKO_BLE_SERVICE_UUID);
  nikoBleRx = service->createCharacteristic(
    NIKO_BLE_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  nikoBleRx->setCallbacks(new NikoRxCallbacks());
  service->start();
  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(NIKO_BLE_SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->start();
  Serial.println(F("[NIKO BLE] Companion service ready; advertise name: Niko"));
}

void nikoUpdateTakeover(float dtSec) {
  if (!nikoTakeover.active) return;
  nikoTakeover.phaseAge += dtSec;
  switch (nikoTakeover.phase) {
    case NKO_PHASE_FADE_OUT:
      if (nikoTakeover.phaseAge >= 0.25f) { nikoTakeover.phase = NKO_PHASE_ICON_SPLASH; nikoTakeover.phaseAge = 0.0f; }
      break;
    case NKO_PHASE_ICON_SPLASH:
      if (nikoTakeover.phaseAge >= 0.85f) { nikoTakeover.phase = NKO_PHASE_FADE_TO_ALERT; nikoTakeover.phaseAge = 0.0f; }
      break;
    case NKO_PHASE_FADE_TO_ALERT:
      if (nikoTakeover.phaseAge >= 0.22f) { nikoTakeover.phase = NKO_PHASE_ALERT_ACTIVE; nikoTakeover.phaseAge = 0.0f; }
      break;
    case NKO_PHASE_ALERT_ACTIVE:
      nikoTakeover.marquee += dtSec * 22.0f;
      if (nikoTakeover.current.type != NKO_ALERT_CALL && nikoTakeover.phaseAge >= nikoTakeover.holdSec) {
        nikoTakeover.phase = NKO_PHASE_FADE_RETURN; nikoTakeover.phaseAge = 0.0f;
      }
      break;
    case NKO_PHASE_CALL_CONNECTED:
    case NKO_PHASE_CALL_ENDED:
      if (nikoTakeover.phaseAge >= 2.0f) { nikoTakeover.phase = NKO_PHASE_FADE_RETURN; nikoTakeover.phaseAge = 0.0f; }
      break;
    case NKO_PHASE_FADE_RETURN:
      if (nikoTakeover.phaseAge >= 0.28f) {
        if (nikoTakeover.queueCount > 0) {
          NikoBleAlertItem next = nikoTakeover.queue[0];
          for (uint8_t i = 1; i < nikoTakeover.queueCount; i++) nikoTakeover.queue[i - 1] = nikoTakeover.queue[i];
          nikoTakeover.queueCount--;
          nikoStartTakeover(next.type, next.sender, next.msg);
        } else {
          nikoTakeover.active = false;
          nikoTakeover.phase = NKO_PHASE_NONE;
        }
      }
      break;
    default: break;
  }
}

void nikoApplyBayerDither(float strength) {
  strength = clampf(strength, 0.0f, 1.0f);
  if (strength <= 0.02f) return;
  uint8_t thresh = (uint8_t)(strength * 16.0f);
  uint8_t* buf = u8g2.getBufferPtr();
  for (int y = 0; y < 64; y++) {
    for (int x = 0; x < 128; x++) {
      if (NIKO_BAYER4[y & 3][x & 3] < thresh) buf[(y >> 3) * 128 + x] &= ~(1u << (y & 7));
    }
  }
}

// Small hand-drawn monochrome notification art. These are intentionally drawn
// by Niko rather than relying on external notification icon codes.
static void nikoDrawRingingPhone(float age) {
  const float ring = sinf(age * 34.0f);
  const int shakeX = (int)roundf(ring * 2.0f);
  const int shakeY = (int)roundf(cosf(age * 34.0f) * 1.0f);
  const int x = 64 + shakeX;
  const int y = 24 + shakeY;

  // Sound-wave arcs pulse on alternate ring beats.
  if (sinf(age * 17.0f) > -0.25f) {
    u8g2.drawCircle(x - 15, y - 1, 7, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_LOWER_LEFT);
    u8g2.drawCircle(x + 15, y - 1, 7, U8G2_DRAW_UPPER_RIGHT | U8G2_DRAW_LOWER_RIGHT);
  }
  // Rounded phone body, earpiece, home dot and a tiny heart on the screen.
  u8g2.drawRFrame(x - 11, y - 19, 22, 38, 5);
  u8g2.drawHLine(x - 4, y - 14, 8);
  u8g2.drawDisc(x, y + 14, 1);
  u8g2.drawPixel(x - 2, y - 1);
  u8g2.drawPixel(x + 2, y - 1);
  u8g2.drawLine(x - 3, y + 1, x, y + 4);
  u8g2.drawLine(x, y + 4, x + 3, y + 1);
  u8g2.setFont(u8g2_font_7x13B_mr);
  u8g2.drawStr(35, 61, "RING RING!");
}

static void nikoDrawCuteMessage(float age) {
  // App-specific, hand-drawn monochrome marks: WhatsApp handset bubble,
  // SMS speech bubble, or a general notification bell.
  const int x = 64;
  const int hop = (int)roundf(fabsf(sinf(age * 8.5f)) * 4.0f);
  const int y = 25 - hop;

  if (nikoTakeover.current.type == NKO_ALERT_WA) {
    // WhatsApp-inspired chat circle and handset.
    u8g2.drawCircle(x, y, 19);
    u8g2.drawTriangle(x - 13, y + 13, x - 7, y + 18, x - 8, y + 9);
    u8g2.drawLine(x - 7, y - 8, x - 3, y - 3);
    u8g2.drawLine(x - 3, y - 3, x + 2, y + 2);
    u8g2.drawLine(x + 2, y + 2, x + 8, y + 5);
    u8g2.drawLine(x + 8, y + 5, x + 5, y + 10);
    u8g2.drawLine(x + 5, y + 10, x - 1, y + 7);
  } else if (nikoTakeover.current.type == NKO_ALERT_TELEGRAM) {
    // Telegram-inspired paper plane in a circular badge.
    u8g2.drawCircle(x, y, 19);
    u8g2.drawTriangle(x - 12, y + 1, x + 13, y - 10, x + 5, y + 12);
    u8g2.drawLine(x - 12, y + 1, x - 1, y + 4);
    u8g2.drawLine(x - 1, y + 4, x + 5, y + 12);
    u8g2.drawLine(x - 1, y + 4, x + 3, y - 2);
  } else if (nikoTakeover.current.type == NKO_ALERT_MESSENGER) {
    // Messenger-inspired chat bubble with a lightning stroke.
    u8g2.drawRFrame(x - 21, y - 15, 42, 30, 12);
    u8g2.drawTriangle(x - 12, y + 13, x - 5, y + 13, x - 13, y + 21);
    u8g2.drawLine(x - 12, y + 5, x - 2, y - 5);
    u8g2.drawLine(x - 2, y - 5, x + 3, y + 1);
    u8g2.drawLine(x + 3, y + 1, x + 12, y - 7);
  } else if (nikoTakeover.current.type == NKO_ALERT_INSTAGRAM) {
    // Instagram-inspired camera frame and lens.
    u8g2.drawRFrame(x - 18, y - 18, 36, 36, 9);
    u8g2.drawCircle(x, y, 8);
    u8g2.drawDisc(x + 10, y - 10, 2);
  } else if (nikoTakeover.current.type == NKO_ALERT_DISCORD) {
    // Discord-inspired controller face with two eyes.
    u8g2.drawRFrame(x - 21, y - 14, 42, 29, 10);
    u8g2.drawCircle(x - 8, y, 2);
    u8g2.drawCircle(x + 8, y, 2);
    u8g2.drawLine(x - 13, y - 12, x - 7, y - 17);
    u8g2.drawLine(x + 13, y - 12, x + 7, y - 17);
  } else if (nikoTakeover.current.type == NKO_ALERT_SMS) {
    // SMS: bouncing speech card with animated typing dots.
    u8g2.drawRFrame(x - 24, y - 16, 48, 31, 6);
    u8g2.drawTriangle(x - 13, y + 14, x - 5, y + 14, x - 14, y + 22);
    const int activeDot = (int)(age * 7.0f) % 3;
    for (int i = 0; i < 3; ++i) {
      const int dy = (i == activeDot) ? -3 : 0;
      u8g2.drawDisc(x - 11 + i * 11, y - 1 + dy, 2);
    }
    u8g2.drawPixel(x - 32, y - 8);
    u8g2.drawPixel(x + 31, y - 5);
  } else {
    // Generic app notification: bell silhouette with a little motion tick.
    u8g2.drawCircle(x, y + 2, 15);
    u8g2.drawLine(x - 11, y - 10, x - 15, y - 1);
    u8g2.drawLine(x + 11, y - 10, x + 15, y - 1);
    u8g2.drawLine(x - 15, y - 1, x - 15, y + 15);
    u8g2.drawLine(x + 15, y - 1, x + 15, y + 15);
    u8g2.drawHLine(x - 17, y + 16, 34);
    u8g2.drawDisc(x, y + 20, 3);
    u8g2.drawLine(x - 20, y - 10, x - 25, y - 14);
    u8g2.drawLine(x + 20, y - 10, x + 25, y - 14);
  }

  u8g2.setFont(u8g2_font_7x13B_mr);
  const char* caption = nikoTakeover.current.type == NKO_ALERT_WA ? "WHATSAPP" :
                        nikoTakeover.current.type == NKO_ALERT_TELEGRAM ? "TELEGRAM" :
                        nikoTakeover.current.type == NKO_ALERT_MESSENGER ? "MESSENGER" :
                        nikoTakeover.current.type == NKO_ALERT_INSTAGRAM ? "INSTAGRAM" :
                        nikoTakeover.current.type == NKO_ALERT_DISCORD ? "DISCORD" :
                        (nikoTakeover.current.type == NKO_ALERT_SMS ? "NEW MESSAGE" : "NOTIFICATION");
  int cw = u8g2.getStrWidth(caption);
  u8g2.drawStr((128 - cw) / 2, 62, caption);
}

static void nikoDrawAlertText() {
  if (nikoTakeover.current.type == NKO_ALERT_CALL) {
    u8g2.setFont(u8g2_font_7x13B_mr);
    const char* heading = "INCOMING CALL";
    int hw = u8g2.getStrWidth(heading);
    u8g2.drawStr((128 - hw) / 2, 12, heading);

    // Dedicated caller-ID frame. Bold monospaced lettering is more legible
    // on the 128x64 OLED; long names scroll inside the frame.
    u8g2.drawRFrame(2, 17, 124, 29, 4);
    u8g2.setFont(u8g2_font_8x13B_mr);
    const char* caller = nikoTakeover.current.sender[0] ? nikoTakeover.current.sender : "UNKNOWN";
    int width = u8g2.getStrWidth(caller);
    int x = (width <= 114) ? (64 - width / 2) : (7 - ((int)nikoTakeover.marquee % (width + 18)));
    u8g2.drawStr(x, 36, caller);

    u8g2.setFont(u8g2_font_7x13B_mr);
    u8g2.drawStr(8, 61, "[ANS]");
    u8g2.drawStr(83, 61, "[DEC]");
    return;
  }

  const char* tag = nikoTakeover.current.type == NKO_ALERT_WA ? "WHATSAPP" :
                    nikoTakeover.current.type == NKO_ALERT_TELEGRAM ? "TELEGRAM" :
                    nikoTakeover.current.type == NKO_ALERT_MESSENGER ? "MESSENGER" :
                    nikoTakeover.current.type == NKO_ALERT_INSTAGRAM ? "INSTAGRAM" :
                    nikoTakeover.current.type == NKO_ALERT_DISCORD ? "DISCORD" :
                    (nikoTakeover.current.type == NKO_ALERT_SMS ? "SMS MESSAGE" : "APP ALERT");
  u8g2.setFont(u8g2_font_7x13B_mr);
  u8g2.drawStr(3, 12, tag);
  if (nikoTakeover.queueCount > 0) {
    char q[8]; snprintf(q, sizeof(q), "+%u", nikoTakeover.queueCount);
    u8g2.drawStr(108, 12, q);
  }

  // Sender gets a bold framed title; body uses a slightly smaller bold font.
  u8g2.drawRFrame(2, 16, 124, 19, 3);
  u8g2.setFont(u8g2_font_7x13B_mr);
  char sender[24];
  strlcpy(sender, nikoTakeover.current.sender[0] ? nikoTakeover.current.sender : "UNKNOWN", sizeof(sender));
  while (strlen(sender) > 3 && u8g2.getStrWidth(sender) > 114) sender[strlen(sender) - 1] = '\0';
  if (u8g2.getStrWidth(nikoTakeover.current.sender) > 114 && strlen(sender) > 3) strlcat(sender, "..", sizeof(sender));
  u8g2.drawStr(7, 30, sender);

  u8g2.setFont(u8g2_font_6x13B_mr);
  const char* msg = nikoTakeover.current.msg;
  char line1[20] = {0}, line2[20] = {0};
  size_t n = strlen(msg);
  size_t split = n < 19 ? n : 19;
  if (split < n) {
    size_t back = split;
    while (back > 0 && msg[back] != ' ') --back;
    if (back > 0) split = back;
  }
  memcpy(line1, msg, split); line1[split] = '\0';
  while (msg[split] == ' ') ++split;
  strlcpy(line2, msg + split, sizeof(line2));
  u8g2.drawStr(3, 49, line1);
  u8g2.drawStr(3, 62, line2);
}

void nikoDrawTakeoverScreen() {
  u8g2.setFont(u8g2_font_6x10_tr);
  if (nikoTakeover.phase == NKO_PHASE_ICON_SPLASH) {
    if (nikoTakeover.current.type == NKO_ALERT_CALL) {
      int vib = (int)roundf(sinf(nikoTakeover.phaseAge * 52.0f) * 2.0f);
      int cx = 64 + vib, cy = 32;
      u8g2.drawRBox(cx - 10, cy - 12, 8, 24, 3);
      u8g2.drawRBox(cx +  2, cy - 12, 8, 24, 3);
      u8g2.drawBox(cx - 4, cy - 4, 8, 8);
      int r1 = 16 + (int)fmodf(nikoTakeover.phaseAge * 18.0f, 12.0f);
      u8g2.drawCircle(cx, cy, r1, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
    } else {
      u8g2.drawRFrame(44, 16, 40, 28, 6);
      u8g2.drawTriangle(54, 44, 62, 44, 52, 53);
      int d = (int)(nikoTakeover.phaseAge * 8.0f) % 3;
      for (int i = 0; i < 3; i++) u8g2.drawDisc(54 + i * 10, 30 + (i == d ? -2 : 0), 2);
    }
    return;
  }

  if (nikoTakeover.current.type == NKO_ALERT_CALL) {
    if (nikoTakeover.phase == NKO_PHASE_CALL_CONNECTED) {
      u8g2.drawStr(32, 16, "ON CAR BT");
      for (int i = 0; i < 7; i++) {
        int h = 4 + (int)roundf(fabsf(sinf(nikoTakeover.phaseAge * 9.0f + i * 0.8f)) * 22.0f);
        u8g2.drawBox(32 + i * 10, 46 - h / 2, 5, h);
      }
      return;
    }
    if (nikoTakeover.phase == NKO_PHASE_CALL_ENDED) {
      u8g2.drawStr(34, 36, "CALL ENDED");
      return;
    }
    u8g2.drawStr(24, 12, "INCOMING CALL");
    u8g2.setFont(u8g2_font_10x20_tr);
    int nw = u8g2.getStrWidth(nikoTakeover.current.sender);
    int nx = (nw > 120) ? (4 - ((int)nikoTakeover.marquee % (nw + 24))) : (64 - nw / 2);
    u8g2.drawStr(nx, 38, nikoTakeover.current.sender);
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr(14, 60, "[ANS]       [DEC]");
    return;
  }

  const char* tag = nikoTakeover.current.type == NKO_ALERT_WA ? "WHATSAPP" : (nikoTakeover.current.type == NKO_ALERT_SMS ? "SMS" : "ALERT");
  u8g2.drawStr(4, 10, tag);
  if (nikoTakeover.queueCount > 0) {
    char q[8]; snprintf(q, sizeof(q), "+%u", nikoTakeover.queueCount);
    u8g2.drawStr(108, 10, q);
  }
  u8g2.drawStr(4, 24, nikoTakeover.current.sender);
  u8g2.drawStr(4, 38, nikoTakeover.current.msg);
  float rem = clampf(1.0f - nikoTakeover.phaseAge / fmaxf(nikoTakeover.holdSec, 0.1f), 0.0f, 1.0f);
  u8g2.drawBox(0, 62, (int)(128.0f * rem), 2);
}

#include "niko_show.h"

void renderFrame() {
  u8g2.clearBuffer();

  if (!nikoTakeover.active && nikoShowDraw(millis())) {
  } else if (nikoMode == NIKO_MODE_DESK && !nikoTakeover.active) {
    nikoDrawDeskComposite(millis());
  } else if (!nikoTakeover.active || nikoTakeover.phase == NKO_PHASE_FADE_OUT || nikoTakeover.phase == NKO_PHASE_FADE_RETURN) {
    const uint32_t frameNowMs = millis();
    const float modeScale = nikoCurrentModeScale(frameNowMs);
    const float carBlend = clampf((modeScale - 0.70f) / 0.30f, 0.0f, 1.0f);
    int cx = 64 + (int)roundf(rig.shiftX);
    int cy = (int)roundf(13.0f + 25.0f * carBlend) + (int)roundf(rig.shiftY);
    float sc = rig.faceScale * modeScale;
    int tilt = (int)roundf(motion.lateralG * 7.5f);

    if (!nikoShowFace(cx, cy, sc)) {
    drawPokemonMochiBody(cx, cy, sc);
    drawPokemonMochiEye(sx(cx, -16.0f, sc), cy + (int)roundf(-2.0f * sc) + tilt, rig.eyeOpenL, rig.joyArcL, rig.hitTimerL, rig.browRaise, true, sc);
    drawPokemonMochiEye(sx(cx,  16.0f, sc), cy + (int)roundf(-2.0f * sc) - tilt, rig.eyeOpenR, rig.joyArcR, rig.hitTimerR, rig.browRaise, false, sc);
    drawAnimatedCurvedMouth(cx, cy + (int)roundf(14.0f * sc), sc);
    }
    drawSpeedLines();
    drawBrakeEffect(cx, cy);
    drawBendEffect(cx, cy);
    drawDebrisMotes();
    drawBubbleOverlay(cx, cy);

    if (nikoTakeover.phase == NKO_PHASE_FADE_OUT) {
      nikoApplyBayerDither(nikoTakeover.phaseAge / 0.25f);
    } else if (nikoTakeover.phase == NKO_PHASE_FADE_RETURN) {
      nikoApplyBayerDither(1.0f - (nikoTakeover.phaseAge / 0.28f));
    }
  } else {
    nikoDrawTakeoverScreen();
    if (nikoTakeover.phase == NKO_PHASE_FADE_TO_ALERT) {
      nikoApplyBayerDither(1.0f - (nikoTakeover.phaseAge / 0.22f));
    }
  }

  if (nikoHudEnabled) {
    char b[36];
    snprintf(b, sizeof(b), "O:%.2f X:%+.2f Y:%+.2f", nikoCfg.overall, motion.lateralG, motion.longitudinalG);
    u8g2.setFont(u8g2_font_5x8_tr);
    u8g2.setDrawColor(0); u8g2.drawBox(0, 0, 128, 9); u8g2.setDrawColor(1);
    u8g2.drawStr(2, 8, b);
  }

  u8g2.sendBuffer();
}

// ==================== SERIAL & LIFECYCLE ====================

void printSerialHelp() {
  Serial.println(F("\n[CMD] USB Serial + Niko Companion BLE tuning commands:"));
  Serial.println(F("  i                         : Print all current tuning values"));
  Serial.println(F("  o/overall <val>            : Overall sensitivity, 0.25..3.00"));
  Serial.println(F("  a/accel <G>                : Acceleration trigger, 0.02..0.80"));
  Serial.println(F("  b/brake <G>                : Braking trigger, 0.02..0.80"));
  Serial.println(F("  c/corner <G>               : Cornering full scale, 0.02..0.80"));
  Serial.println(F("  s/sharp <G>                : Sharp-turn trigger, 0.02..0.80"));
  Serial.println(F("  u/bump <m/s2>              : Bump shock trigger, 0.30..15.0"));
  Serial.println(F("  d/bubble <x>               : Bubble duration multiplier, 0.30..5.00"));
  Serial.println(F("  t/hold <seconds>           : Notification hold, 1.0..15.0"));
  Serial.println(F("  save | load | factory       : Save | Load | Reset + save factory tuning"));
  Serial.println(F("  z | g | p                  : Recalibrate | Toggle HUD | Export constants"));
  Serial.println(F("  clock YYYY-MM-DD HH:MM   : Set desk clock (24-hour)"));
  Serial.println(F("  mode                      : Show automatic mode state"));
  Serial.println(F("  CALL:Name | WA:Name|Msg | SMS:Name|Msg | APP:Name|Msg | ANS | DEC"));
  Serial.println(F("  Power switch GPIO10: ON=LOW to GND, OFF=open (deep sleep)"));
  Serial.println(F("  Examples: a 0.118 | brake=0.153 | corner 0.15 | bump:2.5\n"));
}

void handleSerial(uint32_t nowMs) {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (serialLineLen > 0) {
        serialLineBuf[serialLineLen] = '\0';
        nikoProcessCommand(serialLineBuf, nowMs);
        serialLineLen = 0;
      }
    } else if (serialLineLen < sizeof(serialLineBuf) - 1) {
      serialLineBuf[serialLineLen++] = c;
    }
  }
}

void printDebug(uint32_t nowMs) {
  if ((nowMs - lastSerialMs) < SERIAL_DEBUG_MS) return;
  lastSerialMs = nowMs;

  Serial.print(F("[TELEM] Niko BLE:"));
  Serial.print(nikoBleConnected ? F("CONNECTED") : F("WAIT"));
  Serial.print(F(" | OLED:"));
  Serial.print(oledAvailable ? F("OK") : F("ERR"));
  Serial.print(F(" | IMU:"));
  if (mpuAvailable) {
    Serial.print(rawImu.valid ? F("OK(0x") : F("STALE(0x"));
    Serial.print(mpuActiveAddr, HEX);
    Serial.print(F(")"));
  } else {
    Serial.print(F("OFF"));
  }
  Serial.print(F(" | LatG:"));
  Serial.print(motion.lateralG, 2);
  Serial.print(F(" | LonG:"));
  Serial.print(motion.longitudinalG, 2);
  Serial.print(F(" | Shock:"));
  Serial.print(motion.verticalShockMps2, 2);
  Serial.print(F(" | EngineVibe:"));
  Serial.print(imuNoise.active ? F("LEARNED") : F("searching"));
  Serial.print(F("@"));
  Serial.print(imuNoise.learnedFreqHz, 1);
  Serial.print(F("Hz C:"));
  Serial.print(imuNoise.confidence, 2);
  Serial.print(F(" | Crn:"));
  Serial.print(motion.corneringIntensity, 2);
  Serial.print(F(" | Brk:"));
  Serial.print(motion.brakingIntensity, 2);
  Serial.print(F(" | DriveFX:"));
  Serial.print(motion.accelIntensity, 2);
  Serial.print(F(" | VEst:"));
  Serial.print(motion.estimatedSpeedMps, 1);
  Serial.print(F("m/s | LongA:"));
  Serial.print(motion.speedAccelFilteredMps2 - motion.speedAccelBiasMps2, 2);
  Serial.print(F("m/s2 | Sick:"));
  Serial.print(motion.motionSickness, 2);
  Serial.print(F(" | Mood:"));
  Serial.print(moodLabel(rig.mood));
  if (rig.wakingUp) Serial.print(F(" [WAKING]"));
  if (rig.shaking) Serial.print(F(" [SHAKING]"));
  if (rig.bubble.active) {
    Serial.print(F(" [BUBBLE:\""));
    Serial.print(rig.bubble.text);
    Serial.print(F("\"]"));
  }
  Serial.println();
}

void setup() {
#if NIKO_POWER_SWITCH_ENABLED
  pinMode(NIKO_POWER_SWITCH_PIN, INPUT_PULLUP);
#endif
  pinMode(NEOPIXEL_PIN, OUTPUT);
  digitalWrite(NEOPIXEL_PIN, LOW);

  setCpuFrequencyMhz(CPU_FREQ_MHZ);

  Serial.begin(115200);
  uint32_t serialWaitStart = millis();
  while (!Serial && (millis() - serialWaitStart) < 2000UL) {
    delay(10);
  }
  delay(100);

  Serial.println(F("\n=========================================="));
  Serial.println(F("  PokeMochi Dashboard - Final Build"));
  Serial.println(F("=========================================="));

  // Restore explicitly saved tuning before sensor processing and BLE startup.
  nikoLoadSettings();
  setenv("TZ", "IST-5:30", 1); // Sri Lanka Standard Time (UTC+05:30)
  tzset();
  time_t bootEpoch = time(nullptr);
  nikoClockValid = (bootEpoch > 1704067200); // a valid clock may survive deep sleep
  nikoModeSinceMs = millis();
  nikoModeScaleStartMs = nikoModeSinceMs;
  nikoDeskPageSinceMs = millis();
  nikoDeskMoodAtMs = millis() + 7000UL;

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
  Wire.setTimeOut(50);

  scanI2CBus();

  oledAvailable = verifyOLED();
  u8g2.setI2CAddress(OLED_I2C_ADDR_7BIT << 1);
  u8g2.setBusClock(400000UL);  // a full frame needs fast I2C to hold 30 FPS
  if (u8g2.begin()) {
    u8g2.setContrast(OLED_CONTRAST_DEFAULT);
    Serial.print(F("[I2C-OLED] U8g2 SH1106 initialized (contrast="));
    Serial.print(OLED_CONTRAST_DEFAULT);
    Serial.println(F(")"));
  } else {
    Serial.println(F("[I2C-OLED] ERROR: U8g2 begin() failed!"));
  }

  mpuAvailable = initSensor();
  if (mpuAvailable) calibrateSensor();

  nikoVibeLoad();
  nikoInitBle();
  printSerialHelp();

  startWakeUpAnimation(millis(), true);

  uint32_t nowUs = micros();
  uint32_t nowMs = millis();
  lastSensorUs = nowUs;
  lastFrameMs = nowMs;
  lastSerialMs = nowMs;

  renderFrame();
}

void loop() {
  uint32_t nowUs = micros();
  uint32_t nowMs = millis();

  if (nikoBleAdvertisingRestart) {
    nikoBleAdvertisingRestart = false;
    BLEDevice::startAdvertising();
  }
  handleSerial(nowMs);

  if ((uint32_t)(nowUs - lastSensorUs) >= SENSOR_PERIOD_US) {
    float dtS = (float)(nowUs - lastSensorUs) / 1000000.0f;
    lastSensorUs = nowUs;
    if (dtS > 0.05f) dtS = 0.05f;

    sampleSensor();
    updateMotionPipeline(dtS, nowMs);
    nikoUpdateMode(dtS, nowMs);
  }

#if NIKO_POWER_SWITCH_ENABLED
  nikoCheckPowerSwitch(nowMs);
#endif

  if ((uint32_t)(nowMs - lastFrameMs) >= FRAME_PERIOD_MS) {
    float dtF = (float)(nowMs - lastFrameMs) / 1000.0f;
    lastFrameMs = nowMs;
    if (dtF > 0.1f) dtF = 0.1f;

    nikoUpdateTakeover(dtF);
    updatePokeMochiRig(dtF, nowMs);
    nikoUpdateDeskPage(nowMs);
    renderFrame();
  }

  printDebug(nowMs);

  if (ENABLE_LIGHT_SLEEP && !nikoBleConnected && !nikoTakeover.active) {
    uint32_t usNow = micros();
    uint32_t nextSensorInUs = ((uint32_t)(usNow - lastSensorUs) < SENSOR_PERIOD_US)
                                  ? (SENSOR_PERIOD_US - (uint32_t)(usNow - lastSensorUs))
                                  : 0;
    uint32_t msNow = millis();
    uint32_t nextFrameInMs = ((uint32_t)(msNow - lastFrameMs) < FRAME_PERIOD_MS)
                                 ? (FRAME_PERIOD_MS - (uint32_t)(msNow - lastFrameMs))
                                 : 0;
    uint32_t nextFrameInUs = nextFrameInMs * 1000UL;
    uint32_t sleepUs = min(nextSensorInUs, nextFrameInUs);

    if (sleepUs > 1500UL) {
      esp_sleep_enable_timer_wakeup(sleepUs - 500UL);
      esp_light_sleep_start();
    }
  }
}