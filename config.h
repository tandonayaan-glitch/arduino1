#pragma once
/*
 * ============================================================
 *  config.h  –  Pin assignments & tuning constants
 *
 *  Wiring quick-reference
 *  ────────────────────────────────────────────────────────────
 *  MAX9814 (microphone)
 *    VDD  → 3.3 V
 *    GND  → GND
 *    OUT  → GPIO 34  (ADC-only pin, no internal pull-up)
 *    GAIN → leave floating (50 dB) or tie to VDD (60 dB)
 *
 *  SW-420 (vibration sensor)
 *    VCC  → 3.3 V
 *    GND  → GND
 *    DO   → GPIO 35  (ADC-only pin)
 *    AO   → not used (digital DO is enough)
 *
 *  MPU-6050 (IMU)
 *    VCC  → 3.3 V
 *    GND  → GND
 *    SDA  → GPIO 21
 *    SCL  → GPIO 22
 *    INT  → GPIO 33  (optional interrupt pin)
 *    AD0  → GND  (I²C addr 0x68)
 *
 *  WS2812B LED stumps (3 stumps × 6 LEDs = 18 pixels)
 *    DIN  → GPIO 17  (add 330 Ω series resistor on data line)
 *    VCC  → 5 V external supply  (NOT the ESP32 3.3V!)
 *    GND  → common GND with ESP32
 *    NOTE: at full white all 18 LEDs draw ~1 A – use 5V/2A PSU
 *
 *  Passive buzzer
 *    +    → GPIO 25  (via 100 Ω resistor)
 *    –    → GND
 *
 *  Status LED (onboard)
 *    GPIO 2  (active HIGH on most DevKit boards)
 *
 *  Reset / Calibrate button
 *    GPIO 0 → GND (use built-in BOOT button)
 *
 *  Hall-effect bail sensors (×2 – one per bail gap)
 *    VCC  → 3.3 V
 *    GND  → GND
 *    OUT  → GPIO 14 (bail 1)  /  GPIO 27 (bail 2)
 *    NOTE: assumes an active-LOW open-drain/digital module
 *          (e.g. A3144, KY-024 in digital mode): output reads
 *          LOW when a magnet is near (bail seated, magnet in
 *          the bail resting on the sensor) and reads HIGH
 *          (pulled up internally) when the magnet moves away
 *          (bail dislodged/removed). If your module is
 *          active-HIGH instead, flip BAIL_ACTIVE_LOW in
 *          config.h.
 *    Mount: embed each sensor in the stump groove directly
 *           under where its bail sits, with a small magnet
 *           glued into the underside of the bail itself.
 *
 *  CIRCUIT PROTECTION NOTES
 *    • GPIO 34 & 35 are INPUT-ONLY – never drive output on them
 *    • Add 100 nF decoupling cap between MAX9814 VDD and GND
 *    • Add 100 nF decoupling cap between MPU-6050 VCC and GND
 *    • WS2812B data line: 300-500 Ω series resistor to prevent ringing
 *    • All analog sensors share ADC1; do NOT use WiFi while sampling
 *      (WiFi uses ADC2; but simultaneous ADC1 + WiFi on ADC1 causes noise)
 *
 *  ESP32 Core 3.x LEDC note
 *  ─────────────────────────
 *    The old channel-based LEDC API (ledcSetup / ledcAttachPin) was
 *    removed in ESP32 Arduino Core 3.x.  The new API is pin-based:
 *      ledcAttach(pin, freq, resolution)
 *      ledcWriteTone(pin, freq)
 *      ledcWrite(pin, duty)
 *    BUZZER_CHANNEL is kept here for documentation but is no longer
 *    passed to any LEDC function.
 * ============================================================
 */

// ── GPIO pins ────────────────────────────────────────────────
constexpr int PIN_MIC_OUT     = 34;   // MAX9814 analog output
constexpr int PIN_VIB_OUT     = 35;   // SW-420 analog output
constexpr int PIN_MPU_SDA     = 21;   // I²C SDA
constexpr int PIN_MPU_SCL     = 22;   // I²C SCL
constexpr int PIN_MPU_INT     = 33;   // MPU interrupt (optional)
constexpr int PIN_LED_DATA    = 17;   // WS2812B data
constexpr int PIN_BUZZER      = 25;   // PWM buzzer
constexpr int PIN_STATUS_LED  = 2;    // onboard LED
constexpr int PIN_RESET_BTN   = 0;    // BOOT button
constexpr int PIN_BAIL_1      = 14;   // Hall-effect sensor – bail 1 (off/middle gap)
constexpr int PIN_BAIL_2      = 27;   // Hall-effect sensor – bail 2 (middle/leg gap)

// ── LED stump configuration ───────────────────────────────────
// 6 LED strips × 59 LEDs each = 354 pixels total, chained on one
// data line (segment N = pixels [N*LEDS_PER_STUMP, (N+1)*LEDS_PER_STUMP)).
constexpr int  LED_COUNT       = 354; // 6 strips × 59 LEDs each
constexpr int  LED_BRIGHTNESS  = 180; // 0-255 (180 ≈ 70%)
constexpr int  LEDS_PER_STUMP  = 59;

// ── Buzzer ────────────────────────────────────────────────────
// BUZZER_CHANNEL kept for reference only; ESP32 Core 3.x uses
// pin-based LEDC API – the channel value is not passed directly.
constexpr int  BUZZER_CHANNEL  = 0;   // unused in Core 3.x code
// Buzzer tone frequencies (Hz) – replaces NOTE_A5 / NOTE_C6
// from pitches.h which is NOT included in this project.
constexpr uint32_t BUZZER_FREQ_LOW  = 880;   // A5  ≈ 880 Hz
constexpr uint32_t BUZZER_FREQ_HIGH = 1047;  // C6  ≈ 1047 Hz
constexpr int      BUZZER_RESOLUTION = 8;    // 8-bit PWM duty

// ── Microphone / UltraEdge ────────────────────────────────────
// Calibrate via 'calibrate' serial command and update these:
constexpr int   MIC_AMBIENT_AVG    = 2048;  // typical resting ADC value
constexpr int   MIC_NOISE_FLOOR    = 60;    // ±range of ambient noise
constexpr int   MIC_EDGE_THRESHOLD = 350;   // amplitude above ambient
constexpr float MIC_CONFIDENCE_MIN = 0.70f; // minimum to flag edge

// DSP / FFT settings
constexpr int   FFT_SAMPLES     = 256;   // must be power-of-2
constexpr float SAMPLE_RATE_HZ  = 8000.0f;  // actual ADC sample rate (8 kHz)
// NOTE: was 44100.0f in original code but the timer ISR fires at 8 kHz
// (SAMPLE_INTERVAL_US = 125 µs → 1/0.000125 = 8000 Hz).
// Using 44100 caused every FFT bin calculation to be wrong.
// Edge hit dominant frequency band (Hz) – ball-on-bat transient
constexpr float EDGE_FREQ_LOW   = 1500.0f;  // adjusted for 8 kHz Nyquist (max 4 kHz)
constexpr float EDGE_FREQ_HIGH  = 3800.0f;  // just below Nyquist
// Reject band (crowd noise, handclaps peak ~1-2 kHz)
constexpr float CROWD_FREQ_HIGH = 800.0f;   // adjusted for 8 kHz sample rate

// Adaptive threshold parameters
constexpr float ALPHA_FAST      = 0.10f; // fast envelope follower
constexpr float ALPHA_SLOW      = 0.002f;// slow noise-floor tracker
constexpr float EDGE_SNR_MIN    = 2.5f;  // min signal/noise ratio
constexpr uint32_t EDGE_LOCKOUT_MS = 300;// ignore re-triggers within 300 ms

// ── Vibration sensor ──────────────────────────────────────────
constexpr int   VIB_THRESHOLD    = 200;  // ADC units above baseline
constexpr int   VIB_IMPULSE_MAX  = 800;  // above this = bat-ground hit
constexpr uint32_t VIB_LOCKOUT_MS = 500;
// Bowled = vibration without prior edge
constexpr float VIB_CONFIDENCE_MIN = 0.65f;

// ── IMU / Spin detection ──────────────────────────────────────
constexpr float SPIN_RPM_MIN       = 500.0f;  // below = no significant spin
constexpr float SPIN_RPM_MAX       = 3000.0f; // above = sensor saturation
constexpr float GYRO_SCALE_DPS     = 131.0f;  // LSB/(°/s) at ±250°/s range
constexpr float GYRO_NOISE_DPS     = 5.0f;    // deadband
constexpr int   SPIN_WINDOW_SAMPLES= 50;      // samples to average over

// ── Decision engine thresholds ───────────────────────────────
constexpr float CONFIDENCE_EDGE_OUT  = 0.75f; // "Out – Edge" decision
constexpr float CONFIDENCE_BOWLED    = 0.80f;
constexpr float CONFIDENCE_LBW       = 0.72f;
// Time window for combining evidence (ms)
constexpr uint32_t EVIDENCE_WINDOW_MS = 500;

// ── LBW geometry (must calibrate per pitch) ──────────────────
// Stump coordinates in cm from crease origin (0,0)
// X = across pitch (0 = off-stump, 22.86 = leg-stump for right-hander)
// Y = down pitch (ball trajectory axis)
// Z = height
constexpr float STUMP_OFF_X    = 0.0f;
constexpr float STUMP_MID_X    = 11.43f;
constexpr float STUMP_LEG_X    = 22.86f;
constexpr float STUMP_Y        = 0.0f;    // at the crease
constexpr float STUMP_TOP_Z    = 71.1f;   // cm (MCC law: 71.1 cm stumps)
constexpr float STUMP_BASE_Z   = 0.0f;
constexpr float PAD_IMPACT_Y   = 200.0f;  // approx. pads at 2 m in front
constexpr float BOUNCE_Y       = 400.0f;  // approx. pitch map (adjustable)

// ── Bail detection (Hall-effect) ──────────────────────────────
// Set false if your Hall module is active-HIGH (output HIGH when
// the magnet/bail is present) instead of the assumed active-LOW.
constexpr bool     BAIL_ACTIVE_LOW   = true;
// Consecutive identical readings required before a state change
// is accepted — rejects contact bounce / sensor chatter.
constexpr int      BAIL_DEBOUNCE_COUNT = 3;
// Minimum time between debounce polls (ms)
constexpr uint32_t BAIL_POLL_MS        = 5;
// Flash rate for the "bail off" LED warning (ms per half-cycle)
constexpr uint32_t BAIL_FLASH_MS       = 200;

// ── Serial baud ───────────────────────────────────────────────
constexpr long SERIAL_BAUD = 115200;