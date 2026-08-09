/*
 * ============================================================
 *  DIY CRICKET DRS SYSTEM  –  ESP32
 *  Main entry point
 *
 *  Modules
 *    ultraedge.h   – MAX9814 microphone + DSP edge detection
 *    vibration.h   – SW-420 / piezo vibration sensor
 *    spin.h        – MPU-6050 spin + flight detection
 *    lbw.h         – LBW projection logic
 *    decision.h    – Confidence scorer & event arbiter
 *    leds.h        – WS2812B LED stump controller
 *    bail.h        – Hall-effect bail-removed detection
 *    config.h      – All pin & tuning constants
 *    colours.h        – Named colour database (Serial LED commands)
 *    colour_engine.h  – Serial LED colour/effect command parser
 *
 *  Hardware summary
 *    ESP32 DevKit V1 (38-pin)
 *    MAX9814  – analog mic         → GPIO 34  (ADC1_CH6)
 *    SW-420   – vibration sensor   → GPIO 35  (ADC1_CH7)
 *    MPU-6050 – 6-axis IMU         → SDA=21, SCL=22
 *    WS2812B  – LED stumps (354 px, 6×59) → GPIO 17
 *    Passive buzzer                → GPIO 25
 *    Reset button                  → GPIO 0  (BOOT btn)
 *    Status LED (onboard)          → GPIO 2
 *    Hall sensor – bail 1          → GPIO 14
 *    Hall sensor – bail 2          → GPIO 27
 *
 *  Libraries required (install via Library Manager)
 *    Adafruit NeoPixel   >= 1.12
 *    Adafruit MPU6050    >= 2.2
 *    Adafruit Unified Sensor
 *    arduinoFFT          >= 2.0
 *
 *  Board: ESP32 Dev Module  |  CPU: 240 MHz  |  Flash: 4MB
 *
 *  ESP32 Core 3.x compatibility fixes applied
 *  ─────────────────────────────────────────────────────────
 *  FIX-1  volatile SpinData
 *    Declaring a struct volatile and then assigning to it (or
 *    from it) into a non-volatile local triggers two compiler
 *    errors on Core 3.x / GCC 12+:
 *      "passing 'volatile SpinData' as 'this' discards qualifiers"
 *      "ambiguous overload for operator="
 *    The struct members that carry the cross-task data are now
 *    individually declared volatile, and helper functions
 *    spinDataWrite() / spinDataRead() do the member-by-member
 *    copy inside the mutex.  The struct itself is no longer
 *    qualified volatile at the variable declaration level.
 *
 *  FIX-2  NOTE_A5 / NOTE_C6 undefined
 *    pitches.h is NOT part of this project.  The old call
 *      ledcWriteNote(BUZZER_CHANNEL, NOTE_A5, 4)
 *    used undefined symbols.  The new code calls
 *      ledcWriteTone(PIN_BUZZER, BUZZER_FREQ_LOW)
 *    using the Hz constants already defined in config.h
 *    (BUZZER_FREQ_LOW = 880 Hz ≈ A5,
 *     BUZZER_FREQ_HIGH = 1047 Hz ≈ C6).
 *    ledcWriteTone() is the correct pin-based Core 3.x call.
 *
 *  FIX-3  ledcSetup / ledcAttachPin removed in Core 3.x
 *    The channel-based LEDC API was removed.  Replace with the
 *    new pin-based API:
 *      ledcAttach(pin, freq, resolution)
 *    This single call replaces both ledcSetup() + ledcAttachPin().
 *    Subsequent ledcWrite(pin, duty) and ledcWriteTone(pin, freq)
 *    calls use the pin directly (no channel argument).
 *
 *  FIX-4  SPIN_LEG undefined
 *    The SpinType enum in spin.h defines SPIN_LEGBREAK (not
 *    SPIN_LEG).  The test_spin command now uses SPIN_LEGBREAK.
 *
 *  Serial LED colour command system
 *  ─────────────────────────────────────────────────────────
 *    All of the original DRS behaviour above (bail warnings,
 *    bowled/edge/lbw/spin animations, "test_*" commands, etc.)
 *    is completely unchanged. On top of it, typing a colour
 *    name (or an effect, gradient, rgb/#hex/hsv value,
 *    brightness/speed setting, ...) into the Serial Monitor now
 *    drives the LED stumps directly whenever the system is
 *    otherwise idle. See colours.h / colour_engine.h for the
 *    parser, and the "LED colour command hand-off" section below
 *    for how it safely reaches the LEDController instance that
 *    lives inside decisionTask.
 * ============================================================
 */

#include "config.h"
#include "ultraedge.h"
#include "vibration.h"
#include "spin.h"
#include "lbw.h"
#include "decision.h"
#include "leds.h"
#include "bail.h"
#include "colour_engine.h"
#include <Preferences.h> // ESP32 NVS — persists brightness + last look across reboot

// ── forward declarations ─────────────────────────────────────
void printBanner();
void handleSerial();
void runCalibration();

// ── task handles (dual-core) ──────────────────────────────────
TaskHandle_t sensorTaskHandle  = NULL;
TaskHandle_t decisionTaskHandle = NULL;

// ── shared volatile event flags (set by sensor task) ─────────
//
// FIX-1 (part A): simple scalar volatiles are fine — the
// compiler generates correct single-instruction reads/writes for
// bool and float on Xtensa.  Only the struct needs special care.
volatile bool  edgeFlag        = false;
volatile float edgeConfidence  = 0.0f;
volatile bool  vibFlag         = false;
volatile float vibConfidence   = 0.0f;
volatile bool  spinFlag        = false;

// Bail state: simple scalars, safe as plain volatiles (same
// reasoning as FIX-1 part A above — no struct, no qualifier
// headaches). Updated continuously by sensorTask, read by
// decisionTask every cycle. Not part of the edge/vib/spin
// evidence pipeline — it bypasses DecisionEngine entirely
// because a broken wicket is a direct physical fact, not a
// confidence-scored inference, and must not be held back by
// the 2-second inter-delivery lockout.
volatile bool  bail1Present    = true;
volatile bool  bail2Present    = true;

// Set by the serial "test_bails" command, consumed by sensorTask
// on its next cycle. sensorTask owns the actual BailDetector
// instance (it's a local in sensorTask's stack), so we can't call
// its simulateOff()/clearSimulation() directly from loop() — this
// flag is the hand-off. 0 = no request, 1 = simulate bail1 off,
// 2 = clear simulation.
volatile uint8_t bailTestRequest = 0;

// FIX-1 (part B): instead of "volatile SpinData spinData" (which
// makes the struct itself volatile and breaks the implicit copy
// constructors / assignment operators), we store the five fields
// that need to cross the task boundary as individual volatiles.
// Access is always under dataMutex, so strict volatile semantics
// are not even required — but keeping them volatile documents the
// intent and prevents the optimiser from eliding the reads.
volatile bool      g_spinValid = false;
volatile uint8_t   g_spinType  = (uint8_t)SPIN_NONE;
volatile float     g_spinRpm   = 0.0f;
volatile float     g_spinGx    = 0.0f;
volatile float     g_spinGy    = 0.0f;
volatile float     g_spinGz    = 0.0f;

// ── semaphore for shared data access ─────────────────────────
SemaphoreHandle_t dataMutex;

// ── LED colour command hand-off (loop → decisionTask) ─────────
//
// handleSerial() runs on the loop() task (Arduino's default
// "loopTask"); the LEDController instance lives inside
// decisionTask. This mirrors the bailTestRequest pattern above:
// loop() stages a pending LedCommand under a small dedicated
// mutex, and decisionTask consumes + applies it (at most once)
// on its next 10 ms cycle. Using its own mutex (rather than
// dataMutex) keeps colour-command traffic from ever contending
// with the real-time sensor evidence path.
SemaphoreHandle_t ledCmdMutex;
LedCommand    pendingLedCmd;
volatile bool pendingLedCmdReady = false;

// ── LED colour persistence (NVS / flash) ──────────────────────
//
// Remembers just two things across a reboot: the current
// brightness, and the last "whole strip" look (solid/gradient/
// effect/party — see isPresetableType() in colour_engine.h).
// Written to flash only when a Serial command actually changes
// one of those (human typing rate — not a hot loop, no flash-wear
// concern), so the stumps come back looking the way you left them
// instead of resetting to standby breathing every power cycle.
Preferences ledPrefs;

// ── helpers: read/write SpinData through the volatile fields ──
//
// Must be called with dataMutex held.
static inline void spinDataWrite(const SpinData& src) {
  g_spinValid = src.valid;
  g_spinType  = (uint8_t)src.type;
  g_spinRpm   = src.rpm;
  g_spinGx    = src.gx;
  g_spinGy    = src.gy;
  g_spinGz    = src.gz;
}

static inline SpinData spinDataRead() {
  SpinData dst;
  dst.valid = (bool)g_spinValid;
  dst.type  = (SpinType)(uint8_t)g_spinType;
  dst.rpm   = (float)g_spinRpm;
  dst.gx    = (float)g_spinGx;
  dst.gy    = (float)g_spinGy;
  dst.gz    = (float)g_spinGz;
  return dst;
}

// ─────────────────────────────────────────────────────────────
//  SENSOR TASK  (Core 0 – 1 ms loop, real-time sampling)
// ─────────────────────────────────────────────────────────────
void sensorTask(void* param) {
  UltraEdge    edge;
  VibSensor    vib;
  SpinDetect   spin;
  BailDetector bails;

  edge.begin();
  vib.begin();
  spin.begin();
  bails.begin();

  TickType_t xLastWake = xTaskGetTickCount();

  for (;;) {
    // --- 1. sample microphone (continuous ADC ring buffer) ---
    EdgeResult er = edge.update();
    if (er.detected) {
      if (xSemaphoreTake(dataMutex, 0) == pdTRUE) {
        edgeFlag       = true;
        edgeConfidence = er.confidence;
        xSemaphoreGive(dataMutex);
      }
    }

    // --- 2. sample vibration sensor -------------------------
    VibResult vr = vib.update();
    if (vr.detected) {
      if (xSemaphoreTake(dataMutex, 0) == pdTRUE) {
        vibFlag       = true;
        vibConfidence = vr.confidence;
        xSemaphoreGive(dataMutex);
      }
    }

    // --- 3. IMU spin + flight estimation --------------------
    // DISABLED: spin detection is no longer fed into the
    // decision pipeline. spin.update() is still called so the
    // MPU-6050 stays serviced, but its result is discarded —
    // spinFlag is never set, so decision.h's EVT_SPIN_INFO path
    // never triggers.
    spin.update();

    // --- 4. bail presence (Hall-effect, continuous) ----------
    // Polled every cycle; BailDetector internally rate-limits
    // and debounces, so calling update() at 1 kHz is cheap and
    // safe. Always published — no detection threshold to miss,
    // so we don't gate this behind a "changed" check at the
    // mutex level (cost is negligible and it keeps the published
    // state always fresh for decisionTask).

    // Service any pending test_bails request from the serial CLI
    // before reading real sensor state this cycle.
    uint8_t req = bailTestRequest;
    if (req != 0) {
      bailTestRequest = 0;
      if (req == 1) bails.simulateOff(1);
      else if (req == 2) bails.clearSimulation();
    }

    BailStatus bs = bails.update();
    if (xSemaphoreTake(dataMutex, 0) == pdTRUE) {
      bail1Present = bs.bail1Present;
      bail2Present = bs.bail2Present;
      xSemaphoreGive(dataMutex);
    }

    vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(1)); // 1 kHz loop
  }
}

// ─────────────────────────────────────────────────────────────
//  DECISION TASK  (Core 1 – 10 ms loop, event logic + LEDs)
// ─────────────────────────────────────────────────────────────
void decisionTask(void* param) {
  DecisionEngine engine;
  LEDController  leds;

  engine.begin();
  leds.begin();

  TickType_t xLastWake = xTaskGetTickCount();

  for (;;) {
    // snapshot flags from sensor task
    bool      _edgeFlag, _vibFlag, _spinFlag;
    float     _edgeConf, _vibConf;
    SpinData  _spin;
    bool      _bail1, _bail2;

    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      _edgeFlag = (bool)edgeFlag;   edgeFlag = false;
      _vibFlag  = (bool)vibFlag;    vibFlag  = false;
      _spinFlag = (bool)spinFlag;   spinFlag = false;
      _edgeConf = (float)edgeConfidence;
      _vibConf  = (float)vibConfidence;
      _spin     = spinDataRead();  // FIX-1: member-by-member copy
      _bail1    = (bool)bail1Present;
      _bail2    = (bool)bail2Present;
      xSemaphoreGive(dataMutex);
    }

    // Bail status is read and applied every cycle (10 ms), not
    // gated behind a "changed" flag — the LED controller itself
    // only repaints the strip when the on/off phase of the flash
    // changes, so this is cheap, and it guarantees the warning
    // clears the instant both bails are confirmed back in place.
    leds.setBailWarning(!_bail1 || !_bail2);

    // Consume at most one pending Serial LED colour/effect command
    // per cycle. See "LED colour command hand-off" above — this is
    // the only place pendingLedCmd is read, and reading it clears
    // the ready flag so each typed command is applied exactly once.
    if (pendingLedCmdReady) {
      LedCommand cmd;
      bool got = false;
      if (xSemaphoreTake(ledCmdMutex, 0) == pdTRUE) {
        cmd  = pendingLedCmd;
        pendingLedCmdReady = false;
        got  = true;
        xSemaphoreGive(ledCmdMutex);
      }
      if (got) leds.applyCommand(cmd);
    }

    // feed decision engine
    DRSEvent event = engine.process(_edgeFlag, _edgeConf,
                                    _vibFlag,  _vibConf,
                                    _spinFlag, _spin);

    // trigger LEDs
    if (event.type != EVT_NONE) {
      leds.trigger(event);

      Serial.printf("[DRS] Event: %s  Confidence: %.1f%%\n",
                    event.name(), event.confidence * 100.0f);

      // FIX-2 + FIX-3: use pin-based ledcWriteTone() with the
      // Hz constants from config.h instead of the removed
      // channel-based ledcWriteNote(BUZZER_CHANNEL, NOTE_A5, 4).
      if (event.type == EVT_LBW || event.type == EVT_BOWLED) {
        ledcWriteTone(PIN_BUZZER, BUZZER_FREQ_LOW);   // ~A5 880 Hz
        vTaskDelay(pdMS_TO_TICKS(80));
        ledcWriteTone(PIN_BUZZER, BUZZER_FREQ_HIGH);  // ~C6 1047 Hz
        vTaskDelay(pdMS_TO_TICKS(80));
        ledcWriteTone(PIN_BUZZER, 0);                 // silence
      }
    }

    leds.update(); // animate any in-progress pattern

    vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(10));
  }
}

// ─────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);
  printBanner();

  // onboard LED
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH);

  // FIX-3: ESP32 Core 3.x pin-based LEDC API.
  // The old two-step:
  //   ledcSetup(BUZZER_CHANNEL, 2000, BUZZER_RESOLUTION);
  //   ledcAttachPin(PIN_BUZZER, BUZZER_CHANNEL);
  // is replaced by the single call:
  //   ledcAttach(pin, freq, resolution)
  // After this call, ledcWriteTone(PIN_BUZZER, hz) and
  // ledcWrite(PIN_BUZZER, duty) use the pin directly.
  ledcAttach(PIN_BUZZER, BUZZER_FREQ_LOW, BUZZER_RESOLUTION);
  ledcWriteTone(PIN_BUZZER, 0); // start silent

  // reset button
  pinMode(PIN_RESET_BTN, INPUT_PULLUP);

  // mutexes
  dataMutex = xSemaphoreCreateMutex();
  if (!dataMutex) {
    Serial.println("ERROR: mutex creation failed!");
    while (true);
  }
  ledCmdMutex = xSemaphoreCreateMutex();
  if (!ledCmdMutex) {
    Serial.println("ERROR: LED command mutex creation failed!");
    while (true);
  }

  // calibration on boot if button held
  if (digitalRead(PIN_RESET_BTN) == LOW) {
    runCalibration();
  }

  // ADC attenuation for 0–3.3 V range
  // ADC_11db was renamed ADC_ATTEN_DB_12 in Core 3.x but the
  // legacy name is kept as an alias; both compile on 3.3.10.
  analogSetPinAttenuation(PIN_MIC_OUT, ADC_11db);
  analogSetPinAttenuation(PIN_VIB_OUT, ADC_11db);
  analogSetWidth(12); // 12-bit ADC (0–4095)

  // launch tasks on separate cores
  xTaskCreatePinnedToCore(sensorTask,   "SensorTask",   8192, NULL, 2,
                          &sensorTaskHandle,   0);
  xTaskCreatePinnedToCore(decisionTask, "DecisionTask", 8192, NULL, 1,
                          &decisionTaskHandle, 1);

  // Restore brightness + last colour/effect look from flash, if any
  // was saved (see "LED colour persistence" above). Sent through the
  // same pendingLedCmd mailbox as a typed Serial command — the only
  // difference is decisionTask's LEDController instance doesn't
  // exist as a local we can call directly. Brightness is staged and
  // given time to be consumed before the (optional) visual command
  // is staged, so a fast reboot can't have the second overwrite the
  // mailbox before the first is applied.
  ledPrefs.begin("ledcfg", false);
  uint8_t savedBrightness = ledPrefs.getUChar("bright", (uint8_t)LED_BRIGHTNESS);
  g_currentBrightness = savedBrightness; // keep colour_engine.h's tracker in sync
  {
    LedCommand c;
    c.type       = LedCmdType::BRIGHTNESS;
    c.brightness = savedBrightness;
    if (xSemaphoreTake(ledCmdMutex, portMAX_DELAY) == pdTRUE) {
      pendingLedCmd = c;
      pendingLedCmdReady = true;
      xSemaphoreGive(ledCmdMutex);
    }
  }
  delay(50); // let decisionTask consume the brightness restore first

  LedCommand savedCmd;
  size_t got = ledPrefs.getBytes("lastcmd", &savedCmd, sizeof(savedCmd));
  if (got == sizeof(savedCmd) && savedCmd.type != LedCmdType::NONE) {
    if (xSemaphoreTake(ledCmdMutex, portMAX_DELAY) == pdTRUE) {
      pendingLedCmd = savedCmd;
      pendingLedCmdReady = true;
      xSemaphoreGive(ledCmdMutex);
    }
    Serial.println("[LED] Restored last colour/effect from flash.");
  }

  digitalWrite(PIN_STATUS_LED, LOW);
  Serial.println("[DRS] System ready.\n");
  Serial.println("[LED] Type a colour name (or 'help') to light up the stumps.");
}

// ─────────────────────────────────────────────────────────────
//  LOOP  (idle – handle serial commands)
// ─────────────────────────────────────────────────────────────
void loop() {
  handleSerial();
  delay(50);
}

// ─────────────────────────────────────────────────────────────
//  Serial CLI
// ─────────────────────────────────────────────────────────────
void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  if (cmd == "help") {
    Serial.println("Commands: help | calibrate | status | reset | test_edge | test_lbw | test_bowled | test_spin | test_bails");
    printColourHelp();
  } else if (cmd == "calibrate") {
    runCalibration();
  } else if (cmd == "status") {
    Serial.printf("Uptime: %lu s | Free heap: %lu B\n",
                  millis() / 1000, (unsigned long)esp_get_free_heap_size());
    bool b1, b2;
    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      b1 = (bool)bail1Present;
      b2 = (bool)bail2Present;
      xSemaphoreGive(dataMutex);
    }
    Serial.printf("Bail 1: %s | Bail 2: %s\n",
                  b1 ? "PRESENT" : "OFF", b2 ? "PRESENT" : "OFF");
  } else if (cmd == "reset") {
    ESP.restart();
  } else if (cmd == "test_edge") {
    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      edgeFlag = true; edgeConfidence = 0.95f;
      xSemaphoreGive(dataMutex);
    }
  } else if (cmd == "test_bowled") {
    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      vibFlag = true; vibConfidence = 0.98f;
      xSemaphoreGive(dataMutex);
    }
  } else if (cmd == "test_spin") {
    // FIX-4: SPIN_LEG is undefined; the correct enum value is SPIN_LEGBREAK
    SpinData sd;
    sd.valid = true;
    sd.rpm   = 1800.0f;
    sd.type  = SPIN_LEGBREAK;   // was SPIN_LEG (undefined)
    sd.gx    = 0.0f;
    sd.gy    = -648.0f;         // 1800 RPM × 360/60 ≈ 10800 dps → gy dominant
    sd.gz    = 0.0f;
    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      spinFlag = true;
      spinDataWrite(sd);        // FIX-1: member-by-member copy
      xSemaphoreGive(dataMutex);
    }
  } else if (cmd == "test_bails") {
    // Simulate bail 1 being knocked off for 3 seconds, then
    // restored, so the warning pattern (and its clearing) can be
    // verified without physically removing a bail. Routed through
    // bailTestRequest since the real BailDetector instance lives
    // inside sensorTask and re-samples the actual GPIOs every
    // cycle — writing bail1Present directly here would just get
    // overwritten on the next sensor poll.
    Serial.println("[BAIL] Simulating bail 1 removed for 3s...");
    bailTestRequest = 1;       // request: force bail1 OFF
    delay(3000);
    bailTestRequest = 2;       // request: clear simulation, resume real reads
    Serial.println("[BAIL] Bail 1 simulation cleared (now tracking real sensor).");
  } else {
    // Not one of the fixed DRS commands above — hand it to the
    // colour system (colour_engine.h). It understands colour
    // names (with typo correction), rgb/#hex/hsv/csv, gradients,
    // effects, families, "random", and brightness/speed. If (and
    // only if) it doesn't recognise the input at all, it returns
    // false and we fall back to the original "Unknown command"
    // message below — every existing command above still takes
    // priority and is checked first, so nothing here can shadow
    // them.
    LedCommand ledCmd;
    if (handleColourCommand(cmd, ledCmd)) {
      if (ledCmd.type != LedCmdType::NONE) {
        if (xSemaphoreTake(ledCmdMutex, portMAX_DELAY) == pdTRUE) {
          pendingLedCmd      = ledCmd;
          pendingLedCmdReady = true;
          xSemaphoreGive(ledCmdMutex);
        }

        // Persist to flash so the stumps come back the same way
        // after a power cycle (see "LED colour persistence" above).
        // "off"/"standby"/"clear" clears the saved look on purpose —
        // it means "go back to standby", so that should stick too.
        if (ledCmd.type == LedCmdType::BRIGHTNESS) {
          ledPrefs.putUChar("bright", ledCmd.brightness);
        } else if (isPresetableType(ledCmd.type)) {
          ledPrefs.putBytes("lastcmd", &ledCmd, sizeof(ledCmd));
        } else if (ledCmd.type == LedCmdType::CLEAR) {
          ledPrefs.remove("lastcmd");
        }
      }
    } else {
      Serial.println("Unknown command. Type 'help'.");
    }
  }
}

// ─────────────────────────────────────────────────────────────
//  Calibration routine
// ─────────────────────────────────────────────────────────────
void runCalibration() {
  Serial.println("\n=== CALIBRATION MODE ===");
  Serial.println("Keep environment quiet for 3 seconds...");
  delay(3000);

  long sum = 0;
  int  minV = 4095, maxV = 0;
  for (int i = 0; i < 5000; i++) {
    int v = analogRead(PIN_MIC_OUT);
    sum += v;
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
    delayMicroseconds(100);
  }
  int avg   = (int)(sum / 5000);
  int range = maxV - minV;

  Serial.printf("Ambient: avg=%d  min=%d  max=%d  range=%d\n",
                avg, minV, maxV, range);
  Serial.println("Store these in config.h as MIC_AMBIENT_AVG / MIC_NOISE_FLOOR.");
  Serial.println("=== CALIBRATION DONE ===\n");
}

// ─────────────────────────────────────────────────────────────
//  Boot banner
// ─────────────────────────────────────────────────────────────
void printBanner() {
  Serial.println();
  Serial.println("╔══════════════════════════════════════╗");
  Serial.println("║    DIY CRICKET DRS  v1.0  ESP32      ║");
  Serial.println("║  UltraEdge | LBW | Spin | LED Stumps ║");
  Serial.println("╚══════════════════════════════════════╝");
  Serial.printf("CPU: %d MHz  |  SDK: %s\n",
                ESP.getCpuFreqMHz(), ESP.getSdkVersion());
}
