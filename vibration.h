 #pragma once
/*
 * ============================================================
 *  vibration.h  –  Stump/ground vibration detection
 *
 *  Uses SW-420 module (or piezo disc) wired to an ADC pin.
 *
 *  Why vibration + mic?
 *  ─────────────────────
 *  • "Bowled" = ball hits stumps → STRONG vibration, NO edge sound
 *  • "Edge"   = ball clips bat edge → STRONG mic, small vibration
 *  • "Pad"    = ball hits pad → MEDIUM vibration, NO mic edge
 *
 *  Distinguishing bowled from bat-ground hit
 *  ──────────────────────────────────────────
 *  A bat hitting the ground produces a large, slow vibration
 *  (duration > 200 ms). Ball hitting stumps produces a sharp,
 *  high-amplitude, fast-decaying impulse (< 50 ms). We
 *  characterise the impulse duration to separate them.
 *
 *  Wiring
 *  ───────
 *  SW-420 has a digital output (DO) and analog output (AO).
 *  We use AO connected to GPIO 35 (ADC1_CH7) so we can
 *  characterise the impulse shape rather than just on/off.
 *
 *  Physical placement
 *  ──────────────────
 *  Mount one SW-420 sensor at the BASE of each stump, or
 *  use a single piezo disc glued to the bottom bail groove.
 *  The bail groove vibration is most reliable for "bowled".
 * ============================================================
 */

#include "config.h"

struct VibResult {
  bool  detected;
  float confidence;  // 0.0 – 1.0
  int   peakAmplitude;
  int   durationMs;
  bool  isBowled;    // true = stump hit, false = uncertain
};

// ─────────────────────────────────────────────────────────────
class VibSensor {
public:
  void begin() {
    _baseline    = analogRead(PIN_VIB_OUT);
    _lastTrigger = 0;
    // warm up: average a few hundred samples for baseline
    long sum = 0;
    for (int i = 0; i < 200; i++) {
      sum += analogRead(PIN_VIB_OUT);
      delayMicroseconds(500);
    }
    _baseline = (int)(sum / 200);
    Serial.printf("[VIB] Baseline: %d\n", _baseline);
  }

  VibResult update() {
    VibResult result = {false, 0.0f, 0, 0, false};

    int raw = analogRead(PIN_VIB_OUT);
    int amplitude = abs(raw - _baseline);

    if (amplitude < VIB_THRESHOLD) return result;

    uint32_t now = millis();
    if (now - _lastTrigger < VIB_LOCKOUT_MS) return result;

    // Capture impulse profile
    uint32_t startMs = now;
    int peakAmp = amplitude;
    int samplesAbove = 0;

    // sample for up to 500 ms to characterise the impulse
    while (millis() - startMs < 500) {
      int a = abs(analogRead(PIN_VIB_OUT) - _baseline);
      if (a > peakAmp) peakAmp = a;
      if (a > VIB_THRESHOLD / 2) samplesAbove++;
      delayMicroseconds(500); // ~2 kHz sample rate during capture
    }
    int durationMs = (int)(millis() - startMs);

    // very large amplitude = probably bat-on-ground, not stump
    if (peakAmp > VIB_IMPULSE_MAX) {
      // high amplitude + long duration = bat hit, not stump
      if (samplesAbove > 300) return result;  // reject
    }

    // Determine if this looks like a stump hit vs pad impact
    // Stump: sharp (<80 ms), high peak
    // Pad:   medium amplitude, medium duration
    bool isBowled = (peakAmp > VIB_THRESHOLD * 2) && (samplesAbove < 200);

    // confidence scoring
    float ampScore       = constrain((float)(peakAmp - VIB_THRESHOLD) / 400.0f, 0.0f, 1.0f);
    float sharpnessScore = constrain(1.0f - (float)samplesAbove / 400.0f,        0.0f, 1.0f);
    float confidence     = ampScore * 0.6f + sharpnessScore * 0.4f;

    if (confidence < VIB_CONFIDENCE_MIN) return result;

    _lastTrigger = millis();

    result.detected      = true;
    result.confidence    = confidence;
    result.peakAmplitude = peakAmp;
    result.durationMs    = durationMs;
    result.isBowled      = isBowled;
    return result;
  }

private:
  int      _baseline;
  uint32_t _lastTrigger;
};