#pragma once
/*
 * ============================================================
 *  bail.h  –  Bail-removed detection via Hall-effect sensors
 *
 *  Concept
 *  ────────
 *  A small magnet is glued into the underside of each bail.
 *  A Hall-effect sensor sits in the stump groove directly
 *  beneath it. While the bail is seated, the sensor reads
 *  "magnet present"; the instant the bail is dislodged
 *  (wicket broken, run-out, stumping, wind, etc.) the magnet
 *  moves away and the sensor flips state.
 *
 *  This is independent of the UltraEdge / vibration / spin /
 *  LBW evidence used for the DRS delivery decision — a broken
 *  wicket is a direct physical fact, not a confidence-scored
 *  inference, so it is read continuously and is NOT subject to
 *  the decision engine's 2-second inter-delivery lockout.
 *
 *  Two sensors, one per bail gap:
 *    Bail 1 → GPIO 14
 *    Bail 2 → GPIO 27
 *
 *  Polarity
 *  ─────────
 *  Most cheap digital Hall modules (A3144 comparator boards,
 *  KY-024 in digital mode) are active-LOW: output pulled LOW
 *  when a magnet is near, HIGH (via onboard or INPUT_PULLUP)
 *  when it is not. That is the default here (BAIL_ACTIVE_LOW
 *  = true in config.h). Flip the constant if your module is
 *  active-HIGH instead.
 *
 *  Debounce
 *  ─────────
 *  A bail rocking in the groove (wind, near-miss) can cause
 *  brief chatter. We require BAIL_DEBOUNCE_COUNT consecutive
 *  identical raw readings, sampled every BAIL_POLL_MS, before
 *  accepting a state change. This is a simple integrator
 *  debounce — cheap, and fast enough that a genuine bail
 *  removal (which stays removed) is still detected within a
 *  few sample periods.
 * ============================================================
 */

#include "config.h"

struct BailStatus {
  bool bail1Present;   // true = bail 1 seated (magnet detected)
  bool bail2Present;   // true = bail 2 seated (magnet detected)
  bool anyOff;         // true if either bail is removed
  bool changed;        // true if status changed since last update()
};

// ─────────────────────────────────────────────────────────────
class BailDetector {
public:
  void begin() {
    pinMode(PIN_BAIL_1, INPUT_PULLUP);
    pinMode(PIN_BAIL_2, INPUT_PULLUP);

    // Prime debounce state from current readings so we don't
    // report a false "changed" event on the very first update().
    bool r1 = readPresent(PIN_BAIL_1);
    bool r2 = readPresent(PIN_BAIL_2);

    _stable1 = r1;  _count1 = 0;  _raw1 = r1;
    _stable2 = r2;  _count2 = 0;  _raw2 = r2;
    _lastPollMs = 0;

    Serial.printf("[BAIL] Sensors ready. Bail1=%s  Bail2=%s\n",
                  _stable1 ? "PRESENT" : "OFF",
                  _stable2 ? "PRESENT" : "OFF");
  }

  // Call from the sensor task loop. Internally rate-limited to
  // BAIL_POLL_MS so it can be called every iteration of a fast
  // (e.g. 1 kHz) loop without re-sampling needlessly.
  BailStatus update() {
    BailStatus status;
    status.bail1Present = _stable1;
    status.bail2Present = _stable2;
    status.anyOff        = !(_stable1 && _stable2);
    status.changed       = false;

    uint32_t now = millis();
    if (now - _lastPollMs < BAIL_POLL_MS) return status;
    _lastPollMs = now;

    // While a test_bails simulation is active, don't let real
    // sensor reads overwrite the forced state.
    if (_simulating) return status;

    bool prev1 = _stable1;
    bool prev2 = _stable2;

    debounceOne(PIN_BAIL_1, _raw1, _stable1, _count1);
    debounceOne(PIN_BAIL_2, _raw2, _stable2, _count2);

    status.bail1Present = _stable1;
    status.bail2Present = _stable2;
    status.anyOff        = !(_stable1 && _stable2);

    if (_stable1 != prev1 || _stable2 != prev2) {
      status.changed = true;
      Serial.printf("[BAIL] Bail1=%s  Bail2=%s\n",
                    _stable1 ? "PRESENT" : "OFF",
                    _stable2 ? "PRESENT" : "OFF");
    }

    return status;
  }

  // ── Test/simulation hooks (used by the "test_bails" serial
  // command) ──────────────────────────────────────────────────
  // Forces a given bail to read as OFF regardless of the actual
  // Hall sensor, until clearSimulation() is called. This lets
  // the LED warning pattern be verified without physically
  // removing a bail. Only intended for the sensorTask context
  // that owns this BailDetector instance.
  void simulateOff(int bailNum) {
    if (bailNum == 1) { _stable1 = false; _raw1 = false; _count1 = BAIL_DEBOUNCE_COUNT; }
    if (bailNum == 2) { _stable2 = false; _raw2 = false; _count2 = BAIL_DEBOUNCE_COUNT; }
    _simulating = true;
  }

  void clearSimulation() {
    _simulating = false;
  }

private:
  bool     _raw1 = false, _raw2 = false;       // last raw sample
  bool     _stable1 = true, _stable2 = true;   // debounced state
  int      _count1 = 0, _count2 = 0;           // debounce counters
  uint32_t _lastPollMs = 0;
  bool     _simulating = false;                // true while test_bails override is active

  // Returns true if the magnet is currently detected (bail present),
  // honouring the configured polarity.
  bool readPresent(int pin) const {
    int level = digitalRead(pin);
    bool magnetDetected = BAIL_ACTIVE_LOW ? (level == LOW) : (level == HIGH);
    return magnetDetected;
  }

  void debounceOne(int pin, bool& raw, bool& stable, int& count) {
    bool sample = readPresent(pin);

    if (sample == raw) {
      if (count < BAIL_DEBOUNCE_COUNT) count++;
    } else {
      raw   = sample;
      count = 1;
    }

    if (count >= BAIL_DEBOUNCE_COUNT) {
      stable = raw;
    }
  }
};