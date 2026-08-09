#pragma once
/*
 * ============================================================
 *  decision.h  –  DRS Event arbiter & confidence scorer
 *
 *  Combines evidence from all sensors to make a final
 *  decision. Events are mutually exclusive per delivery;
 *  a lockout window prevents multiple events per ball.
 *
 *  Event priority (highest first)
 *  ──────────────────────────────
 *  1. BOWLED:    vibration + no edge  (ball hits stumps)
 *  2. EDGE_OUT:  edge detected        (snick to keeper/slips)
 *  3. LBW:       pad impact + trajectory projects to stumps
 *  4. SPIN:      informational only   (not an "out" event)
 *
 *  False-positive reduction rules
 *  ────────────────────────────────
 *  • Edge + strong vibration → prefer BOWLED (bat AND stump hit)
 *  • Edge without vibration  → pure edge
 *  • Vibration without edge  → BOWLED or pad (check confidence)
 *  • Edge confidence < threshold → not an event
 *  • Both below threshold within window → no event
 * ============================================================
 */

#include "config.h"
#include "lbw.h"

enum EventType {
  EVT_NONE    = 0,
  EVT_BOWLED,
  EVT_EDGE,
  EVT_LBW,
  EVT_SPIN_INFO  // informational, no LED trigger
};

struct DRSEvent {
  EventType type;
  float     confidence;
  SpinData  spin;
  LBWResult lbw;

  const char* name() const {
    switch (type) {
      case EVT_BOWLED:    return "BOWLED";
      case EVT_EDGE:      return "EDGE DETECTED";
      case EVT_LBW:       return "LBW";
      case EVT_SPIN_INFO: return "SPIN INFO";
      default:            return "NONE";
    }
  }
};

// ─────────────────────────────────────────────────────────────
class DecisionEngine {
public:
  // FIX BUG-16:
  //   The original code declared "_spinReported" as a plain bool
  //   member but never initialised it in begin().  In C++ a plain
  //   bool member of a class has an indeterminate value until it
  //   is explicitly assigned.  On the first call to process(),
  //   reading _spinReported before any assignment is undefined
  //   behaviour and can cause spurious spin reports or missed ones.
  //
  //   Fix: initialise _spinReported (and all other state) with
  //   in-class member initialisers so the object is always safe
  //   even if begin() is accidentally skipped.  begin() still
  //   exists to reset state between sessions.
  void begin() {
    _lastEventMs    = 0;
    _spinReported   = false;   // was never set in original begin()
    // _deliveryActive is intentionally kept as a diagnostic field;
    // it is set but not currently read (see BUG-17 note below).
    _deliveryActive = false;
  }

  DRSEvent process(bool edgeFlag,   float edgeConf,
                   bool vibFlag,    float vibConf,
                   bool spinFlag,   SpinData spinData) {
    DRSEvent event;
    event.type       = EVT_NONE;
    event.confidence = 0.0f;

    uint32_t now = millis();

    // ── lockout between deliveries (2 s) ─────────────────────
    if (now - _lastEventMs < 2000) {
      // Still in lockout: collect spin info (non-triggering)
      if (spinFlag && spinData.valid && !_spinReported) {
        _spinReported    = true;
        event.type       = EVT_SPIN_INFO;
        event.confidence = 1.0f;
        event.spin       = spinData;
        Serial.printf("[DRS] Spin: %s  %.0f RPM\n",
                      spinData.typeLabel(), spinData.rpm);
      }
      return event;
    }

    // ── no sensors triggered? ─────────────────────────────────
    if (!edgeFlag && !vibFlag) return event;

    // ── BOWLED: strong vibration, no edge ────────────────────
    if (vibFlag && !edgeFlag && vibConf >= CONFIDENCE_BOWLED) {
      event.type       = EVT_BOWLED;
      event.confidence = vibConf;
      if (spinFlag) event.spin = spinData;
      commitEvent(event, now);
      return event;
    }

    // ── EDGE: mic edge, no stump vibration ────────────────────
    if (edgeFlag && !vibFlag && edgeConf >= CONFIDENCE_EDGE_OUT) {
      event.type       = EVT_EDGE;
      event.confidence = edgeConf;
      if (spinFlag) event.spin = spinData;
      commitEvent(event, now);
      return event;
    }

    // ── BOTH triggered ────────────────────────────────────────
    // Could be edge + ball runs to stumps, or bat hitting stumps.
    // Prioritise BOWLED if vibration confidence is stronger.
    if (edgeFlag && vibFlag) {
      float combinedConf = (edgeConf + vibConf) / 2.0f;
      if (vibConf > edgeConf && vibConf >= CONFIDENCE_BOWLED) {
        event.type       = EVT_BOWLED;
        event.confidence = combinedConf;
      } else if (edgeConf >= CONFIDENCE_EDGE_OUT) {
        event.type       = EVT_EDGE;
        event.confidence = combinedConf;
      }
      if (event.type != EVT_NONE) {
        if (spinFlag) event.spin = spinData;
        commitEvent(event, now);
      }
      return event;
    }

    // ── LBW: medium vibration (pad) + edge NOT detected ──────
    if (vibFlag && !edgeFlag && vibConf >= VIB_CONFIDENCE_MIN &&
        vibConf < CONFIDENCE_BOWLED) {
      // Medium vibration + no edge → possible pad hit → LBW eval
      LBWEngine lbwEngine;
      LBWResult lbw = lbwEngine.evaluateSimple(edgeFlag);
      if (lbw.decision == LBW_OUT && lbw.confidence >= CONFIDENCE_LBW) {
        event.type       = EVT_LBW;
        event.confidence = lbw.confidence;
        event.lbw        = lbw;
        if (spinFlag) event.spin = spinData;
        commitEvent(event, now);
      }
      return event;
    }

    return event;
  }

private:
  // FIX BUG-16 (continued): in-class initialisers guarantee safe
  // state even before begin() is called (e.g. if a future refactor
  // constructs DecisionEngine on the stack and forgets begin()).
  uint32_t _lastEventMs    = 0;
  bool     _deliveryActive = false;  // BUG-17: set but not read; kept for
                                     // future use (no compile error, just
                                     // a dead variable – not removed to
                                     // preserve the intended architecture).
  bool     _spinReported   = false;

  void commitEvent(DRSEvent& ev, uint32_t now) {
    _lastEventMs    = now;
    _deliveryActive = true;
    _spinReported   = false;
    Serial.printf(">>> [DRS] DECISION: %s  conf=%.0f%%\n",
                  ev.name(), ev.confidence * 100.0f);
  }
};