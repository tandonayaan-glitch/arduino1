#pragma once
/*
 * ============================================================
 *  leds.h  –  WS2812B LED stump controller
 *
 *  Physical layout
 *  ────────────────
 *  6 strips × 59 WS2812B LEDs = 354 pixels total, chained on one
 *  data line. Segment N (0-5) = pixels [N*59, (N+1)*59). The
 *  "stump" command/animations still address these 6 segments by
 *  index (see STUMP_COUNT = LED_COUNT/LEDS_PER_STUMP below) — the
 *  logic never hardcodes "3" any more, so it tracks config.h if
 *  the strip count or length changes again.
 *  Data line: GPIO 17 → 330 Ω resistor → DIN of first LED.
 *  Power: 5V/2A external supply, GND shared with ESP32.
 *
 *  Light patterns
 *  ───────────────
 *  BOWLED:   All stumps flash WHITE → RED (dramatic strobe)
 *            Rapid strobe 5× then solid red fade-out
 *
 *  EDGE:     All stumps pulse AMBER × 3, then fade
 *            (mimics real LED bail bails that light yellow)
 *
 *  LBW:      Stumps pulse ORANGE × 3 with slower rhythm
 *            (distinct from edge)
 *
 *  SPIN INFO:  Brief cyan pulse on middle stump (non-decision)
 *
 *  BAIL OFF: All stumps flash RED continuously while either
 *            bail is dislodged (Hall-effect sensors). This is
 *            a direct physical-state indicator, not a scored
 *            DRS event, so it takes visual priority over any
 *            in-progress decision animation and is not subject
 *            to the decision engine's lockout window.
 *
 *  STANDBY:  An auto-cycling showcase of random colours/effects —
 *            what shows the instant the system boots with no
 *            Serial command typed yet, and whenever nothing else
 *            (DRS pattern, bail warning, or a manual colour/effect
 *            command) is currently active. UNLESS a manual colour/
 *            effect command is active (see the "Manual LED command
 *            system" section below), in which case that is shown
 *            instead while the system is otherwise idle.
 *
 *  Wiring note
 *  ─────────────
 *  WS2812B LEDs require 5V; ESP32 outputs 3.3V.
 *  A 330 Ω series resistor usually works, but for reliable
 *  logic-level shifting use a 74HCT245 or SN74AHCT125N
 *  single-gate level shifter on the data line.
 *  A 100 µF capacitor across the LED strip power rails
 *  prevents brownouts when LEDs first turn on.
 *
 *  Manual LED command system
 *  ───────────────────────────
 *  Typing a colour, effect, brightness, speed, etc. into the
 *  Serial Monitor (see colours.h + colour_engine.h) does NOT
 *  touch any of the existing DRS pattern code above. It only
 *  adds a fourth, lowest-priority display mode:
 *
 *      bail warning  >  active DRS decision pattern  >
 *      manual colour/effect  >  idle showcase
 *
 *  A real DRS event (bowled/edge/lbw/spin) or a bail warning
 *  always pre-empts whatever manual colour/effect is showing,
 *  exactly as before. Once the DRS animation finishes, the
 *  manual display (if any) resumes automatically. If no manual
 *  command has ever been sent (or one was cleared with "off"),
 *  the idle showcase runs instead — see animateStandby() below.
 *
 *  Brightness (the "brightness" command) is applied directly via
 *  Adafruit_NeoPixel::setBrightness(), which globally scales the
 *  whole pixel buffer at show() time — so it affects *every*
 *  mode (DRS patterns, bail warning, manual colours, standby)
 *  automatically, without any of those code paths needing to
 *  know about it.
 * ============================================================
 */

#include <Adafruit_NeoPixel.h>
#include <math.h>          // for sinf(), cosf(), fabsf(), M_PI
#include "config.h"
#include "decision.h"

// ── FIX BUG-11 / BUG-12: strip vs _strip in colour macros ─────
//
// The original code defined colour macros like:
//   #define COL_WHITE   strip.Color(255, 255, 255)
//
// These macros expand inline wherever used, e.g.:
//   allColor(COL_WHITE);
// expands to:
//   allColor(strip.Color(255, 255, 255));
//
// But the NeoPixel object inside LEDController is named "_strip"
// (with a leading underscore), not "strip".  So the expansion
// references an undeclared identifier "strip" → compile error.
//
// Fix: replace the preprocessor macros with static inline helper
// functions that take an Adafruit_NeoPixel reference.  This also
// avoids the fragile macro-expansion approach entirely, gives us
// type safety, and is cleaner C++.
//
// All eight broken macros (COL_WHITE, COL_RED, COL_AMBER,
// COL_ORANGE, COL_CYAN, COL_GREEN, COL_OFF, COL_DIM_WHT) are
// replaced by inline constexpr uint32_t constants computed via
// Adafruit_NeoPixel::Color() which is a static method.
// ──────────────────────────────────────────────────────────────

// Adafruit_NeoPixel::Color() packs R,G,B into a uint32_t as
// 0x00RRGGBB in GRB wire-order storage.  It is a static method,
// so we can call it without an instance.
namespace LEDColour {
  static inline uint32_t White()   { return Adafruit_NeoPixel::Color(255, 255, 255); }
  static inline uint32_t Red()     { return Adafruit_NeoPixel::Color(255,   0,   0); }
  static inline uint32_t BailRed() { return Adafruit_NeoPixel::Color(255,  20,   0); }
  static inline uint32_t Amber()   { return Adafruit_NeoPixel::Color(255, 160,   0); }
  static inline uint32_t Orange()  { return Adafruit_NeoPixel::Color(255,  80,   0); }
  static inline uint32_t Cyan()    { return Adafruit_NeoPixel::Color(  0, 200, 200); }
  static inline uint32_t Green()   { return Adafruit_NeoPixel::Color(  0, 200,   0); }
  static inline uint32_t Off()     { return Adafruit_NeoPixel::Color(  0,   0,   0); }
  static inline uint32_t DimWhite(){ return Adafruit_NeoPixel::Color( 15,  15,  15); }
}

// ── FIX BUG-13: TWO_PI availability ───────────────────────────
//
// TWO_PI is defined in Arduino.h (as 2*PI) and also in <math.h>
// on some platforms.  On ESP32 Core 3.x with strict C++17 it is
// sometimes not available if only <math.h> is included without
// Arduino.h being processed first (e.g. in unit-test builds).
// Defining it ourselves with an include-guard is safe and portable:
// the #ifndef means it won't conflict if Arduino.h already defined it.
#ifndef TWO_PI
  #define TWO_PI (2.0f * 3.14159265358979323846f)
#endif
#ifndef M_PI
  #define M_PI 3.14159265358979323846f
#endif

// Number of addressable strip segments the chain is divided into
// (6 strips of 59 LEDs = 354 total, per config.h). Derived instead
// of hardcoded so the LBW sweep, spin blink, and "stump" command
// below automatically track config.h if the physical rig changes
// again — nothing here assumes "3 stumps" any more.
constexpr int STUMP_COUNT = LED_COUNT / LEDS_PER_STUMP;

// ── Manual LED command types ──────────────────────────────────
//
// Produced by colour_engine.h's parser (from a typed Serial
// command) and handed to LEDController::applyCommand(). Kept as
// a plain, pointer-free struct so it can be copied by value
// across the loop()/decisionTask hand-off in the .ino (see the
// "LED colour command hand-off" section there) without needing
// to know anything about LEDController internals.
enum class LedCmdType : uint8_t {
  NONE = 0,
  SOLID,
  GRADIENT,
  EFFECT,
  BRIGHTNESS,
  SPEED,
  CLEAR,
  STUMP,   // set a single stump (0-2) to a solid colour, others untouched
  PARTY    // auto-cycle random effects/colours until cleared
};

enum class LedEffect : uint8_t {
  PULSE = 0,
  FLASH,
  FADE,
  WIPE,
  METEOR,
  SPARKLE,
  CONFETTI,
  WAVE,
  THEATRE,
  SCANNER,
  FIRE,
  ICE,
  AURORA,
  GALAXY,
  RAINBOW,
  RAINBOW_CYCLE,
  RAINBOW_CHASE,
  HEARTBEAT,
  GLITTER,
  LIGHTNING,
  TWINKLE,
  STROBE,   // rapid flash cycling through a list of colours (or full
            // spectrum if none given) — "flash of differing colours"
  CYCLE,    // smooth crossfade through a list of colours in sequence
  CHASE,    // a short lit block runs along the strip, colour changes
            // each lap through the given colour list
  ALARM,    // two-colour alternating split-strip "police light" flash
  REVIEW,   // amber countdown bar depletes across the strip, then a
            // brief red flash — mirrors a real DRS review timer
  FOUR,     // boundary celebration: white wipe -> green flash -> fade.
            // Self-terminating (see LedCommand::autoStopMs).
  SIX       // six celebration: rainbow burst -> sparkle -> fade.
            // Self-terminating.
};

// Max simultaneous colours a single command can carry — covers the
// 3-stop gradient/effect examples in the brief plus headroom for
// longer strobe/cycle/chase/alarm colour lists (e.g. "cycle red-
// green-blue-yellow").
constexpr int LED_CMD_MAX_COLOURS = 6;

struct LedCommand {
  LedCmdType type       = LedCmdType::NONE;
  LedEffect  effect     = LedEffect::PULSE;
  uint32_t   colours[LED_CMD_MAX_COLOURS] = {0};
  uint8_t    colourCount = 0;   // how many of colours[] are valid
  bool       rainbowMode = false; // particle/strobe/cycle: random hue
  uint8_t    brightness  = 0;   // 0-255, used when type == BRIGHTNESS
  uint8_t    speed       = 5;   // 1-20,  used when type == SPEED
  uint8_t    stumpIndex  = 0;   // 0-STUMP_COUNT-1, used when type == STUMP

  // Optional modifiers for SOLID/GRADIENT/EFFECT, parsed off the
  // tail of the command by colour_engine.h's stripTrailingModifiers()
  // (e.g. "red leds 1-59", "fire leds 60-118 5s"). All default to
  // "no restriction" — a plain "red" behaves exactly as before.
  uint16_t   rangeStart  = 0;      // 0-indexed, inclusive
  uint16_t   rangeEnd    = 0xFFFF; // sentinel: whole strip; resolved
                                    // to LED_COUNT-1 in applyCommand()
  uint32_t   fadeMs      = 0;      // >0: linearly fade in over this long
  uint32_t   autoStopMs  = 0;      // >0: auto-clear back to standby after
                                    // this long (self-terminating looks
                                    // like "four"/"six")
};

// ─────────────────────────────────────────────────────────────
class LEDController {
public:
  void begin() {
    _strip.begin();
    _strip.setBrightness(LED_BRIGHTNESS);
    allOff();
    _strip.show();
    _patternActive  = false;
    _patternType    = EVT_NONE;
    _patternStep    = 0;
    _patternStartMs = 0;
    _bailWarning    = false;

    // Manual colour/effect system defaults — matches original
    // behaviour exactly until the first manual command arrives.
    _manualActive     = false;
    _manualType        = LedCmdType::NONE;
    _manualEffect      = LedEffect::PULSE;
    _manualColourCount = 0;
    _manualRainbow     = false;
    _manualStartMs     = 0;
    _userSpeed         = 1.0f;
    for (int i = 0; i < LED_CMD_MAX_COLOURS; i++) _manualColours[i] = LEDColour::Off();

    for (int i = 0; i < STUMP_COUNT; i++) _stumpColours[i] = LEDColour::Off();

    _partyNextChangeMs  = 0;
    _partyEffectStartMs = 0;

    _manualAutoStopMs = 0;
    _manualFadeMs     = 0;
    _manualRangeStart = 0;
    _manualRangeEnd   = (uint16_t)(LED_COUNT - 1);

    randomSeed(esp_random()); // seeds sparkle/confetti/twinkle/random-colour
  }

  // Call from decisionTask whenever bail status is read. true =
  // at least one bail is currently off the stumps. This is a
  // continuous physical-state flag, not a one-shot trigger like
  // trigger() below, so the LED pattern persists exactly as long
  // as the condition is true and clears the instant both bails
  // are back in place.
  void setBailWarning(bool bailOff) {
    if (bailOff && !_bailWarning) {
      // just went off — restart the flash phase cleanly
      _bailFlashStartMs = millis();
    }
    _bailWarning = bailOff;
  }

  // Call once per delivery event
  void trigger(const DRSEvent& event) {
    _patternType    = event.type;
    _patternStep    = 0;
    _patternStartMs = millis();
    _patternActive  = true;
  }

  // Apply a manual colour/effect/brightness/speed command coming
  // from the Serial colour system (see colour_engine.h). Safe to
  // call every cycle when a command is pending — it's cheap and
  // idempotent for repeated identical commands.
  void applyCommand(const LedCommand& cmd) {
    switch (cmd.type) {
      case LedCmdType::BRIGHTNESS:
        _strip.setBrightness(cmd.brightness);
        break;

      case LedCmdType::SPEED:
        // speed 5 == 1.0x (the "normal" default), so the 1-20
        // range maps to roughly 0.2x - 4x animation rate.
        _userSpeed = (float)cmd.speed / 5.0f;
        break;

      case LedCmdType::CLEAR:
        _manualActive = false;
        break;

      case LedCmdType::SOLID:
      case LedCmdType::GRADIENT:
      case LedCmdType::EFFECT:
        _manualType        = cmd.type;
        _manualEffect       = cmd.effect;
        _manualColourCount  = cmd.colourCount;
        _manualRainbow      = cmd.rainbowMode;
        for (int i = 0; i < LED_CMD_MAX_COLOURS; i++) _manualColours[i] = cmd.colours[i];
        _manualStartMs      = millis();
        _manualActive       = true;
        _manualAutoStopMs   = cmd.autoStopMs;
        _manualFadeMs       = cmd.fadeMs;
        _manualRangeStart   = cmd.rangeStart;
        _manualRangeEnd     = (cmd.rangeEnd == 0xFFFF) ? (uint16_t)(LED_COUNT - 1) : cmd.rangeEnd;
        if (_manualRangeEnd >= LED_COUNT) _manualRangeEnd = (uint16_t)(LED_COUNT - 1);
        if (_manualRangeStart > _manualRangeEnd) _manualRangeStart = 0; // guard bad input
        break;

      case LedCmdType::STUMP:
        // Sets just one stump's stored colour and leaves the other
        // two exactly as they were — lets you build up a look one
        // stump at a time, e.g. to verify each stump is wired to
        // the right segment of the strip. Range/fade/auto-stop don't
        // apply to this mode, so they're reset to "no restriction"
        // in case a previous four/six/ranged look left them set.
        if (cmd.stumpIndex < STUMP_COUNT) _stumpColours[cmd.stumpIndex] = cmd.colours[0];
        _manualType       = LedCmdType::STUMP;
        _manualStartMs    = millis();
        _manualActive     = true;
        _manualAutoStopMs = 0;
        _manualFadeMs     = 0;
        _manualRangeStart = 0;
        _manualRangeEnd   = (uint16_t)(LED_COUNT - 1);
        break;

      case LedCmdType::PARTY:
        _manualType         = LedCmdType::PARTY;
        _manualStartMs      = millis();
        _manualActive       = true;
        _partyNextChangeMs  = 0; // force an immediate first pick
        _manualAutoStopMs   = 0; // party runs until cleared
        _manualFadeMs       = 0;
        _manualRangeStart   = 0;
        _manualRangeEnd     = (uint16_t)(LED_COUNT - 1);
        break;

      default:
        break;
    }
  }

  // Call in main loop (~100 Hz) to animate the current pattern
  void update() {
    uint32_t elapsed = (uint32_t)(millis() - _patternStartMs);

    if (_bailWarning) {
      // Highest priority: a broken wicket is a physical fact and
      // must stay visible regardless of any DRS decision pattern
      // that happens to be mid-animation.
      animateBailWarning();
    } else if (_patternActive) {
      switch (_patternType) {
        case EVT_BOWLED:    animateBowled(elapsed);    break;
        case EVT_EDGE:      animateEdge(elapsed);      break;
        case EVT_LBW:       animateLBW(elapsed);       break;
        case EVT_SPIN_INFO: animateSpin(elapsed);      break;
        default: break;
      }
    } else if (_manualActive) {
      // Third priority: a colour/effect requested over Serial.
      // Never shown while a real DRS pattern or bail warning is
      // active — resumes automatically once those clear.
      animateManual((uint32_t)(millis() - _manualStartMs));
    } else {
      animateStandby();
    }
    _strip.show();
  }

private:
  Adafruit_NeoPixel _strip{LED_COUNT, PIN_LED_DATA, NEO_GRB + NEO_KHZ800};
  bool      _patternActive;
  EventType _patternType;
  int       _patternStep;
  uint32_t  _patternStartMs;
  bool      _bailWarning;
  uint32_t  _bailFlashStartMs;

  // ── manual colour/effect state ────────────────────────────
  bool       _manualActive;
  LedCmdType _manualType;
  LedEffect  _manualEffect;
  uint32_t   _manualColours[LED_CMD_MAX_COLOURS];
  uint8_t    _manualColourCount;
  bool       _manualRainbow;
  uint32_t   _manualStartMs;
  float      _userSpeed;

  // optional SOLID/GRADIENT/EFFECT modifiers — see LedCommand
  uint32_t   _manualAutoStopMs;
  uint32_t   _manualFadeMs;
  uint16_t   _manualRangeStart;
  uint16_t   _manualRangeEnd;

  // per-stump solid colours, set/updated by the "stump" command
  uint32_t   _stumpColours[STUMP_COUNT];

  // party mode / idle-showcase bookkeeping (shared by both — see
  // animateStandby()'s comment for why)
  uint32_t   _partyNextChangeMs;
  uint32_t   _partyEffectStartMs;

  void allOff() {
    for (int i = 0; i < LED_COUNT; i++)
      _strip.setPixelColor(i, LEDColour::Off());
  }

  void allColor(uint32_t c) {
    for (int i = 0; i < LED_COUNT; i++)
      _strip.setPixelColor(i, c);
  }

  void stumpColor(int stump, uint32_t c) {
    int base = stump * LEDS_PER_STUMP;
    for (int i = base; i < base + LEDS_PER_STUMP; i++)
      _strip.setPixelColor(i, c);
  }

  // Scale a packed colour by a 0.0–1.0 brightness factor
  uint32_t dimColor(uint32_t col, float factor) {
    if (factor <= 0.0f) return LEDColour::Off();
    if (factor >  1.0f) factor = 1.0f;
    uint8_t r = (uint8_t)(((col >> 16) & 0xFF) * factor);
    uint8_t g = (uint8_t)(((col >>  8) & 0xFF) * factor);
    uint8_t b = (uint8_t)(((col >>  0) & 0xFF) * factor);
    return Adafruit_NeoPixel::Color(r, g, b);
  }

  // Linear-interpolate between two packed colours, t in [0,1]
  uint32_t lerpColor(uint32_t a, uint32_t b, float t) {
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    uint8_t ar = (a >> 16) & 0xFF, ag = (a >> 8) & 0xFF, ab = a & 0xFF;
    uint8_t br = (b >> 16) & 0xFF, bg = (b >> 8) & 0xFF, bb = b & 0xFF;
    uint8_t r = (uint8_t)(ar + (br - ar) * t);
    uint8_t g = (uint8_t)(ag + (bg - ag) * t);
    uint8_t bl= (uint8_t)(ab + (bb - ab) * t);
    return Adafruit_NeoPixel::Color(r, g, bl);
  }

  // Classic NeoPixel colour wheel: pos 0-255 -> full-spectrum RGB
  uint32_t wheel(uint8_t pos) {
    pos = 255 - pos;
    if (pos < 85) {
      return Adafruit_NeoPixel::Color(255 - pos * 3, 0, pos * 3);
    } else if (pos < 170) {
      pos -= 85;
      return Adafruit_NeoPixel::Color(0, pos * 3, 255 - pos * 3);
    } else {
      pos -= 170;
      return Adafruit_NeoPixel::Color(pos * 3, 255 - pos * 3, 0);
    }
  }

  // ── BOWLED: white strobe → red fade ──────────────────────
  void animateBowled(uint32_t elapsed) {
    if (elapsed < 800) {
      // 5 rapid white flashes (80 ms each)
      int flash = (elapsed / 80) % 2;
      allColor(flash ? LEDColour::White() : LEDColour::Off());
    } else if (elapsed < 1600) {
      // solid red
      allColor(LEDColour::Red());
    } else if (elapsed < 3000) {
      // red fade out
      float t = 1.0f - (float)(elapsed - 1600) / 1400.0f;
      allColor(dimColor(LEDColour::Red(), t));
    } else {
      allOff();
      _patternActive = false;
    }
  }

  // ── EDGE: amber pulse × 3 ────────────────────────────────
  void animateEdge(uint32_t elapsed) {
    if (elapsed < 900) {
      // 3 pulses, 300 ms each
      int   within = elapsed % 300;
      float bright = sinf((float)within / 300.0f * 3.14159f);
      allColor(dimColor(LEDColour::Amber(), bright));
    } else if (elapsed < 1800) {
      allColor(LEDColour::Amber());
    } else if (elapsed < 2800) {
      float t = 1.0f - (float)(elapsed - 1800) / 1000.0f;
      allColor(dimColor(LEDColour::Amber(), t));
    } else {
      allOff();
      _patternActive = false;
    }
  }

  // ── LBW: orange slow-pulse × 3 ───────────────────────────
  void animateLBW(uint32_t elapsed) {
    if (elapsed < 1500) {
      // 3 slow pulses
      int   within = elapsed % 500;
      float bright = sinf((float)within / 500.0f * 3.14159f);
      allColor(dimColor(LEDColour::Orange(), bright));
    } else if (elapsed < 2500) {
      // rolling sweep across stumps
      uint32_t t   = elapsed - 1500;
      int      pos = (int)((t / 50) % STUMP_COUNT);
      allOff();
      stumpColor(pos, LEDColour::Orange());
    } else if (elapsed < 3500) {
      float fade = 1.0f - (float)(elapsed - 2500) / 1000.0f;
      allColor(dimColor(LEDColour::Orange(), fade));
    } else {
      allOff();
      _patternActive = false;
    }
  }

  // ── SPIN INFO: cyan middle-stump blink ───────────────────
  void animateSpin(uint32_t elapsed) {
    if (elapsed < 600) {
      float bright = sinf((float)elapsed / 600.0f * 3.14159f);
      stumpColor(STUMP_COUNT / 2, dimColor(LEDColour::Cyan(), bright));
    } else {
      allOff();
      _patternActive = false;
    }
  }

  // ── BAIL OFF: continuous red flash on all stumps ─────────
  // Runs as long as setBailWarning(true) is in effect. Square-
  // wave flash (not a fade) so it reads as an alert, not a
  // decision animation, at a glance.
  void animateBailWarning() {
    uint32_t elapsed = (uint32_t)(millis() - _bailFlashStartMs);
    bool on = (elapsed / BAIL_FLASH_MS) % 2 == 0;
    allColor(on ? LEDColour::BailRed() : LEDColour::Off());
  }

  // ── STANDBY: idle showcase ────────────────────────────────
  // Whenever nothing else is happening — no DRS pattern, no bail
  // warning, and no manual colour/effect command has been sent (or
  // one was but got cleared with "off") — the strip auto-cycles
  // through random colours and effects instead of sitting on a
  // fixed look. This is the very first thing you see after a fresh
  // boot/reset with no Serial command typed yet. It's exactly the
  // same rotating-effect engine as the explicit "party" command
  // (animateParty(), below) — reused rather than duplicated, so
  // there's only one place that logic needs to be right, and
  // toggling between "party" and idle is seamless since they share
  // the same timer state.
  void animateStandby() {
    animateParty();
  }

  // ── Manual colour/effect dispatch ────────────────────────
  void animateManual(uint32_t elapsed) {
    // Self-terminating looks (four/six, or any future one-shot):
    // once their time is up, drop back to _manualActive=false so
    // update() falls through to the idle showcase on its own, same
    // as sending "off".
    if (_manualAutoStopMs > 0 && elapsed >= _manualAutoStopMs) {
      _manualActive = false;
      allOff();
      return;
    }

    switch (_manualType) {
      case LedCmdType::SOLID:
        allColor(_manualColours[0]);
        break;
      case LedCmdType::GRADIENT:
        renderGradient(_manualColours, _manualColourCount);
        break;
      case LedCmdType::EFFECT:
        renderEffect(_manualEffect, elapsed);
        break;
      case LedCmdType::STUMP:
        for (int i = 0; i < STUMP_COUNT; i++) stumpColor(i, _stumpColours[i]);
        break;
      case LedCmdType::PARTY:
        animateParty();
        break;
      default:
        allOff();
        break;
    }

    // Optional fade-in: scale the whole frame we just rendered down
    // toward black for the first _manualFadeMs ms. Reuses the same
    // "read back what we just wrote, then dim it" trick as the
    // sparkle/confetti/twinkle effects — works uniformly for SOLID/
    // GRADIENT/EFFECT alike without any of them needing to know
    // fade-in exists.
    if (_manualFadeMs > 0 && elapsed < _manualFadeMs) {
      float f = (float)elapsed / (float)_manualFadeMs;
      for (int i = 0; i < LED_COUNT; i++)
        _strip.setPixelColor(i, dimColor(_strip.getPixelColor(i), f));
    }

    applyRangeMask();
  }

  // Optional pixel-range restriction ("leds A-B"/"leds N"): blanks
  // anything outside [_manualRangeStart, _manualRangeEnd] after the
  // normal full-strip render above. Same reasoning as the fade-in
  // pass — a single post-process step means none of the ~25 effect
  // renderers need to know ranges exist.
  void applyRangeMask() {
    if (_manualRangeStart == 0 && _manualRangeEnd >= (uint16_t)(LED_COUNT - 1)) return;
    for (int i = 0; i < LED_COUNT; i++)
      if (i < _manualRangeStart || i > _manualRangeEnd) _strip.setPixelColor(i, LEDColour::Off());
  }

  void renderGradient(const uint32_t* cols, uint8_t count) {
    if (count == 0) { allOff(); return; }
    if (count == 1) { allColor(cols[0]); return; }
    for (int i = 0; i < LED_COUNT; i++) {
      float t     = (LED_COUNT <= 1) ? 0.0f : (float)i / (float)(LED_COUNT - 1);
      float segF  = t * (count - 1);
      int   seg   = (int)segF;
      if (seg >= count - 1) seg = count - 2;
      float localT = segF - seg;
      _strip.setPixelColor(i, lerpColor(cols[seg], cols[seg + 1], localT));
    }
  }

  uint32_t primaryOrDefault() {
    return _manualColourCount > 0 ? _manualColours[0] : LEDColour::White();
  }

  float heartbeatPulse(uint32_t t, uint32_t center, uint32_t width) {
    float d = fabsf((float)t - (float)center);
    if (d > (float)width) return 0.0f;
    return (cosf(d / (float)width * (float)M_PI) + 1.0f) * 0.5f;
  }

  void renderEffect(LedEffect effect, uint32_t elapsedRaw) {
    uint32_t st = (uint32_t)((float)elapsedRaw * _userSpeed);
    switch (effect) {
      case LedEffect::PULSE:         fxPulse(st);         break;
      case LedEffect::FLASH:         fxFlash(st);         break;
      case LedEffect::FADE:          fxFade(st);          break;
      case LedEffect::WIPE:          fxWipe(st);          break;
      case LedEffect::METEOR:        fxMeteor(st);        break;
      case LedEffect::SPARKLE:       fxSparkle(st);       break;
      case LedEffect::CONFETTI:      fxConfetti(st);      break;
      case LedEffect::WAVE:          fxWave(st);          break;
      case LedEffect::THEATRE:       fxTheatre(st);       break;
      case LedEffect::SCANNER:       fxScanner(st);       break;
      case LedEffect::FIRE:          fxFire(st);          break;
      case LedEffect::ICE:           fxIce(st);           break;
      case LedEffect::AURORA:        fxAurora(st);        break;
      case LedEffect::GALAXY:        fxGalaxy(st);        break;
      case LedEffect::RAINBOW:       fxRainbow(st);       break;
      case LedEffect::RAINBOW_CYCLE: fxRainbowCycle(st);  break;
      case LedEffect::RAINBOW_CHASE: fxRainbowChase(st);  break;
      case LedEffect::HEARTBEAT:     fxHeartbeat(st);     break;
      case LedEffect::GLITTER:       fxGlitter(st);       break;
      case LedEffect::LIGHTNING:     fxLightning(st);     break;
      case LedEffect::TWINKLE:       fxTwinkle(st);       break;
      case LedEffect::STROBE:        fxStrobe(st);        break;
      case LedEffect::CYCLE:         fxCycle(st);         break;
      case LedEffect::CHASE:         fxChase(st);         break;
      case LedEffect::ALARM:         fxAlarm(st);         break;
      case LedEffect::REVIEW:        fxReview(st);        break;
      case LedEffect::FOUR:          fxFour(st);          break;
      case LedEffect::SIX:           fxSix(st);           break;
    }
  }

  // Auto-cycles through a curated pool of effects with random
  // colours every few seconds, until "off"/"clear" is sent. Reuses
  // the same _manualEffect / _manualColours state and renderEffect()
  // pipeline as a normal EFFECT command — it just keeps re-rolling
  // them on a timer instead of taking a single fixed value from the
  // parser. Colours are generated locally via wheel() rather than
  // pulled from colours.h's named table, so LEDController stays
  // fully independent of the colour-name database (it only ever
  // deals in packed uint32_t colours).
  void animateParty() {
    uint32_t now = millis();
    if (now >= _partyNextChangeMs) {
      static const LedEffect POOL[] = {
        LedEffect::PULSE,   LedEffect::WIPE,    LedEffect::METEOR,
        LedEffect::SPARKLE, LedEffect::CONFETTI, LedEffect::WAVE,
        LedEffect::THEATRE, LedEffect::SCANNER, LedEffect::RAINBOW,
        LedEffect::RAINBOW_CHASE, LedEffect::STROBE, LedEffect::CYCLE,
        LedEffect::CHASE,   LedEffect::TWINKLE, LedEffect::GLITTER,
        LedEffect::FIRE,    LedEffect::ICE,     LedEffect::AURORA,
        LedEffect::GALAXY,  LedEffect::REVIEW
      };
      const int poolSize = sizeof(POOL) / sizeof(POOL[0]);

      _manualEffect  = POOL[random(poolSize)];
      _manualRainbow = (random(100) < 35);
      uint8_t n = (uint8_t)(1 + random(3)); // 1-3 random colours
      _manualColourCount = n;
      for (int i = 0; i < n; i++) _manualColours[i] = wheel((uint8_t)random(256));

      _partyEffectStartMs = now;
      _partyNextChangeMs  = now + 3000 + random(3000); // new look every 3-6s
    }
    renderEffect(_manualEffect, (uint32_t)(now - _partyEffectStartMs));
  }

  // ── individual effect renderers (st = speed-scaled elapsed ms) ──

  void fxPulse(uint32_t st) {
    const uint32_t period = 1200;
    float phase  = (float)(st % period) / (float)period;
    float bright = (sinf(phase * 2.0f * (float)M_PI - (float)M_PI / 2.0f) + 1.0f) * 0.5f;
    allColor(dimColor(primaryOrDefault(), bright));
  }

  void fxFlash(uint32_t st) {
    const uint32_t period = 500;
    bool on = (st % period) < (period / 2);
    allColor(on ? primaryOrDefault() : LEDColour::Off());
  }

  void fxFade(uint32_t st) {
    const uint32_t period = 3000;
    uint32_t t = st % period;
    float bright = (t < period / 2)
                     ? (float)t / (float)(period / 2)
                     : 1.0f - (float)(t - period / 2) / (float)(period / 2);
    allColor(dimColor(primaryOrDefault(), bright));
  }

  // Fixed total fill/empty duration (not "ms per LED") so this stays
  // a snappy ~2s wipe whether LED_COUNT is 18 or 354 — see the note
  // above fxScanner()/fxChase() for why the same fix applies there.
  void fxWipe(uint32_t st) {
    const uint32_t fillMs = 2000;
    uint32_t t = st % (fillMs * 2);
    bool filling = t < fillMs;
    float frac = filling ? (float)t / (float)fillMs
                          : 1.0f - (float)(t - fillMs) / (float)fillMs;
    int lit = (int)(frac * LED_COUNT);
    for (int i = 0; i < LED_COUNT; i++)
      _strip.setPixelColor(i, i < lit ? primaryOrDefault() : LEDColour::Off());
  }

  // Fixed total traversal time (not "ms per LED") — see fxWipe() note.
  void fxMeteor(uint32_t st) {
    const int trail = 4;
    const uint32_t travelMs = 1500; // time to cross the whole strip
    int span = LED_COUNT + trail;
    float frac = (float)(st % travelMs) / (float)travelMs;
    int pos = (int)(frac * span) - trail;
    for (int i = 0; i < LED_COUNT; i++) {
      int d = pos - i;
      if (d >= 0 && d < trail) {
        float b = 1.0f - (float)d / (float)trail;
        _strip.setPixelColor(i, dimColor(primaryOrDefault(), b));
      } else {
        _strip.setPixelColor(i, LEDColour::Off());
      }
    }
  }

  void fxSparkle(uint32_t st) {
    (void)st;
    for (int i = 0; i < LED_COUNT; i++)
      _strip.setPixelColor(i, dimColor(_strip.getPixelColor(i), 0.80f));
    if (random(100) < 35) {
      int i = random(LED_COUNT);
      _strip.setPixelColor(i, _manualRainbow ? wheel((uint8_t)random(256)) : primaryOrDefault());
    }
  }

  void fxConfetti(uint32_t st) {
    (void)st;
    for (int i = 0; i < LED_COUNT; i++)
      _strip.setPixelColor(i, dimColor(_strip.getPixelColor(i), 0.92f));
    if (random(100) < 25) {
      int i = random(LED_COUNT);
      uint32_t c;
      if (_manualRainbow || _manualColourCount == 0) c = wheel((uint8_t)random(256));
      else c = _manualColours[random(_manualColourCount)];
      _strip.setPixelColor(i, c);
    }
  }

  void fxWave(uint32_t st) {
    for (int i = 0; i < LED_COUNT; i++) {
      float phase = (float)st * 0.006f - i * 0.6f;
      float b = (sinf(phase) + 1.0f) * 0.5f;
      _strip.setPixelColor(i, dimColor(primaryOrDefault(), b));
    }
  }

  void fxTheatre(uint32_t st) {
    const uint32_t stepMs = 150;
    int offset = (int)((st / stepMs) % 3);
    for (int i = 0; i < LED_COUNT; i++)
      _strip.setPixelColor(i, ((i + offset) % 3 == 0) ? primaryOrDefault() : LEDColour::Off());
  }

  // Fixed total round-trip duration (not "ms per LED") — see
  // fxWipe()'s note above; the strip is 20x longer than the
  // original 18-pixel build, so a per-pixel step time would make
  // this take the better part of a minute to sweep once.
  void fxScanner(uint32_t st) {
    const uint32_t sweepMs = 1500; // one full back-and-forth
    int span = (LED_COUNT - 1) * 2;
    if (span <= 0) span = 1;
    float frac = (float)(st % sweepMs) / (float)sweepMs;
    int pos = (int)(frac * span);
    int p = pos < LED_COUNT ? pos : span - pos;
    for (int i = 0; i < LED_COUNT; i++) {
      int d = abs(i - p);
      float b = (d == 0) ? 1.0f : (d == 1 ? 0.35f : 0.0f);
      _strip.setPixelColor(i, dimColor(primaryOrDefault(), b));
    }
  }

  void fxFire(uint32_t st) {
    (void)st;
    for (int i = 0; i < LED_COUNT; i++) {
      int heat = random(140, 256);
      uint8_t r = 255;
      uint8_t g = (uint8_t)constrain(heat - 60, 0, 200);
      uint8_t b = 0;
      _strip.setPixelColor(i, Adafruit_NeoPixel::Color(r, g, b));
    }
  }

  void fxIce(uint32_t st) {
    (void)st;
    for (int i = 0; i < LED_COUNT; i++) {
      int heat = random(140, 256);
      uint8_t b = 255;
      uint8_t g = (uint8_t)constrain(heat - 30, 100, 255);
      uint8_t r = (uint8_t)constrain(heat - 120, 0, 180);
      _strip.setPixelColor(i, Adafruit_NeoPixel::Color(r, g, b));
    }
  }

  void fxAurora(uint32_t st) {
    for (int i = 0; i < LED_COUNT; i++) {
      float phase = (float)st * 0.0007f + i * 0.35f;
      float hueF  = 130.0f + 80.0f * sinf(phase); // green..blue..purple sweep
      uint8_t pos = (uint8_t)((hueF / 360.0f) * 255.0f);
      float b = 0.35f + 0.25f * sinf(phase * 1.3f);
      _strip.setPixelColor(i, dimColor(wheel(pos), b));
    }
  }

  void fxGalaxy(uint32_t st) {
    (void)st;
    for (int i = 0; i < LED_COUNT; i++)
      _strip.setPixelColor(i, dimColor(_strip.getPixelColor(i), 0.90f));
    if (random(100) < 8) {
      int i = random(LED_COUNT);
      _strip.setPixelColor(i, Adafruit_NeoPixel::Color(120, 80, 220));
    }
    if (random(100) < 3) {
      int i = random(LED_COUNT);
      _strip.setPixelColor(i, LEDColour::White());
    }
  }

  void fxRainbow(uint32_t st) {
    uint16_t shift = (uint16_t)((st / 20) % 256);
    for (int i = 0; i < LED_COUNT; i++) {
      uint8_t pos = (uint8_t)(((i * 256 / LED_COUNT) + shift) & 0xFF);
      _strip.setPixelColor(i, wheel(pos));
    }
  }

  void fxRainbowCycle(uint32_t st) {
    uint8_t pos = (uint8_t)((st / 15) & 0xFF);
    allColor(wheel(pos));
  }

  void fxRainbowChase(uint32_t st) {
    const uint32_t stepMs = 100;
    int offset = (int)((st / stepMs) % 3);
    uint8_t huebase = (uint8_t)((st / 30) & 0xFF);
    for (int i = 0; i < LED_COUNT; i++) {
      if ((i + offset) % 3 == 0)
        _strip.setPixelColor(i, wheel((uint8_t)(huebase + i * 10)));
      else
        _strip.setPixelColor(i, LEDColour::Off());
    }
  }

  void fxHeartbeat(uint32_t st) {
    const uint32_t period = 1000;
    uint32_t t = st % period;
    float b1 = heartbeatPulse(t, 80, 60);
    float b2 = heartbeatPulse(t, 220, 80);
    float b  = b1 > b2 ? b1 : b2;
    allColor(dimColor(primaryOrDefault(), b));
  }

  void fxGlitter(uint32_t st) {
    (void)st;
    allColor(primaryOrDefault());
    if (random(100) < 15) {
      int i = random(LED_COUNT);
      _strip.setPixelColor(i, LEDColour::White());
    }
  }

  void fxLightning(uint32_t st) {
    uint32_t slot = st % 2000;
    bool flash = (slot < 40) || (slot > 120 && slot < 150);
    allColor(flash ? LEDColour::White() : LEDColour::Off());
  }

  void fxTwinkle(uint32_t st) {
    (void)st;
    for (int i = 0; i < LED_COUNT; i++)
      _strip.setPixelColor(i, dimColor(_strip.getPixelColor(i), 0.95f));
    if (random(100) < 10) {
      int i = random(LED_COUNT);
      _strip.setPixelColor(i, _manualRainbow ? wheel((uint8_t)random(256)) : primaryOrDefault());
    }
  }

  // ── STROBE: rapid flash cycling through a list of colours ───
  // ("something that flashes different colours") — with no colour
  // list given (or an explicit "rainbow" arg) it cycles the full
  // spectrum instead, so it's a satisfying party strobe out of the box.
  void fxStrobe(uint32_t st) {
    const uint32_t period = 120;
    uint32_t c;
    if (_manualColourCount > 0 && !_manualRainbow) {
      int idx = (int)((st / period) % _manualColourCount);
      c = _manualColours[idx];
    } else {
      uint8_t hue = (uint8_t)(((st / period) * 43) & 0xFF);
      c = wheel(hue);
    }
    allColor(c);
  }

  // ── CYCLE: smooth crossfade through a list of colours ───────
  // Unlike STROBE (hard cuts) this eases from one colour to the
  // next. Falls back to a full-spectrum smooth cycle if no colour
  // list was given.
  void fxCycle(uint32_t st) {
    if (_manualColourCount == 0 || _manualRainbow) { fxRainbowCycle(st); return; }
    const uint32_t period = 1500; // ms per colour
    uint8_t n = _manualColourCount;
    uint32_t t = st % (period * n);
    int idx     = (int)(t / period);
    int nextIdx = (idx + 1) % n;
    float localT = (float)(t % period) / (float)period;
    allColor(lerpColor(_manualColours[idx], _manualColours[nextIdx], localT));
  }

  // ── CHASE: a short lit block runs along the strip; the block's
  // colour steps to the next entry in the list each full lap.
  // Fixed total lap duration (not "ms per LED") — see fxWipe()'s note.
  void fxChase(uint32_t st) {
    const uint32_t lapMs = 1200;
    const int window = 3;
    int totalSpan = LED_COUNT + window;
    uint32_t lap = st / lapMs;
    float frac = (float)(st % lapMs) / (float)lapMs;
    int pos = (int)(frac * totalSpan) - window;
    uint32_t c;
    if (_manualColourCount == 0) {
      c = LEDColour::White();
    } else {
      c = _manualColours[lap % _manualColourCount];
    }
    for (int i = 0; i < LED_COUNT; i++) {
      if (i >= pos && i < pos + window) _strip.setPixelColor(i, c);
      else _strip.setPixelColor(i, LEDColour::Off());
    }
  }

  // ── ALARM: two-colour alternating split-strip "police light" ─
  // flash. Defaults to red/blue if no colours (or just one) given.
  void fxAlarm(uint32_t st) {
    uint32_t colA = _manualColourCount > 0 ? _manualColours[0] : LEDColour::Red();
    uint32_t colB = _manualColourCount > 1 ? _manualColours[1] : Adafruit_NeoPixel::Color(0, 60, 255);
    const uint32_t period = 150;
    bool phase = ((st / period) % 2) == 0;
    int half = LED_COUNT / 2;
    for (int i = 0; i < LED_COUNT; i++) {
      bool leftSide = i < half;
      uint32_t c;
      if (phase) c = leftSide ? colA : LEDColour::Off();
      else       c = leftSide ? LEDColour::Off() : colB;
      _strip.setPixelColor(i, c);
    }
  }

  // ── REVIEW: DRS-style review countdown ───────────────────────
  // An amber bar depletes across the whole strip over ~15s, then
  // flashes red briefly (like a review clock hitting zero) before
  // looping. Optional colour override replaces the amber.
  void fxReview(uint32_t st) {
    const uint32_t period = 15000; // ms to fully deplete
    const uint32_t flash  = 600;   // ms of red flash once expired
    uint32_t t = st % (period + flash);
    uint32_t col = _manualColourCount > 0 ? _manualColours[0] : LEDColour::Amber();
    if (t < period) {
      float remaining = 1.0f - (float)t / (float)period;
      int lit = (int)(remaining * LED_COUNT + 0.5f);
      for (int i = 0; i < LED_COUNT; i++)
        _strip.setPixelColor(i, i < lit ? col : LEDColour::Off());
    } else {
      bool on = (((t - period) / 150) % 2) == 0;
      allColor(on ? LEDColour::Red() : LEDColour::Off());
    }
  }

  // ── FOUR: boundary celebration — white wipe -> green -> fade ──
  // Self-terminating: colour_engine.h sets autoStopMs on the "four"
  // command, and animateManual()'s auto-stop check (see above) drops
  // back to the idle showcase generically once it elapses — no
  // "else { done }" branch needed here.
  void fxFour(uint32_t st) {
    if (st < 800) {
      int lit = (int)(((float)st / 800.0f) * LED_COUNT);
      for (int i = 0; i < LED_COUNT; i++)
        _strip.setPixelColor(i, i < lit ? LEDColour::White() : LEDColour::Off());
    } else if (st < 1400) {
      allColor(Adafruit_NeoPixel::Color(0, 200, 0));
    } else {
      float f = 1.0f - (float)(st - 1400) / 1100.0f;
      allColor(dimColor(Adafruit_NeoPixel::Color(0, 200, 0), f));
    }
  }

  // ── SIX: six celebration — rainbow burst -> sparkle -> fade ───
  void fxSix(uint32_t st) {
    if (st < 1200) {
      fxRainbow(st * 3); // fast-forwarded rainbow sweep
    } else if (st < 2400) {
      fxConfetti(st); // reuses its own random-hue sparkle/decay logic
    } else {
      float f = 1.0f - (float)(st - 2400) / 600.0f;
      for (int i = 0; i < LED_COUNT; i++)
        _strip.setPixelColor(i, dimColor(_strip.getPixelColor(i), f));
    }
  }
};
