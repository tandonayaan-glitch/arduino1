#pragma once
/*
 * ============================================================
 *  colour_engine.h  –  Serial LED colour command parser
 *
 *  Turns a trimmed line typed into the Serial Monitor into a
 *  LedCommand (defined in leds.h) that the .ino stages across
 *  to the LEDController running inside decisionTask.
 *
 *  This file owns ALL of the colour-system logic: colour-name
 *  lookup, fuzzy-match correction, hex/rgb/hsv/csv parsing,
 *  gradients, effects, families and "random". It does not touch
 *  LEDController or the DRS pattern code at all — it only ever
 *  produces a LedCommand value, so it has zero risk of changing
 *  existing DRS behaviour.
 *
 *  Grammar handled by handleColourCommand()
 *  ───────────────────────────────────────────
 *    off | standby | clear              -> stop manual display
 *    brightness <0-255 or 0-100>        -> global brightness
 *    speed <1-20>                       -> animation speed (5=normal)
 *    random [family]                    -> random colour, optionally
 *                                           from a family (see below)
 *    <effect> [colour]                  -> e.g. "pulse red", "fire"
 *    rainbow cycle | rainbow chase      -> effect variants
 *    <colour>-<colour>[-<colour>]       -> gradient across the strip
 *    rgb R G B | hsv H S V | #RRGGBB |
 *    R,G,B | <any colour name>          -> solid colour (with
 *                                           fuzzy typo-correction)
 *
 *  Architecture note (why this is not a giant if/else chain)
 *  ─────────────────────────────────────────────────────────
 *  All colour resolution funnels through one function,
 *  resolveSingleColour(), which tries (in order): hex -> rgb ->
 *  hsv -> csv -> exact name lookup in colours.h's PROGMEM table
 *  -> colour-family palette -> fuzzy nearest-match. Every other
 *  command form (gradients, effect colour arguments, "random
 *  <family>") is built on top of that single function instead of
 *  duplicating parsing logic. Adding a new named colour means
 *  editing exactly one table (COLOUR_TABLE in colours.h);
 *  everything here already understands it automatically.
 * ============================================================
 */

#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "colours.h"
#include "leds.h"

// ── small string helpers ────────────────────────────────────────

// Splits s on ASCII spaces into up to maxTokens Strings. Returns
// the number of tokens found. Repeated spaces are collapsed.
static int splitTokens(const String& s, String* tokens, int maxTokens) {
  int count = 0;
  int len   = s.length();
  int start = 0;
  while (start < len && count < maxTokens) {
    while (start < len && s[start] == ' ') start++;
    if (start >= len) break;
    int end = start;
    while (end < len && s[end] != ' ') end++;
    tokens[count++] = s.substring(start, end);
    start = end;
  }
  return count;
}

// Splits s on '-' into up to maxParts trimmed, non-empty Strings.
static int splitOnDash(const String& s, String* parts, int maxParts) {
  int count = 0;
  int start = 0;
  int len   = s.length();
  while (count < maxParts) {
    int idx = s.indexOf('-', start);
    String part;
    if (idx < 0) {
      part = s.substring(start);
      part.trim();
      if (part.length() > 0) parts[count++] = part;
      break;
    }
    part = s.substring(start, idx);
    part.trim();
    if (part.length() > 0) parts[count++] = part;
    start = idx + 1;
  }
  return count;
}

// Lowercases + strips everything but letters/digits, so "Hot Pink",
// "hot-pink", "hot_pink" and "hotpink" all normalise identically —
// matching how colours.h stores its (single-word) names.
static void normalizeName(const String& in, char* out, size_t outSize) {
  size_t j = 0;
  for (int i = 0; i < (int)in.length() && j < outSize - 1; i++) {
    char c = in[i];
    if (isalnum((unsigned char)c)) out[j++] = (char)tolower((unsigned char)c);
  }
  out[j] = '\0';
}

static bool looksLikeCsv(const String& s) {
  if (s.indexOf(',') < 0) return false;
  for (int i = 0; i < (int)s.length(); i++) {
    char c = s[i];
    if (!(isdigit((unsigned char)c) || c == ',' || c == ' ' || c == '-')) return false;
  }
  return true;
}

// ── numeric colour format parsers ─────────────────────────────

static bool parseHex(const String& spec, uint32_t& outColour) {
  String h = spec;
  if (h.length() > 0 && h[0] == '#') h = h.substring(1);
  h.trim();
  if (h.length() != 6) return false;
  for (int i = 0; i < 6; i++)
    if (!isxdigit((unsigned char)h[i])) return false;
  long val = strtol(h.c_str(), nullptr, 16);
  outColour = Adafruit_NeoPixel::Color((uint8_t)((val >> 16) & 0xFF),
                                        (uint8_t)((val >> 8) & 0xFF),
                                        (uint8_t)(val & 0xFF));
  return true;
}

static bool parseCsv(const String& spec, uint32_t& outColour) {
  String tokens[3];
  int n = 0, start = 0, len = spec.length();
  for (int i = 0; i <= len && n < 3; i++) {
    if (i == len || spec[i] == ',') {
      String t = spec.substring(start, i);
      t.trim();
      if (t.length() == 0) return false;
      tokens[n++] = t;
      start = i + 1;
    }
  }
  if (n != 3) return false;
  long r = tokens[0].toInt(), g = tokens[1].toInt(), b = tokens[2].toInt();
  if (r < 0 || r > 255 || g < 0 || g > 255 || b < 0 || b > 255) return false;
  outColour = Adafruit_NeoPixel::Color((uint8_t)r, (uint8_t)g, (uint8_t)b);
  return true;
}

static bool parseRgbTriplet(const String& tr, const String& tg, const String& tb, uint32_t& outColour) {
  long r = tr.toInt(), g = tg.toInt(), b = tb.toInt();
  if (r < 0 || r > 255 || g < 0 || g > 255 || b < 0 || b > 255) return false;
  outColour = Adafruit_NeoPixel::Color((uint8_t)r, (uint8_t)g, (uint8_t)b);
  return true;
}

static uint32_t hsvToColor(float h, float s, float v) {
  h = fmodf(h, 360.0f);
  if (h < 0) h += 360.0f;
  s = constrain(s, 0.0f, 100.0f) / 100.0f;
  v = constrain(v, 0.0f, 100.0f) / 100.0f;
  float c = v * s;
  float x = c * (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f));
  float m = v - c;
  float r, g, b;
  if (h < 60)       { r = c; g = x; b = 0; }
  else if (h < 120) { r = x; g = c; b = 0; }
  else if (h < 180) { r = 0; g = c; b = x; }
  else if (h < 240) { r = 0; g = x; b = c; }
  else if (h < 300) { r = x; g = 0; b = c; }
  else              { r = c; g = 0; b = x; }
  return Adafruit_NeoPixel::Color((uint8_t)((r + m) * 255.0f),
                                   (uint8_t)((g + m) * 255.0f),
                                   (uint8_t)((b + m) * 255.0f));
}

// ── named colour lookup (exact + fuzzy) ───────────────────────

static bool findExactColour(const char* norm, uint32_t& outColour) {
  for (size_t i = 0; i < COLOUR_TABLE_SIZE; i++) {
    if (strcmp(norm, COLOUR_TABLE[i].name) == 0) {
      outColour = Adafruit_NeoPixel::Color(COLOUR_TABLE[i].r, COLOUR_TABLE[i].g, COLOUR_TABLE[i].b);
      return true;
    }
  }
  return false;
}

// Iterative Levenshtein edit distance. Buffers sized for the
// longest table entry (23 chars) plus headroom for a typo'd
// user string; inputs longer than that are simply truncated by
// the distance calculation, which is fine for a "closest match"
// heuristic.
static int levenshtein(const char* a, const char* b) {
  int la = (int)strlen(a), lb = (int)strlen(b);
  if (la == 0) return lb;
  if (lb == 0) return la;
  if (lb > 39) lb = 39;
  static int prev[40], cur[40];
  for (int j = 0; j <= lb; j++) prev[j] = j;
  for (int i = 1; i <= la; i++) {
    cur[0] = i;
    for (int j = 1; j <= lb; j++) {
      int cost = (a[i - 1] == b[j - 1]) ? 0 : 1;
      int del  = prev[j] + 1;
      int ins  = cur[j - 1] + 1;
      int sub  = prev[j - 1] + cost;
      int m    = del < ins ? del : ins;
      cur[j]   = m < sub ? m : sub;
    }
    for (int j = 0; j <= lb; j++) prev[j] = cur[j];
  }
  return prev[lb];
}

static bool findFuzzyColour(const char* norm, uint32_t& outColour, String& matchedName) {
  int bestDist = 999, bestIdx = -1;
  for (size_t i = 0; i < COLOUR_TABLE_SIZE; i++) {
    int d = levenshtein(norm, COLOUR_TABLE[i].name);
    if (d < bestDist) { bestDist = d; bestIdx = (int)i; }
  }
  if (bestIdx < 0) return false;
  int len = (int)strlen(norm);
  int threshold = len / 3 + 1; // allow ~33% of the word to be "wrong"
  if (bestDist > threshold) return false;
  outColour   = Adafruit_NeoPixel::Color(COLOUR_TABLE[bestIdx].r, COLOUR_TABLE[bestIdx].g, COLOUR_TABLE[bestIdx].b);
  matchedName = COLOUR_TABLE[bestIdx].name;
  return true;
}

// ── colour families (for "random <family>" and bare "<family>s") ──

struct RGB8 { uint8_t r, g, b; };

static const RGB8 FAM_RED[]      = {{255,0,0},{220,20,60},{178,34,34},{139,0,0},{205,92,92},{250,128,114},{255,36,0},{136,8,8}};
static const RGB8 FAM_GREEN[]    = {{0,128,0},{34,139,34},{50,205,50},{0,100,0},{60,179,113},{107,142,35},{124,187,72},{80,200,120}};
static const RGB8 FAM_BLUE[]     = {{0,0,255},{65,105,225},{30,144,255},{70,130,180},{100,149,237},{0,0,139},{25,25,112},{0,71,171}};
static const RGB8 FAM_PURPLE[]   = {{128,0,128},{138,43,226},{148,0,211},{186,85,211},{147,112,219},{75,0,130},{221,160,221},{102,51,153}};
static const RGB8 FAM_ORANGE[]   = {{255,165,0},{255,140,0},{255,127,80},{255,99,71},{255,69,0},{255,117,24},{204,85,0}};
static const RGB8 FAM_YELLOW[]   = {{255,255,0},{255,215,0},{240,230,140},{255,255,153},{255,218,4},{255,247,0}};
static const RGB8 FAM_WHITE[]    = {{255,255,255},{255,255,240},{245,245,245},{255,250,250},{240,255,240},{250,249,246}};
static const RGB8 FAM_GREY[]     = {{128,128,128},{169,169,169},{192,192,192},{105,105,105},{211,211,211},{79,89,100}};
static const RGB8 FAM_BROWN[]    = {{165,42,42},{139,69,19},{160,82,45},{210,105,30},{92,58,41},{205,133,63}};
static const RGB8 FAM_PASTEL[]   = {{255,209,220},{174,198,255},{202,231,177},{255,241,181},{216,191,255},{178,236,222},{255,218,193}};
static const RGB8 FAM_NEON[]     = {{57,255,20},{255,110,199},{29,249,246},{255,95,31},{207,255,4},{191,0,255}};
static const RGB8 FAM_METALLIC[] = {{184,115,51},{205,127,50},{229,228,226},{183,110,121},{192,192,192},{255,215,0}};
static const RGB8 FAM_WARM[]     = {{255,0,0},{255,165,0},{255,215,0},{255,69,0},{255,105,180},{220,20,60}};
static const RGB8 FAM_COOL[]     = {{0,0,255},{0,255,255},{0,128,0},{75,0,130},{70,130,180},{64,224,208}};

// Matches "norm" against a singular family key, allowing an
// optional trailing 's' (so "red" and "reds" both hit FAM_RED).
static bool familyKeyMatches(const char* norm, const char* singular) {
  size_t ls = strlen(singular);
  if (strncmp(norm, singular, ls) != 0) return false;
  size_t rest = strlen(norm) - ls;
  return rest == 0 || (rest == 1 && norm[ls] == 's');
}

static bool getFamilyPalette(const char* norm, const RGB8** outArr, uint8_t* outCount) {
  struct FamMap { const char* key; const RGB8* arr; uint8_t count; };
  static const FamMap FAM_TABLE[] = {
    {"red",      FAM_RED,      sizeof(FAM_RED)      / sizeof(RGB8)},
    {"green",    FAM_GREEN,    sizeof(FAM_GREEN)    / sizeof(RGB8)},
    {"blue",     FAM_BLUE,     sizeof(FAM_BLUE)     / sizeof(RGB8)},
    {"purple",   FAM_PURPLE,   sizeof(FAM_PURPLE)   / sizeof(RGB8)},
    {"orange",   FAM_ORANGE,   sizeof(FAM_ORANGE)   / sizeof(RGB8)},
    {"yellow",   FAM_YELLOW,   sizeof(FAM_YELLOW)   / sizeof(RGB8)},
    {"white",    FAM_WHITE,    sizeof(FAM_WHITE)    / sizeof(RGB8)},
    {"grey",     FAM_GREY,     sizeof(FAM_GREY)     / sizeof(RGB8)},
    {"gray",     FAM_GREY,     sizeof(FAM_GREY)     / sizeof(RGB8)},
    {"brown",    FAM_BROWN,    sizeof(FAM_BROWN)    / sizeof(RGB8)},
    {"pastel",   FAM_PASTEL,   sizeof(FAM_PASTEL)   / sizeof(RGB8)},
    {"neon",     FAM_NEON,     sizeof(FAM_NEON)     / sizeof(RGB8)},
    {"metallic", FAM_METALLIC, sizeof(FAM_METALLIC) / sizeof(RGB8)},
    {"warm",     FAM_WARM,     sizeof(FAM_WARM)     / sizeof(RGB8)},
    {"cool",     FAM_COOL,     sizeof(FAM_COOL)     / sizeof(RGB8)},
  };
  for (size_t i = 0; i < sizeof(FAM_TABLE) / sizeof(FAM_TABLE[0]); i++) {
    if (familyKeyMatches(norm, FAM_TABLE[i].key)) {
      *outArr   = FAM_TABLE[i].arr;
      *outCount = FAM_TABLE[i].count;
      return true;
    }
  }
  return false;
}

static uint32_t randomFullColour() {
  ColourEntry e = COLOUR_TABLE[random((long)COLOUR_TABLE_SIZE)];
  return Adafruit_NeoPixel::Color(e.r, e.g, e.b);
}

// ── the one function everything else is built on ─────────────
//
// Resolves ANY single colour specification: hex, "rgb R G B",
// "hsv H S V", "R,G,B", an exact/aliased colour name, a colour
// family name (picks a random member), or — as a last resort —
// the closest fuzzy-matched name for a typo. Returns false only
// if nothing at all could be made of the string.
static bool resolveSingleColour(const String& specIn, uint32_t& outColour, bool announce) {
  String s = specIn;
  s.trim();
  s.toLowerCase();
  if (s.length() == 0) return false;

  if (s[0] == '#') return parseHex(s, outColour);

  if (s.startsWith("rgb ")) {
    String t[4];
    if (splitTokens(s, t, 4) == 4) return parseRgbTriplet(t[1], t[2], t[3], outColour);
    return false;
  }

  if (s.startsWith("hsv ")) {
    String t[4];
    if (splitTokens(s, t, 4) == 4) {
      outColour = hsvToColor(t[1].toFloat(), t[2].toFloat(), t[3].toFloat());
      return true;
    }
    return false;
  }

  if (looksLikeCsv(s)) return parseCsv(s, outColour);

  char norm[32];
  normalizeName(s, norm, sizeof(norm));
  if (norm[0] == '\0') return false;

  if (findExactColour(norm, outColour)) return true;

  const RGB8* famArr; uint8_t famCount;
  if (getFamilyPalette(norm, &famArr, &famCount)) {
    RGB8 c = famArr[random(famCount)];
    outColour = Adafruit_NeoPixel::Color(c.r, c.g, c.b);
    return true;
  }

  String matched;
  if (findFuzzyColour(norm, outColour, matched)) {
    if (announce) {
      Serial.print("[LED] '"); Serial.print(specIn);
      Serial.print("' not recognised — using closest match '");
      Serial.print(matched); Serial.println("'.");
    }
    return true;
  }

  return false;
}

// ── effect name table ─────────────────────────────────────────

// NOTE: "four" and "six" are deliberately NOT listed here even
// though they're LedEffect values — they're handled as their own
// dedicated, argument-free, auto-stopping commands earlier in
// handleColourCommandInner() (before this table is ever consulted),
// not via the generic "<effect> [colour]" path. They're referenced
// directly by name in describeCommand() below instead.
static const char* const EFFECT_NAMES[] = {
  "pulse", "flash", "fade", "wipe", "meteor", "sparkle", "confetti",
  "wave", "theatre", "scanner", "fire", "ice", "aurora", "galaxy",
  "rainbow", "heartbeat", "glitter", "lightning", "twinkle",
  "strobe", "cycle", "chase", "alarm", "police", "review"
};
static const LedEffect EFFECT_VALUES[] = {
  LedEffect::PULSE, LedEffect::FLASH, LedEffect::FADE, LedEffect::WIPE,
  LedEffect::METEOR, LedEffect::SPARKLE, LedEffect::CONFETTI, LedEffect::WAVE,
  LedEffect::THEATRE, LedEffect::SCANNER, LedEffect::FIRE, LedEffect::ICE,
  LedEffect::AURORA, LedEffect::GALAXY, LedEffect::RAINBOW,
  LedEffect::HEARTBEAT, LedEffect::GLITTER, LedEffect::LIGHTNING, LedEffect::TWINKLE,
  LedEffect::STROBE, LedEffect::CYCLE, LedEffect::CHASE, LedEffect::ALARM,
  LedEffect::ALARM, // "police" is just a friendlier alias for "alarm"
  LedEffect::REVIEW
};
static const int EFFECT_COUNT = sizeof(EFFECT_NAMES) / sizeof(EFFECT_NAMES[0]);

// Particle/cycling-style effects accept the special colour argument
// "rainbow" (or no colour at all) meaning "random/full-spectrum"
// rather than a single fixed colour.
static bool effectSupportsRainbowArg(LedEffect e) {
  return e == LedEffect::CONFETTI || e == LedEffect::SPARKLE ||
         e == LedEffect::GLITTER  || e == LedEffect::TWINKLE ||
         e == LedEffect::STROBE   || e == LedEffect::CYCLE;
}

// Effects that accept a dash-separated LIST of colours (reusing the
// exact same "a-b-c" syntax as the standalone gradient command) —
// e.g. "strobe red-green-blue", "cycle gold-orange-red",
// "alarm red-blue". Falls back to the effect's own default look
// when no colours (or just one) are given.
static bool effectSupportsColourList(LedEffect e) {
  return e == LedEffect::STROBE || e == LedEffect::CYCLE ||
         e == LedEffect::CHASE  || e == LedEffect::ALARM;
}

// Human-readable one-liner for a LedCommand, used by the "presets"
// command. Deliberately approximate (e.g. a solid colour is shown
// as its hex value, not looked back up in COLOUR_TABLE — several
// names can share identical RGB, so there's no single "correct"
// name to reverse-map to).
static String describeCommand(const LedCommand& c) {
  switch (c.type) {
    case LedCmdType::SOLID: {
      char buf[10];
      snprintf(buf, sizeof(buf), "#%06lX", (unsigned long)(c.colours[0] & 0xFFFFFFUL));
      return String("solid ") + buf;
    }
    case LedCmdType::GRADIENT:
      return String("gradient (") + c.colourCount + " colours)";
    case LedCmdType::EFFECT:
      if (c.effect == LedEffect::FOUR) return "effect: four";
      if (c.effect == LedEffect::SIX)  return "effect: six";
      for (int i = 0; i < EFFECT_COUNT; i++)
        if (EFFECT_VALUES[i] == c.effect) return String("effect: ") + EFFECT_NAMES[i];
      return "effect";
    case LedCmdType::PARTY:
      return "party mode";
    default:
      return "(empty)";
  }
}

// ── help text ──────────────────────────────────────────────────

static void printColourHelp() {
  Serial.println();
  Serial.println(F("=== Colour Commands ==="));
  Serial.println();
  Serial.println(F("Base colours:"));
  Serial.println(F("  red green blue yellow orange purple white black"));
  Serial.println();
  Serial.println(F("Examples:"));
  Serial.println(F("  cyan gold mint coral lavender turquoise"));
  Serial.println(F("  hot pink   forest green   sky blue   deep sky blue"));
  Serial.println();
  Serial.println(F("Custom:"));
  Serial.println(F("  rgb 255 0 0        hsv 180 100 100"));
  Serial.println(F("  #FF0000            255,0,0"));
  Serial.println(F("  red-white          red-yellow-green   (gradients)"));
  Serial.println();
  Serial.println(F("Effects (optionally take a colour):"));
  Serial.println(F("  pulse red   flash gold   fade blue   wipe green"));
  Serial.println(F("  meteor purple   sparkle white   confetti rainbow"));
  Serial.println(F("  wave cyan   theatre red   scanner red   heartbeat pink"));
  Serial.println(F("  glitter silver   lightning white   twinkle gold"));
  Serial.println(F("  fire   ice   aurora   galaxy"));
  Serial.println(F("  rainbow   rainbow cycle   rainbow chase"));
  Serial.println();
  Serial.println(F("Random / families:"));
  Serial.println(F("  random   random blue   random pastel   random neon"));
  Serial.println(F("  reds greens blues purples oranges yellows"));
  Serial.println(F("  whites greys browns pastels neons metallics warm cool"));
  Serial.println();
  Serial.println(F("Multi-colour flashes:"));
  Serial.println(F("  strobe   strobe red-green-blue   cycle gold-orange-red"));
  Serial.println(F("  chase red-white   alarm   alarm red-blue   (aka 'police')"));
  Serial.println(F("  review          -> amber DRS review countdown"));
  Serial.println();
  Serial.println(F("Per-stump / fun modes:"));
  Serial.println(F("  stump 1 red   stump 4 blue   (6 strips, 1-6)"));
  Serial.println(F("  party           -> auto-cycles colours/effects until 'off'"));
  Serial.println();
  Serial.println(F("Presets (RAM only, lost on reboot):"));
  Serial.println(F("  save 1-5        -> remember the current look"));
  Serial.println(F("  load 1-5        -> recall a saved look"));
  Serial.println(F("  presets         -> show what's in each slot"));
  Serial.println();
  Serial.println(F("Finding a colour by name:"));
  Serial.println(F("  find teal       -> lists every colour name containing 'teal'"));
  Serial.println();
  Serial.println(F("Brightness / speed (affect every mode, incl. DRS patterns):"));
  Serial.println(F("  brightness 0 | 25 | 50 | 100 | 255"));
  Serial.println(F("  speed 1-20   (5 = normal)"));
  Serial.println(F("  brighter [amt]   dimmer [amt]   -> nudge brightness (default 25)"));
  Serial.println(F("  faster           slower          -> nudge speed"));
  Serial.println();
  Serial.println(F("off / standby / clear  -> stop manual colour, resume standby"));
  Serial.println(F("(brightness and the current look are remembered across reboot)"));
  Serial.println(F("(idle with no command running shows an auto-cycling showcase)"));
  Serial.println();
  Serial.println(F("Add to any colour/gradient/effect command:"));
  Serial.println(F("  leds 1-59       -> only light pixels 1-59 (1-indexed, of 354)"));
  Serial.println(F("  leds 60         -> only light the first 60 pixels"));
  Serial.println(F("  5s              -> fade in over 5 seconds instead of snapping on"));
  Serial.println(F("  e.g. 'fire leds 60-118 5s'"));
  Serial.println();
  Serial.println(F("Boundary celebrations (self-terminating):"));
  Serial.println(F("  four   six"));
  Serial.println();
  Serial.println(F("Type any recognised colour name."));
  Serial.println(F("Hundreds of colours are supported. Typos are auto-corrected."));
  Serial.println();
}

// ── in-RAM presets ("save 1-5" / "load 1-5") ─────────────────────
//
// Presets remember the last successfully-applied "whole strip"
// look (solid/gradient/effect/party) so it can be recalled with one
// word. Deliberately RAM-only, not written to flash/NVS — these are
// meant as quick scratch slots for a session (e.g. comparing two
// looks back and forth), not permanent configuration, so there's no
// flash-wear concern and nothing to migrate/version.
static LedCommand g_lastColourCmd; // type stays NONE until first use
static LedCommand g_presetSlots[5];
static bool       g_presetUsed[5] = {false, false, false, false, false};

static bool isPresetableType(LedCmdType t) {
  return t == LedCmdType::SOLID || t == LedCmdType::GRADIENT ||
         t == LedCmdType::EFFECT || t == LedCmdType::PARTY;
}

// ── tracked current brightness/speed (for "brighter"/"dimmer"/
// "faster"/"slower", which are relative to whatever's currently
// set) ──────────────────────────────────────────────────────────
// LED_BRIGHTNESS is config.h's compile-time default (pulled in via
// leds.h), so this tracker starts in sync with what LEDController
// actually boots with. light.ino re-syncs it directly if a saved
// brightness is restored from flash at startup (see light.ino).
static uint8_t g_currentBrightness = (uint8_t)LED_BRIGHTNESS;
static uint8_t g_currentSpeed      = 5;

// ── trailing "leds A-B"/"leds N" range and "Ns" fade-in suffixes ──
//
// Lets ANY solid/gradient/effect command optionally target only
// part of the 354-pixel strip and/or ramp on instead of snapping —
// e.g. "red leds 1-59", "fire leds 60-118 5s", "meteor purple 3s".
// Strips these off the END of the command (order-independent, and
// repeatable — you can give both) before the rest of the parser
// ever sees them, so nothing else in this file needs to know they
// exist. rangeStart/rangeEnd are 0-indexed inclusive; leaving them
// at their defaults (0, 0xFFFF) means "whole strip", matching
// LedCommand's own defaults.
static String stripTrailingModifiers(String s, uint16_t& rangeStart, uint16_t& rangeEnd, uint32_t& fadeMs) {
  rangeStart = 0;
  rangeEnd   = 0xFFFF;
  fadeMs     = 0;

  bool changed = true;
  while (changed) {
    changed = false;
    s.trim();
    if (s.length() == 0) break;

    String t[8];
    int n = splitTokens(s, t, 8);
    if (n == 0) break;
    String last = t[n - 1];

    // trailing "Ns" fade-in, e.g. "10s"
    if (last.length() > 1 && last.endsWith("s")) {
      String numPart = last.substring(0, last.length() - 1);
      bool numeric = numPart.length() > 0;
      for (int i = 0; i < (int)numPart.length() && numeric; i++)
        if (!isdigit((unsigned char)numPart[i])) numeric = false;
      if (numeric) {
        fadeMs = (uint32_t)(numPart.toInt() * 1000L);
        s = "";
        for (int i = 0; i < n - 1; i++) { if (s.length()) s += " "; s += t[i]; }
        changed = true;
        continue;
      }
    }

    // trailing "leds A-B" / "leds N"
    if (n >= 2 && t[n - 2] == "leds") {
      String spec = t[n - 1];
      int dash = spec.indexOf('-');
      long a, b;
      if (dash > 0) {
        a = spec.substring(0, dash).toInt();
        b = spec.substring(dash + 1).toInt();
      } else {
        a = 1;
        b = spec.toInt();
      }
      if (a >= 1 && b >= 1) {
        if (a > b) { long tmp = a; a = b; b = tmp; }
        rangeStart = (uint16_t)(a - 1);
        rangeEnd   = (uint16_t)(b - 1);
        s = "";
        for (int i = 0; i < n - 2; i++) { if (s.length()) s += " "; s += t[i]; }
        changed = true;
        continue;
      }
    }
  }
  s.trim();
  return s;
}

// ── main entry point (inner) ──────────────────────────────────────
static bool handleColourCommandInner(const String& rawCmd, LedCommand& outCmd) {
  String lc = rawCmd;
  lc.trim();
  if (lc.length() == 0) return false;
  lc.toLowerCase();

  // Peel off any trailing "leds A-B"/"leds N" and/or "Ns" fade-in
  // suffix before anything else runs. modRange/modFade are applied
  // to outCmd at each SOLID/GRADIENT/EFFECT return point below; every
  // other command (brightness, stump, party, save/load, ...) simply
  // never reads them, so this is a no-op for those.
  uint16_t modRangeStart, modRangeEnd;
  uint32_t modFadeMs;
  lc = stripTrailingModifiers(lc, modRangeStart, modRangeEnd, modFadeMs);
  if (lc.length() == 0) return false;

  if (lc == "off" || lc == "standby" || lc == "clear") {
    outCmd.type = LedCmdType::CLEAR;
    Serial.println("[LED] Manual colour cleared — back to standby.");
    return true;
  }

  if (lc == "party") {
    outCmd.type = LedCmdType::PARTY;
    Serial.println("[LED] Party mode! Auto-cycling colours and effects. Type 'off' to stop.");
    return true;
  }

  // ── four / six: self-terminating boundary celebrations ───────
  // autoStopMs is scaled by the currently-tracked speed multiplier
  // (g_currentSpeed, same one "speed"/"faster"/"slower" adjust) so
  // the auto-stop deadline stays in sync with how fast fxFour/fxSix
  // actually render — see leds.h's renderEffect(), which speed-
  // scales the elapsed time it hands to every effect.
  if (lc == "four") {
    float speedMult = (float)g_currentSpeed / 5.0f;
    outCmd.type        = LedCmdType::EFFECT;
    outCmd.effect      = LedEffect::FOUR;
    outCmd.colourCount = 0;
    outCmd.autoStopMs  = (uint32_t)(2500.0f / speedMult);
    Serial.println("[LED] FOUR!");
    return true;
  }
  if (lc == "six") {
    float speedMult = (float)g_currentSpeed / 5.0f;
    outCmd.type        = LedCmdType::EFFECT;
    outCmd.effect      = LedEffect::SIX;
    outCmd.colourCount = 0;
    outCmd.autoStopMs  = (uint32_t)(3000.0f / speedMult);
    Serial.println("[LED] SIX!!");
    return true;
  }

  // ── find/list <text>: search the colour database ─────────────
  if (lc.startsWith("find") || lc.startsWith("list")) {
    String t[2];
    int n = splitTokens(lc, t, 2);
    if (n < 2) {
      Serial.println("[LED] Usage: find <text>  (searches colour names, e.g. 'find teal')");
      return true;
    }
    char norm[32];
    normalizeName(t[1], norm, sizeof(norm));
    Serial.print("[LED] Colours matching '"); Serial.print(t[1]); Serial.println("':");
    int matches = 0;
    for (size_t i = 0; i < COLOUR_TABLE_SIZE && matches < 40; i++) {
      if (strstr(COLOUR_TABLE[i].name, norm) != nullptr) {
        Serial.print("  "); Serial.println(COLOUR_TABLE[i].name);
        matches++;
      }
    }
    if (matches == 0) Serial.println("  (no matches — try 'find' with a shorter fragment)");
    else if (matches == 40) Serial.println("  ...(more matches not shown)");
    return true;
  }

  // ── presets: show what's saved in slots 1-5 ───────────────────
  if (lc == "presets") {
    Serial.println("[LED] Presets:");
    for (int i = 0; i < 5; i++) {
      Serial.print("  "); Serial.print(i + 1); Serial.print(": ");
      Serial.println(g_presetUsed[i] ? describeCommand(g_presetSlots[i]) : String("(empty)"));
    }
    return true;
  }

  // ── relative brightness/speed nudges ──────────────────────────
  if (lc == "brighter" || lc.startsWith("brighter ")) {
    String t[2]; int n = splitTokens(lc, t, 2);
    int delta = (n >= 2) ? t[1].toInt() : 25;
    g_currentBrightness = (uint8_t)constrain((int)g_currentBrightness + delta, 0, 255);
    outCmd.type       = LedCmdType::BRIGHTNESS;
    outCmd.brightness = g_currentBrightness;
    Serial.print("[LED] Brightness "); Serial.print(g_currentBrightness); Serial.println("/255.");
    return true;
  }
  if (lc == "dimmer" || lc.startsWith("dimmer ")) {
    String t[2]; int n = splitTokens(lc, t, 2);
    int delta = (n >= 2) ? t[1].toInt() : 25;
    g_currentBrightness = (uint8_t)constrain((int)g_currentBrightness - delta, 0, 255);
    outCmd.type       = LedCmdType::BRIGHTNESS;
    outCmd.brightness = g_currentBrightness;
    Serial.print("[LED] Brightness "); Serial.print(g_currentBrightness); Serial.println("/255.");
    return true;
  }
  if (lc == "faster") {
    g_currentSpeed = (uint8_t)constrain((int)g_currentSpeed + 2, 1, 20);
    outCmd.type  = LedCmdType::SPEED;
    outCmd.speed = g_currentSpeed;
    Serial.print("[LED] Speed "); Serial.print(g_currentSpeed); Serial.println(" (5 = normal).");
    return true;
  }
  if (lc == "slower") {
    g_currentSpeed = (uint8_t)constrain((int)g_currentSpeed - 2, 1, 20);
    outCmd.type  = LedCmdType::SPEED;
    outCmd.speed = g_currentSpeed;
    Serial.print("[LED] Speed "); Serial.print(g_currentSpeed); Serial.println(" (5 = normal).");
    return true;
  }

  if (lc.startsWith("stump")) {
    // STUMP_COUNT (leds.h) = LED_COUNT/LEDS_PER_STUMP = 6 addressable
    // segments on the current 6-strip/59-LED rig. Numeric only now —
    // the old off/mid/leg wording only made unambiguous sense for
    // exactly 3 segments.
    String t[4];
    int n = splitTokens(lc, t, 4);
    long idx1 = (n >= 3) ? t[1].toInt() : 0;
    int idx = (idx1 >= 1 && idx1 <= STUMP_COUNT) ? (int)(idx1 - 1) : -1;
    if (idx >= 0) {
      String colourArg = "";
      for (int i = 2; i < n; i++) { if (colourArg.length()) colourArg += " "; colourArg += t[i]; }
      uint32_t c;
      if (resolveSingleColour(colourArg, c, true)) {
        outCmd.type        = LedCmdType::STUMP;
        outCmd.stumpIndex  = (uint8_t)idx;
        outCmd.colours[0]  = c;
        outCmd.colourCount = 1;
        Serial.print("[LED] Stump "); Serial.print(idx + 1);
        Serial.print(" set to "); Serial.println(colourArg);
      } else {
        Serial.print("[LED] Unknown colour '"); Serial.print(colourArg); Serial.println("' for stump command.");
      }
    } else {
      Serial.print("[LED] Usage: stump <1-"); Serial.print(STUMP_COUNT); Serial.println("> <colour>");
    }
    return true;
  }

  if (lc.startsWith("save")) {
    String t[3];
    int n = splitTokens(lc, t, 3);
    long slot = (n >= 2) ? t[1].toInt() : 0;
    if (slot >= 1 && slot <= 5) {
      if (g_lastColourCmd.type == LedCmdType::NONE) {
        Serial.println("[LED] Nothing to save yet — set a colour/effect first.");
      } else {
        g_presetSlots[slot - 1] = g_lastColourCmd;
        g_presetUsed[slot - 1]  = true;
        Serial.print("[LED] Saved current look to preset "); Serial.println(slot);
      }
    } else {
      Serial.println("[LED] Usage: save <1-5>");
    }
    return true; // bookkeeping only — outCmd.type stays NONE, nothing to stage
  }

  if (lc.startsWith("load")) {
    String t[3];
    int n = splitTokens(lc, t, 3);
    long slot = (n >= 2) ? t[1].toInt() : 0;
    if (slot >= 1 && slot <= 5) {
      if (g_presetUsed[slot - 1]) {
        outCmd = g_presetSlots[slot - 1];
        Serial.print("[LED] Loaded preset "); Serial.println(slot);
      } else {
        Serial.print("[LED] Preset "); Serial.print(slot); Serial.println(" is empty.");
      }
    } else {
      Serial.println("[LED] Usage: load <1-5>");
    }
    return true;
  }

  if (lc.startsWith("brightness")) {
    String t[3];
    int n = splitTokens(lc, t, 3);
    if (n >= 2) {
      long v = t[1].toInt();
      uint8_t b = (v > 100) ? (uint8_t)constrain(v, 0, 255)
                             : (uint8_t)constrain((v * 255L) / 100L, 0, 255);
      g_currentBrightness = b;
      outCmd.type       = LedCmdType::BRIGHTNESS;
      outCmd.brightness = b;
      Serial.print("[LED] Brightness set to "); Serial.print(b); Serial.println("/255.");
    } else {
      Serial.println("[LED] Usage: brightness <0-255, or 0-100 for percent>");
    }
    return true;
  }

  if (lc.startsWith("speed")) {
    String t[3];
    int n = splitTokens(lc, t, 3);
    if (n >= 2) {
      long v = t[1].toInt();
      uint8_t sp = (uint8_t)constrain(v, 1, 20);
      g_currentSpeed = sp;
      outCmd.type  = LedCmdType::SPEED;
      outCmd.speed = sp;
      Serial.print("[LED] Animation speed set to "); Serial.print(sp); Serial.println(" (5 = normal).");
    } else {
      Serial.println("[LED] Usage: speed <1-20>  (5 = normal)");
    }
    return true;
  }

  String tokens[8];
  int tokenCount = splitTokens(lc, tokens, 8);
  if (tokenCount == 0) return false;

  // ── random [family] ─────────────────────────────────────────
  if (tokens[0] == "random") {
    uint32_t colour;
    if (tokenCount >= 2) {
      char norm[32];
      normalizeName(tokens[1], norm, sizeof(norm));
      const RGB8* arr; uint8_t cnt;
      if (getFamilyPalette(norm, &arr, &cnt)) {
        RGB8 c = arr[random(cnt)];
        colour = Adafruit_NeoPixel::Color(c.r, c.g, c.b);
        Serial.print("[LED] Random "); Serial.print(tokens[1]); Serial.println(" colour selected.");
      } else if (resolveSingleColour(tokens[1], colour, false)) {
        Serial.print("[LED] '"); Serial.print(tokens[1]);
        Serial.println("' isn't a known family — using it directly.");
      } else {
        colour = randomFullColour();
        Serial.println("[LED] Unknown family — picking a fully random colour instead.");
      }
    } else {
      colour = randomFullColour();
      Serial.println("[LED] Random colour selected.");
    }
    outCmd.type        = LedCmdType::SOLID;
    outCmd.colours[0]  = colour;
    outCmd.colourCount = 1;
    outCmd.rangeStart  = modRangeStart;
    outCmd.rangeEnd    = modRangeEnd;
    outCmd.fadeMs      = modFadeMs;
    return true;
  }

  // ── effects, e.g. "pulse red", "fire", "rainbow chase" ──────
  int      effectIdx  = -1;
  LedEffect effectVal = LedEffect::PULSE;
  int      argStart   = 1;

  if (tokens[0] == "rainbow" && tokenCount >= 2 &&
      (tokens[1] == "cycle" || tokens[1] == "chase")) {
    effectVal = (tokens[1] == "cycle") ? LedEffect::RAINBOW_CYCLE : LedEffect::RAINBOW_CHASE;
    effectIdx = 0; // sentinel: "an effect was found"
    argStart  = 2;
  } else {
    for (int i = 0; i < EFFECT_COUNT; i++) {
      if (tokens[0] == EFFECT_NAMES[i]) { effectIdx = i; effectVal = EFFECT_VALUES[i]; break; }
    }
  }

  if (effectIdx >= 0) {
    String argStr = "";
    for (int i = argStart; i < tokenCount; i++) {
      if (argStr.length() > 0) argStr += " ";
      argStr += tokens[i];
    }

    outCmd.type        = LedCmdType::EFFECT;
    outCmd.effect      = effectVal;
    outCmd.colourCount = 0;
    outCmd.rainbowMode = false;
    outCmd.rangeStart  = modRangeStart;
    outCmd.rangeEnd    = modRangeEnd;
    outCmd.fadeMs      = modFadeMs;

    if (argStr.length() > 0) {
      if (argStr == "rainbow" && effectSupportsRainbowArg(effectVal)) {
        outCmd.rainbowMode = true;
      } else if (effectSupportsColourList(effectVal) && argStr.indexOf('-') >= 0) {
        // Dash-separated colour list, e.g. "strobe red-green-blue".
        // Splits exactly like the standalone gradient command below,
        // just interpreted as a sequence in time rather than space.
        String parts[LED_CMD_MAX_COLOURS];
        int n = splitOnDash(argStr, parts, LED_CMD_MAX_COLOURS);
        uint8_t cnt = 0;
        for (int i = 0; i < n; i++) {
          uint32_t c;
          if (resolveSingleColour(parts[i], c, false)) outCmd.colours[cnt++] = c;
        }
        outCmd.colourCount = cnt;
        if (cnt == 0) {
          Serial.print("[LED] Couldn't parse any colours in '"); Serial.print(argStr);
          Serial.println("' — using the effect's default look.");
        }
      } else {
        uint32_t c;
        if (resolveSingleColour(argStr, c, true)) {
          outCmd.colours[0]  = c;
          outCmd.colourCount = 1;
        } else {
          Serial.print("[LED] Unknown colour '"); Serial.print(argStr);
          Serial.println("' for effect — using white.");
          outCmd.colours[0]  = Adafruit_NeoPixel::Color(255, 255, 255);
          outCmd.colourCount = 1;
        }
      }
    }

    Serial.print("[LED] Effect: "); Serial.println(lc);
    return true;
  }

  // ── gradients, e.g. "red-white", "red-yellow-green" ─────────
  if (lc.indexOf('-') >= 0) {
    String parts[LED_CMD_MAX_COLOURS];
    int n = splitOnDash(lc, parts, LED_CMD_MAX_COLOURS);
    if (n >= 2) {
      uint32_t cols[LED_CMD_MAX_COLOURS];
      uint8_t  cnt = 0;
      bool ok = true;
      for (int i = 0; i < n; i++) {
        uint32_t c;
        if (resolveSingleColour(parts[i], c, false)) cols[cnt++] = c;
        else { ok = false; break; }
      }
      if (ok && cnt >= 2) {
        outCmd.type        = LedCmdType::GRADIENT;
        outCmd.colourCount = cnt;
        for (int i = 0; i < cnt; i++) outCmd.colours[i] = cols[i];
        outCmd.rangeStart  = modRangeStart;
        outCmd.rangeEnd    = modRangeEnd;
        outCmd.fadeMs      = modFadeMs;
        Serial.print("[LED] Gradient set: "); Serial.println(lc);
        return true;
      }
    }
    // fall through — treat the whole string as one (unusual) name
  }

  // ── everything else: a single colour spec ───────────────────
  uint32_t colour;
  if (resolveSingleColour(lc, colour, true)) {
    outCmd.type        = LedCmdType::SOLID;
    outCmd.colours[0]  = colour;
    outCmd.colourCount = 1;
    outCmd.rangeStart  = modRangeStart;
    outCmd.rangeEnd    = modRangeEnd;
    outCmd.fadeMs      = modFadeMs;
    Serial.print("[LED] Colour set: "); Serial.println(lc);
  } else {
    Serial.print("[LED] Unknown colour '"); Serial.print(rawCmd);
    Serial.println("'. Type 'help' for colour commands.");
  }
  return true;
}

// ── main entry point (public) ─────────────────────────────────────
//
// Thin wrapper around handleColourCommandInner() that additionally
// remembers the last successfully-applied "whole strip" look for
// "save"/"load" (see isPresetableType() above). Kept separate from
// the inner function so that logic doesn't have to be duplicated at
// every one of the inner function's several return points.
//
// Returns true if the command belongs to the colour system (and has
// already printed whatever feedback is appropriate — success, usage
// hint, or "unknown colour"). Returns false only for an empty line,
// so the .ino's existing "Unknown command" fallback still fires for
// genuinely unrelated input.
static bool handleColourCommand(const String& rawCmd, LedCommand& outCmd) {
  bool handled = handleColourCommandInner(rawCmd, outCmd);
  if (handled && isPresetableType(outCmd.type)) {
    g_lastColourCmd = outCmd;
  }
  return handled;
}
