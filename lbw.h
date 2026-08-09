#pragma once
/*
 * ============================================================
 *  lbw.h  –  LBW trajectory projection
 *
 *  How it works (DIY approach)
 *  ─────────────────────────────
 *  Full Hawk-Eye uses multiple high-speed cameras to
 *  triangulate the ball in 3D. Our DIY version uses:
 *
 *    Primary: MPU-6050 accelerometer to detect the moment
 *    of pad impact and estimate the ball's deceleration.
 *
 *    Secondary (optional): An ultrasonic sensor (HC-SR04)
 *    or IR distance sensor aimed down the pitch to detect
 *    when the ball passes.
 *
 *    Physics model: once we know bounce point and pad impact
 *    point, we project the trajectory as a straight line
 *    (valid approximation for the last 2 m of travel after
 *    bounce) accounting for gravity drop.
 *
 *  Coordinate system
 *  ──────────────────
 *  Origin (0,0,0): centre of the bowling crease
 *  X: across the pitch (0 = off-stump, 22.86 cm = leg-stump)
 *  Y: down the pitch toward the batter (cm)
 *  Z: height above pitch (cm)
 *
 *  Decision rules (per MCC Laws)
 *  ──────────────────────────────
 *  OUT lbw if:
 *    1. Ball pitched NOT outside leg-stump     (X >= 0)
 *    2. Impact on pad NOT outside off-stump    (X <= 22.86)
 *    3. Projected impact Z between 0–71.1 cm  (hits stumps)
 *    4. Projected impact X between -2 and 25   (stump width)
 *
 *  NOT OUT if:
 *    • Ball pitched outside leg-stump
 *    • Pad impact outside off-stump
 *    • Would miss stumps (passing over or beside)
 *    • Ball hitting bat first (edge detected = not LBW)
 *
 *  Hardware for better LBW (optional upgrades)
 *  ─────────────────────────────────────────────
 *  • HC-SR04 ultrasonic (bounce detection): mount in pitch
 *  • 2× IR beam-break sensors across the pitch (ball crossing)
 *  • ESP32-CAM + OpenCV for 2D trajectory (highest accuracy)
 * ============================================================
 */

#include "config.h"
#include <math.h>

struct Vector3 {
  float x, y, z;
};

enum LBWDecision {
  LBW_NO_EVENT = 0,
  LBW_OUT,
  LBW_NOT_OUT_OUTSIDE_LEG,
  LBW_NOT_OUT_OUTSIDE_OFF,
  LBW_NOT_OUT_MISSING_STUMPS,
  LBW_NOT_OUT_BAT_FIRST
};

struct LBWResult {
  bool        active;
  LBWDecision decision;
  Vector3     bouncePoint;
  Vector3     padImpact;
  Vector3     projectedStumpImpact;
  float       confidence;  // 0–1

  const char* decisionText() const {
    switch (decision) {
      case LBW_OUT:                     return "OUT – LBW";
      case LBW_NOT_OUT_OUTSIDE_LEG:     return "Not Out (pitched outside leg)";
      case LBW_NOT_OUT_OUTSIDE_OFF:     return "Not Out (pad outside off-stump)";
      case LBW_NOT_OUT_MISSING_STUMPS:  return "Not Out (missing stumps)";
      case LBW_NOT_OUT_BAT_FIRST:       return "Not Out (bat first)";
      default:                          return "No event";
    }
  }
};

// ─────────────────────────────────────────────────────────────
class LBWEngine {
public:
  /*
   *  Call this when:
   *  - vibration sensor detects a pad impact
   *  - edgeDetected is FALSE (bat-first check)
   *  - You have an estimated bounce location (from pitch sensor
   *    or manual calibration default)
   *
   *  bounceX: X-position of bounce (0 = off-stump line)
   *  padImpactX: X-position of pad impact (estimated from
   *              vibration sensor position or manual input)
   *  padImpactZ: Z (height) of pad impact
   *  vx, vy, vz: velocity vector at pad impact (estimate
   *              from timing if sensors available, or use defaults)
   */
  LBWResult evaluate(float bounceX,   float bounceY,
                     float padImpactX, float padImpactZ,
                     float vx,        float vy,        float vz,
                     bool  edgeDetected) {
    LBWResult res;
    res.active     = true;
    res.confidence = 0.55f; // base confidence for hardware estimate

    res.bouncePoint       = {bounceX,    bounceY,       0.0f};
    res.padImpact         = {padImpactX, PAD_IMPACT_Y,  padImpactZ};

    // 1. Bat first? → not LBW
    if (edgeDetected) {
      res.decision   = LBW_NOT_OUT_BAT_FIRST;
      res.confidence = 0.90f;
      return res;
    }

    // 2. Pitched outside leg?
    if (bounceX > STUMP_LEG_X + 3.0f) {  // 3 cm margin
      res.decision   = LBW_NOT_OUT_OUTSIDE_LEG;
      res.confidence = 0.80f;
      return res;
    }

    // 3. Pad impact outside off-stump?
    if (padImpactX < STUMP_OFF_X - 3.0f) {
      res.decision   = LBW_NOT_OUT_OUTSIDE_OFF;
      res.confidence = 0.75f;
      return res;
    }

    // 4. Project trajectory to stump line
    Vector3 stumpImpact = projectToStumps(
      res.padImpact, vx, vy, vz
    );
    res.projectedStumpImpact = stumpImpact;

    // 5. Would it hit stumps?
    bool hitsX = (stumpImpact.x >= STUMP_OFF_X - 2.0f) &&
                 (stumpImpact.x <= STUMP_LEG_X + 2.0f);
    bool hitsZ = (stumpImpact.z >= 0.0f) &&
                 (stumpImpact.z <= STUMP_TOP_Z);

    if (!hitsX || !hitsZ) {
      res.decision   = LBW_NOT_OUT_MISSING_STUMPS;
      res.confidence = 0.65f;
      return res;
    }

    res.decision   = LBW_OUT;
    // confidence depends on how centrally it hits
    float xMargin = min(stumpImpact.x - STUMP_OFF_X,
                        STUMP_LEG_X   - stumpImpact.x) / STUMP_LEG_X;
    float zMargin = min(stumpImpact.z,
                        STUMP_TOP_Z - stumpImpact.z) / STUMP_TOP_Z;
    res.confidence = 0.55f + constrain((xMargin + zMargin) * 0.3f, 0.0f, 0.40f);

    printResult(res);
    return res;
  }

  /*
   *  Simplified evaluation when we only have pad impact
   *  (no velocity vector – uses default trajectory angle).
   *  Less accurate but works without extra sensors.
   */
  LBWResult evaluateSimple(bool edgeDetected,
                            bool leftHander = false) {
    // Default estimates for a straight delivery
    float bounceX    = STUMP_MID_X + (leftHander ? -5.0f : 5.0f);
    float padImpactX = STUMP_MID_X;
    float padImpactZ = 40.0f;  // mid-pad height (cm)

    // Default velocity: downward and forward, slight inward tilt
    float vx = leftHander ? 5.0f  : -5.0f;
    float vy = -50.0f;
    float vz = -20.0f;

    return evaluate(bounceX, BOUNCE_Y,
                    padImpactX, padImpactZ,
                    vx, vy, vz,
                    edgeDetected);
  }

private:
  /*
   *  Project from pad impact along velocity vector to Y=0 (stump line)
   *  with gravity correction (g = 9.81 m/s² = 981 cm/s²)
   */
  Vector3 projectToStumps(Vector3 impact,
                           float vx, float vy, float vz) {
    // time to travel from pad to stumps along Y axis
    float dy   = STUMP_Y - impact.y;  // negative (toward stumps)
    if (abs(vy) < 1.0f) vy = -50.0f; // safety: default if no data
    float t    = dy / vy;  // seconds (will be negative → positive time)
    if (t < 0) t = -t;

    float grav = 981.0f; // cm/s²

    Vector3 hit;
    hit.x = impact.x + vx * t;
    hit.y = 0.0f;
    hit.z = impact.z + vz * t - 0.5f * grav * t * t;

    return hit;
  }

  void printResult(const LBWResult& r) {
    Serial.printf("[LBW] %s  Conf:%.0f%%\n",
                  r.decisionText(), r.confidence * 100.0f);
    Serial.printf("      Bounce:(%.1f,%.1f)  Pad:(%.1f,%.1f,%.1f)\n",
                  r.bouncePoint.x, r.bouncePoint.y,
                  r.padImpact.x, r.padImpact.y, r.padImpact.z);
    Serial.printf("      Proj stump impact: X=%.1f Z=%.1f\n",
                  r.projectedStumpImpact.x, r.projectedStumpImpact.z);
  }
};