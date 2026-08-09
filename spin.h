#pragma once
/*
 * ============================================================
 *  spin.h  –  Ball spin detection via MPU-6050 IMU
 *
 *  Concept
 *  ────────
 *  The MPU-6050 is mounted INSIDE or ATTACHED to the cricket
 *  ball (or a practice ball cut to fit). Its 3-axis gyroscope
 *  reports angular velocity as the ball spins in flight.
 *
 *  Practical DIY approach
 *  ───────────────────────
 *  Mount MPU-6050 + small ESP32 (or just wire to main ESP32
 *  via long I²C cable) inside a hollowed practice ball.
 *  The ESP32 reads gyro data wirelessly via ESP-NOW or BLE,
 *  OR use a short I²C cable running to the stump area for
 *  a tethered practice session.
 *
 *  Spin type classification
 *  ─────────────────────────
 *  The ball rotates around a primary axis. By comparing
 *  the dominant gyro axis and its sign we can estimate:
 *
 *    Right-hand batsman perspective:
 *    ────────────────────────────────────────────────────
 *    Axis  Sign    Delivery type
 *    ──────────────────────────────────────
 *    Y     +       Off-spin (turns off-to-leg)
 *    Y     –       Leg-spin (turns leg-to-off)
 *    Z     +       Top-spin (dips fast)
 *    Z     –       Back-spin (floats)
 *    X     high    Tilt / swing aid
 *
 *    For left-arm bowler, Y signs are reversed:
 *    Y+  → Left-arm orthodox (turns off-to-leg same as off-spin)
 *    Y–  → Left-arm wrist-spin (chinaman)
 *
 *  RPM calculation
 *  ───────────────
 *  gyro_dps / 360 * 60 = RPM
 *  e.g. 1800 dps → 300 RPM  (moderate off-spinner)
 *  At ±250°/s range: max measurable = 250 dps = ~42 RPM
 *  Switch to ±2000°/s range for real spin (1200-2500 RPM):
 *    gyroScale = 16.4 LSB/(°/s) at ±2000°/s
 *
 *  Hardware note
 *  ─────────────
 *  If IMU is remote (inside ball), use second ESP32 with
 *  ESP-NOW broadcasting. Receiver in main unit posts to
 *  a queue read by sensorTask. See esp_now_receiver.h for
 *  optional wireless extension.
 * ============================================================
 */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "config.h"

enum SpinType {
  SPIN_NONE       = 0,
  SPIN_OFFBREAK   = 1,   // off-spin / left-arm orthodox
  SPIN_LEGBREAK   = 2,   // leg-spin / googly
  SPIN_TOPSPIN    = 3,
  SPIN_BACKSPIN   = 4,
  SPIN_CHINAMAN   = 5,   // left-arm wrist-spin
  SPIN_UNKNOWN    = 6
};

struct SpinData {
  bool      valid;
  SpinType  type;
  float     rpm;
  float     gx, gy, gz;   // raw gyro (°/s)
  const char* typeLabel() const {
    switch (type) {
      case SPIN_OFFBREAK:  return "Off-spin / LA Orthodox";
      case SPIN_LEGBREAK:  return "Leg-spin / Googly";
      case SPIN_TOPSPIN:   return "Top-spin";
      case SPIN_BACKSPIN:  return "Back-spin";
      case SPIN_CHINAMAN:  return "Chinaman (LA wrist)";
      default:             return "Unknown spin";
    }
  }
};

// ─────────────────────────────────────────────────────────────
class SpinDetect {
public:
  void begin() {
    Wire.begin(PIN_MPU_SDA, PIN_MPU_SCL);

    if (!_mpu.begin()) {
      Serial.println("[SPIN] MPU-6050 not found! Check wiring.");
      _available = false;
      return;
    }
    _available = true;

    // Use ±2000°/s gyro range to handle real cricket spin
    _mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
    _mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    _mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);

    Serial.println("[SPIN] MPU-6050 ready (±2000°/s gyro range)");

    // calibrate gyro bias
    calibrateGyro();
  }

  SpinData update() {
    SpinData sd = {false};
    if (!_available) return sd;

    sensors_event_t accel, gyro, temp;
    _mpu.getEvent(&accel, &gyro, &temp);

    // Gyro in rad/s from Adafruit lib → convert to °/s
    float gx = gyro.gyro.x * 57.2958f - _biasX;
    float gy = gyro.gyro.y * 57.2958f - _biasY;
    float gz = gyro.gyro.z * 57.2958f - _biasZ;

    // Apply deadband
    if (abs(gx) < GYRO_NOISE_DPS) gx = 0;
    if (abs(gy) < GYRO_NOISE_DPS) gy = 0;
    if (abs(gz) < GYRO_NOISE_DPS) gz = 0;

    // running average (smoothing)
    _avgGx = _avgGx * 0.85f + gx * 0.15f;
    _avgGy = _avgGy * 0.85f + gy * 0.15f;
    _avgGz = _avgGz * 0.85f + gz * 0.15f;

    float magnitude = sqrt(_avgGx*_avgGx + _avgGy*_avgGy + _avgGz*_avgGz);

    float rpm = magnitude / 360.0f * 60.0f;

    if (rpm < SPIN_RPM_MIN) return sd; // not spinning meaningfully

    sd.valid = true;
    sd.rpm   = rpm;
    sd.gx    = _avgGx;
    sd.gy    = _avgGy;
    sd.gz    = _avgGz;
    sd.type  = classifySpin(_avgGx, _avgGy, _avgGz);

    return sd;
  }

private:
  Adafruit_MPU6050 _mpu;
  bool  _available = false;
  float _biasX = 0, _biasY = 0, _biasZ = 0;
  float _avgGx = 0, _avgGy = 0, _avgGz = 0;

  void calibrateGyro() {
    Serial.println("[SPIN] Calibrating gyro (keep ball still 2s)...");
    delay(500);
    double sx = 0, sy = 0, sz = 0;
    sensors_event_t accel, gyro, temp;
    for (int i = 0; i < 200; i++) {
      _mpu.getEvent(&accel, &gyro, &temp);
      sx += gyro.gyro.x * 57.2958f;
      sy += gyro.gyro.y * 57.2958f;
      sz += gyro.gyro.z * 57.2958f;
      delay(5);
    }
    _biasX = (float)(sx / 200);
    _biasY = (float)(sy / 200);
    _biasZ = (float)(sz / 200);
    Serial.printf("[SPIN] Bias: X=%.2f  Y=%.2f  Z=%.2f\n",
                  _biasX, _biasY, _biasZ);
  }

  SpinType classifySpin(float gx, float gy, float gz) {
    float absX = abs(gx), absY = abs(gy), absZ = abs(gz);

    // determine dominant axis
    if (absY >= absX && absY >= absZ) {
      // Y-axis spin = lateral (off/leg/orthodox/chinaman)
      return (gy > 0) ? SPIN_OFFBREAK : SPIN_LEGBREAK;
    }
    if (absZ >= absX && absZ >= absY) {
      // Z-axis spin = topspin / backspin
      return (gz > 0) ? SPIN_TOPSPIN : SPIN_BACKSPIN;
    }
    // X-axis or mixed – unclear
    return SPIN_UNKNOWN;
  }
};