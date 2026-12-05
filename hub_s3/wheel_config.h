#pragma once
#include <Arduino.h>
#include <Preferences.h>

// Wheelbase settings shared by the steering axis (hub_s3.ino), the force feedback (ffb.h) and
// the ODESC link (wheelbase.h). Volgas sets them over USB (USB_WB_SET); they're kept in flash
// (Preferences namespace "volgas", key "wb").

const float STEERING_DIRECTION = 1;     // -1 if turning right moves the axis left (flips the forces too)
const float TORQUE_CONSTANT = 0.5f;     // Nm/A, the ODESC's torque_constant (an estimate for this motor)
const float MAX_TORQUE_LIMIT_NM = 15;   // the most Volgas may set (10 until 2026-12-01; user raised it)
const float CURRENT_HEADROOM_A = 1;     // ODESC current limit = output limit / TORQUE_CONSTANT + this

struct WheelSettings {
  uint16_t rangeDeg = 900;          // lock to lock, 90..2520
  uint8_t strength = 100;           // % applied to the game's forces (not the lock)
  uint8_t damping = 0;              // % of a steady damper, always on while the motor is
  uint16_t maxTorqueCNm = 150;      // full-scale torque in 1/100 Nm
  uint8_t enabled = 1;              // forces on/off (off: no force, the motor stays off)
  uint16_t lockCNm = 1000;          // the lock's own strength in 1/100 Nm, whatever the max torque (like Moza's soft limit strength)
  // Feel settings (2026-12-01, after Fanatec/Moza/Simucube/Logitech); 0 = off, all % unless noted (ffb.h).
  uint8_t friction = 0;             // constant resistance (Fanatec NFR, Moza natural friction)
  uint8_t inertia = 0;              // heavier to change direction (Fanatec NIN, Moza natural inertia)
  uint8_t speedDamping = 0;         // more damping the faster the car goes (Moza speed-dependent damping)
  uint8_t smallForceBoost = 0;      // weak game forces stronger relative to strong ones (Fanatec LIN, Moza FFB curve)
  uint8_t smoothing = 0;            // limits how fast the game's force may change (Simucube slew rate limit)
  uint8_t centring = 0;             // centring spring while the game sends no force (Logitech centering spring)
  uint16_t maxSpeedDegS = 0;        // brake the wheel above this speed, 0 = off (Moza/Simucube hands-off protection)
};
const size_t WHEEL_SETTINGS_V1_SIZE = 8;    // stored before lockCNm existed
const size_t WHEEL_SETTINGS_V2_SIZE = 10;   // before the feel settings

namespace cfg {

inline portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
inline WheelSettings current;
inline volatile uint32_t version = 1;     // bumped on every change, so the wheelbase task re-sends the current limit
inline float centreTurns = 0;             // Set Centre; back to 0 whenever the ODESC restarts

inline WheelSettings get() {
  portENTER_CRITICAL(&lock);
  WheelSettings s = current;
  portEXIT_CRITICAL(&lock);
  return s;
}

inline WheelSettings clean(WheelSettings s) {
  s.rangeDeg = constrain(s.rangeDeg, 90, 2520);
  s.strength = min<uint8_t>(s.strength, 100);
  s.damping = min<uint8_t>(s.damping, 100);
  s.maxTorqueCNm = constrain(s.maxTorqueCNm, 10, (uint16_t)(MAX_TORQUE_LIMIT_NM * 100));
  s.enabled = s.enabled ? 1 : 0;
  s.lockCNm = constrain(s.lockCNm, 100, (uint16_t)(MAX_TORQUE_LIMIT_NM * 100));
  for (uint8_t* p : {&s.friction, &s.inertia, &s.speedDamping, &s.smallForceBoost, &s.smoothing, &s.centring})
    *p = min<uint8_t>(*p, 100);
  if (s.maxSpeedDegS) s.maxSpeedDegS = constrain(s.maxSpeedDegS, 180, 3600);
  return s;
}

inline bool saveDue = false;
inline unsigned long changedMs = 0;
const unsigned long SAVE_AFTER_MS = 1000;

// Applies straight away; the flash save waits until the settings have been still for SAVE_AFTER_MS
// (saveWhenIdle). A flash write stalls both cores, and saving on every step of a fast slider drag made
// the hub stop answering and the motor loop miss its deadline (user, 2026-11-30).
inline void set(WheelSettings s, Preferences* prefs) {
  s = clean(s);
  portENTER_CRITICAL(&lock);
  current = s;
  version++;
  portEXIT_CRITICAL(&lock);
  if (prefs) {
    saveDue = true;
    changedMs = millis();
  }
}

inline uint32_t saves = 0;              // diagnostics (hub log)
inline unsigned long lastSaveMs = 0;

inline void saveWhenIdle(Preferences& prefs) {
  if (!saveDue || millis() - changedMs < SAVE_AFTER_MS) return;
  saveDue = false;
  WheelSettings s = get();
  prefs.putBytes("wb", &s, sizeof(s));
  saves++;
  lastSaveMs = millis();
}

inline void load(Preferences& prefs) {
  WheelSettings s;   // defaults for anything an older save doesn't have
  size_t n = prefs.getBytesLength("wb");
  if (n == sizeof(s) || n == WHEEL_SETTINGS_V1_SIZE || n == WHEEL_SETTINGS_V2_SIZE) {
    prefs.getBytes("wb", &s, n);
    set(s, nullptr);
  }
}

inline float maxTorqueNm() { return get().maxTorqueCNm / 100.0f; }
inline float lockTorqueNm() { return get().lockCNm / 100.0f; }

// The car's speed from the dash telemetry Volgas sends through the hub (for speed-dependent damping);
// 0 when none has arrived for CAR_SPEED_STALE_MS.
inline volatile uint16_t carSpeedKph = 0;
inline volatile unsigned long carSpeedMs = 0;
const unsigned long CAR_SPEED_STALE_MS = 1000;
inline float carSpeed() { return millis() - carSpeedMs < CAR_SPEED_STALE_MS ? carSpeedKph : 0; }
// The most the motor may be asked for: the game's forces stay within maxTorqueNm, the lock within lockTorqueNm.
inline float outputLimitNm() { return max(maxTorqueNm(), lockTorqueNm()); }
inline float currentLimitA() { return outputLimitNm() / TORQUE_CONSTANT + CURRENT_HEADROOM_A; }

inline float getCentre() {
  portENTER_CRITICAL(&lock);
  float c = centreTurns;
  portEXIT_CRITICAL(&lock);
  return c;
}

inline void setCentre(float turns) {
  portENTER_CRITICAL(&lock);
  centreTurns = turns;
  portEXIT_CRITICAL(&lock);
}

}  // namespace cfg
