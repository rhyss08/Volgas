#pragma once
#include <Arduino.h>
#include <Preferences.h>

// Wheelbase settings shared by the steering axis (hub_s3.ino), the force feedback (ffb.h) and
// the ODESC link (wheelbase.h). Volgas sets them over USB (USB_WB_SET); they're kept in flash
// (Preferences namespace "volgas", key "wb").

const float STEERING_DIRECTION = 1;     // -1 if turning right moves the axis left (flips the forces too)
const float TORQUE_CONSTANT = 0.5f;     // Nm/A, the ODESC's torque_constant (an estimate for this motor)
const float MAX_TORQUE_LIMIT_NM = 10;   // the most Volgas may set
const float CURRENT_HEADROOM_A = 1;     // ODESC current limit = max torque / TORQUE_CONSTANT + this

struct WheelSettings {
  uint16_t rangeDeg = 900;          // lock to lock, 90..2520
  uint8_t strength = 100;           // % applied to the game's forces (not the lock)
  uint8_t damping = 0;              // % of a steady damper, always on while the motor is
  uint16_t maxTorqueCNm = 150;      // full-scale torque in 1/100 Nm
  uint8_t enabled = 1;              // forces on/off (off: no force, the motor stays off)
};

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
  return s;
}

inline void set(WheelSettings s, Preferences* prefs) {
  s = clean(s);
  portENTER_CRITICAL(&lock);
  current = s;
  version++;
  portEXIT_CRITICAL(&lock);
  if (prefs) prefs->putBytes("wb", &s, sizeof(s));
}

inline void load(Preferences& prefs) {
  WheelSettings s;
  if (prefs.getBytes("wb", &s, sizeof(s)) == sizeof(s)) set(s, nullptr);
}

inline float maxTorqueNm() { return get().maxTorqueCNm / 100.0f; }
inline float currentLimitA() { return maxTorqueNm() / TORQUE_CONSTANT + CURRENT_HEADROOM_A; }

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
