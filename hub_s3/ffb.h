#pragma once
#include <Arduino.h>
#include "wheel_config.h"

// ==========================================
//   Force feedback: USB HID PID (2026-11-30)
// ==========================================
// Games create and play effects through Windows' force-feedback driver, which talks to the
// hub's game controller (wheel_hid.h) with the HID PID reports below. Report IDs, field layout
// and the effect maths follow OpenFFBoard (MIT licence, Copyright (c) 2020 Yannick Richter,
// github.com/Ultrawipf/OpenFFBoard: ffb_defs.h, HidFFB.cpp, EffectsCalculator.cpp), written
// again here for one axis.
//
// Forces are in -32767..32767 ("units") until the end, where full scale = the max torque setting.
// The strength setting scales the game's forces (not the lock); the damping setting adds a steady
// damper while the motor is on.
// Positive torque turns the wheel towards positive (right). Conditions (spring, damper,
// friction, inertia) always act on the one axis; constant/periodic/ramp effects use the
// direction from the Set Effect report, and a positive one turns the wheel right (rFactor 2
// showed OpenFFBoard's opposite sign pulling into corners, 2026-11-30).
// The lock (end stop at +- half the steering range) works whenever forces are on, game or not
// (user, 2026-11-30: it first only worked during a game). The motor is on whenever forces are on (wantsMotor()).

namespace ffb {

const uint8_t MAX_EFFECTS = 40;

enum : uint8_t {
  ID_SET_EFFECT = 0x01, ID_ENVELOPE = 0x02, ID_CONDITION = 0x03, ID_PERIODIC = 0x04,
  ID_CONSTANT = 0x05, ID_RAMP = 0x06, ID_EFFECT_OP = 0x0A, ID_BLOCK_FREE = 0x0B,
  ID_DEVICE_CONTROL = 0x0C, ID_DEVICE_GAIN = 0x0D,
  ID_CREATE_EFFECT = 0x11, ID_BLOCK_LOAD = 0x12, ID_POOL = 0x13,
  ID_STATE = 0x02,  // input
};

enum : uint8_t {
  ET_CONSTANT = 1, ET_RAMP, ET_SQUARE, ET_SINE, ET_TRIANGLE, ET_SAW_UP, ET_SAW_DOWN,
  ET_SPRING, ET_DAMPER, ET_INERTIA, ET_FRICTION,
};

const uint16_t INFINITE = 0xFFFF;
// Sign of the game's directional effects (constant, ramp, periodic). +1 made rFactor 2 feel right but Forza
// reversed; the user trusts Forza (rF2 also needed flipping on FFBeast), so -1 (2026-12-01). Conditions
// (spring/damper/friction/inertia) act on position/speed and aren't affected.
const float GAME_FORCE_SIGN = -1;
const float FULL = 32767.0f;
const float SPEED_FULL_DEG_S = 360;     // damper/friction metric reaches full scale at 1 turn/s
const float ACCEL_FULL_DEG_S2 = 3600;   // inertia metric full scale
const float FRICTION_RAMP = 0.05f;      // friction builds up over the first 5% of full speed
// Feel settings: full-scale values at 100 % (forces in units of the max torque).
const uint32_t IDLE_AFTER_MS = 1000;     // the centring spring takes over this long after the game's last effect
const float FEEL_VEL_FILTER_HZ = 30;     // the speed filter's cutoff when the wheel moves fast
const float VEL_FILTER_MIN_HZ = 2;       // ... and when it's (nearly) still
const float VEL_FILTER_BETA = 0.3f;      // Hz added per deg/s: 30 Hz from ~93 deg/s up
const float GAME_FORCE_FILTER_HZ = 120;  // reconstruction filter on the game's force (not the lock)
const float FRICTION_FULL = 0.2f;        // 100 % friction = 20 % of the max torque
const float FRICTION_RAMP_DEG_S = 15;    // friction fades in over this speed (no flip-flop around standstill)
const float INERTIA_GAIN = 0.3f;         // 100 % inertia = 30 % of the max torque per ACCEL_FULL_DEG_S2
const float SPEED_DAMPING_FULL_KPH = 200;   // speed damping reaches its setting at this car speed
const float CENTRING_FULL = 0.5f;        // 100 % centring = 50 % of the max torque at the lock
const float SMOOTHING_FASTEST_NM_S = 500;
const float SMOOTHING_SLOWEST_NM_S = 10;
const float MAX_SPEED_BRAKE_NM_PER_DEGS = 0.02f;   // brake per deg/s above the max wheel speed
// Lock (its strength is the lock strength setting, WheelSettings::lockCNm). At 10 Nm over 5 deg it buzzed hard: the encoder's
// 0.125 deg steps made each flicker a big force step and a huge damping kick. So the stiffness and damping
// are absolute values (those that were fine at ~5 Nm), the full lock force builds further in, and the damping
// uses a filtered speed.
// User (2026-12-01): more aggressive spring-back, without oscillation: stiffer, heavier going in,
// lighter coming back out (some kept, or it bounces across to the other lock).
const float LOCK_NM_PER_DEG = 1.5f;     // spring: 10 Nm is reached ~7 deg past the lock
const float LOCK_DAMPING_OUT_NM_PER_DEGS = 0.05f;   // pushing further past the lock
// The lock pushing the wheel back (user prefers 0.015; 0.03 didn't stop the vibration at the lock).
const float LOCK_DAMPING_IN_NM_PER_DEGS = 0.015f;
// Measured holding the wheel just past the lock (2026-12-01): the angle stepped between encoder counts
// (0.125 deg) and the lock force swung +0.1..-1.7 Nm, nearly all from the damping reacting to that
// stepping as speed (and the in/out split rectified it). Speeds below this don't count for the lock damping.
// 1 kHz capture holding the lock (2026-12-01): the wheel bounced ~0.25 deg at 15-16 Hz, all the force
// wobble from the spring and the damping exactly zero - the bounce's speed (~7-12 deg/s) sat inside the
// 30 deg/s deadband that had been added against encoder-step kicks. So no deadband: slow movements get a
// symmetric damping (symmetric, so speed noise can't be rectified by the in/out split); above this speed
// the in/out split gives the feel (heavy going in, lively coming back).
const float LOCK_SLOW_DEG_S = 40;
// With the slow damping the bounce stayed: 0.25 deg = exactly 2 encoder counts at 19-20 Hz, a resolution limit
// cycle (each count crossed steps the spring force ~0.13 Nm). The spring works from a smoothed position.
const float LOCK_POS_FILTER_HZ = 15;
const float LOCK_DAMPING_SLOW_NM_PER_DEGS = 0.02f;
// The spring builds up progressively over the first degrees past the lock (user, 2026-12-01: "the last 2
// degrees progressively stronger"), reaching LOCK_NM_PER_DEG at LOCK_RAMP_DEG; that's also where the wheel
// is held, so the encoder's count stepping there makes smaller force steps.
const float LOCK_RAMP_DEG = 3;   // 2 was "so much better" but still vibrated a little
const float LOCK_VEL_FILTER_HZ = 30;
const float LOCK_FADE_DEG = 5;          // the game's outward force fades to 0 over this far past the lock

struct Condition {
  int16_t cpOffset = 0, posCoeff = 0, negCoeff = 0;
  uint16_t posSat = 0, negSat = 0, deadBand = 0;
};

struct Effect {
  bool allocated = false, playing = false, envelope = false;
  uint8_t type = 0, gain = 255;
  uint16_t duration = INFINITE, startDelay = 0;
  uint32_t startMs = 0;
  float direction = 1;
  int16_t magnitude = 0, offset = 0, startLevel = 0, endLevel = 0;
  uint16_t phase = 0;
  uint32_t period = 1000;
  uint16_t attackLevel = 0, fadeLevel = 0;
  uint32_t attackTime = 0, fadeTime = 0;
  Condition cond;
  float filtered = 0;
};

static Effect effects[MAX_EFFECTS];
static SemaphoreHandle_t mutex;
static uint8_t deviceGain = 255;
static bool active = false, paused = false;
static uint8_t blockIndex = 0, blockStatus = 1;
static volatile bool stateDirty = true;
static volatile bool motorWanted = false;
static volatile bool anyPlaying = false;
static float accelFiltered = 0, lastVel = 0;

static inline uint16_t u16(const uint8_t* p) { return p[0] | (p[1] << 8); }
static inline int16_t i16(const uint8_t* p) { return (int16_t)u16(p); }
static inline uint32_t u32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

static Effect* byIndex(uint8_t idx) {
  if (idx == 0 || idx > MAX_EFFECTS || !effects[idx - 1].allocated) return nullptr;
  return &effects[idx - 1];
}

// Report lengths without the report ID. TinyUSB normally strips the ID; if a report comes
// one byte longer and starts with its own ID, skip it.
static const uint8_t* strip(uint8_t id, const uint8_t* d, uint16_t& len, uint16_t expected) {
  if (len == expected + 1 && d[0] == id) { len--; return d + 1; }
  return d;
}

inline void begin() { mutex = xSemaphoreCreateMutex(); }

static void handle(uint8_t id, const uint8_t* d, uint16_t len) {
  uint32_t now = millis();
  switch (id) {
    case ID_SET_EFFECT: {
      d = strip(id, d, len, 17);
      if (len < 13) return;
      Effect* e = byIndex(d[0]);
      if (!e) return;
      e->type = d[1];
      uint16_t dur = u16(d + 2);
      e->duration = (dur == 0) ? INFINITE : dur;
      e->startDelay = u16(d + 8);
      e->gain = d[10];
      uint8_t axes = d[12];   // bit 0 = X enabled, bit 1 = direction enable (1-axis layout)
      uint16_t dirX = len >= 15 ? u16(d + 13) : 0;
      if (axes & 0x02) e->direction = sinf(2 * PI * dirX / 36000.0f);
      else e->direction = (axes & 0x01) ? (dirX - 18000.0f) / 18000.0f : 0;
      e->direction *= GAME_FORCE_SIGN;
      if (!active) active = true;
      stateDirty = true;
      break;
    }
    case ID_ENVELOPE: {
      d = strip(id, d, len, 13);
      if (len < 13) return;
      Effect* e = byIndex(d[0]);
      if (!e) return;
      e->attackLevel = u16(d + 1);
      e->fadeLevel = u16(d + 3);
      e->attackTime = u32(d + 5);
      e->fadeTime = u32(d + 9);
      e->envelope = true;
      break;
    }
    case ID_CONDITION: {
      d = strip(id, d, len, 14);
      if (len < 14) return;
      Effect* e = byIndex(d[0]);
      if (!e || (d[1] & 0x3F) != 0) return;   // one axis: only parameter block 0
      e->cond.cpOffset = i16(d + 2);
      e->cond.posCoeff = i16(d + 4);
      e->cond.negCoeff = i16(d + 6);
      e->cond.posSat = u16(d + 8);
      e->cond.negSat = u16(d + 10);
      e->cond.deadBand = u16(d + 12);
      break;
    }
    case ID_PERIODIC: {
      d = strip(id, d, len, 11);
      if (len < 11) return;
      Effect* e = byIndex(d[0]);
      if (!e) return;
      e->magnitude = (int16_t)min<uint16_t>(u16(d + 1), 32767);
      e->offset = i16(d + 3);
      e->phase = u16(d + 5);
      e->period = constrain(u32(d + 7), 1UL, 32767UL);
      break;
    }
    case ID_CONSTANT: {
      d = strip(id, d, len, 3);
      if (len < 3) return;
      Effect* e = byIndex(d[0]);
      if (e) e->magnitude = i16(d + 1);
      break;
    }
    case ID_RAMP: {
      d = strip(id, d, len, 5);
      if (len < 5) return;
      Effect* e = byIndex(d[0]);
      if (!e) return;
      e->startLevel = i16(d + 1);
      e->endLevel = i16(d + 3);
      break;
    }
    case ID_EFFECT_OP: {
      d = strip(id, d, len, 3);
      if (len < 2) return;
      Effect* e = byIndex(d[0]);
      if (!e) return;
      if (d[1] == 3) {
        e->playing = false;
      } else {
        if (d[1] == 2) for (auto& o : effects) o.playing = false;
        e->startMs = now + e->startDelay;
        e->filtered = 0;
        e->playing = true;
      }
      stateDirty = true;
      break;
    }
    case ID_BLOCK_FREE: {
      d = strip(id, d, len, 1);
      if (len < 1) return;
      if (d[0] >= 1 && d[0] <= MAX_EFFECTS) effects[d[0] - 1] = Effect();
      break;
    }
    case ID_DEVICE_CONTROL: {
      d = strip(id, d, len, 1);
      if (len < 1) return;
      uint8_t c = d[0];
      if (c & 0x01) active = true;                                   // enable actuators
      if (c & 0x02) active = false;                                  // disable actuators
      if (c & 0x04) for (auto& o : effects) o.playing = false;       // stop all effects
      if (c & 0x08) { for (auto& o : effects) o = Effect(); paused = false; }  // reset
      if (c & 0x10) paused = true;                                   // pause
      if (c & 0x20) paused = false;                                  // continue
      stateDirty = true;
      break;
    }
    case ID_DEVICE_GAIN: {
      d = strip(id, d, len, 1);
      if (len >= 1) deviceGain = d[0];
      break;
    }
    case ID_CREATE_EFFECT: {
      d = strip(id, d, len, 3);
      if (len < 1) return;
      blockStatus = 2;   // full
      blockIndex = 0;
      for (uint8_t i = 0; i < MAX_EFFECTS; i++) {
        if (!effects[i].allocated) {
          effects[i] = Effect();
          effects[i].allocated = true;
          effects[i].type = d[0];
          blockIndex = i + 1;
          blockStatus = 1;
          break;
        }
      }
      break;
    }
  }
}

// Output reports, and feature SET_REPORTs (Windows may send outputs that way too).
inline void onReport(uint8_t id, const uint8_t* d, uint16_t len) {
  if (!mutex) return;
  xSemaphoreTake(mutex, portMAX_DELAY);
  handle(id, d, len);
  xSemaphoreGive(mutex);
}

// Feature GET_REPORTs. The buffer is filled without the report ID (TinyUSB adds it).
inline uint16_t onGetFeature(uint8_t id, uint8_t* buf, uint16_t len) {
  if (len < 4) return 0;
  if (id == ID_BLOCK_LOAD) {
    uint16_t freeSlots = 0;
    for (auto& e : effects) freeSlots += !e.allocated;
    buf[0] = blockIndex;
    buf[1] = blockStatus;
    buf[2] = freeSlots & 0xFF;
    buf[3] = freeSlots >> 8;
    return 4;
  }
  if (id == ID_POOL) {
    buf[0] = MAX_EFFECTS;   // RAM pool size (in effects, as OpenFFBoard does)
    buf[1] = 0;
    buf[2] = MAX_EFFECTS;   // simultaneous effects
    buf[3] = 0x01;          // device managed pool
    return 4;
  }
  return 0;
}

// PID state input report: paused, actuators enabled, safety switch, actuator power, effect playing.
inline uint8_t stateBits() {
  uint8_t b = 0x08;
  if (paused) b |= 0x01;
  if (active) b |= 0x02;
  if (anyPlaying) b |= 0x10;
  return b;
}

inline bool takeStateDirty() {
  bool d = stateDirty;
  stateDirty = false;
  return d;
}

inline bool wantsMotor() { return motorWanted; }

static volatile uint32_t lastPlayingMs = 0;
// signed: the motor task can stamp lastPlayingMs a hair after this millis() read, which unsigned would turn into ~49 days
inline bool gameIdleFor(uint32_t ms) { return (int32_t)(millis() - lastPlayingMs) >= (int32_t)ms; }

// Every effect cleared, as the game's own PID reset does: used when the hub reconnects its USB (usb_diag.h), so a
// force doesn't stay on while the game can't reach the wheel.
inline void resetEffects() {
  xSemaphoreTake(mutex, portMAX_DELAY);
  for (auto& o : effects) o = Effect();
  paused = false;
  stateDirty = true;
  xSemaphoreGive(mutex);
}

static float envelopeMagnitude(const Effect& e, uint32_t elapsed) {
  if (!e.envelope || e.duration == INFINITE) return e.magnitude;
  float mag = fabsf(e.magnitude);
  if (e.attackTime && elapsed < e.attackTime)
    mag = e.attackLevel + (mag - e.attackLevel) * elapsed / (float)e.attackTime;
  if (e.fadeTime && elapsed > e.duration - e.fadeTime && elapsed <= e.duration)
    mag = e.fadeLevel + (mag - e.fadeLevel) * (e.duration - elapsed) / (float)e.fadeTime;
  return e.magnitude < 0 ? -mag : mag;
}

static float conditionForce(const Condition& c, float metric) {
  if (fabsf(metric - c.cpOffset) <= c.deadBand) return 0;
  float coeff = (metric > c.cpOffset ? c.posCoeff : c.negCoeff) / FULL;
  float m = metric - (c.cpOffset + (metric < c.cpOffset ? -c.deadBand : c.deadBand));
  return constrain(coeff * m, -(float)c.negSat, (float)c.posSat);
}

// Diagnostics for the 1 kHz capture (wheelbase.h): the lock's last spring and damping parts, its filtered speed.
static float dbgSpringNm = 0, dbgDampNm = 0, dbgLockVel = 0;

static float lowpass(float& state, float in, float hz, float dt) {
  float a = 1 - expf(-2 * PI * hz * dt);
  state += a * (in - state);
  return state;
}

// Called by the wheelbase task every cycle. Angles in degrees from centre (positive = right).
// Returns the torque in Nm, positive = towards the right.
inline float computeTorque(float posDeg, float velDegS, float dt) {
  uint32_t now = millis();
  WheelSettings ws = cfg::get();
  float half = ws.rangeDeg / 2.0f;
  float posMetric = constrain(posDeg / half * FULL, -FULL, FULL);
  // Everything speed- or acceleration-based works from a filtered speed: the raw one carries the encoder's
  // 0.125 deg steps, which the damping (at 100 %) turned into ~2 Nm kicks felt as vibration whenever the wheel
  // moved a little (user, 2026-12-01). 30 Hz is far above how fast a wheel is turned.
  // Adaptive (1-euro style) cutoff: a 1 kHz capture (2026-12-01) showed the damping wobbling at the rate the
  // wheel crossed encoder counts (16 Hz at ~2 deg/s) - slower than a fixed 30 Hz filter, so it got through.
  // Slow: heavy smoothing (the speed-based forces are tiny there anyway); fast: up to FEEL_VEL_FILTER_HZ.
  static float filtVel = 0;
  float rawVel = velDegS;
  float cutoff = constrain(VEL_FILTER_MIN_HZ + VEL_FILTER_BETA * fabsf(filtVel), VEL_FILTER_MIN_HZ, FEEL_VEL_FILTER_HZ);
  velDegS = lowpass(filtVel, rawVel, cutoff, dt);
  float speedMetric = velDegS / SPEED_FULL_DEG_S * FULL;
  float accel = dt > 0 ? (velDegS - lastVel) / dt : 0;
  lastVel = velDegS;
  float accelMetric = lowpass(accelFiltered, accel, 15, dt) / ACCEL_FULL_DEG_S2 * FULL;

  static float lastEffects = 0;
  static bool lastPlaying = false;
  float total = lastEffects;   // kept if a report is being stored right now
  bool playing = lastPlaying;
  if (xSemaphoreTake(mutex, pdMS_TO_TICKS(1)) == pdTRUE) {
    total = 0;
    playing = false;
    if (active && !paused) {
      for (auto& e : effects) {
        if (!e.allocated || !e.playing) continue;
        if ((int32_t)(now - e.startMs) < 0) continue;
        uint32_t elapsed = now - e.startMs;
        if (e.duration != INFINITE && elapsed > e.duration) {
          e.playing = false;
          stateDirty = true;
          continue;
        }
        playing = true;
        float f = 0;
        switch (e.type) {
          case ET_CONSTANT:
            f = envelopeMagnitude(e, elapsed) * e.direction;
            break;
          case ET_RAMP: {
            float t = e.duration == INFINITE ? 0 : elapsed / (float)e.duration;
            f = (e.startLevel + (e.endLevel - e.startLevel) * t) * e.direction;
            break;
          }
          case ET_SQUARE: case ET_SINE: case ET_TRIANGLE: case ET_SAW_UP: case ET_SAW_DOWN: {
            float mag = envelopeMagnitude(e, elapsed);
            float x = fmodf(elapsed / (float)e.period + e.phase / 36000.0f, 1.0f);
            float w;
            if (e.type == ET_SQUARE) w = x < 0.5f ? 1 : -1;
            else if (e.type == ET_SINE) w = sinf(2 * PI * x);
            else if (e.type == ET_TRIANGLE) w = x < 0.25f ? 4 * x : (x < 0.75f ? 2 - 4 * x : 4 * x - 4);
            else if (e.type == ET_SAW_UP) w = 2 * x - 1;
            else w = 1 - 2 * x;
            f = (e.offset + w * mag) * e.direction;
            break;
          }
          case ET_SPRING:
            f = -conditionForce(e.cond, posMetric);
            break;
          case ET_DAMPER:
            f = -lowpass(e.filtered, conditionForce(e.cond, speedMetric), 30, dt);
            break;
          case ET_INERTIA:
            f = -lowpass(e.filtered, conditionForce(e.cond, accelMetric), 15, dt);
            break;
          case ET_FRICTION: {
            const Condition& c = e.cond;
            float s = speedMetric;
            float raw = 0;
            if (fabsf(s - c.cpOffset) > c.deadBand) {
              s -= c.cpOffset + (s < c.cpOffset ? -c.deadBand : c.deadBand);
              float ramp = FRICTION_RAMP * FULL;
              float k = fabsf(s) < ramp ? (1 + sinf(PI * (fabsf(s) / ramp - 0.5f))) / 2 : 1;
              raw = (s < 0 ? c.negCoeff : c.posCoeff) * k * (s >= 0 ? 1 : -1);
              if (c.posSat || c.negSat) raw = constrain(raw, -(float)c.negSat, (float)c.posSat);
            }
            f = -lowpass(e.filtered, raw, 50, dt);
            break;
          }
        }
        if (e.type < ET_SPRING) f = f * e.gain / 255;
        total += f;
      }
      total *= deviceGain / 255.0f * ws.strength / 100.0f;
    }
    anyPlaying = playing;
    lastEffects = total;
    lastPlaying = playing;
    xSemaphoreGive(mutex);
  }

  if (playing) lastPlayingMs = now;
  bool gameForces = playing || now - lastPlayingMs < IDLE_AFTER_MS;

  // Small-force boost (on the game's forces only): out = |in|^g with g from 1 (off) down to 0.5.
  if (ws.smallForceBoost && total != 0) {
    float x = min(1.0f, fabsf(total) / FULL);
    float g = 1 - 0.5f * ws.smallForceBoost / 100.0f;
    total = (total > 0 ? 1 : -1) * powf(x, g) * FULL;
  }

  // The motor stays on whenever forces are on: switching it on near the lock was felt as a notch
  // (user, 2026-11-30); the hum while on was made quieter with ODrive's current bandwidth 100.
  motorWanted = ws.enabled;
  if (!ws.enabled) return 0;
  if (motorWanted && ws.damping) total -= ws.damping / 100.0f * velDegS / SPEED_FULL_DEG_S * FULL;

  // Feel settings (wheel_config.h). Friction and speed damping use a filtered speed: the raw one carries the
  // encoder's count stepping, which flipped speed-based forces back and forth at the lock.
  float feelVel = velDegS;   // already filtered (top of computeTorque)
  if (ws.friction) total -= ws.friction / 100.0f * FRICTION_FULL * FULL * tanhf(feelVel / FRICTION_RAMP_DEG_S);
  if (ws.inertia) total -= ws.inertia / 100.0f * INERTIA_GAIN * accelMetric;
  if (ws.speedDamping)
    total -= ws.speedDamping / 100.0f * min(1.0f, cfg::carSpeed() / SPEED_DAMPING_FULL_KPH) * feelVel /
             SPEED_FULL_DEG_S * FULL;
  if (ws.centring && !gameForces) total -= ws.centring / 100.0f * CENTRING_FULL * posMetric;

  // Past the lock: a spring plus damping against any movement, so the wheel comes back out slowly
  // instead of being thrown back across the range (damping only outwards bounced it lock to lock).
  // The lock has its own strength (the lock strength setting, not the max torque), and the game's force
  // pushing further out fades to nothing over LOCK_FADE_DEG, so a game can't push through the lock.
  static float lockVel = 0, lockPos = 0;
  lowpass(lockVel, rawVel, LOCK_VEL_FILTER_HZ, dt);   // the lock was tuned with its own single filter
  lowpass(lockPos, posDeg, LOCK_POS_FILTER_HZ, dt);
  float lockMax = ws.lockCNm / 100.0f;
  float lockNm = 0;
  dbgSpringNm = dbgDampNm = 0;
  dbgLockVel = lockVel;
  if (fabsf(posDeg) > half) {
    float excess = max(0.0f, fabsf(lockPos) - half);   // the spring: from the smoothed position
    // quadratic up to LOCK_RAMP_DEG, then straight on at full stiffness (force and slope both continuous)
    float spring = excess < LOCK_RAMP_DEG ? LOCK_NM_PER_DEG * excess * excess / (2 * LOCK_RAMP_DEG)
                                          : LOCK_NM_PER_DEG * (excess - LOCK_RAMP_DEG / 2);
    spring = min(lockMax, spring);
    // Damping force: symmetric up to LOCK_SLOW_DEG_S, then the in/out split for the speed above it.
    bool goingOut = posDeg > 0 ? lockVel > 0 : lockVel < 0;
    float speed = fabsf(lockVel);
    float slow = min(speed, LOCK_SLOW_DEG_S) * LOCK_DAMPING_SLOW_NM_PER_DEGS;
    float fast = max(0.0f, speed - LOCK_SLOW_DEG_S) * (goingOut ? LOCK_DAMPING_OUT_NM_PER_DEGS : LOCK_DAMPING_IN_NM_PER_DEGS);
    dbgSpringNm = posDeg > 0 ? -spring : spring;
    dbgDampNm = lockVel > 0 ? -(slow + fast) : slow + fast;
    lockNm = constrain(dbgSpringNm + dbgDampNm, -lockMax, lockMax);
    bool outward = posDeg > 0 ? total > 0 : total < 0;
    if (outward) total *= max(0.0f, 1 - excess / LOCK_FADE_DEG);
  }
  float gameNm = constrain(total, -FULL, FULL) / FULL * ws.maxTorqueCNm / 100.0f;
  // Reconstruction: games update their forces 60-400 times a second, in steps; a gentle low-pass rounds the
  // step edges off (like Simucube's reconstruction filter). Kerbs/road texture (~20-60 Hz) pass. Not the lock.
  static float reconNm = 0;
  gameNm = lowpass(reconNm, gameNm, GAME_FORCE_FILTER_HZ, dt);

  // Smoothing: the game's part (not the lock) may change at most this fast; from 500 Nm/s at 1 % to 10 at 100 %.
  static float smoothedNm = 0;
  if (ws.smoothing && dt > 0) {
    float rate = SMOOTHING_FASTEST_NM_S * powf(SMOOTHING_SLOWEST_NM_S / SMOOTHING_FASTEST_NM_S, ws.smoothing / 100.0f);
    smoothedNm += constrain(gameNm - smoothedNm, -rate * dt, rate * dt);
    gameNm = smoothedNm;
  } else {
    smoothedNm = gameNm;
  }

  // Max wheel speed: brake whatever spins faster than it (e.g. let go mid-slide).
  float brakeNm = 0;
  if (ws.maxSpeedDegS && fabsf(velDegS) > ws.maxSpeedDegS)
    brakeNm = (velDegS > 0 ? -1 : 1) * (fabsf(velDegS) - ws.maxSpeedDegS) * MAX_SPEED_BRAKE_NM_PER_DEGS;

  float limit = cfg::outputLimitNm();
  return constrain(gameNm + lockNm + brakeNm, -limit, limit);
}

}  // namespace ffb
