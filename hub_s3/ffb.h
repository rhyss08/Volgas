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
// (user, 2026-11-30: it first only worked during a game). The motor is only switched on while an
// effect plays or the wheel is near or past the lock, so it is silent otherwise (wantsMotor()).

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
const float FULL = 32767.0f;
const float SPEED_FULL_DEG_S = 360;     // damper/friction metric reaches full scale at 1 turn/s
const float ACCEL_FULL_DEG_S2 = 3600;   // inertia metric full scale
const float FRICTION_RAMP = 0.05f;      // friction builds up over the first 5% of full speed
const float LOCK_FULL_DEG = 5;          // lock force reaches full scale 5 deg past the lock
const float LOCK_DAMPING = 2.0f;        // extra lock force per deg/s moving outwards
const uint32_t IDLE_AFTER_MS = 1000;    // motor off this long after the last effect stopped
const float LOCK_ARM_BEFORE_DEG = 10;   // motor on this close to the lock
const uint32_t LOCK_HOLD_MS = 500;      // and kept on this long after leaving that zone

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
static uint32_t lastPlayingMs = 0;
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
    if (playing) lastPlayingMs = now;
    anyPlaying = playing;
    lastEffects = total;
    lastPlaying = playing;
    xSemaphoreGive(mutex);
  }

  // The lock works whenever forces are on, with or without a game. The motor is switched on a little
  // before it (switching on takes ~60 ms) and stays on briefly after, so it doesn't flicker at the edge.
  static uint32_t nearLockMs = 0;
  static bool beenNearLock = false;
  if (fabsf(posDeg) > half - LOCK_ARM_BEFORE_DEG) {
    nearLockMs = now;
    beenNearLock = true;
  }
  if (fabsf(posDeg) > half) {
    float excess = fabsf(posDeg) - half;
    float outward = posDeg > 0 ? max(velDegS, 0.0f) : max(-velDegS, 0.0f);
    float f = min(FULL, excess / LOCK_FULL_DEG * FULL + outward * LOCK_DAMPING * FULL / SPEED_FULL_DEG_S);
    total += posDeg > 0 ? -f : f;
  }
  bool gameWants = active && !paused && (playing || now - lastPlayingMs < IDLE_AFTER_MS);
  motorWanted = ws.enabled && (gameWants || (beenNearLock && now - nearLockMs < LOCK_HOLD_MS));
  if (!ws.enabled) total = 0;
  if (motorWanted && ws.damping) total -= ws.damping / 100.0f * velDegS / SPEED_FULL_DEG_S * FULL;
  total = constrain(total, -FULL, FULL);
  return total / FULL * ws.maxTorqueCNm / 100.0f;
}

}  // namespace ffb
