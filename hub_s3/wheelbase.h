#pragma once
#include <Arduino.h>
#include "driver/twai.h"
#include "wheel_config.h"
#include "ffb.h"
#include "odesc_boot_protocol.h"

// ==========================================
//   Wheelbase link: hub <-> ODESC over CAN
// ==========================================
// The ODESC runs our patched ODrive 0.5.6 (wheelbase_firmware/odrive-0.5.6-uartfix) and is driven
// with ODrive's CANSimple protocol at 1 Mbit/s: hub GPIO4 -> SN65HVD230 CTX, GPIO5 <- CRX,
// CANH/CANL to the ODESC's CAN plug, common GND. There is no serial link.
//
// CANSimple in 0.5.6 can't write most settings, so the ODESC must have these saved once over its
// USB (wheelbase_firmware/odrive-0.5.6-uartfix/setup_can.py): CAN 1 Mbit/s, node 0, position +
// velocity every 1 ms, heartbeat every 10 ms, current-loop bandwidth 400, the over-voltage ramp,
// no torque-mode speed cap and the watchdog. The current limit goes over CAN (Set_Limits).
//
// A task of its own runs this state machine:
//   SEARCHING   wait for the ODESC's heartbeat
//   CALIBRATING encoder offset calibration (the shaft turns about half a turn each way). The
//               encoder is incremental without an index and CAN can't tell whether it's ready, so
//               the hub calibrates whenever it (re)finds the ODESC after losing its heartbeat.
//   RUNNING     1 kHz: take the newest position + velocity and work out the force (ffb.h). The
//               motor is only in closed loop ("armed") while the force feedback wants it, so it is
//               silent otherwise. Every cycle sends Set_Input_Torque (0 while idle): any CANSimple
//               command feeds ODrive's watchdog, which idles the motor after WATCHDOG_S without one.
//   FAULT       the axis left closed loop or reported an error while armed: idle, then back to
//               RUNNING (errors cleared) after a few seconds, at most MAX_RETRIES in a row.
//
// Centre: the encoder counts from 0 at the ODESC's power-up, so the wheel's position then is
// straight ahead until Volgas sets the centre (cfg::centreTurns, reset at each calibration).

namespace wb {

enum State : uint8_t { SEARCHING, CALIBRATING, RUNNING, FAULT };

struct Status {
  State state = SEARCHING;
  bool armed = false;
  float pos = 0;          // turns from centre
  float rawPos = 0;       // turns from the ODESC's power-up position
  float vel = 0;          // turns/s
  float torque = 0;       // Nm last sent
  long boardErr = 0, axisErr = 0, motorErr = 0, encoderErr = 0, controllerErr = 0;   // boardErr: not on CAN
  uint32_t cycles = 0, failedReads = 0;
  float currentLimit = 0, iqSetpoint = 0, iqMeasured = 0, vbus = 0;   // read once a second while the motor is on
  uint16_t odescFw = 0;                   // our ODESC firmware's version (major << 8 | minor), 0 = not reported
  float fetTemp = NAN, motorTemp = NAN;   // degC, once a second while running; NaN = unknown (older ODESC firmware
                                          // without our Get_Temperature 0x1E, or no motor thermistor fitted)
  uint32_t canFrames = 0, canBusOffs = 0;
  // Worst cases since the last takeDiag() (hub log, every 2 s): longest run of cycles without a new position,
  // torque frames that couldn't be queued, longest gap between cycles.
  uint32_t maxStaleRun = 0, torqueTxFails = 0, maxCycleGapUs = 0;
};

const gpio_num_t CAN_TX_PIN = GPIO_NUM_4;
const gpio_num_t CAN_RX_PIN = GPIO_NUM_5;
const uint32_t NODE = 0;
const TickType_t PERIOD = pdMS_TO_TICKS(1);   // 1 kHz
const uint32_t POS_LOST_US = 50000;
const uint32_t HEARTBEAT_LOST_US = 200000;
const int MAX_RETRIES = 3;
const float VEL_LIMIT = 8.0f;                 // turns/s, sent with the current limit (Set_Limits takes both)
const unsigned long LIMIT_LOWER_DELAY_MS = 300;

enum : uint32_t {
  CAN_HEARTBEAT = 0x01, CAN_GET_MOTOR_ERROR = 0x03, CAN_GET_ENCODER_ERROR = 0x04, CAN_SET_STATE = 0x07,
  CAN_ENCODER_ESTIMATES = 0x09, CAN_SET_INPUT_TORQUE = 0x0E, CAN_SET_LIMITS = 0x0F, CAN_GET_IQ = 0x14,
  CAN_GET_VBUS = 0x17, CAN_CLEAR_ERRORS = 0x18, CAN_GET_CONTROLLER_ERROR = 0x1D,
  CAN_GET_TEMPERATURE = 0x1E,   // ours: odesc_bootloader ODrive patch (can_simple.cpp), float FET, float motor degC
  CAN_GET_VERSION = 0x1F,       // ours: uint16 ODESC firmware version
};
enum : uint8_t { AXIS_IDLE = 1, AXIS_ENCODER_OFFSET_CALIBRATION = 7, AXIS_CLOSED_LOOP = 8 };

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static Status st;

static bool canUp = false;
static float rxPos = 0, rxVel = 0;
static uint32_t rxPosUs = 0, rxBeatUs = 0, rxAxisErr = 0, rxPosCount = 0;
static uint8_t rxAxisState = 0;

static void canBegin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 32;
  g.tx_queue_len = 8;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  canUp = twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
  Serial.printf("wheelbase: CAN %s\n", canUp ? "started" : "failed to start");
}

// Reads every waiting frame; restarts the controller after a bus-off.
static void canPoll() {
  if (!canUp) return;
  twai_status_info_t info;
  if (twai_get_status_info(&info) == ESP_OK) {
    if (info.state == TWAI_STATE_BUS_OFF) {
      twai_initiate_recovery();
      portENTER_CRITICAL(&lock);
      st.canBusOffs++;
      portEXIT_CRITICAL(&lock);
      return;
    }
    if (info.state == TWAI_STATE_STOPPED) { twai_start(); return; }
  }
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (m.extd || m.rtr || (m.identifier >> 5) != NODE) continue;
    uint32_t cmd = m.identifier & 0x1F;
    float a, b;
    uint32_t e;
    memcpy(&a, m.data, 4);
    memcpy(&b, m.data + 4, 4);
    memcpy(&e, m.data, 4);
    portENTER_CRITICAL(&lock);
    st.canFrames++;
    switch (cmd) {
      case CAN_ENCODER_ESTIMATES: rxPos = a; rxVel = b; rxPosUs = micros(); rxPosCount++; break;
      case CAN_HEARTBEAT: rxAxisErr = e; rxAxisState = m.data[4]; rxBeatUs = micros(); break;
      case CAN_GET_MOTOR_ERROR: st.motorErr = e; break;   // 64-bit; the low word holds every 0.5.6 bit
      case CAN_GET_ENCODER_ERROR: st.encoderErr = e; break;
      case CAN_GET_CONTROLLER_ERROR: st.controllerErr = e; break;
      case CAN_GET_IQ: st.iqSetpoint = a; st.iqMeasured = b; break;
      case CAN_GET_VBUS: st.vbus = a; break;
      case CAN_GET_TEMPERATURE: st.fetTemp = a; st.motorTemp = b; break;
      case CAN_GET_VERSION: st.odescFw = m.data[0] | (m.data[1] << 8); break;
    }
    portEXIT_CRITICAL(&lock);
  }
}

static bool canSend(uint32_t cmd, const void* data = nullptr, uint8_t len = 0) {
  if (!canUp) return false;
  twai_message_t m = {};
  m.identifier = (NODE << 5) | cmd;
  m.data_length_code = len;
  if (len) memcpy(m.data, data, len);
  return twai_transmit(&m, 0) == ESP_OK;
}

static void sendTorque(float nm) {
  if (!canSend(CAN_SET_INPUT_TORQUE, &nm, 4)) {
    portENTER_CRITICAL(&lock);
    st.torqueTxFails++;
    portEXIT_CRITICAL(&lock);
  }
}

static void requestState(uint8_t s) {
  int32_t v = s;
  canSend(CAN_SET_STATE, &v, 4);
}

// The current limit follows Volgas's max torque. Set_Limits also writes vel_limit.
static void sendLimits() {
  float v[2] = {VEL_LIMIT, cfg::currentLimitA()};
  canSend(CAN_SET_LIMITS, v, 8);
  portENTER_CRITICAL(&lock);
  st.currentLimit = v[1];
  portEXIT_CRITICAL(&lock);
  Serial.printf("wheelbase: current limit %.1f A\n", v[1]);
}

// ODrive's clear_errors(): also re-arms the brake resistor, which any board-level error disarms.
static void clearErrors() { canSend(CAN_CLEAR_ERRORS); }

static bool fresh(uint32_t sinceUs, uint32_t maxAgeUs) { return micros() - sinceUs < maxAgeUs; }

// Waits up to timeoutMs (still reading frames) for the heartbeat to report the state.
static bool waitForState(uint8_t s, unsigned long timeoutMs) {
  unsigned long t0 = millis();
  uint32_t since = micros();
  while (millis() - t0 < timeoutMs) {
    sendTorque(0);
    vTaskDelay(1);
    canPoll();
    if (rxBeatUs - since < 0x80000000u && rxAxisState == s) return true;
  }
  return false;
}

static void readErrors() {
  canSend(CAN_GET_MOTOR_ERROR);
  canSend(CAN_GET_ENCODER_ERROR);
  canSend(CAN_GET_CONTROLLER_ERROR);
  canSend(CAN_GET_VBUS);
  for (int i = 0; i < 20; i++) { vTaskDelay(1); canPoll(); }
  portENTER_CRITICAL(&lock);
  st.axisErr = rxAxisErr;
  Status s = st;
  portEXIT_CRITICAL(&lock);
  Serial.printf("wheelbase errors: axis %ld motor %ld encoder %ld controller %ld  vbus %.2f V\n",
                s.axisErr, s.motorErr, s.encoderErr, s.controllerErr, s.vbus);
}

static void setState(State s, bool armed = false) {
  portENTER_CRITICAL(&lock);
  st.state = s;
  st.armed = armed;
  portEXIT_CRITICAL(&lock);
  static const char* names[] = {"searching", "calibrating", "running", "fault"};
  Serial.printf("wheelbase: %s%s\n", names[s], armed ? " (motor on)" : "");
}

static void goIdle() {
  sendTorque(0);
  requestState(AXIS_IDLE);
}

static bool startClosedLoop() {
  clearErrors();
  sendTorque(0);
  requestState(AXIS_CLOSED_LOOP);
  return waitForState(AXIS_CLOSED_LOOP, 100) && rxAxisErr == 0;
}

static volatile bool paused = false;   // an ODESC update owns the CAN bus

// 1 kHz capture of the force loop for diagnosis (2026-12-01, lock vibration): USB_CAPTURE_START arms it,
// the next CAPTURE_N RUNNING cycles are recorded, USB_CAPTURE_GET reads them out.
struct CaptureSample {
  float posDeg, velDegS, lockVelDegS, springNm, dampNm, torqueNm;
  uint8_t fresh;   // a new position frame arrived this cycle
} __attribute__((packed));
const int CAPTURE_N = 1000;
static CaptureSample capture[CAPTURE_N];
static volatile int captureIndex = CAPTURE_N;   // CAPTURE_N = idle/finished

inline void startCapture() { captureIndex = 0; }
inline bool captureDone() { return captureIndex >= CAPTURE_N; }

static void task(void*) {
  canBegin();
  int retries = 0;
  unsigned long calStartMs = 0, calRequestMs = 0, faultMs = 0, runningSinceMs = 0, clearedMs = 0;
  bool calSawRunning = false;
  bool calibrated = false;   // since the ODESC was (re)found
  uint32_t lastUs = 0, lastPosCount = 0, sentVersion = 0;
  unsigned long lowerLimitAtMs = 0;   // a lower current limit waits until the current has had time to fall
  TickType_t wake = xTaskGetTickCount();

  auto fault = [&]() {
    goIdle();
    readErrors();
    setState(FAULT);
    faultMs = millis();
  };
  auto run = [&]() {
    goIdle();
    sendLimits();
    sentVersion = cfg::version;
    setState(RUNNING);
    runningSinceMs = millis();
    lastUs = micros();
    lastPosCount = rxPosCount;
    wake = xTaskGetTickCount();
  };
  auto lost = [&]() { return !fresh(rxBeatUs, HEARTBEAT_LOST_US); };
  auto calibrate = [&]() {
    goIdle();
    clearErrors();
    cfg::setCentre(0);   // treat it as a fresh power-up: the encoder counts from where the wheel is now
    calStartMs = millis();
    calRequestMs = 0;    // CALIBRATING sends the request
    calSawRunning = false;
    setState(CALIBRATING);
  };

  for (;;) {
    if (paused) {
      if (st.state != SEARCHING) setState(SEARCHING);   // the ODESC restarts: find + calibrate it again after
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    canPoll();
    switch (st.state) {
      case SEARCHING: {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (lost() || !fresh(rxPosUs, POS_LOST_US)) break;
        Serial.println("wheelbase: ODESC found on CAN");
        retries = 0;
        calibrated = false;
        calibrate();
        break;
      }
      case CALIBRATING: {
        vTaskDelay(pdMS_TO_TICKS(10));
        sendTorque(0);   // feeds the watchdog
        if (lost()) { setState(SEARCHING); break; }
        if (rxAxisState == AXIS_ENCODER_OFFSET_CALIBRATION) calSawRunning = true;
        if (calSawRunning && rxAxisState == AXIS_IDLE) {
          if (rxAxisErr == 0) {
            calibrated = true;
            run();
          } else {
            fault();
          }
        } else if (!calSawRunning && millis() - calStartMs > 10000) {
          fault();
        } else if (!calSawRunning && millis() - calRequestMs > 500) {
          // A freshly started ODESC may ignore the first request (its watchdog tripped while nobody
          // fed it during boot): clear the errors and ask again.
          clearErrors();
          sendTorque(0);
          requestState(AXIS_ENCODER_OFFSET_CALIBRATION);
          calRequestMs = millis();
        } else if (millis() - calStartMs > 30000) {
          fault();
        }
        break;
      }
      case RUNNING: {
        vTaskDelayUntil(&wake, PERIOD);
        canPoll();
        if (lost() || !fresh(rxPosUs, POS_LOST_US)) {
          Serial.println("wheelbase: ODESC lost on CAN");
          goIdle();
          setState(SEARCHING);
          break;
        }
        bool freshPos = rxPosCount != lastPosCount;
        static uint32_t staleRun = 0, lastCycleUs = 0;
        staleRun = freshPos ? 0 : staleRun + 1;
        uint32_t cycleUs = micros();
        portENTER_CRITICAL(&lock);
        if (!freshPos) st.failedReads++;
        if (staleRun > st.maxStaleRun) st.maxStaleRun = staleRun;
        if (lastCycleUs && cycleUs - lastCycleUs > st.maxCycleGapUs) st.maxCycleGapUs = cycleUs - lastCycleUs;
        portEXIT_CRITICAL(&lock);
        lastCycleUs = cycleUs;
        lastPosCount = rxPosCount;
        if (cfg::version != sentVersion) {
          sentVersion = cfg::version;
          // Raising: at once. Lowering: the torque clamp (ffb.h) drops now, ODrive's current limit only after
          // LIMIT_LOWER_DELAY_MS - lowering it while ~20 A flowed (lock 10 -> 1 Nm while pushing past the lock)
          // tripped CURRENT_LIMIT_VIOLATION, as the current loop (bandwidth 100) can't fall that fast.
          if (cfg::currentLimitA() >= st.currentLimit) {
            sendLimits();
            lowerLimitAtMs = 0;
          } else {
            lowerLimitAtMs = millis() + LIMIT_LOWER_DELAY_MS;
          }
        }
        if (lowerLimitAtMs && (long)(millis() - lowerLimitAtMs) >= 0) {
          lowerLimitAtMs = 0;
          sendLimits();
        }
        float rawPos = rxPos, vel = rxVel;
        float pos = rawPos - cfg::getCentre();
        uint32_t nowUs = micros();
        float dt = (nowUs - lastUs) / 1e6f;
        lastUs = nowUs;
        float t = STEERING_DIRECTION *
                  ffb::computeTorque(STEERING_DIRECTION * pos * 360, STEERING_DIRECTION * vel * 360, dt);
        float limit = cfg::outputLimitNm();   // the game's part is already within the max torque (ffb.h)
        t = constrain(t, -limit, limit);

        bool armed = st.armed;
        bool want = ffb::wantsMotor();
        if (want && !armed) {
          if (!startClosedLoop()) { fault(); break; }
          setState(RUNNING, true);
          armed = true;
          wake = xTaskGetTickCount();
        } else if (!want && armed) {
          goIdle();
          setState(RUNNING, false);
          armed = false;
        }
        if (!armed) t = 0;
        sendTorque(t);   // every cycle, armed or not: keeps the watchdog fed
        if (captureIndex < CAPTURE_N) {
          capture[captureIndex] = {STEERING_DIRECTION * pos * 360, STEERING_DIRECTION * vel * 360, ffb::dbgLockVel,
                                   ffb::dbgSpringNm, ffb::dbgDampNm, t, (uint8_t)freshPos};
          captureIndex = captureIndex + 1;
        }

        if (armed && (rxAxisState != AXIS_CLOSED_LOOP || rxAxisErr != 0)) { fault(); break; }
        if (!armed && rxAxisErr != 0 && millis() - clearedMs > 1000) {
          clearErrors();   // e.g. the watchdog tripping while the hub wasn't running
          clearedMs = millis();
        }

        portENTER_CRITICAL(&lock);
        st.pos = pos; st.rawPos = rawPos; st.vel = vel; st.torque = t; st.cycles++;
        uint32_t cycles = st.cycles;
        portEXIT_CRITICAL(&lock);
        if (armed && cycles % 1000 == 500) {
          canSend(CAN_GET_IQ);
          canSend(CAN_GET_VBUS);
        }
        if (cycles % 1000 == 750) {
          canSend(CAN_GET_TEMPERATURE);
          canSend(CAN_GET_VERSION);
        }
        if (millis() - runningSinceMs > 60000) retries = 0;
        break;
      }
      case FAULT: {
        vTaskDelay(pdMS_TO_TICKS(10));
        sendTorque(0);
        if (lost()) { setState(SEARCHING); break; }
        if (millis() - faultMs < 3000 || retries >= MAX_RETRIES) break;
        retries++;
        clearErrors();
        if (calibrated) run();
        else calibrate();   // never drive an uncalibrated motor
        break;
      }
    }
    if (st.state != RUNNING) wake = xTaskGetTickCount();
  }
}

inline void begin() {
  xTaskCreatePinnedToCore(task, "wheelbase", 4096, nullptr, 2, nullptr, 1);
}

// ==========================================
//   ODESC firmware update through the bootloader (odesc_bootloader/)
// ==========================================
// Called from the hub's USB handler (loop task) while the wheelbase task is paused, so this owns
// the CAN bus. Each call blocks until the bootloader answers. Status: the bootloader's BL_* codes,
// or UPD_NO_BOOTLOADER / UPD_NO_ANSWER.
namespace upd {

const uint8_t UPD_NO_BOOTLOADER = 0x80;
const uint8_t UPD_NO_ANSWER = 0x81;
static uint32_t imageCrc = 0;

static uint32_t stm32Crc(const uint8_t* p, uint32_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (uint32_t i = 0; i + 4 <= len; i += 4) {
    crc ^= (uint32_t)p[i] | ((uint32_t)p[i + 1] << 8) | ((uint32_t)p[i + 2] << 16) | ((uint32_t)p[i + 3] << 24);
    for (int b = 0; b < 32; b++) crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04C11DB7u : crc << 1;
  }
  return crc;
}

static bool send(uint32_t id, const uint8_t* d, uint8_t len) {
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = len;
  memcpy(m.data, d, len);
  return twai_transmit(&m, pdMS_TO_TICKS(20)) == ESP_OK;
}

static void cmd(uint8_t c, uint32_t arg = 0, uint8_t len = 1) {
  uint8_t d[8] = {c};
  memcpy(d + 1, &arg, 4);
  send(BL_ID_HOST, d, len);
}

// Waits for a frame from the bootloader whose first byte is `type` (and, for an ACK, about `forCmd`).
static bool waitFor(uint8_t type, uint8_t forCmd, uint8_t* out, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  twai_message_t m;
  while (millis() - t0 < timeoutMs) {
    if (twai_receive(&m, pdMS_TO_TICKS(5)) != ESP_OK) continue;
    if (m.extd || m.identifier != BL_ID_BOOT || m.data_length_code < 8 || m.data[0] != type) continue;
    if (type == BL_ACK && m.data[1] != forCmd) continue;
    memcpy(out, m.data, 8);
    return true;
  }
  return false;
}

static uint8_t ackStatus(uint8_t forCmd, uint32_t timeoutMs, uint32_t* value = nullptr) {
  uint8_t d[8];
  if (!waitFor(BL_ACK, forCmd, d, timeoutMs)) return UPD_NO_ANSWER;
  if (value) memcpy(value, d + 4, 4);
  return d[2];
}

// Gets the ODESC into its bootloader: already there (answers a PING), or restart ODrive and catch
// the bootloader's HELLO in its 150 ms listening window.
static bool enterBootloader() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {}
  uint8_t d[8];
  cmd(BL_PING);
  if (waitFor(BL_HELLO, 0, d, 50)) return true;
  canSend(0x16);   // CANSimple Reboot to node 0
  if (!waitFor(BL_HELLO, 0, d, 3000)) return false;
  cmd(BL_STAY);
  vTaskDelay(pdMS_TO_TICKS(5));
  while (twai_receive(&m, 0) == ESP_OK) {}
  cmd(BL_PING);
  return waitFor(BL_HELLO, 0, d, 100) && d[3] == 1;
}

inline uint8_t beginUpdate(uint32_t size, uint32_t crc) {
  paused = true;
  vTaskDelay(pdMS_TO_TICKS(30));   // let the wheelbase task notice
  if (!canUp) return UPD_NO_ANSWER;
  if (!enterBootloader()) return UPD_NO_BOOTLOADER;
  imageCrc = crc;
  cmd(BL_BEGIN, size, 5);
  Serial.printf("odesc update: erasing for %lu bytes\n", (unsigned long)size);
  return ackStatus(BL_BEGIN, 30000);   // erasing up to ~6 flash sectors takes seconds
}

// One block (a multiple of 8 bytes, at most BL_BLOCK_MAX), retried a few times. *next = the offset the
// bootloader wants next.
inline uint8_t sendBlock(uint32_t offset, const uint8_t* data, uint16_t len, uint32_t* next) {
  uint8_t st = UPD_NO_ANSWER;
  uint32_t crc = stm32Crc(data, len);
  for (int attempt = 0; attempt < 4; attempt++) {
    // drop late answers to earlier attempts, or one would be taken as this block's ACK
    twai_message_t stale;
    while (twai_receive(&stale, 0) == ESP_OK) {}
    uint8_t h[8] = {BL_BLOCK};
    memcpy(h + 1, &offset, 4);
    memcpy(h + 5, &len, 2);
    send(BL_ID_HOST, h, 7);
    for (uint16_t i = 0; i < len; i += 8) send(BL_ID_DATA, data + i, 8);
    cmd(BL_BLOCK_END, crc, 5);
    uint32_t t0 = millis();
    do {
      st = ackStatus(BL_BLOCK_END, 300 - min<uint32_t>(millis() - t0, 300), next);
      // an OK that doesn't move past this block answers an earlier attempt: keep waiting
    } while (st == BL_OK && *next < offset + len && millis() - t0 < 300);
    if ((st == BL_OK && *next >= offset + len) || st == BL_WRONG_OFFSET) return st;
  }
  return st;
}

inline uint8_t endUpdate() {
  cmd(BL_END, imageCrc, 5);
  uint8_t st = ackStatus(BL_END, 2000);
  if (st == BL_OK) {
    cmd(BL_RUN);
    ackStatus(BL_RUN, 200);
  }
  Serial.printf("odesc update: end, status %u\n", st);
  paused = false;
  return st;
}

// Gives the bus back. The bootloader stays where it is: with no valid app it keeps waiting for a new
// update; RUN starts ODrive if what's there is still valid.
inline void abortUpdate() {
  cmd(BL_RUN);
  paused = false;
}

}  // namespace upd

// The hub updating its own firmware (hub_ota.h): motor off and the wheelbase task idle meanwhile - flash writes
// stall the force loop. resumeAfterUpdate() if the update fails; a finished one restarts the hub anyway.
inline void holdForUpdate() {
  paused = true;
  vTaskDelay(pdMS_TO_TICKS(30));   // let the wheelbase task notice
  uint32_t idle = 1;               // AXIS_STATE_IDLE
  canSend(CAN_SET_STATE, &idle, 4);
}

inline void resumeAfterUpdate() { paused = false; }

// The worst cases since the last call (for the hub log), then reset.
inline Status takeDiag() {
  portENTER_CRITICAL(&lock);
  Status s = st;
  st.maxStaleRun = st.torqueTxFails = st.maxCycleGapUs = 0;
  portEXIT_CRITICAL(&lock);
  return s;
}

inline Status status() {
  portENTER_CRITICAL(&lock);
  Status s = st;
  portEXIT_CRITICAL(&lock);
  return s;
}

}  // namespace wb
