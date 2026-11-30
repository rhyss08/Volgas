#pragma once
#include <Arduino.h>
#include "driver/uart.h"
#include "wheel_config.h"
#include "ffb.h"

// ==========================================
//   Wheelbase link: hub <-> ODESC (2026-11-30)
// ==========================================
// The ODESC runs our patched ODrive 0.5.6 (wheelbase_firmware/odrive-0.5.6-uartfix: stock
// 0.5.6 can stop answering on UART for good) and is driven over its ASCII protocol on UART A:
// hub GPIO17 TX -> ODESC GPIO2, hub GPIO18 RX <- ODESC GPIO1, common GND.
//
// A task of its own runs this state machine:
//   SEARCHING   ask for the bus voltage at each baud rate until the ODESC answers
//   CALIBRATING encoder offset calibration (the shaft turns about half a turn each way). The
//               encoder is incremental without an index, so the ODESC needs this after every
//               power-up; the hub only starts it when the ODESC reports its encoder not ready.
//   RUNNING     500 Hz: read position + velocity ("f 0") and work out the force (ffb.h). The
//               motor is only in closed loop ("armed") while the force feedback wants it, so it
//               is silent otherwise; armed, the torque goes out as "c 0 <Nm>", which also feeds
//               ODrive's watchdog.
//   FAULT       the axis left closed loop while armed: idle, then go back to SEARCHING after a few
//               seconds (which calibrates again if the ODESC restarted). At most MAX_RETRIES in a
//               row, but an ODESC reboot (its uptime going backwards) always gets a fresh start.
// ODrive's own watchdog idles the motor if the hub stops sending torque for WATCHDOG_S.
//
// Centre: the encoder counts from 0 at the ODESC's power-up, so the wheel's position then is
// straight ahead until Volgas sets the centre (cfg::centreTurns, reset at each ODESC power-up).

namespace wb {

enum State : uint8_t { SEARCHING, CALIBRATING, RUNNING, FAULT };

struct Status {
  State state = SEARCHING;
  bool armed = false;
  uint32_t baud = 0;
  float pos = 0;          // turns from centre
  float rawPos = 0;       // turns from the ODESC's power-up position
  float vel = 0;          // turns/s
  float torque = 0;       // Nm last sent
  long boardErr = 0, axisErr = 0, motorErr = 0, encoderErr = 0, controllerErr = 0;
  uint32_t cycles = 0, failedReads = 0;
  float currentLimit = 0, iqSetpoint = 0, iqMeasured = 0, vbus = 0;   // read once a second while the motor is on
};

const int RX_PIN = 18;
const int TX_PIN = 17;
const unsigned long BAUD_RATES[] = {460800, 921600, 230400, 115200};
const float WATCHDOG_S = 0.2f;
const TickType_t PERIOD = pdMS_TO_TICKS(2);   // 500 Hz
const int LOST_AFTER_FAILS = 25;              // 50 ms without an answer
const int MAX_RETRIES = 3;
const float CURRENT_BANDWIDTH = 400;          // rad/s; 1000 (ODrive's default) makes the motor hum louder
const float OV_RAMP_START_V = 25.0f;          // brake resistor starts absorbing (the ODESC trips at 25.68 V)
const float OV_RAMP_END_V = 25.5f;            // fully on

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static Status st;

// Waits for the reply by blocking on the UART driver (Serial1 is UART 1), so the task sleeps
// instead of spinning: spinning here starved the hub's main loop, which sends the steering.
static bool query(const char* cmd, char* out, size_t n, unsigned long timeoutMs) {
  uart_flush_input(UART_NUM_1);
  Serial1.print(cmd);
  Serial1.print('\n');
  size_t i = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    uint8_t c;
    if (uart_read_bytes(UART_NUM_1, &c, 1, 1) != 1) continue;
    if (c == '\n') { out[i] = 0; return true; }
    if (c != '\r' && i < n - 1) out[i++] = c;
  }
  out[i] = 0;
  return false;
}

static void send(const char* cmd) {
  Serial1.print(cmd);
  Serial1.print('\n');
}

static long readInt(const char* path) {
  char cmd[64], buf[32];
  snprintf(cmd, sizeof(cmd), "r %s", path);
  return query(cmd, buf, sizeof(buf), 50) ? atol(buf) : -1;
}

static float readFloat(const char* path) {
  char cmd[64], buf[32];
  snprintf(cmd, sizeof(cmd), "r %s", path);
  return query(cmd, buf, sizeof(buf), 20) ? atof(buf) : NAN;
}

static bool readState(float& pos, float& vel) {
  char buf[48];
  return query("f 0", buf, sizeof(buf), 5) && sscanf(buf, "%f %f", &pos, &vel) == 2;
}

static bool detectBaud() {
  for (unsigned long r : BAUD_RATES) {
    Serial1.updateBaudRate(r);
    vTaskDelay(pdMS_TO_TICKS(20));
    char buf[32];
    for (int k = 0; k < 2; k++) {
      if (query("r vbus_voltage", buf, sizeof(buf), 100) && atof(buf) > 5) {
        portENTER_CRITICAL(&lock);
        st.baud = r;
        portEXIT_CRITICAL(&lock);
        return true;
      }
    }
  }
  return false;
}

static void setState(State s, bool armed = false) {
  portENTER_CRITICAL(&lock);
  st.state = s;
  st.armed = armed;
  portEXIT_CRITICAL(&lock);
  static const char* names[] = {"searching", "calibrating", "running", "fault"};
  Serial.printf("wheelbase: %s%s\n", names[s], armed ? " (motor on)" : "");
}

static void readErrors() {
  long b = readInt("error"), a = readInt("axis0.error"), m = readInt("axis0.motor.error");
  long e = readInt("axis0.encoder.error"), c = readInt("axis0.controller.error");
  portENTER_CRITICAL(&lock);
  st.boardErr = b; st.axisErr = a; st.motorErr = m; st.encoderErr = e; st.controllerErr = c;
  portEXIT_CRITICAL(&lock);
  Serial.printf("wheelbase errors: board %ld axis %ld motor %ld encoder %ld controller %ld  vbus %.2f V  brake armed %ld\n",
                b, a, m, e, c, readFloat("vbus_voltage"), readInt("brake_resistor_armed"));
}

// "sc" is ODrive's clear_errors(): it also re-arms the brake resistor. Writing the error fields to 0 doesn't,
// and with the resistor disarmed (after any board-level error) closed loop fails with motor error
// BRAKE_RESISTOR_DISARMED (0x800000) on every retry.
static void clearErrors() {
  send("sc");
}

static void goIdle() {
  send("c 0 0");
  send("w axis0.requested_state 1");
  send("w axis0.config.enable_watchdog 0");
}

// The motor settings the hub owns, sent at every connect (RAM only on the ODESC) and the current
// limit again whenever Volgas changes the max torque.
static void sendMotorSettings() {
  char cmd[64];
  snprintf(cmd, sizeof(cmd), "w axis0.motor.config.current_lim %.2f", cfg::currentLimitA());
  send(cmd);
  snprintf(cmd, sizeof(cmd), "w axis0.motor.config.current_control_bandwidth %.0f", CURRENT_BANDWIDTH);
  send(cmd);
  // In torque mode ODrive caps torque at (vel_limit - |vel|) * vel_gain: 8 turns/s * 0.167 = 1.33 Nm, which
  // capped every max torque above that. The overspeed error (vel_limit * 1.2) still stops a runaway.
  send("w axis0.controller.config.enable_torque_mode_vel_limit 0");
  // The 24V ODESC trips at 25.68 V (board error 4), under 1 V above the PSU: letting go of the wheel at
  // high torque (regen + the PSU overshooting as 20 A disappears) tripped it. The over-voltage ramp burns
  // the excess in the brake resistor before then: +0% duty at RAMP_START, +100% at RAMP_END.
  snprintf(cmd, sizeof(cmd), "w config.dc_bus_overvoltage_ramp_start %.2f", OV_RAMP_START_V);
  send(cmd);
  snprintf(cmd, sizeof(cmd), "w config.dc_bus_overvoltage_ramp_end %.2f", OV_RAMP_END_V);
  send(cmd);
  send("w config.enable_dc_bus_overvoltage_ramp 1");
  Serial.printf("wheelbase: current limit %.1f A\n", cfg::currentLimitA());
}

static bool startClosedLoop() {
  clearErrors();
  char cmd[48];
  snprintf(cmd, sizeof(cmd), "w axis0.config.watchdog_timeout %.2f", WATCHDOG_S);
  send(cmd);
  send("u 0");                                  // feed before enabling, or it trips at once
  send("w axis0.config.enable_watchdog 1");
  send("c 0 0");
  send("w axis0.requested_state 8");
  vTaskDelay(pdMS_TO_TICKS(50));
  send("u 0");
  return readInt("axis0.current_state") == 8;
}

static void task(void*) {
  Serial1.begin(BAUD_RATES[0], SERIAL_8N1, RX_PIN, TX_PIN);
  int retries = 0;
  long foundUptime = 0;
  unsigned long calStartMs = 0, faultMs = 0, runningSinceMs = 0;
  uint32_t lastUs = 0;
  int fails = 0;
  uint32_t sentVersion = 0;
  TickType_t wake = xTaskGetTickCount();

  auto fault = [&]() {
    goIdle();
    readErrors();
    setState(FAULT);
    faultMs = millis();
  };
  auto run = [&]() {
    goIdle();
    sendMotorSettings();
    sentVersion = cfg::version;
    setState(RUNNING);
    runningSinceMs = millis();
    lastUs = micros();
    fails = 0;
    wake = xTaskGetTickCount();
  };

  for (;;) {
    switch (st.state) {
      case SEARCHING: {
        if (!detectBaud()) { vTaskDelay(pdMS_TO_TICKS(1000)); break; }
        Serial.printf("wheelbase: ODESC found at %lu baud\n", (unsigned long)st.baud);
        foundUptime = readInt("system_stats.uptime");
        goIdle();
        clearErrors();
        if (readInt("axis0.encoder.is_ready") == 1) {
          run();
        } else {
          cfg::setCentre(0);   // fresh power-up: the encoder counts from where the wheel is now
          send("w axis0.requested_state 7");
          calStartMs = millis();
          setState(CALIBRATING);
        }
        break;
      }
      case CALIBRATING: {
        vTaskDelay(pdMS_TO_TICKS(200));
        long s = readInt("axis0.current_state");
        if (s == 1 && millis() - calStartMs > 1000) {
          if (readInt("axis0.encoder.is_ready") == 1) run();
          else fault();
        } else if (s < 0 && millis() - calStartMs > 3000) {
          setState(SEARCHING);
        } else if (millis() - calStartMs > 20000) {
          fault();
        }
        break;
      }
      case RUNNING: {
        vTaskDelayUntil(&wake, PERIOD);
        float pos, vel;
        if (!readState(pos, vel)) {
          portENTER_CRITICAL(&lock);
          st.failedReads++;
          portEXIT_CRITICAL(&lock);
          if (++fails >= LOST_AFTER_FAILS) {
            Serial.println("wheelbase: ODESC stopped answering");
            setState(SEARCHING);
          }
          break;
        }
        fails = 0;
        if (cfg::version != sentVersion) {
          sentVersion = cfg::version;
          sendMotorSettings();
        }
        float rawPos = pos;
        pos -= cfg::getCentre();
        uint32_t nowUs = micros();
        float dt = (nowUs - lastUs) / 1e6f;
        lastUs = nowUs;
        float t = STEERING_DIRECTION *
                  ffb::computeTorque(STEERING_DIRECTION * pos * 360, STEERING_DIRECTION * vel * 360, dt);
        float limit = cfg::maxTorqueNm();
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

        portENTER_CRITICAL(&lock);
        st.pos = pos; st.rawPos = rawPos; st.vel = vel; st.torque = t; st.cycles++;
        portEXIT_CRITICAL(&lock);
        if (armed) {
          char cmd[24];
          snprintf(cmd, sizeof(cmd), "c 0 %.3f", t);
          send(cmd);
          if (st.cycles % 50 == 0 && readInt("axis0.current_state") != 8) { fault(); break; }
          if (st.cycles % 500 == 250) {
            float lim = readFloat("axis0.motor.effective_current_lim");
            float sp = readFloat("axis0.motor.current_control.Iq_setpoint");
            float iq = readFloat("axis0.motor.current_control.Iq_measured");
            float vb = readFloat("vbus_voltage");
            portENTER_CRITICAL(&lock);
            st.currentLimit = lim; st.iqSetpoint = sp; st.iqMeasured = iq; st.vbus = vb;
            portEXIT_CRITICAL(&lock);
          }
        }
        if (millis() - runningSinceMs > 60000) retries = 0;
        break;
      }
      case FAULT: {
        vTaskDelay(pdMS_TO_TICKS(500));
        long up = readInt("system_stats.uptime");
        if (up >= 0 && up < foundUptime) {
          Serial.println("wheelbase: ODESC restarted");
          retries = 0;
          foundUptime = up;
        }
        if (millis() - faultMs < 3000 || retries >= MAX_RETRIES) break;
        retries++;
        setState(SEARCHING);
        break;
      }
    }
    if (st.state != RUNNING) wake = xTaskGetTickCount();
  }
}

inline void begin() {
  xTaskCreatePinnedToCore(task, "wheelbase", 4096, nullptr, 2, nullptr, 1);
}

inline Status status() {
  portENTER_CRITICAL(&lock);
  Status s = st;
  portEXIT_CRITICAL(&lock);
  return s;
}

}  // namespace wb
