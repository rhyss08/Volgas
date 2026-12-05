#pragma once
#include <Arduino.h>
#include "tusb.h"
#include "device/dcd.h"
#include "ffb.h"

// The hub's USB send side gets stuck for good now and then (2026-11-30/12-01): first the USB serial (Volgas cut
// off), then, while Volgas used the game controller, the game controller too (steering frozen in games). Reports
// from the PC keep arriving; nothing goes out until a replug. Caught 2026-12-01 18:00: right as the wheel hit the
// lock at 12.9 Nm (25.8 A, vbus dipping to 22.9 V) the USB serial's IN4 sat enabled with a 53-byte packet of which
// only 40 bytes were in its FIFO (TSIZ 00080035, TXFSTS 6 of 16 words free): the core can't send a partial packet
// and the FIFO never gets empty enough to ask for more, so it waits forever. Motor noise is the likely trigger.
//
// Recovery, in two steps:
//  1. In place (unstick): the stuck IN endpoint is stopped (NAK, disable), its TX FIFO flushed, and TinyUSB told the
//     transfer finished, so the next report re-arms it. The PC never sees the hub go away - a reconnect made the game
//     lose the wheel (and some games its force feedback) until a restart, which the user can't have (2026-12-01).
//  2. Only if it's still stuck UNSTICK_CHECK_MS later: reconnect the USB (like a replug; ~1-2 s, the PC re-enumerates
//     the hub): at once for the game controller (steering is frozen anyway), for the USB serial only once the game
//     has played no force for SERIAL_WAIT_IDLE_MS.
// Every step goes to the debug log with the DWC2 registers and the peak torque just before the jam; plus a healthy
// register baseline 60 s after boot. Debug port commands: 'u' = test step 1 on both endpoints, 'U' = test step 2.
namespace usbdiag {

const uint32_t BASE = 0x60080000;   // DWC2_FS_REG_BASE (tinyusb dwc2_esp32.h)
// The core's endpoint numbers with our interfaces: the USB serial reserves OUT3 / IN4 (data) / IN5 (notify, never
// used), so the game controller gets IN3 / OUT4 (esp32-hal-tinyusb.c; seen in the register dump, 2026-12-01).
const uint8_t EP_HID_IN = 3, EP_CDC_IN = 4;
const unsigned long STUCK_MS = 200;            // game controller reports failing this long -> stuck
const unsigned long SERIAL_STUCK_MS = 300;     // Volgas asking but no answer getting out this long -> stuck
                                               // (was 1.5 s; unsticking is harmless, so act fast)
const unsigned long UNSTICK_CHECK_MS = 300;    // after unsticking: still failing this long later -> reconnect
const unsigned long SERIAL_WAIT_IDLE_MS = 3000;
const unsigned long OFF_MS = 500;              // disconnected this long, then connect again
const unsigned long SETTLE_MS = 5000;          // after connecting: re-enumeration, no new checks yet
const int EP_IN = 7;

inline volatile uint32_t& reg(uint32_t off) { return *(volatile uint32_t*)(BASE + off); }

inline unsigned long failSinceMs = 0;   // 0 = the last game controller report went out
inline unsigned long lastFailMs = 0;
inline uint32_t fails = 0, unsticks = 0, recoveries = 0;
inline volatile char testCmd = 0;       // 'u' / 'U' from the debug port

inline void sent(bool ok) {
  if (ok) {
    failSinceMs = 0;
  } else {
    fails++;
    lastFailMs = millis();
    if (!failSinceMs) failSinceMs = lastFailMs | 1;
  }
}

// Peak |torque| over the last 0.5-1 s, for the jam report.
inline float peakNow = 0, peakPrev = 0;
inline void noteTorque(float nm) {
  static unsigned long windowMs = 0;
  if (millis() - windowMs >= 500) {
    windowMs = millis();
    peakPrev = peakNow;
    peakNow = 0;
  }
  peakNow = max(peakNow, fabsf(nm));
}

inline void dump(const char* why) {
  Serial.printf("usb regs (%s): mounted %d suspended %d  GRXFSIZ %08lX GINTSTS %08lX GINTMSK %08lX GRSTCTL %08lX GNPTXSTS %08lX "
                "DCTL %08lX DSTS %08lX DAINT %08lX DAINTMSK %08lX DIEPMSK %08lX DIEPEMPMSK %08lX\n",
                why, (int)tud_mounted(), (int)tud_suspended(), reg(0x024), reg(0x014), reg(0x018), reg(0x010), reg(0x02C),
                reg(0x804), reg(0x808), reg(0x818), reg(0x81C), reg(0x810), reg(0x834));
  for (int n = 0; n < EP_IN; n++) {
    uint32_t ctl = reg(0x900 + 0x20 * n);
    if (n && !(ctl & (1UL << 15))) continue;   // not an active endpoint (USBACTEP)
    Serial.printf("  IN%d  CTL %08lX INT %08lX TSIZ %08lX TXFSTS %08lX TXF %08lX | OUT%d CTL %08lX INT %08lX TSIZ %08lX\n",
                  n, ctl, reg(0x908 + 0x20 * n), reg(0x910 + 0x20 * n), reg(0x918 + 0x20 * n),
                  n ? reg(0x104 + 4 * (n - 1)) : reg(0x028), n, reg(0xB00 + 0x20 * n), reg(0xB08 + 0x20 * n),
                  reg(0xB10 + 0x20 * n));
  }
}

inline bool waitFor(uint32_t off, uint32_t mask, bool set, uint32_t us) {
  uint32_t t0 = micros();
  while (((reg(off) & mask) != 0) != set) {
    if (micros() - t0 > us) return false;
  }
  return true;
}

inline SemaphoreHandle_t unstickLock = nullptr;

// Step 1: stop IN endpoint n, flush its FIFO and tell TinyUSB its transfer is over (it then re-arms on the next
// write). What's in flight is lost: one steering report, or part of a frame Volgas drops on its checksum.
// Called from loop() (core 1) and the watcher (core 0); one at a time.
inline void unstick(uint8_t n) {
  if (unstickLock && xSemaphoreTake(unstickLock, 0) != pdTRUE) return;
  const uint32_t CTL = 0x900 + 0x20 * n, INT = 0x908 + 0x20 * n;
  reg(0x834) &= ~(1UL << n);   // DIEPEMPMSK: no more "FIFO empty, refill it" interrupts (ends an interrupt storm)
  const uint32_t EPENA = 1UL << 31, EPDIS = 1UL << 30, SNAK = 1UL << 27, INEPNE = 1UL << 6, EPDISD = 1UL << 1;
  bool nak = true, dis = true;
  if (reg(CTL) & EPENA) {
    reg(CTL) |= SNAK;
    nak = waitFor(INT, INEPNE, true, 1000);
    reg(CTL) |= EPDIS | SNAK;
    dis = waitFor(INT, EPDISD, true, 1000);
    reg(INT) = EPDISD | INEPNE;
  }
  reg(0x010) = ((uint32_t)n << 6) | (1UL << 5);   // GRSTCTL: TXFNUM = n, TXFFLSH
  bool flushed = waitFor(0x010, 1UL << 5, false, 1000);
  dcd_event_xfer_complete(0, 0x80 | n, 0, XFER_RESULT_SUCCESS, false);
  unsticks++;
  Serial.printf("usb unstick IN%u: nak %d disabled %d flushed %d -> CTL %08lX INT %08lX\n", n, nak, dis, flushed,
                reg(CTL), reg(INT));
  if (unstickLock) xSemaphoreGive(unstickLock);
}

// A cut-off packet in IN endpoint n's FIFO: enabled, a packet to send, and more than nothing but less than that
// packet in the FIFO. The core only sends whole packets, so it never goes out. Two ways it ends (2026-12-01):
// FIFO less than half empty -> no refill interrupt -> silent jam (caught 18:00:05, IN4 40 of 53 bytes); more than
// half empty -> TinyUSB's refill interrupt fires, finds no room for a whole packet, returns, fires again ... until
// the interrupt watchdog resets the hub (dcd_dwc2.c:1073 handle_ep_irq, 18:07:02 and earlier that day). The storm
// starves core 1, so this is watched from core 0 (watcher()).
inline bool cutOffPacket(uint8_t n) {
  uint32_t ctl = reg(0x900 + 0x20 * n);
  if (!(ctl & (1UL << 31))) return false;
  uint32_t tsiz = reg(0x910 + 0x20 * n);
  if (!((tsiz >> 19) & 0x3FF)) return false;
  uint32_t needWords = (min(tsiz & 0x7FFFF, ctl & 0x7FF) + 3) / 4;
  uint32_t depth = reg(0x104 + 4 * (n - 1)) >> 16;
  uint32_t used = depth - (reg(0x918 + 0x20 * n) & 0xFFFF);
  return used > 0 && used < needWords;
}

inline uint32_t watcherFixes = 0;

// Core 0, every ms: a cut-off packet seen WATCH_HITS times running (a whole packet is only briefly partial while
// it's written or sent, microseconds) -> log and unstick at once.
const int WATCH_HITS = 3;
inline void watcher(void*) {
  const uint8_t eps[2] = {EP_HID_IN, EP_CDC_IN};
  int hits[2] = {0, 0};
  for (;;) {
    vTaskDelay(1);
    if (!tud_mounted()) continue;
    for (int i = 0; i < 2; i++) {
      hits[i] = cutOffPacket(eps[i]) ? hits[i] + 1 : 0;
      if (hits[i] < WATCH_HITS) continue;
      hits[i] = 0;
      watcherFixes++;
      char why[80];
      snprintf(why, sizeof(why), "cut-off packet on IN%u, peak torque %.1f Nm just before", eps[i],
               max(peakNow, peakPrev));
      dump(why);
      unstick(eps[i]);
    }
  }
}

inline void begin() {
  unstickLock = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(watcher, "usbwatch", 4096, nullptr, 5, nullptr, 0);
}

// From loop(). serialJammed: Volgas is sending over the USB serial but no answer has got out (hub_s3.ino).
inline void poll(bool serialJammed) {
  static bool baseline = false;
  static enum { WATCH, UNSTUCK, OFF } phase = WATCH;
  static bool unstuckHid = false;
  static unsigned long phaseMs = 0, serialSinceMs = 0;
  unsigned long now = millis();
  char cmd = testCmd;
  testCmd = 0;

  if (phase == OFF) {
    if (now - phaseMs >= OFF_MS) {
      tud_connect();
      phase = WATCH;
      phaseMs = now;
      Serial.println("usb recovery: connected again");
    }
    return;
  }
  if (phase == WATCH && now - phaseMs < SETTLE_MS && phaseMs) {
    failSinceMs = 0;
    serialSinceMs = 0;
    return;
  }
  if (!baseline && now > 60000) {
    baseline = true;
    dump("healthy");
  }

  serialSinceMs = serialJammed ? (serialSinceMs ? serialSinceMs : now) : 0;
  static unsigned long mountedMs = 0;
  if (!tud_mounted()) mountedMs = 0;
  else if (!mountedMs) mountedMs = now | 1;
  // not in the first seconds after connecting: reports fail while Windows is still setting the device up
  bool live = tud_mounted() && !tud_suspended() && now - mountedMs > 3000;
  // still failing now: one failed report and then nothing more to send (wheel still) isn't a jam
  bool hidStuck = live && failSinceMs && now - failSinceMs > STUCK_MS && now - lastFailMs < 50;
  // Only when the endpoint holds a transfer it isn't finishing: with IN4 idle there's nothing to unstick, and doing
  // it anyway ran 555 times in a row while the real problem was a lost DTR flag (2026-12-01 20:56, hub_s3.ino cdcWrite).
  bool serialSilent = live && serialSinceMs && now - serialSinceMs > SERIAL_STUCK_MS;
  bool serialStuck = serialSilent && (reg(0x900 + 0x20 * EP_CDC_IN) & (1UL << 31));
  static bool idleNoted = false;
  if (serialSilent && !serialStuck) {
    if (!idleNoted)
      Serial.printf("usb serial: answers not getting out but IN%u is idle (dtr %d) - nothing to unstick\n", EP_CDC_IN,
                    (int)tud_cdc_n_connected(0));
    idleNoted = true;
  } else {
    idleNoted = false;
  }
  char why[96];

  if (cmd == 'u') {
    dump("test unstick");
    unstick(EP_HID_IN);
    unstick(EP_CDC_IN);
    return;
  }

  if (phase == WATCH) {
    if (!hidStuck && !serialStuck && cmd != 'U') return;
    if (cmd != 'U') {
      snprintf(why, sizeof(why), "%s stuck %lu ms, peak torque %.1f Nm just before", hidStuck ? "game controller" : "usb serial",
               now - (hidStuck ? failSinceMs : serialSinceMs), max(peakNow, peakPrev));
      dump(why);
      unstuckHid = hidStuck;
      unstick(hidStuck ? EP_HID_IN : EP_CDC_IN);
      phase = UNSTUCK;
      phaseMs = now;
      failSinceMs = 0;
      serialSinceMs = 0;
      return;
    }
  } else {   // UNSTUCK: did it work?
    if (now - phaseMs < UNSTICK_CHECK_MS) return;
    bool still = unstuckHid ? (failSinceMs && now - lastFailMs < 50) : serialSinceMs != 0;
    if (!still) {
      Serial.printf("usb unstick worked (%s)\n", unstuckHid ? "game controller" : "usb serial");
      phase = WATCH;
      phaseMs = 0;
      return;
    }
    // reconnect for the serial only between corners (unless the game controller has jammed meanwhile)
    if (!unstuckHid && !hidStuck && !ffb::gameIdleFor(SERIAL_WAIT_IDLE_MS)) return;
  }

  recoveries++;
  snprintf(why, sizeof(why), "%s, reconnecting (recovery %lu)", cmd == 'U' ? "test" : "still stuck after unstick",
           (unsigned long)recoveries);
  dump(why);
  ffb::resetEffects();
  tud_disconnect();
  phase = OFF;
  phaseMs = now;
  failSinceMs = 0;
  serialSinceMs = 0;
}

}  // namespace usbdiag
