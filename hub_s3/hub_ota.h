#pragma once
#include <Update.h>
#include <esp_ota_ops.h>
#include "tusb.h"
#include "wheelbase.h"

// The hub updating its own firmware from Volgas (2026-12-05), like the wheel's update (esp32_dash.ino): Volgas
// sends the app image over the hub's usual link (USB_HUB_OTA_* in hub_s3.ino) a chunk at a time; Update writes it
// to the OTA slot that isn't running (app0/app1, 3 MB each), checks its MD5 and makes it the boot slot. The motor
// is switched off first (flash writes stall the force loop). The new firmware starts on probation: it is kept once
// the USB has been up PROBATION_MOUNTED_MS or Volgas has talked to it, otherwise the bootloader goes back to the
// previous one after PROBATION_MS.
extern "C" bool verifyRollbackLater() { return true; }   // the core doesn't accept a new image by itself

namespace hubota {

enum : uint8_t { OK = 0, BEGIN_FAILED = 2, WRITE_FAILED = 3, VERIFY_FAILED = 4, NOT_STARTED = 5, DONE = 6 };
const unsigned long PROBATION_MS = 90000, PROBATION_MOUNTED_MS = 15000;

inline bool active = false;
inline uint32_t size = 0, next = 0;
inline unsigned long restartAtMs = 0;
inline bool pendingVerify = false;
inline unsigned long mountedSinceMs = 0;

inline uint8_t begin(uint32_t sz, const uint8_t* md5hex) {
  if (active && sz == size) return OK;   // our answer got lost: carry on
  if (active) Update.abort();
  wb::holdForUpdate();
  next = 0;
  char md5[33];
  memcpy(md5, md5hex, 32);
  md5[32] = 0;
  active = Update.begin(sz) && Update.setMD5(md5);
  if (!active) {
    Update.abort();
    wb::resumeAfterUpdate();
    return BEGIN_FAILED;
  }
  size = sz;
  Serial.printf("hub update: %lu bytes\n", (unsigned long)sz);
  return OK;
}

// A repeat or an out-of-order chunk is just told where to continue (next).
inline uint8_t data(uint32_t offset, const uint8_t* d, uint8_t n) {
  if (!active) return NOT_STARTED;
  if (offset == next && n) {
    if (Update.write((uint8_t*)d, n) != n) {
      Update.abort();
      active = false;
      wb::resumeAfterUpdate();
      return WRITE_FAILED;
    }
    next += n;
  }
  return OK;
}

inline uint8_t end() {
  if (!active) return restartAtMs ? DONE : NOT_STARTED;
  active = false;
  if (next != size || !Update.end()) {
    Serial.printf("hub update: check failed (%s)\n", Update.errorString());
    Update.abort();
    wb::resumeAfterUpdate();
    return VERIFY_FAILED;
  }
  Serial.println("hub update: done, restarting");
  restartAtMs = millis() + 300;   // let the answer go out first
  return DONE;
}

inline void abort() {
  if (active) Update.abort();
  active = false;
  wb::resumeAfterUpdate();
}

inline void probationBegin() {
  esp_ota_img_states_t state;
  pendingVerify = esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
                  state == ESP_OTA_IMG_PENDING_VERIFY;
  if (pendingVerify) Serial.println("hub update: new firmware on probation");
}

// From loop(). volgasSeen: Volgas has sent this hub a frame since it started.
inline void poll(bool volgasSeen) {
  if (restartAtMs && (long)(millis() - restartAtMs) >= 0) ESP.restart();
  if (!pendingVerify) return;
  if (tud_mounted()) {
    if (!mountedSinceMs) mountedSinceMs = millis() | 1;
  } else {
    mountedSinceMs = 0;
  }
  if (volgasSeen || (mountedSinceMs && millis() - mountedSinceMs >= PROBATION_MOUNTED_MS)) {
    esp_ota_mark_app_valid_cancel_rollback();
    pendingVerify = false;
    Serial.println("hub update: new firmware kept");
  } else if (millis() > PROBATION_MS) {
    Serial.println("hub update: new firmware didn't come up - going back to the previous one");
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}

}  // namespace hubota
