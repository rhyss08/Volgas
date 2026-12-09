#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include "USB.h"
#include "USBCDC.h"
#include "volgas_link.h"
#include "wheel_hid.h"
#include "wheelbase.h"
#include "hub_ota.h"

// ==========================================
//   ESP32-S3 HUB (N16R8 DevKitC-1, 2026-11-13)
// ==========================================
// The rig's USB device on the PC side (see CLAUDE.md "Planned architecture:
// one-device hub"). This first version does the wireless half:
//   - Volgas talks to it with the dash's esp32_dash_protocol.h frames (same
//     VID:PID), over the game controller's vendor reports (wheel_hid.h; since
//     2026-12-01) or, from an older Volgas, the USB serial port; answers go
//     back the way the last frame came. Dash frames are forwarded to the wheel
//     over ESP-NOW (volgas_link.h).
//   - The wheel's buttons arrive over ESP-NOW and go to the PC as this
//     board's USB game controller. If the wheel goes quiet, every button is
//     released.
//   - Button map: the wheel reports a raw bit per matrix position; the hub
//     turns them into the button numbers the PC sees through a 32-entry map
//     (raw bit -> button number, 0xFF = unused) kept in flash. Volgas's
//     "calibrate wheel buttons" sets it. Raw and mapped state are reported to
//     Volgas on every change.
//   - Wireless wheel updates: the PC sends update commands over the same USB
//     serial (types 0x40+ below, same framing as the dash frames); the hub
//     turns each into one LINK_OTA_* packet and passes the wheel's answer
//     back. The PC (pc_app/volgas_wheel_ota.py) drives the transfer and the
//     retries; the hub keeps no update state.
//   - Wheelbase (wheelbase.h): drives the ODESC over UART, calibrates its
//     encoder once after it powers up, then holds closed-loop torque control.
//     The wheel's angle is the game controller's X axis (wheel_hid.h).
//   - Force feedback (ffb.h): games' HID PID effects become motor torque;
//     the motor only runs while an effect plays or the wheel is past the lock.
// Pedals (UART) come later.
//
// USB: use the board's native USB-C port (labelled USB / OTG), not the one
// on the USB-to-serial chip (COM / UART). CDC is composited explicitly, the
// same way and for the same reasons as esp32_dash.ino - keep CDCOnBoot at
// its default (Disabled). Debug messages go to Serial (UART0), which on
// this board is the other USB-C port: Volgas holds the native port and
// never reads it, so printing there could stall the loop.

WheelHID Wheel;
USBCDC USBSerial;

const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct RxPacket {
  uint8_t mac[6];
  int8_t rssi;
  uint8_t len;
  uint8_t data[250];
};
QueueHandle_t rxQueue;

// USB serial framing, shared with Volgas: AA 55 type len payload checksum
// (8-bit sum of type, len and payload) - see esp32_dash_protocol.h. Types
// below 0x40 are dash data for the wheel; these are for the hub itself.
const unsigned long HID_MIN_GAP_US = 2000;   // steering reports at most 500 a second

// The name Windows and games show. The USB product string alone isn't enough: games and joy.cpl read the HID
// interface's own string, which the core's USBHID.cpp hardcodes as "TinyUSB HID". The linker wraps the core's
// string registration so that one becomes our name - BUILD WITH
//   --build-property "compiler.c.elf.extra_flags=-Wl,--wrap=tinyusb_add_string_descriptor"
// (without it the link fails on __real_tinyusb_add_string_descriptor, rather than silently showing "TinyUSB HID").
#define HUB_PRODUCT_NAME "Volgas F15"
extern "C" uint8_t __real_tinyusb_add_string_descriptor(const char* str);
extern "C" uint8_t __wrap_tinyusb_add_string_descriptor(const char* str) {
  if (str && strcmp(str, "TinyUSB HID") == 0) str = HUB_PRODUCT_NAME;
  return __real_tinyusb_add_string_descriptor(str);
}
unsigned long maxLoopGapUs = 0, maxSteerWaitUs = 0;   // worst cases per 2 s (hub log)
#define USB_SYNC0 0xAA
#define USB_SYNC1 0x55
#define USB_OTA_BEGIN 0x40   // PC -> hub: uint32 size, char md5[32]
#define USB_OTA_DATA  0x41   // PC -> hub: uint32 offset, data
#define USB_OTA_END   0x42   // PC -> hub
#define USB_OTA_ABORT 0x43   // PC -> hub
#define USB_WHEEL_INFO 0x44  // PC -> hub: asks for USB_WHEEL_STATUS
#define USB_BTN_MAP_GET 0x45 // PC -> hub: asks for USB_BTN_MAP
#define USB_BTN_MAP_SET 0x46 // PC -> hub: uint8 map[32]; stored, then answered with USB_BTN_MAP
#define USB_OTA_ACK   0x50   // hub -> PC: uint8 status, uint32 next (the wheel's LINK_OTA_ACK)
#define USB_WHEEL_STATUS 0x51  // hub -> PC: uint8 linked, uint8 model, uint16 fw, uint8 buttons, int8 rssi, uint32 raw, uint32 mapped,
                               //            uint16 hub firmware version
#define USB_BTN_MAP   0x52   // hub -> PC: uint8 map[32] (the map in effect)
#define USB_BUTTONS   0x53   // hub -> PC: uint32 raw, uint32 mapped; sent on every change
#define USB_WB_GET    0x47   // PC -> hub: asks for USB_WB_STATUS
#define USB_WB_SET    0x48   // PC -> hub: uint16 range deg, uint8 strength %, uint8 damping %, uint16 max torque 1/100 Nm,
                             //            uint8 forces on[, uint16 lock strength 1/100 Nm[, uint8 friction, inertia,
                             //            speed damping, small-force boost, smoothing, centring %, uint16 max wheel
                             //            speed deg/s (0 = off)]]; applied (no reply: ask with USB_WB_GET)
#define USB_WB_CENTRE 0x49   // PC -> hub: the wheel's position now is straight ahead; answered with USB_WB_STATUS
// ODESC firmware update over CAN (wheelbase.h upd::, odesc_bootloader/). Each is answered with USB_ODESC_ACK.
#define USB_ODESC_BEGIN 0x4A // PC -> hub: uint32 size, uint32 crc (STM32 CRC of the whole image)
#define USB_ODESC_DATA  0x4B // PC -> hub: uint32 offset, data (multiple of 8 bytes, at most 240)
#define USB_ODESC_END   0x4C // PC -> hub: check, mark valid, start ODrive
#define USB_ODESC_ABORT 0x4D // PC -> hub
#define USB_ODESC_ACK   0x55 // hub -> PC: uint8 command, uint8 status (BL_* or 0x80 no bootloader / 0x81 no answer), uint32 next offset
// Diagnostics: 1 kHz capture of the force loop (wheelbase.h wb::capture).
#define USB_CAPTURE_START 0x4E // PC -> hub: record the next 1000 cycles
#define USB_CAPTURE_GET   0x4F // PC -> hub: uint16 first sample; answered with USB_CAPTURE_DATA
#define USB_CAPTURE_DATA  0x56 // hub -> PC: uint16 first, uint8 count (0 = not finished), count x 25-byte samples
// The hub's own firmware update (hub_ota.h), answered with USB_HUB_OTA_ACK. Volgas drives it (volgas_hub_update.py).
#define USB_HUB_OTA_BEGIN 0x58 // PC -> hub: uint32 size, char md5[32] (lowercase hex)
#define USB_HUB_OTA_DATA  0x59 // PC -> hub: uint32 offset, data (at most 240 bytes)
#define USB_HUB_OTA_END   0x5A // PC -> hub: check the image and restart into it
#define USB_HUB_OTA_ABORT 0x5B // PC -> hub
#define USB_HUB_OTA_ACK   0x5C // hub -> PC: uint8 command, uint8 status (hubota::OK...DONE), uint32 next offset
// This firmware's version (major << 8 | minor), in USB_WHEEL_STATUS for Volgas's Device updates. Bump per release.
const uint16_t HUB_FW_VERSION = 0x0101;   // 1.1: steering axis unsigned 0..65535 (F1 read the signed one wrong)
#define USB_WB_STATUS 0x54   // hub -> PC (40 bytes): the settings as above, uint8 state (0 searching, 1 calibrating, 2 running,
                             //            3 fault), uint8 motor on, float angle deg, float torque Nm, uint8 PID state
                             //            bits, int32 errors: board, axis, motor, encoder, controller, uint16 lock strength 1/100 Nm,
                             //            the feel settings as in USB_WB_SET, int16 ODESC FET and motor temperature
                             //            1/10 degC (INT16_MIN = unknown), uint16 ODESC firmware version (0 = unknown) (54 bytes in all)

uint8_t wheelMac[6];
bool wheelKnown = false;
LinkHello lastHello = {};
bool helloSeen = false;
unsigned long lastWheelMs = 0;
uint32_t rawButtons = 0;     // as the wheel reports them, bit = matrix position
uint32_t wheelButtons = 0;   // after the button map: what the PC's game controller shows
int8_t lastRssi = 0;
uint32_t packetsIn = 0, packetsOut = 0, sendErrors = 0;

// ---------- button map ----------
Preferences prefs;
uint8_t btnMap[32];   // raw bit -> button number (0-31), 0xFF = unused

bool validMap(const uint8_t* m) {
  for (uint8_t i = 0; i < 32; i++) {
    if (m[i] != 0xFF && m[i] >= 32) return false;
  }
  return true;
}

void loadButtonMap() {
  for (uint8_t i = 0; i < 32; i++) btnMap[i] = i;   // wiring order until calibrated
  uint8_t saved[32];
  if (prefs.getBytes("btnmap", saved, sizeof(saved)) == sizeof(saved) && validMap(saved)) {
    memcpy(btnMap, saved, sizeof(saved));
  }
}

uint32_t mapButtons(uint32_t raw) {
  uint32_t out = 0;
  for (uint8_t i = 0; i < 32; i++) {
    if ((raw >> i & 1) && btnMap[i] < 32) out |= 1UL << btnMap[i];
  }
  return out;
}

// Runs in the Wi-Fi task: only copy the packet out; loop() does the work.
void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (!linkValid(data, len) || len > 250) return;
  RxPacket p;
  memcpy(p.mac, info->src_addr, 6);
  p.rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
  p.len = len;
  memcpy(p.data, data, len);
  xQueueSend(rxQueue, &p, 0);
}

void ensurePeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) return;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = LINK_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
}

void sendToWheel(const void* data, size_t len) {
  if (!wheelKnown) return;
  if (esp_now_send(wheelMac, (const uint8_t*)data, len) == ESP_OK) packetsOut++;
  else sendErrors++;
}

void learnWheel(const uint8_t* mac) {
  if (!wheelKnown || memcmp(mac, wheelMac, 6) != 0) {
    memcpy(wheelMac, mac, 6);
    wheelKnown = true;
    ensurePeer(wheelMac);
    Serial.printf("wheel %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  }
  lastWheelMs = millis();
}

uint32_t cdcBytesIn = 0, cdcFramesIn = 0, cdcFramesOut = 0, cdcShortWrites = 0;   // debug counters
// Diagnostics for the USB serial stalling (2026-11-30): never reset, so the log shows when things happened.
volatile uint32_t cdcRxOverflows = 0;
unsigned long cdcLastInMs = 0, cdcMaxWriteMs = 0;
unsigned long cdcLastGoodMs = 0, cdcLastShortMs = 0;   // last whole / cut-off frame written (usb_diag.h jam check)

void onCdcEvent(void*, esp_event_base_t, int32_t id, void*) {
  if (id == ARDUINO_USB_CDC_RX_OVERFLOW_EVENT) cdcRxOverflows++;
}

// Volgas has sent a frame over the USB serial lately (it polls 20 times a second, or once a second while it
// thinks the hub is gone).
bool volgasOnSerial() { return cdcLastInMs && millis() - cdcLastInMs < 3000; }

// The core's USBCDC writes nothing while TinyUSB's DTR flag is off. That flag got lost with Volgas still holding
// the port (2026-12-01 20:56, no reply for 14 min until Volgas reopened the port), so while Volgas is evidently
// there, write through TinyUSB directly, never more than there's room for (with DTR off the FIFO overwrites).
uint32_t cdcDtrLostWrites = 0;
bool cdcBypass() { return !tud_cdc_n_connected(0) && volgasOnSerial(); }

int cdcRoom() { return cdcBypass() ? (int)tud_cdc_n_write_available(0) : USBSerial.availableForWrite(); }

size_t cdcWrite(const uint8_t* d, size_t n) {
  if (!cdcBypass()) return USBSerial.write(d, n);
  cdcDtrLostWrites++;
  size_t done = 0;
  unsigned long t0 = millis();
  while (done < n && millis() - t0 < 5) {
    uint32_t room = tud_cdc_n_write_available(0);
    if (room) done += tud_cdc_n_write(0, d + done, min((uint32_t)(n - done), room));
    tud_cdc_n_write_flush(0);
    if (!room) vTaskDelay(1);
  }
  return done;
}

// Volgas's link on the game controller (wheel_hid.h): frames to send queue here and go out a report at a time
// (VOLGAS_CHUNK bytes) from loop(). A frame that doesn't fit is dropped whole, so the hub never waits for Volgas.
bool replyOnHid = false;
bool volgasSeen = false;          // Volgas has sent a frame since the hub started (hub_ota.h probation)          // the last frame from Volgas came over the game controller
unsigned long volgasHidMs = 0;    // when it last sent one that way
uint8_t hidTx[4096];
size_t hidTxHead = 0, hidTxLen = 0;
uint32_t hidFramesIn = 0, hidReportsOut = 0, hidTxDropped = 0;

void hidTxPush(const uint8_t* data, size_t n) {
  if (hidTxLen + n > sizeof(hidTx)) {
    hidTxDropped++;
    return;
  }
  for (size_t i = 0; i < n; i++) hidTx[(hidTxHead + hidTxLen + i) % sizeof(hidTx)] = data[i];
  hidTxLen += n;
}

void flushVolgasHid() {
  for (int sent = 0; sent < 3 && hidTxLen; sent++) {
    uint8_t chunk[VOLGAS_CHUNK];
    uint8_t n = min(hidTxLen, (size_t)VOLGAS_CHUNK);
    for (uint8_t i = 0; i < n; i++) chunk[i] = hidTx[(hidTxHead + i) % sizeof(hidTx)];
    if (!Wheel.sendVolgas(chunk, n)) return;
    hidTxHead = (hidTxHead + n) % sizeof(hidTx);
    hidTxLen -= n;
    hidReportsOut++;
  }
}

void usbSendFrame(uint8_t type, const uint8_t* payload, uint8_t len) {
  uint8_t frame[4 + 255 + 1];
  frame[0] = USB_SYNC0;
  frame[1] = USB_SYNC1;
  frame[2] = type;
  frame[3] = len;
  uint8_t sum = type + len;
  for (uint8_t i = 0; i < len; i++) {
    frame[4 + i] = payload[i];
    sum += payload[i];
  }
  frame[4 + len] = sum;
  if (replyOnHid) {
    hidTxPush(frame, 5 + len);
    return;
  }
  unsigned long t0 = millis();
  size_t n = cdcWrite(frame, 5 + len);
  cdcMaxWriteMs = max(cdcMaxWriteMs, millis() - t0);
  cdcFramesOut++;
  if (n != 5u + len) {
    cdcShortWrites++;
    cdcLastShortMs = millis();
  } else {
    cdcLastGoodMs = millis();
  }
}

void handlePacket(const RxPacket& p) {
  packetsIn++;
  lastRssi = p.rssi;
  const LinkHeader* h = (const LinkHeader*)p.data;
  if (h->type == LINK_HELLO && p.len >= sizeof(LinkHello)) {
    learnWheel(p.mac);
    memcpy(&lastHello, p.data, sizeof(LinkHello));
    helloSeen = true;
    LinkHeader ack = linkHeader(LINK_HELLO_ACK);
    sendToWheel(&ack, sizeof(ack));
  } else if (h->type == LINK_BUTTONS && p.len >= sizeof(LinkButtons)) {
    learnWheel(p.mac);
    rawButtons = ((const LinkButtons*)p.data)->buttons;
  } else if (h->type == LINK_OTA_ACK && p.len >= sizeof(LinkOtaAck)) {
    learnWheel(p.mac);
    const LinkOtaAck* a = (const LinkOtaAck*)p.data;
    uint8_t payload[5];
    payload[0] = a->status;
    memcpy(payload + 1, &a->next, 4);
    usbSendFrame(USB_OTA_ACK, payload, sizeof(payload));
  }
}

// ---------- USB serial from the PC ----------
// Complete dash frames collect here and go to the wheel once per loop.
LinkDash pendingDash;

void flushDash() {
  if (pendingDash.len == 0) return;
  pendingDash.h = linkHeader(LINK_DASH);
  sendToWheel(&pendingDash, sizeof(LinkHeader) + 1 + pendingDash.len);
  pendingDash.len = 0;
}

void sendWheelbaseStatus() {
  WheelSettings s = cfg::get();
  wb::Status b = wb::status();
  uint8_t p[54];
  float angle = STEERING_DIRECTION * b.pos * 360;
  float torque = STEERING_DIRECTION * b.torque;
  int32_t errs[5] = {(int32_t)b.boardErr, (int32_t)b.axisErr, (int32_t)b.motorErr, (int32_t)b.encoderErr,
                     (int32_t)b.controllerErr};
  memcpy(p, &s.rangeDeg, 2);
  p[2] = s.strength;
  p[3] = s.damping;
  memcpy(p + 4, &s.maxTorqueCNm, 2);
  p[6] = s.enabled;
  p[7] = b.state;
  p[8] = b.armed;
  memcpy(p + 9, &angle, 4);
  memcpy(p + 13, &torque, 4);
  p[17] = ffb::stateBits();
  memcpy(p + 18, errs, sizeof(errs));
  memcpy(p + 38, &s.lockCNm, 2);
  p[40] = s.friction;
  p[41] = s.inertia;
  p[42] = s.speedDamping;
  p[43] = s.smallForceBoost;
  p[44] = s.smoothing;
  p[45] = s.centring;
  memcpy(p + 46, &s.maxSpeedDegS, 2);
  int16_t temps[2] = {INT16_MIN, INT16_MIN};   // 1/10 degC, INT16_MIN = unknown
  if (!isnan(b.fetTemp)) temps[0] = (int16_t)constrain(b.fetTemp * 10, -3000.0f, 3000.0f);
  // exactly 0.0: ODrive's motor thermistor is disabled (none fitted) - it reports 0 then, not NaN
  if (!isnan(b.motorTemp) && b.motorTemp != 0.0f) temps[1] = (int16_t)constrain(b.motorTemp * 10, -3000.0f, 3000.0f);
  memcpy(p + 48, temps, 4);
  memcpy(p + 52, &b.odescFw, 2);
  usbSendFrame(USB_WB_STATUS, p, sizeof(p));
}

void handleUsbFrame(uint8_t type, const uint8_t* payload, uint8_t len) {
  if (type < 0x40) {
    if (type == 0x01 && len >= 2) {   // MSG_DASH_TELEMETRY: uint16 speed km/h first (esp32_dash_protocol.h)
      uint16_t kph;
      memcpy(&kph, payload, 2);
      cfg::carSpeedKph = kph;
      cfg::carSpeedMs = millis();
    }
    if (pendingDash.len + 5 + len > LINK_DASH_MAX) flushDash();
    uint8_t* out = pendingDash.data + pendingDash.len;
    out[0] = USB_SYNC0;
    out[1] = USB_SYNC1;
    out[2] = type;
    out[3] = len;
    uint8_t sum = type + len;
    for (uint8_t i = 0; i < len; i++) {
      out[4 + i] = payload[i];
      sum += payload[i];
    }
    out[4 + len] = sum;
    pendingDash.len += 5 + len;
  } else if (type == USB_OTA_BEGIN && len == 36) {
    LinkOtaBegin b;
    b.h = linkHeader(LINK_OTA_BEGIN);
    memcpy(&b.size, payload, 4);
    memcpy(b.md5, payload + 4, 32);
    sendToWheel(&b, sizeof(b));
  } else if (type == USB_OTA_DATA && len > 4 && len - 4 <= LINK_OTA_CHUNK) {
    LinkOtaData d;
    d.h = linkHeader(LINK_OTA_DATA);
    memcpy(&d.offset, payload, 4);
    d.len = len - 4;
    memcpy(d.data, payload + 4, d.len);
    sendToWheel(&d, sizeof(LinkHeader) + 5 + d.len);
  } else if (type == USB_OTA_END || type == USB_OTA_ABORT) {
    LinkHeader h = linkHeader(type == USB_OTA_END ? LINK_OTA_END : LINK_OTA_ABORT);
    sendToWheel(&h, sizeof(h));
  } else if (type == USB_WHEEL_INFO) {
    bool linked = wheelKnown && millis() - lastWheelMs < LINK_WHEEL_TIMEOUT_MS;
    uint8_t s[16] = {(uint8_t)linked, helloSeen ? lastHello.modelId : (uint8_t)0, 0, 0,
                     helloSeen ? lastHello.buttonCount : (uint8_t)0, (uint8_t)lastRssi};
    uint16_t fw = helloSeen ? lastHello.fwVersion : 0;
    memcpy(s + 2, &fw, 2);
    memcpy(s + 6, &rawButtons, 4);
    memcpy(s + 10, &wheelButtons, 4);
    memcpy(s + 14, &HUB_FW_VERSION, 2);
    usbSendFrame(USB_WHEEL_STATUS, s, sizeof(s));
  } else if (type == USB_WB_SET && len >= 7) {
    WheelSettings s = cfg::get();   // fields an older Volgas doesn't send keep their value
    if (len >= 9) memcpy(&s.lockCNm, payload + 7, 2);
    if (len >= 17) {
      s.friction = payload[9];
      s.inertia = payload[10];
      s.speedDamping = payload[11];
      s.smallForceBoost = payload[12];
      s.smoothing = payload[13];
      s.centring = payload[14];
      memcpy(&s.maxSpeedDegS, payload + 15, 2);
    }
    memcpy(&s.rangeDeg, payload, 2);
    s.strength = payload[2];
    s.damping = payload[3];
    memcpy(&s.maxTorqueCNm, payload + 4, 2);
    s.enabled = payload[6];
    cfg::set(s, &prefs);   // no reply: Volgas asks for the status every 20 ms anyway, and a reply per change
                           // during a fast slider drag helped overload the USB serial (2026-11-30)
  } else if (type == USB_WB_CENTRE) {
    cfg::setCentre(wb::status().rawPos);
    sendWheelbaseStatus();
  } else if (type == USB_WB_GET) {
    sendWheelbaseStatus();
  } else if (type == USB_CAPTURE_START) {
    wb::startCapture();
  } else if (type == USB_CAPTURE_GET && len >= 2) {
    uint16_t first;
    memcpy(&first, payload, 2);
    uint8_t out[3 + 9 * sizeof(wb::CaptureSample)];
    uint8_t count = 0;
    if (wb::captureDone())
      while (count < 9 && first + count < wb::CAPTURE_N) {
        memcpy(out + 3 + count * sizeof(wb::CaptureSample), &wb::capture[first + count], sizeof(wb::CaptureSample));
        count++;
      }
    memcpy(out, &first, 2);
    out[2] = count;
    usbSendFrame(USB_CAPTURE_DATA, out, 3 + count * sizeof(wb::CaptureSample));
  } else if (type >= USB_ODESC_BEGIN && type <= USB_ODESC_ABORT) {
    uint8_t status = BL_BAD_ARG;
    uint32_t next = 0;
    if (type == USB_ODESC_BEGIN && len == 8) {
      uint32_t size, crc;
      memcpy(&size, payload, 4);
      memcpy(&crc, payload + 4, 4);
      status = wb::upd::beginUpdate(size, crc);
    } else if (type == USB_ODESC_DATA && len > 4 && (len - 4) % 8 == 0) {
      uint32_t offset;
      memcpy(&offset, payload, 4);
      status = wb::upd::sendBlock(offset, payload + 4, len - 4, &next);
    } else if (type == USB_ODESC_END) {
      status = wb::upd::endUpdate();
    } else if (type == USB_ODESC_ABORT) {
      wb::upd::abortUpdate();
      status = BL_OK;
    }
    uint8_t a[6] = {type, status};
    memcpy(a + 2, &next, 4);
    usbSendFrame(USB_ODESC_ACK, a, sizeof(a));
  } else if (type >= USB_HUB_OTA_BEGIN && type <= USB_HUB_OTA_ABORT) {
    uint8_t status = hubota::NOT_STARTED;
    if (type == USB_HUB_OTA_BEGIN && len == 36) {
      uint32_t size;
      memcpy(&size, payload, 4);
      status = hubota::begin(size, payload + 4);
    } else if (type == USB_HUB_OTA_DATA && len > 4) {
      uint32_t offset;
      memcpy(&offset, payload, 4);
      status = hubota::data(offset, payload + 4, len - 4);
    } else if (type == USB_HUB_OTA_END) {
      status = hubota::end();
    } else if (type == USB_HUB_OTA_ABORT) {
      hubota::abort();
      status = hubota::OK;
    }
    uint8_t a[6] = {type, status};
    memcpy(a + 2, &hubota::next, 4);
    usbSendFrame(USB_HUB_OTA_ACK, a, sizeof(a));
  } else if (type == USB_BTN_MAP_GET) {
    usbSendFrame(USB_BTN_MAP, btnMap, sizeof(btnMap));
  } else if (type == USB_BTN_MAP_SET) {
    if (len == sizeof(btnMap) && validMap(payload)) {
      memcpy(btnMap, payload, sizeof(btnMap));
      prefs.putBytes("btnmap", btnMap, sizeof(btnMap));
    }
    usbSendFrame(USB_BTN_MAP, btnMap, sizeof(btnMap));   // the map in effect, so the PC can see if it took
  }
}

struct FrameParser {
  enum { WAIT_SYNC0, WAIT_SYNC1, READ_TYPE, READ_LEN, READ_PAYLOAD, READ_CHECKSUM } state = WAIT_SYNC0;
  uint8_t type = 0, len = 0, idx = 0, sum = 0;
  uint8_t payload[255];
  unsigned long lastByteMs = 0;

  bool feed(uint8_t b) {   // true once a whole frame with a good checksum is in
    if (state != WAIT_SYNC0 && millis() - lastByteMs > 100) state = WAIT_SYNC0;
    lastByteMs = millis();
    switch (state) {
      case WAIT_SYNC0: if (b == USB_SYNC0) state = WAIT_SYNC1; break;
      case WAIT_SYNC1: state = (b == USB_SYNC1) ? READ_TYPE : WAIT_SYNC0; break;
      case READ_TYPE: type = b; sum = b; state = READ_LEN; break;
      case READ_LEN:
        len = b; sum += b; idx = 0;
        state = len == 0 ? READ_CHECKSUM : READ_PAYLOAD;
        break;
      case READ_PAYLOAD:
        payload[idx++] = b; sum += b;
        if (idx >= len) state = READ_CHECKSUM;
        break;
      case READ_CHECKSUM:
        state = WAIT_SYNC0;
        return b == sum;
    }
    return false;
  }
};
FrameParser cdcParser, hidParser;

void pollUsb() {
  while (USBSerial.available()) {
    uint8_t b = USBSerial.read();
    cdcBytesIn++;
    cdcLastInMs = millis();
    if (cdcParser.feed(b)) {
      cdcFramesIn++;
      volgasSeen = true;
      replyOnHid = false;
      handleUsbFrame(cdcParser.type, cdcParser.payload, cdcParser.len);
    }
  }
  uint8_t buf[256];
  size_t n;
  while ((n = Wheel.readVolgas(buf, sizeof(buf))) > 0) {
    for (size_t i = 0; i < n; i++) {
      if (hidParser.feed(buf[i])) {
        hidFramesIn++;
        volgasSeen = true;
        replyOnHid = true;
        volgasHidMs = millis();
        handleUsbFrame(hidParser.type, hidParser.payload, hidParser.len);
      }
    }
  }
  flushDash();
}

void setup() {
  // The 2 s debug report (~700 bytes at 115200 baud) blocked the loop ~58 ms with the default small TX buffer:
  // no steering reports or USB handling meanwhile - felt in game as micro drop-outs every 2 s (2026-12-01).
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  rxQueue = xQueueCreate(16, sizeof(RxPacket));

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(LINK_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) Serial.println("ESP-NOW failed to start");
  esp_now_register_recv_cb(onReceive);
  prefs.begin("volgas", false);
  loadButtonMap();
  cfg::load(prefs);
  Serial.printf("hub %s on channel %d\n", WiFi.macAddress().c_str(), LINK_CHANNEL);

  USB.manufacturerName("Sim Rig");
  USB.productName(HUB_PRODUCT_NAME);
  Wheel.begin();
  wb::begin();
  usbdiag::begin();
  hubota::probationBegin();
  USBSerial.onEvent(ARDUINO_USB_CDC_RX_OVERFLOW_EVENT, onCdcEvent);
  // A fast slider drag overloaded the USB serial (2026-11-30): the 64-byte send buffer filled, each write
  // blocked for the default 250 ms, the loop stopped reading, the 256-byte receive buffer overflowed - and
  // once it locked up for good. Bigger receive buffer; a write gives up after a few ms (a cut-off frame
  // fails its checksum on the PC and is simply dropped).
  USBSerial.setRxBufferSize(2048);
  USBSerial.setTxTimeoutMs(5);
  USBSerial.begin(115200);
  USBSerial.enableReboot(true);   // 1200 bps touch -> bootloader, for arduino-cli UploadMode=cdc
  USB.begin();
}

void loop() {
  unsigned long now = millis();
  cfg::saveWhenIdle(prefs);
  hubota::poll(volgasSeen);
  usbdiag::poll(!replyOnHid && volgasOnSerial() && cdcLastShortMs > cdcLastGoodMs);

  // The capture over the debug port too (when the native USB isn't plugged in): 'c' starts it, and once
  // finished it prints CSV lines (pos,vel,lockvel,spring,damp,torque,fresh) between "capture begin/end".
  static bool capturePrintPending = false;
  int debugCmd = Serial.available() ? Serial.read() : -1;
  if (debugCmd == 'c') {
    wb::startCapture();
    capturePrintPending = true;
  }
  if (debugCmd == 'u' || debugCmd == 'U') usbdiag::testCmd = debugCmd;   // test the USB recovery (usb_diag.h)
  if (capturePrintPending && wb::captureDone()) {
    capturePrintPending = false;
    Serial.println("capture begin");
    for (int i = 0; i < wb::CAPTURE_N; i++) {
      const wb::CaptureSample& s = wb::capture[i];
      Serial.printf("%.4f,%.2f,%.2f,%.4f,%.4f,%.4f,%u\n", s.posDeg, s.velDegS, s.lockVelDegS, s.springNm, s.dampNm,
                    s.torqueNm, s.fresh);
    }
    Serial.println("capture end");
  }

  RxPacket p;
  while (xQueueReceive(rxQueue, &p, 0) == pdTRUE) handlePacket(p);

  // millis() now, not the loop's `now`: a packet handled above stamps lastWheelMs later than `now` whenever the
  // clock ticked during the loop, and `now - lastWheelMs` then wrapped to ~49 days -> "lost" -> every button released
  // until the next packet 50 ms later. That was the button flicker since the FFB moved onto the hub (2026-12-05).
  bool wheelLinked = wheelKnown && millis() - lastWheelMs < LINK_WHEEL_TIMEOUT_MS;
  if (!wheelLinked) rawButtons = 0;   // never leave a button held on a lost link
  wheelButtons = mapButtons(rawButtons);

  wb::Status base = wb::status();
  usbdiag::noteTorque(base.torque);
  int16_t steer = 0;
  if (base.state == wb::RUNNING) {
    float x = STEERING_DIRECTION * base.pos / (cfg::get().rangeDeg / 720.0f) * 32767.0f;
    steer = (int16_t)constrain(x, -32767.0f, 32767.0f);
  }
  static uint32_t sentButtons = 0xFFFFFFFF;
  static int16_t sentSteer = 0;
  static unsigned long sentMs = 0;
  static uint32_t loops = 0, hidSends = 0, hidFails = 0;
  loops++;
  // Steering at most every HID_MIN_GAP_US (buttons go at once): every loop made a heavy USB load together with
  // the serial traffic, and TinyUSB's interrupt handler hung (interrupt watchdog reset, 2026-12-01).
  static unsigned long sentUs = 0, lastLoopUs = 0, steerWaitSince = 0;
  unsigned long loopUs = micros();
  if (lastLoopUs && loopUs - lastLoopUs > maxLoopGapUs) maxLoopGapUs = loopUs - lastLoopUs;
  lastLoopUs = loopUs;
  if (steer != sentSteer && !steerWaitSince) steerWaitSince = loopUs;
  bool steerDue = steer != sentSteer && micros() - sentUs >= HID_MIN_GAP_US;
  if (wheelButtons != sentButtons || steerDue) {
    if (Wheel.send(wheelButtons, (uint16_t)(steer + 32768))) {
      sentUs = micros();
      if (steerWaitSince) {
        maxSteerWaitUs = max(maxSteerWaitUs, sentUs - steerWaitSince);
        steerWaitSince = 0;
      }
      sentButtons = wheelButtons;
      sentSteer = steer;
      sentMs = now;
      hidSends++;
    } else {
      hidFails++;
    }
  }
  if (ffb::takeStateDirty()) Wheel.sendState(ffb::stateBits());

  // Tell Volgas about every change (it also gets the state in each wheel
  // status). Only while it has the port open: writing to a closed CDC port
  // blocks for its 250 ms timeout.
  static uint32_t pushedRaw = 0xFFFFFFFF, pushedMapped = 0xFFFFFFFF;
  if (rawButtons != pushedRaw || wheelButtons != pushedMapped) {
    pushedRaw = rawButtons;
    pushedMapped = wheelButtons;
    // Not gated on USBSerial (its "connected" flag depends on how Windows set DTR/RTS): whenever there's room,
    // so Volgas can rely on these and poll only now and then.
    if (replyOnHid ? now - volgasHidMs < 3000 : cdcRoom() >= 13) {
      uint8_t b[8];
      memcpy(b, &rawButtons, 4);
      memcpy(b + 4, &wheelButtons, 4);
      usbSendFrame(USB_BUTTONS, b, sizeof(b));
    }
  }

  // Volgas -> hub: dash frames go on to the wheel, update commands are relayed.
  uint32_t outBefore = packetsOut;
  pollUsb();
  flushVolgasHid();
  static unsigned long lastToWheelMs = 0;
  if (packetsOut != outBefore) lastToWheelMs = now;
  if (wheelKnown && now - lastToWheelMs >= LINK_HEARTBEAT_MS) {
    LinkHeader hb = linkHeader(LINK_HEARTBEAT);
    sendToWheel(&hb, sizeof(hb));
    lastToWheelMs = now;
  }

  static unsigned long lastReportMs = 0;
  if (now - lastReportMs >= 2000) {
    Serial.printf("wheel %s  rssi %d dBm  in %lu  out %lu  send errors %lu  buttons %08lX\n",
                  wheelLinked ? "linked" : "lost", lastRssi, (unsigned long)packetsIn, (unsigned long)packetsOut,
                  (unsigned long)sendErrors, (unsigned long)wheelButtons);
    Serial.printf("wheelbase state %d%s  pos %.3f turns  steer %d  torque %.3f Nm  ffb %02X  cycles %lu  missed positions %lu  CAN frames %lu bus-offs %lu\n",
                  base.state, base.armed ? " armed" : "", base.pos, steer, base.torque, ffb::stateBits(),
                  (unsigned long)base.cycles, (unsigned long)base.failedReads, (unsigned long)base.canFrames,
                  (unsigned long)base.canBusOffs);
    Serial.printf("temperatures: ODESC FETs %.1f C  motor %.1f C  (nan = unknown)  hub up %lu s\n", base.fetTemp,
                  base.motorTemp, now / 1000);
    if (base.armed)
      Serial.printf("motor: max torque %.2f Nm -> current limit %.1f A, Iq asked %.2f A, measured %.2f A, vbus %.2f V\n",
                    cfg::maxTorqueNm(), base.currentLimit, base.iqSetpoint, base.iqMeasured, base.vbus);
    Serial.printf("hub loop %lu/2s  steering reports sent %lu  failed %lu\n", (unsigned long)loops,
                  (unsigned long)hidSends, (unsigned long)hidFails);
    Serial.printf("usb serial: in %lu bytes / %lu frames, out %lu frames (%lu short), write room %d, open %d, dtr %d, "
                  "writes without dtr %lu\n",
                  (unsigned long)cdcBytesIn, (unsigned long)cdcFramesIn, (unsigned long)cdcFramesOut,
                  (unsigned long)cdcShortWrites, cdcRoom(), (int)(bool)USBSerial, (int)tud_cdc_n_connected(0),
                  (unsigned long)cdcDtrLostWrites);
    Serial.printf("volgas link: %s  game controller in %lu frames, out %lu reports, queued %u bytes, dropped %lu out / %lu in\n",
                  replyOnHid ? "game controller" : "usb serial", (unsigned long)hidFramesIn,
                  (unsigned long)hidReportsOut, (unsigned)hidTxLen, (unsigned long)hidTxDropped,
                  (unsigned long)Wheel.volgasRxDropped);
    hidFramesIn = hidReportsOut = 0;
    wb::Status d = wb::takeDiag();
    Serial.printf("worst 2s: no new position for %lu cycles, torque frames not sent %lu, motor loop gap %lu us, "
                  "hub loop gap %lu us, steering change waited %lu us\n",
                  (unsigned long)d.maxStaleRun, (unsigned long)d.torqueTxFails, (unsigned long)d.maxCycleGapUs,
                  maxLoopGapUs, maxSteerWaitUs);
    maxLoopGapUs = maxSteerWaitUs = 0;
    Serial.printf("usb unsticks %lu (cut-off packets %lu), reconnects %lu, game controller send fails %lu\n",
                  (unsigned long)usbdiag::unsticks, (unsigned long)usbdiag::watcherFixes,
                  (unsigned long)usbdiag::recoveries, (unsigned long)usbdiag::fails);
    Serial.printf("usb diag: rx overflows %lu, last byte in %lu ms ago, slowest write %lu ms, flash saves %lu (last %lu ms ago)\n",
                  (unsigned long)cdcRxOverflows, millis() - cdcLastInMs, cdcMaxWriteMs, (unsigned long)cfg::saves,
                  cfg::saves ? now - cfg::lastSaveMs : 0UL);
    cdcMaxWriteMs = 0;
    cdcBytesIn = cdcFramesIn = cdcFramesOut = cdcShortWrites = 0;
    loops = hidSends = hidFails = 0;
    packetsIn = packetsOut = sendErrors = 0;
    lastReportMs = now;
  }

  delay(1);
}
