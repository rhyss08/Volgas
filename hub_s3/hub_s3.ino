#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include "USB.h"
#include "USBCDC.h"
#include "volgas_link.h"
#include "wheel_hid.h"
#include "wheelbase.h"

// ==========================================
//   ESP32-S3 HUB (N16R8 DevKitC-1, 2026-11-13)
// ==========================================
// The rig's USB device on the PC side (see CLAUDE.md "Planned architecture:
// one-device hub"). This first version does the wireless half:
//   - Volgas talks to it over USB serial exactly as it talked to the dash
//     (same VID:PID, same esp32_dash_protocol.h frames); each complete
//     frame is forwarded to the wheel over ESP-NOW (volgas_link.h).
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
#define USB_WHEEL_STATUS 0x51  // hub -> PC: uint8 linked, uint8 model, uint16 fw, uint8 buttons, int8 rssi, uint32 raw, uint32 mapped
#define USB_BTN_MAP   0x52   // hub -> PC: uint8 map[32] (the map in effect)
#define USB_BUTTONS   0x53   // hub -> PC: uint32 raw, uint32 mapped; sent on every change
#define USB_WB_GET    0x47   // PC -> hub: asks for USB_WB_STATUS
#define USB_WB_SET    0x48   // PC -> hub: uint16 range deg, uint8 strength %, uint8 damping %, uint16 max torque 1/100 Nm,
                             //            uint8 forces on; stored, then answered with USB_WB_STATUS
#define USB_WB_CENTRE 0x49   // PC -> hub: the wheel's position now is straight ahead; answered with USB_WB_STATUS
#define USB_WB_STATUS 0x54   // hub -> PC (38 bytes): the settings as above, uint8 state (0 searching, 1 calibrating, 2 running,
                             //            3 fault), uint8 motor on, float angle deg, float torque Nm, uint8 PID state
                             //            bits, int32 errors: board, axis, motor, encoder, controller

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
  size_t n = USBSerial.write(frame, 5 + len);
  cdcFramesOut++;
  if (n != 5u + len) cdcShortWrites++;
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
  uint8_t p[38];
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
  usbSendFrame(USB_WB_STATUS, p, sizeof(p));
}

void handleUsbFrame(uint8_t type, const uint8_t* payload, uint8_t len) {
  if (type < 0x40) {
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
    uint8_t s[14] = {(uint8_t)linked, helloSeen ? lastHello.modelId : (uint8_t)0, 0, 0,
                     helloSeen ? lastHello.buttonCount : (uint8_t)0, (uint8_t)lastRssi};
    uint16_t fw = helloSeen ? lastHello.fwVersion : 0;
    memcpy(s + 2, &fw, 2);
    memcpy(s + 6, &rawButtons, 4);
    memcpy(s + 10, &wheelButtons, 4);
    usbSendFrame(USB_WHEEL_STATUS, s, sizeof(s));
  } else if (type == USB_WB_SET && len >= 7) {
    WheelSettings s;
    memcpy(&s.rangeDeg, payload, 2);
    s.strength = payload[2];
    s.damping = payload[3];
    memcpy(&s.maxTorqueCNm, payload + 4, 2);
    s.enabled = payload[6];
    cfg::set(s, &prefs);
    sendWheelbaseStatus();
  } else if (type == USB_WB_CENTRE) {
    cfg::setCentre(wb::status().rawPos);
    sendWheelbaseStatus();
  } else if (type == USB_WB_GET) {
    sendWheelbaseStatus();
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

void pollUsb() {
  static enum { WAIT_SYNC0, WAIT_SYNC1, READ_TYPE, READ_LEN, READ_PAYLOAD, READ_CHECKSUM } state = WAIT_SYNC0;
  static uint8_t type, len, idx, sum;
  static uint8_t payload[255];
  static unsigned long lastByteMs = 0;
  if (state != WAIT_SYNC0 && millis() - lastByteMs > 100) state = WAIT_SYNC0;
  while (USBSerial.available()) {
    uint8_t b = USBSerial.read();
    cdcBytesIn++;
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
        if (b == sum) {
          cdcFramesIn++;
          handleUsbFrame(type, payload, len);
        }
        state = WAIT_SYNC0;
        break;
    }
  }
  flushDash();
}

void setup() {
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
  USB.productName("Volgas VG15");
  Wheel.begin();
  wb::begin();
  USBSerial.begin(115200);
  USBSerial.enableReboot(true);   // 1200 bps touch -> bootloader, for arduino-cli UploadMode=cdc
  USB.begin();
}

void loop() {
  unsigned long now = millis();

  RxPacket p;
  while (xQueueReceive(rxQueue, &p, 0) == pdTRUE) handlePacket(p);

  bool wheelLinked = wheelKnown && now - lastWheelMs < LINK_WHEEL_TIMEOUT_MS;
  if (!wheelLinked) rawButtons = 0;   // never leave a button held on a lost link
  wheelButtons = mapButtons(rawButtons);

  wb::Status base = wb::status();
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
  if (wheelButtons != sentButtons || steer != sentSteer) {
    if (Wheel.send(wheelButtons, steer)) {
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
    if (USBSerial) {
      uint8_t b[8];
      memcpy(b, &rawButtons, 4);
      memcpy(b + 4, &wheelButtons, 4);
      usbSendFrame(USB_BUTTONS, b, sizeof(b));
    }
  }

  // Volgas -> hub: dash frames go on to the wheel, update commands are relayed.
  uint32_t outBefore = packetsOut;
  pollUsb();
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
    Serial.printf("wheelbase state %d%s  pos %.3f turns  steer %d  torque %.3f Nm  ffb %02X  cycles %lu  failed reads %lu\n",
                  base.state, base.armed ? " armed" : "", base.pos, steer, base.torque, ffb::stateBits(),
                  (unsigned long)base.cycles, (unsigned long)base.failedReads);
    if (base.armed)
      Serial.printf("motor: max torque %.2f Nm -> limit asked %.1f A, ODESC limit %.1f A, Iq asked %.2f A, measured %.2f A, vbus %.2f V\n",
                    cfg::maxTorqueNm(), cfg::currentLimitA(), base.currentLimit, base.iqSetpoint, base.iqMeasured,
                    base.vbus);
    Serial.printf("hub loop %lu/2s  steering reports sent %lu  failed %lu\n", (unsigned long)loops,
                  (unsigned long)hidSends, (unsigned long)hidFails);
    Serial.printf("usb serial: in %lu bytes / %lu frames, out %lu frames (%lu short), write room %d, open %d\n",
                  (unsigned long)cdcBytesIn, (unsigned long)cdcFramesIn, (unsigned long)cdcFramesOut,
                  (unsigned long)cdcShortWrites, USBSerial.availableForWrite(), (int)(bool)USBSerial);
    cdcBytesIn = cdcFramesIn = cdcFramesOut = cdcShortWrites = 0;
    loops = hidSends = hidFails = 0;
    packetsIn = packetsOut = sendErrors = 0;
    lastReportMs = now;
  }

  delay(1);
}
