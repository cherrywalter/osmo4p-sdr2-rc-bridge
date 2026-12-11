// USB side: to the DJI SDR Transmission 2 receiver we are an Android phone.
//
// Stage 1 "phone":     enumerate like an Android phone, answer the Android Open
//                      Accessory (AOA) probe 51, log the strings sent with 52.
// Stage 2 "accessory": on request 53 drop off the bus, come back as 18D1:2D00
//                      and unpack what the receiver sends on the bulk pipe:
//                      55 CC | channel (2) | length u32le | payload
//                      channel 49 57 = DUML control, 4A 57 = video and audio.
// Commands to the camera use the same wrapper on channel 49 57.
#include "usb_link.h"

#include <Arduino.h>
#include <USB.h>

#include "esp32-hal-tinyusb.h"
#include "duml.h"
#include "esp_system.h"
#include "soc/usb_reg.h"
#include "soc/usb_struct.h"

using usblink::logf;

extern "C" uint32_t usb_unknown_bits(void);  // dcd_esp32sx.c

namespace {

constexpr uint8_t kReqGetProtocol = 51;
constexpr uint8_t kReqSendString = 52;
constexpr uint8_t kReqStart = 53;
// Ours, for tools/flash_s3.sh: reboot into the ROM bootloader without buttons.
constexpr uint8_t kReqBootloader = 0xE5;
constexpr uint16_t kBootMagic = 0xB007;
// Ours, for tools/read_log.py: read the log from byte offset wValue.
constexpr uint8_t kReqReadLog = 0xE6;
// Ours: turn Wi-Fi on (same as pressing BOOT while running).
constexpr uint8_t kReqWifiOn = 0xE7;
// Ours: send the read-only gimbal query (same as the button on the web page).
constexpr uint8_t kReqQuery = 0xE8;
// Ours: read the stored capture, byte offset = wIndex << 16 | wValue.
constexpr uint8_t kReqReadRaw = 0xE9;
// Ours: one stick pulse, wValue 0..3 = right, left, up, down (same as the web buttons).
constexpr uint8_t kReqPulse = 0xEA;
// Ours: one raw 25-byte SBUS frame, as if the RC receiver had sent it (bench test).
constexpr uint8_t kReqSbus = 0xEB;
// Ours: read the settings JSON, byte offset = wValue.
constexpr uint8_t kReqSettings = 0xEC;
// Ours: lock the sticks again, as after a reconnect (bench test).
constexpr uint8_t kReqRelock = 0xED;
const char* const kStringNames[] = {"manufacturer", "model", "description", "version", "uri", "serial"};

// Not cleared on a software reset or crash, so the log survives it.
constexpr uint32_t kLogMagic = 0x50C4106A;
__NOINIT_ATTR uint32_t logMagic;
__NOINIT_ATTR size_t logLen;
__NOINIT_ATTR char logText[16 * 1024];

// Capture: records of [ms u32le][len u16le][outer packet], DUML channel only.
constexpr size_t kRawSize = 96 * 1024;
uint8_t* raw = nullptr;
volatile size_t rawLen = 0;
volatile uint32_t rxBytes = 0, avBytes = 0, dumlFrames = 0, badBytes = 0;

// One entry per kind of DUML frame. Only the first few of each kind are stored.
struct Kind {
  uint32_t hash, count;
  uint8_t sender, receiver, flags, cmdSet, cmdId;
  char name[28];
};
constexpr size_t kMaxKinds = 200;
constexpr uint32_t kKeepPerKind = 4, kKeepGimbal = 30;
Kind kinds[kMaxKinds];
volatile size_t kindCount = 0;

// Outer packet being reassembled (USB task only).
uint8_t pkt[8 + 2048];
size_t pktFill = 0;
uint32_t pktSkip = 0;

volatile bool startRequested = false;
volatile bool bootloaderRequested = false;
volatile bool wifiRequested = false;
volatile bool queryRequested = false;
volatile int pulseRequested = -1;
volatile bool relockRequested = false;
volatile uint32_t recordGimbalUntil = 0;  // store every gimbal frame until then
volatile int testReports = -1;  // angles seen since a test movement started, -1 = no test
volatile bool accessory = false;

uint8_t testSbus[25];
volatile bool testSbusReady = false;

int16_t yawTenths = 0, pitchTenths = 0;
volatile uint32_t lastGimbalMs = 0;
// One packet at a time, so a stick value never queues up behind an older one.
volatile bool txPending = false;
volatile uint32_t txStartUs = 0, txCount = 0, txMaxUs = 0;
volatile uint64_t txSumUs = 0;
volatile uint16_t lens = 0;  // 217 = 1x
volatile int modeFamily = -1;  // from the camera, see gimbalMode()
volatile int trackState = -1;  // from the camera: 1 tracking, 0 idle
volatile int recState = -1;  // from the camera: 1 recording, 0 idle
volatile uint32_t trackPushes = 0;  // subject boxes received
char settingsText[2048] = "";
String (*extraDiag)() = nullptr;
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;

bool isGimbal(const duml::Frame& f) { return (f.sender & 0x1F) == 4 || f.cmdSet == 4; }

// Count the frame; true if it is worth storing.
bool registerKind(const duml::Frame& f) {
  char name[sizeof(Kind::name)] = "";
  // 00/99 carries named camera properties: name length at 13, name from 15.
  if (f.cmdSet == 0x00 && f.cmdId == 0x99 && f.payload.size() > 15) {
    size_t n = min((size_t)f.payload[13], min(f.payload.size() - 15, sizeof(name) - 1));
    for (size_t i = 0; i < n; i++) {
      char c = f.payload[15 + i];
      name[i] = isalnum((unsigned char)c) ? c : '_';
    }
    name[n] = 0;
  }
  uint32_t h = 2166136261u;
  auto mix = [&h](uint8_t b) { h = (h ^ b) * 16777619u; };
  mix(f.sender), mix(f.receiver), mix(f.flags), mix(f.cmdSet), mix(f.cmdId);
  for (const char* c = name; *c; c++) mix(*c);
  for (size_t i = 0; i < kindCount; i++) {
    if (kinds[i].hash != h) continue;
    return ++kinds[i].count <= (isGimbal(f) ? kKeepGimbal : kKeepPerKind);
  }
  if (kindCount >= kMaxKinds) return false;
  Kind& k = kinds[kindCount];
  k.hash = h, k.count = 1;
  k.sender = f.sender, k.receiver = f.receiver, k.flags = f.flags, k.cmdSet = f.cmdSet, k.cmdId = f.cmdId;
  strcpy(k.name, name);
  kindCount = kindCount + 1;
  return true;
}

// After a test movement: log the path the gimbal really took, with arrival times.
void watchTest() {
  static int yaw, pitch;
  static uint32_t start;
  static char path[400];
  static size_t used;
  if (testReports < 0) return;
  if (testReports == 0) {
    start = millis();
    used = 0;
  }
  if (testReports == 0 || abs(yawTenths - yaw) >= 5 || abs(pitchTenths - pitch) >= 5) {
    yaw = yawTenths, pitch = pitchTenths;
    used += snprintf(path + used, sizeof(path) - used, " %.2fs %.1f/%.1f", (millis() - start) / 1000.0f, yaw / 10.0f,
                     pitch / 10.0f);
  }
  testReports = testReports + 1;
  bool done = millis() >= recordGimbalUntil;
  if (done || used > sizeof(path) - 40) {
    logf("pan/tilt:%s", path);
    used = 0;
    path[0] = 0;
  }
  if (!done) return;
  logf("test finished, %d reports", testReports);
  testReports = -1;
}

void handleDumlPacket(const uint8_t* packet, size_t len) {
  bool keep = false;
  for (const duml::Frame& f : duml::scanFrames(packet + 8, len - 8)) {
    dumlFrames = dumlFrames + 1;
    keep |= registerKind(f);
    if (isGimbal(f)) {
      lastGimbalMs = millis();
      if (millis() < recordGimbalUntil) keep = true;
    }
    if (f.cmdSet == 0x04 && f.cmdId == 0x05 && f.payload.size() == 50) {
      yawTenths = (int16_t)(f.payload[4] | f.payload[5] << 8);
      pitchTenths = -(int16_t)(f.payload[20] | f.payload[21] << 8);
      int family = f.payload[6] >> 6;  // OpenCine, GimbalModeFamily
      if (family < 3 && family != modeFamily) {
        modeFamily = family;
        static const char* const kFamilies[] = {"Gimbal Lock", "FPV", "Follow or Tilt-Lock"};
        static int modeLogs = 0;  // a flickering mode must not fill the log
        if (++modeLogs <= 40) logf("camera reports mode: %s", kFamilies[family]);
      }
      watchTest();
    }
    // cam_lens_state: value starts at 37 (15 + name + 8), lens position at 14 in it.
    if (f.cmdSet == 0x00 && f.cmdId == 0x99 && f.payload.size() > 52 && f.payload[13] == 14 &&
        !memcmp(&f.payload[15], "cam_lens_state", 14)) {
      lens = f.payload[51] | f.payload[52] << 8;
    }
    // Replies to our camera and mode commands: the first few, and every refusal.
    int kind = f.cmdSet == 0x02 && f.cmdId == 0xB8 ? 0 : f.cmdSet == 0x04 && f.cmdId == 0x4C ? 1 :
               f.cmdSet == 0x02 && f.cmdId == 0xA6 ? 2 :
               f.cmdSet == 0x02 && f.cmdId == 0x02 ? 3 : -1;
    if (kind >= 0 && !f.payload.empty()) {
      static int okLogs[4], badLogs[4];
      if (f.payload[0] ? ++badLogs[kind] <= 20 : ++okLogs[kind] <= 20) {
        logf("reply %02x/%02x: %s (%02x)", f.cmdSet, f.cmdId, f.payload[0] ? "REFUSED" : "ok", f.payload[0]);
      }
    }
    if (f.cmdSet == 0x02 && f.cmdId == 0xA5 && (f.flags & 0x80)) {
      const duml::Bytes& p = f.payload;
      int state = p.size() >= 4 && !p[0] && !p[2] && !p[3] && p[1] <= 1 ? p[1] : -1;
      static int oddLogs = 0;
      if (state < 0 && ++oddLogs <= 5) {
        logf("tracking: unexpected answer, %u bytes, first %02x", (unsigned)p.size(), p.empty() ? 0 : p[0]);
      }
      if (state >= 0 && state != trackState) logf("tracking: camera says %s", state ? "on" : "off");
      if (state >= 0) trackState = state;
    }
    // Camera status, sent unasked: bit 7 of the first byte = recording.
    if (f.cmdSet == 0x02 && f.cmdId == 0x80 && f.payload.size() >= 31) {
      int state = f.payload[0] >> 7;
      if (state != recState) logf("recording: camera says %s", state ? "on" : "off");
      recState = state;
    }
    if (f.cmdSet == 0x02 && f.cmdId == 0x89 && f.payload.size() >= 23) {
      trackPushes = trackPushes + 1;
      static uint32_t lastLog = 0;
      if (trackPushes == 1 || millis() - lastLog > 5000) {
        lastLog = millis();
        float b[4];
        memcpy(b, &f.payload[7], sizeof(b));
        logf("tracking: subject at %.2f %.2f, size %.2f x %.2f (%lu)", b[0], b[1], b[2], b[3], (unsigned long)trackPushes);
      }
    }
    if (f.cmdSet == 0x04 && f.cmdId == 0x50) {
      keep = true;
      char hex[3 * 40 + 1] = "";
      for (size_t i = 0; i < f.payload.size() && i < 40; i++) sprintf(hex + 3 * i, "%02x ", f.payload[i]);
      logf("gimbal 04/50 from %02x flags=%02x seq=%u: %s", f.sender, f.flags, f.seq, hex);
    }
  }
  if (!keep || !raw || rawLen + 6 + len > kRawSize) return;
  uint32_t t = millis();
  uint16_t n = len;
  memcpy(raw + rawLen, &t, 4);
  memcpy(raw + rawLen + 4, &n, 2);
  memcpy(raw + rawLen + 6, packet, len);
  rawLen = rawLen + 6 + len;
}

// Reassemble outer packets from the bulk stream; video and audio are skipped.
void feed(const uint8_t* d, size_t n) {
  while (n) {
    if (pktSkip) {
      size_t k = min((size_t)pktSkip, n);
      pktSkip -= k, d += k, n -= k;
      continue;
    }
    if (pktFill < 8) {
      pkt[pktFill++] = *d++, n--;
      if ((pktFill == 1 && pkt[0] != 0x55) || (pktFill == 2 && pkt[1] != 0xCC)) {
        badBytes = badBytes + 1;
        static uint32_t lastLog = 0;
        if (badBytes == 1 || millis() - lastLog > 10000) {
          lastLog = millis();
          logf("stream: out of sync");
        }
        pktFill = pkt[pktFill - 1] == 0x55 ? 1 : 0;
        pkt[0] = 0x55;
      }
      if (pktFill < 8) continue;
      uint32_t len;
      memcpy(&len, pkt + 4, 4);
      bool isDuml = pkt[2] == 0x49 && pkt[3] == 0x57;
      if (len > 1024 * 1024) {
        badBytes = badBytes + 8;
        pktFill = 0;
      } else if (!isDuml || len == 0 || len > sizeof(pkt) - 8) {
        avBytes = avBytes + len;
        pktSkip = len;
        pktFill = 0;
      }
      continue;
    }
    uint32_t len;
    memcpy(&len, pkt + 4, 4);
    size_t k = min((size_t)(8 + len - pktFill), n);
    memcpy(pkt + pktFill, d, k);
    pktFill += k, d += k, n -= k;
    if (pktFill == 8 + len) {
      handleDumlPacket(pkt, pktFill);
      pktFill = 0;
    }
  }
}

// What the USB hardware looks like right now, to explain a stalled link.
void logRegisters(const char* why) {
  auto& in0 = USB0.in_ep_reg[0];
  auto& in1 = USB0.in_ep_reg[1];
  auto& out0 = USB0.out_ep_reg[0];
  auto& out1 = USB0.out_ep_reg[1];
  logf("usb regs (%s), unknown bits %lu", why, (unsigned long)usb_unknown_bits());
  logf(" sts %08lx msk %08lx rst %08lx ahb %08lx rxstat %08lx rxfsiz %08lx", USB0.gintsts, USB0.gintmsk, USB0.grstctl,
       USB0.gahbcfg, USB0.grxstsr, USB0.grxfsiz);
  logf(" dcfg %08lx dctl %08lx dsts %08lx daint %08lx/%08lx empty %08lx pcg %08lx", USB0.dcfg, USB0.dctl, USB0.dsts,
       USB0.daint, USB0.daintmsk, USB0.dtknqr4_fifoemptymsk, USB0.pcgctrl);
  logf(" in0 %08lx int %08lx siz %08lx | in1 %08lx int %08lx siz %08lx free %08lx fifo %08lx", in0.diepctl, in0.diepint,
       in0.dieptsiz, in1.diepctl, in1.diepint, in1.dieptsiz, in1.dtxfsts, USB0.dieptxf[0]);
  logf(" out0 %08lx int %08lx siz %08lx | out1 %08lx int %08lx siz %08lx", out0.doepctl, out0.doepint, out0.doeptsiz,
       out1.doepctl, out1.doepint, out1.doeptsiz);
}

// Leave the bus long enough for the host to notice, then enumerate again.
void becomeAccessory() {
  tud_disconnect();
  accessory = true;
  pktFill = pktSkip = 0;
  txPending = false;
  trackState = -1;
  recState = -1;
  delay(300);
  logf("=== stage: accessory 18D1:2D00 ===");
  tud_connect();
}

// One vendor interface FF/FF/00 with bulk IN + OUT, as Android uses for AOA.
uint16_t loadDescriptor(uint8_t* dst, uint8_t* itf) {
  uint8_t ep = tinyusb_get_free_duplex_endpoint();
  if (!ep) return 0;
  const uint8_t desc[] = {
      9, TUSB_DESC_INTERFACE, *itf, 0, 2, 0xFF, 0xFF, 0x00, 0,
      7, TUSB_DESC_ENDPOINT, ep, TUSB_XFER_BULK, 64, 0, 0,
      7, TUSB_DESC_ENDPOINT, (uint8_t)(0x80 | ep), TUSB_XFER_BULK, 64, 0, 0,
  };
  *itf += 1;
  memcpy(dst, desc, sizeof(desc));
  return sizeof(desc);
}

// Runs in the system event task, whose stack is too small for logf: only take notes.
volatile uint32_t usbNotes[8];  // event id in the low byte, ms above it
volatile uint32_t usbNoteCount = 0;

void onUsbEvent(void*, esp_event_base_t base, int32_t id, void*) {
  if (base != ARDUINO_USB_EVENTS) return;
  if (id == ARDUINO_USB_STARTED_EVENT) txPending = false;
  usbNotes[usbNoteCount % 8] = millis() << 8 | (uint8_t)id;
  usbNoteCount = usbNoteCount + 1;
}

void logUsbNotes() {
  static uint32_t done = 0;
  if (usbNoteCount - done > 8) done = usbNoteCount - 8;
  for (; done != usbNoteCount; done++) {
    uint32_t note = usbNotes[done % 8];
    const char* text = "?";
    switch (note & 0xFF) {
      case ARDUINO_USB_STARTED_EVENT: text = "host configured us"; break;
      case ARDUINO_USB_STOPPED_EVENT: text = "host gone"; break;
      case ARDUINO_USB_SUSPEND_EVENT: text = "suspended"; break;
      case ARDUINO_USB_RESUME_EVENT: text = "resumed"; break;
    }
    logf("usb: %s (at %lu)", text, (unsigned long)(note >> 8));
  }
}

}  // namespace

// Replaces the core's weak callback so the identity can change at runtime.
extern "C" uint8_t const* tud_descriptor_device_cb(void) {
  static tusb_desc_device_t d = {
      .bLength = sizeof(tusb_desc_device_t),
      .bDescriptorType = TUSB_DESC_DEVICE,
      .bcdUSB = 0x0200,
      .bDeviceClass = 0,
      .bDeviceSubClass = 0,
      .bDeviceProtocol = 0,
      .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
      .idVendor = 0x18D1,
      .idProduct = 0x4EE1,
      .bcdDevice = 0x0100,
      .iManufacturer = 1,
      .iProduct = 2,
      .iSerialNumber = 3,
      .bNumConfigurations = 1,
  };
  d.idProduct = accessory ? 0x2D00 : 0x4EE1;
  return (uint8_t const*)&d;
}

extern "C" bool tinyusb_vendor_control_request_cb(uint8_t rhport, uint8_t stage,
                                                  tusb_control_request_t const* r) {
  static uint8_t data[256];
  static const uint16_t kProtocol = 2;
  bool in = r->bmRequestType_bit.direction == TUSB_DIR_IN;

  if (stage == CONTROL_STAGE_SETUP) {
    static uint32_t probes = 0;  // repeated probes must not fill the log
    bool quiet = r->bRequest == kReqGetProtocol && ++probes > 5;
    if (r->bRequest != kReqSendString && r->bRequest != kReqReadLog && r->bRequest != kReqReadRaw &&
        r->bRequest != kReqSbus && r->bRequest != kReqSettings && !quiet) {
      logf("ctrl: %s type=%02x req=%u val=%04x idx=%04x len=%u", in ? "IN " : "OUT", r->bmRequestType,
           r->bRequest, r->wValue, r->wIndex, r->wLength);
    }
    if (in && r->bRequest == kReqGetProtocol) {
      return tud_control_xfer(rhport, r, (void*)&kProtocol, sizeof(kProtocol));
    }
    if (in && r->bRequest == kReqReadLog) {
      size_t off = r->wValue < logLen ? r->wValue : logLen;
      size_t n = min((size_t)r->wLength, logLen - off);
      return tud_control_xfer(rhport, r, logText + off, n);
    }
    if (in && r->bRequest == kReqSettings) {
      size_t len = strlen(settingsText), off = min((size_t)r->wValue, len);
      return tud_control_xfer(rhport, r, settingsText + off, min((size_t)r->wLength, len - off));
    }
    if (in && raw && r->bRequest == kReqReadRaw) {
      size_t off = min((size_t)r->wIndex << 16 | r->wValue, (size_t)rawLen);
      return tud_control_xfer(rhport, r, raw + off, min((size_t)r->wLength, rawLen - off));
    }
    if (!in && r->wLength == 0 && r->bRequest == kReqStart) return tud_control_status(rhport, r);
    if (!in && r->wLength == 0 && (r->bRequest == kReqWifiOn || r->bRequest == kReqQuery || r->bRequest == kReqRelock ||
                                      (r->bRequest == kReqPulse && r->wValue < 15))) {
      return tud_control_status(rhport, r);
    }
    if (!in && r->wLength == 0 && r->bRequest == kReqBootloader && r->wValue == kBootMagic) {
      return tud_control_status(rhport, r);
    }
    if (!in && r->wLength > 0 && r->wLength < sizeof(data)) {
      memset(data, 0, sizeof(data));
      return tud_control_xfer(rhport, r, data, r->wLength);
    }
    return false;  // unknown request: stall, like a phone
  }
  if (stage == CONTROL_STAGE_DATA && !in) {
    if (r->bRequest == kReqSbus) {
      if (r->wLength == sizeof(testSbus) && !testSbusReady) {
        memcpy(testSbus, data, sizeof(testSbus));
        testSbusReady = true;
      }
    } else if (r->bRequest == kReqSendString) {
      logf("aoa: %s = \"%s\"", r->wIndex < 6 ? kStringNames[r->wIndex] : "string?", (char*)data);
    } else {
      char hex[3 * 32 + 1] = "";
      for (int i = 0; i < r->wLength && i < 32; i++) sprintf(hex + 3 * i, "%02x ", data[i]);
      logf("ctrl: data %s", hex);
    }
  }
  if (stage == CONTROL_STAGE_ACK && !in) {
    if (r->bRequest == kReqStart) startRequested = true;
    if (r->bRequest == kReqWifiOn) wifiRequested = true;
    if (r->bRequest == kReqQuery) queryRequested = true;
    if (r->bRequest == kReqRelock) relockRequested = true;
    if (r->bRequest == kReqPulse && pulseRequested < 0) pulseRequested = r->wValue & 31;
    if (r->bRequest == kReqBootloader && r->wValue == kBootMagic) bootloaderRequested = true;
  }
  return true;
}

extern "C" void tud_vendor_tx_cb(uint8_t, uint32_t) {
  if (!txPending) return;
  uint32_t us = micros() - txStartUs;
  txSumUs = txSumUs + us;
  txCount = txCount + 1;
  if (us > txMaxUs) txMaxUs = us;
  txPending = false;
}

extern "C" void tud_vendor_rx_cb(uint8_t itf) {
  uint8_t buf[64];
  while (uint32_t n = tud_vendor_n_read(itf, buf, sizeof(buf))) {
    if (rxBytes == 0) logf("first data from the receiver");
    rxBytes = rxBytes + n;
    feed(buf, n);
  }
}

namespace usblink {

void logf(const char* fmt, ...) {
  char line[256];
  int n = snprintf(line, sizeof(line), "[%7lu] ", (unsigned long)millis());
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line + n, sizeof(line) - n, fmt, ap);
  va_end(ap);
  Serial.println(line);
  size_t len = strlen(line);
  portENTER_CRITICAL(&logMux);
  if (logLen + len + 2 < sizeof(logText)) {
    memcpy(logText + logLen, line, len);
    logLen += len;
    logText[logLen++] = '\n';
    logText[logLen] = 0;
  }
  portEXIT_CRITICAL(&logMux);
}

void begin() {
  if (logMagic != kLogMagic || logLen >= sizeof(logText)) {
    logLen = 0;
    logText[0] = 0;
    logMagic = kLogMagic;
  }
  logf("=== boot, reset reason %d, stage: phone 18D1:4EE1 ===", (int)esp_reset_reason());

  raw = (uint8_t*)malloc(kRawSize);
  if (!raw) logf("raw buffer allocation failed");

  USB.onEvent(onUsbEvent);
  USB.manufacturerName("Google");
  USB.productName("Pixel");
  USB.serialNumber("SDR2SNIFFER01");
  USB.webUSB(false);
  tinyusb_enable_interface(USB_INTERFACE_VENDOR, 9 + 7 + 7, loadDescriptor);
  USB.begin();
}

void loop(bool mayRestart) {
  logUsbNotes();
  if (bootloaderRequested) {
    Serial.println("bootloader requested");
    delay(50);
    usb_persist_restart(RESTART_BOOTLOADER);
  }
  if (startRequested) {
    startRequested = false;
    logf("aoa: START received -> re-enumerate as accessory");
    delay(50);
    becomeAccessory();
  }
  static int lastState = -1;
  int state = (tud_connected() ? 1 : 0) | (tud_mounted() ? 2 : 0) | (tud_suspended() ? 4 : 0);
  if (state != lastState) {
    lastState = state;
    logf("usb state: connected=%d mounted=%d suspended=%d", state & 1, (state >> 1) & 1, state >> 2);
  }
  // A packet nobody fetches: note why, then start over instead of hanging forever.
  static uint32_t freeAt = 0;
  static bool noted = false;
  uint32_t now = millis();
  if (!txPending || !accessory || !tud_mounted() || tud_suspended()) freeAt = now, noted = false;
  if (!noted && now - freeAt > 2000) {
    noted = true;
    logRegisters("packet waiting 2 s");
  }
  // For 20 ms, because a genuine reset also clears the address for a moment.
  static uint32_t addressAt = 0;
  if (!tud_mounted() || tud_suspended() || (USB0.dcfg & USB_DEVADDR_M)) addressAt = now;
  bool dead = now - addressAt > 20;
  if (dead || now - freeAt > 10000) {
    logRegisters(dead ? "address lost" : "packet waiting 10 s");
    logf("usb stalled -> restart");
    tud_disconnect();
    delay(300);
    ESP.restart();
  }

  // Receiver gone, or never there: start over as a phone. The log is kept.
  static uint32_t mountedAt = 0;
  static bool everMounted = false;
  if (tud_mounted() && !tud_suspended()) mountedAt = millis(), everMounted = true;
  bool lost = accessory && millis() - mountedAt > 10000;
  bool never = !everMounted && mayRestart && millis() > 30000;
  if (lost || never) {
    logf("no host for %d s -> restart", lost ? 10 : 30);
    tud_disconnect();
    delay(300);
    ESP.restart();
  }
}

bool connected() { return accessory && tud_mounted() && !tud_suspended(); }
bool gimbalSeen() { return lastGimbalMs && millis() - lastGimbalMs < 5000; }
float yaw() { return yawTenths / 10.0f; }
float pitch() { return pitchTenths / 10.0f; }
bool trackAnswered() { return trackState >= 0; }
int tracking() { return trackState; }
int gimbalMode() { return modeFamily; }
int recording() { return recState; }
float zoom() { return lens / 217.0f; }
void publishSettings(const String& json) { strlcpy(settingsText, json.c_str(), sizeof(settingsText)); }
bool testRunning() { return testReports >= 0 && millis() < recordGimbalUntil; }
void recordGimbal(uint32_t ms) {
  testReports = 0;
  recordGimbalUntil = millis() + ms;
}

// Wrap one DUML frame and hand it to the receiver.
bool sendFrame(duml::Frame f) {
  static uint16_t seq = 0x5300;
  if (txPending || !connected()) return false;
  f.seq = ++seq;
  duml::Bytes body = duml::encode(f);
  uint8_t out[64] = {0x55, 0xCC, 0x49, 0x57, (uint8_t)body.size(), 0, 0, 0};
  size_t len = 8 + body.size();
  if (len > sizeof(out) || tud_vendor_write_available() < len) return false;
  memcpy(out + 8, body.data(), body.size());
  txStartUs = micros();
  txPending = true;
  bool ok = tud_vendor_write(out, len) == len;
  tud_vendor_flush();
  return ok;
}

void txLatency(uint32_t* avgUs, uint32_t* maxUs) {
  *avgUs = txCount ? txSumUs / txCount : 0;
  *maxUs = txMaxUs;
}

void logStats() {
  logf("stats: rx %lu, duml frames %lu, kinds %u, bad %lu, raw %u, unknown usb bits %lu", (unsigned long)rxBytes,
       (unsigned long)dumlFrames, (unsigned)kindCount, (unsigned long)badBytes, (unsigned)rawLen,
       (unsigned long)usb_unknown_bits());
}

void setExtraDiag(String (*fn)()) { extraDiag = fn; }

String diagText() {
  String page;
  page.reserve(logLen + 80 * kindCount + 400);
  char line[160];
  snprintf(line, sizeof(line), "firmware " FW_VERSION ", uptime %lu ms, rx %lu, video/audio %lu, duml frames %lu, bad %lu, raw %u/%u\n\n",
           (unsigned long)millis(), (unsigned long)rxBytes, (unsigned long)avBytes, (unsigned long)dumlFrames,
           (unsigned long)badBytes, (unsigned)rawLen, (unsigned)kRawSize);
  page += line;
  uint32_t avg, peak;
  txLatency(&avg, &peak);
  snprintf(line, sizeof(line), "usb send: %lu packets, wait avg %.1f ms, max %.1f ms, unknown bits %lu\n",
           (unsigned long)txCount, avg / 1000.0f, peak / 1000.0f, (unsigned long)usb_unknown_bits());
  page += line;
  page += extraDiag ? extraDiag() : String();
  page += "\n";
  page += logText;
  page += "\n";
  for (size_t i = 0; i < kindCount; i++) {
    const Kind& k = kinds[i];
    snprintf(line, sizeof(line), "%02x->%02x f=%02x %02x/%02x x%lu %s\n", k.sender, k.receiver, k.flags, k.cmdSet,
             k.cmdId, (unsigned long)k.count, k.name);
    page += line;
  }
  return page;
}

const uint8_t* capture(size_t* len) {
  *len = raw ? rawLen : 0;
  return raw;
}

bool takeWifiRequest() {
  bool v = wifiRequested;
  wifiRequested = false;
  return v;
}
bool takeQueryRequest() {
  bool v = queryRequested;
  queryRequested = false;
  return v;
}
bool takeRelockRequest() {
  bool v = relockRequested;
  relockRequested = false;
  return v;
}
int takePulseRequest() {
  int v = pulseRequested;
  pulseRequested = -1;
  return v;
}
void requestQuery() { queryRequested = true; }
void requestPulse(int dir) { pulseRequested = dir & 31; }
bool takeTestSbus(uint8_t out[25]) {
  if (!testSbusReady) return false;
  memcpy(out, testSbus, sizeof(testSbus));
  testSbusReady = false;
  return true;
}

}  // namespace usblink
