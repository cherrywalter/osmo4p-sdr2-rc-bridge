#include "duml.h"

#include <string.h>

namespace duml {

// Reflected CRC-8, init 0x77, poly 0x8C (header bytes 0..2).
uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t c = 0x77;
  for (size_t i = 0; i < len; i++) {
    c ^= data[i];
    for (int b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0x8C : c >> 1;
  }
  return c;
}

// Reflected CRC-16, init 0x3692, poly 0x8408 (whole frame minus trailing CRC).
uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t c = 0x3692;
  for (size_t i = 0; i < len; i++) {
    c ^= data[i];
    for (int b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0x8408 : c >> 1;
  }
  return c;
}

Bytes encode(const Frame& f) {
  const size_t total = 13 + f.payload.size();
  Bytes b;
  b.reserve(total);
  b.push_back(0x55);
  b.push_back(total & 0xFF);
  b.push_back((1 << 2) | ((total >> 8) & 0x03));
  b.push_back(crc8(b.data(), 3));
  b.push_back(f.sender);
  b.push_back(f.receiver);
  b.push_back(f.seq & 0xFF);
  b.push_back(f.seq >> 8);
  b.push_back(f.flags);
  b.push_back(f.cmdSet);
  b.push_back(f.cmdId);
  b.insert(b.end(), f.payload.begin(), f.payload.end());
  uint16_t c = crc16(b.data(), b.size());
  b.push_back(c & 0xFF);
  b.push_back(c >> 8);
  return b;
}

Bytes packString(const char* s) {
  size_t n = strlen(s);
  Bytes b;
  b.push_back(static_cast<uint8_t>(n));
  b.insert(b.end(), s, s + n);
  return b;
}

std::vector<Frame> scanFrames(const uint8_t* raw, size_t n, size_t* consumed) {
  std::vector<Frame> out;
  size_t i = 0;
  size_t lastEnd = 0;
  while (i + 13 <= n) {
    if (raw[i] != 0x55) {
      i++;
      continue;
    }
    size_t total = raw[i + 1] | ((raw[i + 2] & 0x03) << 8);
    if ((raw[i + 2] >> 2) != 1 || total < 13 || i + total > n ||
        crc8(raw + i, 3) != raw[i + 3]) {
      i++;
      continue;
    }
    size_t end = i + total;
    uint16_t got = raw[end - 2] | (raw[end - 1] << 8);
    if (crc16(raw + i, total - 2) != got) {
      i++;
      continue;
    }
    Frame f;
    f.sender = raw[i + 4];
    f.receiver = raw[i + 5];
    f.seq = raw[i + 6] | (raw[i + 7] << 8);
    f.flags = raw[i + 8];
    f.cmdSet = raw[i + 9];
    f.cmdId = raw[i + 10];
    f.payload.assign(raw + i + 11, raw + end - 2);
    out.push_back(std::move(f));
    lastEnd = end;
    i = end;
  }
  if (consumed) {
    // Keep a possibly incomplete trailing frame for the next notification.
    size_t keepFrom = lastEnd;
    for (size_t j = lastEnd; j < n; j++) {
      if (raw[j] == 0x55) {
        keepFrom = j;
        break;
      }
      keepFrom = j + 1;
    }
    *consumed = keepFrom;
  }
  return out;
}

// ---------------------------------------------------------------- builders
static Frame make(uint8_t rx, uint8_t flags, uint8_t set, uint8_t cmd, Bytes payload,
                  uint16_t seq = 0) {
  Frame f;
  f.receiver = rx;
  f.flags = flags;
  f.cmdSet = set;
  f.cmdId = cmd;
  f.payload = std::move(payload);
  f.seq = seq;
  return f;
}

Frame sessionWake() { return make(kRxSession, kFlagRequest, 0x00, 0x2B, {0x04, 0x00}, 0x802B); }
Frame sessionKeepalive() { return make(kRxSession, kFlagRequest, 0x00, 0x2B, {0x01, 0x01}, 0x802B); }

Frame setPairingPin(const char* identifier, const char* pin) {
  Bytes p = packString(identifier);
  Bytes q = packString(pin);
  p.insert(p.end(), q.begin(), q.end());
  return make(kRxWifi, kFlagRequest, 0x07, 0x45, p, 0x8092);
}

Frame pairApprovalAck(uint16_t seq) { return make(kRxWifi, kFlagResponse, 0x07, 0x46, {0x00}, seq); }
Frame wake5310() { return make(kRx1C, kFlagRequest, 0x53, 0x10, {0, 0, 0, 0}, 0x8053); }
Frame getWifiSsid() { return make(kRxWifi, kFlagRequest, 0x07, 0x07, {}, 0x8007); }
Frame getWifiPassword() { return make(kRxWifi, kFlagRequest, 0x07, 0x0E, {}, 0x800E); }

Frame appDeviceInfo() {
  Bytes b(62, 0);  // "\0APP" + 37*00 + 02 + 8*00 + 02 08 + 10*00
  b[1] = 0x41;
  b[2] = 0x50;
  b[3] = 0x50;
  b[41] = 0x02;
  b[50] = 0x02;
  b[51] = 0x08;
  return make(kRxDm368DeviceInfo, kFlagAck80, 0x00, 0x81, b);
}

Frame appPresence() {
  return make(kRxDm368Presence, kFlagRequest, 0x00, 0x88,
              {0x17, 0x00, 0x46, 0x23, 0x7C, 0x41, 0x50, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02});
}

Frame gimbalInit() { return make(kRxGimbalInit, kFlagRequest, 0x03, 0xDA, {0x05, 0xFF, 0xFF, 0xFF, 0xFF}); }

Frame liveViewEnable() {
  return make(kRxLiveViewPocket, kFlagRequest, 0x09, 0xA8,
              {0x00, 0x04, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
}

// 0x04/0x01, notify, no ACK. axis0 = tilt (up = max), axis1 = pan (right = max).
Frame gimbalStick(uint16_t tiltAxis, uint16_t panAxis) {
  if (tiltAxis < kStickMin) tiltAxis = kStickMin;
  if (tiltAxis > kStickMax) tiltAxis = kStickMax;
  if (panAxis < kStickMin) panAxis = kStickMin;
  if (panAxis > kStickMax) panAxis = kStickMax;
  return make(kRxGimbal, kFlagNotify, 0x04, 0x01,
              {static_cast<uint8_t>(tiltAxis & 0xFF), static_cast<uint8_t>(tiltAxis >> 8), 0x00, 0x00,
               static_cast<uint8_t>(panAxis & 0xFF), static_cast<uint8_t>(panAxis >> 8), 0x00, 0x80,
               0x22, 0x00});
}

Frame gimbalRecenter() { return make(kRxGimbal, kFlagRequest, 0x04, 0x4C, {0xFE, 0x08}); }
Frame gimbalFlip() { return make(kRxGimbal, kFlagRequest, 0x04, 0x4C, {0xFE, 0x09}); }
Frame gimbalFollowFamily() { return make(kRxGimbal, kFlagRequest, 0x04, 0x4C, {0x02, 0x08}); }
Frame gimbalFpv() { return make(kRxGimbal, kFlagRequest, 0x04, 0x4C, {0x01, 0x08}); }
Frame gimbalDirectionLock() { return make(kRxGimbal, kFlagRequest, 0x04, 0x4C, {0x00, 0x08}); }
Frame setGimbalTiltLock(bool locked) {
  return make(kRxGimbal, kFlagRequest, 0x04, 0x50, {0x00, 0x04, 0x01, static_cast<uint8_t>(locked ? 1 : 0)});
}
Frame cameraZoomRate(int speed, bool in) {
  if (speed < 1) speed = 1;
  if (speed > 7) speed = 7;
  return make(kRxCamera, kFlagRequest, 0x02, 0xB8,
              {0x01, static_cast<uint8_t>(0x47 + speed), static_cast<uint8_t>(in ? 1 : 0), 0x00});
}
Frame cameraZoomStop() { return make(kRxCamera, kFlagRequest, 0x02, 0xB8, {0xFF, 0x00, 0x00, 0x00}); }
Frame cameraZoomTo(uint16_t lens) {
  return make(kRxCamera, kFlagRequest, 0x02, 0xB8,
              {0x0A, 0x4E, static_cast<uint8_t>(lens & 0xFF), static_cast<uint8_t>(lens >> 8)});
}
Frame cameraRecord(bool start) {
  return make(kRxCamera, kFlagRequest, 0x02, 0x02, {static_cast<uint8_t>(start ? 1 : 0)});
}
Frame cameraTrackStart(uint16_t id, float x, float y, float width, float height) {
  Bytes p = {0x01, 0x00, 0x00, static_cast<uint8_t>(id & 0xFF), static_cast<uint8_t>(id >> 8)};
  for (float v : {x, y, width, height}) {
    uint8_t b[4];
    memcpy(b, &v, 4);  // float32, little endian like the ESP32 and the Mac
    p.insert(p.end(), b, b + 4);
  }
  Frame f = make(kRxCamera, kFlagRequest, 0x02, 0xA6, {});
  f.payload = p;
  return f;
}
Frame cameraTrackStop() {
  Frame f = make(kRxCamera, kFlagRequest, 0x02, 0xA6, {});
  f.payload = Bytes(21, 0);
  return f;
}
Frame cameraTrackGet() { return make(kRxCamera, kFlagRequest, 0x02, 0xA5, {0x00}); }
Frame gimbalMoveBy(int16_t yawTenths, int16_t pitchTenths, uint8_t timeTenths) {
  uint16_t y = static_cast<uint16_t>(yawTenths), p = static_cast<uint16_t>(pitchTenths);
  return make(kRxGimbal, kFlagNotify, 0x04, 0x14,
              {static_cast<uint8_t>(y & 0xFF), static_cast<uint8_t>(y >> 8), 0, 0, static_cast<uint8_t>(p & 0xFF),
               static_cast<uint8_t>(p >> 8), 0x04, timeTenths});
}
Frame gimbalParamsGet() { return make(kRxGimbal, kFlagRequest, 0x04, 0x50, {0x01, 0x04, 0x05}); }
Frame setGimbalSpeed(uint8_t speed) {
  return make(kRxGimbal, kFlagRequest, 0x04, 0x50, {0x00, 0x05, 0x01, speed});
}

// ---------------------------------------------------------------- UDP wrapper
// [u16le 0x8000|total][u16le session][u16le seq][u8 pktType][u8 xor of previous 7]
Bytes transportHeader(uint8_t pktType, size_t payloadLen, uint16_t sessionId, uint16_t seq) {
  uint16_t w0 = 0x8000 | ((8 + payloadLen) & 0x3FFF);
  Bytes b = {static_cast<uint8_t>(w0 & 0xFF), static_cast<uint8_t>(w0 >> 8),
             static_cast<uint8_t>(sessionId & 0xFF), static_cast<uint8_t>(sessionId >> 8),
             static_cast<uint8_t>(seq & 0xFF), static_cast<uint8_t>(seq >> 8), pktType};
  uint8_t x = 0;
  for (uint8_t v : b) x ^= v;
  b.push_back(x);
  return b;
}

// [u16le seq-8][u16le seq][00 00 00 00][counter][01][00][00]
Bytes routingHeader(uint16_t seq, uint8_t cmdCounter) {
  uint16_t ack = seq - 8;
  return {static_cast<uint8_t>(ack & 0xFF), static_cast<uint8_t>(ack >> 8),
          static_cast<uint8_t>(seq & 0xFF), static_cast<uint8_t>(seq >> 8),
          0, 0, 0, 0, cmdCounter, 0x01, 0x00, 0x00};
}

Bytes handshakePayload(uint16_t baseSeq) {
  Bytes p = {0x00, 0x00, 0x64, 0x00, 0x64, 0x00, 0xC0, 0x05, 0x14, 0x00, 0x00, 0x64, 0x00, 0x00,
             0x01, 0x90, 0x01, 0xC0, 0x05, 0x14, 0x00, 0x00, 0x64, 0x00, 0x14, 0x00, 0x64, 0x00,
             0xC0, 0x05, 0x14, 0x00, 0x00, 0x64, 0x00, 0x01, 0x01, 0x04, 0x01, 0x02};
  p[0] = baseSeq & 0xFF;
  p[1] = baseSeq >> 8;
  return p;
}

Bytes ackPayload(uint16_t video, uint16_t ackedData, uint16_t extra) {
  Bytes p;
  for (uint16_t v : {video, ackedData, extra}) {
    uint8_t lo = v & 0xFF, hi = v >> 8;
    p.insert(p.end(), {lo, hi, lo, hi, 0, 0, 0, 0});
  }
  p.push_back(0);
  p.push_back(0);
  return p;
}

}  // namespace duml
