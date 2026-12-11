#pragma once
// DUML framing for DJI Osmo cameras.
// Ported from OpenCine Sources/OpenCineDJI/DumlFrame.swift, DumlTransport.swift
// and Commands.swift (Apache-2.0, (c) OpenPocketCine / OpenCine contributors).
//
// Frame: 55 | len_lo | (ver<<2)|len_hi | crc8 | sender | receiver | seq:u16le |
//        flags | cmdSet | cmdId | payload | crc16:u16le
#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace duml {

using Bytes = std::vector<uint8_t>;

constexpr uint8_t kSenderApp = 0x02;
constexpr uint8_t kRxCamera = 0x01;
constexpr uint8_t kRxWifi = 0x07;
constexpr uint8_t kRxSession = 0xF0;
constexpr uint8_t kRx1C = 0x1C;
constexpr uint8_t kRxGimbal = 0x04;          // (id 0 << 5) | type 4
constexpr uint8_t kRxGimbalInit = 0x03;      // type 3
constexpr uint8_t kRxDm368Presence = 0x28;   // (1 << 5) | 8
constexpr uint8_t kRxDm368DeviceInfo = 0x48; // (2 << 5) | 8
constexpr uint8_t kRxLiveViewPocket = 0x08;

constexpr uint8_t kFlagRequest = 0x40;
constexpr uint8_t kFlagResponse = 0xC0;
constexpr uint8_t kFlagNotify = 0x00;
constexpr uint8_t kFlagAck80 = 0x80;

// Stick range from the OpenPocketCine captures. Out-of-range values are
// dropped by the camera, not clamped – always clamp before sending.
constexpr uint16_t kStickCenter = 1024;
constexpr uint16_t kStickTravel = 550;
constexpr uint16_t kStickMin = 474;
constexpr uint16_t kStickMax = 1574;

// Camera remembers app pairing by this identifier. A per-device value is
// derived from the ESP32 MAC at runtime (see osmo_ble.cpp).
constexpr const char* kPairingPin = "osmo";

struct Frame {
  uint8_t sender = kSenderApp;
  uint8_t receiver = 0;
  uint16_t seq = 0;
  uint8_t flags = kFlagRequest;
  uint8_t cmdSet = 0;
  uint8_t cmdId = 0;
  Bytes payload;
};

uint8_t crc8(const uint8_t* data, size_t len);
uint16_t crc16(const uint8_t* data, size_t len);
Bytes encode(const Frame& f);
Bytes packString(const char* s);

// Scan a byte buffer for CRC-valid frames (works inside the UDP wrapper too).
// `consumed` (optional) receives how many leading bytes can be discarded.
std::vector<Frame> scanFrames(const uint8_t* raw, size_t n, size_t* consumed = nullptr);

// ---- Command builders (byte-for-byte from OpenCine Commands.swift) ----------
Frame sessionWake();
Frame sessionKeepalive();
Frame setPairingPin(const char* identifier, const char* pin = kPairingPin);
Frame pairApprovalAck(uint16_t seq);
Frame wake5310();
Frame getWifiSsid();
Frame getWifiPassword();

Frame appDeviceInfo();
Frame appPresence();
Frame gimbalInit();
Frame liveViewEnable();

Frame gimbalStick(uint16_t tiltAxis, uint16_t panAxis);
Frame gimbalRecenter();
Frame gimbalFlip();
Frame gimbalFollowFamily();  // Follow / Tilt-Lock – pair with setGimbalTiltLock
Frame gimbalFpv();
Frame gimbalDirectionLock();
Frame setGimbalTiltLock(bool locked);
Frame setGimbalSpeed(uint8_t speed);  // 0 Fast, 1 Default, 2 Slow
// Held zoom: speed 1 (slow) .. 7 (fast), repeat while held, then cameraZoomStop.
// The camera rejects zoom in D-Log2.
Frame cameraZoomRate(int speed, bool in);
Frame cameraZoomStop();
// Jump to a fixed zoom: lens position 217 = 1x, 651 = 3x (Pocket 4 Pro).
Frame cameraZoomTo(uint16_t lens);
// Video recording. Two commands, not a toggle. The camera reports the state in 02/80.
Frame cameraRecord(bool start);
// ActiveTrack: follow whatever is inside the box (centre and size, 0..1).
Frame cameraTrackStart(uint16_t id, float x, float y, float width, float height);
Frame cameraTrackStop();
Frame cameraTrackGet();               // reply 00 01 00 00 = tracking, 00 00 00 00 = idle
// Timed move relative to the current angle, tenths of a degree and of a second.
// Pan works on the user's Pocket 4 Pro (2.6.0). Negative pitch tilts up (2.9.0 log, sign of the report from the reference).
Frame gimbalMoveBy(int16_t yawTenths, int16_t pitchTenths, uint8_t timeTenths);
Frame gimbalParamsGet();              // GET tilt-lock + speed; camera always replies

// ---- UDP datalink wrapper (DumlTransport.swift) -----------------------------
enum PktType : uint8_t {
  kHandshake = 0x00,
  kTelemetry = 0x01,
  kVideo = 0x02,
  kAckedData = 0x03,
  kAck = 0x04,
  kCommand = 0x05,
};

Bytes transportHeader(uint8_t pktType, size_t payloadLen, uint16_t sessionId, uint16_t seq);
Bytes routingHeader(uint16_t seq, uint8_t cmdCounter);
Bytes handshakePayload(uint16_t baseSeq);
Bytes ackPayload(uint16_t video, uint16_t ackedData, uint16_t extra);

}  // namespace duml
