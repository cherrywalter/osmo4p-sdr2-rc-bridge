// Host-side check of the DUML encoder against OpenCine's test vectors.
// Run from the project root:
//   c++ -std=c++17 -Ilib/Duml tools/duml_host_test.cpp lib/Duml/duml.cpp -o /tmp/duml_t && /tmp/duml_t
#include <cstdio>
#include <cstdlib>
#include "duml.h"

static int fails = 0;
static void expect(bool ok, const char* what) {
  printf("%s %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) fails++;
}

int main() {
  const uint8_t h1[] = {0x55, 0x11, 0x04}, h2[] = {0x55, 0x33, 0x04};
  expect(duml::crc8(h1, 3) == 0x92 && duml::crc8(h2, 3) == 0xC2, "crc8 vectors");

  duml::Frame f;
  f.receiver = duml::kRxCamera; f.seq = 0xA000; f.cmdSet = 0x02; f.cmdId = 0x0C;
  f.payload = {0x01, 0x01, 0x00, 0x01};
  expect(duml::encode(f) == duml::Bytes({0x55, 0x11, 0x04, 0x92, 0x02, 0x01, 0x00, 0xA0, 0x40, 0x02,
                                          0x0C, 0x01, 0x01, 0x00, 0x01, 0xB6, 0x3B}),
         "enter-playback frame");

  auto pin = duml::encode(duml::setPairingPin("284ae5b8d76b3375a04a6417ad71bea3"));
  expect(pin.size() == 51 && pin[3] == 0xC2 && pin[49] == 0xA0 && pin[50] == 0xB4, "pairing frame");

  expect(duml::transportHeader(0x05, 29, 0x3A7C, 0xB890) ==
             duml::Bytes({0x25, 0x80, 0x7C, 0x3A, 0x90, 0xB8, 0x05, 0xCE}),
         "transport header");
  expect(duml::routingHeader(0xB890, 0x06) ==
             duml::Bytes({0x88, 0xB8, 0x90, 0xB8, 0, 0, 0, 0, 0x06, 0x01, 0, 0}),
         "routing header");

  // Layout from OpenCine TrackingBoxTests.swift and Commands.swift.
  auto track = duml::cameraTrackStart(0x2726, 0.5f, 0.5f, 0.14f, 0.25f);
  expect(track.cmdSet == 0x02 && track.cmdId == 0xA6 && track.receiver == duml::kRxCamera && track.flags == 0x40 &&
             track.payload == duml::Bytes({0x01, 0x00, 0x00, 0x26, 0x27, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x3F,
                                           0x29, 0x5C, 0x0F, 0x3E, 0x00, 0x00, 0x80, 0x3E}),
         "tracking start");
  expect(duml::cameraTrackStop().payload == duml::Bytes(21, 0) && duml::cameraTrackGet().payload == duml::Bytes({0x00}),
         "tracking stop and query");
  expect(duml::cameraZoomTo(651).payload == duml::Bytes({0x0A, 0x4E, 0x8B, 0x02}) &&
             duml::cameraZoomTo(217).payload == duml::Bytes({0x0A, 0x4E, 0xD9, 0x00}),
         "zoom 3x and 1x");

  auto rec = duml::cameraRecord(true);
  expect(rec.cmdSet == 0x02 && rec.cmdId == 0x02 && rec.receiver == duml::kRxCamera && rec.flags == 0x40 &&
             rec.payload == duml::Bytes({0x01}) && duml::cameraRecord(false).payload == duml::Bytes({0x00}),
         "record start and stop");

  auto by = duml::gimbalMoveBy(-50, 30, 5);
  expect(by.cmdSet == 0x04 && by.cmdId == 0x14 && by.receiver == duml::kRxGimbal && by.flags == 0x00 &&
             by.payload == duml::Bytes({0xCE, 0xFF, 0, 0, 0x1E, 0, 0x04, 0x05}) &&
             duml::gimbalMoveBy(0, 0, 1).payload == duml::Bytes({0, 0, 0, 0, 0, 0, 0x04, 0x01}),
         "timed move");

  auto hs = duml::transportHeader(0x00, 40, 0x1234, 0);
  auto hp = duml::handshakePayload(0xB887);
  expect(hs == duml::Bytes({0x30, 0x80, 0x34, 0x12, 0x00, 0x00, 0x00, 0x96}) && hp.size() == 40 &&
             hp[0] == 0x87 && hp[1] == 0xB8,
         "handshake datagram");

  auto ack = duml::ackPayload(0x1234, 0x5678, 0x5678);
  expect(ack.size() == 26 && ack[0] == 0x34 && ack[2] == 0x34 && ack[8] == 0x78, "ack payload");

  // Round trip through the scanner, split across two "notifications".
  auto stick = duml::encode(duml::gimbalStick(1574, 474));
  duml::Bytes junk = {0x01, 0x02};
  junk.insert(junk.end(), stick.begin(), stick.end());
  size_t consumed = 0;
  auto part = duml::scanFrames(junk.data(), 8, &consumed);
  expect(part.empty() && consumed == 2, "partial frame kept");
  auto all = duml::scanFrames(junk.data(), junk.size(), &consumed);
  expect(all.size() == 1 && all[0].cmdSet == 0x04 && all[0].cmdId == 0x01 &&
             all[0].payload == duml::Bytes({0x26, 0x06, 0, 0, 0xDA, 0x01, 0x00, 0x80, 0x22, 0x00}) &&
             consumed == junk.size(),
         "stick frame round trip");

  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
