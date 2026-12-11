#pragma once
// USB link to the SDR Transmission 2 receiver (we play an Android phone) plus
// the diagnostic log and capture.
#include <Arduino.h>

#include "duml.h"

namespace usblink {

void begin();
// Call from loop(). `mayRestart`: allow the restart when no host shows up.
void loop(bool mayRestart);

bool connected();   // the receiver has opened the accessory
bool gimbalSeen();  // gimbal telemetry arrived within the last 5 s
float yaw();        // degrees; arrives several seconds late (video backlog)
float pitch();
bool trackAnswered();  // the camera answered the tracking query since we connected
int tracking();        // camera says: 1 tracking, 0 idle, -1 unknown
int gimbalMode();      // camera says: 0 Gimbal Lock, 1 FPV, 2 Follow or Tilt-Lock, -1 unknown
int recording();       // camera says: 1 recording, 0 idle, -1 unknown
float zoom();   // factor, 0 = not reported yet

// Wraps and sends one frame. Only call from the control task.
bool sendFrame(duml::Frame f);

void logf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void logStats();
// Time from handing a packet to USB until the receiver fetched it, in microseconds.
void txLatency(uint32_t* avgUs, uint32_t* maxUs);
// Settings as JSON for tools/sbus_test.py (without the Wi-Fi password).
void publishSettings(const String& json);
bool testRunning();              // a test movement is still being measured
void recordGimbal(uint32_t ms);  // store all gimbal frames for a while
String diagText();
void setExtraDiag(String (*fn)());  // extra lines for the diagnostic page
const uint8_t* capture(size_t* len);

// Requests from the web page or, for bench tests, from the USB host.
bool takeWifiRequest();
bool takeQueryRequest();
bool takeRelockRequest();
int takePulseRequest();  // 0..3 = right, left, up, down, 4..11 = timed move tests, -1 = none
void requestQuery();
void requestPulse(int dir);
bool takeTestSbus(uint8_t out[25]);

}  // namespace usblink
