#pragma once
// Runtime settings, edited in the web UI and stored as JSON in NVS.
#include <Arduino.h>

#include "pose.h"

constexpr int kMaxSwitches = 6;

// What a switch position does when it is entered.
enum class Action : uint8_t {
  kNone = 0,
  kFollow = 1,
  kTiltLock = 2,
  kFpv = 3,
  kDirectionLock = 4,  // removed: the Pocket refuses it at the SDR 2, saved ones load as FPV
  kSpeedFast = 5,
  kSpeedDefault = 6,
  kSpeedSlow = 7,
  kRecenter = 8,
  kFlip = 9,
  kZoom1x = 10,
  kZoom3x = 11,
  kTrackOn = 12,
  kTrackOff = 13,
  kRecordStart = 14,
  kRecordStop = 15,
  kCount
};

struct AxisSettings {
  uint8_t ch = 0;  // 1-based SBUS channel, 0 = off
  bool invert = false;
  float deadzone = 0.08f;
  float expo = 2.0f;
  float sensitivity = 0.5f;  // gain, above 1 full speed is reached before full stick
};

// Raw SBUS values that count as 1000, 1500 and 2000 us.
struct ChannelCal {
  uint16_t min = 172, mid = 992, max = 1811;
};

struct SwitchSettings {
  uint8_t ch = 0;         // 0 = slot unused
  // 2 or 3 = switch. 1 = button: presses alternate between action[0] and action[1].
  uint8_t positions = 3;
  Action action[3] = {Action::kNone, Action::kNone, Action::kNone};
};

struct Settings {
  AxisSettings pan;
  AxisSettings tilt;
  AxisSettings zoom;  // deflection = zoom speed
  float rampTau = 0.0f;  // seconds, 0 = off
  uint8_t speed[3] = {30, 60, 100};  // percent of full speed: Cine, Normal, Sport
  uint16_t teleBoost = 200;  // percent of stick output at 3x: the camera pans slower there
  bool fastSport = true;     // Sport moves by angle commands: faster than the stick command
  bool angleAll = false;     // with fastSport: Cine and Normal too, so the position stays known
  uint16_t fastDps = 90;     // its speed at full stick, deg/s
  float fastSmooth = 0.3f;   // seconds from standstill to that speed and back
  EndPoints ends;            // measured by the S3, not edited on the web page
  bool ledSwap = false;      // status LED shows red and green the wrong way round
  ChannelCal cal[16];
  uint8_t stickHz = 50;  // 25, 50 or 100 stick commands per second
  SwitchSettings sw[kMaxSwitches];

  String apSsid = "Osmo-RC-Setup";
  String apPass = "osmo1234";  // >= 8 chars or empty (open)
};

extern Settings gSettings;
// Held while gSettings is replaced or copied (web task vs. control task).
extern SemaphoreHandle_t gSettingsMutex;

void settingsDefaults(Settings& s);
void settingsLoad();
bool settingsSave();
void settingsPublish();  // hand a copy to the USB side for the bench test
String settingsToJson(const Settings& s);
// Returns false (and leaves `s` untouched) on malformed JSON.
bool settingsFromJson(const String& json, Settings& s);
