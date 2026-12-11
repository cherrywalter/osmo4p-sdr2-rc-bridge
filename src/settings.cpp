#include "settings.h"

#include <ArduinoJson.h>
#include <Preferences.h>

#include "default_settings.h"
#include "usb_link.h"

Settings gSettings;
SemaphoreHandle_t gSettingsMutex = xSemaphoreCreateMutex();

namespace {
constexpr const char* kNamespace = "sdr2rc";
constexpr const char* kKey = "cfg";

void axisToJson(JsonObject o, const AxisSettings& a) {
  o["ch"] = a.ch;
  o["inv"] = a.invert;
  o["dz"] = a.deadzone;
  o["expo"] = a.expo;
  o["sens"] = a.sensitivity;
}

// A broken calibration must never produce a division by zero.
ChannelCal makeCal(int mn, int mid, int mx) {
  ChannelCal c;
  if (mn < 0 || mx > 2047 || mid - mn < 100 || mx - mid < 100) return c;
  c.min = mn, c.mid = mid, c.max = mx;
  return c;
}

void axisFromJson(JsonObjectConst o, AxisSettings& a) {
  if (o.isNull()) return;
  a.ch = constrain(o["ch"] | (int)a.ch, 0, 16);
  a.invert = o["inv"] | a.invert;
  // Never zero: stick noise would count as movement and "stop" would never be sent.
  a.deadzone = constrain(o["dz"] | a.deadzone, 0.02f, 0.5f);
  a.expo = constrain(o["expo"] | a.expo, 1.0f, 4.0f);
  a.sensitivity = constrain(o["sens"] | a.sensitivity, 0.05f, 2.5f);
}
}  // namespace

// The user's layout since 2.3.0: CH3 jumps between 1x and 3x instead of a zoom speed,
// CH8 tracks, CH7 keeps the gimbal modes.
static void zoomAndTrackSwitches(Settings& s) {
  s.zoom.ch = 0;
  auto slot = [&s](int ch) -> SwitchSettings* {
    for (auto& w : s.sw) if (w.ch == ch) return &w;
    for (auto& w : s.sw) if (w.ch == 0) return &w;
    return nullptr;
  };
  if (SwitchSettings* w = slot(3)) {
    *w = SwitchSettings();
    w->ch = 3;
    w->action[0] = Action::kZoom1x;
    w->action[2] = Action::kZoom3x;  // middle: leave the zoom alone
  }
  if (SwitchSettings* w = slot(8)) {
    *w = SwitchSettings();
    w->ch = 8;
    w->positions = 2;
    w->action[0] = Action::kTrackOff;
    w->action[1] = Action::kTrackOn;
  }
}

// Since 2.4.0: CH9 records. Read as 3 positions so that a channel the transmitter does
// not send (it rests in the middle) does nothing.
static void recordSwitch(Settings& s) {
  SwitchSettings* free = nullptr;
  for (auto& w : s.sw) {
    if (w.ch == 9) return;
    if (w.ch == 0 && !free) free = &w;
  }
  if (!free || s.pan.ch == 9 || s.tilt.ch == 9 || s.zoom.ch == 9) return;
  *free = SwitchSettings();
  free->ch = 9;
  free->action[0] = Action::kRecordStop;
  free->action[2] = Action::kRecordStart;
}

static void defaultSwitches(Settings& s) {
  // Recenter on every flip, so a latching switch never has to be flipped back.
  s.sw[0].ch = 5;
  s.sw[0].positions = 2;
  s.sw[0].action[0] = Action::kRecenter;
  s.sw[0].action[1] = Action::kRecenter;

  s.sw[1].ch = 6;
  s.sw[1].positions = 3;
  s.sw[1].action[0] = Action::kFollow;
  s.sw[1].action[1] = Action::kTiltLock;
  s.sw[1].action[2] = Action::kFpv;
}

void settingsDefaults(Settings& s) {
  s = Settings();
  if (!settingsFromJson(kDefaultSettings, s)) Serial.println("[cfg] factory settings unreadable");
}

String settingsToJson(const Settings& s) {
  JsonDocument doc;
  doc["ver"] = 4;  // 2 = zoom and tracking on switches, 3 = recording, 4 = calibration per channel
  axisToJson(doc["pan"].to<JsonObject>(), s.pan);
  axisToJson(doc["tilt"].to<JsonObject>(), s.tilt);
  axisToJson(doc["zoom"].to<JsonObject>(), s.zoom);
  doc["ramp"] = s.rampTau;
  doc["hz"] = s.stickHz;
  JsonArray spd = doc["spd"].to<JsonArray>();
  for (uint8_t v : s.speed) spd.add(v);
  doc["tele"] = s.teleBoost;
  doc["fast"] = s.fastSport;
  doc["ang"] = s.angleAll;
  doc["fdps"] = s.fastDps;
  doc["soft"] = s.fastSmooth;
  doc["led"] = s.ledSwap;
  JsonArray lim = doc["lim"].to<JsonArray>();
  for (int16_t v : {s.ends.panMin, s.ends.panMax, s.ends.tiltMin, s.ends.tiltMax}) lim.add(v);
  JsonArray cal = doc["cal"].to<JsonArray>();
  for (const auto& c : s.cal) {
    JsonArray e = cal.add<JsonArray>();
    e.add(c.min), e.add(c.mid), e.add(c.max);
  }
  JsonArray sw = doc["switches"].to<JsonArray>();
  for (const auto& w : s.sw) {
    JsonObject o = sw.add<JsonObject>();
    o["ch"] = w.ch;
    o["pos"] = w.positions;
    JsonArray act = o["act"].to<JsonArray>();
    for (auto a : w.action) act.add(static_cast<int>(a));
  }
  doc["apSsid"] = s.apSsid;
  doc["apPass"] = s.apPass;
  String out;
  serializeJson(doc, out);
  return out;
}

bool settingsFromJson(const String& json, Settings& out) {
  JsonDocument doc;
  if (deserializeJson(doc, json)) return false;
  if (!doc.is<JsonObject>()) return false;

  Settings s = out;  // keys that are missing keep their current value
  axisFromJson(doc["pan"], s.pan);
  axisFromJson(doc["tilt"], s.tilt);
  axisFromJson(doc["zoom"], s.zoom);
  s.rampTau = constrain(doc["ramp"] | s.rampTau, 0.0f, 1.0f);

  int hz = doc["hz"] | (int)s.stickHz;
  s.stickHz = hz <= 25 ? 25 : hz <= 50 ? 50 : 100;

  JsonArrayConst spd = doc["spd"];
  for (int i = 0; i < 3; i++) s.speed[i] = constrain(spd[i] | (int)s.speed[i], 5, 100);

  s.teleBoost = constrain(doc["tele"] | (int)s.teleBoost, 100, 300);

  s.fastSport = doc["fast"] | s.fastSport;
  s.angleAll = doc["ang"] | s.angleAll;
  s.fastDps = constrain(doc["fdps"] | (int)s.fastDps, 60, 360);
  s.fastSmooth = constrain(doc["soft"] | s.fastSmooth, 0.0f, 1.0f);
  s.ledSwap = doc["led"] | s.ledSwap;
  JsonArrayConst lim = doc["lim"];
  if (lim.size() == 4) {
    s.ends.panMin = lim[0] | 0, s.ends.panMax = lim[1] | 0;
    s.ends.tiltMin = lim[2] | 0, s.ends.tiltMax = lim[3] | 0;
  }

  JsonArrayConst cal = doc["cal"];
  if (!cal.isNull()) {
    for (int i = 0; i < 16; i++) s.cal[i] = makeCal(cal[i][0] | 0, cal[i][1] | 0, cal[i][2] | 0);
  } else {  // before 2.5.0 the calibration belonged to pan, tilt and zoom
    for (const char* key : {"zoom", "tilt", "pan"}) {
      JsonObjectConst o = doc[key];
      int ch = o["ch"] | 0;
      if (ch >= 1 && ch <= 16 && !o["min"].isNull()) s.cal[ch - 1] = makeCal(o["min"] | 0, o["mid"] | 0, o["max"] | 0);
    }
  }

  JsonArrayConst sw = doc["switches"];
  if (!sw.isNull()) {
    for (int i = 0; i < kMaxSwitches; i++) {
      SwitchSettings w;
      if (i < (int)sw.size()) {
        JsonObjectConst o = sw[i];
        w.ch = constrain(o["ch"] | 0, 0, 16);
        w.positions = constrain(o["pos"] | 3, 1, 3);
        JsonArrayConst act = o["act"];
        for (int p = 0; p < 3; p++) {
          int a = act.isNull() || p >= (int)act.size() ? 0 : (act[p] | 0);
          if (a < 0 || a >= static_cast<int>(Action::kCount)) a = 0;
          if (a == static_cast<int>(Action::kDirectionLock)) a = static_cast<int>(Action::kFpv);
          w.action[p] = static_cast<Action>(a);
        }
      }
      s.sw[i] = w;
    }
  }

  s.apSsid = doc["apSsid"] | s.apSsid;
  s.apPass = doc["apPass"] | s.apPass;
  s.apSsid.trim();
  if (s.apSsid.isEmpty()) s.apSsid = "Osmo-RC-Setup";
  if (s.apSsid.length() > 32) s.apSsid = s.apSsid.substring(0, 32);
  if (s.apPass.length() > 0 && s.apPass.length() < 8) return false;  // WPA2 minimum
  if (s.apPass.length() > 63) return false;

  out = s;
  return true;
}

void settingsLoad() {
  settingsDefaults(gSettings);
  Preferences p;
  if (!p.begin(kNamespace, false)) return;  // read-write so first boot creates it quietly
  String json = p.getString(kKey, "");
  p.end();
  if (json.isEmpty()) return;
  if (!settingsFromJson(json, gSettings)) {
    Serial.println("[cfg] stored settings unreadable – using defaults");
    settingsDefaults(gSettings);
    return;
  }
  // Saved before 2.2.0: the user asked for 250 % on both sticks.
  if (json.indexOf("\"hz\"") < 0) gSettings.pan.sensitivity = gSettings.tilt.sensitivity = 2.5f;
  // Saved before 2.1.0 (no zoom yet): add the new switch defaults if none were set.
  if (json.indexOf("\"zoom\"") < 0) {
    bool any = false;
    for (const auto& w : gSettings.sw) any |= w.ch != 0;
    if (!any) defaultSwitches(gSettings);
  }
  // Saved before 2.3.0. Stays in memory only until the next save on the web page.
  int at = json.indexOf("\"ver\":");
  int ver = at < 0 ? 0 : json.substring(at + 6).toInt();
  if (ver < 2) zoomAndTrackSwitches(gSettings);
  if (ver < 3) recordSwitch(gSettings);  // saved before 2.4.0
}

bool settingsSave() {
  Preferences p;
  if (!p.begin(kNamespace, false)) return false;
  String json = settingsToJson(gSettings);
  bool ok = p.putString(kKey, json) == json.length();
  p.end();
  return ok;
}

void settingsPublish() {
  Settings s = gSettings;
  s.apPass = "";
  usblink::publishSettings(settingsToJson(s));
}
