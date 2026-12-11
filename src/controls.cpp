#include "controls.h"

#include "config.h"
#include "duml.h"
#include "usb_link.h"

float channelUs(const ChannelCal& c, uint16_t raw) {
  float v = raw >= c.mid ? static_cast<float>(raw - c.mid) / (c.max - c.mid)
                         : -static_cast<float>(c.mid - raw) / (c.mid - c.min);
  return 1500 + 500 * constrain(v, -1.0f, 1.0f);
}

float axisValue(const AxisSettings& a, float us) {
  if (a.ch == 0) return 0;
  float v = (us - 1500) / 500;
  if (a.invert) v = -v;
  float mag = fabsf(v);
  if (mag <= a.deadzone) return 0;
  float t = (mag - a.deadzone) / (1.0f - a.deadzone);
  // The camera drops out-of-range stick values, so the gain saturates here.
  t = min(powf(t, a.expo) * a.sensitivity, 1.0f);
  return copysignf(t, v);
}

int switchPosition(float us, int positions) {
  if (positions == 2) return us < 1500 ? 0 : 1;
  return us < 1317 ? 0 : us > 1683 ? 2 : 1;
}

const char* actionName(Action a) {
  switch (a) {
    case Action::kNone: return "-";
    case Action::kFollow: return "Follow";
    case Action::kTiltLock: return "Tilt locked";
    case Action::kFpv: return "FPV";
    case Action::kDirectionLock: return "Gimbal Lock";
    case Action::kSpeedFast: return "Speed Sport";
    case Action::kSpeedDefault: return "Speed Normal";
    case Action::kSpeedSlow: return "Speed Cine";
    case Action::kRecenter: return "Recenter";
    case Action::kFlip: return "Flip 180";
    case Action::kZoom1x: return "Zoom 1x";
    case Action::kZoom3x: return "Zoom 3x";
    case Action::kTrackOn: return "Tracking on";
    case Action::kTrackOff: return "Tracking off";
    case Action::kRecordStart: return "Record start";
    case Action::kRecordStop: return "Record stop";
    default: return "?";
  }
}

void Controls::reset() {
  primed_ = false;
  armed_ = false;
  zoomArmed_ = false;
  rampTilt_ = rampPan_ = 0;
  tracking_ = false;
  trackPolls_ = 0;
  trackPollMs_ = 0;
}

float Controls::us(int ch) const {
  return ch ? channelUs(cfg_.cal[ch - 1], sbus_.channel(ch)) : 1500;
}

String Controls::stickText() const {
  String out;
  const struct { const char* name; const AxisSettings& a; } axes[] = {{"pan", cfg_.pan}, {"tilt", cfg_.tilt}};
  for (const auto& x : axes) {
    if (!x.a.ch) continue;
    const ChannelCal& c = cfg_.cal[x.a.ch - 1];
    char line[170];
    snprintf(line, sizeof(line),
             "%s: CH%d %.0f us -> %.1f %% (raw %u, calibration %u/%u/%u, deadzone %.0f %%, expo %.1f, sensitivity %.0f %%)\n",
             x.name, x.a.ch, us(x.a.ch), axisValue(x.a, us(x.a.ch)) * 100, sbus_.channel(x.a.ch), c.min, c.mid, c.max,
             x.a.deadzone * 100, x.a.expo, x.a.sensitivity * 100);
    out += line;
  }
  out += String("stick commands: ") + (fast_ ? "fast Sport (04/14), " : "normal (04/01), Fast Sport set to ") +
         String(cfg_.fastDps) + " deg/s\n";
  return out;
}

bool Controls::toggled(int slot) const {
  const SwitchSettings& w = cfg_.sw[slot];
  // Recording and tracking can also change without us. The camera reports seconds
  // late, so its word only counts a while after our own command.
  if (millis() - toggledMs_[slot] > 8000) {
    for (int i = 0; i < 2; i++) {
      int on = w.action[i] == Action::kRecordStart ? usblink::recording()
               : w.action[i] == Action::kTrackOn   ? tracking_ && usblink::tracking() == 1
                                                   : -1;
      if (on >= 0) return (i == 0) == (on == 1);
    }
  }
  return toggled_[slot];
}

int Controls::gimbalMode() const {
  int sent = modeSent_, seen = usblink::gimbalMode();
  if (seen < 0 || (sent >= 0 && millis() - modeSentMs_ < 8000)) return sent;
  return seen == 2 && sent == 3 ? 3 : seen;  // the report does not tell Follow from Tilt-Lock
}

bool Controls::sbusHealthy() const {
  // Signed: called from other tasks too, where a frame can arrive between the two
  // reads. Unsigned, "1 ms in the future" looked like a lost signal.
  int32_t age = static_cast<int32_t>(millis() - sbus_.lastFrameMs());
  return sbus_.frameCount() > 0 && !sbus_.failsafe() && age < static_cast<int32_t>(SBUS_TIMEOUT_MS);
}

void Controls::runAction(Gimbal& link, Action a) {
  switch (a) {
    case Action::kNone:
      return;
    case Action::kFollow:
    case Action::kTiltLock:
      // Same sequence the app uses to return to the Follow family.
      link.send(duml::gimbalFollowFamily());
      link.send(duml::setGimbalTiltLock(a == Action::kTiltLock));
      modeSent_ = a == Action::kTiltLock ? 3 : 2;
      modeSentMs_ = millis();
      break;
    case Action::kFpv:
      link.send(duml::gimbalFpv());
      modeSent_ = 1;
      modeSentMs_ = millis();
      break;
    // The camera accepts this, but it does not change how fast the stick moves the
    // gimbal (Walter, 2.3.0). The stick is scaled in update().
    case Action::kSpeedFast:
      speedMode_ = 2;
      link.send(duml::setGimbalSpeed(0));
      break;
    case Action::kSpeedDefault:
      speedMode_ = 1;
      link.send(duml::setGimbalSpeed(1));
      break;
    case Action::kSpeedSlow:
      speedMode_ = 0;
      link.send(duml::setGimbalSpeed(2));
      break;
    case Action::kRecenter:
      link.send(duml::gimbalRecenter());
      break;
    case Action::kFlip:
      link.send(duml::gimbalFlip());
      break;
    case Action::kZoom1x:
    case Action::kZoom3x:
      link.send(duml::cameraZoomTo(a == Action::kZoom1x ? 217 : 651));
      zoomSent_ = a == Action::kZoom1x ? 1 : 3;
      zoomSentMs_ = millis();
      break;
    case Action::kRecordStart:
    case Action::kRecordStop:
      link.send(duml::cameraRecord(a == Action::kRecordStart));
      break;
    case Action::kTrackOn:
      // Read before write: only a camera that answers the query gets the command.
      if (!usblink::trackAnswered()) {
        usblink::logf("tracking: not started, camera has not answered the query");
        return;
      }
      // Centre of the picture, the size OpenPocketCine uses for a double tap.
      if (++trackId_ == 0) trackId_ = 1;
      link.send(duml::cameraTrackStart(trackId_, 0.5f, 0.5f, 0.14f, 0.25f));
      tracking_ = true;
      trackPollMs_ = millis();
      break;
    case Action::kTrackOff:
      if (!tracking_) return;
      link.send(duml::cameraTrackStop());
      link.send(duml::cameraTrackStop());  // ending must not depend on one packet
      tracking_ = false;
      trackPolls_ = 0;  // confirm with a few more queries
      trackPollMs_ = millis();
      break;
    default:
      return;
  }
  usblink::logf("gimbal: %s", actionName(a));
}

// Safe to repeat when the link comes up. Tracking and recording always need a fresh
// flip: a reconnect must neither start a clip nor end a running one.
static bool isStateAction(Action a) {
  return a != Action::kNone && a != Action::kRecenter && a != Action::kFlip && a != Action::kTrackOn &&
         a != Action::kTrackOff && a != Action::kRecordStart && a != Action::kRecordStop;
}

// Query the camera: until it answered once, while tracking, and shortly after the end.
// Without RC signal the gimbal must not keep moving on its own.
void Controls::updateTracking(Gimbal& link, bool healthy) {
  uint32_t now = millis();
  if (healthy) healthyMs_ = now;
  if (tracking_ && now - healthyMs_ > 1000) {
    usblink::logf("tracking: no RC signal for 1 s");
    runAction(link, Action::kTrackOff);
  }
  if (!usblink::gimbalSeen()) return;
  bool used = false;
  for (const auto& w : cfg_.sw) {
    for (int p = 0; p < max<int>(w.positions, 2); p++) used |= w.ch && w.action[p] == Action::kTrackOn;
  }
  // Never give up on the first answer: the camera ignores us while it is still booting.
  bool answered = usblink::trackAnswered();
  if (!used || now - trackPollMs_ < (trackPolls_ < 5 || tracking_ ? 2000 : 5000)) return;
  if (!tracking_ && answered && trackPolls_ >= 5) return;
  trackPollMs_ = now;
  if (!tracking_) trackPolls_++;
  link.send(duml::cameraTrackGet());
}

// The camera pans slower when zoomed in (Walter, 2.6.0). Push the stick further there.
void Controls::updateBoost(float dt) {
  float zoom = usblink::zoom();  // reported seconds late, so our own command counts first
  if (zoomSent_ > 0 && (zoom == 0 || millis() - zoomSentMs_ < 8000)) zoom = zoomSent_;
  zoom = constrain(zoom, 1.0f, 3.0f);
  float step = 3 * min(dt, 0.1f);  // 1x to 3x takes about 0.7 s
  zoomNow_ += constrain(zoom - zoomNow_, -step, step);
  boost_ = 1 + (cfg_.teleBoost / 100.0f - 1) * (zoomNow_ - 1) / 2;
}

// What the stick command reaches at full deflection (OpenPocketCine). Cine and Normal keep
// about the same speed when they move by angles.
static constexpr float kStickTopDps = 67;

void Controls::update(Gimbal& link) {
  if (xSemaphoreTake(gSettingsMutex, 0) == pdTRUE) {
    cfg_ = gSettings;
    xSemaphoreGive(gSettingsMutex);
  }
  const Settings& s = cfg_;
  bool healthy = sbusHealthy();
  float tilt = healthy ? axisValue(s.tilt, us(s.tilt.ch)) : 0;
  float pan = healthy ? axisValue(s.pan, us(s.pan.ch)) : 0;

  // Never start moving because a stick was already deflected (or the wrong
  // channel is assigned) when the link came up.
  if (!armed_) {
    if (healthy && tilt == 0 && pan == 0) {
      armed_ = true;
      usblink::logf("sticks centred -> armed");
    }
    tilt = pan = 0;
  }

  float zoom = healthy ? axisValue(s.zoom, us(s.zoom.ch)) : 0;
  if (healthy && zoom == 0) zoomArmed_ = true;
  link.setZoom(zoomArmed_ ? zoom : 0);

  // Read straight from the switch: the limit must hold before the gimbal has reported.
  auto modeOf = [](Action a) {
    return a == Action::kSpeedSlow ? 0 : a == Action::kSpeedDefault ? 1 : a == Action::kSpeedFast ? 2 : -1;
  };
  bool hasSpeed = false;
  for (const auto& w : s.sw) {
    if (!w.ch) continue;
    for (int p = 0; p < max<int>(w.positions, 2); p++) hasSpeed |= modeOf(w.action[p]) >= 0;
    int mode = w.positions > 1 && healthy ? modeOf(w.action[switchPosition(us(w.ch), w.positions)]) : -1;
    if (mode >= 0) speedMode_ = mode;
  }
  if (!hasSpeed) speedMode_ = -1;
  // Fast Sport has its own top speed in deg/s instead of a percentage.
  bool sport = speedMode_ == 2 && s.fastSport;
  float share = speedMode_ < 0 || sport ? 1 : s.speed[speedMode_] / 100.0f;

  uint32_t nowUs = micros();
  float dt = (nowUs - lastUs_) / 1e6f;
  lastUs_ = nowUs;
  updateBoost(dt);
  // Not while tracking: how the camera mixes angle commands with tracking is unknown.
  // Nor without knowing where the end points are: the normal stick command respects them.
  // Nor in Gimbal Lock: turning the handle moves the end points against the camera.
  fast_ = s.fastSport && (sport || s.angleAll) && !tracking_ && gimbalMode() != 0 && link.fastSafe();
  if (fast_) boost_ = 1;  // an angle is an angle at any zoom
  else tilt *= share, pan *= share;
  tilt = constrain(tilt * boost_, -1.0f, 1.0f);
  pan = constrain(pan * boost_, -1.0f, 1.0f);

  // Optional exponential ramp (OpenPocketCine "Ramp" Soft/Medium).
  if (s.rampTau > 0 && (tilt != 0 || pan != 0)) {
    float k = 1.0f - expf(-dt / s.rampTau);
    rampTilt_ += (tilt - rampTilt_) * k;
    rampPan_ += (pan - rampPan_) * k;
    tilt = rampTilt_;
    pan = rampPan_;
  } else {
    rampTilt_ = tilt;  // releasing the stick stops immediately
    rampPan_ = pan;
  }
  link.setRate(s.stickHz);
  link.setFastRate(sport ? s.fastDps : kStickTopDps * share);
  link.setSmooth(s.fastSmooth);
  link.setEndPoints(s.ends);
  link.setStick(tilt, pan, fast_);

  updateTracking(link, healthy);
  if (!healthy || !usblink::gimbalSeen()) return;

  for (int i = 0; i < kMaxSwitches; i++) {
    const SwitchSettings& w = s.sw[i];
    if (w.ch == 0) continue;
    uint16_t kind = w.ch << 8 | w.positions;
    bool known = primed_ && kind == lastKind_[i];  // editing a switch must not trigger it
    lastKind_[i] = kind;
    if (w.positions == 1) {
      float v = us(w.ch);
      int down = v > 1650 ? 1 : v < 1550 ? 0 : lastPos_[i] == 1;
      if (known && down && lastPos_[i] != 1) {
        bool on = !toggled(i);
        runAction(link, w.action[on ? 0 : 1]);
        toggled_[i] = on;
        toggledMs_[i] = millis();
      }
      lastPos_[i] = down;
      continue;
    }
    int pos = switchPosition(us(w.ch), w.positions);
    Action a = w.action[pos];
    if (!primed_) {
      // When the link comes up, bring the gimbal into the mode/speed the
      // transmitter shows, but never fire one-shot actions like recenter.
      if (isStateAction(a)) runAction(link, a);
    } else if (known && pos != lastPos_[i]) {
      runAction(link, a);
    }
    lastPos_[i] = pos;
  }
  primed_ = true;
}
