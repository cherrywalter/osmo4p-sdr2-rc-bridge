#include "gimbal.h"

#include <Arduino.h>

#include "usb_link.h"

namespace {
constexpr uint32_t kPulseIntervalMs = 40;    // test pulses stay at 25 Hz
constexpr uint32_t kCommandIntervalMs = 50;  // gap between queued commands
constexpr uint32_t kZoomIntervalMs = 100;   // repeat while held
constexpr int kZoomStops = 3;
constexpr int kRestFrames = 5;               // centre is repeated: there is no ACK
constexpr int kPulseFrames = 12;             // 0.5 s
constexpr int kPulseDeflection = 100;        // full travel is 550
constexpr size_t kMaxQueue = 16;
// Fast mode: one relative move of 0.1 s every 0.1 s. The camera follows pan up to 36 deg
// per step (max speed test, 2.10.0: 354 of 358 deg/s).
constexpr uint32_t kFastIntervalMs = 100;
constexpr int kMoveStops = 2;
constexpr float kEndMargin = 40;             // stay 4 deg away from the end points (tenths)
constexpr float kMinBrakeSteps = 3;          // brake before an end point over at least 0.3 s
// End point measurement: push with the normal stick command, the camera handles its stops then.
constexpr int kEndDeflection = 300;          // of 550
constexpr uint32_t kEndWaitMs = 8500;
constexpr float kRestNoise = 0.005f;
constexpr float kRestTolerance = 0.15f;      // stick output that still counts as "let go" for a test
// Top speed test. Swings between 45 deg left and right of the centre, faster each time.
constexpr int kMaxSpeeds[] = {60, 120, 150, 180, 240, 300, 360};
constexpr int kMaxSteps = sizeof(kMaxSpeeds) / sizeof(kMaxSpeeds[0]);
constexpr float kMaxSwing = 45;              // the left end is at -48
constexpr uint32_t kMaxWaitMs = 8500;        // the camera reports up to 6 s late
const char* const kPulseNames[] = {"right", "left", "up", "down"};

uint16_t axis(float v) {
  return static_cast<uint16_t>(lroundf(duml::kStickCenter + v * duml::kStickTravel));
}
}  // namespace

void Gimbal::setStick(float tilt, float pan, bool fast) {
  stickTilt_ = tilt, stickPan_ = pan;
  if (testing_) {
    bool moved = fabsf(tilt) > kRestTolerance || fabsf(pan) > kRestTolerance;
    if (moved || static_cast<int32_t>(millis() - testUntilMs_) >= 0) testing_ = false;
    else tilt = pan = 0;
  }
  // Half a percent (about 0.3 deg/s) is a stick that rests beside its centre, not a
  // movement. Without this the stream never ends and overrides everything else.
  if (fabsf(tilt) < kRestNoise) tilt = 0;
  if (fabsf(pan) < kRestNoise) pan = 0;
  // Changing the kind of command: end the old movement completely first.
  if (fast != fast_) {
    if (held_ || fastRun_ || restFrames_ > 0 || moveStops_ > 0) tilt = pan = 0;
    else fast_ = fast;
  }
  bool held = tilt != 0 || pan != 0;
  if (fast_) {
    fastTilt_ = tilt;
    fastPan_ = pan;
    if (held) {
      pulseDir_ = -1;  // the pilot always wins over a test
      streamLeft_ = 0;
      restFrames_ = moveStops_ = 0;
      if (!fastRun_) panRest_ = tiltRest_ = stepPan_ = stepTilt_ = 0, runTop_ = fastStep_;
      fastRun_ = true;
    } else if (fastRun_ && smooth_ <= 0) {
      fastRun_ = false;
      moveStops_ = kMoveStops;
      lastStreamMs_ = millis() - kFastIntervalMs;  // stop right away
    }
    held_ = held;
    return;
  }
  if (held) {
    tilt_ = axis(tilt);
    pan_ = axis(pan);
    pulseDir_ = -1;  // the pilot always wins over a test
    streamLeft_ = 0;
  } else if (held_) {
    restFrames_ = kRestFrames;
    lastStickMs_ = millis() - kPulseIntervalMs;  // stop right away
  }
  held_ = held;
}

void Gimbal::setZoom(float v) {
  int step = v == 0 ? 0 : constrain(static_cast<int>(ceilf(fabsf(v) * 7)), 1, 7) * (v > 0 ? 1 : -1);
  if (step == zoom_) return;
  if (step == 0) zoomStops_ = kZoomStops;
  // Stopping and reversing must not wait for the next repeat.
  if (step == 0 || zoom_ == 0 || (step > 0) != (zoom_ > 0)) lastZoomMs_ = millis() - kZoomIntervalMs;
  zoom_ = step;
}

void Gimbal::send(const duml::Frame& f) {
  if (queue_.size() < kMaxQueue) queue_.push_back(f);
}

bool Gimbal::readyForTest(bool exclusive) {
  if (automatic() || (exclusive && usblink::testRunning())) {
    usblink::logf("test ignored: the last one is still being measured");
    return false;
  }
  if (fabsf(stickTilt_) > kRestTolerance || fabsf(stickPan_) > kRestTolerance) {
    usblink::logf("test ignored: stick not centred (pan %.0f %%, tilt %.0f %%)", stickPan_ * 100, stickTilt_ * 100);
    return false;
  }
  if (held_ || fastRun_) {
    if (held_) usblink::logf("note: stick rests off centre (pan %.1f %%, tilt %.1f %%), ignored during the test", stickPan_ * 100,
                  stickTilt_ * 100);
    if (fast_) moveStops_ = kMoveStops;  // end the stick movement properly
    else restFrames_ = kRestFrames;
    held_ = fastRun_ = false;
  }
  testing_ = true;
  testUntilMs_ = millis() + 4000;
  return true;
}

void Gimbal::pulse(int dir) {
  if (!readyForTest(false)) return;  // small nudges may follow each other
  pulseDir_ = dir & 3;
  pulseFrames_ = 0;
  usblink::recordGimbal(8000);
  usblink::logf("pulse %s", kPulseNames[pulseDir_]);
}

void Gimbal::timedMove(int test) {
  if (test == 10) {
    newEnds_ = EndPoints();
    endsReady_ = true;
    usblink::logf("end points: cleared");
    return;
  }
  if (test == 9 && usblink::gimbalMode() == 0) {
    usblink::logf("end points: not in Gimbal Lock, switch to Follow first");
    return;
  }
  if (!readyForTest(true)) return;
  static const struct { int8_t yaw, pitch, tenths; } kMoves[] = {{5, 0, 5}, {30, 0, 3}, {0, 5, 5}, {9, 0, 1}};
  const auto& m = kMoves[(test >> 1) & 3];
  int sign = test & 1 ? -1 : 1;
  usblink::recordGimbal(8000);
  if (test == 8) return startMax();
  if (test == 9) return startEnds();
  if (test >= 6) {
    usblink::logf("test: stream, pan %d deg every 0.1 s for 1 s", sign * m.yaw);
    streamYaw_ = sign * m.yaw * 10;
    streamLeft_ = 10;
    return;
  }
  usblink::logf("test: pan %d, pitch %d deg in 0.%d s", sign * m.yaw, sign * m.pitch, m.tenths);
  send(duml::gimbalMoveBy(sign * m.yaw * 10, sign * m.pitch * 10, m.tenths));
}

void Gimbal::reset() {
  queue_.clear();
  moveStops_ = 0;
  streamLeft_ = 0;
  if (maxStep_ >= 0) usblink::logf("max speed test stopped: connection restarted");
  maxStep_ = -1;
  if (endStep_ >= 0) usblink::logf("end points: stopped, connection restarted");
  endStep_ = -1;
  fastRun_ = false;
  pose_.external(millis());
  testing_ = false;
  pulseDir_ = -1;
}

void Gimbal::startMax() {
  usblink::logf("max speed test: centring first");
  send(duml::gimbalRecenter());
  maxStep_ = 0;
  maxMoved_ = false;
  maxSide_ = -1;
  maxBest_ = 0;
  maxAtMs_ = millis() + kMaxWaitMs;
}

void Gimbal::finishMax(const char* why) {
  usblink::logf("max speed test finished (%s): best %.0f deg/s on average per swing", why, maxBest_);
  maxStep_ = -1;
  testing_ = false;
}

// The reports arrive seconds late and unevenly, so their timing says little. Every swing is
// cut off by a zero move instead: distance covered / time until that cut = real speed.
void Gimbal::tickMax(uint32_t now) {
  if (maxStep_ < 0) return;
  if (!testing_) {  // setStick() saw the pilot move a stick
    streamLeft_ = 0;
    moveStops_ = kMoveStops;
    return finishMax("stick moved");
  }
  testUntilMs_ = now + 4000;
  float yaw = usblink::yaw();
  if (fabsf(yaw - maxYaw_) > 0.5f) {
    maxYaw_ = yaw;
    maxYawMs_ = now;
  }
  if (static_cast<int32_t>(now - maxAtMs_) < 0 || streamLeft_ > 0 || moveStops_ > 0) return;
  if (now - maxYawMs_ < 1000 && now - maxAtMs_ < 5000) return;  // still arriving

  if (maxMoved_) {
    float moved = remainderf(yaw - maxFrom_, 360) * maxSide_;
    float secs = (maxEndMs_ - maxStartMs_) / 1000.0f;
    float speed = moved / secs;
    usblink::logf("max speed test: asked %.0f deg/s, moved %.1f of %.1f deg in %.2f s = %.0f deg/s",
                  maxAsked_ / secs, moved, maxAsked_, secs, speed);
    maxBest_ = max(maxBest_, speed);
    maxSide_ = -maxSide_;
    bool follows = moved > maxAsked_ * 0.75f && moved < maxAsked_ * 1.25f;
    if (!follows || ++maxStep_ >= kMaxSteps) {
      finishMax(follows ? "all steps done" : "camera no longer follows");
      send(duml::gimbalRecenter());
      return;
    }
  } else {
    maxCentre_ = yaw;
  }
  float way = remainderf(maxCentre_ + maxSide_ * kMaxSwing - yaw, 360);
  if (way * maxSide_ < 20) {
    finishMax("unexpected position");
    send(duml::gimbalRecenter());
    return;
  }
  // Whole steps at exactly this speed (deg/s = tenths of a degree per 0.1 s), never faster.
  streamYaw_ = maxSide_ * kMaxSpeeds[maxStep_];
  streamLeft_ = max(2, static_cast<int>(fabsf(way) * 10 / kMaxSpeeds[maxStep_] + 0.2f));
  maxAsked_ = fabsf(streamYaw_ * streamLeft_ / 10.0f);
  maxFrom_ = yaw;
  maxStartMs_ = 0;
  maxMoved_ = true;
  maxAtMs_ = now + kMaxWaitMs;
  usblink::recordGimbal(8000);
}

// Next speed of one axis (tenths of a degree per step): ramps up and down evenly and brakes so
// that it comes to rest at the end points. The rooms are the way left to each of them.
float Gimbal::plan(float now, float wanted, float roomDown, float roomUp) const {
  float top = max(runTop_, 1.0f);
  if (smooth_ > 0) {
    float change = top / max(smooth_ * 10, 1.0f);
    wanted = now + constrain(wanted - now, -change, change);
  }
  float brake = top / max(smooth_ * 10, kMinBrakeSteps);
  // Fastest speed from which `brake` per step still ends inside the room.
  auto limit = [brake](float room) { return brake * (sqrtf(0.25f + 2 * max(room, 0.0f) / brake) - 0.5f); };
  return constrain(wanted, -limit(roomDown), limit(roomUp));
}

bool Gimbal::tickFast(uint32_t now) {
  if ((!fastRun_ && moveStops_ <= 0) || now - lastStreamMs_ < kFastIntervalMs) return false;
  if (!fastRun_) {
    // A zero move replaces the running one (OpenCine stops the same way).
    if (usblink::sendFrame(duml::gimbalMoveBy(0, 0, 1))) {
      lastStreamMs_ = now;
      if (moveStops_-- == kMoveStops) maxEndMs_ = now;
    }
    return true;
  }
  runTop_ = max(runTop_, fastStep_);
  // Unknown position or end points: no limit.
  bool panEnds = pose_.known() && ends_.pan(), tiltEnds = pose_.known() && ends_.tilt();
  auto room = [](bool limited, float degrees) { return limited ? degrees * 10 - kEndMargin : 1e6f; };
  float pan = plan(stepPan_, fastPan_ * fastStep_, room(panEnds, pose_.pan() - ends_.panMin),
                   room(panEnds, ends_.panMax - pose_.pan()));
  float tilt = plan(stepTilt_, fastTilt_ * fastStep_, room(tiltEnds, pose_.tilt() - ends_.tiltMin),
                    room(tiltEnds, ends_.tiltMax - pose_.tilt()));
  if (!held_ && fabsf(pan) < 0.5f && fabsf(tilt) < 0.5f) {
    fastRun_ = false;
    stepPan_ = stepTilt_ = 0;
    moveStops_ = kMoveStops;
    return false;
  }
  int p = lroundf(pan + panRest_), t = lroundf(tilt + tiltRest_);
  // Nothing to do, e.g. resting at an end point: do not push.
  if ((p || t) && !usblink::sendFrame(duml::gimbalMoveBy(p, -t, 1))) return true;  // negative pitch tilts up
  panRest_ += pan - p;
  tiltRest_ += tilt - t;
  stepPan_ = pan;
  stepTilt_ = tilt;
  pose_.moved(now, p / 10.0f, t / 10.0f);
  lastStreamMs_ = now;
  return p || t;
}

void Gimbal::startEnds() {
  usblink::logf("end points: centring first");
  send(duml::gimbalRecenter());
  endStep_ = 0;
  endSent_ = false;
  endAtMs_ = millis() + kEndWaitMs;
}

void Gimbal::finishEnds(const char* why) {
  usblink::logf("end points: %s", why);
  endStep_ = -1;
  testing_ = false;
  driveTilt_ = drivePan_ = 0;
  restFrames_ = kRestFrames;
}

bool Gimbal::takeEndPoints(EndPoints& e) {
  if (!endsReady_) return false;
  e = newEnds_;
  endsReady_ = false;
  return true;
}

// Push gently to every end point and read the angle where the gimbal comes to rest.
void Gimbal::tickEnds(uint32_t now) {
  if (endStep_ < 0) return;
  if (!testing_) return finishEnds("stopped, stick moved");
  testUntilMs_ = now + 4000;
  bool tiltAxis = endStep_ >= 3;  // steps: pan left, pan right, centre, tilt down, tilt up
  float at = tiltAxis ? usblink::pitch() : unwrapPan(usblink::yaw());
  if (fabsf(at - endLast_) > 0.5f) {
    endLast_ = at;
    endLastMs_ = now;
  }
  if (endSent_ && fabsf(at - endFrom_) > 5) endMoved_ = true;
  if (static_cast<int32_t>(now - endAtMs_) < 0) return;
  if (now - endLastMs_ < 2000) {
    if (now - endAtMs_ < 20000) return;
    return finishEnds("stopped, the gimbal does not come to rest");
  }
  if (endStep_ == 2 && !endSent_) {
    endSent_ = true;
    send(duml::gimbalRecenter());
    endAtMs_ = now + kEndWaitMs;
    return;
  }
  if (endSent_) {
    if (endStep_ != 2) {
      if (!endMoved_) return finishEnds("stopped, the gimbal did not move");
      int16_t v = lroundf(at);
      (endStep_ == 0 ? newEnds_.panMin : endStep_ == 1 ? newEnds_.panMax : endStep_ == 3 ? newEnds_.tiltMin : newEnds_.tiltMax) = v;
      usblink::logf("end points: %s %d deg", endStep_ == 0 ? "pan left" : endStep_ == 1 ? "pan right" : endStep_ == 3 ? "tilt down" : "tilt up", v);
    }
    driveTilt_ = drivePan_ = 0;
    restFrames_ = kRestFrames;
    endSent_ = false;
    endStep_ = endStep_ + 1;
    if (endStep_ == 5) {
      const EndPoints& e = newEnds_;
      bool ok = e.panMin <= -20 && e.panMin >= -100 && e.panMax >= 45 && e.panMax <= 260 && e.tiltMin <= -10 &&
                e.tiltMin >= -120 && e.tiltMax >= 10 && e.tiltMax <= 150;
      finishEnds(ok ? "finished, saved" : "finished, but the values are not plausible: not saved");
      endsReady_ = ok;
      send(duml::gimbalRecenter());
    }
    return;
  }
  endSent_ = true;
  endMoved_ = false;
  endFrom_ = at;
  (tiltAxis ? driveTilt_ : drivePan_) = endStep_ == 0 || endStep_ == 3 ? -kEndDeflection : kEndDeflection;
  endAtMs_ = now + kEndWaitMs;
}

void Gimbal::tick() {
  uint32_t now = millis();
  if (usblink::gimbalSeen()) {
    // Tracking turns the gimbal; in Gimbal Lock turning the handle does.
    if (usblink::tracking() == 1 || usblink::gimbalMode() == 0) pose_.external(now);
    pose_.report(now, usblink::yaw(), usblink::pitch());
  }
  tickMax(now);
  tickEnds(now);
  if (tickFast(now)) return;
  if (streamLeft_ > 0 && now - lastStreamMs_ >= 100) {
    if (usblink::sendFrame(duml::gimbalMoveBy(streamYaw_, 0, 1))) {
      lastStreamMs_ = now;
      pose_.external(now);
      if (maxStep_ >= 0 && maxStartMs_ == 0) maxStartMs_ = now;
      if (--streamLeft_ == 0 && maxStep_ >= 0) moveStops_ = kMoveStops;
    }
    return;
  }
  bool zoomDue = (zoom_ || zoomStops_ > 0) && now - lastZoomMs_ >= kZoomIntervalMs;
  // After a movement, wait for its stop packets: they would also end a recenter.
  bool stopping = !held_ && (moveStops_ > 0 || fastRun_ || restFrames_ > 0);
  bool commandDue = !queue_.empty() && !stopping && now - lastCommandMs_ >= kCommandIntervalMs;
  // Take turns, so a fast stick stream cannot starve zoom and switches.
  bool yield = stickWasLast_ && (zoomDue || commandDue);
  if (!yield && now - lastStickMs_ >= (held_ ? stickIntervalMs_ : kPulseIntervalMs)) {
    uint16_t tilt = duml::kStickCenter, pan = duml::kStickCenter;
    bool due = true;
    if (fastRun_) {
      due = false;  // tickFast() moves the gimbal
    } else if (held_) {
      tilt = tilt_;
      pan = pan_;
    } else if (driveTilt_ || drivePan_) {
      tilt += driveTilt_;
      pan += drivePan_;
    } else if (pulseDir_ >= 0) {
      int d = pulseDir_ & 1 ? -kPulseDeflection : kPulseDeflection;
      (pulseDir_ < 2 ? pan : tilt) += d;
    } else {
      due = restFrames_ > 0;
    }
    if (due) {
      bool ok = usblink::sendFrame(duml::gimbalStick(tilt, pan));
      if (!ok) return;  // previous packet still waiting: retry with the newest value
      lastStickMs_ = now;
      stickWasLast_ = true;
      pose_.external(now);
      if (driveTilt_ || drivePan_) return;
      if (!held_ && pulseDir_ >= 0) {
        if (++pulseFrames_ >= kPulseFrames) {
          pulseDir_ = -1;
          restFrames_ = kRestFrames;
        }
      } else if (!held_) {
        restFrames_--;
      }
      return;
    }
  }
  if (zoomDue) {
    bool ok = usblink::sendFrame(zoom_ ? duml::cameraZoomRate(abs(zoom_), zoom_ > 0) : duml::cameraZoomStop());
    if (ok) {
      lastZoomMs_ = now;
      stickWasLast_ = false;
      if (!zoom_) zoomStops_--;
    }
    return;
  }
  if (commandDue && usblink::sendFrame(queue_.front())) {
    const duml::Frame& f = queue_.front();
    if (f.cmdSet == 0x04 && f.cmdId == 0x4C && f.payload[0] == 0xFE && f.payload[1] == 0x08 && !fastRun_) {
      pose_.recentred(now);
    } else if ((f.cmdSet == 0x04 && (f.cmdId == 0x4C || f.cmdId == 0x14)) || (f.cmdSet == 0x02 && f.cmdId == 0xA6)) {
      pose_.external(now, 2500);
    }
    queue_.pop_front();
    lastCommandMs_ = now;
    stickWasLast_ = false;
  }
}
