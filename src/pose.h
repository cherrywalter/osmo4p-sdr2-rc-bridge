#pragma once
// Where the gimbal is right now. The camera reports its angles about 5.4 s late, so this adds
// up our own angle commands and corrects the sum with reports from quiet moments.
// Display angles in degrees: pan to the right and tilt up are positive, 0/0 = recentred.
#include <cmath>
#include <cstdint>
#include <deque>

// End points of the gimbal, degrees. Equal values = not measured yet.
struct EndPoints {
  int16_t panMin = 0, panMax = 0, tiltMin = 0, tiltMax = 0;
  bool pan() const { return panMax > panMin; }
  bool tilt() const { return tiltMax > tiltMin; }
};

// The camera wraps pan at 180 deg. The gap it cannot reach lies between about -135 and -60.
inline float unwrapPan(float yaw) { return yaw < -100 ? yaw + 360 : yaw; }

class Pose {
 public:
  uint32_t delay() const { return delay_; }
  bool known() const { return known_; }
  float pan() const { return basePan_ + sumPan_; }
  float tilt() const { return baseTilt_ + sumTilt_; }

  // We sent a relative move.
  void moved(uint32_t now, float pan, float tilt) {
    if (pan == 0 && tilt == 0) return;
    if (moves_.empty() && known_ && !timing_ && static_cast<int32_t>(now - quietFrom_) > static_cast<int32_t>(oldest())) {
      timing_ = true;  // first move after a pause: time it until the report changes
      timedFrom_ = now;
      timedPan_ = lastPan_;
      timedTilt_ = lastTilt_;
    }
    sumPan_ += pan;
    sumTilt_ += tilt;
    moves_.push_back({now, pan, tilt});
  }
  // Something moves the gimbal by an unknown amount until `now` + `ms`.
  void external(uint32_t now, uint32_t ms = 0) {
    known_ = timing_ = centring_ = false;
    quietFrom_ = now + ms;
  }
  // Recenter was sent. Only trusted once it had time to finish undisturbed: any movement
  // before that calls external() and ends it.
  void recentred(uint32_t now) {
    known_ = timing_ = false;
    centring_ = true;
    quietFrom_ = now + kCentringMs;
  }
  // Call often with the latest report.
  void report(uint32_t now, float pan, float tilt) {
    lastPan_ = pan;
    lastTilt_ = tilt;
    if (centring_ && static_cast<int32_t>(now - quietFrom_) >= 0) {
      centring_ = false;
      basePan_ = -sumPan_;
      baseTilt_ = -sumTilt_;
      known_ = true;
    }
    if (timing_ && (fabsf(remainderf(pan - timedPan_, 360)) > 1 || fabsf(tilt - timedTilt_) > 1)) {
      timing_ = false;
      uint32_t took = now - timedFrom_;
      if (took > 1000 && took < 9000) delay_ = (delay_ + took) / 2;
    }
    if (timing_ && now - timedFrom_ > 9000) timing_ = false;
    while (!moves_.empty() && now - moves_.front().at > oldest()) moves_.pop_front();
    if (static_cast<int32_t>(now - quietFrom_) < static_cast<int32_t>(oldest())) return;
    // Only use it if we sent no move around the time the report was made.
    float laterPan = 0, laterTilt = 0;
    for (const auto& m : moves_) {
      if (now - m.at > delay_ - 500) return;
      laterPan += m.pan;
      laterTilt += m.tilt;
    }
    basePan_ = unwrapPan(pan) - (sumPan_ - laterPan);
    baseTilt_ = tilt - (sumTilt_ - laterTilt);
    known_ = true;
  }

 private:
  static constexpr uint32_t kCentringMs = 3500;  // 126 deg took 1.9 s (2.10.0)
  uint32_t oldest() const { return delay_ + 700; }  // includes the end of the movement itself
  struct Move { uint32_t at; float pan, tilt; };
  std::deque<Move> moves_;
  float sumPan_ = 0, sumTilt_ = 0, basePan_ = 0, baseTilt_ = 0;
  bool known_ = false, centring_ = false;
  uint32_t quietFrom_ = 0;
  uint32_t delay_ = 5500;  // how late reports are; 5.3 to 5.8 s measured with 2.9.0 and 2.10.0
  bool timing_ = false;
  uint32_t timedFrom_ = 0;
  float timedPan_ = 0, timedTilt_ = 0, lastPan_ = 0, lastTilt_ = 0;
};
