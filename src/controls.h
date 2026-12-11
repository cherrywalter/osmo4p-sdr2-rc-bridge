#pragma once
// SBUS -> gimbal mapping driven by gSettings.
#include "gimbal.h"
#include "sbus.h"
#include "settings.h"

// Calibrated channel value, 1000..2000 us.
float channelUs(const ChannelCal& c, uint16_t raw);
// Normalised stick position in [-1, 1] after inversion, deadzone, expo and
// sensitivity. The web page repeats this math for its preview.
float axisValue(const AxisSettings& a, float us);
// 0 / 1 / 2 for a switch at `us` with the given number of positions.
int switchPosition(float us, int positions);
const char* actionName(Action a);

class Controls {
 public:
  explicit Controls(SbusReceiver& sbus) : sbus_(sbus) {}
  // Forget switch states so the next update re-applies mode/speed once.
  void reset();
  // False until both sticks were centred once after a (re)connect.
  bool armed() const { return armed_; }
  void update(Gimbal& link);
  bool sbusHealthy() const;
  int speedMode() const { return speedMode_; }  // 0 Cine, 1 Normal, 2 Sport, -1 = no switch
  String stickText() const;  // values behind the sticks, for the diagnostic page
  // 0 Gimbal Lock, 1 FPV, 2 Follow, 3 Tilt-Lock, -1 unknown. The camera reports seconds late,
  // so our own command counts first.
  int gimbalMode() const;
  bool fast() const { return fast_; }     // Sport by angle commands is in use
  float boost() const { return boost_; }  // current zoom compensation, 1 = none
  // Button slots: true while the first action is the active one.
  bool toggled(int slot) const;

 private:
  void runAction(Gimbal& link, Action a);
  float us(int ch) const;
  void updateBoost(float dt);
  void updateTracking(Gimbal& link, bool healthy);

  SbusReceiver& sbus_;
  int lastPos_[kMaxSwitches] = {};
  uint16_t lastKind_[kMaxSwitches] = {};  // channel and type the position belongs to
  bool toggled_[kMaxSwitches] = {};
  uint32_t toggledMs_[kMaxSwitches] = {};
  volatile int speedMode_ = -1;
  volatile int modeSent_ = -1;  // last mode we commanded, as gimbalMode()
  volatile uint32_t modeSentMs_ = 0;
  float zoomSent_ = 0;  // last zoom we commanded, 0 = none yet
  uint32_t zoomSentMs_ = 0;
  float zoomNow_ = 1;  // follows the zoom without a jump
  volatile float boost_ = 1;
  volatile bool fast_ = false;
  bool primed_ = false;
  bool tracking_ = false;  // we started it and have not ended it
  uint16_t trackId_ = 0;
  uint32_t healthyMs_ = 0, trackPollMs_ = 0;
  int trackPolls_ = 0;
  volatile bool armed_ = false;
  bool zoomArmed_ = false;  // separate: CH3 may be a throttle that does not self-centre
  Settings cfg_;  // private copy, refreshed from gSettings
  float rampTilt_ = 0, rampPan_ = 0;
  uint32_t lastUs_ = 0;
};
