#pragma once
// Paces commands to the gimbal: stick stream (25-100 Hz), everything else queued.
// All methods belong to the control task.
#include <deque>

#include "duml.h"
#include "pose.h"

class Gimbal {
 public:
  // Values in [-1, 1]. (0,0) sends a few centre packets, then silence, so the
  // camera's own joystick keeps working.
  // fast: send angles (04/14) instead of stick values, for speeds the stick command cannot reach.
  void setStick(float tilt, float pan, bool fast = false);
  void setRate(int hz) { stickIntervalMs_ = 1000 / hz; }
  // Fast mode: seconds from standstill to top speed and back, and where to stop.
  void setSmooth(float seconds) { smooth_ = seconds; }
  void setEndPoints(const EndPoints& e) { ends_ = e; }
  // Fast mode only with known position and end points. Pushed past its left end, the gimbal
  // turned all the way round to the other one (Walter, 2.12.1).
  bool fastSafe() const { return pose_.known() && ends_.pan() && ends_.tilt(); }
  const Pose& pose() const { return pose_; }
  // True once after the end points were measured.
  bool takeEndPoints(EndPoints& e);
  bool measuringEnds() const { return endStep_ >= 0; }
  // Zoom speed in [-1, 1], positive = in. 0 sends stop, then silence.
  void setZoom(float v);
  // Speed of the fast mode at full stick, degrees per second.
  void setFastRate(float dps) { fastStep_ = dps; }  // deg/s = tenths of a degree per 0.1 s
  void send(const duml::Frame& f);
  // One short, small test movement: 0..3 = right, left, up, down.
  void pulse(int dir);
  // Tests of the timed angle command: 0/1 = pan 5 deg right/left in 0.5 s, 2/3 = pan 30 deg
  // in 0.3 s, 4/5 = pitch value +5/-5 deg in 0.5 s, 6/7 = 1 s stream of 9 deg every 0.1 s,
  // 8 = find the top speed, see tickMax(),
  // 9 = measure the end points, see tickEnds(),
  // 10 = forget the end points (USB only, after a bench test).
  void timedMove(int test);
  void reset();
  void tick();

 private:
  void startEnds();
  void finishEnds(const char* why);
  void tickEnds(uint32_t now);
  bool automatic() const { return maxStep_ >= 0 || endStep_ >= 0; }
  float plan(float now, float wanted, float roomDown, float roomUp) const;
  void startMax();
  void finishMax(const char* why);
  void tickMax(uint32_t now);
  bool tickFast(uint32_t now);  // true if a packet went out or is waiting
  uint32_t stickIntervalMs_ = 20;
  // True if a test may start; otherwise logs why not.
  bool readyForTest(bool exclusive);

  float stickTilt_ = 0, stickPan_ = 0;
  uint32_t testUntilMs_ = 0;  // until then a stick resting slightly off centre is ignored
  bool testing_ = false;
  bool held_ = false;
  bool stickWasLast_ = false;
  int restFrames_ = 0;
  bool fast_ = false;
  float fastStep_ = 90;
  float runTop_ = 90;  // highest fastStep_ of this movement: Sport to Cine must not brake slower
  Pose pose_;
  EndPoints ends_, newEnds_;
  volatile bool endsReady_ = false;
  volatile int endStep_ = -1;       // end point measurement: current step, -1 = off
  bool endSent_ = false, endMoved_ = false;
  float endLast_ = 0, endFrom_ = 0;
  uint32_t endAtMs_ = 0, endLastMs_ = 0;
  int driveTilt_ = 0, drivePan_ = 0;  // stick deflection of that measurement
  float smooth_ = 0;
  bool fastRun_ = false;            // fast movement going on, also while it slows down
  float stepPan_ = 0, stepTilt_ = 0;  // current speed, tenths of a degree per step
  int maxStep_ = -1;                // top speed test: current step, -1 = off
  bool maxMoved_ = false;           // the movement of this step was sent
  int maxSide_ = -1;
  float maxCentre_ = 0, maxFrom_ = 0, maxAsked_ = 0, maxBest_ = 0, maxYaw_ = 0;
  uint32_t maxAtMs_ = 0, maxYawMs_ = 0, maxStartMs_ = 0, maxEndMs_ = 0;
  int moveStops_ = 0;               // zero moves still to send after a fast movement
  float fastTilt_ = 0, fastPan_ = 0;
  float panRest_ = 0, tiltRest_ = 0;  // fractions of 0.1 deg carried to the next step
  int zoom_ = 0;  // signed speed step, -7..7
  int zoomStops_ = 0;
  uint32_t lastZoomMs_ = 0;
  int pulseDir_ = -1, pulseFrames_ = 0;
  int streamLeft_ = 0, streamYaw_ = 0;
  uint32_t lastStreamMs_ = 0;
  uint16_t tilt_ = duml::kStickCenter, pan_ = duml::kStickCenter;
  uint32_t lastStickMs_ = 0, lastCommandMs_ = 0;
  std::deque<duml::Frame> queue_;
};
