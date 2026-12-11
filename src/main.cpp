// Osmo4P-SDR2-RC: RC transmitter (SBUS) -> gimbal of a DJI Osmo Pocket 4 Pro,
// through the USB port of a DJI SDR Transmission 2 receiver.
//
// Sticks and commands run in their own task, so the web page can never delay them.
// Pressing BOOT while running turns the configuration Wi-Fi (http://192.168.4.1/) on or off.
#include <Arduino.h>

#include "button.h"
#include "config.h"
#include "controls.h"
#include "gimbal.h"
#include "led.h"
#include "portal.h"
#include "sbus.h"
#include "settings.h"
#include "usb_link.h"

namespace {

SbusReceiver sbus;
Controls controls(sbus);
Gimbal gimbal;

// Where time gets lost: pauses of this task and gaps between SBUS frames.
volatile uint32_t loopMaxMs = 0, sbusMaxMs = 0;

void watchTiming() {
  static uint32_t lastLoop = 0, lastFrame = 0, lastCount = 0;
  uint32_t now = millis();
  if (lastLoop && now - lastLoop > loopMaxMs) loopMaxMs = now - lastLoop;
  if (lastLoop && now - lastLoop > 50) usblink::logf("control task paused %lu ms", (unsigned long)(now - lastLoop));
  lastLoop = now;
  if (sbus.frameCount() == lastCount) return;
  uint32_t gap = lastCount ? now - lastFrame : 0;
  if (gap > sbusMaxMs) sbusMaxMs = gap;
  if (gap > 100) usblink::logf("sbus gap %lu ms", (unsigned long)gap);
  lastCount = sbus.frameCount();
  lastFrame = now;
}

String timingText() {
  static uint32_t count = 0, at = 0;
  uint32_t now = millis(), frames = sbus.frameCount();
  float hz = at && now > at ? (frames - count) * 1000.0f / (now - at) : 0;
  count = frames;
  at = now;
  char line[160];
  snprintf(line, sizeof(line), "sbus: %.0f frames/s since last view, max gap %lu ms | control task: max pause %lu ms\n",
           hz, (unsigned long)sbusMaxMs, (unsigned long)loopMaxMs);
  const Pose& p = gimbal.pose();
  const EndPoints& e = gSettings.ends;
  char pose[190];
  snprintf(pose, sizeof(pose), "position now: %s pan %.0f, tilt %.0f | end points: pan %d to %d, tilt %d to %d%s | reports %.1f s late\n",
           p.known() ? "about" : "unknown, last guess", p.pan(), p.tilt(), e.panMin, e.panMax, e.tiltMin, e.tiltMax,
           e.pan() ? "" : " (not measured)", p.delay() / 1000.0f);
  return line + controls.stickText() + pose;
}

void controlTask(void*) {
  bool wasConnected = false;
  for (;;) {
    // Bench test: injected frames replace the real receiver until 3 s after the last one.
    static uint32_t testUntil = 0;
    if (millis() >= testUntil) sbus.poll();
    else sbus.discard();
    watchTiming();
    uint8_t frame[25];
    if (usblink::takeTestSbus(frame)) {
      testUntil = millis() + 3000;
      for (uint8_t b : frame) sbus.feed(b);
    }

    bool connected = usblink::connected();
    if (connected != wasConnected || usblink::takeRelockRequest()) {
      wasConnected = connected;
      controls.reset();
      gimbal.reset();
    }
    controls.update(gimbal);
    int dir = usblink::takePulseRequest();
    bool query = usblink::takeQueryRequest();
    if (connected) {
      if (dir >= 4) gimbal.timedMove(dir - 4);
      else if (dir >= 0) gimbal.pulse(dir);
      if (query) {
        gimbal.send(duml::gimbalParamsGet());
        usblink::logf("query: gimbal 04/50 GET");
        usblink::logStats();
      }
      gimbal.tick();
    }
    vTaskDelay(1);
  }
}

}  // namespace

void setup() {
  Serial.setTxBufferSize(4096);  // logging must not block the USB task
  Serial.begin(115200);
  pinMode(SETUP_BUTTON_PIN, INPUT_PULLUP);
  settingsLoad();
  settingsPublish();
  led::show(false, false, false, gSettings.ledSwap);
  sbus.begin(SBUS_RX_PIN, SBUS_UART_NUM);
  usblink::setExtraDiag(timingText);
  usblink::begin();
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, 5, nullptr, 1);
}

void loop() {
  usblink::loop(!portal::running());
  static Button button;
  bool pressed = button.pressed(digitalRead(SETUP_BUTTON_PIN) == LOW, millis());
  if (pressed && portal::running()) portal::stop();
  else if (pressed || usblink::takeWifiRequest()) portal::begin(sbus, controls, gimbal);
  portal::loop();

  EndPoints ends;
  if (gimbal.takeEndPoints(ends)) {
    xSemaphoreTake(gSettingsMutex, portMAX_DELAY);
    gSettings.ends = ends;
    xSemaphoreGive(gSettingsMutex);
    settingsPublish();
    if (!settingsSave()) usblink::logf("end points: saving failed");
  }

  static bool hadSbus = false;
  bool ok = controls.sbusHealthy();
  led::show(ok, usblink::gimbalSeen(), portal::running(), gSettings.ledSwap);
  if (ok != hadSbus) {
    hadSbus = ok;
    usblink::logf("sbus: %s", ok ? "ok" : "lost or failsafe -> stop");
  }
  delay(2);
}
