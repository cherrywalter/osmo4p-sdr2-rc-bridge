#pragma once
// Configuration Wi-Fi with a captive portal: web UI on http://192.168.4.1/ and
// the diagnostic page on /diag. The gimbal link keeps running meanwhile.
#include <Arduino.h>

#include "controls.h"
#include "sbus.h"

namespace portal {

void begin(SbusReceiver& sbus, Controls& controls, Gimbal& gimbal);  // no effect while running
void stop();  // turns the Wi-Fi off with the next loop()
void loop();
bool running();

}  // namespace portal
