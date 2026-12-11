#pragma once
// The RGB LED on the board. Red = power, no valid SBUS. Green blinking = SBUS ok, the gimbal
// is not reporting yet. Green = SBUS ok and the gimbal reports. A short blue flash every
// 2 s = setup Wi-Fi on. An optional second LED on WIFI_LED_PIN is lit while it is on.
namespace led {
void show(bool sbus, bool gimbal, bool wifi, bool swapRedGreen);  // call often, sends only when needed
}
