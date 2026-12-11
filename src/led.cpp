#include "led.h"

#include <Arduino.h>

#include "config.h"

namespace {
constexpr int kPins[] = {LED_PINS};
constexpr uint8_t kBrightness = 24;  // of 255, the LED is very bright

void write(uint8_t first, uint8_t second, uint8_t blue) {
  static rmt_obj_t* out[sizeof(kPins) / sizeof(kPins[0])];
  static bool ready = false;
  if (!ready) {
    for (size_t i = 0; i < sizeof(kPins) / sizeof(kPins[0]); i++) {
      out[i] = rmtInit(kPins[i], RMT_TX_MODE, RMT_MEM_64);
      if (out[i]) rmtSetTick(out[i], 100);
    }
    pinMode(WIFI_LED_PIN, OUTPUT);
    ready = true;
  }
  uint32_t bits = first << 16 | second << 8 | blue;
  rmt_data_t data[24];
  for (int i = 0; i < 24; i++) {
    bool on = bits >> (23 - i) & 1;
    data[i].level0 = 1;
    data[i].duration0 = on ? 8 : 4;  // 0.1 us ticks
    data[i].level1 = 0;
    data[i].duration1 = on ? 4 : 8;
  }
  for (auto* o : out) {
    if (o) rmtWriteBlocking(o, data, 24);
  }
}
}  // namespace

void led::show(bool sbus, bool gimbal, bool wifi, bool swapRedGreen) {
  static int last = -1;
  static uint32_t sentMs = 0;
  uint32_t now = millis();
  bool lit = !sbus || gimbal || now % 1000 < 500;
  bool flash = wifi && now % 2000 < 120;
  if (flash) lit = false;
  int state = (lit ? sbus ? 2 : 1 : 0) | (swapRedGreen ? 4 : 0) | (flash ? 8 : 0) | (wifi ? 16 : 0);
  if (state == last && now - sentMs < 1000) return;  // repeat once a second in case a bit got lost
  last = state;
  sentMs = now;
  uint8_t red = lit && !sbus ? kBrightness : 0, green = lit && sbus ? kBrightness : 0;
  // The usual WS2812 takes green first, some boards have LEDs that take red first.
  if (swapRedGreen != bool(LED_RED_FIRST)) write(red, green, flash ? kBrightness : 0);
  else write(green, red, flash ? kBrightness : 0);
  digitalWrite(WIFI_LED_PIN, wifi);
}
