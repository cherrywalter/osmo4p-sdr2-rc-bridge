#pragma once
// SBUS receiver: 100000 baud, 8E2, inverted. The ESP32 UART inverts in
// hardware, so no external inverter transistor is needed.
#include <Arduino.h>

class SbusReceiver {
 public:
  void begin(int rxPin, int uartNum);
  // Call often. Returns true when a new valid frame arrived.
  bool poll();
  void discard();  // drop everything received so far
  // One received byte; true when it completes a valid frame.
  bool feed(uint8_t b);

  uint16_t channel(int oneBased) const;  // raw 11-bit value, 0 if out of range
  bool failsafe() const { return failsafe_; }
  bool frameLost() const { return frameLost_; }
  uint32_t lastFrameMs() const { return lastFrameMs_; }
  uint32_t frameCount() const { return frames_; }

 private:
  void decode();

  HardwareSerial* serial_ = nullptr;
  uint8_t buf_[25] = {};
  uint8_t pos_ = 0;
  uint16_t ch_[16] = {};
  bool failsafe_ = true;
  bool frameLost_ = true;
  uint32_t lastFrameMs_ = 0;
  uint32_t frames_ = 0;
};
