#pragma once
#include <stdint.h>

// One event per press: a held or bouncing button must not switch back and forth.
class Button {
 public:
  bool pressed(bool down, uint32_t nowMs) {
    if (down != raw_) {
      raw_ = down;
      since_ = nowMs;
      return false;
    }
    if (down == state_ || nowMs - since_ < kStableMs) return false;
    state_ = down;
    return down;
  }

 private:
  static constexpr uint32_t kStableMs = 30;
  bool raw_ = false, state_ = false;
  uint32_t since_ = 0;
};
