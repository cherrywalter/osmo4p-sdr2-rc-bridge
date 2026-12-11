#include "sbus.h"

#include <driver/gpio.h>

void SbusReceiver::begin(int rxPin, int uartNum) {
  serial_ = new HardwareSerial(uartNum);
  // 100 kBaud, 8 data bits, even parity, 2 stop bits, signal inverted.
  serial_->begin(100000, SERIAL_8E2, rxPin, -1, true);
  // Inverted SBUS idles low: keep an unconnected pin quiet.
  gpio_set_pull_mode(static_cast<gpio_num_t>(rxPin), GPIO_PULLDOWN_ONLY);
}

bool SbusReceiver::poll() {
  bool got = false;
  while (serial_ && serial_->available()) got |= feed(serial_->read());
  return got;
}

void SbusReceiver::discard() {
  while (serial_ && serial_->available()) serial_->read();
}

bool SbusReceiver::feed(uint8_t b) {
  if (pos_ == 0 && b != 0x0F) return false;  // header
  buf_[pos_++] = b;
  if (pos_ < 25) return false;
  // Footer is 0x00 (some receivers send 0x04/0x14/0x24/0x34 telemetry slots).
  if ((buf_[24] & 0x0F) == 0x00 || (buf_[24] & 0x0F) == 0x04) {
    decode();
    pos_ = 0;
    return true;
  }
  // Bad footer: we locked onto a 0x0F inside the data. Resync on the next one.
  pos_ = 0;
  for (int i = 1; i < 25; i++) {
    if (buf_[i] != 0x0F) continue;
    pos_ = 25 - i;
    memmove(buf_, buf_ + i, pos_);
    break;
  }
  return false;
}

void SbusReceiver::decode() {
  const uint8_t* d = buf_ + 1;
  uint32_t acc = 0;
  int bits = 0, idx = 0, ch = 0;
  while (ch < 16) {
    while (bits < 11) {
      acc |= static_cast<uint32_t>(d[idx++]) << bits;
      bits += 8;
    }
    ch_[ch++] = acc & 0x07FF;
    acc >>= 11;
    bits -= 11;
  }
  uint8_t flags = buf_[23];
  frameLost_ = flags & 0x04;
  failsafe_ = flags & 0x08;
  lastFrameMs_ = millis();
  frames_++;
}

uint16_t SbusReceiver::channel(int oneBased) const {
  if (oneBased < 1 || oneBased > 16) return 0;
  return ch_[oneBased - 1];
}
