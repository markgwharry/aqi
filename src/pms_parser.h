#pragma once
#include <stdint.h>

// Byte-by-byte parser for Plantower PMSx003 frames (32 bytes, 0x42 0x4D header).
// Feed it everything the UART has; the last completed frame is always the newest.
struct PmsReading {
  uint16_t pm1_0 = 0;
  uint16_t pm2_5 = 0;
  uint16_t pm10  = 0;
};

class PmsParser {
 public:
  // Returns true when this byte completes a valid frame.
  bool feed(uint8_t b) {
    buf_[len_++] = b;
    while (len_ > 0 && !plausible()) dropFirst();
    if (len_ < FRAME_LEN) return false;

    uint16_t sum = 0;
    for (int i = 0; i < FRAME_LEN - 2; i++) sum += buf_[i];
    if (sum != word(FRAME_LEN - 2)) {
      // Damaged frame: look for a real header inside what we already hold.
      do dropFirst(); while (len_ > 0 && !plausible());
      return false;
    }
    // "Atmospheric environment" values, in ug/m3.
    reading_.pm1_0 = word(10);
    reading_.pm2_5 = word(12);
    reading_.pm10  = word(14);
    len_ = 0;
    return true;
  }
  const PmsReading& reading() const { return reading_; }

 private:
  static const int FRAME_LEN = 32;
  uint8_t buf_[FRAME_LEN];
  int len_ = 0;
  PmsReading reading_;

  uint16_t word(int i) const { return ((uint16_t)buf_[i] << 8) | buf_[i + 1]; }
  // Header, then a payload length of 28.
  bool plausible() const {
    static const uint8_t head[4] = {0x42, 0x4D, 0x00, 0x1C};
    for (int i = 0; i < len_ && i < 4; i++)
      if (buf_[i] != head[i]) return false;
    return true;
  }
  void dropFirst() {
    for (int i = 1; i < len_; i++) buf_[i - 1] = buf_[i];
    len_--;
  }
};
