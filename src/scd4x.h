#pragma once
#include <stdint.h>

// Sensirion SCD4x CO2 sensor: just the commands this monitor needs.
// The bus is a template parameter so that the tests can stand in for it. It needs:
//   bool write(uint8_t addr, const uint8_t* data, int len);   // true if acknowledged
//   bool read(uint8_t addr, uint8_t* data, int len);          // true if all bytes came
//   void wait(uint32_t ms);
inline uint8_t scd4xCrc(uint8_t hi, uint8_t lo) {
  uint8_t crc = 0xFF;
  const uint8_t bytes[] = {hi, lo};
  for (uint8_t b : bytes) {
    crc ^= b;
    for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
  }
  return crc;
}

template <class Bus>
class Scd4x {
 public:
  static const uint8_t ADDR = 0x62;
  explicit Scd4x(Bus& bus) : bus_(bus) {}

  // Starts a reading every 5 s. Blocks for 0.5 s, but only if a sensor answers.
  bool begin() {
    // It keeps measuring through an ESP32 reset, and won't start again until stopped
    if (!command(0x3F86)) return false;
    bus_.wait(500);
    return command(0x21B1);
  }

  // True when a new, valid reading was fetched
  bool poll(uint16_t& ppm) {
    uint16_t w[3];
    if (!fetch(0xE4B8, w, 1) || (w[0] & 0x07FF) == 0) return false;
    if (!fetch(0xEC05, w, 3) || w[0] == 0) return false;
    ppm = w[0];
    return true;
  }

  // Corrects the CO2 figure for altitude and weather
  bool setPressure(float pascals) {
    if (!(pascals >= 70000 && pascals <= 120000)) return false;
    uint16_t v = (uint16_t)(pascals / 100 + 0.5f);
    uint8_t hi = v >> 8, lo = v & 0xFF;
    const uint8_t msg[] = {0xE0, 0x00, hi, lo, scd4xCrc(hi, lo)};
    return bus_.write(ADDR, msg, sizeof(msg));
  }

 private:
  Bus& bus_;

  bool command(uint16_t c) {
    const uint8_t msg[] = {(uint8_t)(c >> 8), (uint8_t)c};
    return bus_.write(ADDR, msg, 2);
  }

  bool fetch(uint16_t c, uint16_t* words, int n) {
    uint8_t buf[9];
    if (!command(c)) return false;
    bus_.wait(1);
    if (!bus_.read(ADDR, buf, n * 3)) return false;
    for (int i = 0; i < n; i++) {
      const uint8_t* b = buf + i * 3;
      if (scd4xCrc(b[0], b[1]) != b[2]) return false;
      words[i] = (uint16_t)(b[0] << 8 | b[1]);
    }
    return true;
  }
};
