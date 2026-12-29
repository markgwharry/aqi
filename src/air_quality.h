#pragma once
#include <math.h>
#include <stdint.h>

// -------------------- Classification --------------------
enum AirQualityState { AQ_UNKNOWN, AQ_GOOD, AQ_MODERATE, AQ_WARNING, AQ_DANGEROUS };

inline AirQualityState classifyPm(float ugm3) {
  if (ugm3 < 12) return AQ_GOOD;
  if (ugm3 < 35) return AQ_MODERATE;
  if (ugm3 < 55) return AQ_WARNING;
  return AQ_DANGEROUS;
}

inline AirQualityState classifyVoc(float index) {
  if (index < 100) return AQ_GOOD;
  if (index < 200) return AQ_MODERATE;
  if (index < 350) return AQ_WARNING;
  return AQ_DANGEROUS;
}

// Indoor CO2 in ppm. It rises as people breathe, so it shows stale air, not fumes.
inline AirQualityState classifyCo2(float ppm) {
  if (ppm < 800) return AQ_GOOD;
  if (ppm < 1500) return AQ_MODERATE;
  if (ppm < 5000) return AQ_WARNING;
  return AQ_DANGEROUS;   // 5000 ppm is the usual 8-hour workplace limit
}

// The worst of them. A missing sensor can still raise an alarm through the
// others, but the air is never called good or OK unless all of them are working.
// CO2 is optional, so it only counts on a unit that has the sensor.
inline AirQualityState overallState(bool pmOk, float pm, bool vocOk, float voc,
                                    bool co2Fitted = false, bool co2Ok = false, float co2 = 0) {
  AirQualityState worst = AQ_UNKNOWN;
  auto add = [&worst](AirQualityState s) { if (s > worst) worst = s; };
  if (pmOk) add(classifyPm(pm));
  if (vocOk) add(classifyVoc(voc));
  if (co2Ok) add(classifyCo2(co2));
  if (worst >= AQ_WARNING) return worst;
  if (!pmOk || !vocOk || (co2Fitted && !co2Ok)) return AQ_UNKNOWN;
  return worst;
}

// -------------------- Gas index --------------------
// Turns the BME688's gas resistance into a 0 (clean) to 500 (bad) index, relative
// to the cleanest air this unit has seen lately. It is a trend, not a VOC figure.
class GasIndex {
 public:
  static constexpr float LEARN_HOURS = 24.0f;      // until the baseline is trusted
  static constexpr float RISE_TAU_H = 0.25f;       // cleaner air is adopted in ~15 min
  static constexpr float FALL_HALF_LIFE_H = 720;   // 30 days, so a long print isn't "normal"
  static constexpr float FULL_SCALE_RATIO = 5.0f;  // resistance down 5x = index 500

  // Damp air lowers the resistance too. Approximate correction by absolute humidity.
  static float compensate(float ohms, float tempC, float rh) {
    float ah = 216.7f * (rh / 100.0f * 6.112f * expf(17.62f * tempC / (243.12f + tempC))) / (273.15f + tempC);
    return ohms * expf(0.03f * ah);
  }

  void restore(float baseline, float hours) {
    if (baseline > 0 && isfinite(baseline) && hours >= 0 && isfinite(hours)) {
      baseline_ = baseline;
      hours_ = hours;
    }
  }

  float update(float ohms, float tempC, float rh, float dtHours) {
    float r = compensate(ohms, tempC, rh);
    if (baseline_ <= 0) baseline_ = r;
    if (r > baseline_) baseline_ += (r - baseline_) * (1 - expf(-dtHours / RISE_TAU_H));
    else baseline_ = fmaxf(r, baseline_ * powf(0.5f, dtHours / FALL_HALF_LIFE_H));
    hours_ = fminf(hours_ + dtHours, 1000.0f);  // only has to pass LEARN_HOURS

    float idx = 500.0f * logf(baseline_ / r) / logf(FULL_SCALE_RATIO);
    return fminf(500.0f, fmaxf(0.0f, idx));
  }

  float baseline() const { return baseline_; }
  float hours() const { return hours_; }
  bool learned() const { return hours_ >= LEARN_HOURS; }

 private:
  float baseline_ = 0;
  float hours_ = 0;
};

// -------------------- PM2.5 trend --------------------
// One point per minute, for the line on the screen. NAN marks a minute with no reading.
class Trend {
 public:
  static const int SIZE = 60;
  void add(float v) {
    if (n_ == SIZE) {
      for (int i = 1; i < SIZE; i++) v_[i - 1] = v_[i];
      n_--;
    }
    v_[n_++] = v;
  }
  int size() const { return n_; }
  float at(int i) const { return v_[i]; }
  float peak() const {
    float m = 0;
    for (int i = 0; i < n_; i++) m = fmaxf(m, v_[i]);
    return m;
  }

 private:
  float v_[SIZE];
  int n_ = 0;
};
