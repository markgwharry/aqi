#include <unity.h>
#include <string.h>
#include "air_quality.h"
#include "pms_parser.h"
#include "scd4x.h"

void setUp() {}
void tearDown() {}

static void makeFrame(uint8_t* f, uint16_t pm25) {
  memset(f, 0, 32);
  f[0] = 0x42; f[1] = 0x4D; f[3] = 28;
  f[12] = pm25 >> 8; f[13] = pm25 & 0xFF;
  uint16_t sum = 0;
  for (int i = 0; i < 30; i++) sum += f[i];
  f[30] = sum >> 8; f[31] = sum & 0xFF;
}
static int feedAll(PmsParser& p, const uint8_t* b, int n) {
  int got = 0;
  for (int i = 0; i < n; i++) got += p.feed(b[i]);
  return got;
}

void test_backlog_gives_newest_frame() {
  PmsParser p; uint8_t f[32]; int got = 0;
  for (int i = 1; i <= 8; i++) { makeFrame(f, i * 10); got += feedAll(p, f, 32); }
  TEST_ASSERT_EQUAL(8, got);
  TEST_ASSERT_EQUAL(80, p.reading().pm2_5);
}

void test_resyncs_after_noise_and_cut_frame() {
  PmsParser p; uint8_t f[32];
  const uint8_t noise[] = {0x00, 0x42, 0x42, 0xFF};
  feedAll(p, noise, 4);
  makeFrame(f, 300);
  TEST_ASSERT_EQUAL(1, feedAll(p, f, 32));
  TEST_ASSERT_EQUAL(300, p.reading().pm2_5);
  makeFrame(f, 7);
  feedAll(p, f, 20);                            // cut short
  makeFrame(f, 9);
  TEST_ASSERT_EQUAL(1, feedAll(p, f, 32));      // the very next one is still caught
  TEST_ASSERT_EQUAL(9, p.reading().pm2_5);
}

void test_bad_checksum_rejected() {
  PmsParser p; uint8_t f[32];
  makeFrame(f, 50); f[13] ^= 1;
  TEST_ASSERT_EQUAL(0, feedAll(p, f, 32));
  TEST_ASSERT_EQUAL(0, p.reading().pm2_5);
}

void test_missing_sensor_is_never_good() {
  TEST_ASSERT_EQUAL(AQ_GOOD, overallState(true, 4, true, 10));
  TEST_ASSERT_EQUAL(AQ_UNKNOWN, overallState(false, 0, true, 10));
  TEST_ASSERT_EQUAL(AQ_UNKNOWN, overallState(true, 4, false, 0));
  TEST_ASSERT_EQUAL(AQ_UNKNOWN, overallState(true, 20, false, 0));
  TEST_ASSERT_EQUAL(AQ_UNKNOWN, overallState(false, 0, false, 0));
  TEST_ASSERT_EQUAL(AQ_DANGEROUS, overallState(true, 80, false, 0));
  TEST_ASSERT_EQUAL(AQ_WARNING, overallState(false, 0, true, 250));
}

static float run(GasIndex& g, float ohms, float hours) {
  float idx = 0;
  for (int i = 0; i < hours * 720; i++) idx = g.update(ohms, 21, 45, 5.0f / 3600);
  return idx;
}

void test_long_print_stays_flagged() {
  GasIndex g;
  run(g, 120000, 25);
  TEST_ASSERT_TRUE(g.learned());
  TEST_ASSERT_FLOAT_WITHIN(1, 0, run(g, 120000, 1));
  float start = run(g, 60000, 0.1f);
  float end = run(g, 60000, 24);
  TEST_ASSERT_TRUE(start > 200);
  TEST_ASSERT_TRUE(end > 200);                  // still a warning a day later
}

void test_low_resistance_sensor_is_not_stuck() {
  GasIndex g;                                   // 42k in clean air used to read 500
  TEST_ASSERT_FLOAT_WITHIN(1, 0, run(g, 42000, 1));
}

void test_restored_baseline_survives_dirty_start() {
  GasIndex a; run(a, 120000, 25);
  GasIndex b; b.restore(a.baseline(), a.hours());
  TEST_ASSERT_TRUE(b.learned());
  TEST_ASSERT_TRUE(run(b, 60000, 0.1f) > 200);
  GasIndex c; c.restore(NAN, 5);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, c.baseline());
}

void test_brief_spike_does_not_own_baseline() {
  GasIndex g; run(g, 100000, 2);
  g.update(400000, 21, 45, 5.0f / 3600);
  TEST_ASSERT_TRUE(run(g, 100000, 0.01f) < 20);
}

void test_trend_keeps_last_hour() {
  Trend t;
  for (int i = 0; i < 75; i++) t.add(i);
  TEST_ASSERT_EQUAL(60, t.size());
  TEST_ASSERT_EQUAL_FLOAT(15, t.at(0));
  TEST_ASSERT_EQUAL_FLOAT(74, t.peak());
  t.add(NAN);                                   // sensor out for a minute
  TEST_ASSERT_EQUAL(60, t.size());
  TEST_ASSERT_EQUAL_FLOAT(16, t.at(0));
  TEST_ASSERT_EQUAL_FLOAT(74, t.peak());
}

void test_co2_only_counts_when_fitted() {
  TEST_ASSERT_EQUAL(AQ_UNKNOWN, overallState(true, 4, true, 10, true, false, 0));     // fitted, then lost
  TEST_ASSERT_EQUAL(AQ_GOOD, overallState(true, 4, true, 10, true, true, 600));
  TEST_ASSERT_EQUAL(AQ_MODERATE, overallState(true, 4, true, 10, true, true, 800));
  TEST_ASSERT_EQUAL(AQ_WARNING, overallState(true, 4, true, 10, true, true, 1500));
  TEST_ASSERT_EQUAL(AQ_DANGEROUS, overallState(false, 0, false, 0, true, true, 5000)); // alarms alone
}

// Plays the sensor: answers with the datasheet's own example bytes
struct FakeBus {
  bool present = true, ready = true, corrupt = false;
  uint16_t last = 0;
  int writes = 0, waited = 0;
  uint8_t sent[8];
  uint16_t log[8];
  bool write(uint8_t addr, const uint8_t* d, int n) {
    if (!present || addr != 0x62) return false;
    memcpy(sent, d, n);
    last = d[0] << 8 | d[1];
    if (writes < 8) log[writes] = last;
    writes++;
    return true;
  }
  bool read(uint8_t, uint8_t* d, int n) {
    if (last == 0xE4B8) {
      d[0] = 0x80; d[1] = ready ? 0x06 : 0x00;
      d[2] = scd4xCrc(d[0], d[1]);
      return n == 3;
    }
    const uint8_t example[9] = {0x01, 0xF4, 0x33, 0x66, 0x67, 0xA2, 0x5E, 0xB9, 0x3C};
    memcpy(d, example, 9);
    if (corrupt) d[1] ^= 1;
    return last == 0xEC05 && n == 9;
  }
  void wait(uint32_t ms) { waited += ms; }
};

void test_scd4x_reads_datasheet_example() {
  FakeBus bus; Scd4x<FakeBus> s(bus); uint16_t ppm = 0;
  TEST_ASSERT_EQUAL_HEX8(0x92, scd4xCrc(0xBE, 0xEF));
  TEST_ASSERT_TRUE(s.begin());
  TEST_ASSERT_EQUAL_HEX16(0x3F86, bus.log[0]);   // stop first, in case only the ESP32 restarted
  TEST_ASSERT_EQUAL_HEX16(0x21B1, bus.log[1]);
  TEST_ASSERT_EQUAL(500, bus.waited);
  TEST_ASSERT_TRUE(s.poll(ppm));
  TEST_ASSERT_EQUAL(500, ppm);
}

void test_scd4x_never_invents_a_reading() {
  uint16_t ppm = 777;
  FakeBus gone; gone.present = false;
  Scd4x<FakeBus> a(gone);
  TEST_ASSERT_FALSE(a.begin());
  TEST_ASSERT_EQUAL(0, gone.waited);             // units without one don't stall
  TEST_ASSERT_FALSE(a.poll(ppm));
  FakeBus busy; busy.ready = false;
  TEST_ASSERT_FALSE(Scd4x<FakeBus>(busy).poll(ppm));
  FakeBus noisy; noisy.corrupt = true;
  TEST_ASSERT_FALSE(Scd4x<FakeBus>(noisy).poll(ppm));
  TEST_ASSERT_EQUAL(777, ppm);
}

void test_scd4x_pressure_matches_datasheet() {
  FakeBus bus; Scd4x<FakeBus> s(bus);
  const uint8_t want[] = {0xE0, 0x00, 0x03, 0xDB, 0x42};
  TEST_ASSERT_TRUE(s.setPressure(98700));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(want, bus.sent, 5);
  TEST_ASSERT_FALSE(s.setPressure(0));
  TEST_ASSERT_FALSE(s.setPressure(NAN));
  TEST_ASSERT_EQUAL(1, bus.writes);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_backlog_gives_newest_frame);
  RUN_TEST(test_resyncs_after_noise_and_cut_frame);
  RUN_TEST(test_bad_checksum_rejected);
  RUN_TEST(test_missing_sensor_is_never_good);
  RUN_TEST(test_long_print_stays_flagged);
  RUN_TEST(test_low_resistance_sensor_is_not_stuck);
  RUN_TEST(test_restored_baseline_survives_dirty_start);
  RUN_TEST(test_brief_spike_does_not_own_baseline);
  RUN_TEST(test_trend_keeps_last_hour);
  RUN_TEST(test_co2_only_counts_when_fitted);
  RUN_TEST(test_scd4x_reads_datasheet_example);
  RUN_TEST(test_scd4x_never_invents_a_reading);
  RUN_TEST(test_scd4x_pressure_matches_datasheet);
  return UNITY_END();
}
