#pragma once
#include <stdio.h>
#include <U8g2lib.h>
#include "air_quality.h"

struct ScreenData {
  AirQualityState state = AQ_UNKNOWN;
  bool pmOk = false;
  bool pmWarming = false;
  float pm2_5 = 0;
  bool gasOk = false;
  bool gasWarming = false;
  bool gasLearned = false;
  float gasIndex = 0;
  bool co2Fitted = false;  // adds a CO2 line and shortens the graph
  bool co2Ok = false;
  float co2 = 0;
  bool climateOk = false;
  float temperature = 0;
  float humidity = 0;
  bool blinkOff = false;   // hides the status word on alternate beats
};

inline const char* stateWord(AirQualityState s) {
  switch (s) {
    case AQ_GOOD:      return "GOOD";
    case AQ_MODERATE:  return "OK";
    case AQ_WARNING:   return "WARN";
    case AQ_DANGEROUS: return "DANGER";
    default:           return "- - -";
  }
}

// PM2.5 big on the left; status, CO2, gas, climate and the last hour on the right.
// Only calls that U8g2's C and C++ APIs share, so the host preview can run it.
inline void drawScreen(U8G2& g, const ScreenData& d, const Trend& trend) {
  char s[24];
  const int RX = 62;
  g.clearBuffer();

  if (d.pmOk) snprintf(s, sizeof(s), "%d", (int)lroundf(fminf(d.pm2_5, 999)));
  else        snprintf(s, sizeof(s), "--");
  g.setFont(u8g2_font_logisoso30_tn);
  g.drawStr((56 - g.getStrWidth(s)) / 2, 38, s);
  g.setFont(u8g2_font_6x10_tf);
  const char* label = d.pmOk ? "PM2.5" : d.pmWarming ? "warming" : "no sensor";
  g.drawStr((56 - g.getStrWidth(label)) / 2, 58, label);

  if (!d.blinkOff) {
    g.setFont(u8g2_font_helvB12_tf);
    if (RX + g.getStrWidth(stateWord(d.state)) > 128) g.setFont(u8g2_font_helvB10_tf);  // DANGER
    g.drawStr(RX, 13, stateWord(d.state));
  }

  g.setFont(u8g2_font_6x10_tf);
  int y = 26;
  if (d.co2Fitted) {
    y = 24;
    if (d.co2Ok) snprintf(s, sizeof(s), "CO2 %.0f", d.co2);
    else         snprintf(s, sizeof(s), "CO2 --");
    g.drawStr(RX, y, s);
    y += 10;
  }
  if (d.gasOk)           snprintf(s, sizeof(s), "Gas %s%.0f", d.gasLearned ? "" : "~", d.gasIndex);
  else if (d.gasWarming) snprintf(s, sizeof(s), "Gas warming");
  else                   snprintf(s, sizeof(s), "Gas --");
  g.drawStr(RX, y, s);
  y += d.co2Fitted ? 10 : 11;
  if (d.climateOk) {
    snprintf(s, sizeof(s), "%.0f\xb0 %.0f%%", d.temperature, d.humidity);
    g.drawStr(RX, y, s);
  }

  // Scale never drops under 35 ug/m3, so clean air reads as a flat, low line.
  const int BASE = 60, H = d.co2Fitted ? 13 : 18;
  float top = fmaxf(35.0f, trend.peak());
  for (int i = 1; i < trend.size(); i++) {
    if (isnan(trend.at(i - 1)) || isnan(trend.at(i))) continue;  // leave a gap
    int y0 = BASE - (int)lroundf(H * trend.at(i - 1) / top);
    int y1 = BASE - (int)lroundf(H * trend.at(i) / top);
    g.drawLine(RX + 1 + i, y0, RX + 2 + i, y1);
  }
  for (int x = RX; x < 126; x += 4) g.drawPixel(x, 63);
  g.sendBuffer();
}
