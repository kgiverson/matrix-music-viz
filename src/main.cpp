#include <Arduino.h>

#ifndef A1
#define A1 PIN_A1
#endif

constexpr int AUDIO_PIN = A1;

// Report window
constexpr uint32_t WINDOW_MS = 250;

void setup() {
  delay(300);
  Serial.begin(115200);
  while (!Serial && millis() < 3000) delay(10);

  analogReadResolution(12); // 0..4095
  Serial.println("Phase 3: audio input sanity check on A1");
  Serial.println("Output: min, max, peak2peak, avg (ADC counts), approx volts");
}

void loop() {
  uint32_t start = millis();
  uint32_t n = 0;
  uint32_t sum = 0;
  int minv = 4095;
  int maxv = 0;

  while (millis() - start < WINDOW_MS) {
    int v = analogRead(AUDIO_PIN);
    if (v < minv) minv = v;
    if (v > maxv) maxv = v;
    sum += (uint32_t)v;
    n++;
  }

  float avg = (n > 0) ? (float)sum / (float)n : 0.0f;
  int p2p = maxv - minv;

  // Convert to volts (assuming 3.3V reference)
  float vMin = (minv / 4095.0f) * 3.3f;
  float vMax = (maxv / 4095.0f) * 3.3f;
  float vAvg = (avg  / 4095.0f) * 3.3f;

  Serial.print("min="); Serial.print(minv);
  Serial.print(" max="); Serial.print(maxv);
  Serial.print(" p2p="); Serial.print(p2p);
  Serial.print(" avg="); Serial.print((int)avg);

  Serial.print(" | Vmin="); Serial.print(vMin, 2);
  Serial.print(" Vmax="); Serial.print(vMax, 2);
  Serial.print(" Vavg="); Serial.print(vAvg, 2);

  // Quick clipping warnings
  if (minv < 20 || maxv > 4075) Serial.print("  <-- CLIPPING?");
  Serial.println();
}
