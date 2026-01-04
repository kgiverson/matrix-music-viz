#include <Arduino.h>
#include <Adafruit_Protomatter.h>
#include <arduinoFFT.h>

// ---------------- Matrix (known-good) ----------------
uint8_t rgbPins[]  = {7, 8, 9, 10, 11, 12};
uint8_t addrPins[] = {17, 18, 19, 20, 21};
uint8_t clockPin   = 14;
uint8_t latchPin   = 15;
uint8_t oePin      = 16;

// width=64, bitplanes=4, chains=1, addrLines=4 (A–D), double-buffer=true
Adafruit_Protomatter matrix(
  64, 4, 1,
  rgbPins,
  4, addrPins,
  clockPin, latchPin, oePin,
  true
);

// ---------------- Audio + FFT ----------------
constexpr int AUDIO_PIN = A1;

constexpr uint16_t SAMPLES = 256;           // power of 2
constexpr float SAMPLE_RATE = 6000.0f;      // Hz (target)
constexpr uint32_t SAMPLE_PERIOD_US = (uint32_t)(1000000.0f / SAMPLE_RATE);

double vReal[SAMPLES];
double vImag[SAMPLES];

arduinoFFT FFT(vReal, vImag, SAMPLES, SAMPLE_RATE);

// 32 bars across 64px (2px each), max height 32
constexpr int BARS = 32;
constexpr float FREQ_MIN = 40.0f;           // Hz (low end of display)
constexpr float FREQ_SPLIT = 250.0f;        // Hz (end of linear bass section)
constexpr float FREQ_MAX = 3000.0f;         // Hz (high end of display)
constexpr int BASS_BARS = 12;               // number of bars for bass range
constexpr float HEIGHT_GAIN = 3.5f;          // overall bar height gain
constexpr int SILENCE_P2P_ON = 40;           // enter silence below this p2p
constexpr int SILENCE_P2P_OFF = 70;          // exit silence above this p2p
constexpr float P2P_FULLSCALE = 500.0f;      // p2p counts considered "loud"
constexpr float NOISE_FLOOR = 1.5f;          // FFT magnitude floor to suppress idle noise
constexpr float MIN_PEAK = 8.0f;             // AGC lower bound to avoid blow-up
constexpr bool FLIP_X = true;               // set true if display is mirrored

int barBinStart[BARS];
int barBinEnd[BARS];
float barWeight[BARS];
float barMagSmooth[BARS] = {0.0f};
float barCenterHz[BARS];

// smoothing state
float barLevel[BARS] = {0};     // smoothed 0..32
float peakSmooth = 60.0f;       // running peak for AGC

// simple helper: clamp
static inline float clampf(float x, float a, float b) {
  if (x < a) return a;
  if (x > b) return b;
  return x;
}

static void initBarMapping() {
  float nyquist = SAMPLE_RATE * 0.5f;
  float fMin = (FREQ_MIN < 1.0f) ? 1.0f : FREQ_MIN;
  float fSplit = (FREQ_SPLIT < fMin) ? fMin : FREQ_SPLIT;
  float fMax = (FREQ_MAX > nyquist) ? nyquist : FREQ_MAX;
  int binMax = (SAMPLES / 2) - 1;

  float logStart = log10f(fSplit);
  float logEnd = log10f(fMax);
  float logSpan = logEnd - logStart;

  for (int b = 0; b < BARS; b++) {
    float f0;
    float f1;
    if (b < BASS_BARS) {
      float frac0 = (float)b / (float)BASS_BARS;
      float frac1 = (float)(b + 1) / (float)BASS_BARS;
      f0 = fMin + (fSplit - fMin) * frac0;
      f1 = fMin + (fSplit - fMin) * frac1;
    } else {
      int hiBars = BARS - BASS_BARS;
      float frac0 = (float)(b - BASS_BARS) / (float)hiBars;
      float frac1 = (float)(b - BASS_BARS + 1) / (float)hiBars;
      f0 = powf(10.0f, logStart + logSpan * frac0);
      f1 = powf(10.0f, logStart + logSpan * frac1);
    }

    int b0 = (int)ceilf(f0 * (float)SAMPLES / SAMPLE_RATE);
    int b1 = (int)floorf(f1 * (float)SAMPLES / SAMPLE_RATE);
    if (b0 < 1) b0 = 1;
    if (b1 < b0) b1 = b0;
    if (b1 > binMax) b1 = binMax;

    barBinStart[b] = b0;
    barBinEnd[b] = b1;

    // Bass-forward EQ curve based on band center frequency
    float center = sqrtf(f0 * f1);
    float gain = 1.4f * powf(center / 250.0f, -0.25f);
    barWeight[b] = clampf(gain, 0.7f, 2.2f);
    barCenterHz[b] = center;
  }
}

void setup() {
  delay(300);
  Serial.begin(115200);
  while (!Serial && millis() < 2000) delay(10);

  analogReadResolution(12);

  ProtomatterStatus status = matrix.begin();
  Serial.print("matrix.begin status=");
  Serial.println((int)status);
  if (status != PROTOMATTER_OK) {
    while (1) delay(10);
  }

  matrix.fillScreen(0);
  matrix.show();

  initBarMapping();
  Serial.println("Phase 4: FFT spectrum starting");
}

void loop() {
  static uint32_t lastPrintMs = 0;
  static uint32_t lastEnergyPrintMs = 0;
  static uint32_t lastBandPrintMs = 0;
  // ---------- Sample audio ----------
  uint32_t t = micros();
  int32_t sum = 0;
  int32_t minRaw = 4095;
  int32_t maxRaw = 0;

  for (uint16_t i = 0; i < SAMPLES; i++) {
    int32_t raw = (int32_t)analogRead(AUDIO_PIN); // 0..4095
    sum += raw;
    if (raw < minRaw) minRaw = raw;
    if (raw > maxRaw) maxRaw = raw;
    vReal[i] = (double)raw;
    vImag[i] = 0.0;

    uint32_t target = t + SAMPLE_PERIOD_US;
    while ((int32_t)(micros() - target) < 0) { /* wait */ }
    t = target;
  }

  // Remove DC offset based on actual measured mean
  double mean = (double)sum / (double)SAMPLES;
  for (uint16_t i = 0; i < SAMPLES; i++) {
    vReal[i] -= mean;
  }

  int32_t p2p = maxRaw - minRaw;
  static bool silence = false;
  if (silence) {
    if (p2p > SILENCE_P2P_OFF) silence = false;
  } else {
    if (p2p < SILENCE_P2P_ON) silence = true;
  }

  // Debug: raw ADC stats (rate-limited)
  uint32_t nowMs = millis();
  if ((uint32_t)(nowMs - lastBandPrintMs) >= 10000) {
    lastBandPrintMs = nowMs;
    Serial.print("Bands (Hz/bin): ");
    for (int b = 0; b < BARS; b++) {
      int cHz = (int)(barCenterHz[b] + 0.5f);
      Serial.print(cHz);
      Serial.print("Hz=");
      Serial.print(barBinStart[b]);
      Serial.print("-");
      Serial.print(barBinEnd[b]);
      if (b < BARS - 1) Serial.print(", ");
    }
    Serial.println();
  }
  if ((uint32_t)(nowMs - lastPrintMs) >= 1000) {
    lastPrintMs = nowMs;
    float vMin = (float)minRaw * (3.3f / 4095.0f);
    float vMax = (float)maxRaw * (3.3f / 4095.0f);
    float vAvg = (float)mean * (3.3f / 4095.0f);
    Serial.print("min=");
    Serial.print(minRaw);
    Serial.print(" max=");
    Serial.print(maxRaw);
    Serial.print(" p2p=");
    Serial.print(p2p);
    Serial.print(" avg=");
    Serial.print((int32_t)(mean + 0.5));
    Serial.print(" | Vmin=");
    Serial.print(vMin, 2);
    Serial.print(" Vmax=");
    Serial.print(vMax, 2);
    Serial.print(" Vavg=");
    Serial.print(vAvg, 2);
    Serial.println();
  }

  // ---------- FFT ----------
  FFT.Windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD);
  FFT.Compute(FFT_FORWARD);
  FFT.ComplexToMagnitude();

  // ---------- Convert to bar heights ----------
  // 1) First pass: compute magnitudes per bar and find the peak
  float barMag[BARS];
  float peak = 1.0f;
  float denom = 1.0f;

  for (int b = 0; b < BARS; b++) {
    int b0 = barBinStart[b];
    int b1 = barBinEnd[b];

    double acc = 0.0;
    int count = 0;
    for (int k = b0; k <= b1; k++) {
      double v = vReal[k];
      acc += v * v;
      count++;
    }
    double mag = (count > 0) ? sqrt(acc / (double)count) : 0.0;
    if (count > 0) {
      mag *= sqrt((double)count); // compensate for narrower low-frequency bands
    }
    mag *= (double)barWeight[b];

    // Noise gate (fixed floor)
    if (mag < NOISE_FLOOR) mag = 0.0;

    // Use raw magnitude for more contrast between bands
    float m = (float)mag;

    barMag[b] = m;
    if (m > peak) peak = m;

  }
  // Fast attack, slow release
  if (peak > peakSmooth) {
    peakSmooth = peakSmooth * 0.70f + peak * 0.30f;
  } else {
    peakSmooth = peakSmooth * 0.98f + peak * 0.02f;
  }
  // Keep AGC denominator from collapsing on sustained quiet audio
  if (peakSmooth < MIN_PEAK) peakSmooth = MIN_PEAK;
  denom = (peakSmooth < 1.0f) ? 1.0f : peakSmooth;

  // 2) Second pass: scale to full height using the peak
  float levelGain = clampf((float)(p2p - SILENCE_P2P_ON) / (P2P_FULLSCALE - SILENCE_P2P_ON), 0.20f, 1.0f);
  levelGain = powf(levelGain, 1.2f); // keep quiet songs smaller, but visible
  for (int b = 0; b < BARS; b++) {
    float m = barMag[b];
    float prevMag = barMagSmooth[b];
    if (m > prevMag) {
      barMagSmooth[b] = prevMag * 0.50f + m * 0.50f;
    } else {
      barMagSmooth[b] = prevMag * 0.85f + m * 0.15f;
    }
    float height = (barMagSmooth[b] / denom) * 32.0f * HEIGHT_GAIN * levelGain;   // <-- key line
    if (silence) height = 0.0f;
    height = clampf(height, 0.0f, 32.0f);

    // smoothing (same as before)
    float prev = barLevel[b];
    if (height > prev) {
      barLevel[b] = prev * 0.55f + height * 0.45f;
    } else {
      barLevel[b] = prev * 0.65f + height * 0.35f;
    }

    // When silence is detected, decay smoothly instead of snapping to black
    if (silence) {
      barLevel[b] *= 0.70f;
      if (barLevel[b] < 0.5f) barLevel[b] = 0.0f;
    }
  }

  if ((uint32_t)(nowMs - lastEnergyPrintMs) >= 1000) {
    lastEnergyPrintMs = nowMs;
    float lowSum = 0.0f;
    float midSum = 0.0f;
    float highSum = 0.0f;
    int topIdx[3] = {-1, -1, -1};
    float topVal[3] = {0.0f, 0.0f, 0.0f};

    for (int b = 0; b < BARS; b++) {
      float val = barLevel[b];
      float hz = barCenterHz[b];
      if (hz < 250.0f) lowSum += val;
      else if (hz < 2000.0f) midSum += val;
      else highSum += val;

      if (val > topVal[0]) {
        topVal[2] = topVal[1]; topIdx[2] = topIdx[1];
        topVal[1] = topVal[0]; topIdx[1] = topIdx[0];
        topVal[0] = val;       topIdx[0] = b;
      } else if (val > topVal[1]) {
        topVal[2] = topVal[1]; topIdx[2] = topIdx[1];
        topVal[1] = val;       topIdx[1] = b;
      } else if (val > topVal[2]) {
        topVal[2] = val;       topIdx[2] = b;
      }
    }

    Serial.print("Energy L/M/H=");
    Serial.print((int)(lowSum + 0.5f));
    Serial.print("/");
    Serial.print((int)(midSum + 0.5f));
    Serial.print("/");
    Serial.print((int)(highSum + 0.5f));
    Serial.print(" | Top: ");
    for (int i = 0; i < 3; i++) {
      if (topIdx[i] >= 0) {
        Serial.print((int)(barCenterHz[topIdx[i]] + 0.5f));
        Serial.print("Hz:");
        Serial.print((int)(topVal[i] + 0.5f));
        if (i < 2) Serial.print(", ");
      }
    }
    Serial.println();
  }

  

  // ---------- Draw ----------
  matrix.fillScreen(0);

  for (int b = 0; b < BARS; b++) {
    int h = (int)(barLevel[b] + 0.5f);
    if (h <= 0) continue;

    int x = FLIP_X ? (BARS - 1 - b) * 2 : b * 2;

    int y = 0;

    // Simple color gradient based on height
    // low: blue-ish, mid: green, high: red
    uint8_t r = (uint8_t)clampf((h - 16) * 16.0f, 0.0f, 255.0f);
    uint8_t g = (uint8_t)clampf((h) * 8.0f, 0.0f, 255.0f);
    uint8_t bl = (uint8_t)clampf(255.0f - h * 8.0f, 0.0f, 255.0f);

    uint16_t color = matrix.color565(r, g, bl);

    matrix.fillRect(x, y, 2, h, color);
  }

  matrix.show();
}
