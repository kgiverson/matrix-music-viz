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
constexpr float SAMPLE_RATE = 12000.0f;     // Hz (target)
constexpr uint32_t SAMPLE_PERIOD_US = (uint32_t)(1000000.0f / SAMPLE_RATE);

double vReal[SAMPLES];
double vImag[SAMPLES];

arduinoFFT FFT(vReal, vImag, SAMPLES, SAMPLE_RATE);

// 32 bars across 64px (2px each), max height 32
// Tuning snapshot: 12 kHz sample rate, 40-6 kHz display, low-band split at 250 Hz (8 bars),
// dynamic noise floor + high-band gating, per-band attack/decay smoothing.
#define DEBUG_LOGS 0
constexpr int BARS = 32;
constexpr float FREQ_MIN = 40.0f;           // Hz (low end of display)
constexpr float FREQ_MAX = 6000.0f;         // Hz (high end of display)
constexpr float LOW_BAND_MAX = 200.0f;      // Hz (end of low-band section)
constexpr int LOW_BAR_COUNT = 5;            // number of bars reserved for low band
constexpr float HEIGHT_GAIN = 10.0f;         // overall bar height gain
constexpr int SILENCE_P2P_ON = 70;           // enter silence below this p2p
constexpr int SILENCE_P2P_OFF = 110;         // exit silence above this p2p
constexpr float NOISE_FLOOR = 0.035f;         // FFT magnitude floor (normalized)
constexpr float HI_NOISE_FLOOR = 0.08f;      // extra gate for high bands
constexpr float HI_BAND_HZ = 4000.0f;        // start of high-band gating
constexpr float DECAY_RATE = 0.88f;          // per-band decay (closer to 1 = slower)
constexpr float ATTACK_RATE = 0.75f;         // per-band attack smoothing
constexpr float LOW_SMOOTH = 0.55f;          // extra smoothing for low bands
constexpr float LOW_SMOOTH_HZ = 250.0f;      // max frequency for low-band smoothing
constexpr bool FLIP_X = true;               // set true if display is mirrored

int barBinStart[BARS];
int barBinEnd[BARS];
float barWeight[BARS];
float barCenterHz[BARS];
float hiSmooth[BARS] = {0.0f};

// smoothing state
float barLevel[BARS] = {0};     // smoothed 0..32

// simple helper: clamp
static inline float clampf(float x, float a, float b) {
  if (x < a) return a;
  if (x > b) return b;
  return x;
}

static void initBarMapping() {
  float nyquist = SAMPLE_RATE * 0.5f;
  float fMin = (FREQ_MIN < 1.0f) ? 1.0f : FREQ_MIN;
  float fSplit = (LOW_BAND_MAX < fMin) ? fMin : LOW_BAND_MAX;
  float fMax = (FREQ_MAX > nyquist) ? nyquist : FREQ_MAX;
  int binMax = (SAMPLES / 2) - 1;

  float logStart = log10f(fSplit);
  float logEnd = log10f(fMax);
  float logSpan = logEnd - logStart;

  for (int b = 0; b < BARS; b++) {
    float f0;
    float f1;
    if (b < LOW_BAR_COUNT) {
      float frac0 = (float)b / (float)LOW_BAR_COUNT;
      float frac1 = (float)(b + 1) / (float)LOW_BAR_COUNT;
      f0 = fMin + (fSplit - fMin) * frac0;
      f1 = fMin + (fSplit - fMin) * frac1;
    } else {
      int hiBars = BARS - LOW_BAR_COUNT;
      float frac0 = (float)(b - LOW_BAR_COUNT) / (float)hiBars;
      float frac1 = (float)(b - LOW_BAR_COUNT + 1) / (float)hiBars;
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

    float center = sqrtf(f0 * f1);
    float tilt = powf(center / 500.0f, 0.75f); // treble lift to balance highs
    barWeight[b] = clampf(tilt, 0.6f, 2.6f);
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
  static float loudness = 0.2f;
  static uint8_t silenceCount = 0;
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
  if (p2p < SILENCE_P2P_ON) {
    if (silenceCount < 20) silenceCount++;
  } else {
    silenceCount = 0;
  }
  if (silence) {
    if (p2p > SILENCE_P2P_OFF) silence = false;
  } else {
    if (silenceCount >= 10) silence = true;
  }

  // Debug: raw ADC stats (rate-limited)
  uint32_t nowMs = millis();
  if (DEBUG_LOGS && (uint32_t)(nowMs - lastBandPrintMs) >= 10000) {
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
  if (DEBUG_LOGS && (uint32_t)(nowMs - lastPrintMs) >= 1000) {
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
  float quietScale = clampf((float)(p2p - SILENCE_P2P_ON) / (float)(SILENCE_P2P_OFF - SILENCE_P2P_ON), 0.0f, 1.0f);
  float dynNoise = NOISE_FLOOR * (1.0f + (1.0f - quietScale) * 4.0f);
  float dynHiNoise = HI_NOISE_FLOOR * (1.0f + (1.0f - quietScale) * 4.0f);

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
    mag /= (double)(SAMPLES / 2); // normalize FFT magnitude for stable gain
    mag *= (double)barWeight[b];

    // Noise gate (fixed floor)
    if (mag < dynNoise) mag = 0.0;
    if (barCenterHz[b] >= HI_BAND_HZ && mag < dynHiNoise) mag = 0.0;
    if (barCenterHz[b] > 2000.0f && mag < (NOISE_FLOOR * 2.5f)) mag = 0.0;

    // Use log magnitude for a more classic analyzer feel
    float m = log1pf((float)mag);
    if (barCenterHz[b] >= HI_BAND_HZ) {
      float prev = hiSmooth[b];
      hiSmooth[b] = prev * 0.75f + m * 0.25f;
      m = hiSmooth[b];
    }

    barMag[b] = m;

  }
  // Slow loudness based on input level to keep quiet sections smaller
  float targetLoudness = clampf((float)(p2p - SILENCE_P2P_ON) / (float)(SILENCE_P2P_OFF - SILENCE_P2P_ON), 0.15f, 1.0f);
  loudness = loudness * 0.90f + targetLoudness * 0.10f;

  // 2) Second pass: per-band attack/decay with fixed gain
  for (int b = 0; b < BARS; b++) {
    if (silence) {
      barLevel[b] = 0.0f;
      continue;
    }
    float m = barMag[b];
    float target = m * HEIGHT_GAIN * loudness;
    float prev = barLevel[b];
    float attack = ATTACK_RATE;
    float decay = DECAY_RATE;
    if (barCenterHz[b] <= LOW_SMOOTH_HZ) {
      attack *= LOW_SMOOTH;
      decay = 1.0f - (1.0f - decay) * LOW_SMOOTH;
    }
    if (target > prev) {
      barLevel[b] = prev * (1.0f - attack) + target * attack;
    } else {
      barLevel[b] = prev * decay;
    }
    barLevel[b] = clampf(barLevel[b], 0.0f, 32.0f);
    float height = barLevel[b];
    height = clampf(height, 0.0f, 32.0f);
  }

  if (DEBUG_LOGS && (uint32_t)(nowMs - lastEnergyPrintMs) >= 1000) {
    lastEnergyPrintMs = nowMs;
    float maxBar = 0.0f;
    for (int b = 0; b < BARS; b++) {
      if (barLevel[b] > maxBar) maxBar = barLevel[b];
    }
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
    Serial.print(" | loud=");
    Serial.print(loudness, 3);
    Serial.print(" maxBar=");
    Serial.print((int)(maxBar + 0.5f));
    Serial.print(" silence=");
    Serial.print(silence ? 1 : 0);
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
