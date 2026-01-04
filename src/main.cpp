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
constexpr float SAMPLE_RATE = 10000.0f;     // Hz (target)
constexpr uint32_t SAMPLE_PERIOD_US = (uint32_t)(1000000.0f / SAMPLE_RATE);

double vReal[SAMPLES];
double vImag[SAMPLES];

arduinoFFT FFT(vReal, vImag, SAMPLES, SAMPLE_RATE);

// 32 bars across 64px (2px each), max height 32
constexpr int BARS = 32;
constexpr int BIN_START = 1;                 // include more bass
constexpr int BIN_END = (SAMPLES / 2) - 1;  // 127
constexpr float HEIGHT_GAIN = 3.5f;          // overall bar height gain
constexpr int SILENCE_P2P_ON = 40;           // enter silence below this p2p
constexpr int SILENCE_P2P_OFF = 70;          // exit silence above this p2p
constexpr float P2P_FULLSCALE = 500.0f;      // p2p counts considered "loud"
constexpr float LOG_SKEW = 1.6f;             // >1 favors more low-frequency bars

int barBinStart[BARS];
int barBinEnd[BARS];
float barWeight[BARS];
float barMagSmooth[BARS] = {0.0f};

// smoothing state
float barLevel[BARS] = {0};     // smoothed 0..32
float peakSmooth = 60.0f;       // running peak for AGC
float noiseFloor = 0.3f;        // dynamic noise gate baseline (auto-updated)

// simple helper: clamp
static inline float clampf(float x, float a, float b) {
  if (x < a) return a;
  if (x > b) return b;
  return x;
}

static void initBarMapping() {
  float ratio = powf((float)BIN_END / (float)BIN_START, 1.0f);
  int prevEnd = BIN_START - 1;
  for (int b = 0; b < BARS; b++) {
    float frac1 = (float)(b + 1) / (float)BARS;
    float skewed = powf(frac1, LOG_SKEW);
    int edge = (int)roundf((float)BIN_START * powf(ratio, skewed));
    if (edge < BIN_START) edge = BIN_START;
    if (edge > BIN_END) edge = BIN_END;

    int b0 = prevEnd + 1;
    if (b0 < BIN_START) b0 = BIN_START;
    int b1 = edge;
    if (b1 < b0) b1 = b0;
    if (b == BARS - 1) b1 = BIN_END;

    barBinStart[b] = b0;
    barBinEnd[b] = b1;
    prevEnd = b1;

    // Mid emphasis so the center bands feel more natural
    float t = (float)b / (float)(BARS - 1);   // 0 = bass, 1 = treble
    float mid = 1.0f - fabsf(t - 0.5f) * 2.0f;
    if (mid < 0.0f) mid = 0.0f;
    barWeight[b] = 0.7f + 0.7f * mid + 0.3f * (1.0f - t); // mids + mild bass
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
  if ((uint32_t)(nowMs - lastPrintMs) >= 500) {
    lastPrintMs = nowMs;
    float vMin = (float)minRaw * (3.3f / 4095.0f);
    float vMax = (float)maxRaw * (3.3f / 4095.0f);
    float vAvg = (float)mean * (3.3f / 4095.0f);
    Serial.print("min=");
    Serial.print(SAMPLES);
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
  float lowSum = 0.0f;

  for (int b = 0; b < BARS; b++) {
    int b0 = barBinStart[b];
    int b1 = barBinEnd[b];

    double acc = 0.0;
    int count = 0;
    for (int k = b0; k <= b1; k++) {
      acc += vReal[k];
      count++;
    }
    double mag = (count > 0) ? (acc / (double)count) : 0.0;
    mag *= (double)barWeight[b];

    // Track low-energy average for adaptive noise floor
    lowSum += (float)mag;

    // Noise gate (auto-adjusts based on low-level energy)
    if (mag < noiseFloor) mag = 0.0;

    // Use raw magnitude for more contrast between bands
    float m = (float)mag;

    barMag[b] = m;
    if (m > peak) peak = m;

  }
  // Update adaptive noise floor from low-energy average
  float lowAvg = lowSum / (float)BARS;
  float targetNoise = lowAvg * 0.45f; // raise gate for quieter songs
  noiseFloor = noiseFloor * 0.98f + targetNoise * 0.02f;
  if (noiseFloor < 0.8f) noiseFloor = 0.8f;

  // Fast attack, slow release
  if (peak > peakSmooth) {
    peakSmooth = peakSmooth * 0.80f + peak * 0.20f;
  } else {
    peakSmooth = peakSmooth * 0.80f + peak * 0.20f;
  }
  // Keep AGC denominator from collapsing on sustained quiet audio
  float minPeak = lowAvg * 1.2f;
  if (minPeak < 2.0f) minPeak = 2.0f;
  if (peakSmooth < minPeak) peakSmooth = minPeak;
  denom = (peakSmooth < 1.0f) ? 1.0f : peakSmooth;

  // 2) Second pass: scale to full height using the peak
  float levelGain = clampf((float)p2p / P2P_FULLSCALE, 0.20f, 1.0f);
  levelGain = powf(levelGain, 1.3f); // reduce low-level spikes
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

  

  // ---------- Draw ----------
  matrix.fillScreen(0);

  for (int b = 0; b < BARS; b++) {
    int h = (int)(barLevel[b] + 0.5f);
    if (h <= 0) continue;

    int x = b * 2;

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
