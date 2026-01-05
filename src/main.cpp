#include <Arduino.h>
#include <Adafruit_Protomatter.h>
#include <arduinoFFT.h>
#include <new>
#include <FlashStorage_SAMD.h>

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

alignas(arduinoFFT) static uint8_t fftStorage[sizeof(arduinoFFT)];
arduinoFFT *FFT = nullptr;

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
constexpr bool ORIENT_TEST = false;          // draw static pattern to verify panel mapping
constexpr float LOW_BAND_FLOOR = 0.12f;      // minimum low-band magnitude (pre-gain)
constexpr int BUTTON_UP_PIN = 2;
constexpr int BUTTON_DOWN_PIN = 3;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 180;

enum VisStyle {
  VIS_SOLID,
  VIS_PEAK_HOLD,
  VIS_TRAIL,
  VIS_MIRROR
};

enum Palette {
  PALETTE_CLASSIC,
  PALETTE_BAR_GRADIENT,
  PALETTE_CLASSIC_WARM,
  PALETTE_CLASSIC_COOL,
  PALETTE_CLASSIC_PUNCH,
  PALETTE_SUNSET,
  PALETTE_SPECTRUM
};

constexpr VisStyle VIS_STYLE_DEFAULT = VIS_SOLID;
constexpr Palette PALETTE_DEFAULT = PALETTE_CLASSIC;
constexpr int VIS_STYLE_COUNT = 4;
constexpr int PALETTE_COUNT = 7;
constexpr float TRAIL_DECAY = 0.995f;         // closer to 1.0 = longer trail
constexpr int PEAK_FALL = 1;                 // pixels per fall step
constexpr uint32_t PEAK_HOLD_MS = 240;        // hold time at peak before falling
constexpr uint32_t PEAK_FALL_MS = 75;         // fall interval
constexpr uint32_t OVERLAY_MS = 1500;         // show mode text after changes
constexpr uint8_t SETTINGS_VERSION = 1;

int barBinStart[BARS];
int barBinEnd[BARS];
float barWeight[BARS];
float barCenterHz[BARS];
float hiSmooth[BARS] = {0.0f};
float sampleRateHz = SAMPLE_RATE;
float peakLevel[BARS] = {0.0f};
float trailLevel[BARS] = {0.0f};
uint32_t peakHoldUntil[BARS] = {0};
uint32_t peakLastFallMs[BARS] = {0};
VisStyle visStyle = VIS_STYLE_DEFAULT;
Palette paletteMode = PALETTE_DEFAULT;
uint32_t overlayUntilMs = 0;

struct Settings {
  uint8_t version;
  uint8_t visStyle;
  uint8_t palette;
};

FlashStorage(settings_store, Settings);

// smoothing state
float barLevel[BARS] = {0};     // smoothed 0..32

// simple helper: clamp
static inline float clampf(float x, float a, float b) {
  if (x < a) return a;
  if (x > b) return b;
  return x;
}

static inline int topYForHeight(int h, bool mirror) {
  return mirror ? (32 - h) / 2 : 0;
}

static void loadSettings() {
  Settings s;
  settings_store.read(s);
  if (s.version != SETTINGS_VERSION) {
    return;
  }
  if (s.visStyle < VIS_STYLE_COUNT) {
    visStyle = (VisStyle)s.visStyle;
  }
  if (s.palette < PALETTE_COUNT) {
    paletteMode = (Palette)s.palette;
  }
}

static void saveSettings() {
  Settings s;
  s.version = SETTINGS_VERSION;
  s.visStyle = (uint8_t)visStyle;
  s.palette = (uint8_t)paletteMode;
  settings_store.write(s);
}

static inline uint8_t lerp8(uint8_t a, uint8_t b, float t) {
  return (uint8_t)clampf(a + (b - a) * t, 0.0f, 255.0f);
}

static const char *visLabel(VisStyle style) {
  switch (style) {
    case VIS_SOLID: return "SO";
    case VIS_PEAK_HOLD: return "PK";
    case VIS_TRAIL: return "TR";
    case VIS_MIRROR: return "MR";
  }
  return "UNK";
}

static const char *paletteLabel(Palette pal) {
  switch (pal) {
    case PALETTE_CLASSIC: return "CL";
    case PALETTE_BAR_GRADIENT: return "BG";
    case PALETTE_CLASSIC_WARM: return "CW";
    case PALETTE_CLASSIC_COOL: return "CC";
    case PALETTE_CLASSIC_PUNCH: return "CP";
    case PALETTE_SUNSET: return "SU";
    case PALETTE_SPECTRUM: return "SP";
  }
  return "UK";
}

static uint16_t paletteColorScaled(uint8_t h, float scale) {
  float t = clampf((float)h / 32.0f, 0.0f, 1.0f);
  uint8_t r = 0, g = 0, b = 0;
  switch (paletteMode) {
    case PALETTE_CLASSIC:
      if (t < 0.2f) {
        float u = t / 0.2f;
        r = 0; g = lerp8(0, 160, u); b = 255;
      } else if (t < 0.4f) {
        float u = (t - 0.2f) / 0.2f;
        r = 0; g = lerp8(160, 255, u); b = lerp8(255, 0, u);
      } else if (t < 0.6f) {
        float u = (t - 0.4f) / 0.2f;
        r = lerp8(0, 255, u); g = 255; b = 0;
      } else if (t < 0.8f) {
        float u = (t - 0.6f) / 0.2f;
        r = 255; g = lerp8(255, 140, u); b = 0;
      } else {
        float u = (t - 0.8f) / 0.2f;
        r = 255; g = lerp8(140, 0, u); b = 0;
      }
      break;
    case PALETTE_CLASSIC_WARM:
      if (t < 0.25f) {
        float u = t / 0.25f;
        r = lerp8(0, 40, u); g = lerp8(0, 120, u); b = 255;
      } else if (t < 0.5f) {
        float u = (t - 0.25f) / 0.25f;
        r = lerp8(40, 255, u); g = lerp8(120, 220, u); b = lerp8(255, 40, u);
      } else if (t < 0.75f) {
        float u = (t - 0.5f) / 0.25f;
        r = 255; g = lerp8(220, 120, u); b = lerp8(40, 0, u);
      } else {
        float u = (t - 0.75f) / 0.25f;
        r = 255; g = lerp8(120, 20, u); b = 0;
      }
      break;
    case PALETTE_CLASSIC_COOL:
      if (t < 0.3f) {
        float u = t / 0.3f;
        r = 0; g = lerp8(20, 160, u); b = lerp8(120, 255, u);
      } else if (t < 0.6f) {
        float u = (t - 0.3f) / 0.3f;
        r = lerp8(0, 80, u); g = lerp8(160, 255, u); b = lerp8(255, 140, u);
      } else {
        float u = (t - 0.6f) / 0.4f;
        r = lerp8(80, 180, u); g = lerp8(255, 60, u); b = lerp8(140, 40, u);
      }
      break;
    case PALETTE_CLASSIC_PUNCH: {
      float p = powf(t, 0.75f);
      if (p < 0.2f) {
        float u = p / 0.2f;
        r = 0; g = lerp8(0, 120, u); b = 255;
      } else if (p < 0.4f) {
        float u = (p - 0.2f) / 0.2f;
        r = 0; g = lerp8(120, 255, u); b = lerp8(255, 0, u);
      } else if (p < 0.7f) {
        float u = (p - 0.4f) / 0.3f;
        r = lerp8(0, 255, u); g = 255; b = 0;
      } else {
        float u = (p - 0.7f) / 0.3f;
        r = 255; g = lerp8(200, 0, u); b = 0;
      }
      break;
    }
    case PALETTE_SUNSET:
      if (t < 0.25f) {
        float u = t / 0.25f;
        r = lerp8(10, 120, u); g = lerp8(0, 0, u); b = lerp8(60, 180, u);
      } else if (t < 0.5f) {
        float u = (t - 0.25f) / 0.25f;
        r = lerp8(120, 255, u); g = lerp8(0, 60, u); b = lerp8(180, 120, u);
      } else if (t < 0.75f) {
        float u = (t - 0.5f) / 0.25f;
        r = 255; g = lerp8(60, 120, u); b = lerp8(120, 20, u);
      } else {
        float u = (t - 0.75f) / 0.25f;
        r = 255; g = lerp8(120, 30, u); b = lerp8(20, 0, u);
      }
      break;
    case PALETTE_SPECTRUM:
      if (t < 0.166f) {
        float u = t / 0.166f;
        r = 0; g = lerp8(0, 255, u); b = 255;
      } else if (t < 0.333f) {
        float u = (t - 0.166f) / 0.166f;
        r = 0; g = 255; b = lerp8(255, 0, u);
      } else if (t < 0.5f) {
        float u = (t - 0.333f) / 0.166f;
        r = lerp8(0, 255, u); g = 255; b = 0;
      } else if (t < 0.666f) {
        float u = (t - 0.5f) / 0.166f;
        r = 255; g = lerp8(255, 140, u); b = 0;
      } else if (t < 0.833f) {
        float u = (t - 0.666f) / 0.166f;
        r = 255; g = lerp8(140, 40, u); b = 0;
      } else {
        float u = (t - 0.833f) / 0.167f;
        r = 255; g = lerp8(40, 0, u); b = 0;
      }
      break;
    case PALETTE_BAR_GRADIENT:
      if (t < 0.2f) {
        float u = t / 0.2f;
        r = lerp8(30, 0, u); g = lerp8(0, 40, u); b = 255;
      } else if (t < 0.4f) {
        float u = (t - 0.2f) / 0.2f;
        r = 0; g = lerp8(40, 180, u); b = 255;
      } else if (t < 0.6f) {
        float u = (t - 0.4f) / 0.2f;
        r = 0; g = lerp8(180, 255, u); b = lerp8(255, 0, u);
      } else if (t < 0.8f) {
        float u = (t - 0.6f) / 0.2f;
        r = lerp8(0, 255, u); g = 255; b = 0;
      } else {
        float u = (t - 0.8f) / 0.2f;
        r = 255; g = lerp8(255, 0, u); b = 0;
      }
      break;
  }
  r = (uint8_t)clampf(r * scale, 0.0f, 255.0f);
  g = (uint8_t)clampf(g * scale, 0.0f, 255.0f);
  b = (uint8_t)clampf(b * scale, 0.0f, 255.0f);
  return matrix.color565(r, g, b);
}

static uint16_t paletteColor(uint8_t h) {
  return paletteColorScaled(h, 1.0f);
}

static inline uint8_t heightFromRow(int y, bool mirror) {
  float t = 0.0f;
  if (mirror && paletteMode == PALETTE_BAR_GRADIENT) {
    float center = 15.5f;
    float dist = fabsf((float)y - center);
    t = dist / center;
  } else {
    t = (float)y / 31.0f;
  }
  return (uint8_t)clampf(t * 32.0f, 0.0f, 32.0f);
}

static uint16_t paletteColorForRow(int y, float scale, bool mirror) {
  return paletteColorScaled(heightFromRow(y, mirror), scale);
}
static void initBarMapping(float rateHz) {
  float nyquist = rateHz * 0.5f;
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

    int b0 = (int)ceilf(f0 * (float)SAMPLES / rateHz);
    int b1 = (int)floorf(f1 * (float)SAMPLES / rateHz);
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
  pinMode(BUTTON_UP_PIN, INPUT_PULLUP);
  pinMode(BUTTON_DOWN_PIN, INPUT_PULLUP);
  loadSettings();

  ProtomatterStatus status = matrix.begin();
  Serial.print("matrix.begin status=");
  Serial.println((int)status);
  if (status != PROTOMATTER_OK) {
    while (1) delay(10);
  }

  matrix.fillScreen(0);
  matrix.show();

  FFT = new (fftStorage) arduinoFFT(vReal, vImag, SAMPLES, sampleRateHz);
  initBarMapping(sampleRateHz);
  Serial.println("Phase 4: FFT spectrum starting");
}

void loop() {
  static uint32_t lastPrintMs = 0;
  static uint32_t lastEnergyPrintMs = 0;
  static uint32_t lastBandPrintMs = 0;
  static uint32_t lastRatePrintMs = 0;
  static uint32_t lastButtonMs = 0;
  static bool lastUp = false;
  static bool lastDown = false;
  static float loudness = 0.2f;
  static uint8_t silenceCount = 0;

  if (ORIENT_TEST) {
    matrix.fillScreen(0);
    for (int b = 0; b < BARS; b++) {
      int x = b * 2;
      int h = (b % 2 == 0) ? 32 : 16;
      uint16_t color = (b % 2 == 0) ? matrix.color565(0, 180, 40)
                                    : matrix.color565(180, 40, 0);
      matrix.fillRect(x, 0, 2, h, color);
    }
    matrix.show();
    delay(200);
    return;
  }
  {
    bool up = (digitalRead(BUTTON_UP_PIN) == LOW);
    bool down = (digitalRead(BUTTON_DOWN_PIN) == LOW);
    uint32_t nowMs = millis();
    if (up && !lastUp && (uint32_t)(nowMs - lastButtonMs) >= BUTTON_DEBOUNCE_MS) {
      paletteMode = (Palette)((paletteMode + 1) % PALETTE_COUNT);
      overlayUntilMs = nowMs + OVERLAY_MS;
      saveSettings();
      lastButtonMs = nowMs;
    }
    if (down && !lastDown && (uint32_t)(nowMs - lastButtonMs) >= BUTTON_DEBOUNCE_MS) {
      visStyle = (VisStyle)((visStyle + 1) % VIS_STYLE_COUNT);
      overlayUntilMs = nowMs + OVERLAY_MS;
      saveSettings();
      lastButtonMs = nowMs;
    }
    lastUp = up;
    lastDown = down;
  }
  // ---------- Sample audio ----------
  int32_t sum = 0;
  int32_t minRaw = 4095;
  int32_t maxRaw = 0;

  uint32_t sampleStartUs = micros();
  for (uint16_t i = 0; i < SAMPLES; i++) {
    int32_t raw = (int32_t)analogRead(AUDIO_PIN); // 0..4095
    sum += raw;
    if (raw < minRaw) minRaw = raw;
    if (raw > maxRaw) maxRaw = raw;
    vReal[i] = (double)raw;
    vImag[i] = 0.0;

    uint32_t target = sampleStartUs + ((uint32_t)i + 1) * SAMPLE_PERIOD_US;
    while ((int32_t)(micros() - target) < 0) { /* wait */ }
  }
  uint32_t elapsedUs = micros() - sampleStartUs;
  if (elapsedUs > 0) {
    float measured = (SAMPLES * 1000000.0f) / (float)elapsedUs;
    if (fabsf(measured - sampleRateHz) / sampleRateHz > 0.01f) {
      sampleRateHz = measured;
      FFT = new (fftStorage) arduinoFFT(vReal, vImag, SAMPLES, sampleRateHz);
      initBarMapping(sampleRateHz);
    }
    if (DEBUG_LOGS && (uint32_t)(millis() - lastRatePrintMs) >= 5000) {
      lastRatePrintMs = millis();
      Serial.print("Measured sample rate: ");
      Serial.print(sampleRateHz, 1);
      Serial.println(" Hz");
    }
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
  if (!FFT) return;
  FFT->Windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD);
  FFT->Compute(FFT_FORWARD);
  FFT->ComplexToMagnitude();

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

    if (barCenterHz[b] <= LOW_SMOOTH_HZ) {
      float lowFloor = LOW_BAND_FLOOR * loudness;
      if (m < lowFloor) m = lowFloor;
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
    if (h <= 0 && visStyle != VIS_TRAIL && visStyle != VIS_PEAK_HOLD) continue;

    int x = FLIP_X ? (BARS - 1 - b) * 2 : b * 2;

    int hh = (h > 32) ? 32 : h;
    bool mirror = (visStyle == VIS_MIRROR);
    int y = topYForHeight(hh, mirror);

    if (visStyle == VIS_TRAIL) {
      float prev = trailLevel[b] * TRAIL_DECAY;
      float target = (float)hh;
      trailLevel[b] = (target > prev) ? target : prev;
      int th = (int)(trailLevel[b] + 0.5f);
      if (th > hh) {
        int tailH = th - hh;
        int baseBar = topYForHeight(hh, mirror);
        if (mirror) {
          for (int i = 0; i < tailH; i++) {
            float frac = (tailH > 1) ? (float)i / (float)(tailH - 1) : 0.0f;
            float scale = (frac < 0.25f) ? 0.75f
                        : (frac < 0.50f) ? 0.50f
                        : (frac < 0.75f) ? 0.25f
                        : 0.10f;
            int topRow = baseBar - 1 - i;
            int bottomRow = baseBar + hh + i;
            if (topRow >= 0) {
              uint16_t trailColor = (paletteMode == PALETTE_BAR_GRADIENT)
                                      ? paletteColorForRow(topRow, scale, mirror)
                                      : paletteColorScaled((uint8_t)clampf((float)th, 0.0f, 32.0f), scale);
              matrix.fillRect(x, topRow, 2, 1, trailColor);
            }
            if (bottomRow < 32) {
              uint16_t trailColor = (paletteMode == PALETTE_BAR_GRADIENT)
                                      ? paletteColorForRow(bottomRow, scale, mirror)
                                      : paletteColorScaled((uint8_t)clampf((float)th, 0.0f, 32.0f), scale);
              matrix.fillRect(x, bottomRow, 2, 1, trailColor);
            }
          }
        } else {
          int tailY = baseBar + hh;
          for (int i = 0; i < tailH; i++) {
            float frac = (tailH > 1) ? (float)i / (float)(tailH - 1) : 0.0f;
            float scale = (frac < 0.25f) ? 0.75f
                        : (frac < 0.50f) ? 0.50f
                        : (frac < 0.75f) ? 0.25f
                        : 0.10f;
            int row = tailY + i;
            if (row < 32) {
              uint16_t trailColor = (paletteMode == PALETTE_BAR_GRADIENT)
                                      ? paletteColorForRow(row, scale, mirror)
                                      : paletteColorScaled((uint8_t)clampf((float)th, 0.0f, 32.0f), scale);
              matrix.fillRect(x, row, 2, 1, trailColor);
            }
          }
        }
      }
    }

    if (hh > 0) {
      if (paletteMode == PALETTE_BAR_GRADIENT) {
        for (int i = 0; i < hh; i++) {
          int row = y + i;
          if (row >= 0 && row < 32) {
            uint16_t color = paletteColorForRow(row, 1.0f, mirror);
            matrix.fillRect(x, row, 2, 1, color);
          }
        }
      } else {
        uint16_t color = paletteColor((uint8_t)hh);
        matrix.fillRect(x, y, 2, hh, color);
      }
    }

    if (visStyle == VIS_PEAK_HOLD) {
      float prev = peakLevel[b];
      if (hh > (int)prev) {
        peakLevel[b] = (float)hh;
        peakHoldUntil[b] = nowMs + PEAK_HOLD_MS;
        peakLastFallMs[b] = nowMs;
      } else if ((int)prev > 0) {
        if ((int32_t)(nowMs - peakHoldUntil[b]) >= 0 &&
            (uint32_t)(nowMs - peakLastFallMs[b]) >= PEAK_FALL_MS) {
          float next = prev - (float)PEAK_FALL;
          if (next < 0.0f) next = 0.0f;
          peakLevel[b] = next;
          peakLastFallMs[b] = nowMs;
        }
      }
      int ph = (int)(peakLevel[b] + 0.5f);
      if (ph > 0) {
        int py = mirror ? (topYForHeight(ph, true) + ph - 1) : (ph - 1);
        uint16_t peakColor = (paletteMode == PALETTE_BAR_GRADIENT)
                               ? paletteColorForRow(py, 0.35f, mirror)
                               : paletteColorScaled((uint8_t)clampf((float)ph, 0.0f, 32.0f), 0.35f);
        matrix.drawPixel(x, py, peakColor);
        matrix.drawPixel(x + 1, py, peakColor);
      }
    }
  }

  if ((int32_t)(nowMs - overlayUntilMs) < 0) {
    uint16_t textColor = matrix.color565(200, 200, 200);
    uint8_t prevRot = matrix.getRotation();
    matrix.setRotation(2);
    matrix.setTextWrap(false);
    matrix.setTextSize(1);
    matrix.setTextColor(textColor, 0);
    matrix.setCursor(0, 0);
    matrix.print(visLabel(visStyle));
    matrix.print("/");
    matrix.print(paletteLabel(paletteMode));
    matrix.setRotation(prevRot);
  }

  matrix.show();
}
