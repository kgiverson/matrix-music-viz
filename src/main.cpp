#include <Arduino.h>
#include <Adafruit_Protomatter.h>

// ---- Known-good Matrix Portal M4 + 64x32 Protomatter wiring ----
uint8_t rgbPins[]  = {7, 8, 9, 10, 11, 12};
uint8_t addrPins[] = {17, 18, 19, 20, 21};
uint8_t clockPin   = 14;
uint8_t latchPin   = 15;
uint8_t oePin      = 16;

// width=64, bitplanes=4, chains=1, addrLines=4 (A-D) for 64x32 panel
Adafruit_Protomatter matrix(
  64, 4, 1,
  rgbPins,
  4, addrPins,
  clockPin, latchPin, oePin,
  true 
);

static uint16_t wheel(byte pos) {
  // Simple rainbow wheel -> RGB565
  pos = 255 - pos;
  uint8_t r, g, b;
  if (pos < 85) {
    r = 255 - pos * 3; g = 0; b = pos * 3;
  } else if (pos < 170) {
    pos -= 85;
    r = 0; g = pos * 3; b = 255 - pos * 3;
  } else {
    pos -= 170;
    r = pos * 3; g = 255 - pos * 3; b = 0;
  }
  return matrix.color565(r, g, b);
}

void setup() {
  delay(300);
  Serial.begin(115200);
  while (!Serial && millis() < 2000) delay(10);

  Serial.println("Phase 2: animated bars");

  ProtomatterStatus status = matrix.begin();
  Serial.print("matrix.begin status = ");
  Serial.println((int)status);

  if (status != PROTOMATTER_OK) {
    Serial.println("Matrix init failed.");
    while (1) delay(10);
  }

  matrix.fillScreen(0);
  matrix.show();
}

void loop() {
  static uint32_t t0 = 0;
  static uint16_t phase = 0;

  // ~30 FPS
  if (millis() - t0 < 33) return;
  t0 = millis();

  matrix.fillScreen(0);

  // 32 bars, each 2 pixels wide across 64px
  // Bar height oscillates with a phase offset so it "waves"
  for (int i = 0; i < 32; i++) {
    // Triangle wave (0..31)
    // Produces a pleasing animation without floats
    uint16_t p = (phase + i * 10) & 0x1FF; // 0..511
    int h = (p < 256) ? (p / 8) : ((511 - p) / 8); // 0..31

    // Color varies by bar index
    uint16_t color = wheel((i * 256) / 32);

    int x = i * 2;
    int yTop = 32 - h;
    if (h > 0) {
      matrix.fillRect(x, yTop, 2, h, color);
    }
  }

  matrix.show();
  phase = (phase + 6) & 0x1FF;
}
