#include <Arduino.h>
#include <Adafruit_Protomatter.h>

// Adafruit Matrix Portal M4 + 64x32 panel known-good pin set:
uint8_t rgbPins[]  = {7, 8, 9, 10, 11, 12};
uint8_t addrPins[] = {17, 18, 19, 20, 21}; // A,B,C,D,E available
uint8_t clockPin   = 14;
uint8_t latchPin   = 15;
uint8_t oePin      = 16;

// NOTE: Height is inferred from "4 address lines" (A-D) for a 64x32 panel.
// Constructor args here are: width, bitplanes, chains, rgbPins, addrLines, addrPins, clock, latch, oe, doublebuffer
Adafruit_Protomatter matrix(
  64, 4, 1,
  rgbPins,
  4, addrPins,
  clockPin, latchPin, oePin,
  false
);

void setup() {
  delay(500);
  Serial.begin(115200);
  while (!Serial && millis() < 3000) delay(10);

  Serial.println("Starting matrix...");
  ProtomatterStatus status = matrix.begin();
  Serial.print("matrix.begin() status = ");
  Serial.println((int)status);

  if (status != PROTOMATTER_OK) {
    Serial.println("Matrix init failed.");
    while (1) delay(10);
  }

  matrix.fillScreen(matrix.color565(255, 255, 255));
  matrix.show();
  Serial.println("White screen shown.");
}

void loop() {}