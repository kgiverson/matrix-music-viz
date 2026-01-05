# Session Notes (Matrix Music Viz)

## Hardware changes and measurements
- Audio input circuit: AC-coupled line-in with 10 uF cap, 1 k series, bias divider to 3.3 V, A1 node to GND capacitor, optional clamp diodes.
- Bias resistors were reduced (22k measured) and A1 lead shortened (<2").
- Clamp diodes installed and oriented correctly:
  - A1 to 3.3 V: banded end to 3.3 V, other end to A1.
  - A1 to GND: banded end to A1, other end to GND.
- ADC bias ~1.65 V verified after diode orientation fix.
- A1 shunt capacitor:
  - 0.1 uF removed because it rolled off treble.
  - 10 nF installed; later doubled to ~20 nF by adding a second 10 nF in parallel.
  - Treble hiss still present; next hardware option is swapping to 22 nF or 33 nF if available.

## Display orientation
- Panel orientation was mirrored relative to code.
- Added `FLIP_X` flag in `src/main.cpp` to flip left/right; currently `true`.
- Panel appears rotated 180 degrees; overlay text should be drawn with `setRotation(2)` to read correctly.

## Current signal processing approach
- FFT: 256 samples, log-spaced bands, RMS per band, log amplitude mapping.
- Per-band attack/decay smoothing (classic analyzer feel).
- Global loudness scaling based on p2p.
- Dynamic noise floors (base + high-band).

## Current key settings (src/main.cpp)
- `SAMPLES = 256`
- `SAMPLE_RATE = 12000.0f` (Nyquist 6 kHz)
- `FREQ_MIN = 40.0f`, `FREQ_MAX = 6000.0f`
- `HEIGHT_GAIN = 10.0f`
- `SILENCE_P2P_ON = 70`, `SILENCE_P2P_OFF = 110`
- `NOISE_FLOOR = 0.035f`
- `HI_NOISE_FLOOR = 0.08f`, `HI_BAND_HZ = 4000.0f`
- `ATTACK_RATE = 0.75f`, `DECAY_RATE = 0.88f`
- `FLIP_X = true`
- Palette/style selection is persisted in flash via `FlashStorage`.
- `PALETTE_BAR_GRADIENT` draws bars as a vertical blue-to-red gradient (blue at bottom, red at top), respecting the current display orientation.

## Debug output enabled
- Per-second ADC stats: min/max/p2p/avg with voltage conversion.
- Every 10s: band centers + bin ranges.
- Per-second energy summary: low/mid/high totals, loudness, max bar, silence flag, top 3 bands.

## Known issues / observations
- With music off, low-level activity still appears across the spectrum (more in high bands).
- Treble side shows hiss after removing the 0.1 uF cap; 10 nF helped but not fully.
- Right-side activity depends heavily on `FREQ_MAX` and hardware filtering.

## Current status (good tuning checkpoint)
- Hybrid band mapping: 8 low bands (40–250 Hz linear) + log bands to 6 kHz.
- Sample rate set to 12 kHz.
- High-band noise gated; dynamic noise floor enabled.
- Display orientation corrected via `FLIP_X`.
- Debug logs now disabled via `DEBUG_LOGS 0` in `src/main.cpp`.

## Next tuning ideas
- Increase high-band gating or smoothing (software).
- Adjust silence thresholds and dynamic noise multiplier.
- Try 22 nF or 33 nF capacitor in place of 10 nF.
- Consider lowering `FREQ_MAX` to 5 kHz for more visible highs.
