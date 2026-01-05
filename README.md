# Matrix Music Viz

Music spectrum visualizer for the Adafruit Matrix Portal M4 driving a 64x32 RGB
matrix panel. The firmware samples audio, runs an FFT, and renders 32 bars with
optional visual styles and palettes.

## Hardware

- Adafruit Matrix Portal M4
- 64x32 HUB75 RGB matrix panel
- Line-level audio input circuit (AC-coupled with bias to 3.3 V)

## Build and Upload (PlatformIO)

1. Install PlatformIO.
2. Open this project folder in your editor.
3. Build and upload:

```sh
pio run -t upload
```

Monitor serial output:

```sh
pio device monitor -b 115200
```

## Configuration

Tuning and display configuration live in `src/main.cpp`, including sample rate,
frequency range, bar smoothing, and palette selection.

## License

MIT. See `LICENSE`.
