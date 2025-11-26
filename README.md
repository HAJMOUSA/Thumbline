## ThumpLine Firmware Overview

This firmware runs on the MSPM0 LaunchPad to capture two analog channels, analyze them in real time, and drive visual/audio feedback.

### What It Does
- Timer-driven, simultaneous sampling of two ADC channels (512 samples per buffer) with DMA on each ADC.
- Per-buffer analysis using Goertzel/FFT routines plus running RMS averages and channel difference.
- Chirp/PWM feedback driven by channel position:
  - Deadband: ±1 mm (position derived from channel difference).
  - Positive position → 10 Hz chirp toggle; negative → 6 Hz; inside deadband → constant tone; below RMS threshold → PWM off.
- LED indicators (active-low):
  - Blue (PA12): negative position.
  - Green (PA17): within deadband.
  - Red (PA22): positive position.
  - Startup: one quick sweep Blue → Green → Red (~0.3 s total).
- UART logging (115200 baud) for startup/status and averaged magnitudes.

### Pin/Peripheral Map
- ADC0 Channel 1: PA26.
- ADC1 Channel 3: PA18.
- PWM (TIMG0): PA23 (CCP0) and PA6 (CCP1) – VREF disabled to free PA23.
- LEDs (active-low): PA12 (blue), PA17 (green), PA22 (red).
- UART0: PA10 (TX), PA11 (RX) @ 115200 baud.
- Timer for ADC trigger: TIMG7 (load configured in `main.c` via `SetTimerClockCycles`).
- DMA: Channel 0 for ADC0 FIFO → `gADC0Samples`; Channel 1 for ADC1 FIFO → `gADC1Samples`.

### Runtime Flow
1. `SYSCFG_DL_init`, disable VREF output, disable LED subscribers (LEDs become software-controlled, active-low).
2. Startup LED sweep (~0.3 s), then UART init + startup banner.
3. Configure timer period, set up DMA for both ADC FIFOs, enable ADC interrupts, start conversions and timer.
4. Main loop waits for both DMA-complete flags, processes buffers (Goertzel by default), logs averaged magnitudes/diff, updates chirp PWM and LEDs, then re-arms DMA for the next buffer.

### Key Tunables (see `main.c`)
- `ADC_SAMPLE_SIZE`: samples per channel per buffer (512).
- Timer period: `SetTimerClockCycles(...)` (controls sample rate).
- Chirp deadband: `gChirpDeadband` (default 1 mm).
- RMS threshold to act/log: `rmsThreshold_mV` (default 50 mV).
- Running average window: `avgWindowSize` (default 10 buffers).

### Building/Running
1. Open the project in CCS or your preferred MSPM0 toolchain.
2. Ensure UART0 pins (PA10/PA11) are connected to a serial adapter at 115200, 8N1 for logging.
3. Flash and run. At reset you’ll see a brief LED sweep, then PWM/LEDs respond to channel position when signal magnitude exceeds the threshold.

### Notes
- LEDs are active-low; all “off” states drive the pins high.
- PWM uses VREF pin PA23, so VREF is disabled intentionally in initialization.
