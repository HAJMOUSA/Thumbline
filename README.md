# ThumbLine / ThumpLine Firmware Overview

This firmware runs on an MSPM0 LaunchPad derivative to capture two analog channels, analyze them per-buffer in real time, and provide visual/audio feedback.

Summary
- ADC sampling into 512-sample buffers (DMA driven).
- Per-buffer spectral analysis using Goertzel filters by default; an N-point FFT implementation is available in `fft_processor.c` for full-spectrum analysis.
- Outputs: PWM chirp for audio feedback (TIMG0/CCP) and three LEDs for position/state indications.

Important
- LEDs use reversed logic (active-low). Writing the GPIO pin LOW turns the LED ON; writing HIGH turns it OFF.

Hardware / Pin Mapping
- ADC0 (channel 1): `PA26` (channel A)
- ADC1 (channel 3): `PA18` (channel B)
- PWM (TIMG0 / CCP): `PA23` (CCP0) and `PA6` (CCP1). Note: VREF is disabled to free `PA23` for PWM output.
- LEDs (active-low / reversed logic):
  - Blue: `PA12` — indicates negative position
  - Green: `PA17` — indicates within deadband
  - Red: `PA22` — indicates positive position
- UART0: `PA10` (TX), `PA11` (RX) — default 115200 baud for logging
- Timer trigger for ADC sampling: `TIMG7` (configured in `main.c` via `SetTimerClockCycles`)
- DMA: ADC FIFOs → buffers (`gADC0Samples`, `gADC1Samples`)

PWM / Chirp Details
- PWM channels on `PA23` and `PA6` are used to generate audio chirps/tone.
- VREF output is disabled in initialization so PWM can use `PA23`.
- Chirp/tone behavior (configurable in code):
  - Positive position → 10 Hz chirp toggle
  - Negative position → 6 Hz chirp toggle
  - Inside deadband → constant tone (or other configured PWM duty)
  - Below RMS threshold (`rmsThreshold_mV`) → PWM/chirp disabled
- PWM duty and frequency can be adjusted in the PWM driver if different tones/volumes are desired.

Sampling and Spectral Analysis
- Buffer size: `ADC_SAMPLE_SIZE` = 512 samples per channel (per buffer).
- Sampling is timer-driven; change `SetTimerClockCycles(...)` in `main.c` to alter sample rate.
- Analysis implemented:
  - Goertzel filters (efficient tracking of specific frequencies — default)
  - N-point FFT in `fft_processor.c` for full spectrum analysis (can be enabled/used)
- RMS and running averages are computed per-buffer; averaging window is configurable (`avgWindowSize`).

Chirp / PWM / LED Logic
- Position is derived from the difference between channel magnitudes (smoothed by running averages).
- Deadband: `gChirpDeadband` (default ≈ ±1 mm).
- Chirp behavior summarized above; PWM is disabled when measured RMS is below `rmsThreshold_mV`.
- LED behavior (reversed logic — LOW = ON):
  - Blue (`PA12`): negative position
  - Green (`PA17`): within deadband
  - Red (`PA22`): positive position
  - Startup: quick sweep Blue → Green → Red (~0.3 s total)

Key Configuration Parameters (see `main.c`)
- `ADC_SAMPLE_SIZE` — number of samples per buffer (512)
- Timer period / `SetTimerClockCycles(...)` — controls sampling rate
- `gChirpDeadband` — deadband threshold for chirp/LED state
- `rmsThreshold_mV` — RMS magnitude threshold to enable chirp/LED responses
- `avgWindowSize` — running average window size for smoothing

Files of Interest
- `main.c` — application flow, ADC/DMA setup, timers, LED & PWM control
- `signal_analyzer.c` / `signal_analyzer.h` — per-buffer analysis (Goertzel, RMS, averaging)
- `fft_processor.c` / `fft_processor.h` — FFT routines for full-spectrum analysis
- `logging.c` / `logging.h` — UART logging helpers

Build & Run
1. Open the project in Code Composer Studio (CCS) or your preferred MSPM0 toolchain.
2. Connect UART0 (`PA10`/`PA11`) to a serial adapter at 115200, 8N1 for logs.
3. Flash and run. On startup you should see a short LED sweep; sampling and analysis follow and the system will emit logs and chirps when signals exceed thresholds.

Notes & Gotchas
- LEDs are reversed logic (active-low). All documentation and code assume LOW = LED ON.
- VREF is disabled so `PA23` is usable for PWM — check `SYSCFG_DL_init` in `main.c`.

If you'd like, I can also add short examples showing how to switch analysis mode (Goertzel ↔ FFT), change sample rate, or tune the LED/chirp thresholds.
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
