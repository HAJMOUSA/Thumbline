# ThumbLine / ThumpLine Firmware

Firmware for the ThumbLine sensor board (MSPM0G310x, VSSOP-20). Eight photodiodes on a resistor ladder feed two transimpedance channels; the firmware measures the 7812.5 Hz modulated light on each channel, computes the spot position from the channel ratio, and gives LED and buzzer feedback.

## Signal processing

- **Sampling:** TIMG7 triggers ADC0 and ADC1 together every `SAMPLE_TIMER_NOMINAL` = 1024 CPU cycles (31.25 kHz), so the source sits at exactly fs/4.
- **Capture:** gapless ping-pong DMA, 512-sample chunks per channel. The DMA-done ISR re-arms the other buffer immediately; the ADC FIFO covers the latency.
- **Detection** (`signal_analyzer.c`): Hann-windowed I/Q detection at fs/4 over 2048-sample blocks (65.5 ms). At fs/4 the reference is 1, -j, -1, +j, so mixing needs no multiplies. Noise bandwidth 23 Hz, first sidelobe -31.5 dB; worst-case rejection -31.5 dB beyond 30 Hz, -48.5 dB beyond 60 Hz, -59 dB beyond 100 Hz. DC is rejected exactly.
- **Smoothing:** 3-block running average on each channel's RMS (~200 ms response).
- **Frequency tracking:** a phase discriminator on 64-sample sub-blocks (range +-244 Hz) measures the tone's offset from fs/4. When the signal is a clean tone (coherence >= 0.7, >= 5 mV), the timer period is trimmed (one count is about 7.6 Hz, limits 1008..1040) so the tone stays centred despite the internal oscillator's tolerance. Each retune is logged.
- **Position:** (CH0 - CH1) / (CH0 + CH1) x `LENGTH_MM`, active when CH0 + CH1 >= `RMS_THRESHOLD_mV` (35 mV RMS).

## Dual-gain sampling (quad-ADC branch)

- Each ADC converts a two-step sequence per timer trigger: stage 2 (high gain) then the stage-1 tap (low gain, about 40× less). All four signals go through the same detector, with their raw min/max recorded per block.
- Stage 2 is used unless any of its samples comes within 40 codes of 0 or 4095. Then both channels switch to stage 1, scaled by the measured stage-2/stage-1 gain ratio `K`, so levels stay in stage-2-equivalent mV. The ratio is measured per channel whenever both paths are valid (starts at 40.7). It returns to stage 2 once the predicted stage-2 level stays under 450 mV for 3 blocks.
- UART log per block: `P=HI|LO S2=<ch0>/<ch1> S1=<ch0>/<ch1> K=<k0>/<k1> AVG=<ch0>/<ch1> [CLIP2] [CLIP1] POS=<mm>|below`. S2/S1 are tone RMS in mV at the ADC pins; with the source off they give the noise floor.

## Pin map

| Function | Pin | Notes |
|---|---|---|
| SENSOR1_CH2, stage 2 (high gain) -> ADC0 ch1 (MEM0) | PA26 | |
| Channel 2 stage-1 tap (low gain) -> ADC0 ch3 (MEM1) | PA24 | Quad-ADC branch. Feed through 4.02 kΩ like R22/R32 |
| SENSOR1_CH1, stage 2 (high gain) -> ADC1 ch3 (MEM0) | PA18 | Also the BSL invoke pin: keep it low at reset |
| Channel 1 stage-1 tap (low gain) -> ADC1 ch8 (MEM1) | PA22 | Quad-ADC branch. Was the red LED. Feed through 4.02 kΩ |
| Power enable | PA27 | High at boot: IC2 VSET (3.0 V MCU rail) and IC3 EN (+5 V boost for the analog front end and RGB LED) |
| Buzzer LS1 | PA23 / PA5 | TIMG0 CCP0 on PA23; PA5 carries the same signal inverted in IOMUX (differential drive) |
| LEDs (active-low, common anode on +5 V) | PA12 blue, PA17 green, PA6 red | Blue = negative, green = centred, red = positive. Red moved from PA22 on the quad-ADC branch |
| Green heartbeat | PA17 | TIMA1 CCP0 PWM, fades once per 5 s while no signal is present |
| UART0 log | PA10 TX, PA11 RX | 115200 8N1 |
| SWD | PA19 SWDIO, PA20 SWCLK | |

VREF is disabled at startup so PA23 can drive the buzzer.

## Key tunables (`main.c`)

| Name | Default | Meaning |
|---|---|---|
| `SAMPLE_TIMER_NOMINAL` | 1024 | Sample period in CPU cycles; detector = 8 MHz / period |
| `RMS_THRESHOLD_mV` | 35 | CH0 + CH1 RMS needed to report a position |
| `AVG_WINDOW_BLOCKS` | 3 | Running-average length in 65.5 ms blocks |
| `gChirpDeadband` | 1.0 mm | Centre band: constant tone and green LED |
| `HEARTBEAT_PERIOD_MS` / `HEARTBEAT_FADE_MS` / `HEARTBEAT_PEAK_PCT` | 5000 / 1500 / 100 | Idle heartbeat |

Buzzer feedback: positive position chirps at ~10 Hz, negative at ~6 Hz, centred is a constant tone, below threshold is silent.

## Hardware notes

- **Front-end rework (December 2026):** the front end oscillated, so both stages on both channels now use 100 kΩ ∥ 100 pF feedback (R15/R16/R20/R21 = 100 kΩ, C7/C8/C11/C12 = 100 pF; originally 2.8k ∥ 10p and 22.1k ∥ 10p). Gain is 2946 mV/µA at 7.8 kHz, about 97× the original. The two 15.9 kHz poles form the anti-alias filter (this replaces the earlier 470 pF proposal). Clipping now starts at about 455 nA peak photocurrent per channel. Details in [docs/HARDWARE_DESIGN.md](docs/HARDWARE_DESIGN.md#4-analog-front-end).
- **LED leakage:** the LED anodes are on +5 V but the GPIOs only reach 3.0 V, so an "off" LED (blue most visibly) glows faintly. The firmware drives the pins off correctly; the fix is in hardware (design doc, section 10, item 11).
- **Coupling capacitors:** C4/C5 must be 220 nF. A 100 pF part blocks the signal completely.
- **ADC reference** is the 3.0 V MCU rail (`ADC_VREF_V`).
- **R50 (ROSC, PA2):** 100 kΩ 0.1% ≤25 ppm thin film (e.g. Yageo RT0805BRD07100KL) enables the SYSOSC frequency correction loop with external resistor for a more accurate internal clock. It was not fitted on the first JLC build, so the FCL is left disabled in SysConfig. Enable it only on boards that have R50; without the resistor the clock will not run correctly. Frequency tracking keeps the detector locked either way.

## Build and flash

- Build with CCS (project `ThumpLine`).
- Flash from the command line: `bash .claude/skills/flash/flash.sh` (DSLite erase, program, verify), or `/flash` in Claude Code to build and flash in one step.
- The target config is MSPM0G3105; flashing also works on the fitted MSPM0G3107.

## Files

- `docs/HARDWARE_DESIGN.md`: design intent, circuit analysis, DFT/window/aliasing calculations and figures (regenerate with `python docs/make_figures.py`)
- `main.c`: init, ping-pong DMA, main loop, tracking, LEDs, buzzer, heartbeat
- `signal_analyzer.c/.h`: fs/4 I/Q detector and frequency discriminator
- `logging.c/.h`: UART logging
- `main.syscfg`: SysConfig (edit only through SysConfig)
