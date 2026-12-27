# ThumbLine / ThumpLine Firmware

Firmware for the ThumbLine sensor board (MSPM0G310x, VSSOP-20). Eight photodiodes on a resistor ladder feed two transimpedance channels; the firmware measures the modulated light (7812.5 Hz or 10 kHz, chosen at power-up) on each channel, computes the spot position from the channel ratio, and gives LED and buzzer feedback.

## Signal processing

- **Sampling:** TIMG7 triggers ADC0 and ADC1 together every 1024 CPU cycles (31.25 kHz) for a 7812.5 Hz source, or 800 cycles (40 kHz) for 10 kHz, so the source sits at exactly fs/4 (`kModes` in `main.c`).
- **Capture:** gapless ping-pong DMA, 512-sample chunks per channel. The DMA-done ISR re-arms the other buffer immediately; the ADC FIFO covers the latency.
- **Detection** (`signal_analyzer.c`): Hann-windowed I/Q detection at fs/4 over 2048-sample blocks (65.5 ms). At fs/4 the reference is 1, -j, -1, +j, so mixing needs no multiplies. Noise bandwidth 23 Hz, first sidelobe -31.5 dB; worst-case rejection -31.5 dB beyond 30 Hz, -48.5 dB beyond 60 Hz, -59 dB beyond 100 Hz. DC is rejected exactly.
- **Smoothing:** 3-block running average on each channel's RMS (~200 ms response).
- **Frequency tracking:** a phase discriminator on 64-sample sub-blocks (range +-244 Hz) measures the tone's offset from fs/4. When the signal is a clean tone (coherence >= 0.7, >= 5 mV), the timer period is trimmed (one count is about 7.6 Hz at 7.8 kHz; limits ±1.5%: 1008..1040, or 788..812 at 10 kHz) so the tone stays centred despite the internal oscillator's tolerance. Each retune is logged.
- **Position:** (CH0 - CH1) / (CH0 + CH1) x `LENGTH_MM`, active when CH0 + CH1 >= `RMS_THRESHOLD_mV` (35 mV RMS).

## Source frequency (7812.5 Hz or 10 kHz)

- **Power-up check** (buzzer silent, about 0.25 s): the firmware samples two blocks in each mode and measures the tone in the wide discriminator band, which covers the ±1.5% clock tolerance. A mode counts as present when every block has a clean tone (coherence ≥ 0.7) of at least 35 mV.
- **Decision:** 10 kHz if present and 10 dB stronger than 7.8 kHz; 7.8 kHz if present and 10 dB stronger than 10 kHz; otherwise (no beam, or unclear) the saved mode. A blank or invalid record means 7812.5 Hz.
- **Saving:** the mode is stored in the last flash sector (0x7C00) and written only when it changes. Reflashing the firmware erases it, back to 7812.5 Hz.
- **Announce:** after the check, 1 beep = 7812.5 Hz, 2 beeps = 10 kHz. The UART log shows `Freq check: 10k=…mV ok/no, 7.8k=…mV ok/no -> <Hz> (detected|kept saved|default[, saved])`.
- **To switch transmitter:** switch the receiver on while it is in the new transmitter's beam.
- Harmonics of either tone, even when the amplifiers saturate at close range, never fold onto the other frequency at these sample rates, so a clipped signal can't be mistaken for the other mode.

## Pin map

| Function | Pin | Notes |
|---|---|---|
| SENSOR1_CH2 -> ADC0 ch1 | PA26 | |
| SENSOR1_CH1 -> ADC1 ch3 | PA18 | Also the BSL invoke pin: keep it low at reset |
| Power enable | PA27 | High at boot: IC2 VSET (3.0 V MCU rail) and IC3 EN (+5 V boost for the analog front end and RGB LED) |
| Buzzer LS1 | PA23 / PA5 | TIMG0 CCP0 on PA23; PA5 carries the same signal inverted in IOMUX (differential drive) |
| LEDs (active-low, common anode on +5 V) | PA12 blue, PA17 green, PA22 red | Blue = negative, green = centred, red = positive |
| Green heartbeat | PA17 | TIMA1 CCP0 PWM, fades once per 5 s while no signal is present |
| UART0 log | PA10 TX, PA11 RX | 115200 8N1 |
| SWD | PA19 SWDIO, PA20 SWCLK | |

VREF is disabled at startup so PA23 can drive the buzzer.

## Key tunables (`main.c`)

| Name | Default | Meaning |
|---|---|---|
| `kModes` | 1024 / 800 | Sample period in CPU cycles per mode; detector = 8 MHz / period (7812.5 Hz / 10 kHz) |
| `FREQ_CHECK_MIN_mV` / `FREQ_CHECK_RATIO` | 35 mV / 10 dB | Power-up check: level for "present", and margin over the other mode |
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
