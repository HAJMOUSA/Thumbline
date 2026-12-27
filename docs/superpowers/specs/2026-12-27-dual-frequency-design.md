# Dual source frequency (7812.5 Hz / 10 kHz): design

## Intent

ThumbLine is meant to be a generic receiver for transmitters from different suppliers. Their modulation frequencies vary; the two to support now are 7812.5 Hz (the original) and 10 kHz. Normal beam detection must stay fast.

## Goals

- Work with either frequency without user configuration beyond powering up in the beam.
- Keep normal detection as fast as today (one detector, no switching while running).
- Default to 7812.5 Hz.

## Non-goals and anti-goals

- No open search across a range (5 to 12 kHz). Dropped: harmonics of a saturated close-range signal fold into a wide search band and could cause a wrong pick.
- No automatic re-search when the beam is lost.
- Must not lose a good setting because of a failed or unclear check.

## Approaches considered

| Approach | Trade-off | Outcome |
|---|---|---|
| Learn any frequency 5 to 12 kHz from a saturation trigger | No hardware change, but harmonic folding at saturation makes the pick unreliable | Dropped by the user |
| Alternate between the two modes while no beam | Simple, but up to about 0.5 s extra before the beam is found | Dropped: too slow |
| Two detectors running all the time | No switching delay, but about twice the code, CPU, and a second wide discriminator | Not needed |
| **Check both at power-up, then run one** | Full speed in normal use; changing transmitter needs a power cycle in its beam | **Chosen** |

## Design

- **Modes:** 7812.5 Hz at fs = 31.25 kHz (period 1024), 10 kHz at fs = 40 kHz (period 800). The source sits at fs/4 in both, so the existing multiply-free detector and frequency tracking are reused. Tracking limits ±1.5% per mode.
- **Power-up check:** with the buzzer silent, run 2 blocks in each mode (about 0.25 s total) and read the wide discriminator band level and coherence. "Present" = every block ≥ 35 mV with coherence ≥ 0.7.
- **Decision (user's option 2):** 10 kHz if present and 10 dB above 7.8 kHz; 7.8 kHz if present and 10 dB above 10 kHz; otherwise keep the saved mode (blank flash = 7812.5 Hz). A strong tone leaks about −21 dB into the other mode's band; harmonics of either never fold onto the other.
- **Storage:** one 64-bit record (magic + mode + inverted mode) in the last flash sector (0x7C00), reserved at link time. Erased and written only when the mode changes.
- **Feedback:** 1 beep = 7812.5 Hz, 2 beeps = 10 kHz after the check; UART log line with both levels and the decision.
- **Timing:** chunk-based timing (heartbeat, chirp rate) follows the active mode.

## Builder's calls (not decided by the user)

- 2 blocks per mode, 35 mV level, 10 dB margin, coherence 0.7.
- Beep pattern and timing (80 ms on, 120 ms gap).
- Reflashing erases the saved mode.

## Verification still needed on hardware

- Power-up in a 7.8 kHz beam, a 10 kHz beam, and no beam; check the log line and the beeps.
- Power-cycle out of the beam after a 10 kHz detection: must stay at 10 kHz.
- Close range (saturated) power-up with each transmitter.
