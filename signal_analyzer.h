/*
 * Signal Analyzer - narrowband I/Q (lock-in) detector at fs/4
 *
 * The sample rate is set so the source tone sits at exactly fs/4
 * (fs = 31.25 kHz -> 7812.5 Hz). At fs/4 the reference e^{-j*pi*n/2} is just
 * 1, -j, -1, +j, so mixing needs no multiplies: I = x0 - x2, Q = x3 - x1.
 *
 * Each measurement block is SA_BLOCK gapless samples per channel, fed in
 * SA_CHUNK pieces as DMA completes. Per block it reports:
 *  - Per-channel tone RMS, Hann-windowed (noise bandwidth 1.5 * fs/SA_BLOCK
 *    = 23 Hz, first sidelobe -31 dB, DC rejected exactly).
 *  - Tone frequency error vs. fs/4 from a phase discriminator on unwindowed
 *    64-sample sub-blocks of ch0+ch1 (range +-fs/128 = +-244 Hz), plus a
 *    coherence figure (1 = clean tone, near 0 = noise) to gate tracking.
 */

#ifndef SIGNAL_ANALYZER_H
#define SIGNAL_ANALYZER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Block geometry */
#define SA_CHUNK            (512U)                  /* samples per DMA chunk */
#define SA_BLOCK            (2048U)                 /* samples per measurement */
#define SA_CHUNKS_PER_BLOCK (SA_BLOCK / SA_CHUNK)
#define SA_SUB              (64U)                   /* discriminator sub-block */

/* ADC: 12-bit, reference = VDDA = 3.0 V MCU rail (IC2, VSET high) */
#define ADC_VREF_V          (3.0f)
#define ADC_FULL_SCALE      (4095.0f)
#define ADC_MID             (2048)

typedef struct {
    float rms_mV[2];      /* tone RMS at each ADC pin, mV */
    float wideRms_mV;     /* ch0+ch1 tone RMS in the +-488 Hz discriminator band */
    float freqError_Hz;   /* tone frequency minus fs/4 (meaningful when coherent) */
    float coherence;      /* 0..1 */
} SignalResult;

/* Simple running average with configurable window (up to 16 samples) */
typedef struct {
    int16_t window[16];
    uint8_t index;
    uint8_t count;
    uint8_t size;
    int32_t sum;
} RunningAverage;

/** Build the Hann table and clear state. Call once before processing. */
void SignalAnalyzer_Init(void);

/** Drop the partial block, e.g. after a sample gap or a sample-rate change. */
void SignalAnalyzer_Restart(void);

/**
 * Feed one gapless chunk (SA_CHUNK samples) of both channels.
 * @param fs_Hz  current sample rate, used to scale the frequency error
 * @return true when this chunk completed a block and *out holds its result
 */
bool SignalAnalyzer_ProcessChunk(const uint16_t *ch0, const uint16_t *ch1,
                                 float fs_Hz, SignalResult *out);

void RunningAverage_Init(RunningAverage *avg, uint8_t window_size);
int16_t RunningAverage_AddSample(RunningAverage *avg, int16_t sample);

#ifdef __cplusplus
}
#endif

#endif /* SIGNAL_ANALYZER_H */
