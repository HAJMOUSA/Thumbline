/*
 * Signal Analyzer - narrowband I/Q (lock-in) detector at fs/4
 *
 * The sample rate is set so the source tone sits at exactly fs/4
 * (fs = 31.25 kHz -> 7812.5 Hz). At fs/4 the reference e^{-j*pi*n/2} is just
 * 1, -j, -1, +j, so mixing needs no multiplies: I = x0 - x2, Q = x3 - x1.
 *
 * Quad sampling: each ADC converts a two-step sequence per timer trigger,
 * MEM0 = stage-2 (high gain) output, MEM1 = stage-1 (low gain) tap. The FIFO
 * packs both results into one 32-bit word, so each DMA buffer holds
 * interleaved pairs: buf[2k] = high gain, buf[2k+1] = low gain.
 *
 * Each measurement block is SA_BLOCK gapless sample periods, fed in SA_CHUNK
 * pieces as DMA completes. Per block it reports, for all four signals:
 *  - Tone RMS, Hann-windowed (noise bandwidth 1.5 * fs/SA_BLOCK = 23 Hz,
 *    first sidelobe -31 dB, DC rejected exactly).
 *  - Raw min/max ADC codes, for clip detection.
 * plus the tone frequency error vs. fs/4 from a phase discriminator on
 * unwindowed 64-sample sub-blocks of the two high-gain channels (range
 * +-fs/128 = +-244 Hz), and a coherence figure (1 = clean tone) to gate
 * tracking.
 */

#ifndef SIGNAL_ANALYZER_H
#define SIGNAL_ANALYZER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Block geometry (in sample periods; each period gives one sample per signal) */
#define SA_CHUNK            (512U)                  /* sample periods per DMA chunk */
#define SA_BLOCK            (2048U)                 /* sample periods per measurement */
#define SA_CHUNKS_PER_BLOCK (SA_BLOCK / SA_CHUNK)
#define SA_SUB              (64U)                   /* discriminator sub-block */

/* Signal indices. CH0 = ADC0 (PA26 stage 2, PA24 stage 1),
 * CH1 = ADC1 (PA18 stage 2, PA22 stage 1). */
#define SA_NSIG             (4U)
#define SA_HI0              (0U)    /* stage 2, channel 0: ADC0 MEM0, PA26 */
#define SA_HI1              (1U)    /* stage 2, channel 1: ADC1 MEM0, PA18 */
#define SA_LO0              (2U)    /* stage 1, channel 0: ADC0 MEM1, PA24 */
#define SA_LO1              (3U)    /* stage 1, channel 1: ADC1 MEM1, PA22 */

/* ADC: 12-bit, reference = VDDA = 3.0 V MCU rail (IC2, VSET high) */
#define ADC_VREF_V          (3.0f)
#define ADC_FULL_SCALE      (4095.0f)
#define ADC_MID             (2048)

typedef struct {
    float    rms_mV[SA_NSIG];   /* tone RMS at each ADC pin, mV */
    uint16_t minRaw[SA_NSIG];   /* lowest raw ADC code in the block */
    uint16_t maxRaw[SA_NSIG];   /* highest raw ADC code in the block */
    float wideRms_mV;     /* hi0+hi1 tone RMS in the +-488 Hz discriminator band */
    float freqError_Hz;   /* tone frequency minus fs/4 (meaningful when coherent) */
    float coherence;      /* 0..1 */
} SignalResult;

/* Simple running average with configurable window (up to 16 samples) */
typedef struct {
    float   window[16];
    uint8_t index;
    uint8_t count;
    uint8_t size;
    float   sum;
} RunningAverage;

/** Build the Hann table and clear state. Call once before processing. */
void SignalAnalyzer_Init(void);

/** Drop the partial block, e.g. after a sample gap or a sample-rate change. */
void SignalAnalyzer_Restart(void);

/**
 * Feed one gapless chunk: SA_CHUNK interleaved (high, low) pairs from each ADC,
 * i.e. 2 * SA_CHUNK uint16 values per buffer.
 * @param fs_Hz  current sample rate, used to scale the frequency error
 * @return true when this chunk completed a block and *out holds its result
 */
bool SignalAnalyzer_ProcessChunk(const uint16_t *adc0, const uint16_t *adc1,
                                 float fs_Hz, SignalResult *out);

void RunningAverage_Init(RunningAverage *avg, uint8_t window_size);
float RunningAverage_AddSample(RunningAverage *avg, float sample);

#ifdef __cplusplus
}
#endif

#endif /* SIGNAL_ANALYZER_H */
