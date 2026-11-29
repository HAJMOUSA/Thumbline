/*
 * Signal Analyzer - narrowband I/Q (lock-in) detector at fs/4
 * See signal_analyzer.h for the design summary.
 */

#include "signal_analyzer.h"
#include <math.h>

#define TWO_PI      (6.2831853f)
#define HANN_HALF   (SA_BLOCK / 2U)

/* Periodic Hann, Q15, symmetric: w[n] = w[SA_BLOCK - n], so store 0..N/2 */
static uint16_t sHann[HANN_HALF + 1U];
static int32_t  sHannSum;               /* sum of w[n] over the whole block */

/* Narrowband accumulators (windowed), per channel */
static int64_t sI[2], sQ[2];

/* Discriminator state (unwindowed ch0+ch1, per SA_SUB sub-block) */
static int32_t sSubI, sSubQ;
static int32_t sPrevI, sPrevQ;
static bool    sHavePrev;
static int64_t sDi, sDq;                /* sum of Z[j] * conj(Z[j-1]) */
static int64_t sE;                      /* sum of |Z[j]|^2 */

static uint32_t sChunk;                 /* chunk index within the block */

static inline int32_t hann(uint32_t n) {
    return sHann[(n <= HANN_HALF) ? n : (SA_BLOCK - n)];
}

void SignalAnalyzer_Init(void) {
    for (uint32_t n = 0; n <= HANN_HALF; n++) {
        float w = 0.5f * (1.0f - cosf(TWO_PI * (float)n / (float)SA_BLOCK));
        sHann[n] = (uint16_t)(w * 32767.0f + 0.5f);
    }
    sHannSum = 0;
    for (uint32_t n = 0; n < SA_BLOCK; n++) {
        sHannSum += hann(n);
    }
    SignalAnalyzer_Restart();
}

void SignalAnalyzer_Restart(void) {
    sI[0] = sI[1] = 0;
    sQ[0] = sQ[1] = 0;
    sSubI = sSubQ = 0;
    sPrevI = sPrevQ = 0;
    sHavePrev = false;
    sDi = sDq = 0;
    sE = 0;
    sChunk = 0;
}

static void subBlockDone(void) {
    if (sHavePrev) {
        sDi += (int64_t)sSubI * sPrevI + (int64_t)sSubQ * sPrevQ;
        sDq += (int64_t)sSubQ * sPrevI - (int64_t)sSubI * sPrevQ;
    }
    sE += (int64_t)sSubI * sSubI + (int64_t)sSubQ * sSubQ;
    sPrevI = sSubI;
    sPrevQ = sSubQ;
    sHavePrev = true;
    sSubI = 0;
    sSubQ = 0;
}

static void finishBlock(float fs_Hz, SignalResult *out) {
    const float lsb_mV = ADC_VREF_V * 1000.0f / ADC_FULL_SCALE;
    const float invSqrt2 = 0.70710678f;

    /* Windowed DFT of A*cos(): |X| = (A/2) * sum(w)  ->  A = 2|X| / sum(w) */
    for (int ch = 0; ch < 2; ch++) {
        float fi = (float)sI[ch];
        float fq = (float)sQ[ch];
        float peak = 2.0f * sqrtf(fi * fi + fq * fq) / (float)sHannSum;
        out->rms_mV[ch] = peak * lsb_mV * invSqrt2;
    }

    /* Unwindowed SA_SUB-sample DFT of A*cos(): |Z| = A * SA_SUB / 2 */
    const float subCount = (float)(SA_BLOCK / SA_SUB);
    float meanZ = sqrtf((float)sE / subCount);
    out->wideRms_mV = (2.0f * meanZ / (float)SA_SUB) * lsb_mV * invSqrt2;

    /* Phase advance per sub-block = 2*pi*df*SA_SUB/fs */
    float di = (float)sDi;
    float dq = (float)sDq;
    out->freqError_Hz = atan2f(dq, di) * fs_Hz / (TWO_PI * (float)SA_SUB);

    /* |sum Z[j]conj(Z[j-1])| over (subCount-1) pairs vs. mean |Z|^2 */
    float pairEnergy = (float)sE * (subCount - 1.0f) / subCount;
    out->coherence = (pairEnergy > 0.0f) ? sqrtf(di * di + dq * dq) / pairEnergy : 0.0f;
}

bool SignalAnalyzer_ProcessChunk(const uint16_t *ch0, const uint16_t *ch1,
                                 float fs_Hz, SignalResult *out) {
    uint32_t n = sChunk * SA_CHUNK;

    for (uint32_t i = 0; i < SA_CHUNK; i += 4U, n += 4U) {
        int32_t a0 = (int32_t)ch0[i]      - ADC_MID;
        int32_t a1 = (int32_t)ch0[i + 1U] - ADC_MID;
        int32_t a2 = (int32_t)ch0[i + 2U] - ADC_MID;
        int32_t a3 = (int32_t)ch0[i + 3U] - ADC_MID;
        int32_t b0 = (int32_t)ch1[i]      - ADC_MID;
        int32_t b1 = (int32_t)ch1[i + 1U] - ADC_MID;
        int32_t b2 = (int32_t)ch1[i + 2U] - ADC_MID;
        int32_t b3 = (int32_t)ch1[i + 3U] - ADC_MID;

        int32_t w0 = hann(n);
        int32_t w1 = hann(n + 1U);
        int32_t w2 = hann(n + 2U);
        int32_t w3 = hann(n + 3U);

        /* Reference 1, -j, -1, +j: I += x0 - x2, Q += x3 - x1.
         * |w*x| <= 32767*2048, so each difference fits in int32. */
        sI[0] += (int64_t)(w0 * a0 - w2 * a2);
        sQ[0] += (int64_t)(w3 * a3 - w1 * a1);
        sI[1] += (int64_t)(w0 * b0 - w2 * b2);
        sQ[1] += (int64_t)(w3 * b3 - w1 * b1);

        sSubI += (a0 + b0) - (a2 + b2);
        sSubQ += (a3 + b3) - (a1 + b1);
        if (((i + 4U) % SA_SUB) == 0U) {
            subBlockDone();
        }
    }

    if (++sChunk < SA_CHUNKS_PER_BLOCK) {
        return false;
    }
    finishBlock(fs_Hz, out);
    SignalAnalyzer_Restart();
    return true;
}

/* Running average helpers */
void RunningAverage_Init(RunningAverage *avg, uint8_t window_size) {
    if (avg == 0) return;
    if (window_size == 0) window_size = 1;
    if (window_size > 16) window_size = 16;
    avg->size = window_size;
    avg->index = 0;
    avg->count = 0;
    avg->sum = 0;
    for (int i = 0; i < 16; i++) {
        avg->window[i] = 0;
    }
}

int16_t RunningAverage_AddSample(RunningAverage *avg, int16_t sample) {
    if (avg == 0) return sample;
    uint8_t size = avg->size ? avg->size : 1;

    avg->sum -= avg->window[avg->index];
    avg->window[avg->index] = sample;
    avg->sum += sample;

    avg->index = (uint8_t)((avg->index + 1U) % size);
    if (avg->count < size) {
        avg->count++;
    }
    return (int16_t)(avg->sum / avg->count);
}
