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

/* Narrowband accumulators (windowed), per signal */
static int64_t sI[SA_NSIG], sQ[SA_NSIG];

/* Raw code extremes per signal, for clip detection */
static uint16_t sMin[SA_NSIG], sMax[SA_NSIG];

/* Discriminator state (unwindowed hi0+hi1, per SA_SUB sub-block) */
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
    for (uint32_t s = 0; s < SA_NSIG; s++) {
        sI[s] = 0;
        sQ[s] = 0;
        sMin[s] = 0xFFFFU;
        sMax[s] = 0U;
    }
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
    for (uint32_t s = 0; s < SA_NSIG; s++) {
        float fi = (float)sI[s];
        float fq = (float)sQ[s];
        float peak = 2.0f * sqrtf(fi * fi + fq * fq) / (float)sHannSum;
        out->rms_mV[s] = peak * lsb_mV * invSqrt2;
        out->minRaw[s] = sMin[s];
        out->maxRaw[s] = sMax[s];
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

/* Track raw extremes of the four samples p[0], p[2], p[4], p[6] */
static inline void minMax4(uint32_t s, const uint16_t *p) {
    uint16_t lo = sMin[s], hi = sMax[s];
    for (uint32_t k = 0; k < 8U; k += 2U) {
        uint16_t v = p[k];
        if (v < lo) lo = v;
        if (v > hi) hi = v;
    }
    sMin[s] = lo;
    sMax[s] = hi;
}

/* Mix four consecutive samples p[0], p[2], p[4], p[6] of one signal.
 * Reference 1, -j, -1, +j: I += x0 - x2, Q += x3 - x1.
 * |w*x| <= 32767*2048, so each difference fits in int32. */
static inline void mix4(uint32_t s, const uint16_t *p,
                        int32_t w0, int32_t w1, int32_t w2, int32_t w3) {
    int32_t x0 = (int32_t)p[0] - ADC_MID;
    int32_t x1 = (int32_t)p[2] - ADC_MID;
    int32_t x2 = (int32_t)p[4] - ADC_MID;
    int32_t x3 = (int32_t)p[6] - ADC_MID;
    sI[s] += (int64_t)(w0 * x0 - w2 * x2);
    sQ[s] += (int64_t)(w3 * x3 - w1 * x1);
}

bool SignalAnalyzer_ProcessChunk(const uint16_t *adc0, const uint16_t *adc1,
                                 float fs_Hz, SignalResult *out) {
    uint32_t n = sChunk * SA_CHUNK;

    for (uint32_t i = 0; i < SA_CHUNK; i += 4U, n += 4U) {
        const uint16_t *a = &adc0[2U * i];      /* a[2k] = hi0, a[2k+1] = lo0 */
        const uint16_t *b = &adc1[2U * i];      /* b[2k] = hi1, b[2k+1] = lo1 */

        int32_t w0 = hann(n);
        int32_t w1 = hann(n + 1U);
        int32_t w2 = hann(n + 2U);
        int32_t w3 = hann(n + 3U);

        mix4(SA_HI0, a,      w0, w1, w2, w3);
        mix4(SA_LO0, a + 1,  w0, w1, w2, w3);
        mix4(SA_HI1, b,      w0, w1, w2, w3);
        mix4(SA_LO1, b + 1,  w0, w1, w2, w3);

        minMax4(SA_HI0, a);
        minMax4(SA_LO0, a + 1);
        minMax4(SA_HI1, b);
        minMax4(SA_LO1, b + 1);

        /* Discriminator on the high-gain pair (phase survives clipping) */
        sSubI += ((int32_t)a[0] + b[0]) - ((int32_t)a[4] + b[4]);
        sSubQ += ((int32_t)a[6] + b[6]) - ((int32_t)a[2] + b[2]);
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
    avg->sum = 0.0f;
    for (int i = 0; i < 16; i++) {
        avg->window[i] = 0.0f;
    }
}

float RunningAverage_AddSample(RunningAverage *avg, float sample) {
    if (avg == 0) return sample;
    uint8_t size = avg->size ? avg->size : 1;

    avg->window[avg->index] = sample;
    avg->index = (uint8_t)((avg->index + 1U) % size);
    if (avg->count < size) {
        avg->count++;
    }
    /* Re-sum the (at most 16) entries so float rounding can't accumulate */
    float sum = 0.0f;
    for (uint8_t i = 0; i < avg->count; i++) {
        sum += avg->window[i];
    }
    avg->sum = sum;
    return sum / (float)avg->count;
}
