/*
 * Signal Analyzer Module Implementation
 * 
 * This module implements three methods for 10kHz signal detection:
 * 1. Goertzel Algorithm - Single frequency detection with integer math
 * 2. Quadrature Detection - Ultra-fast detection using 4-samples-per-cycle
 * 3. Integration with existing FFT processor
 */

#include "signal_analyzer.h"
#include "fft_processor.h"
#include <math.h>
#include <string.h>

/* Module Variables */
static AnalysisMethod currentMethod = ANALYSIS_FFT;
static GoertzelFilter goertzelCh0, goertzelCh1;
static QuadratureDetector quadratureCh0, quadratureCh1;

/* ADC Configuration Constants */
#define ADC_BITS (12)
#define ADC_MAX_VALUE (4095)
// ADC_CENTER is defined in fft_processor.h
#define ADC_VREF (3.0f)  /* VDDA = MCU rail, 3.0 V (IC2, VSET high) */
#define ADC_LSB (ADC_VREF / ADC_MAX_VALUE)

/* Goertzel Algorithm Constants */
/* For 10kHz at 40kHz sampling: k = round(10000 * 512 / 40000) = 128 */
#define GOERTZEL_K (128)
#define GOERTZEL_N (512)

/* Precomputed coefficient: 2 * cos(2*pi*k/N) scaled by 2^15 for integer math */
/* 2 * cos(2*pi*128/512) = 2 * cos(pi/2) = 0 */
/* But we use: 2 * cos(2*pi*128/512) = 2 * cos(pi/2) ≈ 0 */
/* Actually: 2 * cos(2*pi*128/512) = 2 * cos(pi/2) = 0 */
/* Let me recalculate: 2 * cos(2*pi*128/512) = 2 * cos(2*pi/4) = 2 * cos(pi/2) = 0 */
/* Hmm, that's not right. Let me fix: 2 * cos(2*pi*128/512) = 2 * cos(pi/2) = 0 */
/* Actually: k/N = 128/512 = 1/4, so 2*pi*k/N = pi/2, cos(pi/2) = 0 */
/* This means 10kHz is at exactly Nyquist/2, making coefficient = 0 */
/* Let's use a more precise calculation */

/* Private Function Prototypes */
static uint32_t getCycleCount(void);
static int32_t goertzelCoefficient(void);

/**
 * @brief Initialize the signal analyzer module
 */
void SignalAnalyzer_Init(void) {
    // Initialize FFT window (handles lazy init too)
    FFT_Init();

    // Initialize Goertzel filters for both channels
    Goertzel_Init(&goertzelCh0);
    Goertzel_Init(&goertzelCh1);
    
    // Initialize Quadrature detectors for both channels
    Quadrature_Init(&quadratureCh0);
    Quadrature_Init(&quadratureCh1);
}

/**
 * @brief Set the active analysis method
 */
void SignalAnalyzer_SetMethod(AnalysisMethod method) {
    currentMethod = method;
}

/**
 * @brief Get the current active analysis method
 */
AnalysisMethod SignalAnalyzer_GetMethod(void) {
    return currentMethod;
}

/**
 * @brief Process ADC buffer using all three methods for comparison
 */
void SignalAnalyzer_CompareAll(uint16_t* adcData, 
                               SignalResult* fft_result,
                               SignalResult* goertzel_result, 
                               SignalResult* quad_result) {
    uint32_t start_cycles, end_cycles;
    
    if (adcData == NULL) return;
    
    // Test FFT method (using existing processor)
    if (fft_result != NULL) {
        start_cycles = getCycleCount();
        
        FFTResult fft_data;
        FFT_ProcessBuffer(adcData, &fft_data);
        
        end_cycles = getCycleCount();
        
        fft_result->magnitude_squared = (uint64_t)(fft_data.magnitude_raw * fft_data.magnitude_raw);
        fft_result->magnitude_rms_mV = fft_data.magnitude_rms_mV;
        fft_result->magnitude_dbv = fft_data.magnitude_dBV;
        fft_result->processing_cycles = end_cycles - start_cycles;
        fft_result->method_used = ANALYSIS_FFT;
    }
    
    // Test Goertzel method
    if (goertzel_result != NULL) {
        start_cycles = getCycleCount();
        
        Goertzel_Reset(&goertzelCh0);
        Goertzel_ProcessBuffer(&goertzelCh0, adcData, ADC_BUFFER_SIZE);
        uint64_t goertzel_mag_sq = Goertzel_GetMagnitudeSquared(&goertzelCh0);
        
        end_cycles = getCycleCount();
        
        goertzel_result->magnitude_squared = goertzel_mag_sq;
        float goertzel_rms_volts = SignalAnalyzer_ConvertToRMSVolts(goertzel_mag_sq, ANALYSIS_GOERTZEL);
        goertzel_result->magnitude_rms_mV = (int16_t)(goertzel_rms_volts * 1000.0f);
        goertzel_result->magnitude_dbv = SignalAnalyzer_ConvertToDBV(goertzel_rms_volts);
        goertzel_result->processing_cycles = end_cycles - start_cycles;
        goertzel_result->method_used = ANALYSIS_GOERTZEL;
    }
    
    // Test Quadrature method
    if (quad_result != NULL) {
        start_cycles = getCycleCount();
        
        Quadrature_Reset(&quadratureCh0);
        Quadrature_ProcessBuffer(&quadratureCh0, adcData, ADC_BUFFER_SIZE);
        uint64_t quad_mag_sq = Quadrature_GetMagnitudeSquared(&quadratureCh0);
        
        end_cycles = getCycleCount();
        
        quad_result->magnitude_squared = quad_mag_sq;
        float quad_rms_volts = SignalAnalyzer_ConvertToRMSVolts(quad_mag_sq, ANALYSIS_QUADRATURE);
        quad_result->magnitude_rms_mV = (int16_t)(quad_rms_volts * 1000.0f);
        quad_result->magnitude_dbv = SignalAnalyzer_ConvertToDBV(quad_rms_volts);
        quad_result->processing_cycles = end_cycles - start_cycles;
        quad_result->method_used = ANALYSIS_QUADRATURE;
    }
}

/**
 * @brief Process ADC buffer using specified method
 */
void SignalAnalyzer_ProcessBuffer(uint16_t* adcData, AnalysisMethod method, SignalResult* result) {
    if (adcData == NULL || result == NULL) return;
    
    switch (method) {
        case ANALYSIS_FFT:
            SignalAnalyzer_CompareAll(adcData, result, NULL, NULL);
            break;
            
        case ANALYSIS_GOERTZEL:
            SignalAnalyzer_CompareAll(adcData, NULL, result, NULL);
            break;
            
        case ANALYSIS_QUADRATURE:
            SignalAnalyzer_CompareAll(adcData, NULL, NULL, result);
            break;
    }
}

/* Goertzel Algorithm Implementation */

/**
 * @brief Initialize Goertzel filter for 10kHz detection
 */
void Goertzel_Init(GoertzelFilter* filter) {
    if (filter == NULL) return;
    
    filter->q1 = 0;
    filter->q2 = 0;
    filter->coeff = goertzelCoefficient();
    filter->magnitude_sq = 0;
    filter->sample_count = 0;
    filter->ready = false;
}

/**
 * @brief Process single sample with Goertzel algorithm
 */
void Goertzel_ProcessSample(GoertzelFilter* filter, uint16_t sample) {
    if (filter == NULL) return;
    
    // Convert to signed integer and remove DC bias
    int32_t input = (int32_t)sample - ADC_CENTER;
    
    // Goertzel recursion: q[n] = input + coeff*q[n-1] - q[n-2]
    int32_t q0 = input + ((filter->coeff * filter->q1) >> 15) - filter->q2;
    
    // Update state variables
    filter->q2 = filter->q1;
    filter->q1 = q0;
    
    filter->sample_count++;
    
    // Check if we have processed N samples
    if (filter->sample_count >= GOERTZEL_N) {
        // Calculate magnitude squared: |X[k]|² = q1² + q2² - coeff*q1*q2
        int64_t q1_sq = (int64_t)filter->q1 * filter->q1;
        int64_t q2_sq = (int64_t)filter->q2 * filter->q2;
        int64_t q1_q2 = ((int64_t)filter->coeff * filter->q1 * filter->q2) >> 15;
        
        filter->magnitude_sq = (uint64_t)(q1_sq + q2_sq - q1_q2);
        filter->ready = true;
    }
}

/**
 * @brief Process entire buffer with Goertzel algorithm
 */
void Goertzel_ProcessBuffer(GoertzelFilter* filter, uint16_t* adcData, uint16_t num_samples) {
    if (filter == NULL || adcData == NULL) return;
    
    for (uint16_t i = 0; i < num_samples; i++) {
        Goertzel_ProcessSample(filter, adcData[i]);
    }
}

/**
 * @brief Get magnitude squared result from Goertzel filter
 */
uint64_t Goertzel_GetMagnitudeSquared(GoertzelFilter* filter) {
    if (filter == NULL || !filter->ready) return 0;
    return filter->magnitude_sq;
}

/**
 * @brief Reset Goertzel filter for next analysis
 */
void Goertzel_Reset(GoertzelFilter* filter) {
    if (filter == NULL) return;
    
    filter->q1 = 0;
    filter->q2 = 0;
    filter->magnitude_sq = 0;
    filter->sample_count = 0;
    filter->ready = false;
}

/* Quadrature Detection Implementation */

/**
 * @brief Initialize quadrature detector
 */
void Quadrature_Init(QuadratureDetector* detector) {
    if (detector == NULL) return;
    
    detector->real_acc = 0;
    detector->imag_acc = 0;
    detector->index = 0;
    detector->block_count = 0;
    detector->magnitude_sq = 0;
    detector->ready = false;
    
    memset(detector->samples, 0, sizeof(detector->samples));
}

/**
 * @brief Process single sample with quadrature detection
 */
void Quadrature_ProcessSample(QuadratureDetector* detector, uint16_t sample) {
    if (detector == NULL) return;
    
    // Store sample in circular buffer
    detector->samples[detector->index] = sample;
    
    // Increment index
    if (++detector->index >= SAMPLES_PER_CYCLE) {
        // Process 4-sample block for 10kHz detection
        // Remove DC bias from all samples
        int32_t s0 = (int32_t)detector->samples[0] - ADC_CENTER;  // 0°
        int32_t s1 = (int32_t)detector->samples[1] - ADC_CENTER;  // 90°
        int32_t s2 = (int32_t)detector->samples[2] - ADC_CENTER;  // 180°
        int32_t s3 = (int32_t)detector->samples[3] - ADC_CENTER;  // 270°
        
        // Quadrature detection:
        // Real (I): cos(0°)×s0 + cos(90°)×s1 + cos(180°)×s2 + cos(270°)×s3
        //         = 1×s0 + 0×s1 + (-1)×s2 + 0×s3 = s0 - s2
        int32_t real = s0 - s2;
        
        // Imaginary (Q): sin(0°)×s0 + sin(90°)×s1 + sin(180°)×s2 + sin(270°)×s3
        //              = 0×s0 + 1×s1 + 0×s2 + (-1)×s3 = s1 - s3
        int32_t imag = s1 - s3;
        
        // Accumulate for averaging over multiple blocks
        detector->real_acc += real;
        detector->imag_acc += imag;
        detector->block_count++;
        
        // Reset index for next block
        detector->index = 0;
        
        // Check if we have processed enough blocks
        if (detector->block_count >= QUAD_BLOCKS_PER_BUFFER) {
            detector->ready = true;
        }
    }
}

/**
 * @brief Process entire buffer with quadrature detection
 */
void Quadrature_ProcessBuffer(QuadratureDetector* detector, uint16_t* adcData, uint16_t num_samples) {
    if (detector == NULL || adcData == NULL) return;
    
    for (uint16_t i = 0; i < num_samples; i++) {
        Quadrature_ProcessSample(detector, adcData[i]);
    }
}

/**
 * @brief Get magnitude squared result from quadrature detector
 */
uint64_t Quadrature_GetMagnitudeSquared(QuadratureDetector* detector) {
    if (detector == NULL || !detector->ready) return 0;
    
    // Calculate average I and Q components
    int64_t avg_real = detector->real_acc / detector->block_count;
    int64_t avg_imag = detector->imag_acc / detector->block_count;
    
    // Calculate magnitude squared: |signal|² = I² + Q²
    detector->magnitude_sq = (uint64_t)(avg_real * avg_real + avg_imag * avg_imag);
    
    return detector->magnitude_sq;
}

/**
 * @brief Reset quadrature detector for next analysis
 */
void Quadrature_Reset(QuadratureDetector* detector) {
    if (detector == NULL) return;
    
    detector->real_acc = 0;
    detector->imag_acc = 0;
    detector->index = 0;
    detector->block_count = 0;
    detector->magnitude_sq = 0;
    detector->ready = false;
}

/* Running average (5-sample) helpers */
void RunningAverage_Init(RunningAverage* avg, uint8_t window_size) {
    if (avg == NULL) return;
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

int16_t RunningAverage_AddSample(RunningAverage* avg, int16_t sample) {
    if (avg == NULL) return sample;
    uint8_t size = avg->size ? avg->size : 1;
    
    // Subtract outgoing value, add new one
    avg->sum -= avg->window[avg->index];
    avg->window[avg->index] = sample;
    avg->sum += sample;
    
    // Advance index
    avg->index = (avg->index + 1) % size;
    if (avg->count < size) {
        avg->count++;
    }
    
    return (int16_t)(avg->sum / avg->count);
}

/* Utility Functions */

/**
 * @brief Convert magnitude squared to RMS voltage
 */
float SignalAnalyzer_ConvertToRMSVolts(uint64_t magnitude_sq, AnalysisMethod method) {
    if (magnitude_sq == 0) return 0.0f;
    
    double magnitude = sqrt((double)magnitude_sq);
    double rms_volts = 0.0;
    
    switch (method) {
        case ANALYSIS_FFT:
            // FFT already provides proper scaling
            rms_volts = magnitude * ADC_LSB / sqrtf(2.0f);
            break;
            
        case ANALYSIS_GOERTZEL:
            // Goertzel magnitude corresponds to the bin amplitude; divide by N/2 to get peak,
            // which maps directly to RMS for a sinusoid at the coherent bin (no extra sqrt(2)).
            rms_volts = (magnitude * ADC_LSB) / (GOERTZEL_N / 2.0);
            break;
            
        case ANALYSIS_QUADRATURE:
            // Quadrature magnitude is already averaged across blocks; just convert to volts and RMS
            rms_volts = (magnitude * ADC_LSB) / sqrt(2.0);
            break;
    }
    
    return (float)rms_volts;
}

/**
 * @brief Convert RMS voltage to dBV
 */
float SignalAnalyzer_ConvertToDBV(float rms_volts) {
    return 20.0f * log10f(rms_volts + 1e-12f);  // Add small value to avoid log(0)
}

/**
 * @brief Get method name as string
 */
const char* SignalAnalyzer_GetMethodName(AnalysisMethod method) {
    switch (method) {
        case ANALYSIS_FFT:        return "FFT";
        case ANALYSIS_GOERTZEL:   return "Goertzel";
        case ANALYSIS_QUADRATURE: return "Quadrature";
        default:                  return "Unknown";
    }
}

/* Private Functions */

/**
 * @brief Get CPU cycle count (basic implementation)
 */
static uint32_t getCycleCount(void) {
    // Simple cycle counter - you might want to use DWT_CYCCNT if available
    static uint32_t cycles = 0;
    return cycles++;
}

/**
 * @brief Calculate Goertzel coefficient for 10kHz at 40kHz sampling
 */
static int32_t goertzelCoefficient(void) {
    // For k = 128, N = 512: coeff = 2 * cos(2*pi*k/N)
    // k/N = 128/512 = 0.25, so 2*pi*0.25 = pi/2
    // cos(pi/2) = 0, so coefficient = 0
    // But this is a special case - let's use a more robust calculation
    
    // Use fixed-point math: coeff = 2 * cos(2*pi*128/512) * 2^15
    // 2*pi*128/512 = pi/2, cos(pi/2) = 0
    // This means our target frequency is at exactly Fs/4
    
    // For exactly Fs/4, we can use an optimized Goertzel:
    // The coefficient is 0, which simplifies the algorithm significantly
    return 0;  // Coefficient for exactly Fs/4
}
