/*
 * Signal Analyzer Module
 * 
 * This module provides multiple methods for 10kHz signal detection and analysis:
 * 1. FFT (existing) - Full spectrum analysis with floating-point math
 * 2. Goertzel Algorithm - Single frequency detection with integer math
 * 3. Quadrature Detection - Ultra-fast detection using 4-samples-per-cycle optimization
 * 
 * All methods process the same 10kHz target frequency at 40kHz sampling rate.
 */

#ifndef SIGNAL_ANALYZER_H
#define SIGNAL_ANALYZER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Configuration Constants */
#define SAMPLING_RATE_HZ (40000)
#define TARGET_FREQUENCY_HZ (10000)
#define SAMPLES_PER_CYCLE (SAMPLING_RATE_HZ / TARGET_FREQUENCY_HZ)  // 4 samples per cycle
#define ADC_BUFFER_SIZE (512)
#define QUAD_BLOCKS_PER_BUFFER (ADC_BUFFER_SIZE / SAMPLES_PER_CYCLE)  // 128 blocks

/* Analysis Method Selection */
typedef enum {
    ANALYSIS_FFT = 0,
    ANALYSIS_GOERTZEL = 1,
    ANALYSIS_QUADRATURE = 2
} AnalysisMethod;

/* Common Result Structure */
typedef struct {
    uint64_t magnitude_squared;    // Raw magnitude squared (integer, wide to avoid overflow)
    int16_t magnitude_rms_mV;      // RMS voltage in millivolts (scaled int16)
    float magnitude_dbv;           // dBV (if conversion enabled)
    uint32_t processing_cycles;    // CPU cycles used for processing
    AnalysisMethod method_used;    // Which method generated this result
} SignalResult;

/* Simple running average with configurable window (up to 16 samples) */
typedef struct {
    int16_t window[16];
    uint8_t index;
    uint8_t count;
    uint8_t size;
    int32_t sum;
} RunningAverage;


/* Goertzel Filter Structure */
typedef struct {
    int32_t q1, q2;              // State variables
    int32_t coeff;               // Precomputed coefficient
    uint64_t magnitude_sq;       // Result magnitude squared (wide to avoid overflow)
    uint16_t sample_count;       // Current sample count
    bool ready;                  // Result ready flag
} GoertzelFilter;

/* Quadrature Detector Structure */
typedef struct {
    int64_t real_acc;            // Real accumulator (64-bit for overflow protection)
    int64_t imag_acc;            // Imaginary accumulator
    uint16_t samples[4];         // Current 4-sample window
    uint16_t index;              // Sample index (0-3)
    uint32_t block_count;        // Number of 4-sample blocks processed
    uint64_t magnitude_sq;       // Result magnitude squared
    bool ready;                  // Result ready flag
} QuadratureDetector;

/* Function Prototypes */

/**
 * @brief Initialize the signal analyzer module
 * @note Must be called once before using any analyzer functions
 */
void SignalAnalyzer_Init(void);

/**
 * @brief Set the active analysis method
 * @param method Analysis method to use (FFT, Goertzel, or Quadrature)
 */
void SignalAnalyzer_SetMethod(AnalysisMethod method);

/**
 * @brief Get the current active analysis method
 * @return Current analysis method
 */
AnalysisMethod SignalAnalyzer_GetMethod(void);

/**
 * @brief Process ADC buffer using all three methods for comparison
 * @param adcData Pointer to ADC sample buffer (512 samples)
 * @param fft_result Pointer to store FFT result
 * @param goertzel_result Pointer to store Goertzel result
 * @param quad_result Pointer to store Quadrature result
 */
void SignalAnalyzer_CompareAll(uint16_t* adcData, 
                               SignalResult* fft_result,
                               SignalResult* goertzel_result, 
                               SignalResult* quad_result);

/**
 * @brief Process ADC buffer using specified method
 * @param adcData Pointer to ADC sample buffer (512 samples)
 * @param method Analysis method to use
 * @param result Pointer to store analysis result
 */
void SignalAnalyzer_ProcessBuffer(uint16_t* adcData, AnalysisMethod method, SignalResult* result);

/* Goertzel Algorithm Functions */

/**
 * @brief Initialize Goertzel filter for 10kHz detection
 * @param filter Pointer to GoertzelFilter structure
 */
void Goertzel_Init(GoertzelFilter* filter);

/**
 * @brief Process single sample with Goertzel algorithm
 * @param filter Pointer to GoertzelFilter structure
 * @param sample ADC sample value
 */
void Goertzel_ProcessSample(GoertzelFilter* filter, uint16_t sample);

/**
 * @brief Process entire buffer with Goertzel algorithm
 * @param filter Pointer to GoertzelFilter structure
 * @param adcData Pointer to ADC sample buffer
 * @param num_samples Number of samples to process
 */
void Goertzel_ProcessBuffer(GoertzelFilter* filter, uint16_t* adcData, uint16_t num_samples);

/**
 * @brief Get magnitude squared result from Goertzel filter
 * @param filter Pointer to GoertzelFilter structure
 * @return Magnitude squared result
 */
uint64_t Goertzel_GetMagnitudeSquared(GoertzelFilter* filter);

/**
 * @brief Reset Goertzel filter for next analysis
 * @param filter Pointer to GoertzelFilter structure
 */
void Goertzel_Reset(GoertzelFilter* filter);

/* Quadrature Detection Functions */

/**
 * @brief Initialize quadrature detector
 * @param detector Pointer to QuadratureDetector structure
 */
void Quadrature_Init(QuadratureDetector* detector);

/**
 * @brief Process single sample with quadrature detection
 * @param detector Pointer to QuadratureDetector structure
 * @param sample ADC sample value
 */
void Quadrature_ProcessSample(QuadratureDetector* detector, uint16_t sample);

/**
 * @brief Process entire buffer with quadrature detection
 * @param detector Pointer to QuadratureDetector structure
 * @param adcData Pointer to ADC sample buffer
 * @param num_samples Number of samples to process
 */
void Quadrature_ProcessBuffer(QuadratureDetector* detector, uint16_t* adcData, uint16_t num_samples);

/**
 * @brief Get magnitude squared result from quadrature detector
 * @param detector Pointer to QuadratureDetector structure
 * @return Magnitude squared result
 */
uint64_t Quadrature_GetMagnitudeSquared(QuadratureDetector* detector);

/**
 * @brief Reset quadrature detector for next analysis
 * @param detector Pointer to QuadratureDetector structure
 */
void Quadrature_Reset(QuadratureDetector* detector);

/**
 * @brief Initialize 5-sample running average
 */
void RunningAverage_Init(RunningAverage* avg, uint8_t window_size);

/**
 * @brief Add a sample to the 5-sample running average
 * @return Updated average
 */
int16_t RunningAverage_AddSample(RunningAverage* avg, int16_t sample);

/* Utility Functions */

/**
 * @brief Convert magnitude squared to RMS voltage
 * @param magnitude_sq Magnitude squared value
 * @param method Analysis method used (for proper scaling)
 * @return RMS voltage in volts
 */
float SignalAnalyzer_ConvertToRMSVolts(uint64_t magnitude_sq, AnalysisMethod method);

/**
 * @brief Convert RMS voltage to dBV
 * @param rms_volts RMS voltage in volts
 * @return Magnitude in dBV
 */
float SignalAnalyzer_ConvertToDBV(float rms_volts);

/**
 * @brief Get method name as string
 * @param method Analysis method
 * @return Method name string
 */
const char* SignalAnalyzer_GetMethodName(AnalysisMethod method);

#ifdef __cplusplus
}
#endif

#endif /* SIGNAL_ANALYZER_H */
