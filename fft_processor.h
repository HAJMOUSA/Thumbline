/*
 * FFT Processor Module
 * 
 * This module provides FFT processing functionality with windowing
 * for real-time signal analysis and frequency domain processing.
 * 
 * Features:
 * - Hanning window preprocessing
 * - 512-point FFT using Cooley-Tukey algorithm
 * - Magnitude calculation and dB conversion
 * - Optimized for 40kHz sampling rate
 */

#ifndef FFT_PROCESSOR_H
#define FFT_PROCESSOR_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* FFT Configuration */
#define FFT_SIZE (512)
#define SAMPLING_RATE (40000)  // 40kHz sampling rate
#define TARGET_FREQ (10000)    // 10kHz target frequency
#define PI (3.14159265358979323846f)

/* ADC Configuration */
#define ADC_BITS (12)              // 12-bit ADC
#define ADC_MAX_VALUE (4095)       // 2^12 - 1
#define ADC_VREF (3.0f)            // VDDA = MCU rail, 3.0 V (IC2, VSET high)
#define ADC_LSB (ADC_VREF / ADC_MAX_VALUE)  // LSB value in volts
#define ADC_CENTER (ADC_MAX_VALUE / 2)      // Center point (2047.5 ≈ 2048)

/* FFT bin calculation: bin = (TARGET_FREQ * FFT_SIZE) / SAMPLING_RATE */
#define TARGET_BIN ((TARGET_FREQ * FFT_SIZE) / SAMPLING_RATE)  // Should be bin 128 for 10kHz

/* FFT Complex number structure */
typedef struct {
    float real;
    float imag;
} Complex;

/* FFT Result structure */
typedef struct {
    float magnitude_raw;       // Raw FFT magnitude (ADC counts)
    int16_t magnitude_rms_mV;  // RMS voltage magnitude (millivolts, scaled int16)
    float magnitude_dBV;       // Magnitude in dBV (referenced to 1V RMS)
    float magnitude_dBm;       // Magnitude in dBm (referenced to 1mW into 50Ω)
    uint16_t bin;
    uint16_t frequency;
} FFTResult;

/* Function Prototypes */

/**
 * @brief Initialize the FFT processor module
 * @note Must be called once before using any FFT functions
 */
void FFT_Init(void);

/**
 * @brief Process FFT analysis on ADC data and return 10kHz magnitude
 * @param adcData Pointer to ADC sample buffer (512 samples)
 * @param result Pointer to FFTResult structure to store results
 */
void FFT_ProcessBuffer(uint16_t* adcData, FFTResult* result);

/**
 * @brief Get the target frequency bin for analysis
 * @return Target bin number (should be 128 for 10kHz at 40kHz sampling)
 */
uint16_t FFT_GetTargetBin(void);

/**
 * @brief Convert frequency to FFT bin number
 * @param frequency Frequency in Hz
 * @return Corresponding FFT bin number
 */
uint16_t FFT_FrequencyToBin(uint16_t frequency);

/**
 * @brief Convert FFT bin number to frequency
 * @param bin FFT bin number
 * @return Corresponding frequency in Hz
 */
uint16_t FFT_BinToFrequency(uint16_t bin);

/**
 * @brief Enable or disable FFT processing
 * @param enable true to enable, false to disable
 */
void FFT_SetEnabled(bool enable);

/**
 * @brief Check if FFT processing is enabled
 * @return true if enabled, false if disabled
 */
bool FFT_IsEnabled(void);

#ifdef __cplusplus
}
#endif

#endif /* FFT_PROCESSOR_H */
