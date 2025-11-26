/*
 * FFT Processor Module Implementation
 * 
 * This module implements FFT processing functionality with windowing
 * for real-time signal analysis and frequency domain processing.
 */

#include "fft_processor.h"
#include <math.h>
#include <stddef.h>

/* Module Variables */
static Complex fftBuffer[FFT_SIZE];
static float windowedSignal[FFT_SIZE];
static float hanningWindow[FFT_SIZE];
static bool fftEnabled = true;
static bool windowInitialized = false;

/* Private Function Prototypes */
static void initializeHanningWindow(void);
static void applyWindow(uint16_t* input, float* output);
static void bitReverse(Complex* data, int n);
static void fft(Complex* data, int n);
static float calculateMagnitude(Complex c);
static float convertToRMSVolts(float fftMagnitude);
static float convertToDBV(float rmsVolts);
static float convertToDBM(float rmsVolts, float impedance);

/**
 * @brief Initialize the FFT processor module
 */
void FFT_Init(void) {
    initializeHanningWindow();
    windowInitialized = true;
}

/**
 * @brief Process FFT analysis on ADC data and return target frequency magnitude
 */
void FFT_ProcessBuffer(uint16_t* adcData, FFTResult* result) {
    if (!fftEnabled || adcData == NULL || result == NULL) {
        return;
    }

    // Ensure window is initialized even if FFT_Init was not called
    if (!windowInitialized) {
        initializeHanningWindow();
        windowInitialized = true;
    }
    
    // Apply Hanning window to the signal
    applyWindow(adcData, windowedSignal);
    
    // Prepare FFT input buffer
    for (int i = 0; i < FFT_SIZE; i++) {
        fftBuffer[i].real = windowedSignal[i];
        fftBuffer[i].imag = 0.0f;
    }
    
    // Perform FFT
    fft(fftBuffer, FFT_SIZE);
    
    // Calculate magnitude at target frequency bin
    float rawMagnitude = calculateMagnitude(fftBuffer[TARGET_BIN]);
    
    // Convert to meaningful voltage units
    float rmsVolts = convertToRMSVolts(rawMagnitude);
    int16_t rmsMilliVolts = (int16_t)(rmsVolts * 1000.0f);
    
    // Fill result structure
    result->magnitude_raw = rawMagnitude;
    result->magnitude_rms_mV = rmsMilliVolts;
    result->magnitude_dBV = convertToDBV(rmsVolts);
    result->magnitude_dBm = convertToDBM(rmsVolts, 50.0f);  // Assuming 50Ω impedance
    result->bin = TARGET_BIN;
    result->frequency = TARGET_FREQ;
}

/**
 * @brief Get the target frequency bin for analysis
 */
uint16_t FFT_GetTargetBin(void) {
    return TARGET_BIN;
}

/**
 * @brief Convert frequency to FFT bin number
 */
uint16_t FFT_FrequencyToBin(uint16_t frequency) {
    return (uint16_t)((frequency * FFT_SIZE) / SAMPLING_RATE);
}

/**
 * @brief Convert FFT bin number to frequency
 */
uint16_t FFT_BinToFrequency(uint16_t bin) {
    return (uint16_t)((bin * SAMPLING_RATE) / FFT_SIZE);
}

/**
 * @brief Enable or disable FFT processing
 */
void FFT_SetEnabled(bool enable) {
    fftEnabled = enable;
}

/**
 * @brief Check if FFT processing is enabled
 */
bool FFT_IsEnabled(void) {
    return fftEnabled;
}

/* Private Functions Implementation */

/**
 * @brief Generate Hanning window coefficients - called once at startup
 */
static void initializeHanningWindow(void) {
    for (int i = 0; i < FFT_SIZE; i++) {
        hanningWindow[i] = 0.5f * (1.0f - cosf(2.0f * PI * i / (FFT_SIZE - 1)));
    }
}

/**
 * @brief Apply windowing function to signal
 */
static void applyWindow(uint16_t* input, float* output) {
    for (int i = 0; i < FFT_SIZE; i++) {
        // Convert ADC value to float and apply window
        output[i] = ((float)input[i] - 2048.0f) * hanningWindow[i];  // Remove DC bias (assuming 12-bit ADC centered at 2048)
    }
}

/**
 * @brief Bit reversal for FFT
 */
static void bitReverse(Complex* data, int n) {
    int j = 0;
    for (int i = 1; i < n; i++) {
        int bit = n >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            Complex temp = data[i];
            data[i] = data[j];
            data[j] = temp;
        }
    }
}

/**
 * @brief FFT implementation (Cooley-Tukey algorithm)
 */
static void fft(Complex* data, int n) {
    bitReverse(data, n);
    
    for (int len = 2; len <= n; len <<= 1) {
        float angle = -2.0f * PI / len;
        Complex wlen = {cosf(angle), sinf(angle)};
        
        for (int i = 0; i < n; i += len) {
            Complex w = {1.0f, 0.0f};
            
            for (int j = 0; j < len / 2; j++) {
                Complex u = data[i + j];
                Complex v = {
                    data[i + j + len/2].real * w.real - data[i + j + len/2].imag * w.imag,
                    data[i + j + len/2].real * w.imag + data[i + j + len/2].imag * w.real
                };
                
                data[i + j].real = u.real + v.real;
                data[i + j].imag = u.imag + v.imag;
                
                data[i + j + len/2].real = u.real - v.real;
                data[i + j + len/2].imag = u.imag - v.imag;
                
                float temp_real = w.real * wlen.real - w.imag * wlen.imag;
                w.imag = w.real * wlen.imag + w.imag * wlen.real;
                w.real = temp_real;
            }
        }
    }
}

/**
 * @brief Calculate magnitude of complex number
 */
static float calculateMagnitude(Complex c) {
    return sqrtf(c.real * c.real + c.imag * c.imag);
}

/**
 * @brief Convert FFT magnitude to RMS voltage
 * @param fftMagnitude Raw FFT magnitude in ADC counts
 * @return RMS voltage in volts
 */
static float convertToRMSVolts(float fftMagnitude) {
    // Convert FFT magnitude back to voltage:
    // 1. FFT magnitude is in windowed ADC counts
    // 2. Convert to actual ADC counts (account for window scaling)
    // 3. Convert to voltage using ADC LSB
    // 4. Convert peak to RMS (divide by sqrt(2) for sinusoid)
    
    // Hanning window has gain of 0.5, FFT has gain of N/2
    // For single-sided spectrum, multiply by 2 (except DC and Nyquist)
    float windowGain = 0.5f;           // Hanning window gain
    float fftGain = FFT_SIZE / 2.0f;   // FFT gain
    float spectrumGain = 2.0f;         // Single-sided spectrum factor
    
    // Convert back to peak voltage
    float peakVolts = (fftMagnitude * spectrumGain * ADC_LSB) / (windowGain * fftGain);
    
    // Convert peak to RMS for sinusoid
    float rmsVolts = peakVolts / sqrtf(2.0f);
    
    return rmsVolts;
}

/**
 * @brief Convert RMS voltage to dBV (referenced to 1V RMS)
 * @param rmsVolts RMS voltage in volts
 * @return Magnitude in dBV
 */
static float convertToDBV(float rmsVolts) {
    return 20.0f * log10f(rmsVolts + 1e-12f);  // Add small value to avoid log(0)
}

/**
 * @brief Convert RMS voltage to dBm (referenced to 1mW)
 * @param rmsVolts RMS voltage in volts
 * @param impedance Load impedance in ohms
 * @return Magnitude in dBm
 */
static float convertToDBM(float rmsVolts, float impedance) {
    // Power = V²/R
    float powerWatts = (rmsVolts * rmsVolts) / impedance;
    float powerMilliwatts = powerWatts * 1000.0f;
    return 10.0f * log10f(powerMilliwatts + 1e-15f);  // Add small value to avoid log(0)
}
