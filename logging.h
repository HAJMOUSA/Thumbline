/*
 * Logging Module
 * 
 * This module provides UART-based logging and printing functionality
 * for system status messages, data output, and debugging.
 * 
 * Features:
 * - UART character and string output
 * - Number formatting (integer and float)
 * - Multiple data output formats (table, CSV, summary)
 * - FFT result logging
 * - System status messages
 */

#ifndef LOGGING_H
#define LOGGING_H

#include <stdint.h>
#include <stdbool.h>
#include "fft_processor.h"
#include "signal_analyzer.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Output format selection */
typedef enum {
    LOG_FORMAT_TABLE = 0,    /* Full table format with headers */
    LOG_FORMAT_CSV = 1,      /* Compact CSV format */
    LOG_FORMAT_SUMMARY = 2   /* Summary statistics only */
} LogFormat;

/* Function Prototypes */

/**
 * @brief Initialize the logging module
 * @note Must be called once before using any logging functions
 */
void LOG_Init(void);

/**
 * @brief Check if UART peripheral is enabled and ready
 * @return true if UART is ready, false otherwise
 */
bool LOG_IsUARTReady(void);

/**
 * @brief Get UART status for debugging
 * @param enabled Pointer to store UART enabled status
 * @param busy Pointer to store UART busy status
 * @param ctlReg Pointer to store control register value
 * @param statReg Pointer to store status register value
 */
void LOG_GetUARTStatus(bool* enabled, bool* busy, uint32_t* ctlReg, uint32_t* statReg);

/**
 * @brief Test UART with single character - minimal test
 * @return true if UART test successful, false otherwise
 */
bool LOG_TestSingleChar(void);

/**
 * @brief Send a character over UART
 * @param c Character to send
 */
void LOG_PutChar(char c);

/**
 * @brief Send a string over UART
 * @param str Null-terminated string to send
 */
void LOG_PutString(const char* str);

/**
 * @brief Print an unsigned integer as decimal
 * @param num Number to print
 */
void LOG_PrintNumber(uint32_t num);

/**
 * @brief Print a float number with specified decimal places
 * @param num Float number to print
 * @param decimals Number of decimal places (0-6)
 */
void LOG_PrintFloat(float num, int decimals);

/**
 * @brief Print system startup message
 */
void LOG_PrintStartup(void);

/**
 * @brief Print data collection status messages
 * @param isComplete true if collection complete, false if waiting
 */
void LOG_PrintDataCollectionStatus(bool isComplete);

/**
 * @brief Print FFT processing status messages
 * @param isComplete true if processing complete, false if starting
 */
void LOG_PrintFFTStatus(bool isComplete);

/**
 * @brief Print FFT result for a channel
 * @param channel Channel number (0 or 1)
 * @param result Pointer to FFT result structure
 */
void LOG_PrintFFTResult(int channel, FFTResult* result);

/**
 * @brief Print cycle separator
 */
void LOG_PrintCycleSeparator(void);

/**
 * @brief Print ADC buffer data in pairs (table format)
 * @param adc0Samples Pointer to ADC0 sample buffer
 * @param adc1Samples Pointer to ADC1 sample buffer
 * @param sampleSize Number of samples in each buffer
 */
void LOG_PrintBufferPairs(uint16_t* adc0Samples, uint16_t* adc1Samples, int sampleSize);

/**
 * @brief Print ADC buffer data in compact CSV format
 * @param adc0Samples Pointer to ADC0 sample buffer
 * @param adc1Samples Pointer to ADC1 sample buffer
 * @param sampleSize Number of samples in each buffer
 */
void LOG_PrintBufferCSV(uint16_t* adc0Samples, uint16_t* adc1Samples, int sampleSize);

/**
 * @brief Print ADC buffer statistics summary
 * @param adc0Samples Pointer to ADC0 sample buffer
 * @param adc1Samples Pointer to ADC1 sample buffer
 * @param sampleSize Number of samples in each buffer
 */
void LOG_PrintBufferSummary(uint16_t* adc0Samples, uint16_t* adc1Samples, int sampleSize);

/**
 * @brief Print buffer data based on selected format
 * @param adc0Samples Pointer to ADC0 sample buffer
 * @param adc1Samples Pointer to ADC1 sample buffer
 * @param sampleSize Number of samples in each buffer
 * @param format Output format selection
 */
void LOG_PrintBufferData(uint16_t* adc0Samples, uint16_t* adc1Samples, int sampleSize, LogFormat format);

/**
 * @brief Set the default logging format
 * @param format New default format
 */
void LOG_SetFormat(LogFormat format);

/**
 * @brief Get the current logging format
 * @return Current logging format
 */
LogFormat LOG_GetFormat(void);

/**
 * @brief Print a SignalResult (generic analyzer output)
 * @param label Optional label (e.g., channel or method name prefix)
 * @param result Pointer to SignalResult to print
 */
void LOG_PrintSignalResult(const char* label, const SignalResult* result);

/**
 * @brief Print a 64-bit unsigned integer
 */
void LOG_PrintUint64(uint64_t value);

#ifdef __cplusplus
}
#endif

#endif /* LOGGING_H */
