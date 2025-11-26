/*
 * Logging Module Implementation
 * 
 * This module implements UART-based logging and printing functionality
 * for system status messages, data output, and debugging.
 */

#include "logging.h"
#include "ti_msp_dl_config.h"
#include "signal_analyzer.h"

/* Module Variables */
static LogFormat currentFormat = LOG_FORMAT_CSV;

/**
 * @brief Custom UART transmit that avoids the unreliable busy flag on MSPM0G
 *
 * The standard busy-flag-based blocking transmit can hang because the UART
 * busy flag does not clear reliably on MSPM0G devices. This helper waits
 * only for TX FIFO space and then writes the byte.
 */
static void UART_TransmitDataBlocking(UART_Regs *uart, uint8_t data) {
    while (DL_UART_isTXFIFOFull(uart)) {
        /* Busy-wait until FIFO has room */
    }
    DL_UART_transmitData(uart, data);
}

/**
 * @brief Check if UART peripheral is enabled and ready
 */
bool LOG_IsUARTReady(void) {
    /* UART is ready if enabled and TX FIFO has space; busy flag is unreliable */
    bool enabled = (UART_0_INST->CTL0 & UART_CTL0_ENABLE_MASK) != 0;
    bool txRoom = !DL_UART_isTXFIFOFull(UART_0_INST);
    return enabled && txRoom;
}

/**
 * @brief Get UART status for debugging
 */
void LOG_GetUARTStatus(bool* enabled, bool* busy, uint32_t* ctlReg, uint32_t* statReg) {
    *enabled = (UART_0_INST->CTL0 & UART_CTL0_ENABLE_MASK) != 0;
    *busy = DL_UART_Main_isBusy(UART_0_INST);
    *ctlReg = UART_0_INST->CTL0;
    *statReg = UART_0_INST->STAT;
}

/**
 * @brief Initialize the logging module with diagnostics
 */
void LOG_Init(void) {
    // UART is initialized through SYSCFG_DL_init()
    // Add a small delay to ensure UART is fully ready
    for (volatile int i = 0; i < 5000; i++);
    
    // Flash GREEN LED if UART is ready, RED if not
    if (LOG_IsUARTReady()) {
        // Quick green flash - UART OK
        DL_GPIO_clearPins(GPIO_LED1_PORT, GPIO_LED1_GREEN_PIN); /* active-low: clear = on */
        for (volatile int i = 0; i < 50000; i++);
        DL_GPIO_setPins(GPIO_LED1_PORT, GPIO_LED1_GREEN_PIN);   /* off */
    } else {
        // Quick red flash - UART problem
        DL_GPIO_clearPins(GPIO_LED1_PORT, GPIO_LED1_RED_PIN);   /* on */
        for (volatile int i = 0; i < 50000; i++);
        DL_GPIO_setPins(GPIO_LED1_PORT, GPIO_LED1_RED_PIN);     /* off */
    }
}

/**
 * @brief Send a character over UART with timeout
 */
void LOG_PutChar(char c) {
    UART_TransmitDataBlocking(UART_0_INST, (uint8_t)c);
}

/**
 * @brief Send a string over UART
 */
void LOG_PutString(const char* str) {
    while (*str) {
        LOG_PutChar(*str++);
    }
}

/**
 * @brief Print an unsigned integer as decimal
 */
void LOG_PrintNumber(uint32_t num) {
    char buffer[16];
    int i = 0;
    
    if (num == 0) {
        LOG_PutChar('0');
        return;
    }
    
    while (num > 0) {
        buffer[i++] = '0' + (num % 10);
        num /= 10;
    }
    
    while (i > 0) {
        LOG_PutChar(buffer[--i]);
    }
}

/**
 * @brief Print an unsigned 64-bit integer as decimal
 */
void LOG_PrintUint64(uint64_t num) {
    char buffer[32];
    int i = 0;
    
    if (num == 0) {
        LOG_PutChar('0');
        return;
    }
    
    while (num > 0 && i < (int)sizeof(buffer)) {
        buffer[i++] = '0' + (num % 10);
        num /= 10;
    }
    
    while (i > 0) {
        LOG_PutChar(buffer[--i]);
    }
}

/**
 * @brief Print a float number with specified decimal places
 */
void LOG_PrintFloat(float num, int decimals) {
    if (num < 0) {
        LOG_PutChar('-');
        num = -num;
    }
    
    // Print integer part
    uint32_t intPart = (uint32_t)num;
    LOG_PrintNumber(intPart);
    
    if (decimals > 0) {
        LOG_PutChar('.');
        
        // Print decimal part
        float fracPart = num - intPart;
        for (int i = 0; i < decimals; i++) {
            fracPart *= 10;
            uint32_t digit = (uint32_t)fracPart;
            LOG_PutChar('0' + digit);
            fracPart -= digit;
        }
    }
}

/**
 * @brief Test UART with single character - minimal test
 */
bool LOG_TestSingleChar(void) {
    LOG_PutChar('T');
    return LOG_IsUARTReady();
}

/**
 * @brief Print system startup message with UART testing
 */
void LOG_PrintStartup(void) {
    // Test UART with a single character first
    LOG_PutChar('*');
    
    // Small delay
    for (volatile int i = 0; i < 10000; i++);
    
    // If that worked, try a short string
    LOG_PutString("OK\r\n");
    
    // Small delay
    for (volatile int i = 0; i < 10000; i++);
    
    // Now try the full messages if UART is still working
    if (LOG_IsUARTReady()) {
        LOG_PutString("ThumpLine ADC System Started\r\n");
        LOG_PutString("Waiting for ADC data collection...\r\n");
    }
}

/**
 * @brief Print data collection status messages
 */
void LOG_PrintDataCollectionStatus(bool isComplete) {
    if (isComplete) {
        LOG_PutString("ADC data collection complete!\r\n");
    } else {
        LOG_PutString("Starting data collection...\r\n");
    }
}

/**
 * @brief Print FFT processing status messages
 */
void LOG_PrintFFTStatus(bool isComplete) {
    if (isComplete) {
        LOG_PutString("FFT processing complete. Entering continuous mode.\r\n");
    } else {
        LOG_PutString("Processing FFT analysis for 10kHz tone detection...\r\n");
    }
}

/**
 * @brief Print FFT result for a channel
 */
void LOG_PrintFFTResult(int channel, FFTResult* result) {
    if (result == NULL) return;
    
    LOG_PutString("CH");
    LOG_PrintNumber(channel);
    LOG_PutString(": 10kHz = ");
    LOG_PrintNumber((uint32_t)result->magnitude_rms_mV);
    LOG_PutString("mV\r\n");
}

/**
 * @brief Print cycle separator
 */
void LOG_PrintCycleSeparator(void) {
    LOG_PutString("---\r\n");
}

/**
 * @brief Print ADC buffer data in pairs (table format)
 */
void LOG_PrintBufferPairs(uint16_t* adc0Samples, uint16_t* adc1Samples, int sampleSize) {
    LOG_PutString("\r\n=== ADC Buffer Data Pairs ===\r\n");
    LOG_PutString("Sample#\tADC0\tADC1\r\n");
    LOG_PutString("------\t----\t----\r\n");
    
    for (int i = 0; i < sampleSize; i++) {
        /* Print sample number */
        LOG_PrintNumber(i);
        LOG_PutChar('\t');
        
        /* Print ADC0 sample */
        LOG_PrintNumber(adc0Samples[i]);
        LOG_PutChar('\t');
        
        /* Print ADC1 sample */
        LOG_PrintNumber(adc1Samples[i]);
        LOG_PutString("\r\n");
        
        /* Add a small delay to avoid overwhelming the UART */
        if (i % 10 == 9) {
            for (volatile int delay = 0; delay < 1000; delay++);
        }
    }
    LOG_PutString("=== End of Buffer Data ===\r\n\r\n");
}

/**
 * @brief Print ADC buffer data in compact CSV format
 */
void LOG_PrintBufferCSV(uint16_t* adc0Samples, uint16_t* adc1Samples, int sampleSize) {
    LOG_PutString("\r\n# ADC Data: Sample,ADC0,ADC1\r\n");
    
    for (int i = 0; i < sampleSize; i++) {
        LOG_PrintNumber(i);
        LOG_PutChar(',');
        LOG_PrintNumber(adc0Samples[i]);
        LOG_PutChar(',');
        LOG_PrintNumber(adc1Samples[i]);
        LOG_PutString("\r\n");
        
        /* Add a small delay every 20 samples to avoid overwhelming the UART */
        if (i % 20 == 19) {
            for (volatile int delay = 0; delay < 500; delay++);
        }
    }
    LOG_PutString("# End\r\n");
}

/**
 * @brief Print ADC buffer statistics summary
 */
void LOG_PrintBufferSummary(uint16_t* adc0Samples, uint16_t* adc1Samples, int sampleSize) {
    uint32_t sum0 = 0, sum1 = 0;
    uint16_t min0 = 0xFFFF, max0 = 0, min1 = 0xFFFF, max1 = 0;
    
    /* Calculate statistics */
    for (int i = 0; i < sampleSize; i++) {
        sum0 += adc0Samples[i];
        sum1 += adc1Samples[i];
        
        if (adc0Samples[i] < min0) min0 = adc0Samples[i];
        if (adc0Samples[i] > max0) max0 = adc0Samples[i];
        if (adc1Samples[i] < min1) min1 = adc1Samples[i];
        if (adc1Samples[i] > max1) max1 = adc1Samples[i];
    }
    
    LOG_PutString("\r\n=== Buffer Summary ===\r\n");
    LOG_PutString("ADC0 - Min: "); LOG_PrintNumber(min0);
    LOG_PutString(", Max: "); LOG_PrintNumber(max0);
    LOG_PutString(", Avg: "); LOG_PrintNumber(sum0 / sampleSize);
    LOG_PutString("\r\nADC1 - Min: "); LOG_PrintNumber(min1);
    LOG_PutString(", Max: "); LOG_PrintNumber(max1);
    LOG_PutString(", Avg: "); LOG_PrintNumber(sum1 / sampleSize);
    
    LOG_PutString("\r\n\nFirst 5 pairs:\r\n");
    for (int i = 0; i < 5; i++) {
        LOG_PrintNumber(i); LOG_PutString(": ");
        LOG_PrintNumber(adc0Samples[i]); LOG_PutString(", ");
        LOG_PrintNumber(adc1Samples[i]); LOG_PutString("\r\n");
    }
    
    LOG_PutString("Last 5 pairs:\r\n");
    for (int i = sampleSize - 5; i < sampleSize; i++) {
        LOG_PrintNumber(i); LOG_PutString(": ");
        LOG_PrintNumber(adc0Samples[i]); LOG_PutString(", ");
        LOG_PrintNumber(adc1Samples[i]); LOG_PutString("\r\n");
    }
    LOG_PutString("==================\r\n\r\n");
}

/**
 * @brief Print buffer data based on selected format
 */
void LOG_PrintBufferData(uint16_t* adc0Samples, uint16_t* adc1Samples, int sampleSize, LogFormat format) {
    switch (format) {
        case LOG_FORMAT_TABLE:
            LOG_PrintBufferPairs(adc0Samples, adc1Samples, sampleSize);
            break;
        case LOG_FORMAT_CSV:
            LOG_PrintBufferCSV(adc0Samples, adc1Samples, sampleSize);
            break;
        case LOG_FORMAT_SUMMARY:
            LOG_PrintBufferSummary(adc0Samples, adc1Samples, sampleSize);
            break;
        default:
            LOG_PrintBufferSummary(adc0Samples, adc1Samples, sampleSize);
            break;
    }
}

/**
 * @brief Set the default logging format
 */
void LOG_SetFormat(LogFormat format) {
    currentFormat = format;
}

/**
 * @brief Get the current logging format
 */
LogFormat LOG_GetFormat(void) {
    return currentFormat;
}

/**
 * @brief Print a SignalResult structure (generic analyzer output)
 */
void LOG_PrintSignalResult(const char* label, const SignalResult* result) {
    if (result == NULL) {
        LOG_PutString("SignalResult: NULL\r\n");
        return;
    }

    if (label != NULL) {
        LOG_PutString(label);
        LOG_PutString(": ");
    }

    LOG_PutString("Method=");
    LOG_PutString(SignalAnalyzer_GetMethodName(result->method_used));
    LOG_PutString(", V_rms=");
    LOG_PrintNumber((uint32_t)result->magnitude_rms_mV);
    LOG_PutString("mV, dBV=");
    LOG_PrintFloat(result->magnitude_dbv, 2);
    LOG_PutString(", MagSq=");
    LOG_PrintUint64(result->magnitude_squared);
    LOG_PutString(", Cycles=");
    LOG_PrintNumber(result->processing_cycles);
    LOG_PutString("\r\n");
}
