/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/**
 * ThumpLine ADC Configuration - Working Implementation
 * 
 * ADC Configuration Summary:
 * - ADC0 (Channel 1, PA26): Timer-triggered, DMA-enabled, FIFO mode
 * - ADC1 (Channel 3, PA18): Timer-triggered, DMA-enabled, FIFO mode  
 * - Timer: 25μs period (40kHz), triggers both ADCs simultaneously
 * - Sample Size: 512 samples per channel
 * 
 * LED Debug Indicators:
 * - BLUE LED (PA12):  Timer sampling events (hardware toggle via events)
 * - GREEN LED (PA17): Centered position; idle heartbeat fade via TIMA1 PWM
 * - RED LED (PA22):   Positive position indicator
 *
 * Power control:
 * - PA27 (GPIO_PWR_EN): drives IC2 VSET (high = MCU rail 3.0 V) and IC3 EN
 *   (+5 V boost for the analog front end and RGB LED). Driven high by
 *   SYSCFG_DL_init(); R26 (100k) pulls it low when not driven.
 *
 * Buzzer (LS1, differential between PA23 and PA5):
 * - PA23: TIMG0 CCP0 (PWM_0, configured in SysConfig)
 * - PA5:  same TIMG0 CCP0 signal, inverted in IOMUX (see InitBuzzerMirror)
 *   PA5 and PA23 are both CCP0 on every shared timer, so one CCP is fanned
 *   out to both pins with IOMUX inversion to get complementary drive.
 *
 * DMA Configuration:
 * - DMA Channel 0: ADC0 → gADC0Samples buffer
 * - DMA Channel 1: ADC1 → gADC1Samples buffer
 * - Transfer Size: 256 words (512 samples unpacked from FIFO)
 * 
 * UART Configuration (TODO):
 * - Configure UART in SysConfig (115200 baud recommended)
 * - Update UART_putChar() function with SysConfig-generated instance name
 * - Uncomment UART function calls in main() once configured
 * - Print functions are ready: printBufferPairs(), printBufferPairsCompact(), printBufferSummary()
 */

#include "ti_msp_dl_config.h"
#include "fft_processor.h"
#include "signal_analyzer.h"
#include <stdio.h>
#include <math.h>
#include "logging.h"
#define ADC_SAMPLE_SIZE (512)
#define LENGTH_MM (36.0/2.0f)  /* Physical span used to scale normalized position */

/* Sampling timer period in CPU cycles: fs = CPUCLK_FREQ / SAMPLE_TIMER_CYCLES
 * (1035 -> 30.92 kHz, Goertzel bin 128/512 -> 7.73 kHz demodulation). */
#define SAMPLE_TIMER_CYCLES (1035U)

/* One ADC buffer = SAMPLE_TIMER_CYCLES * ADC_SAMPLE_SIZE CPU cycles (~16.6 ms) */
#define BUFFER_CYCLES     ((uint64_t)SAMPLE_TIMER_CYCLES * ADC_SAMPLE_SIZE)
#define MS_TO_BUFFERS(ms) ((uint32_t)((((uint64_t)(ms) * CPUCLK_FREQ / 1000U) + \
                                       (BUFFER_CYCLES / 2U)) / BUFFER_CYCLES))

/* Idle heartbeat: green LED breathes (fade in + fade out) once per period.
 * At 100% peak the average is ~0.7 mA with R31 = 340R (~70 uA with 3.4k);
 * lower HEARTBEAT_PEAK_PCT or HEARTBEAT_FADE_MS to save current. */
#define HEARTBEAT_PERIOD_MS (5000U)
#define HEARTBEAT_FADE_MS   (1500U)   /* fade in + fade out together */
#define HEARTBEAT_PEAK_PCT  (100U)

/* Green LED PWM: TIMA1 CCP0 on PA17, BUSCLK/32 = 1 MHz -> 1 kHz PWM.
 * Set up in code: SysConfig cannot share PA17 with the GPIO_LED1 GREEN pin. */
#define LED_PWM_INST        TIMA1
#define LED_PWM_PERIOD      (1000U)

/* When FIFO is enabled, two 12bit samples are compacted into a single 32bit word */
#define ADC_FIFO_SAMPLES (ADC_SAMPLE_SIZE / 2)

/* DMA transfers 32-bit words, each containing 2x 12-bit samples */
uint16_t gADC0Samples[ADC_SAMPLE_SIZE];       /* Final 16-bit sample buffer */
uint16_t gADC1Samples[ADC_SAMPLE_SIZE];
volatile bool gADC0Done;
volatile bool gADC1Done;

/* Chirp control parameters */
static bool gChirpEnabled = true;
static float gChirpDeadband = 1.0f;             /* Deadband in mm */
static const float gBufferRate_Hz = ((float)SAMPLING_RATE / (float)ADC_SAMPLE_SIZE); /* buffer updates per second */
static uint32_t gChirpToggleInterval = 0;       /* buffers per toggle */
static uint32_t gChirpToggleCount = 0;
static bool gPWMOn = false;
typedef enum { CHIRP_OFF = 0, CHIRP_CONST, CHIRP_POS, CHIRP_NEG } ChirpMode;
static ChirpMode gChirpMode = CHIRP_OFF;

/* Disable VREF module to free PA23 for PWM (VREF not used; ADC uses VDDA) */
static void DisableVrefOutput(void) {
    DL_VREF_reset(VREF);
    DL_VREF_disablePower(VREF);
}

/* Time for +5 V boost (IC3), 5V_Filtered (R3/C1/C2) and the 1.66 V VREF
 * divider to settle after PA27 goes high in SYSCFG_DL_init(). */
#define POWER_SETTLE_MS (20U)

static void WaitForPowerRails(void) {
    delay_cycles((CPUCLK_FREQ / 1000U) * POWER_SETTLE_MS);
}

/* Route TIMG0 CCP0 to PA5 as well, inverted in IOMUX, so LS1 sees PA23 and
 * its complement on PA5 (full differential swing). */
static void InitBuzzerMirror(void) {
    DL_GPIO_initPeripheralOutputFunctionFeatures(IOMUX_PINCM10,
        IOMUX_PINCM10_PF_TIMG0_CCP0, DL_GPIO_INVERSION_ENABLE,
        DL_GPIO_RESISTOR_NONE, DL_GPIO_DRIVE_STRENGTH_LOW, DL_GPIO_HIZ_DISABLE);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_5);
}

/* Disable SysConfig-generated GPIO subscribers so LEDs are software-controlled */
static void DisableLEDSubscribers(void) {
    DL_GPIO_disableSubscriber(GPIOA, DL_GPIO_SUBSCRIBER_INDEX_0);
    DL_GPIO_disableSubscriber(GPIOA, DL_GPIO_SUBSCRIBER_INDEX_1);
    /* Active-low LEDs: drive high to turn off */
    DL_GPIO_setPins(GPIOA, GPIO_LED0_BLUE_PIN |
        GPIO_LED1_GREEN_PIN |
        GPIO_LED1_RED_PIN);
    DL_GPIO_enableOutput(GPIOA, GPIO_LED0_BLUE_PIN |
        GPIO_LED1_GREEN_PIN |
        GPIO_LED1_RED_PIN);
}

/* Function to configure timer with custom clock cycles */
void SetTimerClockCycles(uint32_t clockCycles) {
    /* Stop timer before reconfiguring */
    DL_TimerG_stopCounter(TIMER_0_INST);
    
    /* Set new load value (clockCycles - 1 because timer counts from load to 0) */
    DL_TimerG_setLoadValue(TIMER_0_INST, clockCycles - 1);
    
    /* Restart timer */
    DL_TimerG_startCounter(TIMER_0_INST);
}

  /* Start PWM timer (enable PWM outputs) */
  void StartPWM(void)
  {
    if (!gPWMOn) {
        DL_TimerG_startCounter(PWM_0_INST);
        gPWMOn = true;
    }
  }

  /* Stop PWM timer (disable PWM outputs) */
  void StopPWM(void)
  {
    if (gPWMOn) {
        DL_TimerG_stopCounter(PWM_0_INST);
        gPWMOn = false;
    }
  }

/* ---- Green LED fade (heartbeat) ----
 * PA17 is normally a GPIO (GPIO_LED1 GREEN). During a fade it is handed to
 * TIMA1 CCP0, then handed back and the timer clock is gated off.
 * Edge-aligned down counting: output is high while count > CC, low after,
 * and the LED (anode on +5 V) is lit while the pin is low, so
 * LED on-fraction = CC / LED_PWM_PERIOD. */
static bool gGreenFadeActive = false;
static uint32_t gHeartbeatCount = 0;

static void GreenPWM_Init(void) {
    static const DL_TimerA_ClockConfig clockConfig = {
        .clockSel    = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale    = 31U,                      /* 32 MHz / 32 = 1 MHz */
    };
    static const DL_TimerA_PWMConfig pwmConfig = {
        .pwmMode           = DL_TIMER_PWM_MODE_EDGE_ALIGN,
        .period            = LED_PWM_PERIOD,
        .isTimerWithFourCC = false,
        .startTimer        = DL_TIMER_STOP,
    };

    DL_TimerA_reset(LED_PWM_INST);
    DL_TimerA_enablePower(LED_PWM_INST);
    delay_cycles(POWER_STARTUP_DELAY);

    DL_TimerA_setClockConfig(LED_PWM_INST, (DL_TimerA_ClockConfig *) &clockConfig);
    DL_TimerA_initPWMMode(LED_PWM_INST, (DL_TimerA_PWMConfig *) &pwmConfig);
    DL_TimerA_setCounterControl(LED_PWM_INST, DL_TIMER_CZC_CCCTL0_ZCOND,
        DL_TIMER_CAC_CCCTL0_ACOND, DL_TIMER_CLC_CCCTL0_LCOND);
    DL_TimerA_setCaptureCompareOutCtl(LED_PWM_INST, DL_TIMER_CC_OCTL_INIT_VAL_HIGH,
        DL_TIMER_CC_OCTL_INV_OUT_DISABLED, DL_TIMER_CC_OCTL_SRC_FUNCVAL,
        DL_TIMERA_CAPTURE_COMPARE_0_INDEX);
    /* New CC takes effect at the next zero event: glitch-free level changes */
    DL_TimerA_setCaptCompUpdateMethod(LED_PWM_INST, DL_TIMER_CC_UPDATE_METHOD_ZERO_EVT,
        DL_TIMERA_CAPTURE_COMPARE_0_INDEX);
    DL_TimerA_setCaptureCompareValue(LED_PWM_INST, 1U, DL_TIMER_CC_0_INDEX);
    DL_TimerA_setCCPDirection(LED_PWM_INST, DL_TIMER_CC0_OUTPUT);
}

static void GreenFade_Begin(void) {
    DL_TimerA_enableClock(LED_PWM_INST);
    DL_TimerA_setCaptureCompareValue(LED_PWM_INST, 1U, DL_TIMER_CC_0_INDEX);
    DL_TimerA_startCounter(LED_PWM_INST);
    DL_GPIO_initPeripheralOutputFunction(GPIO_LED1_GREEN_IOMUX,
        IOMUX_PINCM39_PF_TIMA1_CCP0);           /* PA17 -> TIMA1 CCP0 */
    gGreenFadeActive = true;
}

static void GreenFade_End(void) {
    if (!gGreenFadeActive) {
        return;
    }
    DL_GPIO_setPins(GPIO_LED1_PORT, GPIO_LED1_GREEN_PIN);  /* off level first */
    DL_GPIO_initDigitalOutput(GPIO_LED1_GREEN_IOMUX);       /* PA17 -> GPIO */
    DL_TimerA_stopCounter(LED_PWM_INST);
    DL_TimerA_disableClock(LED_PWM_INST);
    gGreenFadeActive = false;
}

/* level: 0..1 perceived brightness; squared for a gamma-like response */
static void GreenFade_SetLevel(float level) {
    float duty = level * level * ((float)HEARTBEAT_PEAK_PCT / 100.0f);
    uint32_t cc = (uint32_t)(duty * (float)LED_PWM_PERIOD + 0.5f);
    if (cc < 1U) {
        cc = 1U;
    } else if (cc > LED_PWM_PERIOD - 1U) {
        cc = LED_PWM_PERIOD - 1U;
    }
    DL_TimerA_setCaptureCompareValue(LED_PWM_INST, cc, DL_TIMER_CC_0_INDEX);
}

/* Idle heartbeat, called once per ADC buffer (~16.6 ms). Timing comes from the
 * buffer cadence, so the breathing stopping also means sampling/DMA stalled. */
static void Heartbeat_Update(void) {
    const uint32_t fadeBuffers = MS_TO_BUFFERS(HEARTBEAT_FADE_MS);

    if (gHeartbeatCount < fadeBuffers) {
        if (!gGreenFadeActive) {
            GreenFade_Begin();
        }
        /* Raised cosine 0 -> 1 -> 0 across the fade window */
        float phase = (float)(gHeartbeatCount + 1U) / (float)(fadeBuffers + 1U);
        GreenFade_SetLevel(0.5f * (1.0f - cosf(6.2831853f * phase)));
    } else {
        GreenFade_End();
    }
    if (++gHeartbeatCount >= MS_TO_BUFFERS(HEARTBEAT_PERIOD_MS)) {
        gHeartbeatCount = 0;
    }
}

/* Return PA17 to GPIO and restart the heartbeat cycle from the beginning */
static void Heartbeat_Stop(void) {
    GreenFade_End();
    gHeartbeatCount = 0;
}

/* LED status based on position (mm) */
static void SetLEDsForPosition(float position_mm, bool active) {
    if (active) {
        Heartbeat_Stop();   /* position display needs PA17 back as GPIO */
    }
    /* Active-low LEDs: set high = off */
    DL_GPIO_setPins(GPIO_LED1_PORT, GPIO_LED1_RED_PIN | GPIO_LED1_GREEN_PIN);
    DL_GPIO_setPins(GPIO_LED0_PORT, GPIO_LED0_BLUE_PIN);
    if (!active) {
        return;
    }
    if (position_mm > gChirpDeadband) {
        DL_GPIO_clearPins(GPIO_LED1_PORT, GPIO_LED1_RED_PIN);   /* positive */
    } else if (position_mm < -gChirpDeadband) {
        DL_GPIO_clearPins(GPIO_LED0_PORT, GPIO_LED0_BLUE_PIN);  /* negative */
    } else {
        DL_GPIO_clearPins(GPIO_LED1_PORT, GPIO_LED1_GREEN_PIN); /* centered */
    }
}

/* Chirp selection based on channel difference */
static void Chirp_Update(float position_mm, bool active) {
    if (!gChirpEnabled || !active) {
        StopPWM();
        gChirpToggleInterval = 0;
        gChirpToggleCount = 0;
        gChirpMode = CHIRP_OFF;
        return;
    }

    /* Decide chirp mode: 0 = constant tone, >0 = modulated at target Hz */
    float targetChirpHz = 0.0f;
    if (position_mm > gChirpDeadband) {
        targetChirpHz = 10.0f;   /* positive diff: chirp at 10 Hz */
        gChirpMode = CHIRP_POS;
    } else if (position_mm < -gChirpDeadband) {
        targetChirpHz = 6.0f;    /* negative diff: chirp at 6 Hz */
        gChirpMode = CHIRP_NEG;
    } else {
        targetChirpHz = 0.0f;    /* within deadband: constant tone */
        gChirpMode = CHIRP_CONST;
    }

    if (targetChirpHz <= 0.0f) {
        /* Inside deadband: solid tone */
        StartPWM();
        gChirpToggleInterval = 0;
        gChirpToggleCount = 0;
        return;
    }

    /* Compute buffers per toggle (half-period) */
    float togglesPerSecond = targetChirpHz * 2.0f;
    uint32_t interval = (uint32_t)((gBufferRate_Hz / togglesPerSecond) + 0.5f);
    if (interval == 0) interval = 1;
    gChirpToggleInterval = interval;

    /* Toggle PWM with buffer cadence */
    if (++gChirpToggleCount >= gChirpToggleInterval) {
        gChirpToggleCount = 0;
        if (gPWMOn) {
            StopPWM();
        } else {
            StartPWM();
        }
    }
}

/* Simple busy-wait delay using CPU cycles */
static void DelayCycles(uint32_t cycles) {
    while (cycles--) {
        __NOP();
    }
}

/* Cycle LEDs once at startup (~0.3 s total, active-low) before main logic */
static void RunStartupLEDCycle(void) {
    const uint32_t stepDelay = CPUCLK_FREQ / 10; /* ~100 ms per color at 32 MHz */
    const uint32_t totalSteps = 3;              /* Single pass: ~300 ms total */

    for (uint32_t step = 0; step < totalSteps; ++step) {
        uint32_t phase = step % 3;
        /* Turn all LEDs off (active-low -> drive high) */
        DL_GPIO_setPins(GPIO_LED0_PORT, GPIO_LED0_BLUE_PIN);
        DL_GPIO_setPins(GPIO_LED1_PORT, GPIO_LED1_GREEN_PIN | GPIO_LED1_RED_PIN);

        if (phase == 0) {
            DL_GPIO_clearPins(GPIO_LED0_PORT, GPIO_LED0_BLUE_PIN);   /* blue on */
        } else if (phase == 1) {
            DL_GPIO_clearPins(GPIO_LED1_PORT, GPIO_LED1_GREEN_PIN);  /* green on */
        } else {
            DL_GPIO_clearPins(GPIO_LED1_PORT, GPIO_LED1_RED_PIN);    /* red on */
        }

        DelayCycles(stepDelay);
    }

    /* Turn all LEDs off before proceeding */
    DL_GPIO_setPins(GPIO_LED0_PORT, GPIO_LED0_BLUE_PIN);
    DL_GPIO_setPins(GPIO_LED1_PORT, GPIO_LED1_GREEN_PIN | GPIO_LED1_RED_PIN);
}

void SetupDMA0(void) {
    /* Configure DMA Channel 0 for ADC0 */
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)DL_ADC12_getFIFOAddress(ADC12_0_INST));
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)&gADC0Samples[0]);
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, ADC_FIFO_SAMPLES);
    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
}

void SetupDMA1(void) {
    /* Configure DMA Channel 1 for ADC1 */
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)DL_ADC12_getFIFOAddress(ADC12_1_INST));
    DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)&gADC1Samples[0]);
    DL_DMA_setTransferSize(DMA, DMA_CH1_CHAN_ID, ADC_FIFO_SAMPLES);
    DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);
}
int main(void) {

  SYSCFG_DL_init();     /* Also drives PA27 high: MCU 3.0 V + 5 V boost on */
  WaitForPowerRails();
  DisableVrefOutput();  /* Prevent VREF from driving PA23 so PWM can use it */
  InitBuzzerMirror();   /* PA5 = inverted copy of PA23 (TIMG0 CCP0) */
  GreenPWM_Init();      /* TIMA1 ready for the heartbeat fade (clock gated) */
  DisableLEDSubscribers(); /* Turn off event-driven LED toggling */
  RunStartupLEDCycle();  /* One quick active-low LED sweep (~0.3 s) before continuing */
  LOG_Init();
  LOG_PrintStartup();
  /*Setup the timer and tweak to match 25 us*/
  //SetTimerClockCycles(809);  // Current: 25μs period (10Khz)
  SetTimerClockCycles(SAMPLE_TIMER_CYCLES);  /* 30.92 kHz fs -> 7.73 kHz demod */
  
  
  /* DMA setup and configuration */
  SetupDMA0();
  SetupDMA1();
  
  /* Setup interrupts on device */
  NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);  /* Enable ADC0 interrupt */
  NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);  /* Enable ADC1 interrupt */  

  gADC0Done = false;
  gADC1Done = false;

  //Start conversion
  DL_ADC12_startConversion(ADC12_0_INST);
  DL_ADC12_startConversion(ADC12_1_INST);
  
  /* Start timer - BLUE LED should toggle automatically via events */
  DL_TimerG_startCounter(TIMER_0_INST); 

  /* start the PWM Timers*/
  StartPWM(); 
    /* Wait for both ADC buffers to be filled */
    while (false == gADC0Done || false == gADC1Done) {
        __WFE();
    }
    
    SignalResult fft_result, goertzel_result, quad_result;
    RunningAverage avgCh0, avgCh1;
    const uint8_t avgWindowSize = 10;  /* configurable running average window */
    const int16_t rmsThreshold_mV = 50; /* minimum combined RMS to show diff */
    
    // Initialize signal analyzer
    SignalAnalyzer_Init();
    RunningAverage_Init(&avgCh0, avgWindowSize);
    RunningAverage_Init(&avgCh1, avgWindowSize);
    
    // Compare all methods on ADC0 data
    SignalAnalyzer_CompareAll(gADC0Samples, &fft_result, &goertzel_result, &quad_result);

    while (1) {
        /* Check if we have new data to print */
        while (false == gADC0Done || false == gADC1Done) {
        __WFE();
        }        
        
        bool positionActive = false;

        /* Process signal analysis directly */
        if (FFT_IsEnabled()) {
            SignalResult result0, result1;
            
            // Process with Goertzel method (fastest)
            SignalAnalyzer_ProcessBuffer(gADC0Samples, ANALYSIS_GOERTZEL, &result0);
            SignalAnalyzer_ProcessBuffer(gADC1Samples, ANALYSIS_GOERTZEL, &result1);

            // Apply running average to RMS mV and update dBV accordingly
            int16_t avg_mV0 = RunningAverage_AddSample(&avgCh0, result0.magnitude_rms_mV);
            int16_t avg_mV1 = RunningAverage_AddSample(&avgCh1, result1.magnitude_rms_mV);
            result0.magnitude_rms_mV = avg_mV0;
            result1.magnitude_rms_mV = avg_mV1;
            result0.magnitude_dbv = SignalAnalyzer_ConvertToDBV((float)avg_mV0 / 1000.0f);
            result1.magnitude_dbv = SignalAnalyzer_ConvertToDBV((float)avg_mV1 / 1000.0f);
            
            // Log averaged results and channel difference when above threshold
            LOG_PutString("AVG CH0=");
            LOG_PrintNumber((uint32_t)avg_mV0);
            LOG_PutString("mV, AVG CH1=");
            LOG_PrintNumber((uint32_t)avg_mV1);
            LOG_PutString("mV");

            int32_t totalRms = (int32_t)avg_mV0 + (int32_t)avg_mV1;
            if (totalRms >= rmsThreshold_mV) {
                positionActive = true;
                int32_t diff = (int32_t)avg_mV0 - (int32_t)avg_mV1;
                int32_t diffAbs = diff < 0 ? -diff : diff;
                LOG_PutString(", DIFF=");
                LOG_PrintNumber((uint32_t)diffAbs);
                LOG_PutString("mV");

                /* Position = (ch0 - ch1) / (ch0 + ch1) */
                float position = 0.0f;
                if (totalRms != 0) {
                    position = (float)diff / (float)totalRms;
                }
                float position_mm = position * LENGTH_MM;

                /* Update chirp based on normalized position */
                Chirp_Update(position_mm, true);

                /* LEDs reflect position */
                SetLEDsForPosition(position_mm, true);

                LOG_PutString(", POS=");
                LOG_PrintFloat(position_mm, 2);
                LOG_PutString("mm");
            } else {
                LOG_PutString(", DIFF=N/A (below threshold)");
                Chirp_Update(0.0f, false);  /* below threshold -> PWM off */
                SetLEDsForPosition(0.0f, false);
            }
            LOG_PutString("\r\n");
        }

        /* Position LEDs already show life while a signal is present
         * (SetLEDsForPosition stops the heartbeat in that case) */
        if (!positionActive) {
            Heartbeat_Update();
        }

        /* Reset flags and restart DMA for next data collection cycle */
        gADC0Done = false;
        gADC1Done = false;
        SetupDMA0();
        SetupDMA1();

    }
}

/* ADC12_0 interrupt handler - properly named according to config */
void ADC12_0_INST_IRQHandler(void) {
  switch (DL_ADC12_getPendingInterrupt(ADC12_0_INST)) {
  case DL_ADC12_IIDX_DMA_DONE:
    gADC0Done = true;
    /* Don't restart DMA immediately - let main loop handle it */
    break;
  default:
    break;
  }
}

/* ADC12_1 interrupt handler - properly named according to config */
void ADC12_1_INST_IRQHandler(void) {
  switch (DL_ADC12_getPendingInterrupt(ADC12_1_INST)) {
  case DL_ADC12_IIDX_DMA_DONE:
    gADC1Done = true;
    /* Don't restart DMA immediately - let main loop handle it */
    break;
  default:
    break;
  }
}
/* Timer interrupt handler for diagnostics */
void TIMER_0_INST_IRQHandler(void) {
  switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST)) {
    case DL_TIMERG_IIDX_ZERO:
      break;
    default:
      break;
  }
}
