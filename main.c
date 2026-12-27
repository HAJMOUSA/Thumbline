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
 * - ADC0 (Channel 1, PA26 = SENSOR1_CH2): Timer-triggered, DMA, FIFO mode
 * - ADC1 (Channel 3, PA18 = SENSOR1_CH1): Timer-triggered, DMA, FIFO mode
 * - TIMG7 triggers both ADCs together every kModes[gMode].cycles cycles
 *   (1024 -> 31.25 kHz for a 7812.5 Hz source, 800 -> 40 kHz for 10 kHz),
 *   putting the source at exactly fs/4. The mode is detected at power-up
 *   (FreqCheck_Run) and saved in flash.
 *   Frequency tracking trims the period by a few counts to follow the tone.
 *
 * Signal processing (signal_analyzer.c):
 * - Gapless ping-pong DMA chunks of 512 samples (~16.4 ms) per channel
 * - Hann-windowed I/Q detection over 2048-sample blocks (~65.5 ms, 23 Hz
 *   noise bandwidth), then a 3-block running average (~200 ms response)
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
 * - DMA Channel 0: ADC0 -> gADC0Buf[2] (ping-pong), Channel 1: ADC1 -> gADC1Buf[2]
 * - Transfer Size: 256 words (512 samples, two 12-bit samples per FIFO word)
 * - The DMA-done ISR re-arms the other buffer at once; the ADC FIFO (12
 *   samples, ~380 us) covers the ISR latency, so no samples are lost.
 *
 * UART Configuration (TODO):
 * - Configure UART in SysConfig (115200 baud recommended)
 * - Update UART_putChar() function with SysConfig-generated instance name
 * - Uncomment UART function calls in main() once configured
 * - Print functions are ready: printBufferPairs(), printBufferPairsCompact(), printBufferSummary()
 */

#include "ti_msp_dl_config.h"
#include "signal_analyzer.h"
#include <stdio.h>
#include <math.h>
#include "logging.h"
#define LENGTH_MM (36.0/2.0f)  /* Physical span used to scale normalized position */

/* Source frequency modes. The sampling timer period in CPU cycles sets
 * fs = CPUCLK_FREQ / period, and the detector sits at fs/4:
 *   7812.5 Hz: 1024 -> 31.25 kHz (default)
 *   10 kHz:     800 -> 40 kHz
 * Frequency tracking trims the period within +-1.5% (internal oscillator +
 * source tolerance). The mode is chosen once at power-up (FreqCheck_Run). */
typedef struct {
    uint32_t cycles;        /* nominal timer period */
    uint32_t minCycles;     /* tracking limits */
    uint32_t maxCycles;
    uint32_t toneHz;        /* source frequency, for the log */
    uint8_t  beeps;         /* power-up beeps that announce this mode */
} FreqMode;

enum { MODE_7K8 = 0, MODE_10K = 1, MODE_COUNT };
static const FreqMode kModes[MODE_COUNT] = {
    { 1024U, 1008U, 1040U,  7812U, 1U },
    {  800U,  788U,  812U, 10000U, 2U },
};
static uint8_t gMode = MODE_7K8;

/* Power-up frequency check: run each mode for FREQ_CHECK_BLOCKS blocks; a mode
 * is "present" when every block has a clean tone (coherence) above the
 * detection level in the wide discriminator band, which covers the clock
 * tolerance. The winner must also beat the other mode by FREQ_CHECK_RATIO
 * (10 dB): a strong tone leaks about -21 dB into the other mode's band. */
#define FREQ_CHECK_BLOCKS    (2U)
#define FREQ_CHECK_MIN_mV    (35.0f)  /* same level as normal detection */
#define FREQ_CHECK_COHERENCE (0.7f)
#define FREQ_CHECK_RATIO     (3.16f)  /* 10 dB */

/* Saved mode: last 1 KB flash sector (exists on G3105 and G3107). Erased only
 * when the mode changes. Reflashing the firmware erases it (back to 7.8 kHz). */
#define SETTINGS_ADDR        (0x00007C00U)
#define SETTINGS_MAGIC       (0x46524551U)   /* "FREQ" */

#define TRACK_MIN_COHERENCE  (0.7f)   /* only follow a clean tone */
#define TRACK_MIN_mV         (5.0f)   /* ch0+ch1 RMS in the discriminator band */
#define TRACK_DEADBAND_STEPS (0.6f)   /* ignore errors under 0.6 count */
#define TRACK_MAX_STEP       (8)      /* counts per block */

/* Detection threshold on ch0+ch1 averaged RMS. 35 mV RMS keeps the detection
 * point of the old 50 mV figure, which was really peak volts (41% high). */
#define RMS_THRESHOLD_mV     (35)
#define AVG_WINDOW_BLOCKS    (3U)     /* x 65.5 ms blocks -> ~200 ms response */

/* One DMA chunk = period * SA_CHUNK CPU cycles (16.4 ms at 7.8 kHz, 12.8 ms
 * at 10 kHz). Timing done in chunks follows the active mode. */
static uint32_t MS_TO_BUFFERS(uint32_t ms) {
    uint64_t bufferCycles = (uint64_t)kModes[gMode].cycles * SA_CHUNK;
    return (uint32_t)((((uint64_t)ms * CPUCLK_FREQ / 1000U) + (bufferCycles / 2U)) / bufferCycles);
}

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

/* Ping-pong DMA buffers: DMA fills gADCxBuf[gADCxFill] while the main loop
 * processes the other one. Two 12-bit samples per 32-bit FIFO word. */
static uint16_t gADC0Buf[2][SA_CHUNK];
static uint16_t gADC1Buf[2][SA_CHUNK];
static volatile uint8_t  gADC0Fill = 0, gADC1Fill = 0;
static volatile uint32_t gADC0Chunks = 0, gADC1Chunks = 0;  /* completed chunks */

static uint32_t gSampleCycles = 1024U;   /* current period; set by SelectMode */

/* Chirp control parameters */
static bool gChirpEnabled = true;
static float gChirpDeadband = 1.0f;             /* Deadband in mm */
static float ChunkRate_Hz(void) {               /* main-loop ticks per second (~61 / ~78) */
    return (float)CPUCLK_FREQ / ((float)kModes[gMode].cycles * (float)SA_CHUNK);
}
static uint32_t gChirpToggleInterval = 0;       /* chunks per toggle */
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

/* Return PA17 to GPIO and park the heartbeat in the dark part of its cycle.
 * After detection ends the LED stays off for (PERIOD - FADE) before the first
 * breath, so brief detection dropouts (one block under threshold) never start
 * a fade: during detection green is plain on/off for the deadband only. */
static void Heartbeat_Stop(void) {
    GreenFade_End();
    gHeartbeatCount = MS_TO_BUFFERS(HEARTBEAT_FADE_MS);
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

/* Chirp mode from position, once per measurement block */
static void Chirp_SetMode(float position_mm, bool active) {
    if (!gChirpEnabled || !active) {
        StopPWM();
        gChirpToggleInterval = 0;
        gChirpToggleCount = 0;
        gChirpMode = CHIRP_OFF;
        return;
    }

    /* 0 Hz = constant tone, otherwise the tone is gated at that rate */
    float targetChirpHz;
    ChirpMode mode;
    if (position_mm > gChirpDeadband) {
        targetChirpHz = 10.0f;   /* positive diff: chirp at 10 Hz */
        mode = CHIRP_POS;
    } else if (position_mm < -gChirpDeadband) {
        targetChirpHz = 6.0f;    /* negative diff: chirp at 6 Hz */
        mode = CHIRP_NEG;
    } else {
        targetChirpHz = 0.0f;    /* within deadband: constant tone */
        mode = CHIRP_CONST;
    }

    if (mode == gChirpMode) {
        return;                  /* keep the running chirp phase */
    }
    gChirpMode = mode;
    gChirpToggleCount = 0;
    StartPWM();

    if (targetChirpHz <= 0.0f) {
        gChirpToggleInterval = 0;
        return;
    }
    /* Chunks per toggle (half-period): 10 Hz -> 3 (10.2 Hz), 6 Hz -> 5 (6.1 Hz) */
    uint32_t interval = (uint32_t)((ChunkRate_Hz() / (targetChirpHz * 2.0f)) + 0.5f);
    gChirpToggleInterval = (interval == 0U) ? 1U : interval;
}

/* Gate the tone on/off at the chirp rate, once per DMA chunk */
static void Chirp_Tick(void) {
    if (gChirpToggleInterval == 0U) {
        return;
    }
    if (++gChirpToggleCount >= gChirpToggleInterval) {
        gChirpToggleCount = 0;
        if (gPWMOn) {
            StopPWM();
        } else {
            StartPWM();
        }
    }
}

static float SampleRate_Hz(void) {
    return (float)CPUCLK_FREQ / (float)gSampleCycles;
}

/* Keep the tone at fs/4 by trimming the sample-timer period.
 * Returns true if the period changed (the current block is then mixed-rate). */
static bool Tracking_Update(const SignalResult *r) {
    if (r->coherence < TRACK_MIN_COHERENCE || r->wideRms_mV < TRACK_MIN_mV) {
        return false;
    }
    /* d(fs/4)/dL = -CPUCLK/(4 L^2): ~-7.6 Hz per count at L = 1024 */
    float stepHz = (float)CPUCLK_FREQ / (4.0f * (float)gSampleCycles * (float)gSampleCycles);
    float counts = r->freqError_Hz / stepHz;
    if (fabsf(counts) < TRACK_DEADBAND_STEPS) {
        return false;
    }
    int32_t delta = (int32_t)(counts + ((counts > 0.0f) ? 0.5f : -0.5f));
    if (delta > TRACK_MAX_STEP)  delta = TRACK_MAX_STEP;
    if (delta < -TRACK_MAX_STEP) delta = -TRACK_MAX_STEP;

    int32_t next = (int32_t)gSampleCycles - delta;   /* tone high -> shorter period */
    if (next < (int32_t)kModes[gMode].minCycles) next = (int32_t)kModes[gMode].minCycles;
    if (next > (int32_t)kModes[gMode].maxCycles) next = (int32_t)kModes[gMode].maxCycles;
    if ((uint32_t)next == gSampleCycles) {
        return false;
    }

    gSampleCycles = (uint32_t)next;
    SetTimerClockCycles(gSampleCycles);

    LOG_PutString("Retune: df=");
    LOG_PrintFloat(r->freqError_Hz, 1);
    LOG_PutString("Hz -> period ");
    LOG_PrintNumber(gSampleCycles);
    LOG_PutString(", detector ");
    LOG_PrintFloat(SampleRate_Hz() / 4.0f, 1);
    LOG_PutString("Hz\r\n");
    return true;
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

/* Point a DMA channel at the next ping-pong buffer (SA_CHUNK samples) */
static void ArmDMA0(uint16_t *dest) {
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)DL_ADC12_getFIFOAddress(ADC12_0_INST));
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)dest);
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, SA_CHUNK / 2U);
    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
}

static void ArmDMA1(uint16_t *dest) {
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)DL_ADC12_getFIFOAddress(ADC12_1_INST));
    DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)dest);
    DL_DMA_setTransferSize(DMA, DMA_CH1_CHAN_ID, SA_CHUNK / 2U);
    DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);
}

/* Once per block: average, log, and drive LEDs/chirp from the result.
 * Returns true while a position signal is present. */
static bool ReportBlock(const SignalResult *r, RunningAverage *avgCh0, RunningAverage *avgCh1) {
    int16_t avg_mV0 = RunningAverage_AddSample(avgCh0, (int16_t)(r->rms_mV[0] + 0.5f));
    int16_t avg_mV1 = RunningAverage_AddSample(avgCh1, (int16_t)(r->rms_mV[1] + 0.5f));
    bool active = false;

    LOG_PutString("AVG CH0=");
    LOG_PrintNumber((uint32_t)avg_mV0);
    LOG_PutString("mV, AVG CH1=");
    LOG_PrintNumber((uint32_t)avg_mV1);
    LOG_PutString("mV");

    int32_t totalRms = (int32_t)avg_mV0 + (int32_t)avg_mV1;
    if (totalRms >= RMS_THRESHOLD_mV) {
        active = true;
        int32_t diff = (int32_t)avg_mV0 - (int32_t)avg_mV1;
        int32_t diffAbs = diff < 0 ? -diff : diff;
        LOG_PutString(", DIFF=");
        LOG_PrintNumber((uint32_t)diffAbs);
        LOG_PutString("mV");

        /* Position = (ch0 - ch1) / (ch0 + ch1) */
        float position_mm = ((float)diff / (float)totalRms) * LENGTH_MM;

        Chirp_SetMode(position_mm, true);
        SetLEDsForPosition(position_mm, true);

        LOG_PutString(", POS=");
        LOG_PrintFloat(position_mm, 2);
        LOG_PutString("mm");
    } else {
        LOG_PutString(", DIFF=N/A (below threshold)");
        Chirp_SetMode(0.0f, false);
        SetLEDsForPosition(0.0f, false);
    }
    LOG_PutString("\r\n");
    return active;
}

/* ---- Saved frequency mode (flash) ----
 * Reserves the settings sector so the linker never places code there. The
 * image carries it as all-ones (blank). Record = { magic, mode | ~mode << 16 }
 * in one 64-bit flash word. */
__attribute__((location(SETTINGS_ADDR), used, retain))
const uint32_t kSettingsSector[256] = { [0 ... 255] = 0xFFFFFFFFU };

static bool Settings_Load(uint8_t *mode) {
    const volatile uint32_t *rec = (const volatile uint32_t *)SETTINGS_ADDR;
    uint32_t w0 = rec[0];
    uint32_t w1 = rec[1];
    uint32_t m = w1 & 0xFFFFU;
    if (w0 != SETTINGS_MAGIC || m != ((~w1 >> 16) & 0xFFFFU) || m >= MODE_COUNT) {
        return false;
    }
    *mode = (uint8_t)m;
    return true;
}

static bool Settings_Save(uint8_t mode) {
    uint32_t rec[2] = { SETTINGS_MAGIC, (uint32_t)mode | ((~(uint32_t)mode & 0xFFFFU) << 16) };

    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, SETTINGS_ADDR, DL_FLASHCTL_REGION_SELECT_MAIN);
    if (DL_FlashCTL_eraseMemoryFromRAM(FLASHCTL, SETTINGS_ADDR,
            DL_FLASHCTL_COMMAND_SIZE_SECTOR) != DL_FLASHCTL_COMMAND_STATUS_PASSED) {
        return false;
    }
    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, SETTINGS_ADDR, DL_FLASHCTL_REGION_SELECT_MAIN);
    if (DL_FlashCTL_programMemoryFromRAM64WithECCGenerated(FLASHCTL, SETTINGS_ADDR,
            rec) != DL_FLASHCTL_COMMAND_STATUS_PASSED) {
        return false;
    }
    uint8_t check;
    return Settings_Load(&check) && (check == mode);
}

/* ---- Chunk stream ----
 * The DMA ISRs count finished chunks; the main loop consumes them in order. */
static uint32_t gProcessed = 0;
static uint32_t gSkipChunks = 0;

/* Drop the partial block and the chunk in flight (it may straddle a rate
 * change or a stall) and continue from the next complete chunk. */
static void Sampling_Resync(void) {
    uint32_t c0 = gADC0Chunks, c1 = gADC1Chunks;
    gProcessed = (c0 < c1) ? c0 : c1;
    gSkipChunks = 1U;
    SignalAnalyzer_Restart();
}

/* Wait for the next chunk pair. Returns false if it has to be skipped. */
static bool Sampling_NextChunk(const uint16_t **ch0, const uint16_t **ch1) {
    while (gADC0Chunks == gProcessed || gADC1Chunks == gProcessed) {
        __WFE();
    }
    uint32_t c0 = gADC0Chunks;
    uint32_t c1 = gADC1Chunks;
    if (c0 != gProcessed + 1U || c1 != gProcessed + 1U) {
        /* Fell behind and a buffer was overwritten: resync, drop the block */
        gProcessed = (c0 < c1) ? c0 : c1;
        SignalAnalyzer_Restart();
        return false;
    }
    gProcessed++;
    if (gSkipChunks > 0U) {
        gSkipChunks--;
        return false;
    }
    /* The finished buffer is the one DMA is not filling */
    *ch0 = gADC0Buf[gADC0Fill ^ 1U];
    *ch1 = gADC1Buf[gADC1Fill ^ 1U];
    return true;
}

/* Switch the sample rate to a mode's nominal period (tracking restarts there) */
static void SelectMode(uint8_t mode) {
    gMode = mode;
    gSampleCycles = kModes[mode].cycles;
    SetTimerClockCycles(gSampleCycles);
    Sampling_Resync();
}

/* Run one mode for FREQ_CHECK_BLOCKS blocks. Returns the weakest block's
 * wide-band level; *present is true when every block passed. */
static float FreqCheck_Measure(uint8_t mode, bool *present) {
    SignalResult r;
    uint32_t blocks = 0;
    float level = 1.0e9f;
    bool ok = true;

    SelectMode(mode);
    while (blocks < FREQ_CHECK_BLOCKS) {
        const uint16_t *ch0, *ch1;
        if (!Sampling_NextChunk(&ch0, &ch1)) {
            continue;
        }
        if (SignalAnalyzer_ProcessChunk(ch0, ch1, SampleRate_Hz(), &r)) {
            blocks++;
            if (r.wideRms_mV < level) {
                level = r.wideRms_mV;
            }
            if (r.wideRms_mV < FREQ_CHECK_MIN_mV || r.coherence < FREQ_CHECK_COHERENCE) {
                ok = false;
            }
        }
    }
    *present = ok;
    return level;
}

/* Power-up check (buzzer silent). 10 kHz if it is clearly present; 7.8 kHz if
 * that is clearly present; otherwise (no beam or unclear) the saved mode,
 * which defaults to 7.8 kHz. Saves only when the mode changes. Takes about
 * 0.25 s. Leaves the chosen mode selected. */
static void FreqCheck_Run(void) {
    uint8_t saved = MODE_7K8;
    bool haveSaved = Settings_Load(&saved);

    bool p10, p78;
    float l10 = FreqCheck_Measure(MODE_10K, &p10);
    float l78 = FreqCheck_Measure(MODE_7K8, &p78);

    uint8_t chosen = saved;
    const char *why = haveSaved ? "kept saved" : "default";
    if (p10 && l10 >= FREQ_CHECK_RATIO * l78) {
        chosen = MODE_10K;
        why = "detected";
    } else if (p78 && l78 >= FREQ_CHECK_RATIO * l10) {
        chosen = MODE_7K8;
        why = "detected";
    }

    LOG_PutString("Freq check: 10k=");
    LOG_PrintFloat(l10, 1);
    LOG_PutString(p10 ? "mV ok, 7.8k=" : "mV no, 7.8k=");
    LOG_PrintFloat(l78, 1);
    LOG_PutString(p78 ? "mV ok -> " : "mV no -> ");
    LOG_PrintNumber(kModes[chosen].toneHz);
    LOG_PutString("Hz (");
    LOG_PutString(why);
    /* Blank flash already means 7.8 kHz, so only write a real change */
    bool needSave = haveSaved ? (chosen != saved) : (chosen != MODE_7K8);
    if (needSave) {
        LOG_PutString(Settings_Save(chosen) ? ", saved" : ", SAVE FAILED");
    }
    LOG_PutString(")\r\n");

    SelectMode(chosen);
}

/* Announce the active mode: 1 beep = 7.8 kHz, 2 beeps = 10 kHz */
static void BeepMode(void) {
    for (uint8_t i = 0; i < kModes[gMode].beeps; i++) {
        StartPWM();
        delay_cycles(CPUCLK_FREQ / 1000U * 80U);    /* 80 ms on */
        StopPWM();
        delay_cycles(CPUCLK_FREQ / 1000U * 120U);   /* 120 ms gap */
    }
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
  SetTimerClockCycles(gSampleCycles);  /* 7.8 kHz mode until the check decides */

  /* Build the Hann table before sampling starts */
  SignalAnalyzer_Init();
  RunningAverage avgCh0, avgCh1;
  RunningAverage_Init(&avgCh0, AVG_WINDOW_BLOCKS);
  RunningAverage_Init(&avgCh1, AVG_WINDOW_BLOCKS);

  /* DMA fills buffer 0 first; the ISRs ping-pong from there */
  ArmDMA0(gADC0Buf[0]);
  ArmDMA1(gADC1Buf[0]);
  NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
  NVIC_EnableIRQ(ADC12_1_INST_INT_IRQN);

  DL_ADC12_startConversion(ADC12_0_INST);
  DL_ADC12_startConversion(ADC12_1_INST);
  DL_TimerG_startCounter(TIMER_0_INST);

  /* Pick 7.8 or 10 kHz with the buzzer silent, then announce it
   * (1 beep = 7.8 kHz, 2 beeps = 10 kHz). Sampling keeps running. */
  FreqCheck_Run();
  BeepMode();
  Sampling_Resync();    /* the beeps blocked the loop: start clean */

  bool positionActive = false;
  SignalResult result;

  while (1) {
      const uint16_t *ch0, *ch1;
      if (!Sampling_NextChunk(&ch0, &ch1)) {
          continue;
      }

      Chirp_Tick();

      if (SignalAnalyzer_ProcessChunk(ch0, ch1, SampleRate_Hz(), &result)) {
          positionActive = ReportBlock(&result, &avgCh0, &avgCh1);
          if (Tracking_Update(&result)) {
              SignalAnalyzer_Restart();   /* next block starts at the new rate */
          }
      }

      /* Position LEDs already show life while a signal is present
       * (SetLEDsForPosition stops the heartbeat in that case) */
      if (!positionActive) {
          Heartbeat_Update();
      }
  }
}

/* ADC DMA-done ISRs: switch to the other buffer and re-arm at once, so
 * sampling is gapless; the main loop processes the buffer just filled. */
void ADC12_0_INST_IRQHandler(void) {
  switch (DL_ADC12_getPendingInterrupt(ADC12_0_INST)) {
  case DL_ADC12_IIDX_DMA_DONE:
    gADC0Fill ^= 1U;
    ArmDMA0(gADC0Buf[gADC0Fill]);
    gADC0Chunks++;
    break;
  default:
    break;
  }
}

void ADC12_1_INST_IRQHandler(void) {
  switch (DL_ADC12_getPendingInterrupt(ADC12_1_INST)) {
  case DL_ADC12_IIDX_DMA_DONE:
    gADC1Fill ^= 1U;
    ArmDMA1(gADC1Buf[gADC1Fill]);
    gADC1Chunks++;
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
