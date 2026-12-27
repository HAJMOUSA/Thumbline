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
 * - ADC0: sequence MEM0 = ch1 (PA26, SENSOR1_CH2 stage 2, high gain),
 *         MEM1 = ch3 (PA24, channel-2 stage-1 tap, low gain)
 * - ADC1: sequence MEM0 = ch3 (PA18, SENSOR1_CH1 stage 2, high gain),
 *         MEM1 = ch8 (PA22, channel-1 stage-1 tap, low gain)
 * - Both: timer-triggered (one sequence per trigger), DMA, FIFO mode; each
 *   32-bit FIFO word holds one (high, low) pair.
 * - Per block the firmware uses stage 2 unless it clips, then both channels
 *   switch to stage 1 scaled by the measured stage-2/stage-1 gain ratio
 *   (see SelectPath). Position always uses one path for both channels.
 * - TIMG7 triggers both ADCs together every SAMPLE_TIMER_NOMINAL cycles
 *   (1024 -> 31.25 kHz), putting the 7812.5 Hz source at exactly fs/4.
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
 * - RED LED (PA6):    Positive position indicator (moved from PA22, now an ADC input)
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
 * - Transfer Size: SA_CHUNK words = 512 (high, low) sample pairs per chunk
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

/* Sampling timer period in CPU cycles: fs = CPUCLK_FREQ / period, and the
 * detector sits at fs/4. 1024 -> 31.25 kHz -> 7812.5 Hz. */
#define SAMPLE_TIMER_NOMINAL (1024U)

/* Frequency tracking: trim the period to keep the tone at fs/4. One count is
 * ~7.6 Hz at 7.8 kHz; the limits allow +-1.6% (internal oscillator + source). */
#define SAMPLE_TIMER_MIN     (1008U)
#define SAMPLE_TIMER_MAX     (1040U)
#define TRACK_MIN_COHERENCE  (0.7f)   /* only follow a clean tone */
#define TRACK_MIN_mV         (5.0f)   /* ch0+ch1 RMS in the discriminator band */
#define TRACK_DEADBAND_STEPS (0.6f)   /* ignore errors under 0.6 count */
#define TRACK_MAX_STEP       (8)      /* counts per block */

/* Detection threshold on ch0+ch1 averaged RMS. 35 mV RMS keeps the detection
 * point of the old 50 mV figure, which was really peak volts (41% high). */
#define RMS_THRESHOLD_mV     (35)
#define AVG_WINDOW_BLOCKS    (3U)     /* x 65.5 ms blocks -> ~200 ms response */

/* Dual-gain path selection. Levels are in stage-2-equivalent mV RMS, so the
 * threshold and position maths are the same on either path. */
#define CLIP_MARGIN_COUNTS   (40U)    /* a sample this close to 0 or 4095 = clipped */
#define GAIN_RATIO_NOMINAL   (40.7f)  /* stage-2 gain at 7.8 kHz (model, 100k||100p) */
#define GAIN_RATIO_MIN       (20.0f)  /* accept measured ratios in this range only */
#define GAIN_RATIO_MAX       (80.0f)
#define CAL_LO_MIN_mV        (2.0f)   /* stage-1 level needed to measure the ratio */
#define CAL_HI_MAX_mV        (600.0f) /* stage-2 level well below clipping */
#define CAL_SMOOTHING        (8.0f)   /* ratio IIR: 1/8 of each new measurement */
#define HI_RETURN_mV         (450.0f) /* predicted stage-2 RMS to go back to stage 2 */
#define HI_RETURN_BLOCKS     (3U)     /* ... held for this many blocks */

/* One DMA chunk = SAMPLE_TIMER_NOMINAL * SA_CHUNK CPU cycles (~16.4 ms) */
#define BUFFER_CYCLES     ((uint64_t)SAMPLE_TIMER_NOMINAL * SA_CHUNK)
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

/* Ping-pong DMA buffers: DMA fills gADCxBuf[gADCxFill] while the main loop
 * processes the other one. One (high, low) pair per 32-bit FIFO word, so
 * 2 * SA_CHUNK uint16 per buffer. Word-aligned for the 32-bit DMA writes. */
static uint16_t gADC0Buf[2][2U * SA_CHUNK] __attribute__((aligned(4)));
static uint16_t gADC1Buf[2][2U * SA_CHUNK] __attribute__((aligned(4)));
static volatile uint8_t  gADC0Fill = 0, gADC1Fill = 0;
static volatile uint32_t gADC0Chunks = 0, gADC1Chunks = 0;  /* completed chunks */

static uint32_t gSampleCycles = SAMPLE_TIMER_NOMINAL;

/* Chirp control parameters */
static bool gChirpEnabled = true;
static float gChirpDeadband = 1.0f;             /* Deadband in mm */
static const float gChunkRate_Hz =              /* main-loop ticks per second (~61) */
    (float)CPUCLK_FREQ / ((float)SAMPLE_TIMER_NOMINAL * (float)SA_CHUNK);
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
    uint32_t interval = (uint32_t)((gChunkRate_Hz / (targetChirpHz * 2.0f)) + 0.5f);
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
    if (next < (int32_t)SAMPLE_TIMER_MIN) next = (int32_t)SAMPLE_TIMER_MIN;
    if (next > (int32_t)SAMPLE_TIMER_MAX) next = (int32_t)SAMPLE_TIMER_MAX;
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

/* Point a DMA channel at the next ping-pong buffer (SA_CHUNK sample pairs) */
static void ArmDMA0(uint16_t *dest) {
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)DL_ADC12_getFIFOAddress(ADC12_0_INST));
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t)dest);
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, SA_CHUNK);   /* words = sample pairs */
    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);
}

static void ArmDMA1(uint16_t *dest) {
    DL_DMA_setSrcAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)DL_ADC12_getFIFOAddress(ADC12_1_INST));
    DL_DMA_setDestAddr(DMA, DMA_CH1_CHAN_ID, (uint32_t)dest);
    DL_DMA_setTransferSize(DMA, DMA_CH1_CHAN_ID, SA_CHUNK);   /* words = sample pairs */
    DL_DMA_enableChannel(DMA, DMA_CH1_CHAN_ID);
}

/* ---- Dual-gain path selection ----
 * Stage 2 (high gain) is used unless any of its samples clipped in the block.
 * Then both channels switch to the stage-1 tap, scaled by gGainRatio so the
 * levels stay in stage-2-equivalent mV. Back to stage 2 only once the
 * predicted stage-2 level has stayed under HI_RETURN_mV for HI_RETURN_BLOCKS.
 * Both channels always use the same path: position is a ratio of the two. */
static float   gGainRatio[2] = { GAIN_RATIO_NOMINAL, GAIN_RATIO_NOMINAL };
static bool    gUseLow = false;
static uint8_t gHiOkBlocks = 0;

static bool IsClipped(const SignalResult *r, uint32_t s) {
    return (r->minRaw[s] <= CLIP_MARGIN_COUNTS) ||
           (r->maxRaw[s] >= (4095U - CLIP_MARGIN_COUNTS));
}

/* Measure stage-2/stage-1 ratio per channel where both paths are valid */
static void CalibrateGainRatio(const SignalResult *r, bool hiClip, bool loClip) {
    if (hiClip || loClip) {
        return;
    }
    for (uint32_t ch = 0; ch < 2U; ch++) {
        float hi = r->rms_mV[SA_HI0 + ch];
        float lo = r->rms_mV[SA_LO0 + ch];
        if (lo < CAL_LO_MIN_mV || hi > CAL_HI_MAX_mV) {
            continue;
        }
        float ratio = hi / lo;
        if (ratio >= GAIN_RATIO_MIN && ratio <= GAIN_RATIO_MAX) {
            gGainRatio[ch] += (ratio - gGainRatio[ch]) / CAL_SMOOTHING;
        }
    }
}

static void SelectPath(const SignalResult *r, bool hiClip) {
    if (hiClip) {
        gUseLow = true;
        gHiOkBlocks = 0;
        return;
    }
    if (!gUseLow) {
        return;
    }
    float pred0 = r->rms_mV[SA_LO0] * gGainRatio[0];
    float pred1 = r->rms_mV[SA_LO1] * gGainRatio[1];
    float pred = (pred0 > pred1) ? pred0 : pred1;
    if (pred < HI_RETURN_mV) {
        if (++gHiOkBlocks >= HI_RETURN_BLOCKS) {
            gUseLow = false;
            gHiOkBlocks = 0;
        }
    } else {
        gHiOkBlocks = 0;
    }
}

/* Once per block: pick the gain path, average, log, and drive LEDs/chirp.
 * Returns true while a position signal is present.
 * Log line: P=<HI|LO> S2=<hi0>/<hi1> S1=<lo0>/<lo1> K=<k0>/<k1> AVG=<a0>/<a1>
 *           [CLIP2] [CLIP1] then POS=<mm> or "below". S2/S1 are raw tone RMS
 *           at the ADC pins (mV); AVG is stage-2-equivalent mV. */
static bool ReportBlock(const SignalResult *r, RunningAverage *avgCh0, RunningAverage *avgCh1) {
    bool hiClip = IsClipped(r, SA_HI0) || IsClipped(r, SA_HI1);
    bool loClip = IsClipped(r, SA_LO0) || IsClipped(r, SA_LO1);

    CalibrateGainRatio(r, hiClip, loClip);
    SelectPath(r, hiClip);

    float v0 = gUseLow ? r->rms_mV[SA_LO0] * gGainRatio[0] : r->rms_mV[SA_HI0];
    float v1 = gUseLow ? r->rms_mV[SA_LO1] * gGainRatio[1] : r->rms_mV[SA_HI1];
    float avg_mV0 = RunningAverage_AddSample(avgCh0, v0);
    float avg_mV1 = RunningAverage_AddSample(avgCh1, v1);
    bool active = false;

    LOG_PutString(gUseLow ? "P=LO S2=" : "P=HI S2=");
    LOG_PrintFloat(r->rms_mV[SA_HI0], 1);
    LOG_PutString("/");
    LOG_PrintFloat(r->rms_mV[SA_HI1], 1);
    LOG_PutString(" S1=");
    LOG_PrintFloat(r->rms_mV[SA_LO0], 1);
    LOG_PutString("/");
    LOG_PrintFloat(r->rms_mV[SA_LO1], 1);
    LOG_PutString(" K=");
    LOG_PrintFloat(gGainRatio[0], 1);
    LOG_PutString("/");
    LOG_PrintFloat(gGainRatio[1], 1);
    LOG_PutString(" AVG=");
    LOG_PrintNumber((uint32_t)(avg_mV0 + 0.5f));
    LOG_PutString("/");
    LOG_PrintNumber((uint32_t)(avg_mV1 + 0.5f));
    if (hiClip) {
        LOG_PutString(" CLIP2");
    }
    if (loClip) {
        LOG_PutString(" CLIP1");     /* even stage 1 clipped: reading unreliable */
    }

    float totalRms = avg_mV0 + avg_mV1;
    if (totalRms >= (float)RMS_THRESHOLD_mV) {
        active = true;
        /* Position = (ch0 - ch1) / (ch0 + ch1) */
        float position_mm = ((avg_mV0 - avg_mV1) / totalRms) * LENGTH_MM;

        Chirp_SetMode(position_mm, true);
        SetLEDsForPosition(position_mm, true);

        LOG_PutString(" POS=");
        LOG_PrintFloat(position_mm, 2);
        LOG_PutString("mm");
    } else {
        LOG_PutString(" below");
        Chirp_SetMode(0.0f, false);
        SetLEDsForPosition(0.0f, false);
    }
    LOG_PutString("\r\n");
    return active;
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
  SetTimerClockCycles(gSampleCycles);  /* 31.25 kHz fs -> 7812.5 Hz detector */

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

  StartPWM();   /* short boot beep; the first block result sets the chirp */

  uint32_t processed = 0;
  bool positionActive = false;
  SignalResult result;

  while (1) {
      /* Wait until both channels have a new chunk */
      while (gADC0Chunks == processed || gADC1Chunks == processed) {
          __WFE();
      }
      uint32_t c0 = gADC0Chunks;
      uint32_t c1 = gADC1Chunks;
      if (c0 != processed + 1U || c1 != processed + 1U) {
          /* Fell behind and a buffer was overwritten: resync, drop the block */
          processed = (c0 < c1) ? c0 : c1;
          SignalAnalyzer_Restart();
          continue;
      }
      processed++;

      Chirp_Tick();

      /* The finished buffer is the one DMA is not filling */
      const uint16_t *ch0 = gADC0Buf[gADC0Fill ^ 1U];
      const uint16_t *ch1 = gADC1Buf[gADC1Fill ^ 1U];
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
