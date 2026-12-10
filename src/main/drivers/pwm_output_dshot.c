/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#ifdef USE_DSHOT

#include "build/debug.h"

#include "drivers/io.h"
#include "timer.h"
#include "drivers/dma_reqmap.h"
#if defined(STM32F4)
#include "stm32f4xx.h"
#endif
#include "pwm_output.h"
#include "drivers/nvic.h"
#include "drivers/time.h"
#include "dma.h"
#include "rcc.h"

static uint8_t dmaMotorTimerCount = 0;
static motorDmaTimer_t dmaMotorTimers[MAX_DMA_TIMERS];
static motorDmaOutput_t dmaMotors[MAX_SUPPORTED_MOTORS];

motorDmaOutput_t *getMotorDmaOutput(uint8_t index) {
    return &dmaMotors[index];
}

// configureTimer is true for every channel of a shared burst-DMA timer, not just the
// first, so this claim is attempted once per channel; a stream already held by this
// same owner must be re-claimable.
static bool dshotDmaClaim(dmaIdentifier_e identifier, resourceOwner_e owner, uint8_t resourceIndex) {
    if (dmaGetOwner(identifier) == owner && dmaGetResourceIndex(identifier) == resourceIndex) {
        return true;
    }
    return dmaAllocate(identifier, owner, resourceIndex);
}

#ifdef USE_DSHOT_TELEMETRY
// time the first line switched to input in this cycle; 0 when every line is an output
static FAST_RAM_ZERO_INIT volatile timeUs_t inputStampUs; // set in the DMA interrupt

static void dshotEnableChannels(uint8_t motorCount) {
    for (int i = 0; i < motorCount; i++) {
        motorDmaOutput_t *const motor = &dmaMotors[i];
        if (!motor->configured) {
            continue;
        }
        if (motor->timerHardware->output & TIMER_OUTPUT_N_CHANNEL) {
            TIM_CCxNCmd(motor->timerHardware->tim, motor->timerHardware->channel, TIM_CCxN_Enable);
        } else {
            TIM_CCxCmd(motor->timerHardware->tim, motor->timerHardware->channel, TIM_CCx_Enable);
        }
    }
}

static FAST_CODE void pwmDshotSetDirectionOutput(motorDmaOutput_t *const motor) {
    const timerHardware_t *const timerHardware = motor->timerHardware;
    TIM_TypeDef *timer = timerHardware->tim;
    DMA_DeInit(motor->dmaRef);
    motor->isInput = false;
    timerOCPreloadConfig(timer, timerHardware->channel, TIM_OCPreload_Disable);
    timerOCInit(timer, timerHardware->channel, &motor->ocInitStruct);
    timerOCPreloadConfig(timer, timerHardware->channel, TIM_OCPreload_Enable);
    motor->dmaInitStruct.DMA_DIR = DMA_DIR_MemoryToPeripheral;
    DMA_Init(motor->dmaRef, &motor->dmaInitStruct);
    DMA_ITConfig(motor->dmaRef, DMA_IT_TC, ENABLE);
}

static FAST_CODE void pwmDshotSetDirectionInput(motorDmaOutput_t *const motor) {
    TIM_TypeDef *timer = motor->timerHardware->tim;
    DMA_DeInit(motor->dmaRef);
    motor->isInput = true;
    if (!inputStampUs) {
        inputStampUs = micros();
    }
    TIM_ARRPreloadConfig(timer, ENABLE); // only update the period once all channels are done
    timer->ARR = 0xffffffff;
    TIM_ICInit(timer, &motor->icInitStruct);
    motor->dmaInitStruct.DMA_DIR = DMA_DIR_PeripheralToMemory;
    DMA_Init(motor->dmaRef, &motor->dmaInitStruct);
}

FAST_CODE_NOINLINE bool pwmStartDshotMotorUpdate(uint8_t motorCount) {
    if (!useDshotTelemetry) {
        return true;
    }
    if (inputStampUs) {
        // every ESC must have finished answering before its line is driven again
        const timeDelta_t usSinceInput = cmpTimeUs(micros(), inputStampUs);
        for (int i = 0; i < motorCount; i++) {
            if (usSinceInput >= 0 && usSinceInput < dmaMotors[i].dshotTelemetryDeadtimeUs) {
                return false;
            }
        }
    }
    for (int i = 0; i < motorCount; i++) {
        motorDmaOutput_t *const motor = &dmaMotors[i];
        if (!motor->configured) {
            continue;
        }
        if (motor->isInput) {
            const uint32_t edges = GCR_TELEMETRY_INPUT_LEN - DMA_GetCurrDataCounter(motor->dmaRef);
            TIM_DMACmd(motor->timerHardware->tim, motor->timerDmaSource, DISABLE);
            if (edges > MIN_GCR_EDGES) {
                dshotTelemetryMotorState_t *const state = &dshotTelemetryState.motorState[i];
                state->readCount++;
                const uint32_t value = decodeDshotTelemetryPacket(motor->dmaBuffer, edges);
                if (value != 0xffff) {
                    state->telemetryValue = value;
                    state->telemetryActive = true;
                    if (i < 4) {
                        DEBUG_SET(DEBUG_DSHOT_RPM_TELEMETRY, i, value);
                    }
                } else {
                    state->invalidCount++;
                }
            }
        }
        pwmDshotSetDirectionOutput(motor);
    }
    inputStampUs = 0;
    dshotEnableChannels(motorCount);
    return true;
}
#endif

uint8_t getTimerIndex(TIM_TypeDef *timer) {
    for (int i = 0; i < dmaMotorTimerCount; i++) {
        if (dmaMotorTimers[i].timer == timer) {
            return i;
        }
    }
    dmaMotorTimers[dmaMotorTimerCount++].timer = timer;
    return dmaMotorTimerCount - 1;
}

void pwmWriteDshotInt(uint8_t index, uint16_t value) {
    motorDmaOutput_t *const motor = &dmaMotors[index];
    if (!motor->configured) {
        return;
    }
    /*If there is a command ready to go overwrite the value and send that instead*/
    if (pwmDshotCommandIsProcessing()) {
        value = pwmGetDshotCommand(index);
        if (value) {
            motor->requestTelemetry = true;
        }
    }
    motor->value = value;
    uint16_t packet = prepareDshotPacket(motor);
    uint8_t bufferSize;
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        bufferSize = loadDmaBuffer(&motor->timer->dmaBurstBuffer[timerLookupChannelIndex(motor->timerHardware->channel)], 4, packet);
        motor->timer->dmaBurstLength = bufferSize * 4;
    } else
#endif
    {
        bufferSize = loadDmaBuffer(motor->dmaBuffer, 1, packet);
        motor->timer->timerDmaSources |= motor->timerDmaSource;
        DMA_SetCurrDataCounter(motor->dmaRef, bufferSize);
        DMA_Cmd(motor->dmaRef, ENABLE);
    }
}

void pwmCompleteDshotMotorUpdate(uint8_t motorCount) {
    UNUSED(motorCount);
    /* If there is a dshot command loaded up, time it correctly with motor update*/
    if (pwmDshotCommandIsQueued()) {
        if (!pwmDshotCommandOutputIsEnabled(motorCount)) {
            return;
        }
    }
    for (int i = 0; i < dmaMotorTimerCount; i++) {
#ifdef USE_DSHOT_DMAR
        if (useBurstDshot) {
            DMA_SetCurrDataCounter(dmaMotorTimers[i].dmaBurstRef, dmaMotorTimers[i].dmaBurstLength);
            DMA_Cmd(dmaMotorTimers[i].dmaBurstRef, ENABLE);
            TIM_DMAConfig(dmaMotorTimers[i].timer, TIM_DMABase_CCR1, TIM_DMABurstLength_4Transfers);
            TIM_DMACmd(dmaMotorTimers[i].timer, TIM_DMA_Update, ENABLE);
        } else
#endif
        {
#ifdef USE_DSHOT_TELEMETRY
            if (useDshotTelemetry) {
                // the input phase stretched the period to capture the answer
                TIM_ARRPreloadConfig(dmaMotorTimers[i].timer, DISABLE);
                dmaMotorTimers[i].timer->ARR = dmaMotorTimers[i].outputPeriod;
                TIM_ARRPreloadConfig(dmaMotorTimers[i].timer, ENABLE);
            }
#endif
            TIM_SetCounter(dmaMotorTimers[i].timer, 0);
            TIM_DMACmd(dmaMotorTimers[i].timer, dmaMotorTimers[i].timerDmaSources, ENABLE);
            dmaMotorTimers[i].timerDmaSources = 0;
        }
    }
}

FAST_CODE static void motor_DMA_IRQHandler(dmaChannelDescriptor_t *descriptor) {
    if (DMA_GET_FLAG_STATUS(descriptor, DMA_IT_TCIF)) {
        motorDmaOutput_t * const motor = &dmaMotors[descriptor->userParam];
#ifdef USE_DSHOT_TELEMETRY
        if (motor->isInput) {
            // the capture buffer is full; pwmStartDshotMotorUpdate() reads it
            DMA_CLEAR_FLAG(descriptor, DMA_IT_TCIF);
            return;
        }
#endif
#ifdef USE_DSHOT_DMAR
        if (useBurstDshot) {
            DMA_Cmd(motor->timerHardware->dmaTimUPRef, DISABLE);
            TIM_DMACmd(motor->timerHardware->tim, TIM_DMA_Update, DISABLE);
        } else
#endif
        {
            DMA_Cmd(motor->dmaRef, DISABLE);
            TIM_DMACmd(motor->timerHardware->tim, motor->timerDmaSource, DISABLE);
#ifdef USE_DSHOT_TELEMETRY
            if (useDshotTelemetry) {
                // frame sent: capture the ESC answer on the same line
                pwmDshotSetDirectionInput(motor);
                DMA_SetCurrDataCounter(motor->dmaRef, GCR_TELEMETRY_INPUT_LEN);
                DMA_Cmd(motor->dmaRef, ENABLE);
                TIM_DMACmd(motor->timerHardware->tim, motor->timerDmaSource, ENABLE);
            }
#endif
        }
        DMA_CLEAR_FLAG(descriptor, DMA_IT_TCIF);
    }
}

bool pwmDshotMotorHardwareConfig(const timerHardware_t *timerHardware, uint8_t motorIndex, uint8_t reorderedMotorIndex, motorPwmProtocolTypes_e pwmProtocolType, uint8_t output) {
#if defined(STM32F4) || defined(STM32F7)
    typedef DMA_Stream_TypeDef dmaStream_t;
#else
    typedef DMA_Channel_TypeDef dmaStream_t;
#endif
    dmaStream_t *dmaRef;
    uint32_t dmaChannel = timerHardware->dmaChannel;
    dmaIdentifier_e dmaIrqIdentifier = timerHardware->dmaIrqHandler;
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        dmaRef = timerHardware->dmaTimUPRef;
    } else
#endif
    {
        dmaRef = timerHardware->dmaRef;
        // dmaRef/dmaChannel/dmaIrqHandler are baked into fullTimerHardware[] at a single
        // fixed dmaopt; dmaGetChannelSpecByTimer() resolves the board's real configured
        // option (falling back to that same baked value when none is configured), and the
        // IRQ identifier must be re-derived from whichever stream was actually resolved so
        // ownership claim and IRQ registration target the same physical stream as the DMA
        // transfer itself.
        const dmaChannelSpec_t *dmaSpec = dmaGetChannelSpecByTimer(timerHardware);
        if (dmaSpec) {
            dmaRef = (dmaStream_t *)dmaSpec->ref;
            dmaChannel = dmaSpec->channel;
            dmaIrqIdentifier = dmaGetIdentifier(dmaSpec->ref);
        }
    }
    if (dmaRef == NULL) {
        return false;
    }
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        if (!dshotDmaClaim(timerHardware->dmaTimUPIrqHandler, OWNER_TIMUP, timerGetTIMNumber(timerHardware->tim))) {
            return false;
        }
        dmaEnable(timerHardware->dmaTimUPIrqHandler);
    } else
#endif
    {
        if (!dmaAllocate(dmaIrqIdentifier, OWNER_MOTOR, RESOURCE_INDEX(reorderedMotorIndex))) {
            return false;
        }
        dmaEnable(dmaIrqIdentifier);
    }
    TIM_OCInitTypeDef TIM_OCInitStructure;
    DMA_InitTypeDef DMA_InitStructure;
    motorDmaOutput_t * const motor = &dmaMotors[motorIndex];
    motor->timerHardware = timerHardware;
    // Runtime write/IRQ paths (pwmWriteDshotInt(), motor_DMA_IRQHandler()) must use this
    // resolved stream, not timerHardware->dmaRef -- that field is the baked default and can
    // differ from what was actually configured and armed above via dmaGetChannelSpecByTimer().
    motor->dmaRef = dmaRef;
    TIM_TypeDef *timer = timerHardware->tim;
    const IO_t motorIO = IOGetByTag(timerHardware->tag);
    // Boolean configureTimer is always true when different channels of the same timer are processed in sequence,
    // causing the timer and the associated DMA initialized more than once.
    // To fix this, getTimerIndex must be expanded to return if a new timer has been requested.
    // However, since the initialization is idempotent, it is left as is in a favor of flash space (for now).
    const uint8_t timerIndex = getTimerIndex(timer);
    const bool configureTimer = (timerIndex == dmaMotorTimerCount - 1);
    uint8_t pupMode = GPIO_PuPd_UP;
#ifdef USE_DSHOT_TELEMETRY
    if (useDshotTelemetry) {
        // bidirectional DShot is inverted: the line idles high and the ESC answers by pulling it low
        output ^= TIMER_OUTPUT_INVERTED;
        pupMode = (output & TIMER_OUTPUT_INVERTED) ? GPIO_PuPd_UP : GPIO_PuPd_DOWN;
    }
#endif
    IOConfigGPIOAF(motorIO, IO_CONFIG(GPIO_Mode_AF, GPIO_Speed_50MHz, GPIO_OType_PP, pupMode), timerHardware->alternateFunction);
    if (configureTimer) {
        TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
        TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
        RCC_ClockCmd(timerRCC(timer), ENABLE);
        TIM_Cmd(timer, DISABLE);
        TIM_TimeBaseStructure.TIM_Prescaler = (uint16_t)(lrintf((float) timerClock(timer) / getDshotHz(pwmProtocolType) + 0.01f) - 1);
        TIM_TimeBaseStructure.TIM_Period = (pwmProtocolType == PWM_TYPE_PROSHOT1000 ? MOTOR_NIBBLE_LENGTH_PROSHOT : MOTOR_BITLENGTH) - 1;
        TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
        TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
        TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
        TIM_TimeBaseInit(timer, &TIM_TimeBaseStructure);
    }
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    if (output & TIMER_OUTPUT_N_CHANNEL) {
        TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Enable;
        TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
        TIM_OCInitStructure.TIM_OCNPolarity = (output & TIMER_OUTPUT_INVERTED) ? TIM_OCNPolarity_Low : TIM_OCNPolarity_High;
    } else {
        TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
        TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Set;
        TIM_OCInitStructure.TIM_OCPolarity =  (output & TIMER_OUTPUT_INVERTED) ? TIM_OCPolarity_Low : TIM_OCPolarity_High;
    }
    TIM_OCInitStructure.TIM_Pulse = 0;
    timerOCInit(timer, timerHardware->channel, &TIM_OCInitStructure);
    timerOCPreloadConfig(timer, timerHardware->channel, TIM_OCPreload_Enable);
#ifdef USE_DSHOT_TELEMETRY
    motor->ocInitStruct = TIM_OCInitStructure;
    TIM_ICStructInit(&motor->icInitStruct);
    motor->icInitStruct.TIM_ICSelection = TIM_ICSelection_DirectTI;
    motor->icInitStruct.TIM_ICPolarity = TIM_ICPolarity_BothEdge;
    motor->icInitStruct.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    motor->icInitStruct.TIM_Channel = timerHardware->channel;
    motor->icInitStruct.TIM_ICFilter = 2;
#endif
    if (output & TIMER_OUTPUT_N_CHANNEL) {
        TIM_CCxNCmd(timer, timerHardware->channel, TIM_CCxN_Enable);
    } else {
        TIM_CCxCmd(timer, timerHardware->channel, TIM_CCx_Enable);
    }
    if (configureTimer) {
        TIM_CtrlPWMOutputs(timer, ENABLE);
        TIM_ARRPreloadConfig(timer, ENABLE);
        TIM_Cmd(timer, ENABLE);
    }
    motor->timer = &dmaMotorTimers[timerIndex];
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        motor->timer->dmaBurstRef = dmaRef;
    } else
#endif
    {
        motor->timerDmaSource = timerDmaSource(timerHardware->channel);
        motor->timer->timerDmaSources &= ~motor->timerDmaSource;
    }
    DMA_Cmd(dmaRef, DISABLE);
    DMA_DeInit(dmaRef);
    DMA_StructInit(&DMA_InitStructure);
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        dmaSetHandler(timerHardware->dmaTimUPIrqHandler, motor_DMA_IRQHandler, NVIC_BUILD_PRIORITY(1, 2), motorIndex);
        DMA_InitStructure.DMA_Channel = timerHardware->dmaTimUPChannel;
        DMA_InitStructure.DMA_Memory0BaseAddr = (uint32_t)motor->timer->dmaBurstBuffer;
        DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;
        DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Enable;
        DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
        DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;
        DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
        DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&timerHardware->tim->DMAR;
        DMA_InitStructure.DMA_BufferSize = (pwmProtocolType == PWM_TYPE_PROSHOT1000) ? PROSHOT_DMA_BUFFER_SIZE : DSHOT_DMA_BUFFER_SIZE; // XXX
        DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
        DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
        DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Word;
        DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Word;
        DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
        DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    } else
#endif
    {
        dmaSetHandler(dmaIrqIdentifier, motor_DMA_IRQHandler, NVIC_BUILD_PRIORITY(1, 2), motorIndex);
#if defined(STM32F4)
        DMA_InitStructure.DMA_Channel = dmaChannel;
        DMA_InitStructure.DMA_Memory0BaseAddr = (uint32_t)motor->dmaBuffer;
        DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;
        DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Enable;
        DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_1QuarterFull;
        DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;
        DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
#endif
        DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)timerChCCR(timerHardware);
        DMA_InitStructure.DMA_BufferSize = pwmProtocolType == PWM_TYPE_PROSHOT1000 ? PROSHOT_DMA_BUFFER_SIZE : DSHOT_DMA_BUFFER_SIZE;
        DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
        DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
        DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Word;
        DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Word;
        DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
        DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    }
    // XXX Consolidate common settings in the next refactor
    DMA_Init(dmaRef, &DMA_InitStructure);
    DMA_ITConfig(dmaRef, DMA_IT_TC, ENABLE);
#ifdef USE_DSHOT_TELEMETRY
    motor->dmaInitStruct = DMA_InitStructure;
    motor->isInput = false;
    // frame length + time for the ESC to switch the line and answer
    motor->dshotTelemetryDeadtimeUs = DSHOT_TELEMETRY_DEADTIME_US + 1000000 * (16 * MOTOR_BITLENGTH) / getDshotHz(pwmProtocolType);
    motor->timer->outputPeriod = MOTOR_BITLENGTH - 1;
    if (useDshotTelemetry) {
        // hold the line low until the first frame, so the ESC does not see a high line at boot (bootloader entry)
        *timerChCCR(timerHardware) = 0xffff;
    }
#endif
    motor->configured = true;
    return true;
}

#endif
