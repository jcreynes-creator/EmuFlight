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
#include "common/time.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "timer.h"
#include "pwm_output.h"
#include "drivers/nvic.h"
#include "drivers/time.h"
#include "dma.h"
#include "drivers/dma_reqmap.h"
#include "rcc.h"
#if defined(USE_TIMER_MGMT) && defined(USE_TIMER_UP_CONFIG)
#include "pg/timerup.h"
#endif

static FAST_RAM_ZERO_INIT uint8_t dmaMotorTimerCount = 0;
static DMA_DATA_ZERO_INIT motorDmaTimer_t dmaMotorTimers[MAX_DMA_TIMERS];
static DMA_DATA_ZERO_INIT motorDmaOutput_t dmaMotors[MAX_SUPPORTED_MOTORS];

motorDmaOutput_t *getMotorDmaOutput(uint8_t index) {
    return &dmaMotors[index];
}

// configureTimer stays true for every consecutive channel of the same shared timer
// (see comment in pwmDshotMotorHardwareConfig), so a burst-mode TIM_UP claim is
// attempted once per channel; a stream already held by this same owner must be re-claimable.
static bool dshotDmaClaim(dmaIdentifier_e identifier, resourceOwner_e owner, uint8_t resourceIndex) {
    if (dmaGetOwner(identifier) == owner && dmaGetResourceIndex(identifier) == resourceIndex) {
        return true;
    }
    return dmaAllocate(identifier, owner, resourceIndex);
}

#if defined(USE_DSHOT_DMAR) && defined(USE_TIMER_MGMT) && defined(USE_TIMER_UP_CONFIG)
// The board's TIMUPn_DMA_OPT picks the TIM_UP stream; unset (NULL) keeps the table's upopt stream.
static const dmaChannelSpec_t *timerUpDmaSpec(const timerHardware_t *timerHardware) {
    const int8_t timNumber = timerGetTIMNumber(timerHardware->tim);
    if (timNumber < 1 || timNumber > HARDWARE_TIMER_DEFINITION_COUNT) {
        return NULL;
    }
    return dmaGetChannelSpecByPeripheral(DMA_PERIPH_TIMUP, timNumber - 1, timerUpConfig(timNumber - 1)->dmaopt);
}
#endif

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
            LL_EX_TIM_CC_EnableNChannel(motor->timerHardware->tim, motor->llChannel);
        } else {
            LL_TIM_CC_EnableChannel(motor->timerHardware->tim, motor->llChannel);
        }
    }
}

static FAST_CODE void pwmDshotSetDirectionOutput(motorDmaOutput_t *const motor) {
    TIM_TypeDef *timer = motor->timerHardware->tim;
    LL_EX_DMA_DeInit(motor->dmaRef);
    motor->isInput = false;
    LL_TIM_OC_DisablePreload(timer, motor->llChannel);
    LL_TIM_OC_Init(timer, motor->llChannel, &motor->ocInitStruct);
    LL_TIM_OC_EnablePreload(timer, motor->llChannel);
    motor->dmaInitStruct.Direction = LL_DMA_DIRECTION_MEMORY_TO_PERIPH;
    LL_EX_DMA_Init(motor->dmaRef, &motor->dmaInitStruct);
    LL_EX_DMA_EnableIT_TC(motor->dmaRef);
}

static FAST_CODE void pwmDshotSetDirectionInput(motorDmaOutput_t *const motor) {
    const timerHardware_t *const timerHardware = motor->timerHardware;
    TIM_TypeDef *timer = timerHardware->tim;
    LL_EX_DMA_DeInit(motor->dmaRef);
    motor->isInput = true;
    if (!inputStampUs) {
        inputStampUs = micros();
    }
    LL_TIM_EnableARRPreload(timer); // only update the period once all channels are done
    timer->ARR = 0xffffffff;
#ifdef STM32H7
    // hold the line as a GPIO output while the channel is reconfigured, to avoid a glitch
    GPIO_TypeDef *const gpio = motor->gpio;
    const uint32_t pin = motor->gpioPin;
    LL_GPIO_SetPinMode(gpio, pin, LL_GPIO_MODE_OUTPUT);
    LL_GPIO_SetPinSpeed(gpio, pin, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetPinPull(gpio, pin, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinOutputType(gpio, pin, LL_GPIO_OUTPUT_PUSHPULL);
#endif
    LL_TIM_IC_Init(timer, motor->llChannel, &motor->icInitStruct);
#ifdef STM32H7
    LL_GPIO_SetPinMode(gpio, pin, LL_GPIO_MODE_ALTERNATE);
    if (pin & 0xFF) {
        LL_GPIO_SetAFPin_0_7(gpio, pin, timerHardware->alternateFunction);
    } else {
        LL_GPIO_SetAFPin_8_15(gpio, pin, timerHardware->alternateFunction);
    }
#endif
    motor->dmaInitStruct.Direction = LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
    LL_EX_DMA_Init(motor->dmaRef, &motor->dmaInitStruct);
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
            const uint32_t edges = GCR_TELEMETRY_INPUT_LEN - LL_EX_DMA_GetDataLength(motor->dmaRef);
            LL_EX_TIM_DisableIT(motor->timerHardware->tim, motor->timerDmaSource);
            if (edges > MIN_GCR_EDGES) {
#ifdef STM32H7
                // the DMA wrote behind the D-cache (the DMA RAM region is write-through, so nothing is lost)
                SCB_InvalidateDCache_by_Addr((uint32_t *)motor->dmaBuffer, sizeof(motor->dmaBuffer));
#endif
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

FAST_CODE void pwmWriteDshotInt(uint8_t index, uint16_t value) {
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
        LL_EX_DMA_SetDataLength(motor->dmaRef, bufferSize);
        LL_EX_DMA_EnableStream(motor->dmaRef);
    }
}

FAST_CODE void pwmCompleteDshotMotorUpdate(uint8_t motorCount) {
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
            LL_EX_DMA_SetDataLength(dmaMotorTimers[i].dmaBurstRef, dmaMotorTimers[i].dmaBurstLength);
            LL_EX_DMA_EnableStream(dmaMotorTimers[i].dmaBurstRef);
            /* configure the DMA Burst Mode */
            LL_TIM_ConfigDMABurst(dmaMotorTimers[i].timer, LL_TIM_DMABURST_BASEADDR_CCR1, LL_TIM_DMABURST_LENGTH_4TRANSFERS);
            /* Enable the TIM DMA Request */
            LL_TIM_EnableDMAReq_UPDATE(dmaMotorTimers[i].timer);
        } else
#endif
        {
#ifdef USE_DSHOT_TELEMETRY
            if (useDshotTelemetry) {
                // the input phase stretched the period to capture the answer
                LL_TIM_DisableARRPreload(dmaMotorTimers[i].timer);
                dmaMotorTimers[i].timer->ARR = dmaMotorTimers[i].outputPeriod;
            }
#endif
            /* Reset timer counter */
            LL_TIM_SetCounter(dmaMotorTimers[i].timer, 0);
            /* Enable channel DMA requests */
            LL_EX_TIM_EnableIT(dmaMotorTimers[i].timer, dmaMotorTimers[i].timerDmaSources);
            dmaMotorTimers[i].timerDmaSources = 0;
        }
    }
}

FAST_CODE static void motor_DMA_IRQHandler(dmaChannelDescriptor_t* descriptor) {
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
            LL_EX_DMA_DisableStream(motor->timer->dmaBurstRef);
            LL_TIM_DisableDMAReq_UPDATE(motor->timerHardware->tim);
        } else
#endif
        {
            LL_EX_DMA_DisableStream(motor->dmaRef);
            LL_EX_TIM_DisableIT(motor->timerHardware->tim, motor->timerDmaSource);
#ifdef USE_DSHOT_TELEMETRY
            if (useDshotTelemetry) {
                // frame sent: capture the ESC answer on the same line
                pwmDshotSetDirectionInput(motor);
                LL_EX_DMA_SetDataLength(motor->dmaRef, GCR_TELEMETRY_INPUT_LEN);
                LL_EX_DMA_EnableStream(motor->dmaRef);
                LL_EX_TIM_EnableIT(motor->timerHardware->tim, motor->timerDmaSource);
            }
#endif
        }
        DMA_CLEAR_FLAG(descriptor, DMA_IT_TCIF);
    }
}

bool pwmDshotMotorHardwareConfig(const timerHardware_t *timerHardware, uint8_t motorIndex, uint8_t reorderedMotorIndex, motorPwmProtocolTypes_e pwmProtocolType, uint8_t output) {
    DMA_Stream_TypeDef *dmaRef;
    uint32_t dmaChannel = timerHardware->dmaChannel;
    dmaIdentifier_e dmaIrqIdentifier = timerHardware->dmaIrqHandler;
#ifdef USE_DSHOT_DMAR
    dmaIdentifier_e dmaUpIrqIdentifier = timerHardware->dmaTimUPIrqHandler;
    if (useBurstDshot) {
        dmaRef = timerHardware->dmaTimUPRef;
#if defined(USE_TIMER_MGMT) && defined(USE_TIMER_UP_CONFIG)
        const dmaChannelSpec_t *upSpec = timerUpDmaSpec(timerHardware);
        if (upSpec) {
            dmaRef = (DMA_Stream_TypeDef *)upSpec->ref;
            // Re-derive the identifier so the claim and IRQ target the stream actually used.
            dmaUpIrqIdentifier = dmaGetIdentifier(upSpec->ref);
            if (dmaUpIrqIdentifier == DMA_NONE) {
                return false;
            }
        }
#endif
    } else
#endif
    {
        dmaRef = timerHardware->dmaRef;
#if defined(STM32H7) || defined(STM32F4) || defined(STM32F7)
        const dmaChannelSpec_t *dmaSpec = dmaGetChannelSpecByTimer(timerHardware);
        if (dmaSpec) {
            dmaRef = (DMA_Stream_TypeDef *)dmaSpec->ref;
            dmaChannel = dmaSpec->channel;
            // dmaIrqHandler is baked into fullTimerHardware[] at the same fixed dmaopt as
            // dmaRef/dmaChannel; once dmaSpec resolves a board-specific option that differs,
            // the stale baked identifier no longer matches the stream actually claimed here.
            // Re-derive it from the resolved ref so ownership claim and IRQ registration
            // target the same physical stream as the DMA transfer itself.
            dmaIrqIdentifier = dmaGetIdentifier(dmaSpec->ref);
        }
#endif
    }
    if (dmaRef == NULL) {
        return false;
    }
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        if (!dshotDmaClaim(dmaUpIrqIdentifier, OWNER_TIMUP, timerGetTIMNumber(timerHardware->tim))) {
            return false;
        }
        dmaEnable(dmaUpIrqIdentifier);
    } else
#endif
    {
        if (!dmaAllocate(dmaIrqIdentifier, OWNER_MOTOR, RESOURCE_INDEX(reorderedMotorIndex))) {
            return false;
        }
        dmaEnable(dmaIrqIdentifier);
    }
    LL_TIM_OC_InitTypeDef oc_init;
    LL_DMA_InitTypeDef dma_init;
    motorDmaOutput_t * const motor = &dmaMotors[motorIndex];
    motor->timerHardware = timerHardware;
    motor->dmaRef = dmaRef;
    TIM_TypeDef *timer = timerHardware->tim;
    const IO_t motorIO = IOGetByTag(timerHardware->tag);
    const uint8_t timerIndex = getTimerIndex(timer);
    // configureTimer is true for every channel of a timer processed consecutively,
    // not just the first -- dmaMotorTimerCount only advances when a different, new
    // timer is registered in between (see getTimerIndex above).
    const bool configureTimer = (timerIndex == dmaMotorTimerCount - 1);
    uint8_t pupMode = GPIO_PULLDOWN;
#ifdef USE_DSHOT_TELEMETRY
    if (useDshotTelemetry) {
        // bidirectional DShot is inverted: the line idles high and the ESC answers by pulling it low
        output ^= TIMER_OUTPUT_INVERTED;
        pupMode = (output & TIMER_OUTPUT_INVERTED) ? GPIO_PULLUP : GPIO_PULLDOWN;
#ifdef STM32H7
        // level used while the pin is briefly a GPIO output during the switch to input
        if (output & TIMER_OUTPUT_INVERTED) {
            IOHi(motorIO);
        } else {
            IOLo(motorIO);
        }
#endif
    }
    motor->gpio = IO_GPIO(motorIO);
    motor->gpioPin = IO_Pin(motorIO);
#endif
#if defined(STM32H7)
    // H7 GPIO driver is significantly stronger than F4/F7; VERY_HIGH causes ringing on DShot lines
    IOConfigGPIOAF(motorIO, IO_CONFIG(GPIO_MODE_AF_PP, GPIO_SPEED_FREQ_LOW, pupMode), timerHardware->alternateFunction);
#else
    IOConfigGPIOAF(motorIO, IO_CONFIG(GPIO_MODE_AF_PP, GPIO_SPEED_FREQ_VERY_HIGH, pupMode), timerHardware->alternateFunction);
#endif
    if (configureTimer) {
        LL_TIM_InitTypeDef init;
        LL_TIM_StructInit(&init);
        RCC_ClockCmd(timerRCC(timer), ENABLE);
        LL_TIM_DisableCounter(timer);
        init.Prescaler = (uint16_t)(lrintf((float) timerClock(timer) / getDshotHz(pwmProtocolType) + 0.01f) - 1);
        init.Autoreload = (pwmProtocolType == PWM_TYPE_PROSHOT1000 ? MOTOR_NIBBLE_LENGTH_PROSHOT : MOTOR_BITLENGTH) - 1;
        init.ClockDivision = LL_TIM_CLOCKDIVISION_DIV1;
        init.RepetitionCounter = 0;
        init.CounterMode = LL_TIM_COUNTERMODE_UP;
        LL_TIM_Init(timer, &init);
    }
    LL_TIM_OC_StructInit(&oc_init);
    oc_init.OCMode = LL_TIM_OCMODE_PWM1;
    if (output & TIMER_OUTPUT_N_CHANNEL) {
        oc_init.OCNState = LL_TIM_OCSTATE_ENABLE;
        oc_init.OCNIdleState = LL_TIM_OCIDLESTATE_LOW;
        oc_init.OCNPolarity = (output & TIMER_OUTPUT_INVERTED) ? LL_TIM_OCPOLARITY_LOW : LL_TIM_OCPOLARITY_HIGH;
    } else {
        oc_init.OCState = LL_TIM_OCSTATE_ENABLE;
        oc_init.OCIdleState = LL_TIM_OCIDLESTATE_HIGH;
        oc_init.OCPolarity =  (output & TIMER_OUTPUT_INVERTED) ? LL_TIM_OCPOLARITY_LOW : LL_TIM_OCPOLARITY_HIGH;
    }
    oc_init.CompareValue = 0;
    uint32_t channel;
    switch (timerHardware->channel) {
    case TIM_CHANNEL_1:
        channel = LL_TIM_CHANNEL_CH1;
        break;
    case TIM_CHANNEL_2:
        channel = LL_TIM_CHANNEL_CH2;
        break;
    case TIM_CHANNEL_3:
        channel = LL_TIM_CHANNEL_CH3;
        break;
    case TIM_CHANNEL_4:
        channel = LL_TIM_CHANNEL_CH4;
        break;
    }
    LL_TIM_OC_Init(timer, channel, &oc_init);
    LL_TIM_OC_EnablePreload(timer, channel);
    LL_TIM_OC_DisableFast(timer, channel);
#ifdef USE_DSHOT_TELEMETRY
    motor->llChannel = channel;
    motor->ocInitStruct = oc_init;
    LL_TIM_IC_StructInit(&motor->icInitStruct);
    motor->icInitStruct.ICPolarity = LL_TIM_IC_POLARITY_BOTHEDGE;
    motor->icInitStruct.ICPrescaler = LL_TIM_ICPSC_DIV1;
    motor->icInitStruct.ICFilter = 2;
#endif
    if (output & TIMER_OUTPUT_N_CHANNEL) {
        LL_EX_TIM_CC_EnableNChannel(timer, channel);
    } else {
        LL_TIM_CC_EnableChannel(timer, channel);
    }
    if (configureTimer) {
        LL_TIM_EnableAllOutputs(timer);
        LL_TIM_EnableARRPreload(timer);
        LL_TIM_EnableCounter(timer);
    }
    motor->timer = &dmaMotorTimers[timerIndex];
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        motor->timer->dmaBurstRef = dmaRef;
        if (!configureTimer) {
            motor->configured = true;
            return true;
        }
    } else
#endif
    {
        motor->timerDmaSource = timerDmaSource(timerHardware->channel);
        motor->timer->timerDmaSources &= ~motor->timerDmaSource;
    }
    LL_EX_DMA_DeInit(dmaRef);
    LL_DMA_StructInit(&dma_init);
#ifdef USE_DSHOT_DMAR
    if (useBurstDshot) {
        dmaSetHandler(dmaUpIrqIdentifier, motor_DMA_IRQHandler, NVIC_BUILD_PRIORITY(1, 2), motorIndex);
#if defined(STM32H7)
        dma_init.PeriphRequest = timerHardware->dmaTimUPChannel;
#else
        dma_init.Channel = timerHardware->dmaTimUPChannel;
#endif
        dma_init.MemoryOrM2MDstAddress = (uint32_t)motor->timer->dmaBurstBuffer;
        dma_init.FIFOThreshold = LL_DMA_FIFOTHRESHOLD_FULL;
        dma_init.PeriphOrM2MSrcAddress = (uint32_t)&timerHardware->tim->DMAR;
    } else
#endif
    {
        dmaSetHandler(dmaIrqIdentifier, motor_DMA_IRQHandler, NVIC_BUILD_PRIORITY(1, 2), motorIndex);
#if defined(STM32H7)
        dma_init.PeriphRequest = dmaChannel;
#else
        dma_init.Channel = dmaChannel;
#endif
        dma_init.MemoryOrM2MDstAddress = (uint32_t)motor->dmaBuffer;
        dma_init.FIFOThreshold = LL_DMA_FIFOTHRESHOLD_1_4;
        dma_init.PeriphOrM2MSrcAddress = (uint32_t)timerChCCR(timerHardware);
    }
    dma_init.Direction = LL_DMA_DIRECTION_MEMORY_TO_PERIPH;
    dma_init.FIFOMode = LL_DMA_FIFOMODE_ENABLE;
    dma_init.MemBurst = LL_DMA_MBURST_SINGLE;
    dma_init.PeriphBurst = LL_DMA_PBURST_SINGLE;
    dma_init.NbData = pwmProtocolType == PWM_TYPE_PROSHOT1000 ? PROSHOT_DMA_BUFFER_SIZE : DSHOT_DMA_BUFFER_SIZE;
    dma_init.PeriphOrM2MSrcIncMode = LL_DMA_PERIPH_NOINCREMENT;
    dma_init.MemoryOrM2MDstIncMode = LL_DMA_MEMORY_INCREMENT;
    dma_init.PeriphOrM2MSrcDataSize = LL_DMA_PDATAALIGN_WORD;
    dma_init.MemoryOrM2MDstDataSize = LL_DMA_MDATAALIGN_WORD;
    dma_init.Mode = LL_DMA_MODE_NORMAL;
    dma_init.Priority = LL_DMA_PRIORITY_HIGH;
    LL_EX_DMA_Init(dmaRef, &dma_init);
    LL_EX_DMA_EnableIT_TC(dmaRef);
#ifdef USE_DSHOT_TELEMETRY
    motor->dmaInitStruct = dma_init;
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
