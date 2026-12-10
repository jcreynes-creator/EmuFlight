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

#pragma once

#include "platform.h"

#include "drivers/io_types.h"
#include "drivers/pwm_output_counts.h"
#include "drivers/timer.h"


#define ALL_MOTORS 255

#define DSHOT_MAX_COMMAND 47

#define MOTOR_OUTPUT_LIMIT_PERCENT_MIN 1
#define MOTOR_OUTPUT_LIMIT_PERCENT_MAX 100

#define DSHOT_MIN_THROTTLE       48
#define DSHOT_MAX_THROTTLE     2047
#define DSHOT_3D_FORWARD_MIN_THROTTLE 1048

/*
  DshotSettingRequest (KISS24). Spin direction, 3d and save Settings reqire 10 requests.. and the TLM Byte must always be high if 1-47 are used to send settings

  3D Mode:
  0 = stop
  48   (low) - 1047 (high) -> negative direction
  1048 (low) - 2047 (high) -> positive direction
 */

typedef enum {
    DSHOT_CMD_MOTOR_STOP = 0,
    DSHOT_CMD_BEACON1,
    DSHOT_CMD_BEACON2,
    DSHOT_CMD_BEACON3,
    DSHOT_CMD_BEACON4,
    DSHOT_CMD_BEACON5,
    DSHOT_CMD_ESC_INFO, // V2 includes settings
    DSHOT_CMD_SPIN_DIRECTION_1,
    DSHOT_CMD_SPIN_DIRECTION_2,
    DSHOT_CMD_3D_MODE_OFF,
    DSHOT_CMD_3D_MODE_ON,
    DSHOT_CMD_SETTINGS_REQUEST, // Currently not implemented
    DSHOT_CMD_SAVE_SETTINGS,
    DSHOT_CMD_SPIN_DIRECTION_NORMAL = 20,
    DSHOT_CMD_SPIN_DIRECTION_REVERSED = 21,
    DSHOT_CMD_LED0_ON, // BLHeli32 only
    DSHOT_CMD_LED1_ON, // BLHeli32 only
    DSHOT_CMD_LED2_ON, // BLHeli32 only
    DSHOT_CMD_LED3_ON, // BLHeli32 only
    DSHOT_CMD_LED0_OFF, // BLHeli32 only
    DSHOT_CMD_LED1_OFF, // BLHeli32 only
    DSHOT_CMD_LED2_OFF, // BLHeli32 only
    DSHOT_CMD_LED3_OFF, // BLHeli32 only
    DSHOT_CMD_AUDIO_STREAM_MODE_ON_OFF = 30, // KISS audio Stream mode on/Off
    DSHOT_CMD_SILENT_MODE_ON_OFF = 31, // KISS silent Mode on/Off
    DSHOT_CMD_MAX = 47
} dshotCommands_e;


typedef enum {
    PWM_TYPE_STANDARD = 0,
    PWM_TYPE_ONESHOT125,
    PWM_TYPE_ONESHOT42,
    PWM_TYPE_MULTISHOT,
    PWM_TYPE_BRUSHED,
#ifdef USE_DSHOT
    PWM_TYPE_DSHOT150,
    PWM_TYPE_DSHOT300,
    PWM_TYPE_DSHOT600,
    PWM_TYPE_DSHOT1200,
    PWM_TYPE_DSHOT2400,
    PWM_TYPE_DSHOT4800,
    PWM_TYPE_PROSHOT1000,
#endif
    PWM_TYPE_MAX
} motorPwmProtocolTypes_e;

#define PWM_TIMER_1MHZ        MHZ_TO_HZ(1)

#ifdef USE_DSHOT
#define MAX_DMA_TIMERS        8

#define MOTOR_DSHOT4800_HZ    MHZ_TO_HZ(96)
#define MOTOR_DSHOT2400_HZ    MHZ_TO_HZ(48)
#define MOTOR_DSHOT1200_HZ    MHZ_TO_HZ(24)
#define MOTOR_DSHOT600_HZ     MHZ_TO_HZ(12)
#define MOTOR_DSHOT300_HZ     MHZ_TO_HZ(6)
#define MOTOR_DSHOT150_HZ     MHZ_TO_HZ(3)

#define MOTOR_BIT_0           7
#define MOTOR_BIT_1           14
#define MOTOR_BITLENGTH       20

#define MOTOR_PROSHOT1000_HZ         MHZ_TO_HZ(24)
#define PROSHOT_BASE_SYMBOL          24 // 1uS
#define PROSHOT_BIT_WIDTH            3
#define MOTOR_NIBBLE_LENGTH_PROSHOT  96 // 4uS
#endif


#define DSHOT_DMA_BUFFER_SIZE   18 /* resolution + frame reset (2us) */
#define PROSHOT_DMA_BUFFER_SIZE 6  /* resolution + frame reset (2us) */

#ifdef USE_DSHOT_TELEMETRY
// Bidirectional DShot: after each frame the ESC answers on the same wire with a 21-bit GCR
// frame carrying its eRPM. The timer channel captures both edges into the motor DMA buffer.
#define MIN_GCR_EDGES                 7
#define MAX_GCR_EDGES                 22
#define GCR_TELEMETRY_INPUT_LEN       MAX_GCR_EDGES
#define DSHOT_TELEMETRY_DEADTIME_US   (30 + 5) // 30 to switch lines and 5 to switch lines back
// The buffer receives DMA writes, so on H7 it is invalidated in the D-cache before it is read.
// 24 words = 96 bytes = 3 whole cache lines, so the invalidation never touches a neighbour field.
#define DSHOT_DMA_BUFFER_ALLOC_SIZE   24
#else
#define DSHOT_DMA_BUFFER_ALLOC_SIZE   DSHOT_DMA_BUFFER_SIZE
#endif

typedef struct {
    TIM_TypeDef *timer;
#if defined(USE_DSHOT) && defined(USE_DSHOT_DMAR)
    DMA_Stream_TypeDef *dmaBurstRef;
    uint16_t dmaBurstLength;
    uint32_t dmaBurstBuffer[DSHOT_DMA_BUFFER_SIZE * 4] __attribute__((aligned(32)));
#endif
    uint16_t timerDmaSources;
#ifdef USE_DSHOT_TELEMETRY
    uint32_t outputPeriod;
#endif
} motorDmaTimer_t;

typedef struct {
    ioTag_t ioTag;
    const timerHardware_t *timerHardware;
    uint16_t value;
#ifdef USE_DSHOT
    uint16_t timerDmaSource;
    bool configured;
#if defined(STM32F4) || defined(STM32F7) || defined(STM32H7)
    DMA_Stream_TypeDef *dmaRef;
#elif defined(AT32F4)
    dmaResource_t *dmaRef;
#endif
#endif
    motorDmaTimer_t *timer;
    volatile bool requestTelemetry;
#ifdef USE_DSHOT_TELEMETRY
    volatile bool isInput;
    uint16_t dshotTelemetryDeadtimeUs;
#ifdef USE_FULL_LL_DRIVER
    uint32_t llChannel;
    GPIO_TypeDef *gpio;             // cached at init: the input switch runs in the DMA interrupt
    uint32_t gpioPin;
    LL_TIM_OC_InitTypeDef ocInitStruct;
    LL_TIM_IC_InitTypeDef icInitStruct;
    LL_DMA_InitTypeDef dmaInitStruct;
#elif defined(STM32F4)
    TIM_OCInitTypeDef ocInitStruct;
    TIM_ICInitTypeDef icInitStruct;
    DMA_InitTypeDef dmaInitStruct;
#endif
#endif
#ifdef AT32F4
    tmr_output_config_type ocInitStruct;  // kept without telemetry too: the output set-up reuses it
#ifdef USE_DSHOT_TELEMETRY
    tmr_input_config_type icInitStruct;
#endif
    dma_init_type dmaInitStruct;
#endif
#if defined(STM32F4) || defined(STM32F7) || defined(STM32H7) || defined(AT32F4)
    uint32_t dmaBuffer[DSHOT_DMA_BUFFER_ALLOC_SIZE] __attribute__((aligned(32)));
#else
    uint8_t dmaBuffer[DSHOT_DMA_BUFFER_SIZE];
#endif
} motorDmaOutput_t;

motorDmaOutput_t *getMotorDmaOutput(uint8_t index);

struct timerHardware_s;
typedef void pwmWriteFn(uint8_t index, float value);  // function pointer used to write motors
typedef void pwmCompleteWriteFn(uint8_t motorCount);   // function pointer used after motors are written

typedef struct {
    volatile timCCR_t *ccr;
    TIM_TypeDef       *tim;
} timerChannel_t;

typedef struct {
    timerChannel_t channel;
    float pulseScale;
    float pulseOffset;
    bool forceOverflow;
    bool enabled;
    IO_t io;
} pwmOutputPort_t;

//CAVEAT: This is used in the `motorConfig_t` parameter group, so the parameter group constraints apply
typedef struct motorDevConfig_s {
    uint16_t motorPwmRate;                  // The update rate of motor outputs (50-498Hz)
    uint8_t  motorPwmProtocol;              // Pwm Protocol
    uint8_t  motorPwmInversion;             // Active-High vs Active-Low. Useful for brushed FCs converted for brushless operation
    uint8_t  useUnsyncedPwm;
    uint8_t  useBurstDshot;
    ioTag_t  ioTags[MAX_SUPPORTED_MOTORS];
    uint8_t  motorOutputReordering[MAX_SUPPORTED_MOTORS]; // logical motor index -> ioTags[] slot
} motorDevConfig_t;

extern bool useBurstDshot;

void motorDevInit(const motorDevConfig_t *motorDevConfig, uint16_t idlePulse, uint8_t motorCount);

// Restore the identity mapping unless the array is a permutation of 0..size-1.
static inline void validateAndfixMotorOutputReordering(uint8_t *array, const unsigned size) {
    bool invalid = false;
    for (unsigned i = 0; i < size && !invalid; i++) {
        if (array[i] >= size) {
            invalid = true;
            break;
        }
        for (unsigned j = 0; j < i; j++) {
            if (array[j] == array[i]) {
                invalid = true;
                break;
            }
        }
    }
    if (invalid) {
        for (unsigned i = 0; i < size; i++) {
            array[i] = i;
        }
    }
}

// Complete a partial list of slots to a full permutation: given entries first, then the lowest unused slots.
// Returns false and leaves array untouched when a given entry is out of range or repeated.
static inline bool completeMotorOutputReordering(uint8_t *array, const unsigned size, const uint8_t *given, const unsigned count) {
    if (count == 0 || count > size) {
        return false;
    }
    bool used[MAX_SUPPORTED_MOTORS] = { false };
    for (unsigned i = 0; i < count; i++) {
        if (given[i] >= size || used[given[i]]) {
            return false;
        }
        used[given[i]] = true;
    }
    for (unsigned i = 0; i < count; i++) {
        array[i] = given[i];
    }
    unsigned next = 0;
    for (unsigned i = count; i < size; i++) {
        while (used[next]) {
            next++;
        }
        array[i] = next;
        used[next] = true;
    }
    return true;
}

typedef struct servoDevConfig_s {
    // PWM values, in milliseconds, common range is 1000-2000 (1ms to 2ms)
    uint16_t servoCenterPulse;              // This is the value for servos when they should be in the middle. e.g. 1500.
    uint16_t servoPwmRate;                  // The update rate of servo outputs (50-498Hz)
    ioTag_t  ioTags[MAX_SUPPORTED_SERVOS];
} servoDevConfig_t;

void servoDevInit(const servoDevConfig_t *servoDevConfig);

void pwmServoConfig(const struct timerHardware_s *timerHardware, uint8_t servoIndex, uint16_t servoPwmRate, uint16_t servoCenterPulse);

bool isMotorProtocolDshot(void);

#ifdef USE_DSHOT
typedef uint8_t loadDmaBufferFn(uint32_t *dmaBuffer, int stride, uint16_t packet);  // function pointer used to encode a digital motor value into the DMA buffer representation

uint16_t prepareDshotPacket(motorDmaOutput_t *const motor);

extern loadDmaBufferFn *loadDmaBuffer;

uint32_t getDshotHz(motorPwmProtocolTypes_e pwmProtocolType);
void pwmWriteDshotCommandControl(uint8_t index);
void pwmWriteDshotCommand(uint8_t index, uint8_t motorCount, uint8_t command, bool blocking);
void pwmWriteDshotInt(uint8_t index, uint16_t value);
bool pwmDshotMotorHardwareConfig(const timerHardware_t *timerHardware, uint8_t motorIndex, uint8_t reorderedMotorIndex, motorPwmProtocolTypes_e pwmProtocolType, uint8_t output);
void pwmCompleteDshotMotorUpdate(uint8_t motorCount);

bool pwmDshotCommandIsQueued(void);
bool pwmDshotCommandIsProcessing(void);
uint8_t pwmGetDshotCommand(uint8_t index);
bool pwmDshotCommandOutputIsEnabled(uint8_t motorCount);

#ifdef USE_DSHOT_TELEMETRY
typedef struct dshotTelemetryMotorState_s {
    uint16_t telemetryValue;        // last valid eRPM / 100
    bool telemetryActive;           // a valid frame has been received since boot
    uint32_t readCount;             // frames with enough edges to decode
    uint32_t invalidCount;          // frames that failed the GCR or checksum check
} dshotTelemetryMotorState_t;

typedef struct dshotTelemetryState_s {
    dshotTelemetryMotorState_t motorState[MAX_SUPPORTED_MOTORS];
} dshotTelemetryState_t;

extern bool useDshotTelemetry;
extern dshotTelemetryState_t dshotTelemetryState;

// Must run before motorDevInit(); the value is only used for DShot150/300/600.
void pwmSetDshotTelemetry(bool enabled);
bool pwmDshotTelemetryProtocolSupported(motorPwmProtocolTypes_e pwmProtocolType);
// Reads the ESC answers and switches the lines back to output.
// Returns false when the ESC may still be answering: the caller skips this motor update.
bool pwmStartDshotMotorUpdate(uint8_t motorCount);
uint16_t getDshotTelemetry(uint8_t index);
bool isDshotMotorTelemetryActive(uint8_t index);
bool isDshotTelemetryActive(uint8_t motorCount);
uint32_t decodeDshotTelemetryPacket(const uint32_t buffer[], uint32_t count);
#endif

#endif

#ifdef USE_BEEPER
void pwmWriteBeeper(bool onoffBeep);
void pwmToggleBeeper(void);
void beeperPwmInit(const ioTag_t tag, uint16_t frequency);
#endif
void pwmOutConfig(timerChannel_t *channel, const timerHardware_t *timerHardware, uint32_t hz, uint16_t period, uint16_t value, uint8_t inversion);

void pwmWriteMotor(uint8_t index, float value);
void pwmShutdownPulsesForAllMotors(uint8_t motorCount);
void pwmCompleteMotorUpdate(uint8_t motorCount);

void pwmWriteServo(uint8_t index, float value);

pwmOutputPort_t *pwmGetMotors(void);
bool pwmIsSynced(void);
void pwmDisableMotors(void);
void pwmEnableMotors(void);
bool pwmAreMotorsEnabled(void);
