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
#include <string.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#include "build/debug.h"

#include "common/axis.h"
#include "common/filter.h"
#include "common/maths.h"
#include "common/utils.h"
#include "common/time.h"

#include "config/feature.h"

#include "fc/config.h"
#include "fc/controlrate_profile.h"
#include "drivers/time.h"
#include "fc/fc_core.h"
#include "fc/fc_rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/gps_rescue.h"
#include "flight/pid.h"
#include "scheduler/scheduler.h"
#include "pg/rx.h"
#include "rx/rx.h"


#include "sensors/battery.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

enum {
    ROLL_FLAG = 1 << ROLL,
    PITCH_FLAG = 1 << PITCH,
    YAW_FLAG = 1 << YAW,
    THROTTLE_FLAG = 1 << THROTTLE,
};

volatile bool isSetpointNew;

typedef float (applyRatesFn)(const int axis, float rcCommandf, const float rcCommandfAbs);

static float rcDeflection[3], rcDeflectionAbs[3];
static volatile float setpointRate[3];
static volatile uint32_t setpointRateInt[3];
static float throttlePAttenuation;
static float throttleIAttenuation;
static float throttleDAttenuation;
static bool reverseMotors = false;
static applyRatesFn *applyRates;

// static float rcCommandInterp[4] = { 0, 0, 0, 0 };
// static float rcStepSize[4] = { 0, 0, 0, 0 };
// static float inverseRcInt;

FAST_RAM_ZERO_INIT uint8_t interpolationChannels;
volatile bool isRXDataNew;
volatile uint8_t skipInterpolate;
volatile int16_t rcInterpolationStepCount;
volatile uint16_t rxRefreshRate;
volatile uint16_t currentRxRefreshRate;


#ifdef USE_RC_SMOOTHING_FILTER
#define RC_SMOOTHING_IDENTITY_FREQUENCY         80    // Used in the formula to convert a BIQUAD cutoff frequency to PT1
#define RC_SMOOTHING_FILTER_STARTUP_DELAY_MS    5000  // Time to wait after power to let the PID loop stabilize before starting average frame rate calculation
#define RC_SMOOTHING_FILTER_TRAINING_SAMPLES    50    // Number of rx frame rate samples to average
#define RC_SMOOTHING_FILTER_TRAINING_DELAY_MS   1000  // Additional time to wait after receiving first valid rx frame before initial training starts
#define RC_SMOOTHING_FILTER_RETRAINING_DELAY_MS 2000  // Guard time to wait after retraining to prevent retraining again too quickly
#define RC_SMOOTHING_RX_RATE_CHANGE_PERCENT     20    // Look for samples varying this much from the current detected frame rate to initiate retraining
#define RC_SMOOTHING_RX_RATE_MIN_US             1000  // 1ms
#define RC_SMOOTHING_RX_RATE_MAX_US             50000 // 50ms or 20hz

static FAST_RAM_ZERO_INIT rcSmoothingFilter_t rcSmoothingData;
#endif // USE_RC_SMOOTHING_FILTER

float getSetpointRate(int axis) {
    return setpointRate[axis];
}

uint32_t getSetpointRateInt(int axis) {
    return setpointRateInt[axis];
}

float getRcDeflection(int axis) {
    return rcDeflection[axis];
}

float getRcDeflectionAbs(int axis) {
    return rcDeflectionAbs[axis];
}

float getThrottlePAttenuation(void) {
    return throttlePAttenuation;
}

float getThrottleIAttenuation(void) {
    return throttleIAttenuation;
}

float getThrottleDAttenuation(void) {
    return throttleDAttenuation;
}

#define THROTTLE_LOOKUP_LENGTH 12
static int16_t lookupThrottleRC[THROTTLE_LOOKUP_LENGTH];    // lookup table for expo & mid THROTTLE

static int16_t rcLookupThrottle(int32_t tmp) {
    const int32_t tmp2 = tmp / 100;
    // [0;1000] -> expo -> [MINTHROTTLE;MAXTHROTTLE]
    return lookupThrottleRC[tmp2] + (tmp - tmp2 * 100) * (lookupThrottleRC[tmp2 + 1] - lookupThrottleRC[tmp2]) / 100;
}

#define SETPOINT_RATE_LIMIT 1998.0f
#define RC_RATE_INCREMENTAL 14.54f

float applyBetaflightRates(const int axis, float rcCommandf, const float rcCommandfAbs) {
    if (currentControlRateProfile->rcExpo[axis]) {
        const float expof = currentControlRateProfile->rcExpo[axis] / 100.0f;
        rcCommandf = rcCommandf * power3(rcCommandfAbs) * expof + rcCommandf * (1 - expof);
    }
    float rcRate = currentControlRateProfile->rcRates[axis] / 100.0f;
    if (rcRate > 2.0f) {
        rcRate += RC_RATE_INCREMENTAL * (rcRate - 2.0f);
    }
    float angleRate = 200.0f * rcRate * rcCommandf;
    if (currentControlRateProfile->rates[axis]) {
        const float rcSuperfactor = 1.0f / (constrainf(1.0f - (rcCommandfAbs * (currentControlRateProfile->rates[axis] / 100.0f)), 0.01f, 1.00f));
        angleRate *= rcSuperfactor;
    }
    return angleRate;
}

float applyRaceFlightRates(const int axis, float rcCommandf, const float rcCommandfAbs) {
    // -1.0 to 1.0 ranged and curved
    rcCommandf = ((1.0f + 0.01f * currentControlRateProfile->rcExpo[axis] * (rcCommandf * rcCommandf - 1.0f)) * rcCommandf);
    // convert to -2000 to 2000 range using acro+ modifier
    float angleRate = 10.0f * currentControlRateProfile->rcRates[axis] * rcCommandf;
    angleRate = angleRate * (1 + rcCommandfAbs * (float)currentControlRateProfile->rates[axis] * 0.01f);
    return angleRate;
}

float applyKissRates(const int axis, float rcCommandf, const float rcCommandfAbs)
{
    const float rcCurvef = currentControlRateProfile->rcExpo[axis] / 100.0f;

    float kissRpyUseRates = 1.0f / (constrainf(1.0f - (rcCommandfAbs * (currentControlRateProfile->rates[axis] / 100.0f)), 0.01f, 1.00f));
    float kissRcCommandf = (power3(rcCommandf) * rcCurvef + rcCommandf * (1 - rcCurvef)) * (currentControlRateProfile->rcRates[axis] / 1000.0f);
    float kissAngle = constrainf(((2000.0f * kissRpyUseRates) * kissRcCommandf), -SETPOINT_RATE_LIMIT, SETPOINT_RATE_LIMIT);

    return kissAngle;
}

float applyActualRates(const int axis, float rcCommandf, const float rcCommandfAbs)
{
    float expof = currentControlRateProfile->rcExpo[axis] / 100.0f;
    expof = rcCommandfAbs * (powf(rcCommandf, 5) * expof + rcCommandf * (1 - expof));

    const float centerSensitivity = currentControlRateProfile->rcRates[axis] * 10.0f;
    const float stickMovement = MAX(0, currentControlRateProfile->rates[axis] * 10.0f - centerSensitivity);
    const float angleRate = rcCommandf * centerSensitivity + stickMovement * expof;

    return angleRate;
}

static void calculateSetpointRate(int axis) {
    static volatile float angleRate;
#ifdef USE_GPS_RESCUE
    if ((axis == FD_YAW) && FLIGHT_MODE(GPS_RESCUE_MODE)) {
        // If GPS Rescue is active then override the setpointRate used in the
        // pid controller with the value calculated from the desired heading logic.
        angleRate = gpsRescueGetYawRate();
        // Treat the stick input as centered to avoid any stick deflection base modifications (like acceleration limit)
        rcDeflection[axis] = 0;
        rcDeflectionAbs[axis] = 0;
    } else
#endif
    {
        // scale rcCommandf to range [-1.0, 1.0]
        //
        // TODO modify rcCommand in order to make for a smoother/snappier flight feel
        //

        float rcCommandf = rcCommand[axis] / 500.0f;
        rcDeflection[axis] = rcCommandf;
        const float rcCommandfAbs = ABS(rcCommandf);
        rcDeflectionAbs[axis] = rcCommandfAbs;
        angleRate = applyRates(axis, rcCommandf, rcCommandfAbs);
    }
    setpointRate[axis] = constrainf(angleRate, -SETPOINT_RATE_LIMIT, SETPOINT_RATE_LIMIT); // Rate limit protection (deg/sec)
    memcpy((uint32_t*)&setpointRateInt[axis], (uint32_t*)&setpointRate[axis], sizeof(float));
    DEBUG_SET(DEBUG_ANGLERATE, axis, angleRate);
}

static void scaleRcCommandToFpvCamAngle(void) {
    float currentPitchAngle = attitude.raw[FD_PITCH] * 0.1f;
    //recalculate sin/cos only when rxConfig()->fpvCamAngleDegrees changed
    static int16_t lastFpvCamAngleDegrees = -1;
    static float cosFactor = 1.0;
    static float sinFactor = 0.0;
    if (rxConfig()->cinematicYaw) {
        if (currentPitchAngle > rxConfig()->fpvCamAngleDegrees) {
            currentPitchAngle = rxConfig()->fpvCamAngleDegrees;
        }
        sincosf_approx(currentPitchAngle * RAD, &sinFactor, &cosFactor);
    } else if (lastFpvCamAngleDegrees != rxConfig()->fpvCamAngleDegrees) {
        lastFpvCamAngleDegrees = rxConfig()->fpvCamAngleDegrees;
        sincosf_approx(rxConfig()->fpvCamAngleDegrees * RAD, &sinFactor, &cosFactor);
    }
    float roll = setpointRate[ROLL];
    float yaw = setpointRate[YAW];
    setpointRate[ROLL] = constrainf(roll * cosFactor -  yaw * sinFactor, -SETPOINT_RATE_LIMIT, SETPOINT_RATE_LIMIT);
    setpointRate[YAW]  = constrainf(yaw  * cosFactor + roll * sinFactor, -SETPOINT_RATE_LIMIT, SETPOINT_RATE_LIMIT);
}

#define THROTTLE_BUFFER_MAX 20
#define THROTTLE_DELTA_MS 100

FAST_CODE uint8_t processRcInterpolation(void) {
    static FAST_RAM_ZERO_INIT float rcCommandInterp[4];
    static FAST_RAM_ZERO_INIT float rcStepSize[4];
    static FAST_RAM_ZERO_INIT int16_t rcInterpolationStepCount;
    uint16_t rxRefreshRate;
    uint8_t updatedChannel = 0;
    if (rxConfig()->rcInterpolation) {
        // Set RC refresh rate for sampling and channels to filter
        switch (rxConfig()->rcInterpolation) {
        case RC_SMOOTHING_AUTO:
            rxRefreshRate = currentRxRefreshRate + 1000; // Add slight overhead to prevent ramps
            break;
        case RC_SMOOTHING_MANUAL:
            rxRefreshRate = 1000 * rxConfig()->rcInterpolationInterval;
            break;
        case RC_SMOOTHING_OFF:
        case RC_SMOOTHING_DEFAULT:
        default:
            rxRefreshRate = rxGetRefreshRate();
        }
        if (isRXDataNew && rxRefreshRate > 0) {
            rcInterpolationStepCount = rxRefreshRate / constrain(targetPidLooptime, 125, targetPidLooptime);
            for (int channel = 0; channel < PRIMARY_CHANNEL_COUNT; channel++) {
                if ((1 << channel) & interpolationChannels) {
                    rcStepSize[channel] = (rcCommand[channel] - rcCommandInterp[channel]) / (float)rcInterpolationStepCount;
                }
            }
            DEBUG_SET(DEBUG_RC_INTERPOLATION, 0, lrintf(rcCommand[0]));
            DEBUG_SET(DEBUG_RC_INTERPOLATION, 1, lrintf(currentRxRefreshRate / 1000));
        } else {
            rcInterpolationStepCount--;
        }
        // Interpolate steps of rcCommand
        if (rcInterpolationStepCount > 0) {
            for (updatedChannel = 0; updatedChannel < PRIMARY_CHANNEL_COUNT; updatedChannel++) {
                if ((1 << updatedChannel) & interpolationChannels) {
                    rcCommandInterp[updatedChannel] += rcStepSize[updatedChannel];
                    rcCommand[updatedChannel] = rcCommandInterp[updatedChannel];
                }
            }
        }
    } else {
        rcInterpolationStepCount = 0; // reset factor in case of level modes flip flopping
    }
    DEBUG_SET(DEBUG_RC_INTERPOLATION, 2, rcInterpolationStepCount);
    return updatedChannel;
}

void updateRcRefreshRate(timeUs_t currentTimeUs) {
    static timeUs_t lastRxTimeUs;
    timeDelta_t refreshRateUs = cmpTimeUs(currentTimeUs, lastRxTimeUs); // calculate a delta here if not supplied by the protocol
    lastRxTimeUs = currentTimeUs;
    currentRxRefreshRate = constrain(refreshRateUs, 1000, 30000);
}

#ifdef USE_RC_SMOOTHING_FILTER
// Determine a cutoff frequency based on filter type and the calculated
// average rx frame time
FAST_CODE_NOINLINE int calcRcSmoothingCutoff(int avgRxFrameTimeUs, bool pt1) {
    if (avgRxFrameTimeUs > 0) {
        float cutoff = (1 / (avgRxFrameTimeUs * 1e-6f)) / 2;  // calculate the nyquist frequency
        cutoff = cutoff * 0.90f;  // Use 90% of the calculated nyquist frequency
        if (pt1) {
            cutoff = sq(cutoff) / RC_SMOOTHING_IDENTITY_FREQUENCY; // convert to a cutoff for pt1 that has similar characteristics
        }
        return lrintf(cutoff);
    } else {
        return 0;
    }
}

// Preforms a reasonableness check on the rx frame time to avoid bad data
// skewing the average.
FAST_CODE bool rcSmoothingRxRateValid(int currentRxRefreshRate) {
    return (currentRxRefreshRate >= RC_SMOOTHING_RX_RATE_MIN_US && currentRxRefreshRate <= RC_SMOOTHING_RX_RATE_MAX_US);
}

// Initialize or update the filters base on either the manually selected cutoff, or
// the auto-calculated cutoff frequency based on detected rx frame rate.
FAST_CODE_NOINLINE void rcSmoothingSetFilterCutoffs(rcSmoothingFilter_t *smoothingData) {
    const float dT = targetPidLooptime * 1e-6f;
    uint16_t oldCutoff = smoothingData->inputCutoffFrequency;
    if (rxConfig()->rc_smoothing_input_cutoff == 0) {
        smoothingData->inputCutoffFrequency = calcRcSmoothingCutoff(smoothingData->averageFrameTimeUs, (rxConfig()->rc_smoothing_input_type == RC_SMOOTHING_INPUT_PT1));
    }
    // initialize or update the input filter
    if ((smoothingData->inputCutoffFrequency != oldCutoff) || !smoothingData->filterInitialized) {
        for (int i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
            if ((1 << i) & interpolationChannels) {  // only update channels specified by rc_interp_ch
                switch (rxConfig()->rc_smoothing_input_type) {
                case RC_SMOOTHING_INPUT_PT1:
                    if (!smoothingData->filterInitialized) {
                        pt1FilterInit((pt1Filter_t*) &smoothingData->filter[i], pt1FilterGain(smoothingData->inputCutoffFrequency, dT));
                    } else {
                        pt1FilterUpdateCutoff((pt1Filter_t*) &smoothingData->filter[i], pt1FilterGain(smoothingData->inputCutoffFrequency, dT));
                    }
                    break;
                case RC_SMOOTHING_INPUT_BIQUAD:
                default:
                    if (!smoothingData->filterInitialized) {
                        biquadFilterInitLPF((biquadFilter_t*) &smoothingData->filter[i], smoothingData->inputCutoffFrequency, targetPidLooptime);
                    } else {
                        biquadFilterUpdateLPF((biquadFilter_t*) &smoothingData->filter[i], smoothingData->inputCutoffFrequency, targetPidLooptime);
                    }
                    break;
                case RC_SMOOTHING_INPUT_PT2:
                    if (!smoothingData->filterInitialized) {
                        ptnFilterInit((ptnFilter_t*) &smoothingData->filter[i], FILTER_PT2, smoothingData->inputCutoffFrequency, dT);
                    } else {
                        ptnFilterUpdate((ptnFilter_t*) &smoothingData->filter[i], smoothingData->inputCutoffFrequency, 1.553773974f, dT);
                    }
                    break;
                case RC_SMOOTHING_INPUT_PT3:
                    if (!smoothingData->filterInitialized) {
                        ptnFilterInit((ptnFilter_t*) &smoothingData->filter[i], FILTER_PT3, smoothingData->inputCutoffFrequency, dT);
                    } else {
                        ptnFilterUpdate((ptnFilter_t*) &smoothingData->filter[i], smoothingData->inputCutoffFrequency, 1.961459177f, dT);
                    }
                    break;
                case RC_SMOOTHING_INPUT_PT4:
                    if (!smoothingData->filterInitialized) {
                        ptnFilterInit((ptnFilter_t*) &smoothingData->filter[i], FILTER_PT4, smoothingData->inputCutoffFrequency, dT);
                    } else {
                        ptnFilterUpdate((ptnFilter_t*) &smoothingData->filter[i], smoothingData->inputCutoffFrequency, 2.298959223f, dT);
                    }
                    break;
                }
            }
        }
    }
}

FAST_CODE_NOINLINE void rcSmoothingResetAccumulation(rcSmoothingFilter_t *smoothingData) {
    smoothingData->training.sum = 0;
    smoothingData->training.count = 0;
    smoothingData->training.min = UINT16_MAX;
    smoothingData->training.max = 0;
}

// Accumulate the rx frame time samples. Once we've collected enough samples calculate the
// average and return true.
FAST_CODE bool rcSmoothingAccumulateSample(rcSmoothingFilter_t *smoothingData, int rxFrameTimeUs) {
    smoothingData->training.sum += rxFrameTimeUs;
    smoothingData->training.count++;
    smoothingData->training.max = MAX(smoothingData->training.max, rxFrameTimeUs);
    smoothingData->training.min = MIN(smoothingData->training.min, rxFrameTimeUs);
    // if we've collected enough samples then calculate the average and reset the accumulation
    if (smoothingData->training.count >= RC_SMOOTHING_FILTER_TRAINING_SAMPLES) {
        smoothingData->training.sum = smoothingData->training.sum - smoothingData->training.min - smoothingData->training.max; // Throw out high and low samples
        smoothingData->averageFrameTimeUs = lrintf(smoothingData->training.sum / (smoothingData->training.count - 2));
        rcSmoothingResetAccumulation(smoothingData);
        return true;
    }
    return false;
}

// Determine if we need to caclulate filter cutoffs. If not then we can avoid
// examining the rx frame times completely
FAST_CODE_NOINLINE bool rcSmoothingAutoCalculate(void) {
    bool ret = false;
    // if the input cutoff is 0 (auto) then we need to calculate cutoffs
    if (rxConfig()->rc_smoothing_input_cutoff == 0) {
        ret = true;
    }
    return ret;
}

FAST_CODE uint8_t processRcSmoothingFilter(void) {
    uint8_t updatedChannel = 0;
    static FAST_RAM_ZERO_INIT float lastRxData[4];
    static FAST_RAM_ZERO_INIT bool initialized;
    static FAST_RAM_ZERO_INIT timeMs_t validRxFrameTimeMs;
    static FAST_RAM_ZERO_INIT bool calculateCutoffs;
    // first call initialization
    if (!initialized) {
        initialized = true;
        rcSmoothingData.filterInitialized = false;
        rcSmoothingData.averageFrameTimeUs = 0;
        rcSmoothingResetAccumulation(&rcSmoothingData);
        rcSmoothingData.inputCutoffFrequency = rxConfig()->rc_smoothing_input_cutoff;
        calculateCutoffs = rcSmoothingAutoCalculate();
        // if we don't need to calculate cutoffs dynamically then the filters can be initialized now
        if (!calculateCutoffs) {
            rcSmoothingSetFilterCutoffs(&rcSmoothingData);
            rcSmoothingData.filterInitialized = true;
        }
    }
    if (isRXDataNew) {
        // store the new raw channel values
        for (int i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
            if ((1 << i) & interpolationChannels) {
                lastRxData[i] = rcCommand[i];
            }
        }
        // for dynamically calculated filters we need to examine each rx frame interval
        if (calculateCutoffs) {
            const timeMs_t currentTimeMs = millis();
            int sampleState = 0;
            // If the filter cutoffs are set to auto and we have good rx data, then determine the average rx frame rate
            // and use that to calculate the filter cutoff frequencies
            if ((currentTimeMs > RC_SMOOTHING_FILTER_STARTUP_DELAY_MS) && (targetPidLooptime > 0)) { // skip during FC initialization
                if (rxIsReceivingSignal()  && rcSmoothingRxRateValid(currentRxRefreshRate)) {
                    // set the guard time expiration if it's not set
                    if (validRxFrameTimeMs == 0) {
                        validRxFrameTimeMs = currentTimeMs + (rcSmoothingData.filterInitialized ? RC_SMOOTHING_FILTER_RETRAINING_DELAY_MS : RC_SMOOTHING_FILTER_TRAINING_DELAY_MS);
                    } else {
                        sampleState = 1;
                    }
                    // if the guard time has expired then process the rx frame time
                    if (currentTimeMs > validRxFrameTimeMs) {
                        sampleState = 2;
                        bool accumulateSample = true;
                        // During initial training process all samples.
                        // During retraining check samples to determine if they vary by more than the limit percentage.
                        if (rcSmoothingData.filterInitialized) {
                            const float percentChange = (ABS(currentRxRefreshRate - rcSmoothingData.averageFrameTimeUs) / (float)rcSmoothingData.averageFrameTimeUs) * 100;
                            if (percentChange < RC_SMOOTHING_RX_RATE_CHANGE_PERCENT) {
                                // We received a sample that wasn't more than the limit percent so reset the accumulation
                                // During retraining we need a contiguous block of samples that are all significantly different than the current average
                                rcSmoothingResetAccumulation(&rcSmoothingData);
                                accumulateSample = false;
                            }
                        }
                        // accumlate the sample into the average
                        if (accumulateSample) {
                            if (rcSmoothingAccumulateSample(&rcSmoothingData, currentRxRefreshRate)) {
                                // the required number of samples were collected so set the filter cutoffs
                                rcSmoothingSetFilterCutoffs(&rcSmoothingData);
                                rcSmoothingData.filterInitialized = true;
                                validRxFrameTimeMs = 0;
                            }
                        }
                    }
                } else {
                    // we have either stopped receiving rx samples (failsafe?) or the sample time is unreasonable so reset the accumulation
                    rcSmoothingResetAccumulation(&rcSmoothingData);
                }
            }
            // rx frame rate training blackbox debugging
            if (debugMode == DEBUG_RC_SMOOTHING_RATE) {
                DEBUG_SET(DEBUG_RC_SMOOTHING_RATE, 0, currentRxRefreshRate);              // log each rx frame interval
                DEBUG_SET(DEBUG_RC_SMOOTHING_RATE, 1, rcSmoothingData.training.count);    // log the training step count
                DEBUG_SET(DEBUG_RC_SMOOTHING_RATE, 2, rcSmoothingData.averageFrameTimeUs);// the current calculated average
                DEBUG_SET(DEBUG_RC_SMOOTHING_RATE, 3, sampleState);                       // indicates whether guard time is active
            }
        }
    }
    if (rcSmoothingData.filterInitialized && (debugMode == DEBUG_RC_SMOOTHING)) {
        // after training has completed then log the raw rc channel and the calculated
        // average rx frame rate that was used to calculate the automatic filter cutoffs
        DEBUG_SET(DEBUG_RC_SMOOTHING, 0, lrintf(lastRxData[rxConfig()->rc_smoothing_debug_axis]));
        DEBUG_SET(DEBUG_RC_SMOOTHING, 3, rcSmoothingData.averageFrameTimeUs);
    }
    // each pid loop continue to apply the last received channel value to the filter
    for (updatedChannel = 0; updatedChannel < PRIMARY_CHANNEL_COUNT; updatedChannel++) {
        if ((1 << updatedChannel) & interpolationChannels) {  // only smooth selected channels base on the rc_interp_ch value
            if (rcSmoothingData.filterInitialized) {
                switch (rxConfig()->rc_smoothing_input_type) {
                case RC_SMOOTHING_INPUT_PT1:
                    rcCommand[updatedChannel] = pt1FilterApply((pt1Filter_t*) &rcSmoothingData.filter[updatedChannel], lastRxData[updatedChannel]);
                    break;
                case RC_SMOOTHING_INPUT_BIQUAD:
                default:
                    rcCommand[updatedChannel] = biquadFilterApplyDF1((biquadFilter_t*) &rcSmoothingData.filter[updatedChannel], lastRxData[updatedChannel]);
                    break;
                case RC_SMOOTHING_INPUT_PT2:
                case RC_SMOOTHING_INPUT_PT3:
                case RC_SMOOTHING_INPUT_PT4:
                    rcCommand[updatedChannel] = ptnFilterApply((ptnFilter_t*) &rcSmoothingData.filter[updatedChannel], lastRxData[updatedChannel]);
                    break;
                  }
            } else {
                // If filter isn't initialized yet then use the actual unsmoothed rx channel data
                rcCommand[updatedChannel] = lastRxData[updatedChannel];
            }
        }
    }
    return interpolationChannels;
}
#endif // USE_RC_SMOOTHING_FILTER

#ifdef USE_FEEDFORWARD
// Stick feedforward, ported from Betaflight 4.5 (fc/rc.c calculateFeedforward).
// Runs once per rx frame on the raw (unsmoothed) setpoint, then a PT3 smooths it at the PID rate.
// Nothing runs while f_roll/f_pitch/f_yaw are all 0.
#define FEEDFORWARD_MAX_AVERAGING 4
#define FEEDFORWARD_SMOOTHING_MIN_HZ 15.0f

typedef struct feedforwardRuntime_s {
    bool enabled;
    float transition;
    float transitionInv;
    uint8_t averaging;            // number of points, 1 = off
    float smoothFactor;
    float jitterFactor;
    float jitterFactorInv;
    float boostFactor;
    float maxRateLimit;
} feedforwardRuntime_t;

static FAST_RAM_ZERO_INIT feedforwardRuntime_t ff;
STATIC_UNIT_TESTED FAST_RAM_ZERO_INIT float maxRcRate[XYZ_AXIS_COUNT];
STATIC_UNIT_TESTED FAST_RAM_ZERO_INIT float feedforwardRaw[XYZ_AXIS_COUNT];
static FAST_RAM_ZERO_INIT ptnFilter_t feedforwardPt3[XYZ_AXIS_COUNT];
static FAST_RAM_ZERO_INIT float feedforwardCutoffHz;
static FAST_RAM_ZERO_INIT float feedforwardAvgRxIntervalUs;

void feedforwardInit(const pidProfileExtra_t *extra, bool enabled) {
    ff.enabled = enabled;
    ff.transition = extra->feedforward_transition / 100.0f;
    ff.transitionInv = extra->feedforward_transition ? 100.0f / extra->feedforward_transition : 0.0f;
    ff.averaging = MIN(extra->feedforward_averaging, FEEDFORWARD_MAX_AVERAGING - 1) + 1;
    ff.smoothFactor = 1.0f - 0.01f * extra->feedforward_smooth_factor;
    ff.jitterFactor = extra->feedforward_jitter_factor;
    // the extra division by 2 averages the sum of the two previous rcCommand deltas
    ff.jitterFactorInv = extra->feedforward_jitter_factor ? 1.0f / (2.0f * extra->feedforward_jitter_factor) : 0.0f;
    ff.boostFactor = 0.1f * extra->feedforward_boost;
    ff.maxRateLimit = extra->feedforward_max_rate_limit;
    feedforwardCutoffHz = 0.0f; // forces a filter (re)initialisation on the next rx frame
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        feedforwardRaw[axis] = 0.0f;
    }
}

static float feedforwardAverage(int axis, float value) {
    static FAST_RAM_ZERO_INIT float history[XYZ_AXIS_COUNT][FEEDFORWARD_MAX_AVERAGING];
    static FAST_RAM_ZERO_INIT uint8_t head[XYZ_AXIS_COUNT];
    history[axis][head[axis]] = value;
    head[axis] = (head[axis] + 1) % ff.averaging;
    float sum = 0.0f;
    for (int i = 0; i < ff.averaging; i++) {
        sum += history[axis][i];
    }
    return sum / ff.averaging;
}

static void feedforwardUpdateSmoothing(void) {
    if (targetPidLooptime == 0) {
        return;
    }
    const float intervalUs = currentRxRefreshRate;
    if (feedforwardAvgRxIntervalUs == 0.0f) {
        feedforwardAvgRxIntervalUs = intervalUs;
    } else {
        feedforwardAvgRxIntervalUs += 0.1f * (intervalUs - feedforwardAvgRxIntervalUs);
    }
    // Betaflight: auto cutoff = rx rate * 1.5 / (1 + rc_smoothing_auto_factor / 10), or rc_smoothing_feedforward_cutoff
    const float autoFactor = 1.5f / (1.0f + rxConfig()->rc_smoothing_auto_factor_rpy / 10.0f);
    const float cutoffHz = rxConfig()->rc_smoothing_feedforward_cutoff
        ? rxConfig()->rc_smoothing_feedforward_cutoff
        : MAX(FEEDFORWARD_SMOOTHING_MIN_HZ, autoFactor * 1e6f / feedforwardAvgRxIntervalUs);
    const float pidDt = targetPidLooptime * 1e-6f;
    if (feedforwardCutoffHz == 0.0f) {
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            ptnFilterInit(&feedforwardPt3[axis], 3, lrintf(cutoffHz), pidDt);
        }
        feedforwardCutoffHz = cutoffHz;
    } else if (fabsf(cutoffHz - feedforwardCutoffHz) > 0.1f * feedforwardCutoffHz) {
        // follow a lasting change of the rx rate without touching the filter state
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            ptnFilterUpdate(&feedforwardPt3[axis], cutoffHz, 1.961459177f, pidDt); // PT3 cutoff scale
        }
        feedforwardCutoffHz = cutoffHz;
    }
}

STATIC_UNIT_TESTED void calculateFeedforward(int axis, float setpoint, float rcCommandValue, float rcDeflectionAbsRaw, float rxIntervalUs) {
    const float rxInterval = rxIntervalUs * 1e-6f;
    float rxRate = 1.0f / rxInterval;
    static FAST_RAM_ZERO_INIT float prevRxInterval;
    static FAST_RAM_ZERO_INIT float prevRcCommand[XYZ_AXIS_COUNT];
    static FAST_RAM_ZERO_INIT float prevRcCommandDeltaAbs[XYZ_AXIS_COUNT];
    static FAST_RAM_ZERO_INIT float prevSetpoint[XYZ_AXIS_COUNT];
    static FAST_RAM_ZERO_INIT float prevSetpointSpeed[XYZ_AXIS_COUNT];
    static FAST_RAM_ZERO_INIT float prevAcceleration[XYZ_AXIS_COUNT];
    static FAST_RAM_ZERO_INIT bool prevDuplicatePacket[XYZ_AXIS_COUNT];

    const float rcCommandDeltaAbs = fabsf(rcCommandValue - prevRcCommand[axis]);
    prevRcCommand[axis] = rcCommandValue;
    float setpointSpeed = setpoint - prevSetpoint[axis];
    prevSetpoint[axis] = setpoint;
    float setpointAcceleration;

    // attenuators
    float zeroTheAcceleration = 1.0f;
    float jitterAttenuator = 1.0f;
    if (ff.jitterFactor) {
        if (rcCommandDeltaAbs < ff.jitterFactor) {
            jitterAttenuator = MAX(1.0f - (rcCommandDeltaAbs + prevRcCommandDeltaAbs[axis]) * ff.jitterFactorInv, 0.0f);
            jitterAttenuator = 1.0f - jitterAttenuator * jitterAttenuator;
        }
    }
    prevRcCommandDeltaAbs[axis] = rcCommandDeltaAbs;

    // interpolate the setpoint speed over duplicate rx packets
    if (rcCommandDeltaAbs) {
        if (prevDuplicatePacket[axis]) {
            rxRate = 1.0f / (rxInterval + prevRxInterval);
            zeroTheAcceleration = 0.0f;
        }
        setpointSpeed *= rxRate;
        prevDuplicatePacket[axis] = false;
    } else {
        if (!prevDuplicatePacket[axis]) {
            // first duplicate after movement
            setpointSpeed = prevSetpointSpeed[axis];
            if (fabsf(setpoint) < 0.95f * maxRcRate[axis]) {
                setpointSpeed += prevAcceleration[axis];
            }
        } else {
            // second and later duplicates
            setpointSpeed = 0.0f;
            prevSetpointSpeed[axis] = 0.0f;
        }
        zeroTheAcceleration = 0.0f;
        prevDuplicatePacket[axis] = true;
    }
    prevRxInterval = rxInterval; // same value for every axis of a frame, as in Betaflight

    setpointSpeed = prevSetpointSpeed[axis] + ff.smoothFactor * (setpointSpeed - prevSetpointSpeed[axis]);
    setpointAcceleration = (setpointSpeed - prevSetpointSpeed[axis]) * rxRate * 0.01f;
    prevSetpointSpeed[axis] = setpointSpeed;
    setpointAcceleration = prevAcceleration[axis] + ff.smoothFactor * (setpointAcceleration - prevAcceleration[axis]);
    prevAcceleration[axis] = setpointAcceleration * zeroTheAcceleration;
    setpointAcceleration *= ff.boostFactor * jitterAttenuator * zeroTheAcceleration;

    float feedforward = setpointSpeed + setpointAcceleration;
    if (axis == FD_ROLL) {
        DEBUG_SET(DEBUG_FEEDFORWARD, 0, lrintf(setpoint));
        DEBUG_SET(DEBUG_FEEDFORWARD, 1, lrintf(setpointSpeed * 0.1f));
        DEBUG_SET(DEBUG_FEEDFORWARD, 2, lrintf(feedforward * 0.1f));
    }
    if (ff.transition != 0.0f && rcDeflectionAbsRaw < ff.transition) {
        feedforward *= rcDeflectionAbsRaw * ff.transitionInv;
    }
    if (ff.averaging > 1) {
        feedforward = feedforwardAverage(axis, feedforward);
    }
    feedforward *= jitterAttenuator;
    if (ff.maxRateLimit && axis < FD_YAW) {
        if (feedforward * setpoint > 0.0f) { // same direction
            const float limit = (maxRcRate[axis] - fabsf(setpoint)) * ff.maxRateLimit;
            feedforward = (limit > 0.0f) ? constrainf(feedforward, -limit, limit) : 0.0f;
        }
    }
    feedforwardRaw[axis] = feedforward;
    if (axis == FD_ROLL) {
        DEBUG_SET(DEBUG_FEEDFORWARD, 3, lrintf(feedforward * 0.1f));
    }
}

static void processFeedforward(void) {
    feedforwardUpdateSmoothing();
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        float setpoint = 0.0f;
        float rcCommandf = 0.0f;
#ifdef USE_GPS_RESCUE
        if (!((axis == FD_YAW) && FLIGHT_MODE(GPS_RESCUE_MODE)))
#endif
        {
            rcCommandf = rcCommand[axis] / 500.0f;
            setpoint = constrainf(applyRates(axis, rcCommandf, fabsf(rcCommandf)), -SETPOINT_RATE_LIMIT, SETPOINT_RATE_LIMIT);
        }
        calculateFeedforward(axis, setpoint, rcCommand[axis], fabsf(rcCommandf), currentRxRefreshRate);
    }
}

// Once per PID loop and axis: the smoothed feedforward, in deg/s/s like Betaflight's
FAST_CODE float feedforwardApply(int axis) {
    if (feedforwardCutoffHz == 0.0f) {
        return 0.0f;
    }
    return ptnFilterApply(&feedforwardPt3[axis], feedforwardRaw[axis]);
}
#endif // USE_FEEDFORWARD

#ifdef USE_RC_SMOOTHING_FILTER
// RC smoothing ported from Betaflight 4.5 (fc/rc.c processRcSmoothingFilter), rc_smoothing_type = BETAFLIGHT.
// The rates are applied to the raw rx values once per frame; a PT3 then smooths the setpoint of
// roll/pitch/yaw and the throttle at the PID rate. Auto cutoffs follow a smoothed rx rate.
#define RC_SMOOTHING_BF_MIN_CUTOFF_HZ 15
#define RC_SMOOTHING_BF_PT3_SCALE 1.961459177f

typedef struct rcSmoothingBetaflight_s {
    bool filterInitialized;
    bool autoCutoffs;
    uint8_t sampleCount;
    float smoothedRxRateHz;
    float factorSetpoint;
    float factorThrottle;
    uint16_t setpointCutoffHz;
    uint16_t throttleCutoffHz;
    ptnFilter_t filter[4];
    float raw[4];
} rcSmoothingBetaflight_t;

static FAST_RAM_ZERO_INIT rcSmoothingBetaflight_t bfSmoothing;

static void rcSmoothingBetaflightSetCutoffs(void) {
    const uint16_t oldSetpointCutoffHz = bfSmoothing.setpointCutoffHz;
    const uint16_t oldThrottleCutoffHz = bfSmoothing.throttleCutoffHz;
    const uint8_t setpointSetting = rxConfig()->rc_smoothing_setpoint_cutoff;
    const uint8_t throttleSetting = rxConfig()->rc_smoothing_throttle_cutoff;
    bfSmoothing.setpointCutoffHz = setpointSetting ? setpointSetting
        : MAX(RC_SMOOTHING_BF_MIN_CUTOFF_HZ, (uint16_t)(bfSmoothing.smoothedRxRateHz * bfSmoothing.factorSetpoint));
    bfSmoothing.throttleCutoffHz = throttleSetting ? throttleSetting
        : MAX(RC_SMOOTHING_BF_MIN_CUTOFF_HZ, (uint16_t)(bfSmoothing.smoothedRxRateHz * bfSmoothing.factorThrottle));
    const float dT = targetPidLooptime * 1e-6f;
    for (int i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
        const uint16_t cutoffHz = (i == THROTTLE) ? bfSmoothing.throttleCutoffHz : bfSmoothing.setpointCutoffHz;
        const uint16_t oldCutoffHz = (i == THROTTLE) ? oldThrottleCutoffHz : oldSetpointCutoffHz;
        if (!bfSmoothing.filterInitialized) {
            ptnFilterInit(&bfSmoothing.filter[i], 3, cutoffHz, dT);
            bfSmoothing.filter[i].state[1] = bfSmoothing.filter[i].state[2] = bfSmoothing.filter[i].state[3] = bfSmoothing.raw[i];
        } else if (cutoffHz != oldCutoffHz) {
            ptnFilterUpdate(&bfSmoothing.filter[i], cutoffHz, RC_SMOOTHING_BF_PT3_SCALE, dT);
        }
    }
    bfSmoothing.filterInitialized = true;
    DEBUG_SET(DEBUG_RC_SMOOTHING, 1, bfSmoothing.setpointCutoffHz);
    DEBUG_SET(DEBUG_RC_SMOOTHING, 2, bfSmoothing.throttleCutoffHz);
}

static void processRcSmoothingBetaflight(void) {
    static FAST_RAM_ZERO_INIT bool initialized;
    if (!initialized) {
        initialized = true;
        bfSmoothing.filterInitialized = false;
        bfSmoothing.factorSetpoint = 1.5f / (1.0f + rxConfig()->rc_smoothing_auto_factor_rpy / 10.0f);
        bfSmoothing.factorThrottle = 1.5f / (1.0f + rxConfig()->rc_smoothing_auto_factor_throttle / 10.0f);
        bfSmoothing.autoCutoffs = !rxConfig()->rc_smoothing_setpoint_cutoff || !rxConfig()->rc_smoothing_throttle_cutoff;
    }
    if (isRXDataNew) {
        // raw setpoints from the raw rx values (rates, GPS rescue yaw, deflection)
        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            calculateSetpointRate(axis);
            bfSmoothing.raw[axis] = setpointRate[axis];
        }
        bfSmoothing.raw[THROTTLE] = rcCommand[THROTTLE];
        if (!bfSmoothing.autoCutoffs) {
            if (!bfSmoothing.filterInitialized && targetPidLooptime) {
                rcSmoothingBetaflightSetCutoffs();
            }
        } else if (millis() > 1000 && targetPidLooptime) {
            static FAST_RAM_ZERO_INIT uint16_t previousRxIntervalUs;
            static FAST_RAM_ZERO_INIT float prevRxRateHz;
            const uint16_t rxIntervalUs = currentRxRefreshRate;
            if (rxIsReceivingSignal() && rcSmoothingRxRateValid(rxIntervalUs)) {
                // leave out large steps (dropouts, telemetry), as Betaflight does
                if (ABS(rxIntervalUs - previousRxIntervalUs) < (previousRxIntervalUs - (previousRxIntervalUs / 8))) {
                    prevRxRateHz += 0.1f * (1e6f / rxIntervalUs - prevRxRateHz);
                    if (bfSmoothing.sampleCount) {
                        bfSmoothing.sampleCount--;
                    } else {
                        bfSmoothing.smoothedRxRateHz = prevRxRateHz;
                        rcSmoothingBetaflightSetCutoffs();
                        bfSmoothing.sampleCount = 3; // recalculate every 4 accepted frames
                    }
                }
                previousRxIntervalUs = rxIntervalUs;
            } else {
                bfSmoothing.sampleCount = 0;
            }
        }
        DEBUG_SET(DEBUG_RC_SMOOTHING, 0, lrintf(bfSmoothing.smoothedRxRateHz));
    }
    // every PID loop, the last rx values go through the filters
    for (int i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
        const float value = bfSmoothing.filterInitialized ? ptnFilterApply(&bfSmoothing.filter[i], bfSmoothing.raw[i]) : bfSmoothing.raw[i];
        if (i == THROTTLE) {
            rcCommand[THROTTLE] = value;
        } else {
            setpointRate[i] = value;
            memcpy((uint32_t*)&setpointRateInt[i], (uint32_t*)&setpointRate[i], sizeof(float));
        }
    }
}
#endif // USE_RC_SMOOTHING_FILTER

FAST_CODE void processRcCommand(void) {
    uint8_t updatedChannel;
#ifdef USE_FEEDFORWARD
    // rcCommand still holds the raw rx values here: the smoothing below overwrites them
    if (isRXDataNew && ff.enabled) {
        processFeedforward();
    }
#endif
    bool setpointsReady = false;
    switch (rxConfig()->rc_smoothing_type) {
#ifdef USE_RC_SMOOTHING_FILTER
    case RC_SMOOTHING_TYPE_FILTER:
        updatedChannel = processRcSmoothingFilter();
        break;
    case RC_SMOOTHING_TYPE_BETAFLIGHT:
        processRcSmoothingBetaflight();
        updatedChannel = FD_YAW + 1; // smoothed setpoints change every loop
        setpointsReady = true;
        break;
#endif // USE_RC_SMOOTHING_FILTER
    case RC_SMOOTHING_TYPE_INTERPOLATION:
    default:
        updatedChannel = processRcInterpolation();
        break;
    }
    if (isRXDataNew || updatedChannel) {
        const uint8_t maxUpdatedAxis = isRXDataNew ? FD_YAW : MIN(updatedChannel, FD_YAW); // throttle channel doesn't require rate calculation
#if defined(SIMULATOR_BUILD)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunsafe-loop-optimizations"
#endif
        for (int axis = FD_ROLL; axis <= maxUpdatedAxis && !setpointsReady; axis++) {
#if defined(SIMULATOR_BUILD)
#pragma GCC diagnostic pop
#endif
            calculateSetpointRate(axis);
        }
        DEBUG_SET(DEBUG_RC_INTERPOLATION, 3, setpointRate[0]);
        isSetpointNew = 1;
        if (debugMode == DEBUG_RC_INTERPOLATION) {
            debug[2] = rcInterpolationStepCount;
            debug[3] = setpointRate[0];
        }
        // Scaling of AngleRate to camera angle (Mixing Roll and Yaw)
        if ((rxConfig()->fpvCamAngleDegrees || (rxConfig()->cinematicYaw && !(accelerometerConfig()->acc_hardware == ACC_NONE))) && IS_RC_MODE_ACTIVE(BOXFPVANGLEMIX) && !FLIGHT_MODE(HEADFREE_MODE)) {
            scaleRcCommandToFpvCamAngle();
        }
        // HEADFREE_MODE in ACRO_MODE
        // yaw rotation is earthframe bound
        if (FLIGHT_MODE(HEADFREE_MODE) && (!FLIGHT_MODE(ANGLE_MODE)) && (!FLIGHT_MODE(HORIZON_MODE))) {
            quaternion  vSetpointRate = VECTOR_INITIALIZE;
            vSetpointRate.x = setpointRate[ROLL];
            vSetpointRate.y = setpointRate[PITCH];
            vSetpointRate.z = setpointRate[YAW];
            quaternionTransformVectorEarthToBody(&vSetpointRate, &qHeadfree);
            setpointRate[ROLL] = constrainf(vSetpointRate.x, -SETPOINT_RATE_LIMIT, SETPOINT_RATE_LIMIT);
            setpointRate[PITCH] = constrainf(vSetpointRate.y, -SETPOINT_RATE_LIMIT, SETPOINT_RATE_LIMIT);
            setpointRate[YAW] = constrainf(vSetpointRate.z, -SETPOINT_RATE_LIMIT, SETPOINT_RATE_LIMIT);
        }
        DEBUG_SET(DEBUG_ANGLERATE, ROLL, setpointRate[ROLL]);
        DEBUG_SET(DEBUG_ANGLERATE, PITCH, setpointRate[PITCH]);
        DEBUG_SET(DEBUG_ANGLERATE, YAW, setpointRate[YAW]);
    }
    if (isRXDataNew) {
        isRXDataNew = false;
    }
}

static void applyRollYawMix(void) {
    float rollAddition, yawAddition, unchangedRoll;

    unchangedRoll = rcCommand[FD_ROLL];
    yawAddition = rcCommand[FD_YAW] * (currentControlRateProfile->addYawToRollRc / 100.0f) * -GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);
    rcCommand[FD_ROLL] = constrainf((rcCommand[FD_ROLL] + yawAddition), -500.0f, 500.0f);

    rollAddition = unchangedRoll * (currentControlRateProfile->addRollToYawRc / 100.0f) * -GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);
    rcCommand[FD_YAW] = constrainf((rcCommand[FD_YAW] + rollAddition), -500.0f, 500.0f);
}

static void applyPolarExpo(void) {
    const float roll_pitch_mag = fast_fsqrtf((rcCommand[FD_ROLL] * rcCommand[FD_ROLL] / 250000.0f) + (rcCommand[FD_PITCH] * rcCommand[FD_PITCH] / 250000.0f));

    float roll_pitch_scale;
    const float rollPitchMagExpo = currentControlRateProfile->rollPitchMagExpo / 100.0f;
    if (roll_pitch_mag > 1.0f) {
        roll_pitch_scale = (1.0f / roll_pitch_mag);
        roll_pitch_scale = ((roll_pitch_scale - 1.0f) * rollPitchMagExpo) + 1.0f;
    } else {
        roll_pitch_scale = 1.0f;
    }

    rcCommand[FD_ROLL] *= roll_pitch_scale;
    rcCommand[FD_PITCH] *= roll_pitch_scale;
}

FAST_CODE static float calculateK(float k, const float dT) {
    if (k == 0.0f) {
        return 0;
    }
    // scale so it feels like running at 62.5hz (16ms) regardless of the current rx rate
    const float rxRate = 1.0f / dT;
    const float rxRateFactor = (rxRate / 62.5f) * rxRate;
    const float freq = k / ((1.0f / rxRateFactor) * (1.0f - k));
    const float RC = 1.0f / freq;

    return dT / (RC + dT);
}

FAST_CODE static float rateDynamics(float rcCommand, const int axis, const float dT) {
    static FAST_RAM_ZERO_INIT float lastRcCommandData[3];
    static FAST_RAM_ZERO_INIT float iterm[3];
    if (((currentControlRateProfile->rateDynamics.rateSensCenter != 100) || (currentControlRateProfile->rateDynamics.rateSensEnd != 100))
            || ((currentControlRateProfile->rateDynamics.rateWeightCenter > 0) || (currentControlRateProfile->rateDynamics.rateWeightEnd > 0))) {
        float pterm_centerStick, pterm_endStick, pterm, iterm_centerStick, iterm_endStick, dterm_centerStick, dterm_endStick, dterm;
        float rcCommandPercent;
        float rcCommandError;
        float inverseRcCommandPercent;

        rcCommandPercent = fabsf(rcCommand) / 500.0f; // make rcCommandPercent go from 0 to 1
        inverseRcCommandPercent = 1.0f - rcCommandPercent;

        pterm_centerStick = inverseRcCommandPercent * rcCommand * (currentControlRateProfile->rateDynamics.rateSensCenter / 100.0f); // valid pterm values are between 50-150
        pterm_endStick = rcCommandPercent * rcCommand * (currentControlRateProfile->rateDynamics.rateSensEnd / 100.0f);
        pterm = pterm_centerStick + pterm_endStick;
        rcCommandError = rcCommand - (pterm + iterm[axis]);
        rcCommand = pterm; // add this fake pterm to the rcCommand

        iterm_centerStick = inverseRcCommandPercent * rcCommandError * calculateK(currentControlRateProfile->rateDynamics.rateCorrectionCenter / 100.0f, dT); // valid iterm values are between 0-95
        iterm_endStick = rcCommandPercent * rcCommandError * calculateK(currentControlRateProfile->rateDynamics.rateCorrectionEnd / 100.0f, dT);
        iterm[axis] += iterm_centerStick + iterm_endStick;
        rcCommand = rcCommand + iterm[axis]; // add the iterm to the rcCommand

        dterm_centerStick = inverseRcCommandPercent * (lastRcCommandData[axis] - rcCommand) * calculateK(currentControlRateProfile->rateDynamics.rateWeightCenter / 100.0f, dT); // valid dterm values are between 0-95
        dterm_endStick = rcCommandPercent * (lastRcCommandData[axis] - rcCommand) * calculateK(currentControlRateProfile->rateDynamics.rateWeightEnd / 100.0f, dT);
        dterm = dterm_centerStick + dterm_endStick;
        rcCommand = rcCommand + dterm; // add dterm to the rcCommand (this is real dterm)

        lastRcCommandData[axis] = rcCommand;
    }
    return rcCommand;
}

FAST_CODE_PREF FAST_CODE_NOINLINE void updateRcCommands(void) {
    isRXDataNew = true;
    // PITCH & ROLL only dynamic PID adjustment,  depending on throttle value
    int32_t propP;
    if (rcData[THROTTLE] < currentControlRateProfile->tpa_breakpoint) {
        propP = 100;
        throttlePAttenuation = 1.0f;
    } else {
        if ((uint16_t)currentControlRateProfile->dynThrP > 100) {
            propP = 100 + ((uint16_t)currentControlRateProfile->dynThrP - 100) * (rcData[THROTTLE] - currentControlRateProfile->tpa_breakpoint) / (2000 - currentControlRateProfile->tpa_breakpoint);
        } else {
            propP = 100 - (100 - currentControlRateProfile->dynThrP) * (rcData[THROTTLE] - currentControlRateProfile->tpa_breakpoint) / (2000 - currentControlRateProfile->tpa_breakpoint);
        }
        throttlePAttenuation = propP / 100.0f;
    }
    int32_t propI;
    if (rcData[THROTTLE] < currentControlRateProfile->tpa_breakpoint) {
        propI = 100;
        throttleIAttenuation = 1.0f;
    } else {
        if ((uint16_t)currentControlRateProfile->dynThrI > 100) {
            propI = 100 + ((uint16_t)currentControlRateProfile->dynThrI - 100) * (rcData[THROTTLE] - currentControlRateProfile->tpa_breakpoint) / (2000 - currentControlRateProfile->tpa_breakpoint);
        } else {
            propI = 100 - (100 - currentControlRateProfile->dynThrI) * (rcData[THROTTLE] - currentControlRateProfile->tpa_breakpoint) / (2000 - currentControlRateProfile->tpa_breakpoint);
        }
        throttleIAttenuation = propI / 100.0f;
    }
    int32_t propD;
    if (rcData[THROTTLE] < currentControlRateProfile->tpa_breakpoint) {
        propD = 100;
        throttleDAttenuation = 1.0f;
    } else {
        if ((uint16_t)currentControlRateProfile->dynThrD > 100) {
            propD = 100 + ((uint16_t)currentControlRateProfile->dynThrD - 100) * (rcData[THROTTLE] - currentControlRateProfile->tpa_breakpoint) / (2000 - currentControlRateProfile->tpa_breakpoint);
        } else {
            propD = 100 - (100 - currentControlRateProfile->dynThrD) * (rcData[THROTTLE] - currentControlRateProfile->tpa_breakpoint) / (2000 - currentControlRateProfile->tpa_breakpoint);
        }
        throttleDAttenuation = propD / 100.0f;
    }

    const float dT = currentRxRefreshRate * 1e-6f;
    for (int axis = 0; axis < 3; axis++) {
        // non coupled PID reduction scaler used in PID controller 1 and PID controller 2.
        int32_t tmp = MIN(ABS(rcData[axis] - rxConfig()->midrc), 500);
        if (axis == ROLL || axis == PITCH) {
            if (tmp > rcControlsConfig()->deadband) {
                tmp -= rcControlsConfig()->deadband;
            } else {
                tmp = 0;
            }
            rcCommand[axis] = tmp;
        } else {
            if (tmp > rcControlsConfig()->yaw_deadband) {
                tmp -= rcControlsConfig()->yaw_deadband;
            } else {
                tmp = 0;
            }
            rcCommand[axis] = tmp * -GET_DIRECTION(rcControlsConfig()->yaw_control_reversed);
        }
        if (rcData[axis] < rxConfig()->midrc) {
            rcCommand[axis] = -rcCommand[axis];
        }
        rcCommand[axis] = rateDynamics(rcCommand[axis], axis, dT);
    }

      applyPolarExpo();

      applyRollYawMix();

      if (rxConfig()->showAlteredRc != 0) {
      for (int axis = 0; axis < 3; axis++) {
            if (axis == ROLL || axis == PITCH) {
                rcData[axis] = rcCommand[axis] + rxConfig()->midrc;
            } else {
                rcData[axis] = (rcCommand[axis] * -GET_DIRECTION(rcControlsConfig()->yaw_control_reversed)) + rxConfig()->midrc;
            }
        }
    }
    int32_t tmp;
    if (feature(FEATURE_3D)) {
        tmp = constrain(rcData[THROTTLE], PWM_RANGE_MIN, PWM_RANGE_MAX);
        tmp = (uint32_t)(tmp - PWM_RANGE_MIN);
    } else {
        tmp = constrain(rcData[THROTTLE], rxConfig()->mincheck, PWM_RANGE_MAX);
        tmp = (uint32_t)(tmp - rxConfig()->mincheck) * PWM_RANGE_MIN / (PWM_RANGE_MAX - rxConfig()->mincheck);
    }
    if (getLowVoltageCutoff()->enabled) {
        tmp = tmp * getLowVoltageCutoff()->percentage / 100;
    }
    rcCommand[THROTTLE] = rcLookupThrottle(tmp);
    if (feature(FEATURE_3D) && !failsafeIsActive()) {
        if (!flight3DConfig()->switched_mode3d) {
            if (IS_RC_MODE_ACTIVE(BOX3D)) {
                fix12_t throttleScaler = qConstruct(rcCommand[THROTTLE] - 1000, 1000);
                rcCommand[THROTTLE] = rxConfig()->midrc + qMultiply(throttleScaler, PWM_RANGE_MAX - rxConfig()->midrc);
            }
        } else {
            if (IS_RC_MODE_ACTIVE(BOX3D)) {
                reverseMotors = true;
                fix12_t throttleScaler = qConstruct(rcCommand[THROTTLE] - 1000, 1000);
                rcCommand[THROTTLE] = rxConfig()->midrc + qMultiply(throttleScaler, PWM_RANGE_MIN - rxConfig()->midrc);
            } else {
                reverseMotors = false;
                fix12_t throttleScaler = qConstruct(rcCommand[THROTTLE] - 1000, 1000);
                rcCommand[THROTTLE] = rxConfig()->midrc + qMultiply(throttleScaler, PWM_RANGE_MAX - rxConfig()->midrc);
            }
        }
    }
    // HEADFREE_MODE  in ANGLE_MODE HORIZON_MODE
    // yaw rotation is bodyframe bound
    if (FLIGHT_MODE(HEADFREE_MODE) && (FLIGHT_MODE(ANGLE_MODE) || (FLIGHT_MODE(HORIZON_MODE)))) {
        quaternion  vRcCommand = VECTOR_INITIALIZE;
        vRcCommand.x = rcCommand[ROLL];
        vRcCommand.y = rcCommand[PITCH];
        quaternionTransformVectorEarthToBody(&vRcCommand, &qHeadfree);
        rcCommand[ROLL] = vRcCommand.x;
        rcCommand[PITCH] = vRcCommand.y;
    }
}

void resetYawAxis(void) {
    rcCommand[YAW] = 0;
    setpointRate[YAW] = 0;
}

bool isMotorsReversed(void) {
    return reverseMotors;
}

void initRcProcessing(void) {
    for (int i = 0; i < THROTTLE_LOOKUP_LENGTH; i++) {
        const int16_t tmp = 10 * i - currentControlRateProfile->thrMid8;
        uint8_t y = 1;
        if (tmp > 0)
            y = 100 - currentControlRateProfile->thrMid8;
        if (tmp < 0)
            y = currentControlRateProfile->thrMid8;
        lookupThrottleRC[i] = 10 * currentControlRateProfile->thrMid8 + tmp * (100 - currentControlRateProfile->thrExpo8 + (int32_t) currentControlRateProfile->thrExpo8 * (tmp * tmp) / (y * y)) / 10;
        lookupThrottleRC[i] = PWM_RANGE_MIN + (PWM_RANGE_MAX - PWM_RANGE_MIN) * lookupThrottleRC[i] / 1000; // [MINTHROTTLE;MAXTHROTTLE]
    }
    switch (currentControlRateProfile->rates_type) {
    case RATES_TYPE_BETAFLIGHT:
    default:
        applyRates = applyBetaflightRates;
        break;
    case RATES_TYPE_RACEFLIGHT:
        applyRates = applyRaceFlightRates;
        break;
    case RATES_TYPE_KISS:
        applyRates = applyKissRates;
        break;
    case RATES_TYPE_ACTUAL:
        applyRates = applyActualRates;
        break;
    }
    interpolationChannels = 0;
    switch (rxConfig()->rcInterpolationChannels) {
    case INTERPOLATION_CHANNELS_RPYT:
        interpolationChannels |= THROTTLE_FLAG;
        FALLTHROUGH;
    case INTERPOLATION_CHANNELS_RPY:
        interpolationChannels |= YAW_FLAG;
        FALLTHROUGH;
    case INTERPOLATION_CHANNELS_RP:
        interpolationChannels |= ROLL_FLAG | PITCH_FLAG;
        break;
    case INTERPOLATION_CHANNELS_RPT:
        interpolationChannels |= ROLL_FLAG | PITCH_FLAG;
        FALLTHROUGH;
    case INTERPOLATION_CHANNELS_T:
        interpolationChannels |= THROTTLE_FLAG;
        break;
    }
#ifdef USE_FEEDFORWARD
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        maxRcRate[axis] = applyRates(axis, 1.0f, 1.0f);
    }
#endif
#ifdef USE_YAW_SPIN_RECOVERY
    const int maxYawRate = (int)applyRates(FD_YAW, 1.0f, 1.0f);
    initYawSpinRecovery(maxYawRate);
#endif
}

bool rcSmoothingIsEnabled(void) {
    return !(
#if defined(USE_RC_SMOOTHING_FILTER)
               rxConfig()->rc_smoothing_type == RC_SMOOTHING_TYPE_INTERPOLATION &&
#endif
               rxConfig()->rcInterpolation == RC_SMOOTHING_OFF);
}

#ifdef USE_RC_SMOOTHING_FILTER
int rcSmoothingGetValue(int whichValue) {
    if (rxConfig()->rc_smoothing_type == RC_SMOOTHING_TYPE_BETAFLIGHT) {
        switch (whichValue) {
        case RC_SMOOTHING_VALUE_INPUT_ACTIVE:
            return bfSmoothing.setpointCutoffHz;
        case RC_SMOOTHING_VALUE_AVERAGE_FRAME:
            return bfSmoothing.smoothedRxRateHz > 0.0f ? lrintf(1e6f / bfSmoothing.smoothedRxRateHz) : 0;
        default:
            return 0;
        }
    }
    switch (whichValue) {
    case RC_SMOOTHING_VALUE_INPUT_ACTIVE:
        return rcSmoothingData.inputCutoffFrequency;
    case RC_SMOOTHING_VALUE_AVERAGE_FRAME:
        return rcSmoothingData.averageFrameTimeUs;
    default:
        return 0;
    }
}

bool rcSmoothingInitializationComplete(void) {
    switch (rxConfig()->rc_smoothing_type) {
    case RC_SMOOTHING_TYPE_FILTER:
        return rcSmoothingData.filterInitialized;
    case RC_SMOOTHING_TYPE_BETAFLIGHT:
        return bfSmoothing.filterInitialized;
    default:
        return true;
    }
}
#endif // USE_RC_SMOOTHING_FILTER
