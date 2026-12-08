/*
 * This file is part of EmuFlight. It is derived from Betaflight.
 *
 * This is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 * You should have received a copy of the GNU General Public
 * License along with this software.
 * If not, see <http://www.gnu.org/licenses/>.
 */

// Gyro notch filters that follow each motor's speed, reported by bidirectional DShot.
//
// CPU budget, kept as low as possible:
// - nothing runs unless dshot_bidir is ON and gyro_rpm_notch_harmonics > 0;
// - a notch is 3 shared coefficients (b, c, a2) and its 3 axes reuse them;
// - a notch below gyro_rpm_notch_min, or too close to Nyquist, is skipped entirely,
//   so an idling or stopped motor costs no filtering;
// - coefficients are recomputed round-robin, a few per PID loop, so every notch
//   is refreshed once per millisecond.

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_RPM_FILTER

#include "build/debug.h"

#include "common/filter.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/pwm_output.h"

#include "flight/mixer.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "rpm_filter.h"

#define SECONDS_PER_MINUTE      60.0f
#define ERPM_PER_LSB            100.0f
#define MIN_UPDATE_T            0.001f   // every notch is refreshed at least this often (s)
#define RPM_FILTER_FADE_HZ      50.0f    // notches fade in over this range above the minimum

PG_REGISTER_WITH_RESET_TEMPLATE(rpmFilterConfig_t, rpmFilterConfig, PG_RPM_FILTER_CONFIG, 0);

PG_RESET_TEMPLATE(rpmFilterConfig_t, rpmFilterConfig,
    .gyro_rpm_notch_harmonics = 3,
    .gyro_rpm_notch_min = 100,
    .gyro_rpm_notch_q = 500,
    .rpm_notch_lpf = 150,
);

typedef struct rpmNotchCoeff_s {
    float b;        // b0 = b2
    float c;        // b1 = a1
    float a2;
    float weight;   // 0 = skipped, 1 = full notch
} rpmNotchCoeff_t;

FAST_RAM_ZERO_INIT bool rpmFilterActive;

static FAST_RAM_ZERO_INIT rpmNotchCoeff_t coeffs[MAX_SUPPORTED_MOTORS][RPM_FILTER_MAX_HARMONICS];
static FAST_RAM_ZERO_INIT pt1Filter_t erpmFilter[MAX_SUPPORTED_MOTORS];
static FAST_RAM_ZERO_INIT float motorHz[MAX_SUPPORTED_MOTORS];
static FAST_RAM_ZERO_INIT float erpmToHz;
static FAST_RAM_ZERO_INIT float minHz;
static FAST_RAM_ZERO_INIT float maxHz;
static FAST_RAM_ZERO_INIT float notchQ;
static FAST_RAM_ZERO_INIT float omegaPerHz;
static FAST_RAM_ZERO_INIT uint8_t motorCount;
static FAST_RAM_ZERO_INIT uint8_t harmonics;
static FAST_RAM_ZERO_INIT uint8_t updatesPerLoop;
static FAST_RAM_ZERO_INIT uint8_t currentMotor;
static FAST_RAM_ZERO_INIT uint8_t currentHarmonic;

void rpmFilterInit(const rpmFilterConfig_t *config, uint32_t gyroLooptimeUs, uint32_t pidLooptimeUs) {
    rpmFilterActive = false;
    memset(coeffs, 0, sizeof(coeffs));
    memset(motorHz, 0, sizeof(motorHz));
    currentMotor = 0;
    currentHarmonic = 0;
    motorCount = MIN(getMotorCount(), MAX_SUPPORTED_MOTORS);
    harmonics = MIN(config->gyro_rpm_notch_harmonics, RPM_FILTER_MAX_HARMONICS);
#ifdef USE_DSHOT_TELEMETRY
    if (!useDshotTelemetry || harmonics == 0 || motorCount == 0 || gyroLooptimeUs == 0 || pidLooptimeUs == 0) {
        return;
    }
#else
    return;
#endif
    minHz = config->gyro_rpm_notch_min;
    // stay clear of Nyquist, where a notch would distort the whole band
    maxHz = 0.48f * 1e6f / gyroLooptimeUs;
    notchQ = MAX(config->gyro_rpm_notch_q, 1) / 100.0f;
    omegaPerHz = 2.0f * M_PIf * gyroLooptimeUs * 1e-6f;
    erpmToHz = ERPM_PER_LSB / SECONDS_PER_MINUTE / (MAX(motorConfig()->motorPoleCount, 2) / 2.0f);
    const float pidDt = pidLooptimeUs * 1e-6f;
    for (int i = 0; i < motorCount; i++) {
        pt1FilterInit(&erpmFilter[i], pt1FilterGain(config->rpm_notch_lpf, pidDt));
    }
    const float loopsPerRefresh = MIN_UPDATE_T / pidDt;
    const float notchCount = motorCount * harmonics;
    updatesPerLoop = constrain(lrintf(ceilf(notchCount / MAX(loopsPerRefresh, 1.0f))), 1, motorCount * harmonics);
    rpmFilterActive = true;
}

FAST_CODE_NOINLINE void rpmFilterUpdate(void) {
    if (!rpmFilterActive) {
        return;
    }
    for (int i = 0; i < motorCount; i++) {
        motorHz[i] = erpmToHz * pt1FilterApply(&erpmFilter[i], getDshotTelemetry(i));
        if (i < 4) {
            DEBUG_SET(DEBUG_RPM_FILTER, i, lrintf(motorHz[i]));
        }
    }
    for (int n = 0; n < updatesPerLoop; n++) {
        rpmNotchCoeff_t *const coeff = &coeffs[currentMotor][currentHarmonic];
        const float frequency = (currentHarmonic + 1) * motorHz[currentMotor];
        float weight;
        if (frequency <= minHz || frequency >= maxHz) {
            weight = 0.0f;
        } else {
            weight = MIN((frequency - minHz) / RPM_FILTER_FADE_HZ, 1.0f);
            weight = MIN((maxHz - frequency) / RPM_FILTER_FADE_HZ, weight);
        }
        if (weight > 0.0f) {
            float sn, cs;
            sincosf_approx(omegaPerHz * frequency, &sn, &cs);
            const float alpha = sn / (2.0f * notchQ);
            const float a0Inv = 1.0f / (1.0f + alpha);
            coeff->b = a0Inv;
            coeff->c = -2.0f * cs * a0Inv;
            coeff->a2 = (1.0f - alpha) * a0Inv;
        }
        coeff->weight = weight;
        if (++currentHarmonic >= harmonics) {
            currentHarmonic = 0;
            if (++currentMotor >= motorCount) {
                currentMotor = 0;
            }
        }
    }
}

FAST_CODE float rpmFilterApply(rpmFilterBank_t *bank, int axis, float value) {
    for (int motor = 0; motor < motorCount; motor++) {
        for (int h = 0; h < harmonics; h++) {
            const rpmNotchCoeff_t *const coeff = &coeffs[motor][h];
            if (coeff->weight <= 0.0f) {
                continue;
            }
            rpmNotchState_t *const st = &bank->notch[axis][motor][h];
            const float result = coeff->b * (value + st->x2) + coeff->c * (st->x1 - st->y1) - coeff->a2 * st->y2;
            st->x2 = st->x1;
            st->x1 = value;
            st->y2 = st->y1;
            st->y1 = result;
            value += coeff->weight * (result - value);
        }
    }
    return value;
}

#endif // USE_RPM_FILTER
