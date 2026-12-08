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

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/axis.h"
#include "drivers/pwm_output_counts.h"
#include "pg/pg.h"

#define RPM_FILTER_MAX_HARMONICS 3

typedef struct rpmFilterConfig_s {
    uint8_t  gyro_rpm_notch_harmonics;  // notches per motor (1 = fundamental only); 0 turns the filter off
    uint8_t  gyro_rpm_notch_min;        // Hz: a notch below this frequency is skipped
    uint16_t gyro_rpm_notch_q;          // notch Q * 100
    uint16_t rpm_notch_lpf;             // Hz: lowpass on the eRPM reported by each motor
} rpmFilterConfig_t;

PG_DECLARE(rpmFilterConfig_t, rpmFilterConfig);

// Delay line of one notch on one axis
typedef struct rpmNotchState_s {
    float x1, x2, y1, y2;
} rpmNotchState_t;

// Notch states of one gyro sensor; the coefficients are shared by all sensors and axes
typedef struct rpmFilterBank_s {
    rpmNotchState_t notch[XYZ_AXIS_COUNT][MAX_SUPPORTED_MOTORS][RPM_FILTER_MAX_HARMONICS];
} rpmFilterBank_t;

// Call after motorDevInit() and pidInit(): the filter only turns on when bidirectional DShot runs.
void rpmFilterInit(const rpmFilterConfig_t *config, uint32_t gyroLooptimeUs, uint32_t pidLooptimeUs);
// Once per PID loop: follows the motor eRPM and moves a few notches.
void rpmFilterUpdate(void);
float rpmFilterApply(rpmFilterBank_t *bank, int axis, float value);

extern bool rpmFilterActive;

static inline bool isRpmFilterEnabled(void) {
    return rpmFilterActive;
}
