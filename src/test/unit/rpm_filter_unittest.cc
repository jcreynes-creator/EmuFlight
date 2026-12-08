/*
 * This file is part of EmuFlight.
 *
 * EmuFlight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * EmuFlight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with EmuFlight.  If not, see <http://www.gnu.org/licenses/>.
 */

// RPM notch filter: a gyro tone at a motor's rotation frequency is removed, other frequencies pass,
// and notches outside [gyro_rpm_notch_min, Nyquist margin] cost nothing and change nothing.

#include <math.h>
#include <stdint.h>
#include <string.h>

extern "C" {

#include "platform.h"
#include "build/debug.h"
#include "drivers/pwm_output.h"
#include "flight/mixer.h"
#include "flight/rpm_filter.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"

PG_REGISTER(motorConfig_t, motorConfig, PG_MOTOR_CONFIG, 0);

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
bool useDshotTelemetry;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

constexpr int MOTORS = 4;
constexpr uint32_t LOOPTIME_US = 125; // 8 kHz gyro and PID loop
constexpr float SAMPLE_HZ = 1e6f / LOOPTIME_US;
constexpr int POLES = 14;
uint16_t telemetry[MOTORS]; // eRPM / 100

// eRPM / 100 that makes a motor spin at the given mechanical frequency
uint16_t telemetryForHz(float hz) {
    return lrintf(hz * 60.0f * (POLES / 2.0f) / 100.0f);
}

rpmFilterConfig_t config(uint8_t harmonics) {
    rpmFilterConfig_t c = {};
    c.gyro_rpm_notch_harmonics = harmonics;
    c.gyro_rpm_notch_min = 100;
    c.gyro_rpm_notch_q = 500;
    c.rpm_notch_lpf = 150;
    return c;
}

void setup(uint8_t harmonics, float motorHz, bool bidir = true) {
    motorConfigMutable()->motorPoleCount = POLES;
    useDshotTelemetry = bidir;
    for (int i = 0; i < MOTORS; i++) {
        telemetry[i] = telemetryForHz(motorHz);
    }
    const rpmFilterConfig_t c = config(harmonics);
    rpmFilterInit(&c, LOOPTIME_US, LOOPTIME_US);
    // let the eRPM lowpass settle and every notch be computed
    for (int i = 0; i < 4000; i++) {
        rpmFilterUpdate();
    }
}

// peak output for a unit sine, measured after the notch transient
float peakThroughFilter(float toneHz) {
    rpmFilterBank_t bank;
    memset(&bank, 0, sizeof(bank));
    float peak = 0.0f;
    const int samples = 8000;
    for (int n = 0; n < samples; n++) {
        const float in = sinf(2.0f * (float)M_PI * toneHz * n / SAMPLE_HZ);
        const float out = rpmFilterApply(&bank, 0, in);
        if (n > samples / 2) {
            peak = fmaxf(peak, fabsf(out));
        }
    }
    return peak;
}

} // namespace

TEST(RpmFilterTest, RemovesToneAtMotorFrequency) {
    setup(1, 250.0f);
    ASSERT_TRUE(isRpmFilterEnabled());
    EXPECT_LT(peakThroughFilter(250.0f), 0.05f);
}

TEST(RpmFilterTest, PassesOtherFrequencies) {
    setup(1, 250.0f);
    EXPECT_GT(peakThroughFilter(40.0f), 0.95f);
    EXPECT_GT(peakThroughFilter(700.0f), 0.9f);
}

TEST(RpmFilterTest, HarmonicsAreFiltered) {
    setup(3, 250.0f);
    EXPECT_LT(peakThroughFilter(500.0f), 0.05f);
    EXPECT_LT(peakThroughFilter(750.0f), 0.05f);
    setup(1, 250.0f);
    EXPECT_GT(peakThroughFilter(500.0f), 0.9f);
}

TEST(RpmFilterTest, NotchBelowMinimumIsSkipped) {
    // 80 Hz < gyro_rpm_notch_min (100 Hz): the signal must come out bit-identical
    setup(1, 80.0f);
    ASSERT_TRUE(isRpmFilterEnabled());
    rpmFilterBank_t bank;
    memset(&bank, 0, sizeof(bank));
    for (int n = 0; n < 200; n++) {
        const float in = sinf(n * 0.1f);
        EXPECT_EQ(in, rpmFilterApply(&bank, 1, in));
    }
}

TEST(RpmFilterTest, NotchNearNyquistIsSkipped) {
    // 3900 Hz is above 0.48 * 8000 = 3840 Hz
    setup(1, 3900.0f);
    rpmFilterBank_t bank;
    memset(&bank, 0, sizeof(bank));
    for (int n = 0; n < 200; n++) {
        const float in = sinf(n * 0.3f);
        EXPECT_EQ(in, rpmFilterApply(&bank, 2, in));
    }
}

TEST(RpmFilterTest, OffWithoutBidirectionalDshotOrHarmonics) {
    setup(3, 250.0f, false);
    EXPECT_FALSE(isRpmFilterEnabled());
    setup(0, 250.0f, true);
    EXPECT_FALSE(isRpmFilterEnabled());
}

// STUBS
extern "C" {

uint8_t getMotorCount(void) { return MOTORS; }
uint16_t getDshotTelemetry(uint8_t index) { return telemetry[index]; }

}
