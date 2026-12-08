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

// Stick feedforward ported from Betaflight 4.5 (fc_rc.c calculateFeedforward).
// Expected values follow Betaflight's formulas: setpoint speed = delta setpoint * rx rate,
// duplicates hold then zero the speed, jitter reduction and max rate limit attenuate.

#include <math.h>
#include <stdint.h>
#include <string.h>

extern "C" {

#include "platform.h"
#include "build/debug.h"
#include "common/axis.h"
#include "fc/fc_rc.h"
#include "flight/pid.h"

extern float maxRcRate[XYZ_AXIS_COUNT];
extern float feedforwardRaw[XYZ_AXIS_COUNT];
void calculateFeedforward(int axis, float setpoint, float rcCommandValue, float rcDeflectionAbsRaw, float rxIntervalUs);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

constexpr float RX_INTERVAL_US = 4000.0f; // 250 Hz link
constexpr float RX_RATE = 1e6f / RX_INTERVAL_US;

pidProfileExtra_t plainProfile() {
    pidProfileExtra_t e = {};
    e.feedforward_smooth_factor = 0;      // no smoothing: speed is the raw delta * rx rate
    e.feedforward_jitter_factor = 0;
    e.feedforward_boost = 0;
    e.feedforward_max_rate_limit = 0;
    e.feedforward_averaging = FEEDFORWARD_AVERAGING_OFF;
    return e;
}

// one rx frame on roll with the given rcCommand and setpoint (deg/s)
float frame(float rcCommand, float setpoint) {
    calculateFeedforward(FD_ROLL, setpoint, rcCommand, fabsf(rcCommand) / 500.0f, RX_INTERVAL_US);
    return feedforwardRaw[FD_ROLL];
}

void reset(const pidProfileExtra_t &e) {
    feedforwardInit(&e, true);
    maxRcRate[FD_ROLL] = 670.0f;
    // settle the static history of the previous test at zero
    for (int i = 0; i < 4; i++) {
        frame(0.0f, 0.0f);
    }
}

TEST(FeedforwardTest, SpeedIsSetpointDeltaTimesRxRate) {
    reset(plainProfile());
    frame(10.0f, 20.0f);
    EXPECT_FLOAT_EQ(20.0f * RX_RATE, frame(20.0f, 40.0f));
    EXPECT_FLOAT_EQ(-10.0f * RX_RATE, frame(15.0f, 30.0f));
}

TEST(FeedforwardTest, FirstDuplicateHoldsSpeedSecondZeroes) {
    reset(plainProfile());
    // first move after the duplicates of reset(): spread over two intervals
    EXPECT_FLOAT_EQ(20.0f * RX_RATE / 2.0f, frame(10.0f, 20.0f));
    const float moving = frame(20.0f, 40.0f);
    EXPECT_FLOAT_EQ(20.0f * RX_RATE, moving);
    // same rcCommand again: Betaflight keeps the previous speed plus the last acceleration
    // (stored before boost, so present even with feedforward_boost = 0)
    const float acceleration = (moving - 20.0f * RX_RATE / 2.0f) * RX_RATE * 0.01f;
    EXPECT_FLOAT_EQ(moving + acceleration, frame(20.0f, 40.0f));
    EXPECT_FLOAT_EQ(0.0f, frame(20.0f, 40.0f));
}

TEST(FeedforwardTest, MovementAfterDuplicateUsesBothIntervals) {
    reset(plainProfile());
    frame(10.0f, 20.0f);
    frame(10.0f, 20.0f); // duplicate
    // a move after a dropped/duplicate frame spreads over two intervals
    EXPECT_FLOAT_EQ(20.0f * RX_RATE / 2.0f, frame(20.0f, 40.0f));
}

TEST(FeedforwardTest, JitterReductionAttenuatesSmallSteps) {
    pidProfileExtra_t e = plainProfile();
    e.feedforward_jitter_factor = 7;
    reset(e);
    frame(2.0f, 4.0f);
    // delta 2 and previous delta 2: attenuator = 1 - (1 - (2 + 2) / (2 * 7))^2, applied once
    // to the speed (Betaflight applies it to the acceleration too, which is 0 here)
    const float a = 1.0f - (4.0f / 14.0f);
    const float expected = 4.0f * RX_RATE * (1.0f - a * a);
    EXPECT_NEAR(expected, frame(4.0f, 8.0f), 1e-2f);
    // large steps pass unattenuated
    EXPECT_FLOAT_EQ(100.0f * RX_RATE, frame(54.0f, 108.0f));
}

TEST(FeedforwardTest, MaxRateLimitClampsNearFullRate) {
    pidProfileExtra_t e = plainProfile();
    e.feedforward_max_rate_limit = 90;
    reset(e);
    frame(490.0f, 660.0f);
    // close to maxRcRate the feedforward towards the limit is clamped to (670 - 668) * 90
    EXPECT_FLOAT_EQ(2.0f * 90.0f, frame(495.0f, 668.0f));
    // moving away from the limit is not clamped
    EXPECT_FLOAT_EQ(-100.0f * RX_RATE, frame(400.0f, 568.0f));
}

TEST(FeedforwardTest, TransitionFadesInNearCentre) {
    pidProfileExtra_t e = plainProfile();
    e.feedforward_transition = 50;
    reset(e);
    frame(50.0f, 10.0f);
    // deflection 0.2 under a 0.5 transition: feedforward * 0.2 / 0.5
    EXPECT_FLOAT_EQ(10.0f * RX_RATE * 0.4f, frame(100.0f, 20.0f));
}

TEST(FeedforwardTest, AveragingTwoPoints) {
    pidProfileExtra_t e = plainProfile();
    e.feedforward_averaging = FEEDFORWARD_AVERAGING_2_POINT;
    reset(e);
    frame(10.0f, 10.0f);
    const float first = frame(20.0f, 20.0f);   // average of speed 10*rate and the previous one
    const float second = frame(40.0f, 40.0f);  // speeds 10*rate and 20*rate
    EXPECT_FLOAT_EQ(15.0f * RX_RATE, second);
    EXPECT_LT(first, 10.0f * RX_RATE + 1e-3f);
}

TEST(FeedforwardTest, NoOutputBeforeTheSmoothingFilterIsSet) {
    reset(plainProfile());
    frame(10.0f, 20.0f);
    frame(20.0f, 40.0f);
    // the PT3 is set up by the first processRcCommand frame; before that the PID gets 0
    EXPECT_FLOAT_EQ(0.0f, feedforwardApply(FD_ROLL));
}

} // namespace

extern "C" {
// stubs for fc_rc.c
#include "fc/controlrate_profile.h"
#include "fc/rc_controls.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"
#include "rx/rx.h"
#include "sensors/acceleration.h"
#include "flight/imu.h"
#include "fc/rc_modes.h"
#include "sensors/battery.h"
#include "config/feature.h"

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
uint32_t targetPidLooptime = 125;
float rcCommand[4];
int16_t rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
controlRateConfig_t *currentControlRateProfile;
quaternion qHeadfree;
uint8_t armingFlags;
uint16_t flightModeFlags;
PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
attitudeEulerAngles_t attitude;
bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
bool failsafeIsActive(void) { return false; }
bool feature(uint32_t) { return false; }
uint16_t rxGetRefreshRate(void) { return 4000; }
const lowVoltageCutoff_t *getLowVoltageCutoff(void) { static lowVoltageCutoff_t l; return &l; }
}
