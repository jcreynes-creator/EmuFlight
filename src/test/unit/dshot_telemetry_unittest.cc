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

// Bidirectional DShot: the frame the FC sends (inverted checksum) and the decoding of the ESC
// answer. The answers are built here from the protocol description, independently of the decoder:
//   16-bit word = eee mmmmmmmmm cccc, period_us = m << e, checksum = ~(w ^ w>>4 ^ w>>8) & 0xf
//   each nibble -> 5-bit GCR symbol, 20 GCR bits; on the wire a '1' is a level change,
//   preceded by the start edge, and one GCR bit lasts 16 timer ticks (5/4 of a 20-tick DShot bit).

#include <stdint.h>
#include <string.h>
#include <vector>

extern "C" {

#include "platform.h"
#include "drivers/io.h"
#include "drivers/pwm_output.h"
#include "drivers/timer.h"

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

constexpr int MOTORS = 4;
timerHardware_t fakeTimerHardware[MOTORS + 1];
motorDmaOutput_t fakeMotors[MOTORS];
int startUpdateCalls;

const uint8_t gcrSymbol[16] = {
    0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
    0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F
};

uint16_t telemetryWord(uint16_t value12) {
    const uint16_t csum = (~(value12 ^ (value12 >> 4) ^ (value12 >> 8))) & 0xf;
    return (value12 << 4) | csum;
}

// period in microseconds -> 12-bit eee mmmmmmmmm with the smallest exponent
uint16_t encodePeriod(uint32_t periodUs) {
    uint16_t exponent = 0;
    while (periodUs > 0x1ff) {
        periodUs >>= 1;
        exponent++;
    }
    return (exponent << 9) | periodUs;
}

// edge timestamps of one answer; jitter[k] is added to edge k
std::vector<uint32_t> edgesForWord(uint16_t word, const std::vector<int> &jitter = {}) {
    uint32_t gcr = 0;
    for (int shift = 12; shift >= 0; shift -= 4) {
        gcr = (gcr << 5) | gcrSymbol[(word >> shift) & 0xf];
    }
    const uint32_t line = (1u << 20) | gcr; // start edge + 20 GCR bits
    std::vector<uint32_t> edges;
    const uint32_t t0 = 1000;
    for (int bit = 20; bit >= 0; bit--) {
        if (line & (1u << bit)) {
            const size_t k = edges.size();
            const int j = k < jitter.size() ? jitter[k] : 0;
            edges.push_back(t0 + (20 - bit) * 16 + j);
        }
    }
    return edges;
}

uint32_t decode(const std::vector<uint32_t> &edges) {
    return decodeDshotTelemetryPacket(edges.data(), edges.size());
}

void initMotors(motorPwmProtocolTypes_e protocol, bool bidir) {
    motorDevConfig_t config = {};
    config.motorPwmProtocol = protocol;
    for (int i = 0; i < MOTORS; i++) {
        config.ioTags[i] = IO_TAG(PA0) + i;
        config.motorOutputReordering[i] = i;
    }
    pwmSetDshotTelemetry(bidir);
    motorDevInit(&config, 0, MOTORS);
}

uint16_t packetFor(uint16_t value) {
    motorDmaOutput_t motor = {};
    motor.value = value;
    return prepareDshotPacket(&motor);
}

} // namespace

TEST(DshotTelemetryDecodeTest, DecodesPeriodToErpm) {
    // 1000 us per electrical revolution = 60000 eRPM = 600 in eRPM/100
    EXPECT_EQ(600u, decode(edgesForWord(telemetryWord(encodePeriod(1000)))));
    // 100 us = 600000 eRPM
    EXPECT_EQ(6000u, decode(edgesForWord(telemetryWord(encodePeriod(100)))));
    // 3000 us needs an exponent (3000 > 511): 3000 >> 3 = 375, 375 << 3 = 3000
    EXPECT_EQ(200u, decode(edgesForWord(telemetryWord(encodePeriod(3000)))));
    // 1 us: rounding of 600000 / 1
    EXPECT_EQ(600000u, decode(edgesForWord(telemetryWord(encodePeriod(1)))));
}

TEST(DshotTelemetryDecodeTest, StoppedMotorIsZero) {
    EXPECT_EQ(0u, decode(edgesForWord(telemetryWord(0x0fff))));
}

TEST(DshotTelemetryDecodeTest, ToleratesEdgeJitter) {
    const uint16_t word = telemetryWord(encodePeriod(1000));
    const size_t edges = edgesForWord(word).size();
    std::vector<int> jitter;
    for (size_t k = 0; k < edges; k++) {
        jitter.push_back((k % 2) ? 3 : -3);
    }
    EXPECT_EQ(600u, decode(edgesForWord(word, jitter)));
}

TEST(DshotTelemetryDecodeTest, RejectsBadChecksum) {
    const uint16_t word = telemetryWord(encodePeriod(1000)) ^ 0x1; // flip a checksum bit
    EXPECT_EQ(0xffffu, decode(edgesForWord(word)));
}

TEST(DshotTelemetryDecodeTest, RejectsZeroPeriod) {
    // mantissa 0 with a valid checksum would be a division by zero
    EXPECT_EQ(0xffffu, decode(edgesForWord(telemetryWord(0x0000))));
}

TEST(DshotTelemetryDecodeTest, RejectsGlitchAndGapWithoutUndefinedShift) {
    std::vector<uint32_t> edges = edgesForWord(telemetryWord(encodePeriod(1000)));
    // an extra edge 2 ticks after the first one: shorter than half a GCR bit
    std::vector<uint32_t> glitch = edges;
    glitch.insert(glitch.begin() + 1, glitch[0] + 2);
    EXPECT_EQ(0xffffu, decode(glitch));
    // a gap of 40 GCR bits between two edges
    std::vector<uint32_t> gap = { 0, 40 * 16, 41 * 16, 42 * 16, 43 * 16, 44 * 16, 45 * 16, 46 * 16 };
    EXPECT_EQ(0xffffu, decode(gap));
}

TEST(DshotTelemetryDecodeTest, RejectsTruncatedFrame) {
    std::vector<uint32_t> edges = edgesForWord(telemetryWord(encodePeriod(1000)));
    // stretch the time base: the bits no longer add up to 21
    for (auto &edge : edges) {
        edge *= 2;
    }
    EXPECT_EQ(0xffffu, decode(edges));
}

TEST(DshotTelemetryPacketTest, ChecksumInvertedOnlyWithBidirectionalDshot) {
    // throttle 1046 = 0x416, no telemetry request: 12-bit data 0x82C, checksum 0x8 ^ 0x2 ^ 0xC = 0x6
    initMotors(PWM_TYPE_DSHOT600, false);
    EXPECT_FALSE(useDshotTelemetry);
    EXPECT_EQ(0x82C6, packetFor(1046));

    initMotors(PWM_TYPE_DSHOT600, true);
    EXPECT_TRUE(useDshotTelemetry);
    EXPECT_EQ(0x82C9, packetFor(1046));

    // unsupported rate: dshot_bidir is ignored, the ESC must get a normal frame
    initMotors(PWM_TYPE_DSHOT1200, true);
    EXPECT_FALSE(useDshotTelemetry);
    EXPECT_EQ(0x82C6, packetFor(1046));

    initMotors(PWM_TYPE_PROSHOT1000, true);
    EXPECT_FALSE(useDshotTelemetry);
}

TEST(DshotTelemetryPacketTest, TelemetryActiveNeedsEveryMotor) {
    initMotors(PWM_TYPE_DSHOT300, true);
    memset(&dshotTelemetryState, 0, sizeof(dshotTelemetryState));
    EXPECT_FALSE(isDshotTelemetryActive(MOTORS));
    for (int i = 0; i < MOTORS - 1; i++) {
        dshotTelemetryState.motorState[i].telemetryActive = true;
    }
    EXPECT_FALSE(isDshotTelemetryActive(MOTORS));
    dshotTelemetryState.motorState[MOTORS - 1].telemetryActive = true;
    EXPECT_TRUE(isDshotTelemetryActive(MOTORS));
    EXPECT_FALSE(isDshotTelemetryActive(0));

    // bidirectional DShot off: stale states must not count as active
    initMotors(PWM_TYPE_DSHOT300, false);
    EXPECT_FALSE(isDshotTelemetryActive(MOTORS));
}

// STUBS
extern "C" {

const timerHardware_t *timerAllocate(ioTag_t, resourceOwner_e, uint8_t resourceIndex) {
    return &fakeTimerHardware[resourceIndex];
}
bool pwmDshotMotorHardwareConfig(const timerHardware_t *, uint8_t, uint8_t, motorPwmProtocolTypes_e, uint8_t) { return true; }
bool pwmStartDshotMotorUpdate(uint8_t) { startUpdateCalls++; return true; }
IO_t IOGetByTag(ioTag_t) { return nullptr; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
void IOConfigGPIOAF(IO_t, ioConfig_t, uint8_t) {}
void pwmWriteDshotInt(uint8_t, uint16_t) {}
void pwmCompleteDshotMotorUpdate(uint8_t) {}
uint32_t timerClock(TIM_TypeDef *) { return 0; }
uint32_t micros(void) { return 0; }
void delayMicroseconds(uint32_t) {}
void TIM_OCStructInit(TIM_OCInitTypeDef *) {}
void configTimeBase(TIM_TypeDef *, uint16_t, uint32_t) {}
volatile timCCR_t *timerChCCR(const timerHardware_t *) { static timCCR_t ccr; return &ccr; }
void timerOCInit(TIM_TypeDef *, uint8_t, TIM_OCInitTypeDef *) {}
void timerOCPreloadConfig(TIM_TypeDef *, uint8_t, uint16_t) {}
void timerForceOverflow(TIM_TypeDef *) {}
motorDmaOutput_t *getMotorDmaOutput(uint8_t index) { return &fakeMotors[index]; }
void IOConfigGPIO(IO_t, ioConfig_t) {}
void TIM_Cmd(TIM_TypeDef *, FunctionalState) {}
void TIM_CtrlPWMOutputs(TIM_TypeDef *, FunctionalState) {}

}
