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

// MSP DisplayPort grid: 30x13 for analog-sized goggles, the HD canvas (53x20 by default, DJI O3/O4)
// when vcd_video_system = HD, and strings as long as an HD row.

#include <stdint.h>
#include <string.h>

extern "C" {

#include "platform.h"
#include "drivers/display.h"
#include "interface/msp_protocol.h"
#include "io/displayport_msp.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/vcd.h"
#include "interface/msp.h"

PG_REGISTER(vcdProfile_t, vcdProfile, PG_VCD_CONFIG, 0);

uint8_t cliMode;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

uint8_t lastCmd;
uint8_t lastBuf[256];
int lastLen;

displayPort_t *initWith(uint8_t videoSystem, uint8_t cols, uint8_t rows) {
    pgResetAll();
    vcdProfileMutable()->video_system = videoSystem;
    osdCanvasConfigMutable()->canvasCols = cols;
    osdCanvasConfigMutable()->canvasRows = rows;
    return displayPortMspInit();
}

} // namespace

TEST(DisplayPortMspCanvasTest, DefaultsAreDjiO3Grid) {
    pgResetAll();
    EXPECT_EQ(OSD_DISPLAYPORT_DEVICE_AUTO, osdCanvasConfig()->displayPortDevice);
    EXPECT_EQ(53, osdCanvasConfig()->canvasCols);
    EXPECT_EQ(20, osdCanvasConfig()->canvasRows);
}

TEST(DisplayPortMspCanvasTest, AnalogSizedWithoutHd) {
    displayPort_t *dp = initWith(VIDEO_SYSTEM_AUTO, 53, 20);
    EXPECT_EQ(30, dp->cols);
    EXPECT_EQ(13, dp->rows);
}

TEST(DisplayPortMspCanvasTest, PalGivesSixteenRows) {
    // SD goggles draw 30x16 in PAL (DJI V1/V2 with msp-osd); 13 rows would drop the three bottom rows
    displayPort_t *dp = initWith(VIDEO_SYSTEM_PAL, 53, 20);
    EXPECT_EQ(30, dp->cols);
    EXPECT_EQ(16, dp->rows);
    dp = initWith(VIDEO_SYSTEM_NTSC, 53, 20);
    EXPECT_EQ(30, dp->cols);
    EXPECT_EQ(13, dp->rows);
}

TEST(DisplayPortMspCanvasTest, HdUsesCanvas) {
    displayPort_t *dp = initWith(VIDEO_SYSTEM_HD, 53, 20);
    EXPECT_EQ(53, dp->cols);
    EXPECT_EQ(20, dp->rows);
    dp = initWith(VIDEO_SYSTEM_HD, 50, 18);
    EXPECT_EQ(50, dp->cols);
    EXPECT_EQ(18, dp->rows);
}

TEST(DisplayPortMspCanvasTest, HdCanvasIsClampedToPositionEncoding) {
    // OSD_POS holds X 0..63 and Y 0..31; a canvas beyond would put elements out of reach
    displayPort_t *dp = initWith(VIDEO_SYSTEM_HD, 200, 200);
    EXPECT_EQ(63, dp->cols);
    EXPECT_EQ(31, dp->rows);
    dp = initWith(VIDEO_SYSTEM_HD, 0, 0);
    EXPECT_EQ(30, dp->cols);
    EXPECT_EQ(13, dp->rows);
}

TEST(DisplayPortMspCanvasTest, FullHdRowIsSentInOneString) {
    displayPort_t *dp = initWith(VIDEO_SYSTEM_HD, 53, 20);
    char row[54];
    memset(row, 'A', 53);
    row[53] = 0;
    displayWrite(dp, 0, 19, row);
    EXPECT_EQ(MSP_DISPLAYPORT, lastCmd);
    EXPECT_EQ(3, lastBuf[0]);      // write string
    EXPECT_EQ(19, lastBuf[1]);     // row
    EXPECT_EQ(0, lastBuf[2]);      // column
    EXPECT_EQ(4 + 53, lastLen);    // whole row, not cut at 30
    EXPECT_EQ('A', lastBuf[4 + 52]);
}

// STUBS
extern "C" {

int mspSerialPush(uint8_t cmd, uint8_t *data, int datalen, mspDirection_e) {
    lastCmd = cmd;
    lastLen = datalen;
    memcpy(lastBuf, data, datalen < (int)sizeof(lastBuf) ? datalen : (int)sizeof(lastBuf));
    return datalen;
}
uint32_t mspSerialTxBytesFree(void) { return 1000; }

}
