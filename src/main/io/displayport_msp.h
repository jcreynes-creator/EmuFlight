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

#include "pg/pg.h"
#include "drivers/display.h"

PG_DECLARE(displayPortProfile_t, displayPortProfileMsp);

// Which device draws the OSD when several are present
typedef enum {
    OSD_DISPLAYPORT_DEVICE_AUTO = 0,    // first found: BeeSign, HDZero, MAX7456, then MSP DisplayPort
    OSD_DISPLAYPORT_DEVICE_MAX7456,
    OSD_DISPLAYPORT_DEVICE_MSP,         // digital goggles over MSP DisplayPort (DJI O3/O4, Walksnail, ...)
} osdDisplayPortDevice_e;

// Default HD grid, the DJI O3/O4 canvas, used unless the goggles announce another one
#define OSD_HD_COLS 53
#define OSD_HD_ROWS 20
// limits of the OSD element position encoding (OSD_POS: 6-bit X, 5-bit Y)
#define OSD_CANVAS_COLS_MIN 30
#define OSD_CANVAS_COLS_MAX 63
#define OSD_CANVAS_ROWS_MIN 13
#define OSD_CANVAS_ROWS_MAX 31

typedef struct osdCanvasConfig_s {
    uint8_t displayPortDevice;  // osdDisplayPortDevice_e
    uint8_t canvasCols;         // MSP DisplayPort grid when vcd_video_system = HD
    uint8_t canvasRows;
} osdCanvasConfig_t;

PG_DECLARE(osdCanvasConfig_t, osdCanvasConfig);

struct displayPort_s;
struct displayPort_s *displayPortMspInit(void);
