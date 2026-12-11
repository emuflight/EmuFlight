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

/*
 * Author: Dominic Clifton - Sync generation, Sync Detection, Video Overlay and first-cut of working Pixel OSD system.
 *
 * Adapted for EmuFlight: the display port API here has no canvas, layers or transactions, and the OSD
 * code draws one element per call into a persistent screen. The port therefore keeps a character
 * shadow screen and renders the whole shadow into the active frame buffer on each drawScreen.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_SPRACING_PIXEL_OSD

#include "common/utils.h"

#include "spracingpixelosd_conf.h"

#include "drivers/display.h"
#include "drivers/osd/font_max7456_12x18.h"
#include "drivers/spracingpixelosd/framebuffer.h"
#include "drivers/spracingpixelosd/spracing_pixel_osd.h"
#include "drivers/spracingpixelosd/spracing_pixel_osd_library.h"

#include "io/displayport_spracing_pixel_osd.h"
#include "io/osd.h"

#include "pg/vcd.h"

#define PIXEL_OSD_ROWS 16 // PAL, the larger of the two
#define PIXEL_OSD_COLS 30
#define PIXEL_OSD_BLANK ' '

bool pixelOSDInitialised = false;

static displayPort_t spracingPixelOSDDisplayPort;
static uint8_t *frameBuffer = NULL;
static uint8_t shadowScreen[PIXEL_OSD_ROWS][PIXEL_OSD_COLS];

extern spracingPixelOSDState_t *pixelOSDState;
static spracingPixelOSDFrameState_t frameState;

static int grab(displayPort_t *displayPort)
{
    UNUSED(displayPort);
#ifdef USE_OSD
    resumeRefreshAt = 0;
#endif
    return 0;
}

static int release(displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return 0;
}

static int clearScreen(displayPort_t *displayPort)
{
    UNUSED(displayPort);
    memset(shadowScreen, PIXEL_OSD_BLANK, sizeof(shadowScreen));
    return 0;
}

static int drawScreen(displayPort_t *displayPort)
{
    UNUSED(displayPort);

    // The library shows the buffer that was committed. Wait for its vsync callback to hand over the other buffer.
    if (spracingPixelOSDIsFrameRenderingComplete()) {
        return 0;
    }

    spracingPixelOSDBeginRendering();
    frameBuffer = spracingPixelOSDGetActiveFrameBuffer();

    // Erasing is done in hardware and completes asynchronously, see the framebuffer API.
    frameBuffer_eraseBegin(frameBuffer);
    frameBuffer_eraseWaitForComplete();

    for (int row = 0; row < PIXEL_OSD_ROWS; row++) {
        for (int col = 0; col < PIXEL_OSD_COLS; col++) {
            const uint8_t c = shadowScreen[row][col];
            if (c != PIXEL_OSD_BLANK) {
                frameBuffer_slowWriteCharacter(frameBuffer, col * FONT_MAX7456_WIDTH, row * FONT_MAX7456_HEIGHT, c);
            }
        }
    }

    spracingPixelOSDLibraryVTable->refreshFrameState(&frameState);

    spracingPixelOSDLibraryVTable->frameBufferCommit(frameBuffer);

    spracingPixelOSDEndRendering();

    return 0;
}

static int screenSize(const displayPort_t *displayPort)
{
    return displayPort->rows * displayPort->cols;
}

static int writeString(displayPort_t *displayPort, uint8_t x, uint8_t y, const char *s)
{
    UNUSED(displayPort);

    if (y >= PIXEL_OSD_ROWS) {
        return 0;
    }

    for (unsigned col = x; *s && col < PIXEL_OSD_COLS; col++, s++) {
        shadowScreen[y][col] = (uint8_t)*s;
    }

    return 0;
}

static int writeChar(displayPort_t *displayPort, uint8_t x, uint8_t y, uint8_t c)
{
    UNUSED(displayPort);

    if (x < PIXEL_OSD_COLS && y < PIXEL_OSD_ROWS) {
        shadowScreen[y][x] = c;
    }

    return 0;
}

static bool isTransferInProgress(const displayPort_t *displayPort)
{
    UNUSED(displayPort);

    // True while the committed frame waits for the vsync that hands over the other frame buffer.
    return spracingPixelOSDIsFrameRenderingComplete();
}

static bool isSynced(const displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return true;
}

static void resync(displayPort_t *displayPort)
{
    // Without a detected camera the library generates the system the VCD profile names, NTSC unless it says PAL.
    const bool pal = (pixelOSDState->flags & PIXELOSD_FLAG_PAL_DETECTED)
        || (!(pixelOSDState->flags & PIXELOSD_FLAG_NTSC_DETECTED) && vcdProfile()->video_system == VIDEO_SYSTEM_PAL);

    displayPort->rows = (pal ? SPRACING_PIXEL_OSD_PAL_VISIBLE_LINES : SPRACING_PIXEL_OSD_NTSC_VISIBLE_LINES) / FONT_MAX7456_HEIGHT;
    displayPort->cols = PIXEL_OSD_COLS;
}

static int heartbeat(displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return 0;
}

static uint32_t txBytesFree(const displayPort_t *displayPort)
{
    UNUSED(displayPort);
    return UINT32_MAX;
}

static const displayPortVTable_t spracingPixelOSDVTable = {
    .grab = grab,
    .release = release,
    .clearScreen = clearScreen,
    .drawScreen = drawScreen,
    .screenSize = screenSize,
    .writeString = writeString,
    .writeChar = writeChar,
    .isTransferInProgress = isTransferInProgress,
    .heartbeat = heartbeat,
    .resync = resync,
    .isSynced = isSynced,
    .txBytesFree = txBytesFree,
};

displayPort_t *spracingPixelOSDDisplayPortInit(const vcdProfile_t *vcdProfile)
{
    pixelOSDInitialised = spracingPixelOSDInit(vcdProfile);

    if (!pixelOSDInitialised) {
        return NULL;
    }

    memset(shadowScreen, PIXEL_OSD_BLANK, sizeof(shadowScreen));

    displayInit(&spracingPixelOSDDisplayPort, &spracingPixelOSDVTable);

    resync(&spracingPixelOSDDisplayPort);
    return &spracingPixelOSDDisplayPort;
}
#endif // USE_SPRACING_PIXEL_OSD
