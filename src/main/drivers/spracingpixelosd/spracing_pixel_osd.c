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
 * Overview:
 *
 * The SP Racing Pixel OSD is a software On-Screen Display (OSD) solution.
 *
 * Basic features:
 * - PAL/NTSC camera detection
 * - Internal video signal generation for when no-camera is connected.
 * - 4 'colors' (transparent, black, white, grey)
 * - In-memory double-buffered framebuffers.
 * - Direct control of every single pixel, i.e. not character based.  Hence `PIXEL` OSD.
 *
 * System overview:
 * - Bootloader installs OSD system library into RAM.
 * - Bootloader loads FC firmware.
 * - FC looks for OSD system library, checks descriptor (API version, etc).
 * - FC reserves hardware resources and prevents use by other parts of the system (some GPIO pins, timers, DMA channels, etc)
 * - FC provides callbacks to OSD system library during initalisation.
 * - FC continually checks state and calls OSD system functions based on OSD state (e.g. for camera sync detection, etc)
 * - FC renders into framebuffer and tells OSD system that the frame is ready.
 * - OSD system calls FC vsync callback when frame is about to be rendered.
 * - FC renders into alternate framebuffer.
 * - The FC and OSD then repeats the cycle of rendering one framebuffer while the other is being displayed.
 *
 * Hardware details (H750):
 * - Reserved timers: TIM1, TIM2, TIM15
 * - Reserved DMA streams: DMA2 Stream 6 and 7.
 * - Reserved peripherals: ADC1, DAC (Both channels), COMP2
 * - Some areas of RAM are reserved for OSD code and runtime data.
 *
 * Implementation:
 * - vtables are used for access to the library functions, standard calling convention.
 * - library descriptor (code and API version) must be checked before calling any library function.
 * - all framebuffer drawing code is implemented in the FC system.
 * - DisplayPort and Canvas API's are used for rendering.
 */

/*
 * Author: Dominic Clifton - Sync generation, Sync Detection, Video Overlay and first-cut of working Pixel OSD system.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_SPRACING_PIXEL_OSD

#include "spracingpixelosd_api.h"
#include "spracingpixelosd_framebuffer_api.h"

#include "drivers/display.h"
#include "drivers/dma.h"
#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/time.h"
#include "drivers/timer.h"
#include "drivers/spracingpixelosd/framebuffer.h"
#include "drivers/spracingpixelosd/spracing_pixel_osd_library.h"
#include "drivers/spracingpixelosd/configuration.h"
#include "pg/vcd.h"

#include "drivers/osd/font_max7456_12x18.h"

#include "spracing_pixel_osd.h"

spracingPixelOSDState_t *pixelOSDState;
volatile bool frameRenderingComplete = false;
static volatile uint8_t frameBufferIndex = 0;

#define TIM_USAGE_PIXEL 0
#define TIM_USAGE_SYNC 1

const timerHardware_t spracingPixelOSDTimerHardware[] = {
#if defined(STM32H7)
    DEF_TIM(TIM15, CH1, PE5,  0, 0, 15, 15 ), // Pixel DMA (lookup only; the pin is not claimed)
    DEF_TIM(TIM1,  CH1, PA8,  0, 0, 14, 14 ), // Sync
#else
#error MCU dependent code required
#endif
};

//
// Low-level handlers
//

FAST_CODE static void SYNC_DMA_IRQHandler(dmaChannelDescriptor_t* descriptor)
{
    UNUSED(descriptor);
    spracingPixelOSDLibraryVTable->syncDMAHandler();
}

FAST_CODE static void PIXEL_DMA_IRQHandler(dmaChannelDescriptor_t* descriptor)
{
    UNUSED(descriptor);
    spracingPixelOSDLibraryVTable->pixelDMAHandler();
}

FAST_CODE static void ADC_DMA_IRQHandler(dmaChannelDescriptor_t* descriptor)
{
    UNUSED(descriptor);
    spracingPixelOSDLibraryVTable->adcDMAHandler();
}

FAST_CODE void COMP1_IRQHandler(void)
{
    // don't call this if comparator that caused the interrupt is not the one used by the OSD system
    // if your target is using both comparators then you will have to handle this here.
    // IMPORTANT: CPU cycles count here!
    spracingPixelOSDLibraryVTable->comparatorIRQHandler();
}

//
// Framebuffer handling
//

static void onVSync(void) // ISR callback
{
    if (frameRenderingComplete) {
        if (frameBufferIndex == 0) {
            frameBufferIndex = 1;
        } else {
            frameBufferIndex = 0;
        }

        frameRenderingComplete = false;
    }
}

void spracingPixelOSDBeginRendering(void)
{
    frameRenderingComplete = false;
}

void spracingPixelOSDEndRendering(void)
{
    frameRenderingComplete = true;
}

bool spracingPixelOSDIsFrameRenderingComplete(void)
{
    return frameRenderingComplete;
}

uint8_t *spracingPixelOSDGetActiveFrameBuffer(void)
{
    uint8_t *activeFrameBuffer = frameBuffer_getBuffer(frameBufferIndex);
    return activeFrameBuffer;
}

void frameBufferInit(void)
{
    //
    // Frame
    //

    frameBuffer_eraseInit();

    uint8_t * fb0 = frameBuffer_getBuffer(0);
    uint8_t * fb1 = frameBuffer_getBuffer(1);

    frameBuffer_eraseBegin(fb0);
    frameBuffer_eraseWaitForComplete();
    frameBuffer_eraseBegin(fb1);
    frameBuffer_eraseWaitForComplete();

    //frameBuffer_createTestPattern1(fb0);
    //frameBuffer_createTestPattern1(fb1);

    //frameBuffer_createTestPattern2(fb0);

    framebuffer_drawRectangle(fb0, 0, 0, SPRACING_PIXEL_OSD_HORIZONTAL_RESOLUTION - 1, SPRACING_PIXEL_OSD_PAL_VISIBLE_LINES - 1, FRAME_PIXEL_WHITE);

    frameBuffer_slowWriteString(fb0, 50, 150, (uint8_t*)"SP RACING PIXEL OSD", 19);
}

#define CLAIMED_DMA_MAX 3
static dmaIdentifier_e claimedDma[CLAIMED_DMA_MAX];
static uint32_t claimedDmaPriority[CLAIMED_DMA_MAX];
static unsigned claimedDmaCount = 0;

static bool claimDMA(dmaIdentifier_e identifier, dmaCallbackHandlerFuncPtr callback, uint32_t priority, uintptr_t userParam)
{
    if (claimedDmaCount >= CLAIMED_DMA_MAX || !dmaAllocate(identifier, OWNER_OSD, 0)) {
        return false;
    }

    claimedDma[claimedDmaCount] = identifier;
    claimedDmaPriority[claimedDmaCount] = priority;
    claimedDmaCount++;
    dmaSetHandler(identifier, callback, priority, userParam);
    return true;
}

// Give back every stream claimed so far, so a failed init leaves the streams to other users.
static void releaseDMA(void)
{
    while (claimedDmaCount > 0) {
        dmaChannelDescriptor_t *descriptor = dmaGetDescriptorByIdentifier(claimedDma[--claimedDmaCount]);

        HAL_NVIC_DisableIRQ(descriptor->irqN);
        descriptor->irqHandlerCallback = NULL;
        descriptor->userParam = 0;
        descriptor->owner = OWNER_FREE;
        descriptor->resourceIndex = 0;
    }
}

// The library sets its own interrupt priorities while it initialises, above the flight interrupts.
// Set the host values again afterwards so video ranks below flight.
static void applyVideoInterruptPriorities(void)
{
    for (unsigned i = 0; i < claimedDmaCount; i++) {
        const dmaChannelDescriptor_t *descriptor = dmaGetDescriptorByIdentifier(claimedDma[i]);
        HAL_NVIC_SetPriority(descriptor->irqN, NVIC_PRIORITY_BASE(claimedDmaPriority[i]), NVIC_PRIORITY_SUB(claimedDmaPriority[i]));
    }

    HAL_NVIC_SetPriority(COMP_IRQn, NVIC_PRIORITY_BASE(NVIC_PRIO_VIDEO_SYNC), NVIC_PRIORITY_SUB(NVIC_PRIO_VIDEO_SYNC));
}

static bool configureDMAHandlers(void)
{
    //
    // ADC DMA
    //

    uint16_t adcDmaParam = 0;

    dmaIdentifier_e adcDmaIdentifier = DMA2_ST5_HANDLER;
    if (!claimDMA(adcDmaIdentifier, ADC_DMA_IRQHandler, NVIC_PRIO_VIDEO_ADC, adcDmaParam)) {
        return false;
    }

    //
    // Sync Detecton
    //

    HAL_NVIC_SetPriority(COMP_IRQn, NVIC_PRIORITY_BASE(NVIC_PRIO_VIDEO_SYNC), NVIC_PRIORITY_SUB(NVIC_PRIO_VIDEO_SYNC));

    //
    // Sync Generation DMA
    //

    const timerHardware_t *syncTimerHardware = &spracingPixelOSDTimerHardware[TIM_USAGE_SYNC];

#if defined(USE_DMA_SPEC)
    dmaoptValue_t syncDmaOpt = dmaGetOptionByTimer(syncTimerHardware);
    const dmaChannelSpec_t *syncDmaSpec = dmaGetChannelSpecByTimerValue(syncTimerHardware->tim, syncTimerHardware->channel, syncDmaOpt);

    if (!syncDmaSpec) {
        return false;
    }

    const dmaResource_t *syncDmaRef = syncDmaSpec->ref;
    uint32_t syncDmaChannel = syncDmaSpec->channel;
#else
    const dmaResource_t *syncDmaRef = (const dmaResource_t *)syncTimerHardware->dmaRef;
    uint32_t syncDmaChannel = syncTimerHardware->dmaChannel;
#endif

    UNUSED(syncDmaChannel);

    uint16_t syncTimerChannel = syncTimerHardware->channel;
    uint16_t syncDmaIndex = timerDmaIndex(syncTimerChannel);

    dmaIdentifier_e syncDmaIdentifier = dmaGetIdentifier(syncDmaRef);
    if (!claimDMA(syncDmaIdentifier, SYNC_DMA_IRQHandler, NVIC_PRIO_VIDEO_DMA, syncDmaIndex)) {
        return false;
    }

    //
    // Pixel Generation DMA
    //

    const timerHardware_t *pixelTimerHardware = &spracingPixelOSDTimerHardware[TIM_USAGE_PIXEL];

#if defined(USE_DMA_SPEC)
    dmaoptValue_t pixelDmaOpt = dmaGetOptionByTimer(pixelTimerHardware);
    const dmaChannelSpec_t *pixelDmaSpec = dmaGetChannelSpecByTimerValue(pixelTimerHardware->tim, pixelTimerHardware->channel, pixelDmaOpt);

    if (!pixelDmaSpec) {
        return false;
    }

    const dmaResource_t *pixelDmaRef = pixelDmaSpec->ref;
    uint32_t pixelDmaChannel = pixelDmaSpec->channel;
#else
    const dmaResource_t *pixelDmaRef = (const dmaResource_t *)pixelTimerHardware->dmaRef;
    uint32_t pixelDmaChannel = pixelTimerHardware->dmaChannel;
#endif

    UNUSED(pixelDmaChannel);

    uint16_t pixelTimerChannel = pixelTimerHardware->channel;
    uint16_t pixelDmaIndex = timerDmaIndex(pixelTimerChannel);

    dmaIdentifier_e pixelDmaIdentifier = dmaGetIdentifier(pixelDmaRef);
    if (!claimDMA(pixelDmaIdentifier, PIXEL_DMA_IRQHandler, NVIC_PRIO_VIDEO_DMA, pixelDmaIndex)) {
        return false;
    }

    return true;
}

typedef struct spracingPixelOSDIO_s {
    IO_t blackPin;
    IO_t whitePin;
    IO_t syncInPin;
    IO_t debug1Pin;
    IO_t debug2Pin;
#ifdef DEBUG_BLANKING
    IO_t blankingDebugPin;
#endif
#ifdef DEBUG_GATING
    IO_t gatingDebugPin;
#endif
    IO_t whiteSourceSelectPin;
    IO_t maskEnablePin;
} spracingPixelOSDIO_t;

static spracingPixelOSDIO_t spracingPixelOSDIO = {
    .blackPin               = IO_NONE,
    .whitePin               = IO_NONE,
    .syncInPin              = IO_NONE,
    .debug1Pin              = IO_NONE,
    .debug2Pin              = IO_NONE,
#ifdef DEBUG_BLANKING
    .blankingDebugPin       = IO_NONE,
#endif
#ifdef DEBUG_GATING
    .gatingDebugPin         = IO_NONE,
#endif
    .whiteSourceSelectPin   = IO_NONE,
    .maskEnablePin          = IO_NONE,
};

static void reserveGPIOPins(void)
{
    spracingPixelOSDIO.blackPin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_BLACK_PIN));
    spracingPixelOSDIO.maskEnablePin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_MASK_ENABLE_PIN));
    spracingPixelOSDIO.whitePin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_WHITE_PIN));
    spracingPixelOSDIO.whiteSourceSelectPin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_WHITE_SOURCE_SELECT_PIN));
    spracingPixelOSDIO.syncInPin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_SYNC_IN_PIN));
#ifdef DEBUG_BLANKING
    spracingPixelOSDIO.blankingDebugPin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_PIXEL_BLANKING_DEBUG_PIN));
#endif
#ifdef DEBUG_GATING
    spracingPixelOSDIO.gatingDebugPin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_PIXEL_GATING_DEBUG_PIN));
#endif
#ifdef SPRACING_PIXEL_OSD_PIXEL_DEBUG_1_PIN
    spracingPixelOSDIO.debug1Pin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_PIXEL_DEBUG_1_PIN));
#endif
#ifdef SPRACING_PIXEL_OSD_PIXEL_DEBUG_2_PIN
    spracingPixelOSDIO.debug2Pin = IOGetByTag(IO_TAG(SPRACING_PIXEL_OSD_PIXEL_DEBUG_2_PIN));
#endif

    IOInit(spracingPixelOSDIO.blackPin, OWNER_OSD, 0);
    IOInit(spracingPixelOSDIO.maskEnablePin, OWNER_OSD, 0);
    IOInit(spracingPixelOSDIO.whitePin, OWNER_OSD, 0);
    IOInit(spracingPixelOSDIO.whiteSourceSelectPin, OWNER_OSD, 0);
    IOInit(spracingPixelOSDIO.syncInPin, OWNER_OSD, 0);

#ifdef DEBUG_BLANKING
    IOInit(spracingPixelOSDIO.blankingDebugPin, OWNER_OSD, 0);
#endif
#ifdef DEBUG_GATING
    IOInit(spracingPixelOSDIO.gatingDebugPin, OWNER_OSD, 0);
#endif

#ifdef SPRACING_PIXEL_OSD_PIXEL_DEBUG_1_PIN
    IOInit(spracingPixelOSDIO.debug1Pin, OWNER_OSD, 0);
#endif
#ifdef SPRACING_PIXEL_OSD_PIXEL_DEBUG_2_PIN
    IOInit(spracingPixelOSDIO.debug2Pin, OWNER_OSD, 0);
#endif
}

void spracingPixelOSDIOInit(void)
{
    reserveGPIOPins(); // *always* reserve GPIO pins to prevent the firmware re-using them, see unusedPinsInit().
}

bool spracingPixelOSDInit(const vcdProfile_t *vcdProfile)
{
    static const spracingPixelOSDHostAPI_t pixelOSDHostAPI = {
        .micros = micros,
        .onVSync = onVSync,
    };

    if (!spracingPixelOSDIsLibraryAvailable()) {
        return false;
    }

    if (!configureDMAHandlers()) {
        releaseDMA();
        return false;
    }

    frameBufferInit();

    spracingPixelOSDDefaultConfig_t defaultConfig = {
        .flags = (vcdProfile->video_system == VIDEO_SYSTEM_PAL ? PIXELOSD_CF_VIDEO_SYSTEM_PAL : PIXELOSD_CF_VIDEO_SYSTEM_NTSC),
    };

    spracingPixelOSDLibraryVTable->init(&pixelOSDHostAPI, &defaultConfig);
    applyVideoInterruptPriorities();
    pixelOSDState = spracingPixelOSDLibraryVTable->getState();
    if ((pixelOSDState->flags & PIXELOSD_FLAG_INITIALISED) == 0) {
        releaseDMA();
        return false;
    }

    return true;
}

#endif // USE_SPRACING_PIXEL_OSD
