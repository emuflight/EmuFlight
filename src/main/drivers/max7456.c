/*
 * This file is part of EmuFlight. It is derived from Cleanflight and Betaflight.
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
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_MAX7456

#include "build/atomic.h"
#include "build/debug.h"

#include "pg/max7456.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/vcd.h"

#include "drivers/bus_spi.h"
#include "drivers/dma.h"
#include "drivers/io.h"
#include "drivers/light_led.h"
#include "drivers/max7456.h"
#include "drivers/max7456_symbols.h"
#include "drivers/nvic.h"
#include "drivers/time.h"


// DEBUG_MAX7456_SIGNAL
#define DEBUG_MAX7456_SIGNAL_MODEREG       0
#define DEBUG_MAX7456_SIGNAL_SENSE         1
#define DEBUG_MAX7456_SIGNAL_REINIT        2
#define DEBUG_MAX7456_SIGNAL_ROWS          3

// DEBUG_MAX7456_SPICLOCK
#define DEBUG_MAX7456_SPICLOCK_OVERCLOCK   0
#define DEBUG_MAX7456_SPICLOCK_DEVTYPE     1
#define DEBUG_MAX7456_SPICLOCK_DIVISOR     2
#define DEBUG_MAX7456_SPICLOCK_OSDM        3

// VM0 bits
#define VIDEO_BUFFER_DISABLE        0x01
#define MAX7456_RESET               0x02
#define VERTICAL_SYNC_NEXT_VSYNC    0x04
#define OSD_ENABLE                  0x08

#define SYNC_MODE_AUTO              0x00
#define SYNC_MODE_INTERNAL          0x30
#define SYNC_MODE_EXTERNAL          0x20

#define VIDEO_MODE_PAL              0x40
#define VIDEO_MODE_NTSC             0x00
#define VIDEO_MODE_MASK             0x40
#define VIDEO_MODE_IS_PAL(val)      (((val) & VIDEO_MODE_MASK) == VIDEO_MODE_PAL)
#define VIDEO_MODE_IS_NTSC(val)     (((val) & VIDEO_MODE_MASK) == VIDEO_MODE_NTSC)

#define VIDEO_SIGNAL_DEBOUNCE_MS    100 // Time to wait for input to stabilize

// VM1 bits

// duty cycle is on_off
#define BLINK_DUTY_CYCLE_50_50 0x00
#define BLINK_DUTY_CYCLE_33_66 0x01
#define BLINK_DUTY_CYCLE_25_75 0x02
#define BLINK_DUTY_CYCLE_75_25 0x03

// blinking time
#define BLINK_TIME_0 0x00
#define BLINK_TIME_1 0x04
#define BLINK_TIME_2 0x08
#define BLINK_TIME_3 0x0C

// background mode brightness (percent)
#define BACKGROUND_BRIGHTNESS_0 0x00
#define BACKGROUND_BRIGHTNESS_7 0x01
#define BACKGROUND_BRIGHTNESS_14 0x02
#define BACKGROUND_BRIGHTNESS_21 0x03
#define BACKGROUND_BRIGHTNESS_28 0x04
#define BACKGROUND_BRIGHTNESS_35 0x05
#define BACKGROUND_BRIGHTNESS_42 0x06
#define BACKGROUND_BRIGHTNESS_49 0x07

#define BACKGROUND_MODE_GRAY 0x40

// STAT register bits

#define STAT_PAL      0x01
#define STAT_NTSC     0x02
#define STAT_LOS      0x04
#define STAT_NVR_BUSY 0x20

#define STAT_IS_PAL(val)  ((val) & STAT_PAL)
#define STAT_IS_NTSC(val) ((val) & STAT_NTSC)
#define STAT_IS_LOS(val)  ((val) & STAT_LOS)

#define VIN_IS_PAL(val)  (!STAT_IS_LOS(val) && STAT_IS_PAL(val))
#define VIN_IS_NTSC(val)  (!STAT_IS_LOS(val) && STAT_IS_NTSC(val))

// Kluege warning!
// There are occasions that NTSC is not detected even with !LOS (AB7456 specific?)
// When this happens, lower 3 bits of STAT register is read as zero.
// To cope with this case, this macro defines !LOS && !PAL as NTSC.
// Should be compatible with MAX7456 and non-problematic case.

#define VIN_IS_NTSC_alt(val)  (!STAT_IS_LOS(val) && !STAT_IS_PAL(val))

#define MAX7456_SIGNAL_CHECK_INTERVAL_MS 1000 // msec

// DMM special bits
#define CLEAR_DISPLAY 0x04
#define CLEAR_DISPLAY_VERT 0x06
#define INVERT_PIXEL_COLOR 0x08

// Special address for terminating incremental write
#define END_STRING 0xff

#define MAX7456ADD_READ         0x80
#define MAX7456ADD_VM0          0x00  //0b0011100// 00 // 00             ,0011100
#define MAX7456ADD_VM1          0x01
#define MAX7456ADD_HOS          0x02
#define MAX7456ADD_VOS          0x03
#define MAX7456ADD_DMM          0x04
#define MAX7456ADD_DMAH         0x05
#define MAX7456ADD_DMAL         0x06
#define MAX7456ADD_DMDI         0x07
#define MAX7456ADD_CMM          0x08
#define MAX7456ADD_CMAH         0x09
#define MAX7456ADD_CMAL         0x0a
#define MAX7456ADD_CMDI         0x0b
#define MAX7456ADD_OSDM         0x0c
#define MAX7456ADD_RB0          0x10
#define MAX7456ADD_RB1          0x11
#define MAX7456ADD_RB2          0x12
#define MAX7456ADD_RB3          0x13
#define MAX7456ADD_RB4          0x14
#define MAX7456ADD_RB5          0x15
#define MAX7456ADD_RB6          0x16
#define MAX7456ADD_RB7          0x17
#define MAX7456ADD_RB8          0x18
#define MAX7456ADD_RB9          0x19
#define MAX7456ADD_RB10         0x1a
#define MAX7456ADD_RB11         0x1b
#define MAX7456ADD_RB12         0x1c
#define MAX7456ADD_RB13         0x1d
#define MAX7456ADD_RB14         0x1e
#define MAX7456ADD_RB15         0x1f
#define MAX7456ADD_OSDBL        0x6c
#define MAX7456ADD_STAT         0xA0

// OSDM power-on value; the driver never writes the register.
#define MAX7456_OSDM_RESET_VALUE 0x1b
// Datasheets give 50 ms (typ) for registers to answer after power-up or hardware reset, no maximum.
// CS pulse width high is 100 ns minimum; a 1 us wait can end in under 1 us.
#define MAX7456_CS_HIGH_US 2
#define MAX7456_PRESENCE_TIMEOUT_MS 200

#define NVM_RAM_SIZE            54
#define WRITE_NVR               0xA0

// Device type
#define MAX7456_DEVICE_TYPE_MAX 0
#define MAX7456_DEVICE_TYPE_AT  1

#define CHARS_PER_LINE      30 // XXX Should be related to VIDEO_BUFFER_CHARS_*?

// SCLK period minimum 100 ns (datasheet). A target may set a lower limit for its board wiring.
#ifndef MAX7456_MAX_SPI_CLK_HZ
#define MAX7456_MAX_SPI_CLK_HZ          10000000
#endif
// Half the limit while the device type is probed.
#define MAX7456_INIT_MAX_SPI_CLK_HZ     (MAX7456_MAX_SPI_CLK_HZ / 2)

static extDevice_t max7456BusDevice;
static extDevice_t *dev = &max7456BusDevice;

static uint16_t max7456SpiClock;
// Bus divisor in force before the OSD took the bus; 0 while the OSD holds it or the bus divisor was never set.
static uint16_t max7456BusClockSaved;
static bool max7456BusClockTaken;

uint16_t maxScreenSize = VIDEO_BUFFER_CHARS_PAL;

// We write everything in screenBuffer and then compare
// screenBuffer with shadowBuffer to upgrade only changed chars.
// This solution is faster then redrawing entire screen.

static uint8_t screenBuffer[VIDEO_BUFFER_CHARS_PAL + 40]; // For faster writes we use memcpy so we need some space to don't overwrite buffer
static uint8_t shadowBuffer[VIDEO_BUFFER_CHARS_PAL];

//Max chars to update in one idle

#define MAX_CHARS2UPDATE    100
#ifdef MAX7456_DMA_CHANNEL_TX
static volatile bool dmaTransactionInProgress = false;
#endif

static DMA_DATA_ZERO_INIT uint8_t spiBuff[MAX_CHARS2UPDATE * 6];

static uint8_t  videoSignalCfg;
static uint8_t  videoSignalReg  = OSD_ENABLE; // OSD_ENABLE required to trigger first ReInit
static uint8_t  displayMemoryModeReg = 0;

static uint8_t  hosRegValue; // HOS (Horizontal offset register) value
static uint8_t  vosRegValue; // VOS (Vertical offset register) value

static bool max7456Lock         = false;
static bool fontIsLoading       = false;

static uint8_t max7456DeviceType;
static bool max7456DeviceDetected = false;

static void max7456DrawScreenSlow(void);

// Every OSD transaction runs at the OSD clock and hands the bus divisor back: devices on the segment
// API reapply their own divisor, and blocking users (spiTransfer on the instance) keep the register they set.
static void max7456TransactionBegin(void)
{
    busDevice_t *bus = dev->bus;
#ifdef MAX7456_DMA_CHANNEL_TX
    while (dmaTransactionInProgress); // The DMA completion interrupt ends the previous transaction
#endif
    if (!max7456BusClockTaken) {
        // A sequence another device started on this bus must end before the divisor or chip select changes.
        spiWait(dev);
        max7456BusClockTaken = true;
        max7456BusClockSaved = bus->busType_u.spi.speed;
        if (bus->busType_u.spi.speed != max7456SpiClock) {
            spiSetDivisor(bus->busType_u.spi.instance, max7456SpiClock);
        }
    }
    IOLo(dev->busType_u.spi.csnPin);
}

static void max7456TransactionEnd(void)
{
    IOHi(dev->busType_u.spi.csnPin);
    if (max7456BusClockTaken) {
        busDevice_t *bus = dev->bus;
        max7456BusClockTaken = false;
        // An interrupt can start a sequence between the check and the write. A running sequence has set its own
        // divisor, so the restore is skipped then.
        ATOMIC_BLOCK(NVIC_PRIO_MAX) {
            if (!spiIsBusy(dev) && max7456BusClockSaved && bus->busType_u.spi.speed != max7456BusClockSaved) {
                spiSetDivisor(bus->busType_u.spi.instance, max7456BusClockSaved);
            }
        }
    }
}

static uint8_t max7456Send(uint8_t add, uint8_t data) {
    spiTransferByte(dev->bus->busType_u.spi.instance, add);
#ifdef USE_NBD7456
    delayMicroseconds(10);
#endif
    return spiTransferByte(dev->bus->busType_u.spi.instance, data);
}

static uint8_t max7456OsdmLast;

const char *max7456GetChipName(void) {
    if (!max7456DeviceDetected) {
        return NULL;
    }
#ifdef USE_NBD7456
    // No presence check runs on these targets: a chip counts as found when the plain OSDM read answers.
    return max7456OsdmLast == MAX7456_OSDM_RESET_VALUE ? "NBD7456" : NULL;
#else
    return max7456DeviceType == MAX7456_DEVICE_TYPE_AT ? "AT7456E" : "MAX7456";
#endif
}

#ifndef USE_NBD7456
static uint8_t max7456ReadOsdm(void) {
    // END_STRING ends a transaction the chip may still expect after an MCU reset.
    IOLo(dev->busType_u.spi.csnPin);
    spiTransferByte(dev->bus->busType_u.spi.instance, END_STRING);
    IOHi(dev->busType_u.spi.csnPin);
    delayMicroseconds(MAX7456_CS_HIGH_US);
    IOLo(dev->busType_u.spi.csnPin);
    const uint8_t osdm = max7456Send(MAX7456ADD_OSDM | MAX7456ADD_READ, 0xff);
    IOHi(dev->busType_u.spi.csnPin);
    delayMicroseconds(MAX7456_CS_HIGH_US);
    max7456OsdmLast = osdm;
    return osdm;
}

// Two matching reads in a row: one stray byte on a floating bus must not pass as a chip.
static bool max7456ChipAnswers(void) {
    const uint32_t deadline = millis() + MAX7456_PRESENCE_TIMEOUT_MS;
    for (;;) {
        if (max7456ReadOsdm() == MAX7456_OSDM_RESET_VALUE && max7456ReadOsdm() == MAX7456_OSDM_RESET_VALUE) {
            return true;
        }
        if ((int32_t)(millis() - deadline) >= 0) {
            return false;
        }
        delay(1);
    }
}
#endif

#ifdef MAX7456_DMA_CHANNEL_TX
static void max7456SendDma(void* tx_buffer, void* rx_buffer, uint16_t buffer_size) {
    DMA_InitTypeDef DMA_InitStructure;
#ifdef MAX7456_DMA_CHANNEL_RX
    static uint16_t dummy[] = {0xffff};
#else
    UNUSED(rx_buffer);
#endif
    while (dmaTransactionInProgress); // Wait for prev DMA transaction
    DMA_DeInit(MAX7456_DMA_CHANNEL_TX);
#ifdef MAX7456_DMA_CHANNEL_RX
    DMA_DeInit(MAX7456_DMA_CHANNEL_RX);
#endif
    // Common to both channels
    DMA_StructInit(&DMA_InitStructure);
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)(&(dev->bus->busType_u.spi.instance->DR));
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_BufferSize = buffer_size;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
    DMA_InitStructure.DMA_Priority = DMA_Priority_Low;
#ifdef MAX7456_DMA_CHANNEL_RX
    // Rx Channel
#ifdef STM32F4
    DMA_InitStructure.DMA_Memory0BaseAddr = rx_buffer ? (uint32_t)rx_buffer : (uint32_t)(dummy);
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;
#else
    DMA_InitStructure.DMA_MemoryBaseAddr = rx_buffer ? (uint32_t)rx_buffer : (uint32_t)(dummy);
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
#endif
    DMA_InitStructure.DMA_MemoryInc = rx_buffer ? DMA_MemoryInc_Enable : DMA_MemoryInc_Disable;
    DMA_Init(MAX7456_DMA_CHANNEL_RX, &DMA_InitStructure);
    DMA_Cmd(MAX7456_DMA_CHANNEL_RX, ENABLE);
#endif
    // Tx channel
#ifdef STM32F4
    DMA_InitStructure.DMA_Memory0BaseAddr = (uint32_t)tx_buffer; //max7456_screen;
    DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;
#else
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)tx_buffer; //max7456_screen;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralDST;
#endif
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_Init(MAX7456_DMA_CHANNEL_TX, &DMA_InitStructure);
    DMA_Cmd(MAX7456_DMA_CHANNEL_TX, ENABLE);
#ifdef MAX7456_DMA_CHANNEL_RX
    DMA_ITConfig(MAX7456_DMA_CHANNEL_RX, DMA_IT_TC, ENABLE);
#else
    DMA_ITConfig(MAX7456_DMA_CHANNEL_TX, DMA_IT_TC, ENABLE);
#endif
    // Enable SPI TX/RX request
    max7456TransactionBegin();
    dmaTransactionInProgress = true;
    SPI_I2S_DMACmd(dev->bus->busType_u.spi.instance,
#ifdef MAX7456_DMA_CHANNEL_RX
                   SPI_I2S_DMAReq_Rx |
#endif
                   SPI_I2S_DMAReq_Tx, ENABLE);
}

void max7456_dma_irq_handler(dmaChannelDescriptor_t* descriptor) {
    if (DMA_GET_FLAG_STATUS(descriptor, DMA_IT_TCIF)) {
#ifdef MAX7456_DMA_CHANNEL_RX
        DMA_Cmd(MAX7456_DMA_CHANNEL_RX, DISABLE);
#endif
        // Make sure SPI DMA transfer is complete
        while (SPI_I2S_GetFlagStatus (dev->bus->busType_u.spi.instance, SPI_I2S_FLAG_TXE) == RESET) {};
        while (SPI_I2S_GetFlagStatus (dev->bus->busType_u.spi.instance, SPI_I2S_FLAG_BSY) == SET) {};
        // Empty RX buffer. RX DMA takes care of it if enabled.
        // This should be done after transmission finish!!!
        while (SPI_I2S_GetFlagStatus(dev->bus->busType_u.spi.instance, SPI_I2S_FLAG_RXNE) == SET) {
            (void)dev->bus->busType_u.spi.instance->DR;
        }
        DMA_Cmd(MAX7456_DMA_CHANNEL_TX, DISABLE);
        DMA_CLEAR_FLAG(descriptor, DMA_IT_TCIF);
        SPI_I2S_DMACmd(dev->bus->busType_u.spi.instance,
#ifdef MAX7456_DMA_CHANNEL_RX
                       SPI_I2S_DMAReq_Rx |
#endif
                       SPI_I2S_DMAReq_Tx, DISABLE);
        max7456TransactionEnd();
        dmaTransactionInProgress = false;
    }
    if (DMA_GET_FLAG_STATUS(descriptor, DMA_IT_HTIF)) {
        DMA_CLEAR_FLAG(descriptor, DMA_IT_HTIF);
    }
    if (DMA_GET_FLAG_STATUS(descriptor, DMA_IT_TEIF)) {
        DMA_CLEAR_FLAG(descriptor, DMA_IT_TEIF);
    }
}

#endif

uint8_t max7456GetRowsCount(void) {
    return (videoSignalReg & VIDEO_MODE_PAL) ? VIDEO_LINES_PAL : VIDEO_LINES_NTSC;
}

void max7456ReInit(void) {
    uint8_t srdata = 0;
    static bool firstInit = true;
    max7456TransactionBegin();
    switch (videoSignalCfg) {
    case VIDEO_SYSTEM_PAL:
        videoSignalReg = VIDEO_MODE_PAL | OSD_ENABLE;
        break;
    case VIDEO_SYSTEM_NTSC:
        videoSignalReg = VIDEO_MODE_NTSC | OSD_ENABLE;
        break;
    case VIDEO_SYSTEM_AUTO:
        srdata = max7456Send(MAX7456ADD_STAT, 0x00);
        if (VIN_IS_NTSC(srdata)) {
            videoSignalReg = VIDEO_MODE_NTSC | OSD_ENABLE;
        } else if (VIN_IS_PAL(srdata)) {
            videoSignalReg = VIDEO_MODE_PAL | OSD_ENABLE;
        } else {
            // No valid input signal, fallback to default (XXX NTSC for now)
            videoSignalReg = VIDEO_MODE_NTSC | OSD_ENABLE;
        }
        break;
    }
    if (videoSignalReg & VIDEO_MODE_PAL) { //PAL
        maxScreenSize = VIDEO_BUFFER_CHARS_PAL;
    } else {              // NTSC
        maxScreenSize = VIDEO_BUFFER_CHARS_NTSC;
    }
    // Set all rows to same charactor black/white level
    max7456Brightness(0, 2);
    // Re-enable MAX7456 (last function call disables it)
    max7456TransactionBegin();
    // Make sure the Max7456 is enabled
    max7456Send(MAX7456ADD_VM0, videoSignalReg);
    max7456Send(MAX7456ADD_HOS, hosRegValue);
    max7456Send(MAX7456ADD_VOS, vosRegValue);
    max7456Send(MAX7456ADD_DMM, displayMemoryModeReg | CLEAR_DISPLAY);
    max7456TransactionEnd();
    // Clear shadow to force redraw all screen in non-dma mode.
    memset(shadowBuffer, 0, maxScreenSize);
    if (firstInit) {
        max7456DrawScreenSlow();
        firstInit = false;
    }
}


// Here we init only CS and try to init MAX for first time.
// Also detect device type (MAX v.s. AT)

bool max7456Init(const max7456Config_t *max7456Config, const vcdProfile_t *pVcdProfile, bool cpuOverclock) {
    max7456DeviceDetected = false;
    max7456HardwareReset();
    if (!max7456Config->csTag) {
        return false;
    }
    dev->busType_u.spi.csnPin = IOGetByTag(max7456Config->csTag);
    if (!IOIsFreeOrPreinit(dev->busType_u.spi.csnPin)) {
        return false;
    }
    IOInit(dev->busType_u.spi.csnPin, OWNER_OSD_CS, 0);
    IOConfigGPIO(dev->busType_u.spi.csnPin, SPI_IO_CS_CFG);
    IOHi(dev->busType_u.spi.csnPin);
    if (!spiSetBusInstance(dev, max7456Config->spiDevice)) {
        return false;
    }
    // Divisors follow the live core clock, so an overclocked MCU stays inside the device limit.
    max7456SpiClock = spiCalculateDivider(MAX7456_MAX_SPI_CLK_HZ);
    const uint16_t busClockBeforeProbe = dev->bus->busType_u.spi.speed;
    spiSetDivisor(dev->bus->busType_u.spi.instance, spiCalculateDivider(MAX7456_INIT_MAX_SPI_CLK_HZ));
#ifndef USE_NBD7456
    // NBD7456 parts are not checked: the part did not pass this check on hardware and its OSDM answer is unread.
    if (!max7456ChipAnswers()) {
        spiSetDivisor(dev->bus->busType_u.spi.instance, busClockBeforeProbe ? busClockBeforeProbe : max7456SpiClock);
        // Keep chip select driven high: some targets need it driven, not pulled up (level shifter).
        IORelease(dev->busType_u.spi.csnPin);
        return false;
    }
#endif
    max7456DeviceDetected = true;
    // Detect device type by writing and reading CA[8] bit at CMAL[6], with chip select asserted.
#ifdef USE_NBD7456
    // NBD7456 keeps the earlier probe without chip select.
    max7456Send(MAX7456ADD_CMAL, (1 << 6)); // CA[8] bit
    const uint8_t cmal = max7456Send(MAX7456ADD_CMAL | MAX7456ADD_READ, 0xff);
#else
    IOLo(dev->busType_u.spi.csnPin);
    max7456Send(MAX7456ADD_CMAL, (1 << 6)); // CA[8] bit
    IOHi(dev->busType_u.spi.csnPin);
    delayMicroseconds(MAX7456_CS_HIGH_US);
    IOLo(dev->busType_u.spi.csnPin);
    const uint8_t cmal = max7456Send(MAX7456ADD_CMAL | MAX7456ADD_READ, 0xff);
    IOHi(dev->busType_u.spi.csnPin);
#endif
    if (cmal & (1 << 6)) {
        max7456DeviceType = MAX7456_DEVICE_TYPE_AT;
    } else {
        max7456DeviceType = MAX7456_DEVICE_TYPE_MAX;
    }
#ifdef USE_NBD7456
    // Plain read for debug[3], without END_STRING, so the value shows the part's own answer.
    IOLo(dev->busType_u.spi.csnPin);
    max7456OsdmLast = max7456Send(MAX7456ADD_OSDM | MAX7456ADD_READ, 0xff);
    IOHi(dev->busType_u.spi.csnPin);
#endif
#if defined(USE_OVERCLOCK)
    // HALF requests half the device limit; OC and FULL request the limit.
    if (max7456Config->clockConfig == MAX7456_CLOCK_CONFIG_HALF) {
        max7456SpiClock = spiCalculateDivider(MAX7456_MAX_SPI_CLK_HZ / 2);
    }
    DEBUG_SET(DEBUG_MAX7456_SPICLOCK, DEBUG_MAX7456_SPICLOCK_OVERCLOCK, cpuOverclock);
    DEBUG_SET(DEBUG_MAX7456_SPICLOCK, DEBUG_MAX7456_SPICLOCK_DEVTYPE, max7456DeviceType);
    DEBUG_SET(DEBUG_MAX7456_SPICLOCK, DEBUG_MAX7456_SPICLOCK_DIVISOR, max7456SpiClock);
    DEBUG_SET(DEBUG_MAX7456_SPICLOCK, DEBUG_MAX7456_SPICLOCK_OSDM, max7456OsdmLast);
#else
    UNUSED(max7456Config);
    UNUSED(cpuOverclock);
#endif
    // A bus no device has set yet (divisor 0) stays at the OSD clock, so an OSD-only bus never switches divisor.
    spiSetDivisor(dev->bus->busType_u.spi.instance, busClockBeforeProbe ? busClockBeforeProbe : max7456SpiClock);
    // force soft reset on Max7456
    max7456TransactionBegin();
    max7456Send(MAX7456ADD_VM0, MAX7456_RESET);
    max7456TransactionEnd();
    // Setup values to write to registers
    videoSignalCfg = pVcdProfile->video_system;
    hosRegValue = 32 - pVcdProfile->h_offset;
    vosRegValue = 16 - pVcdProfile->v_offset;
#ifdef MAX7456_DMA_CHANNEL_TX
    dmaSetHandler(MAX7456_DMA_IRQ_HANDLER_ID, max7456_dma_irq_handler, NVIC_PRIO_MAX7456_DMA, 0);
#endif
    // Real init will be made later when driver detect idle.
    return true;
}

/**
 * Sets inversion of black and white pixels.
 */
void max7456Invert(bool invert) {
    if (invert) {
        displayMemoryModeReg |= INVERT_PIXEL_COLOR;
    } else {
        displayMemoryModeReg &= ~INVERT_PIXEL_COLOR;
    }
    max7456TransactionBegin();
    max7456Send(MAX7456ADD_DMM, displayMemoryModeReg);
    max7456TransactionEnd();
}

/**
 * Sets the brighness of black and white pixels.
 *
 * @param black Black brightness (0-3, 0 is darkest)
 * @param white White brightness (0-3, 0 is darkest)
 */
void max7456Brightness(uint8_t black, uint8_t white) {
    const uint8_t reg = (black << 2) | (3 - white);
    max7456TransactionBegin();
    for (int i = MAX7456ADD_RB0; i <= MAX7456ADD_RB15; i++) {
        max7456Send(i, reg);
    }
    max7456TransactionEnd();
}

//just fill with spaces with some tricks
void max7456ClearScreen(void) {
    memset(screenBuffer, 0x20, VIDEO_BUFFER_CHARS_PAL);
}

uint8_t* max7456GetScreenBuffer(void) {
    return screenBuffer;
}

void max7456WriteChar(uint8_t x, uint8_t y, uint8_t c) {
    screenBuffer[y * CHARS_PER_LINE + x] = c;
}

void max7456Write(uint8_t x, uint8_t y, const char *buff) {
    for (int i = 0; * (buff + i); i++) {
        if (x + i < CHARS_PER_LINE) { // Do not write over screen
            screenBuffer[y * CHARS_PER_LINE + x + i] = *(buff + i);
        }
    }
}

bool max7456DmaInProgress(void) {
#ifdef MAX7456_DMA_CHANNEL_TX
    return dmaTransactionInProgress;
#else
    return false;
#endif
}

bool max7456BuffersSynced(void) {
    for (int i = 0; i < maxScreenSize; i++) {
        if (screenBuffer[i] != shadowBuffer[i]) {
            return false;
        }
    }
    return true;
}

void max7456ReInitIfRequired(void) {
    static uint32_t lastSigCheckMs = 0;
    static uint32_t videoDetectTimeMs = 0;
    static uint16_t reInitCount = 0;
    max7456TransactionBegin();
    const uint8_t stallCheck = max7456Send(MAX7456ADD_VM0 | MAX7456ADD_READ, 0x00);
    max7456TransactionEnd();
    const timeMs_t nowMs = millis();
    if (stallCheck != videoSignalReg) {
        max7456ReInit();
    } else if ((videoSignalCfg == VIDEO_SYSTEM_AUTO)
               && ((nowMs - lastSigCheckMs) > MAX7456_SIGNAL_CHECK_INTERVAL_MS)) {
        // Adjust output format based on the current input format.
        max7456TransactionBegin();
        const uint8_t videoSense = max7456Send(MAX7456ADD_STAT, 0x00);
        max7456TransactionEnd();
        DEBUG_SET(DEBUG_MAX7456_SIGNAL, DEBUG_MAX7456_SIGNAL_MODEREG, videoSignalReg & VIDEO_MODE_MASK);
        DEBUG_SET(DEBUG_MAX7456_SIGNAL, DEBUG_MAX7456_SIGNAL_SENSE, videoSense & 0x7);
        DEBUG_SET(DEBUG_MAX7456_SIGNAL, DEBUG_MAX7456_SIGNAL_ROWS, max7456GetRowsCount());
        if (videoSense & STAT_LOS) {
            videoDetectTimeMs = 0;
        } else {
            if ((VIN_IS_PAL(videoSense) && VIDEO_MODE_IS_NTSC(videoSignalReg))
                    || (VIN_IS_NTSC_alt(videoSense) && VIDEO_MODE_IS_PAL(videoSignalReg))) {
                if (videoDetectTimeMs) {
                    if (millis() - videoDetectTimeMs > VIDEO_SIGNAL_DEBOUNCE_MS) {
                        max7456ReInit();
                        DEBUG_SET(DEBUG_MAX7456_SIGNAL, DEBUG_MAX7456_SIGNAL_REINIT, ++reInitCount);
                    }
                } else {
                    // Wait for signal to stabilize
                    videoDetectTimeMs = millis();
                }
            }
        }
        lastSigCheckMs = nowMs;
    }
    //------------   end of (re)init-------------------------------------
}

void max7456DrawScreen(void) {
    static uint16_t pos = 0;
    if (!max7456Lock && !fontIsLoading) {
        // (Re)Initialize MAX7456 at startup or stall is detected.
        max7456Lock = true;
#ifndef USE_NBD7456
        max7456ReInitIfRequired();
#endif
        int buff_len = 0;
        for (int k = 0; k < MAX_CHARS2UPDATE; k++) {
            if (screenBuffer[pos] != shadowBuffer[pos]) {
                spiBuff[buff_len++] = MAX7456ADD_DMAH;
                spiBuff[buff_len++] = pos >> 8;
                spiBuff[buff_len++] = MAX7456ADD_DMAL;
                spiBuff[buff_len++] = pos & 0xff;
                spiBuff[buff_len++] = MAX7456ADD_DMDI;
                spiBuff[buff_len++] = screenBuffer[pos];
                shadowBuffer[pos] = screenBuffer[pos];
            }
            if (++pos >= maxScreenSize) {
                pos = 0;
                break;
            }
        }
        if (buff_len) {
#ifdef MAX7456_DMA_CHANNEL_TX
            max7456SendDma(spiBuff, NULL, buff_len);
#else
            max7456TransactionBegin();
#ifdef USE_NBD7456
            for(int k = 0; k < buff_len; k++) {
                delayMicroseconds(5);
                spiTransferByte(dev->bus->busType_u.spi.instance, spiBuff[k]);
            }
#else // USE_NBD7456
            spiTransfer(dev->bus->busType_u.spi.instance, spiBuff, NULL, buff_len);
#endif
            max7456TransactionEnd();
#endif // MAX7456_DMA_CHANNEL_TX
        }
        max7456Lock = false;
    }
}

static void max7456DrawScreenSlow(void) {
    bool escapeCharFound = false;
    max7456TransactionBegin();
    // Enable auto-increment mode and update every character in the screenBuffer.
    // The "escape" character 0xFF must be skipped as it causes the MAX7456 to exit auto-increment mode.
    max7456Send(MAX7456ADD_DMAH, 0);
    max7456Send(MAX7456ADD_DMAL, 0);
    max7456Send(MAX7456ADD_DMM, displayMemoryModeReg | 1);
    for (int xx = 0; xx < maxScreenSize; xx++) {
        if (screenBuffer[xx] == END_STRING) {
            escapeCharFound = true;
            max7456Send(MAX7456ADD_DMDI, ' ');  // replace the 0xFF character with a blank in the first pass to avoid terminating auto-increment
        } else {
            max7456Send(MAX7456ADD_DMDI, screenBuffer[xx]);
        }
        shadowBuffer[xx] = screenBuffer[xx];
    }
    max7456Send(MAX7456ADD_DMDI, END_STRING);
    max7456Send(MAX7456ADD_DMM, displayMemoryModeReg);
    // If we found any of the "escape" character 0xFF, then make a second pass
    // to update them with direct addressing
    if (escapeCharFound) {
        for (int xx = 0; xx < maxScreenSize; xx++) {
            if (screenBuffer[xx] == END_STRING) {
                max7456Send(MAX7456ADD_DMAH, xx >> 8);
                max7456Send(MAX7456ADD_DMAL, xx & 0xFF);
                max7456Send(MAX7456ADD_DMDI, END_STRING);
            }
        }
    }
    max7456TransactionEnd();
}


// should not be used when armed
void max7456RefreshAll(void) {
    if (!max7456Lock) {
#ifdef MAX7456_DMA_CHANNEL_TX
        while (dmaTransactionInProgress);
#endif
        max7456Lock = true;
        max7456ReInitIfRequired();
        max7456DrawScreenSlow();
        max7456Lock = false;
    }
}

void max7456WriteNvm(uint8_t char_address, const uint8_t *font_data) {
    // Set only after the presence check passed; a released chip select pin must not be polled.
    if (!max7456DeviceDetected) {
        return;
    }
#ifdef MAX7456_DMA_CHANNEL_TX
    while (dmaTransactionInProgress);
#endif
    while (max7456Lock);
    max7456Lock = true;
    max7456TransactionBegin();
    // disable display
    fontIsLoading = true;
    max7456Send(MAX7456ADD_VM0, 0);
    max7456Send(MAX7456ADD_CMAH, char_address); // set start address high
    for (int x = 0; x < 54; x++) {
        max7456Send(MAX7456ADD_CMAL, x); //set start address low
        max7456Send(MAX7456ADD_CMDI, font_data[x]);
#ifdef LED0_TOGGLE
        LED0_TOGGLE;
#else
        LED1_TOGGLE;
#endif
    }
    // Transfer 54 bytes from shadow ram to NVM
    max7456Send(MAX7456ADD_CMM, WRITE_NVR);
    // Wait until bit 5 in the status register returns to 0 (12ms)
    while ((max7456Send(MAX7456ADD_STAT, 0x00) & STAT_NVR_BUSY) != 0x00) {
#ifdef USE_NBD7456
        delay(10);
#endif
    }
    max7456TransactionEnd();
    max7456Lock = false;
}

#ifdef MAX7456_NRST_PIN
static IO_t max7456ResetPin        = IO_NONE;
#endif

void max7456HardwareReset(void) {
#ifdef MAX7456_NRST_PIN
#define IO_RESET_CFG      IO_CONFIG(GPIO_Mode_OUT, GPIO_Speed_2MHz, GPIO_OType_PP, GPIO_PuPd_DOWN)
    max7456ResetPin = IOGetByTag(IO_TAG(MAX7456_NRST_PIN));
    IOInit(max7456ResetPin, OWNER_OSD, 0);
    IOConfigGPIO(max7456ResetPin, IO_RESET_CFG);
    // RESET
    IOLo(max7456ResetPin);
    delay(100);
    IOHi(max7456ResetPin);
#endif
}

#endif // USE_MAX7456
