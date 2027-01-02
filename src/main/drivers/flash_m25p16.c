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

#include "build/debug.h"

#include "common/utils.h"

#ifdef USE_FLASH_M25P16

#include "drivers/bus_spi.h"
#ifdef USE_QUADSPI
#include "drivers/bus_quadspi.h"
#endif
#include "drivers/flash.h"
#include "drivers/flash_impl.h"
#include "drivers/io.h"
#include "drivers/time.h"

#include "pg/flash.h"

#include "flash_m25p16.h"

#ifndef STATIC_DMA_DATA_AUTO
#define STATIC_DMA_DATA_AUTO static
#endif

#define M25P16_INSTRUCTION_RDID             SPIFLASH_INSTRUCTION_RDID
#define M25P16_INSTRUCTION_READ_BYTES       0x03
#define M25P16_INSTRUCTION_QUAD_READ        0x6B
#define M25P16_INSTRUCTION_READ_STATUS_REG  0x05
#define M25P16_INSTRUCTION_WRITE_STATUS_REG 0x01
#define M25P16_INSTRUCTION_WRITE_ENABLE     0x06
#define M25P16_INSTRUCTION_WRITE_DISABLE    0x04
#define M25P16_INSTRUCTION_PAGE_PROGRAM     0x02
#define M25P16_INSTRUCTION_QPAGE_PROGRAM    0x32
#define M25P16_INSTRUCTION_SECTOR_ERASE     0xD8
#define M25P16_INSTRUCTION_BULK_ERASE       0xC7

#define M25P16_STATUS_FLAG_WRITE_IN_PROGRESS 0x01
#define M25P16_STATUS_FLAG_WRITE_ENABLED     0x02

// Worst-case busy time per operation, from datasheet maxima plus one millis() tick.
// millis() has 1 ms resolution, so a deadline can pass up to 1 ms early.
#define M25P16_TIMEOUT_PAGE_PROGRAM_MS      (5 + 1)
// Block erase: 10.4 s is the S25FL128S 64 KB erase maximum when the address falls in the
// 4 KB parameter-sector region (16 x 4 KB physical sectors); other checked parts stay at or
// below 3 s (N25Q128A 3 s max). Maxima of some supported parts are unverified.
// Chip erase: 1000 s is the W25Q512JV maximum.
#define M25P16_TIMEOUT_BLOCK_ERASE_MS       (10400 + 1)
#define M25P16_TIMEOUT_CHIP_ERASE_MS        ((1000 * 1000) + 1)
// Bound for a shared SPI bus held by another device while the flash itself is idle.
#define M25P16_TIMEOUT_BUS_MS               500

#define W25Q256_INSTRUCTION_ENTER_4BYTE_ADDRESS_MODE 0xB7

#define M25P16_FAST_READ_DUMMY_CYCLES       8

// SPI transaction segment indicies for m25p16_pageProgramContinue()
enum {READ_STATUS, WRITE_ENABLE, PAGE_PROGRAM, DATA1, DATA2};

static uint32_t maxClkSPIHz;
static uint32_t maxReadClkSPIHz;

// Table of recognised FLASH devices
struct {
    uint32_t        jedecID;
    uint16_t        maxClkSPIMHz;
    uint16_t        maxReadClkSPIMHz;
    flashSector_t   sectors;
    uint16_t        pagesPerSector;
} m25p16FlashConfig[] = {
    // Macronix MX25L3206E
    // Datasheet: https://docs.rs-online.com/5c85/0900766b814ac6f9.pdf
    { 0xC22016, 86, 33, 64, 256 },
    // Macronix MX25L6406E
    // Datasheet: https://www.macronix.com/Lists/Datasheet/Attachments/7370/MX25L6406E,%203V,%2064Mb,%20v1.9.pdf
    { 0xC22017, 86, 33, 128, 256 },
    // Macronix MX25L12845G
    // Datasheet: https://www.macronix.com/Lists/Datasheet/Attachments/8740/MX25L12845G,%203V,%20128Mb,%20v1.8.pdf
    // MX25L12805D shares this ID and is limited to 50 MHz (33 MHz read), so use the lower limits
    { 0xC22018, 50, 33, 256, 256 },
    // Macronix MX25L25635E
    // Datasheet: https://www.macronix.com/Lists/Datasheet/Attachments/7331/MX25L25635E,%203V,%20256Mb,%20v1.3.pdf
    { 0xC22019, 80, 50, 512, 256 },
    // Micron M25P16
    // Datasheet: https://www.micron.com/-/media/client/global/documents/products/data-sheet/nor-flash/serial-nor/m25p/m25p16.pdf
    { 0x202015, 25, 20, 32, 256 },
    // Micron N25Q064
    // Datasheet: https://www.micron.com/-/media/client/global/documents/products/data-sheet/nor-flash/serial-nor/n25q/n25q_64a_3v_65nm.pdf
    { 0x20BA17, 108, 54, 128, 256 },
    // Micron N25Q128
    // Datasheet: https://www.micron.com/-/media/client/global/documents/products/data-sheet/nor-flash/serial-nor/n25q/n25q_128mb_1_8v_65nm.pdf
    { 0x20ba18, 108, 54, 256, 256 },
    // Winbond W25Q80
    // Datasheet: https://www.winbond.com/resource-files/w25q80dv%20dl_revh_10022015.pdf
    { 0xEF4014, 104, 50, 16, 256 },
    // Winbond W25Q16
    // Datasheet: https://www.winbond.com/resource-files/w25q16dv_revi_nov1714_web.pdf
    { 0xEF4015, 104, 50, 32, 256 },
    // Winbond W25X32
    // Datasheet: https://www.winbond.com/resource-files/w25x32a_revb_080709.pdf
    { 0xEF3016, 133, 50, 64, 256 },
    // Winbond W25Q32
    // Datasheet: https://www.winbond.com/resource-files/w25q32jv%20dtr%20revf%2002242017.pdf?__locale=zh_TW
    { 0xEF4016, 133, 50, 64, 256 },
    // Winbond W25Q64
    // Datasheet: https://www.winbond.com/resource-files/w25q64jv%20spi%20%20%20revc%2006032016%20kms.pdf
    { 0xEF4017, 133, 50, 128, 256 }, // W25Q64JV-IQ/JQ
    { 0xEF7017, 133, 50, 128, 256 }, // W25Q64JV-IM/JM*
    // Winbond W25Q64JW
    // Datasheet: https://www.winbond.com/resource-files/W25Q64JW%20RevE%2003102021%20Plus.pdf
    { 0xEF6017, 104, 50, 128, 256 }, // W25Q64JW-IQ/JQ
    { 0xEF8017, 104, 50, 128, 256 }, // W25Q64JW-IM/JM*
    // Cypress/Infineon S25FL128S, hybrid layout only (64 KB sectors, 256-byte page)
    // 133 MHz fast read, 50 MHz read (03h). The uniform layout (256 KB erase, 512-byte page)
    // shares this 3-byte ID and is rejected by m25p16_extendedIdSupported().
    { 0x012018, 104, 50, 256, 256 },
    // Boya BY25Q64ES
    { 0x684017, 108, 54, 128, 256 },
    // Boya BY25Q128ES (Rev 2.11)
    // 120 MHz at 3.0-3.6 V, 108 MHz at 2.7-3.0 V; read (03h) 100 MHz
    { 0x684018, 104, 50, 256, 256 },
    // GigaDevice GD25Q16E (Rev 1.2)
    // 133 MHz at 3.0-3.6 V (DC=1), 104 MHz otherwise; read (03h) 80 MHz
    { 0xC84015, 104, 50, 32, 256 },
    // GigaDevice GD25Q128E
    // 64 KB blocks (0xD8) x 256 pages of 256 B; 133 MHz at 3.0-3.6 V (DC=1), 104 MHz otherwise; read (03h) 80 MHz
    { 0xC84018, 104, 80, 256, 256 },
    // Fudan FM25Q64AI3 (V1.0)
    // 104 MHz fast read, read (03h) 66 MHz; 80 MHz used as the conservative clock
    { 0xA14017, 80, 66, 128, 256 },
    // Fudan FM25Q128AI3 (V1.0)
    // 100 MHz at 2.7-3.6 V (80 MHz at 2.3-2.7 V); datasheet gives read as 50 MHz in the feature list and 66 MHz at 2.7-3.6 V, so the lower value is used
    { 0xA14018, 80, 50, 256, 256 },
    // Zetta ZD25WQ32C
    // 104 MHz only at 2.3-3.6 V; 66 MHz is the limit over the full 1.65-3.6 V range, so 66 MHz is used. Read (03h) 40 MHz
    { 0xBA6016, 66, 40, 64, 256 },
    // Winbond W25Q128
    // Datasheet: https://www.winbond.com/resource-files/w25q128fv%20rev.l%2008242015.pdf
    { 0xEF4018, 104, 50, 256, 256 },
    // Winbond W25Q512
    // Datasheet: https://www.winbond.com/resource-files/W25Q512JV%20SPI%20RevB%2006252019%20KMS.pdf
    // 133 MHz at 3.0-3.6 V, 104 MHz at 2.7-3.0 V; read (03h) 50 MHz
    { 0xEF4020, 104, 50, 1024, 256 },
    // PUYA PY25Q128
    // Datasheet: https://www.puyasemi.com/download_path/%E6%95%B0%E6%8D%AE%E6%89%8B%E5%86%8C/Flash%20%E8%8A%AF%E7%89%87/PY25F128HA_datasheet_V1.1.pdf
    { 0x852018, 133, 80, 256, 256 },
    // Zbit ZB25VQ128
    // Datasheet: http://zbitsemi.com/upload/file/20201010/20201010174048_82182.pdf
    { 0x5E4018, 104, 50, 256, 256 },
    // Winbond W25Q128_DTR
    // Datasheet: https://www.winbond.com/resource-files/w25q128jv%20dtr%20revb%2011042016.pdf
    { 0xEF7018, 66, 50, 256, 256 },
    // Winbond W25Q256
    // Datasheet: https://www.winbond.com/resource-files/w25q256jv%20spi%20revb%2009202016.pdf
    { 0xEF4019, 133, 50, 512, 256 },
    // Cypress S25FL064L
    // Datasheet: https://www.cypress.com/file/316661/download
    { 0x016017, 133, 50, 128, 256 },
    // Cypress S25FL128L
    // Datasheet: https://www.cypress.com/file/316171/download
    { 0x016018, 133, 50, 256, 256 },
    // BergMicro W25Q32
    // Datasheet: https://www.winbond.com/resource-files/w25q32jv%20dtr%20revf%2002242017.pdf?__locale=zh_TW
    { 0xE04016, 133, 50, 1024, 16 },
    // End of list
    { 0x000000, 0, 0, 0, 0 }
};

#define M25P16_PAGESIZE 256

STATIC_ASSERT(M25P16_PAGESIZE < FLASH_MAX_PAGE_SIZE, M25P16_PAGESIZE_too_small);

const flashVTable_t m25p16_vTable;

#ifdef USE_QUADSPI
const flashVTable_t m25p16Qspi_vTable;
// Buffer needed for assembling flash page when writing
static uint8_t m25p16_page_buffer[M25P16_PAGESIZE];
#endif /* USE_QUADSPI */

static uint8_t m25p16_readStatus(flashDevice_t *fdevice)
{
    uint8_t status = 0;
    if (fdevice->io.mode == FLASHIO_SPI) {
        STATIC_DMA_DATA_AUTO uint8_t readStatus[2] = { M25P16_INSTRUCTION_READ_STATUS_REG, 0 };
        STATIC_DMA_DATA_AUTO uint8_t readyStatus[2];

        spiReadWriteBuf(fdevice->io.handle.dev, readStatus, readyStatus, sizeof(readStatus));

        status = readyStatus[1];
    } else {
#ifdef USE_QUADSPI
        if (fdevice->io.mode == FLASHIO_QUADSPI) {
            quadSpiReceive1LINE(fdevice->io.handle.dev, M25P16_INSTRUCTION_READ_STATUS_REG, 0, &status, 1);
        }
#endif
    }

    return status;
}

// Report whether the chip is ready. *busBusy tells that the answer is "no" because another device
// holds the SPI bus (DMA transfer in flight), so the chip status was not polled.
static bool m25p16_checkReady(flashDevice_t *fdevice, bool *busBusy)
{
    *busBusy = false;

    // If we're waiting on DMA completion, then SPI is busy
    if (fdevice->io.mode == FLASHIO_SPI) {
        if (fdevice->io.handle.dev->bus->useDMA && spiIsBusy(fdevice->io.handle.dev)) {
            *busBusy = true;
            return false;
        }
    }

    // If couldBeBusy is false, don't bother to poll the flash chip for its status
    if (!fdevice->couldBeBusy) {
        return true;
    }

    // Poll the FLASH device to see if it's busy
    fdevice->couldBeBusy = ((m25p16_readStatus(fdevice) & M25P16_STATUS_FLAG_WRITE_IN_PROGRESS) != 0);

    return !fdevice->couldBeBusy;
}

static bool m25p16_isReady(flashDevice_t *fdevice)
{
    bool busBusy;

    return m25p16_checkReady(fdevice, &busBusy);
}

// Mark the chip busy and bound the next wait by the maximum time of the operation just issued.
static void m25p16_setBusy(flashDevice_t *fdevice, uint32_t timeoutMillis)
{
    fdevice->couldBeBusy = true;
    fdevice->timeoutAt = millis() + timeoutMillis;
}

static bool m25p16_waitForReady(flashDevice_t *fdevice)
{
    // timeoutAt bounds the chip busy time. While another device holds the SPI bus the chip status
    // is not polled, so that time gets its own bound, started at the first contended poll; the
    // chip deadline applies only after a status poll showed the chip still busy.
    // The wait fails only when a poll that began after its deadline still found the chip not
    // ready, so time lost between a poll and the check (an interrupt) never rejects a chip
    // that finished inside its bound.
    uint32_t busTimeoutAt = millis() + M25P16_TIMEOUT_BUS_MS;

    for (;;) {
        const uint32_t pollStartedAt = millis();
        bool busBusy;

        if (m25p16_checkReady(fdevice, &busBusy)) {
            return true;
        }
        if (!busBusy) {
            busTimeoutAt = pollStartedAt + M25P16_TIMEOUT_BUS_MS;
        }
        const uint32_t deadline = busBusy ? busTimeoutAt : fdevice->timeoutAt;
        if (cmp32(pollStartedAt, deadline) >= 0) {
            return false;
        }
    }
}

// S25FL128S (0x012018): RDID bytes 04h/05h select the layout.
// 04h = 0x01 hybrid (64 KB sectors, 256-byte page), 0x00 uniform (256 KB sectors, 512-byte page).
// 05h = 0x80 FL-S family.
#define S25FL128S_JEDEC_ID          0x012018
#define S25FL128S_ID_CFI_HYBRID     0x01
#define S25FL128S_FAMILY_ID         0x80

bool m25p16_idNeedsExtendedRead(uint32_t jedecID)
{
    return jedecID == S25FL128S_JEDEC_ID;
}

bool m25p16_extendedIdSupported(uint32_t jedecID, const uint8_t *rdid, uint8_t len)
{
    if (!m25p16_idNeedsExtendedRead(jedecID)) {
        return true;
    }

    return len >= M25P16_EXT_ID_LENGTH
        && rdid[4] == S25FL128S_ID_CFI_HYBRID
        && rdid[5] == S25FL128S_FAMILY_ID;
}

/**
 * Read chip identification and geometry information (into global `geometry`).
 *
 * Returns true if we get valid ident, false if something bad happened like there is no M25P16.
 */
bool m25p16_identify(flashDevice_t *fdevice, uint32_t jedecID)
{
    flashGeometry_t *geometry = &fdevice->geometry;
    uint8_t index;

    for (index = 0; m25p16FlashConfig[index].jedecID; index++) {
        if (m25p16FlashConfig[index].jedecID == jedecID) {
            maxClkSPIHz = m25p16FlashConfig[index].maxClkSPIMHz * 1000000;
            maxReadClkSPIHz = m25p16FlashConfig[index].maxReadClkSPIMHz * 1000000;
            geometry->sectors = m25p16FlashConfig[index].sectors;
            geometry->pagesPerSector = m25p16FlashConfig[index].pagesPerSector;
            break;
        }
    }

    if (m25p16FlashConfig[index].jedecID == 0) {
        // Unsupported chip or not an SPI NOR flash
        geometry->flashType = 0;
        geometry->sectors = 0;
        geometry->pagesPerSector = 0;
        geometry->pageSize = 0;
        geometry->sectorSize = 0;
        geometry->totalSize = 0;
        geometry->jedecId = 0;
        return false;
    }

    geometry->flashType = FLASH_TYPE_NOR;
    geometry->pageSize = M25P16_PAGESIZE;
    geometry->sectorSize = geometry->pagesPerSector * geometry->pageSize;
    geometry->totalSize = geometry->sectorSize * geometry->sectors;

    // The chip could still be busy after a reset; allow one block erase time.
    m25p16_setBusy(fdevice, M25P16_TIMEOUT_BLOCK_ERASE_MS);

    if (fdevice->io.mode == FLASHIO_SPI) {
        fdevice->vTable = &m25p16_vTable;
    }
#ifdef USE_QUADSPI
    else if (fdevice->io.mode == FLASHIO_QUADSPI) {
        fdevice->vTable = &m25p16Qspi_vTable;
    }
#endif
    return true;
}

void m25p16_configure(flashDevice_t *fdevice, uint32_t configurationFlags)
{
    if (configurationFlags & FLASH_CF_SYSTEM_IS_MEMORY_MAPPED) {
        return;
    }

    if (fdevice->io.mode == FLASHIO_SPI) {
        // Adjust the SPI bus clock frequency
        spiSetClkDivisor(fdevice->io.handle.dev, spiCalculateDivider(maxReadClkSPIHz));
    }

    flashGeometry_t *geometry = &fdevice->geometry;
    if (geometry->totalSize > 16 * 1024 * 1024) {
        fdevice->isLargeFlash = true;

        // This routine blocks so no need to use static data
        uint8_t modeSet[] = { W25Q256_INSTRUCTION_ENTER_4BYTE_ADDRESS_MODE };

        if (fdevice->io.mode == FLASHIO_SPI) {
            spiReadWriteBuf(fdevice->io.handle.dev, modeSet, NULL, sizeof(modeSet));
        }
#ifdef USE_QUADSPI
        else if (fdevice->io.mode == FLASHIO_QUADSPI) {
            quadSpiTransmit1LINE(fdevice->io.handle.dev, W25Q256_INSTRUCTION_ENTER_4BYTE_ADDRESS_MODE, 0, NULL, 0);
        }
#endif
    }
}


static void m25p16_setCommandAddress(uint8_t *buf, uint32_t address, bool useLongAddress)
{
    if (useLongAddress) {
        *buf++ = (address >> 24) & 0xff;
    }
    *buf++ = (address >> 16) & 0xff;
    *buf++ = (address >> 8) & 0xff;
    *buf = address & 0xff;
}

// Called in ISR context
// A write enable has just been issued
busStatus_e m25p16_callbackWriteEnable(uint32_t arg)
{
    flashDevice_t *fdevice = (flashDevice_t *)arg;

    // As a write has just occurred, the device could be busy
    fdevice->couldBeBusy = true;

    return BUS_READY;
}

// Called in ISR context
// Write operation has just completed
busStatus_e m25p16_callbackWriteComplete(uint32_t arg)
{
    flashDevice_t *fdevice = (flashDevice_t *)arg;

    fdevice->currentWriteAddress += fdevice->callbackArg;

    // Call transfer completion callback
    if (fdevice->callback) {
        fdevice->callback(fdevice->callbackArg);
    }

    return BUS_READY;
}

// Called in ISR context
// Check if the status was busy and if so repeat the poll
busStatus_e m25p16_callbackReady(uint32_t arg)
{
    flashDevice_t *fdevice = (flashDevice_t *)arg;
    extDevice_t *dev = fdevice->io.handle.dev;

    uint8_t readyPoll = dev->bus->curSegment->u.buffers.rxData[1];

    if (readyPoll & M25P16_STATUS_FLAG_WRITE_IN_PROGRESS) {
        return BUS_BUSY;
    }

    // Bus is now known not to be busy
    fdevice->couldBeBusy = false;

    return BUS_READY;
}


/**
 * Erase a sector full of bytes to all 1's at the given byte offset in the flash chip.
 */
static void m25p16_eraseSector(flashDevice_t *fdevice, uint32_t address)
{
    uint8_t sectorErase[5] = { M25P16_INSTRUCTION_SECTOR_ERASE };
    uint8_t writeEnable[] = { M25P16_INSTRUCTION_WRITE_ENABLE };

    m25p16_setCommandAddress(&sectorErase[1], address, fdevice->isLargeFlash);

    // Poll WIP bit before issuing write-enable — spiSequence BUS_BUSY is ignored
    // in the M.1 sync/polled path; use direct polled wait instead.
    if (!m25p16_waitForReady(fdevice)) {
        return;
    }

    spiReadWriteBuf(fdevice->io.handle.dev, writeEnable, NULL, sizeof(writeEnable));
    fdevice->couldBeBusy = true;

    spiReadWriteBuf(fdevice->io.handle.dev, sectorErase, NULL, fdevice->isLargeFlash ? 5 : 4);
    m25p16_setBusy(fdevice, M25P16_TIMEOUT_BLOCK_ERASE_MS);
}

#ifdef USE_QUADSPI
static void m25p16_eraseSectorQspi(flashDevice_t *fdevice, uint32_t address)
{
    if (!m25p16_waitForReady(fdevice)) {
        return;
    }

    quadSpiTransmit1LINE(fdevice->io.handle.dev, M25P16_INSTRUCTION_WRITE_ENABLE, 0, NULL, 0);
    quadSpiInstructionWithAddress1LINE(fdevice->io.handle.dev, M25P16_INSTRUCTION_SECTOR_ERASE, 0, address, fdevice->isLargeFlash ? 32 : 24);

    m25p16_setBusy(fdevice, M25P16_TIMEOUT_BLOCK_ERASE_MS);
}
#endif

static void m25p16_eraseCompletely(flashDevice_t *fdevice)
{
    uint8_t writeEnable[] = { M25P16_INSTRUCTION_WRITE_ENABLE };
    uint8_t bulkErase[] = { M25P16_INSTRUCTION_BULK_ERASE };

    // Poll WIP bit before issuing write-enable — spiSequence BUS_BUSY is ignored
    // in the M.1 sync/polled path; use direct polled wait instead.
    if (!m25p16_waitForReady(fdevice)) {
        return;
    }

    spiReadWriteBuf(fdevice->io.handle.dev, writeEnable, NULL, sizeof(writeEnable));
    fdevice->couldBeBusy = true;

    spiReadWriteBuf(fdevice->io.handle.dev, bulkErase, NULL, sizeof(bulkErase));
    // Chip is now erasing autonomously; caller polls flashIsReady()
    m25p16_setBusy(fdevice, M25P16_TIMEOUT_CHIP_ERASE_MS);
}

#ifdef USE_QUADSPI
static void m25p16_eraseCompletelyQspi(flashDevice_t *fdevice)
{
    if (!m25p16_waitForReady(fdevice)) {
        return;
    }

    quadSpiTransmit1LINE(fdevice->io.handle.dev, M25P16_INSTRUCTION_WRITE_ENABLE, 0, NULL, 0);
    quadSpiTransmit1LINE(fdevice->io.handle.dev, M25P16_INSTRUCTION_BULK_ERASE, 0, NULL, 0);

    m25p16_setBusy(fdevice, M25P16_TIMEOUT_CHIP_ERASE_MS);
}
#endif

static void m25p16_pageProgramBegin(flashDevice_t *fdevice, uint32_t address, void (*callback)(uint32_t length))
{
    fdevice->callback = callback;
    fdevice->currentWriteAddress = address;
}


static uint32_t m25p16_pageProgramContinue(flashDevice_t *fdevice, uint8_t const **buffers, const uint32_t *bufferSizes, uint32_t bufferCount)
{
    if (bufferCount == 0 || bufferCount > 2) {
        return 0;
    }

    uint8_t writeEnable[] = { M25P16_INSTRUCTION_WRITE_ENABLE };
    uint8_t pageProgram[5] = { M25P16_INSTRUCTION_PAGE_PROGRAM };

    m25p16_setCommandAddress(&pageProgram[1], fdevice->currentWriteAddress, fdevice->isLargeFlash);

    uint32_t bytesWritten = bufferSizes[0];
    if (bufferCount == 2) {
        bytesWritten += bufferSizes[1];
    }

    // Poll WIP bit — spiSequence BUS_BUSY is ignored on M.1 sync path;
    // use direct polled wait matching the erase path fix.
    if (!m25p16_waitForReady(fdevice)) {
        return 0;
    }

    spiReadWriteBuf(fdevice->io.handle.dev, writeEnable, NULL, sizeof(writeEnable));
    fdevice->couldBeBusy = true;

    // Page program: command+address then data, all within one CS assertion.
    // spiReadWriteBuf de-asserts CS after each call so we use spiSequence
    // only for the contiguous command+data phase (no ready-poll segment, no callbacks).
    busSegment_t ppSegments[] = {
        {.u.buffers = {pageProgram, NULL}, fdevice->isLargeFlash ? 5 : 4, false, NULL},
        {.u.buffers = {(uint8_t *)buffers[0], NULL}, bufferSizes[0], (bufferCount == 1), NULL},
        {.u.buffers = {(uint8_t *)(bufferCount == 2 ? buffers[1] : NULL), NULL},
                      (bufferCount == 2 ? bufferSizes[1] : 0), true, NULL},
        {.u.link = {NULL, NULL}, 0, true, NULL},
    };

    spiSequence(fdevice->io.handle.dev, ppSegments);
    spiWait(fdevice->io.handle.dev);

    m25p16_setBusy(fdevice, M25P16_TIMEOUT_PAGE_PROGRAM_MS);
    fdevice->currentWriteAddress += bytesWritten;

    if (fdevice->callback) {
        fdevice->callback(bytesWritten);
    }

    return bytesWritten;
}

static void m25p16_pageProgramFinish(flashDevice_t *fdevice)
{
    UNUSED(fdevice);
}

/**
 * Write bytes to a flash page. Address must not cross a page boundary.
 *
 * Bits can only be set to zero, not from zero back to one again. In order to set bits to 1, use the erase command.
 *
 * Length must be smaller than the page size.
 *
 * This will wait for the flash to become ready before writing begins.
 *
 * Datasheet indicates typical programming time is 0.8ms for 256 bytes, 0.2ms for 64 bytes, 0.05ms for 16 bytes.
 * (Although the maximum possible write time is noted as 5ms).
 *
 * If you want to write multiple buffers (whose sum of sizes is still not more than the page size) then you can
 * break this operation up into one beginProgram call, one or more continueProgram calls, and one finishProgram call.
 */
static void m25p16_pageProgram(flashDevice_t *fdevice, uint32_t address, const uint8_t *data, uint32_t length, void (*callback)(uint32_t length))
{
    m25p16_pageProgramBegin(fdevice, address, callback);

    m25p16_pageProgramContinue(fdevice, &data, &length, 1);

    m25p16_pageProgramFinish(fdevice);
}

#ifdef USE_QUADSPI
// Page programming QSPI mode

static uint32_t m25p16_pageProgramContinueQspi(flashDevice_t *fdevice, uint8_t const **buffers, const uint32_t *bufferSizes, uint32_t bufferCount)
{
    if (bufferCount == 0) {
        return 0;
    }

    uint32_t dataSize;
    const uint8_t * pData;

    if (bufferCount == 1) {
        dataSize = bufferSizes[0];
        if (dataSize > M25P16_PAGESIZE) {
            return 0;
        }
        pData = buffers[0];
    } else {
        // Need to copy all buffers into page buffer
        dataSize = 0;
        uint8_t * pBuffer = m25p16_page_buffer;
        for (uint32_t i = 0; i < bufferCount; i++) {
            dataSize += bufferSizes[i];
            if (dataSize > sizeof(m25p16_page_buffer)) {
                return 0;
            }
            memcpy(pBuffer, buffers[i], bufferSizes[i]);
            pBuffer += bufferSizes[i];
        }
        pData = m25p16_page_buffer;
    }

    if (!m25p16_waitForReady(fdevice)) {
        return 0;
    }

    quadSpiTransmit1LINE(fdevice->io.handle.dev, M25P16_INSTRUCTION_WRITE_ENABLE, 0, NULL, 0);

    quadSpiTransmitWithAddress4LINES(fdevice->io.handle.dev, M25P16_INSTRUCTION_QPAGE_PROGRAM, 0,
                                     fdevice->currentWriteAddress, fdevice->isLargeFlash ? 32 : 24, pData, dataSize);

    m25p16_setBusy(fdevice, M25P16_TIMEOUT_PAGE_PROGRAM_MS);
    fdevice->currentWriteAddress += dataSize;

    if (fdevice->callback) {
        fdevice->callback(dataSize);
    }

    return dataSize;
}

static void m25p16_pageProgramQspi(flashDevice_t *fdevice, uint32_t address, const uint8_t *data, uint32_t length, void (*callback)(uint32_t length))
{
    m25p16_pageProgramBegin(fdevice, address, callback);

    m25p16_pageProgramContinueQspi(fdevice, &data, &length, 1);

    m25p16_pageProgramFinish(fdevice);
}
#endif /* USE_QUADSPI */


/**
 * Read `length` bytes into the provided `buffer` from the flash starting from the given `address` (which need not lie
 * on a page boundary).
 *
 * The number of bytes actually read is returned, which can be zero if an error or timeout occurred.
 */
static int m25p16_readBytes(flashDevice_t *fdevice, uint32_t address, uint8_t *buffer, uint32_t length)
{
    STATIC_DMA_DATA_AUTO uint8_t readStatus[2] = { M25P16_INSTRUCTION_READ_STATUS_REG, 0 };
    STATIC_DMA_DATA_AUTO uint8_t readyStatus[2];
    STATIC_DMA_DATA_AUTO uint8_t readBytes[5] = { M25P16_INSTRUCTION_READ_BYTES };

    // Ensure any prior DMA has completed before continuing
    spiWait(fdevice->io.handle.dev);

    busSegment_t segments[] = {
            {.u.buffers = {readStatus, readyStatus}, sizeof(readStatus), true, m25p16_callbackReady},
            {.u.buffers = {readBytes, NULL}, fdevice->isLargeFlash ? 5 : 4, false, NULL},
            {.u.buffers = {NULL, buffer}, length, true, NULL},
            {.u.link = {NULL, NULL}, 0, true, NULL},
    };

    // Patch the readBytes command
    m25p16_setCommandAddress(&readBytes[1], address, fdevice->isLargeFlash);

    SPI_TypeDef *spiInstance = fdevice->io.handle.dev->bus->busType_u.spi.instance;
    const uint16_t spiErrorsBefore = spiGetErrorCounter(spiInstance);

    spiSetClkDivisor(fdevice->io.handle.dev, spiCalculateDivider(maxReadClkSPIHz));

    spiSequence(fdevice->io.handle.dev, fdevice->couldBeBusy ? &segments[0] : &segments[1]);

    // Block until code is re-factored to exploit non-blocking
    spiWait(fdevice->io.handle.dev);

    spiSetClkDivisor(fdevice->io.handle.dev, spiCalculateDivider(maxClkSPIHz));

    // A polled-transfer timeout leaves the buffer partly unfilled
    if (spiGetErrorCounter(spiInstance) != spiErrorsBefore) {
        return 0;
    }

    return length;
}

#ifdef USE_QUADSPI
// Reading data QSPI mode

static int m25p16_readBytesQspi(flashDevice_t *fdevice, uint32_t address, uint8_t *buffer, uint32_t length)
{
    m25p16_waitForReady(fdevice);

    quadSpiReceiveWithAddress4LINES(fdevice->io.handle.dev, M25P16_INSTRUCTION_QUAD_READ, M25P16_FAST_READ_DUMMY_CYCLES,
                                    address, fdevice->isLargeFlash ? 32 : 24, buffer, length);

    return length;
}
#endif /* USE_QUADSPI */

/**
 * Fetch information about the detected flash chip layout.
 *
 * Can be called before calling m25p16_init() (the result would have totalSize = 0).
 */
static const flashGeometry_t* m25p16_getGeometry(flashDevice_t *fdevice)
{
    return &fdevice->geometry;
}

const flashVTable_t m25p16_vTable = {
    .configure = m25p16_configure,
    .isReady = m25p16_isReady,
    .waitForReady = m25p16_waitForReady,
    .eraseSector = m25p16_eraseSector,
    .eraseCompletely = m25p16_eraseCompletely,
    .pageProgramBegin = m25p16_pageProgramBegin,
    .pageProgramContinue = m25p16_pageProgramContinue,
    .pageProgramFinish = m25p16_pageProgramFinish,
    .pageProgram = m25p16_pageProgram,
    .readBytes = m25p16_readBytes,
    .getGeometry = m25p16_getGeometry,
};

#ifdef USE_QUADSPI
const flashVTable_t m25p16Qspi_vTable = {
    .configure = m25p16_configure,
    .isReady = m25p16_isReady,
    .waitForReady = m25p16_waitForReady,
    .eraseSector = m25p16_eraseSectorQspi,
    .eraseCompletely = m25p16_eraseCompletelyQspi,
    .pageProgramBegin = m25p16_pageProgramBegin,
    .pageProgramContinue = m25p16_pageProgramContinueQspi,
    .pageProgramFinish = m25p16_pageProgramFinish,
    .pageProgram = m25p16_pageProgramQspi,
    .readBytes = m25p16_readBytesQspi,
    .getGeometry = m25p16_getGeometry,
};
#endif /* USE_QUADSPI */

#endif
