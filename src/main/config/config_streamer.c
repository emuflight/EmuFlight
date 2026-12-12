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

#include <string.h>

#include "platform.h"

#include "drivers/flash.h"
#include "drivers/system.h"

#include "config/config_streamer.h"

#if !defined(EEPROM_IN_RAM) && !defined(CONFIG_IN_EXTERNAL_FLASH)
extern uint8_t __config_start;   // configured via linker script when building binaries.
extern uint8_t __config_end;
#elif !defined(SIMULATOR_BUILD)
// RAM-based config: eepromData[] is the backing store; __config_start/__config_end
// are macro-aliased to it in common_fc_post.h. SITL defines eepromData in target.c.
// CONFIG_IN_EXTERNAL_FLASH stages the same array here, then write_word() below streams
// it out to a flash chip partition instead of leaving it as the only copy.
#if defined(PERSISTENT)
PERSISTENT uint8_t eepromData[EEPROM_SIZE];
#else
uint8_t eepromData[EEPROM_SIZE];
#endif
#endif

#if !defined(FLASH_PAGE_SIZE)
// F4
# if defined(STM32F40_41xxx)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x4000) // 16K sectors
# elif defined (STM32F411xE)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x4000)
# elif defined(STM32F427_437xx)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x4000)
# elif defined (STM32F446xx)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x4000)
// F7
#elif defined(STM32F722xx)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x4000) // 16K sectors
# elif defined(STM32F745xx)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x8000) // 32K sectors
# elif defined(STM32F746xx)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x8000)
// H7
# elif defined(STM32H743xx) || defined(STM32H750xx) || defined(STM32H723xx) || defined(STM32H725xx) || defined(STM32H730xx) || defined(STM32H735xx)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x20000) // 128K sectors
# elif defined(STM32H7A3xx) || defined(STM32H7A3xxQ)
#  define FLASH_PAGE_SIZE                 ((uint32_t)0x2000)  // 8K sectors
# elif defined(UNIT_TEST)
#  define FLASH_PAGE_SIZE                 (0x400)
// SIMULATOR
# elif defined(SIMULATOR_BUILD)
#  define FLASH_PAGE_SIZE                 (0x400)
# else
#  error "Flash page size not defined for target."
# endif
#endif

#if defined(STM32H7) && !defined(EEPROM_IN_RAM) && !defined(CONFIG_IN_EXTERNAL_FLASH)
// H7 flash minimum write size is 256-bit (32 bytes = 8 x uint32_t).
// Buffer individual 32-bit writes until a full flash word is ready.
static uint32_t  h7FlashWriteBuf[FLASH_NB_32BITWORD_IN_FLASHWORD];
static int       h7FlashWriteBufIdx;
static uintptr_t h7FlashBlockAddr;

static uint32_t h7GetFlashSector(uint32_t addr) {
    const uint32_t bankBase = (addr >= 0x08100000U) ? 0x08100000U : 0x08000000U;
    return (addr - bankBase) / FLASH_PAGE_SIZE;
}

static uint32_t h7GetFlashBank(void) {
#if defined(DUAL_BANK)
    return ((uint32_t)&__config_start >= 0x08100000U) ? FLASH_BANK_2 : FLASH_BANK_1;
#else
    return FLASH_BANK_1;
#endif
}
#endif

void config_streamer_init(config_streamer_t *c) {
    memset(c, 0, sizeof(*c));
}

void config_streamer_start(config_streamer_t *c, uintptr_t base, int size) {
    // base must start at FLASH_PAGE_SIZE boundary
    c->address = base;
    c->size = size;
    if (!c->unlocked) {
#if !defined(EEPROM_IN_RAM) && !defined(CONFIG_IN_EXTERNAL_FLASH)
#if defined(STM32F7) || defined(STM32H7)
        HAL_FLASH_Unlock();
#elif defined(AT32F4)
        flash_unlock();
#else
        FLASH_Unlock();
#endif
#endif
        c->unlocked = true;
    }
#if defined(STM32F4)
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
#elif defined(STM32F7) || defined(STM32H7)
    // NOP
#elif defined(AT32F4)
    flash_flag_clear(FLASH_ODF_FLAG | FLASH_PRGMERR_FLAG | FLASH_EPPERR_FLAG);
#elif defined(UNIT_TEST) || defined(SIMULATOR_BUILD)
    // NOP
#else
# error "Unsupported CPU"
#endif
#if defined(STM32H7) && !defined(EEPROM_IN_RAM) && !defined(CONFIG_IN_EXTERNAL_FLASH)
    // Reset H7 flash word buffer state at start of each config save
    h7FlashWriteBufIdx = 0;
    memset(h7FlashWriteBuf, 0, sizeof(h7FlashWriteBuf));
#endif
    c->err = 0;
}

#if defined(STM32F745xx) || defined(STM32F746xx)
/*
Sector 0    0x08000000 - 0x08007FFF 32 Kbytes
Sector 1    0x08008000 - 0x0800FFFF 32 Kbytes
Sector 2    0x08010000 - 0x08017FFF 32 Kbytes
Sector 3    0x08018000 - 0x0801FFFF 32 Kbytes
Sector 4    0x08020000 - 0x0803FFFF 128 Kbytes
Sector 5    0x08040000 - 0x0807FFFF 256 Kbytes
Sector 6    0x08080000 - 0x080BFFFF 256 Kbytes
Sector 7    0x080C0000 - 0x080FFFFF 256 Kbytes
*/

static uint32_t getFLASHSectorForEEPROM(void) {
    if ((uint32_t)&__config_start <= 0x08007FFF)
        return FLASH_SECTOR_0;
    if ((uint32_t)&__config_start <= 0x0800FFFF)
        return FLASH_SECTOR_1;
    if ((uint32_t)&__config_start <= 0x08017FFF)
        return FLASH_SECTOR_2;
    if ((uint32_t)&__config_start <= 0x0801FFFF)
        return FLASH_SECTOR_3;
    if ((uint32_t)&__config_start <= 0x0803FFFF)
        return FLASH_SECTOR_4;
    if ((uint32_t)&__config_start <= 0x0807FFFF)
        return FLASH_SECTOR_5;
    if ((uint32_t)&__config_start <= 0x080BFFFF)
        return FLASH_SECTOR_6;
    if ((uint32_t)&__config_start <= 0x080FFFFF)
        return FLASH_SECTOR_7;
    // Not good
    while (1) {
        failureMode(FAILURE_FLASH_WRITE_FAILED);
    }
}

#elif defined(STM32F722xx)
/*
Sector 0    0x08000000 - 0x08003FFF 16 Kbytes
Sector 1    0x08004000 - 0x08007FFF 16 Kbytes
Sector 2    0x08008000 - 0x0800BFFF 16 Kbytes
Sector 3    0x0800C000 - 0x0800FFFF 16 Kbytes
Sector 4    0x08010000 - 0x0801FFFF 64 Kbytes
Sector 5    0x08020000 - 0x0803FFFF 128 Kbytes
Sector 6    0x08040000 - 0x0805FFFF 128 Kbytes
Sector 7    0x08060000 - 0x0807FFFF 128 Kbytes
*/

static uint32_t getFLASHSectorForEEPROM(void) {
    if ((uint32_t)&__config_start <= 0x08003FFF)
        return FLASH_SECTOR_0;
    if ((uint32_t)&__config_start <= 0x08007FFF)
        return FLASH_SECTOR_1;
    if ((uint32_t)&__config_start <= 0x0800BFFF)
        return FLASH_SECTOR_2;
    if ((uint32_t)&__config_start <= 0x0800FFFF)
        return FLASH_SECTOR_3;
    if ((uint32_t)&__config_start <= 0x0801FFFF)
        return FLASH_SECTOR_4;
    if ((uint32_t)&__config_start <= 0x0803FFFF)
        return FLASH_SECTOR_5;
    if ((uint32_t)&__config_start <= 0x0805FFFF)
        return FLASH_SECTOR_6;
    if ((uint32_t)&__config_start <= 0x0807FFFF)
        return FLASH_SECTOR_7;
    // Not good
    while (1) {
        failureMode(FAILURE_FLASH_WRITE_FAILED);
    }
}

#elif defined(STM32F4)
/*
Sector 0    0x08000000 - 0x08003FFF 16 Kbytes
Sector 1    0x08004000 - 0x08007FFF 16 Kbytes
Sector 2    0x08008000 - 0x0800BFFF 16 Kbytes
Sector 3    0x0800C000 - 0x0800FFFF 16 Kbytes
Sector 4    0x08010000 - 0x0801FFFF 64 Kbytes
Sector 5    0x08020000 - 0x0803FFFF 128 Kbytes
Sector 6    0x08040000 - 0x0805FFFF 128 Kbytes
Sector 7    0x08060000 - 0x0807FFFF 128 Kbytes
Sector 8    0x08080000 - 0x0809FFFF 128 Kbytes
Sector 9    0x080A0000 - 0x080BFFFF 128 Kbytes
Sector 10   0x080C0000 - 0x080DFFFF 128 Kbytes
Sector 11   0x080E0000 - 0x080FFFFF 128 Kbytes
*/

static uint32_t getFLASHSectorForEEPROM(void) {
    if ((uint32_t)&__config_start <= 0x08003FFF)
        return FLASH_Sector_0;
    if ((uint32_t)&__config_start <= 0x08007FFF)
        return FLASH_Sector_1;
    if ((uint32_t)&__config_start <= 0x0800BFFF)
        return FLASH_Sector_2;
    if ((uint32_t)&__config_start <= 0x0800FFFF)
        return FLASH_Sector_3;
    if ((uint32_t)&__config_start <= 0x0801FFFF)
        return FLASH_Sector_4;
    if ((uint32_t)&__config_start <= 0x0803FFFF)
        return FLASH_Sector_5;
    if ((uint32_t)&__config_start <= 0x0805FFFF)
        return FLASH_Sector_6;
    if ((uint32_t)&__config_start <= 0x0807FFFF)
        return FLASH_Sector_7;
    if ((uint32_t)&__config_start <= 0x0809FFFF)
        return FLASH_Sector_8;
    if ((uint32_t)&__config_start <= 0x080DFFFF)
        return FLASH_Sector_9;
    if ((uint32_t)&__config_start <= 0x080BFFFF)
        return FLASH_Sector_10;
    if ((uint32_t)&__config_start <= 0x080FFFFF)
        return FLASH_Sector_11;
    // Not good
    while (1) {
        failureMode(FAILURE_FLASH_WRITE_FAILED);
    }
}
#endif

static int write_word(config_streamer_t *c, uint32_t value) {
    if (c->err != 0) {
        return c->err;
    }
#if defined(EEPROM_IN_RAM)
    // RAM-based config: direct memory write, no flash erase/program needed.
    memcpy((void *)c->address, &value, sizeof(value));
    c->address += sizeof(value);
    return 0;
#elif defined(CONFIG_IN_EXTERNAL_FLASH)
    // Config lives in a partition of the same flash chip blackbox logging uses. Erase on
    // sector boundary, (re-)start a page program on page boundary, then push this word.
    {
        const uint32_t dataOffset = (uint32_t)(c->address - (uintptr_t)&eepromData[0]);

        const flashPartition_t *flashPartition = flashPartitionFindByType(FLASH_PARTITION_TYPE_CONFIG);
        const flashGeometry_t *flashGeometry = flashGetGeometry();

        const uint32_t flashStartAddress = flashPartition->startSector * flashGeometry->sectorSize;
        const uint32_t flashOverflowAddress = (flashPartition->endSector + 1) * flashGeometry->sectorSize;

        const uint32_t flashAddress = flashStartAddress + dataOffset;
        if (flashAddress + sizeof(value) > flashOverflowAddress) {
            return -3; // address is past end of partition
        }

        const bool onPageBoundary = (flashAddress % flashGeometry->pageSize == 0);
        if (onPageBoundary) {
            if (flashAddress != flashStartAddress) {
                flashPageProgramFinish();
            }
            if (flashAddress % flashGeometry->sectorSize == 0) {
                flashEraseSector(flashAddress);
            }
            flashPageProgramBegin(flashAddress, NULL);
        }

        const uint8_t *buffers[1] = { (const uint8_t *)&value };
        uint32_t bufferSizes[1] = { sizeof(value) };
        const uint32_t bytesWritten = flashPageProgramContinue(buffers, bufferSizes, 1);
        if (bytesWritten != sizeof(value)) {
            return -2;
        }
    }
#elif defined(STM32H7)
    // H7: sector erase at page boundary, then buffer into 32-byte flash words
    if (c->address % FLASH_PAGE_SIZE == 0) {
        FLASH_EraseInitTypeDef EraseInitStruct = {
            .TypeErase = FLASH_TYPEERASE_SECTORS,
            .Banks     = h7GetFlashBank(),
            .Sector    = h7GetFlashSector(c->address),
            .NbSectors = 1
        };
        uint32_t SECTORError;
        const HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&EraseInitStruct, &SECTORError);
        if (status != HAL_OK) {
            return -1;
        }
    }
    // Capture the base address of this 32-byte flash word on first word of the block
    if (h7FlashWriteBufIdx == 0) {
        if ((c->address & 31U) != 0U) {
            return -3; // FLASHWORD address must be 32-byte aligned
        }
        h7FlashBlockAddr = c->address;
    }
    h7FlashWriteBuf[h7FlashWriteBufIdx++] = value;
    // Write when the 32-byte buffer is full
    if (h7FlashWriteBufIdx == (int)ARRAYLEN(h7FlashWriteBuf)) {
        const HAL_StatusTypeDef status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, h7FlashBlockAddr, (uint32_t)h7FlashWriteBuf);
        if (status != HAL_OK) {
            return -2;
        }
        h7FlashWriteBufIdx = 0;
        memset(h7FlashWriteBuf, 0, sizeof(h7FlashWriteBuf));
    }
#elif defined(STM32F7)
    if (c->address % FLASH_PAGE_SIZE == 0) {
        FLASH_EraseInitTypeDef EraseInitStruct = {
            .TypeErase     = FLASH_TYPEERASE_SECTORS,
            .VoltageRange  = FLASH_VOLTAGE_RANGE_3, // 2.7-3.6V
            .NbSectors     = 1
        };
        EraseInitStruct.Sector = getFLASHSectorForEEPROM();
        uint32_t SECTORError;
        const HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&EraseInitStruct, &SECTORError);
        if (status != HAL_OK) {
            return -1;
        }
    }
    const HAL_StatusTypeDef status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, c->address, value);
    if (status != HAL_OK) {
        return -2;
    }
#elif defined(AT32F4)
    if (c->address % FLASH_PAGE_SIZE == 0) {
        const flash_status_type status = flash_sector_erase(c->address);
        if (status != FLASH_OPERATE_DONE) {
            return -1;
        }
    }
    const flash_status_type status = flash_word_program(c->address, value);
    if (status != FLASH_OPERATE_DONE) {
        return -2;
    }
#else
    if (c->address % FLASH_PAGE_SIZE == 0) {
#if defined(STM32F4)
        const FLASH_Status status = FLASH_EraseSector(getFLASHSectorForEEPROM(), VoltageRange_3); //0x08080000 to 0x080A0000
#else
        const FLASH_Status status = FLASH_ErasePage(c->address);
#endif
        if (status != FLASH_COMPLETE) {
            return -1;
        }
    }
    const FLASH_Status status = FLASH_ProgramWord(c->address, value);
    if (status != FLASH_COMPLETE) {
        return -2;
    }
#endif
    c->address += sizeof(value);
    return 0;
}

int config_streamer_write(config_streamer_t *c, const uint8_t *p, uint32_t size) {
    for (const uint8_t *pat = p; pat != (uint8_t*)p + size; pat++) {
        c->buffer.b[c->at++] = *pat;
        if (c->at == sizeof(c->buffer)) {
            c->err = write_word(c, c->buffer.w);
            c->at = 0;
        }
    }
    return c->err;
}

int config_streamer_status(config_streamer_t *c) {
    return c->err;
}

int config_streamer_flush(config_streamer_t *c) {
    if (c->at != 0) {
        memset(c->buffer.b + c->at, 0, sizeof(c->buffer) - c->at);
        c->err = write_word(c, c->buffer.w);
        c->at = 0;
    }
#if defined(STM32H7) && !defined(EEPROM_IN_RAM) && !defined(CONFIG_IN_EXTERNAL_FLASH)
    // Flush any partial 32-byte flash word that hasn't been written yet
    if (h7FlashWriteBufIdx > 0) {
        if (c->err == 0) {
            memset(h7FlashWriteBuf + h7FlashWriteBufIdx, 0, (ARRAYLEN(h7FlashWriteBuf) - h7FlashWriteBufIdx) * sizeof(uint32_t));
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, h7FlashBlockAddr, (uint32_t)h7FlashWriteBuf) != HAL_OK) {
                c->err = -2;
            }
        }
        h7FlashWriteBufIdx = 0;
    }
#endif
    return c->err;
}

int config_streamer_finish(config_streamer_t *c) {
    if (c->unlocked) {
#if defined(CONFIG_IN_EXTERNAL_FLASH)
        flashFlush();
#elif !defined(EEPROM_IN_RAM)
#if defined(STM32F7) || defined(STM32H7)
        HAL_FLASH_Lock();
#elif defined(AT32F4)
        flash_lock();
#else
        FLASH_Lock();
#endif
#endif
        c->unlocked = false;
    }
    return c->err;
}
