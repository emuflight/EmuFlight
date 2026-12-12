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

#include "platform.h"

#ifdef USE_SDCARD

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "sdcard.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/dma.h"

PG_REGISTER_WITH_RESET_FN(sdcardConfig_t, sdcardConfig, PG_SDCARD_CONFIG, 3);

void pgResetFn_sdcardConfig(sdcardConfig_t *config) {
    config->mode = SDCARD_MODE_NONE;
    config->device = 0;
#ifdef USE_SDCARD_SDIO
    config->mode = SDCARD_MODE_SDIO;
#endif
#ifdef SDCARD_DETECT_PIN
    config->cardDetectTag = IO_TAG(SDCARD_DETECT_PIN);
#else
    config->cardDetectTag = IO_TAG_NONE;
#endif
#ifdef SDCARD_SPI_CS_PIN
    config->chipSelectTag = IO_TAG(SDCARD_SPI_CS_PIN);
#else
    config->chipSelectTag = IO_TAG_NONE;
#endif
#ifdef SDCARD_DETECT_INVERTED
    config->cardDetectInverted = 1;
#else
    config->cardDetectInverted = 0;
#endif
#ifdef SDCARD_SPI_INSTANCE
    const SPIDevice spidevice = spiDeviceByInstance(SDCARD_SPI_INSTANCE);
    config->device = SPI_DEV_TO_CFG(spidevice); // spiSetBusInstance() takes a 1-based id
    if (spidevice != SPIINVALID && config->chipSelectTag) {
        config->mode = SDCARD_MODE_SPI;
    }
#endif
}
#endif
