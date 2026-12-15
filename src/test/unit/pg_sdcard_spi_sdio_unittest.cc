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

// Compiles the real pg/sdcard.c: SPI instance with chip-select and a valid device, also built with SDIO: SPI takes precedence

extern "C" {

#include "platform.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/sdcard.h"

SPIDevice spiDeviceByInstance(SPI_TypeDef *)
{
    return SPIDEV_3;
}

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

TEST(PgSdcardSpiSdioUnittest, ResetSelectsExpectedMode)
{
    pgResetAll();
    EXPECT_EQ(sdcardConfig()->mode, SDCARD_MODE_SPI);
}
