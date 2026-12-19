/*
 * This file is part of EmuFlight.
 *
 * EmuFlight is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * EmuFlight is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// The build defines ELRS_UID_BYTES from the binding phrase; the parameter group default must carry it.
#include <stdint.h>

extern "C" {
    #include "platform.h"
    #include "drivers/io.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx_spi_expresslrs.h"

    extern const rxExpressLrsSpiConfig_t pgResetTemplate_rxExpressLrsSpiConfig;
}

#include "gtest/gtest.h"

TEST(ExpressLrsUidDefaultTest, BuildDefinedUidIsTheDefault)
{
    const uint8_t want[6] = {1, 2, 3, 4, 5, 6};
    for (int i = 0; i < 6; i++) {
        EXPECT_EQ(want[i], pgResetTemplate_rxExpressLrsSpiConfig.UID[i]);
    }
}
