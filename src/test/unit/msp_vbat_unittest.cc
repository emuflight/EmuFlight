/*
 * This file is part of EmuFlight.
 *
 * EmuFlight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * EmuFlight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <csetjmp>
#include <stdint.h>
#include <stdbool.h>

extern "C" {
#include "platform.h"

#include "drivers/system.h"
#include "fc/runtime_config.h"
#include "interface/msp_reboot.h"
#include "interface/msp_protocol.h"
#include "interface/msp.h"
#include "common/time.h"
#include "common/streambuf.h"
#include "drivers/serial.h"
#include "sensors/battery.h"

uint16_t testMspVbatFromLegacy(uint16_t stored, uint8_t legacy);

static uint32_t testMillis = 0;
uint32_t millis(void) { return testMillis; }
bool isSerialTransmitBufferEmpty(const serialPort_t *) { return true; }
void serialWrite(serialPort_t *, uint8_t) {}
void stopPwmAllMotors(void) {}
void systemReset(void) {}
void systemResetToBootloader(bootloaderRequestType_e) {}
}

#include "gtest/gtest.h"

// A client that sends 0.1V steps must not rewrite a finer stored 0.01V value that rounds to the same step.
TEST(MspVbatTest, LegacyEchoKeepsFinerStoredValue)
{
    EXPECT_EQ(345, testMspVbatFromLegacy(345, 35));
    EXPECT_EQ(344, testMspVbatFromLegacy(344, 34));
    EXPECT_EQ(350, testMspVbatFromLegacy(350, 35));
}

TEST(MspVbatTest, LegacyChangeIsAppliedInTenths)
{
    EXPECT_EQ(360, testMspVbatFromLegacy(345, 36));
    EXPECT_EQ(350, testMspVbatFromLegacy(344, 35)); // 3.44V rounds to 3.4V, so 3.5V is a change
    EXPECT_EQ(330, testMspVbatFromLegacy(350, 33));
}

TEST(MspVbatTest, LegacyValueIsClampedToTheCliRange)
{
    EXPECT_EQ(VBAT_CELL_VOTAGE_RANGE_MIN, testMspVbatFromLegacy(350, 0));
    EXPECT_EQ(VBAT_CELL_VOTAGE_RANGE_MAX, testMspVbatFromLegacy(350, 255));
    EXPECT_EQ(100, VBAT_CELL_VOTAGE_RANGE_MIN);
    EXPECT_EQ(500, VBAT_CELL_VOTAGE_RANGE_MAX);
}
