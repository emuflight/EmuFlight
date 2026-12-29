/*
 * This file is part of EmuFlight. It is derived from Betaflight.
 *
 * EmuFlight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * EmuFlight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty
 * of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>

extern "C" {
    #include "platform.h"

    #include "drivers/vtx_common.h"
    #include "io/vtx_rtc6705.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// A target without a chip power pin has no pit mode: the chip cannot be switched off. The getter
// must report "off" and succeed, so a caller that needs all VTX values (Spektrum telemetry) gets
// the other fields too.
TEST(VtxRtc6705IoTest, PitModeIsReportedOff)
{
    ASSERT_TRUE(vtxRTC6705Init());
    const vtxDevice_t *device = vtxCommonDevice();
    ASSERT_NE(nullptr, device);

    uint8_t pit = 0xFF;
    EXPECT_TRUE(vtxCommonGetPitMode(device, &pit));
    EXPECT_EQ(0, pit);
}

TEST(VtxRtc6705IoTest, PitModeStaysOffAfterSet)
{
    ASSERT_TRUE(vtxRTC6705Init());
    vtxDevice_t *device = vtxCommonDevice();
    ASSERT_NE(nullptr, device);

    vtxCommonSetPitMode(device, 1);

    uint8_t pit = 0xFF;
    EXPECT_TRUE(vtxCommonGetPitMode(device, &pit));
    EXPECT_EQ(0, pit);
}

extern "C" {
// Stubs for the chip driver and timing: the tests read the common VTX interface only.
void rtc6705SetFrequency(uint16_t) {}
void rtc6705SetRFPower(uint8_t) {}
void rtc6705Disable(void) {}
void rtc6705Enable(void) {}
void delay(uint32_t) {}
}
