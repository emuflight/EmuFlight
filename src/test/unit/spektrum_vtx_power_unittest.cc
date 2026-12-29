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
 */

#include <stdint.h>

extern "C" {
    #include "platform.h"

    #include "drivers/vtx_common.h"
    #include "drivers/vtx_rtc6705.h"
    #include "io/vtx.h"
    #include "io/spektrum_vtx_control.h"

    uint8_t convertSpektrumVtxPowerIndex(uint8_t sPower);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// This build defines neither a power pin nor dynamic power: index 0 cannot switch the chip off.
static_assert(VTX_RTC6705_MIN_POWER == 1, "the test assumes the no-pin minimum");

static vtxDevType_e rtc6705Type(const vtxDevice_t *) { return VTXDEV_RTC6705; }
static const vtxVTable_t vTable = {
    .process = NULL,
    .getDeviceType = rtc6705Type,
    .isReady = NULL,
    .setBandAndChannel = NULL,
    .setPowerByIndex = NULL,
    .setPitMode = NULL,
    .setFrequency = NULL,
    .getBandAndChannel = NULL,
    .getPowerIndex = NULL,
    .getPitMode = NULL,
    .getFrequency = NULL,
};
static vtxDevice_t device = {
    .vTable = &vTable,
    .capability = { .bandCount = 0, .channelCount = 0, .powerCount = VTX_RTC6705_POWER_COUNT, .filler = 0 },
    .frequencyTable = NULL,
    .bandNames = NULL,
    .channelNames = NULL,
    .powerNames = NULL,
    .frequency = 0,
    .band = 0,
    .channel = 0,
    .powerIndex = 0,
    .pitMode = 0
};

static void registerRtc6705(void)
{
    vtxCommonSetDevice(&device);
}

TEST(SpektrumVtxPowerTest, OffAndLowestLevelMapToTheMinimumOnABuildWithoutAPowerPin)
{
    registerRtc6705();
    // Spektrum power 0 (off) and 1 (up to 14 mW) map to device index 0 in the table.
    EXPECT_EQ(VTX_RTC6705_MIN_POWER, convertSpektrumVtxPowerIndex(SPEKTRUM_VTX_POWER_OFF));
    EXPECT_EQ(VTX_RTC6705_MIN_POWER, convertSpektrumVtxPowerIndex(SPEKTRUM_VTX_POWER_14));
}

TEST(SpektrumVtxPowerTest, HigherLevelsKeepTheirMapping)
{
    registerRtc6705();
    EXPECT_EQ(VTX_6705_POWER_25, convertSpektrumVtxPowerIndex(SPEKTRUM_VTX_POWER_25));
    EXPECT_EQ(VTX_6705_POWER_200, convertSpektrumVtxPowerIndex(SPEKTRUM_VTX_POWER_299));
    EXPECT_EQ(VTX_6705_POWER_200, convertSpektrumVtxPowerIndex(SPEKTRUM_VTX_POWER_MAN));
}


extern "C" {
vtxSettingsConfig_t vtxSettingsConfig_System = {};
void saveConfigAndNotify(void) {}
uint16_t vtx58_Bandchan2Freq(const uint8_t, const uint8_t) { return 0; }
}
