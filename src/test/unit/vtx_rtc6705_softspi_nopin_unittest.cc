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
    #include "fc/runtime_config.h"
    #include "io/vtx.h"
    #include "io/vtx_rtc6705.h"
    #include "io/vtx_string.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Without a power pin, power index 0 is the lowest level and writes the register: the armed guard holds it back.
static int rfPowerCount;
static int lastRFPower;

static vtxDevice_t *freshDevice(void)
{
    armingFlags = 0;
    vtxSettingsConfigMutable()->lowPowerDisarm = 0;
    EXPECT_TRUE(vtxRTC6705Init());
    vtxDevice_t *device = vtxCommonDevice();
    vtxCommonSetPowerByIndex(device, 2);
    rfPowerCount = 0;
    lastRFPower = -1;
    return device;
}

TEST(VtxRtc6705SoftSpiNoPinTest, PowerIndexZeroIsIgnoredWhileArmed)
{
    vtxDevice_t *device = freshDevice();

    armingFlags = ARMED;
    vtxCommonSetPowerByIndex(device, 0);

    EXPECT_EQ(0, rfPowerCount);
    EXPECT_EQ(2, device->powerIndex);
}

TEST(VtxRtc6705SoftSpiNoPinTest, PowerIndexZeroAppliesLowestLevelWhenDisarmed)
{
    vtxDevice_t *device = freshDevice();

    vtxCommonSetPowerByIndex(device, 0);

    EXPECT_EQ(1, rfPowerCount);
    EXPECT_EQ(1, device->powerIndex);
}

TEST(VtxRtc6705SoftSpiNoPinTest, RepeatedRequestForTheLowestLevelWritesOnce)
{
    vtxDevice_t *device = freshDevice();

    vtxCommonSetPowerByIndex(device, 0);
    EXPECT_EQ(1, rfPowerCount);
    EXPECT_EQ(1, device->powerIndex);

    // The shared loop asks again while the stored setting stays 0: no further register write, disarmed or armed.
    vtxCommonSetPowerByIndex(device, 0);
    vtxSettingsConfigMutable()->lowPowerDisarm = 1;
    armingFlags = ARMED;
    vtxCommonSetPowerByIndex(device, 0);
    EXPECT_EQ(1, rfPowerCount);
}

TEST(VtxRtc6705SoftSpiNoPinTest, IndexAtThePowerCountAppliesTheHighestLevelOnce)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 1);
    rfPowerCount = 0;

    // A setting stored before the range was enforced (target default 3) applies the highest level.
    vtxCommonSetPowerByIndex(device, VTX_RTC6705_POWER_COUNT);
    EXPECT_EQ(1, rfPowerCount);
    EXPECT_EQ(VTX_RTC6705_POWER_COUNT - 1, lastRFPower);
    EXPECT_EQ(VTX_RTC6705_POWER_COUNT - 1, device->powerIndex);

    vtxCommonSetPowerByIndex(device, VTX_RTC6705_POWER_COUNT);
    EXPECT_EQ(1, rfPowerCount);
}

extern "C" {
uint8_t armingFlags;
vtxSettingsConfig_t vtxSettingsConfig_System;
vtxSettingsConfig_t vtxGetEffectiveSettings(void) { return vtxSettingsConfig_System; }
uint8_t vtxGetArmingPower(void) { return 1; }
void rtc6705SetFrequency(uint16_t) {}
void rtc6705SetRFPower(uint8_t power) { lastRFPower = power; rfPowerCount++; }
void rtc6705Disable(void) {}
void rtc6705Enable(void) {}
void delay(uint32_t) {}
}
