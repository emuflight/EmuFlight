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

// Pit mode on a target with a chip power pin: the chip is powered off while pit mode is on.
// The stubs record the chip calls, so the tests check what reaches the chip.
static int enableCount;
static int disableCount;
static int lastRFPower;
static int rfPowerCount;
static int lastFrequency;
// Power a caller stored with a pit request; -1 means the stored power equals the device power.
static int storedPower;

static vtxDevice_t *freshDevice(void)
{
    armingFlags = 0;
    storedPower = -1;
    EXPECT_TRUE(vtxRTC6705Init());
    vtxDevice_t *device = vtxCommonDevice();
    // Same state for every test: pit off, power index 0 (chip off).
    vtxCommonSetPitMode(device, 0);
    vtxCommonSetPowerByIndex(device, 0);
    device->band = 0;
    device->channel = 0;
    device->frequency = 0;
    enableCount = 0;
    disableCount = 0;
    lastRFPower = -1;
    rfPowerCount = 0;
    lastFrequency = -1;
    return device;
}

static uint8_t pitState(const vtxDevice_t *device)
{
    uint8_t pit = 0xFF;
    EXPECT_TRUE(vtxCommonGetPitMode(device, &pit));
    return pit;
}

TEST(VtxRtc6705PitTest, PitOnDisablesChipAndReportsOn)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 2);
    enableCount = 0;
    disableCount = 0;

    vtxCommonSetPitMode(device, 1);

    EXPECT_EQ(1, pitState(device));
    EXPECT_EQ(1, disableCount);
    EXPECT_EQ(0, enableCount);
}

TEST(VtxRtc6705PitTest, PitOffPowersChipOnAndAppliesSavedSettings)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 2);
    vtxCommonSetBandAndChannel(device, 1, 1);
    vtxCommonSetPitMode(device, 1);
    enableCount = 0;
    lastRFPower = -1;
    lastFrequency = -1;

    vtxCommonSetPitMode(device, 0);

    EXPECT_EQ(0, pitState(device));
    EXPECT_EQ(1, enableCount);
    EXPECT_EQ(2, lastRFPower);
    EXPECT_EQ(vtx58frequencyTable[0][0], lastFrequency);
}

// A direct frequency request (band 0) replaces the band and channel frequency: pit mode must keep it.
TEST(VtxRtc6705PitTest, PitOffKeepsDirectFrequency)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 2);
    vtxCommonSetBandAndChannel(device, 1, 1);
    vtxCommonSetFrequency(device, 5800);
    vtxCommonSetPitMode(device, 1);
    lastFrequency = -1;

    vtxCommonSetPitMode(device, 0);

    EXPECT_EQ(5800, lastFrequency);
}

// While armed the chip stays as it is: pit changes would cut the video and the power-on delay stalls the scheduler.
TEST(VtxRtc6705PitTest, PitChangesAreIgnoredWhileArmed)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 2);
    enableCount = 0;
    disableCount = 0;

    armingFlags = ARMED;
    vtxCommonSetPitMode(device, 1);
    EXPECT_EQ(0, pitState(device));
    EXPECT_EQ(0, disableCount);

    armingFlags = 0;
    vtxCommonSetPitMode(device, 1);
    EXPECT_EQ(1, pitState(device));

    armingFlags = ARMED;
    vtxCommonSetPitMode(device, 0);
    EXPECT_EQ(1, pitState(device));
    EXPECT_EQ(0, enableCount);

    armingFlags = 0;
    vtxCommonSetPitMode(device, 0);
    EXPECT_EQ(0, pitState(device));
    EXPECT_EQ(1, enableCount);
}

TEST(VtxRtc6705PitTest, RepeatedPitCallsAreIdempotent)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 1);
    enableCount = 0;
    disableCount = 0;

    vtxCommonSetPitMode(device, 1);
    vtxCommonSetPitMode(device, 1);
    EXPECT_EQ(1, disableCount);

    vtxCommonSetPitMode(device, 0);
    vtxCommonSetPitMode(device, 0);
    EXPECT_EQ(1, enableCount);
}

// Power index 0 is the user's off setting: ending pit mode must not power the chip on.
TEST(VtxRtc6705PitTest, PitOffKeepsChipOffWhenPowerIndexIsZero)
{
    vtxDevice_t *device = freshDevice();

    vtxCommonSetPitMode(device, 1);
    vtxCommonSetPitMode(device, 0);

    EXPECT_EQ(0, pitState(device));
    EXPECT_EQ(0, enableCount);
    EXPECT_EQ(0, rfPowerCount);
}

// A power change during pit mode is saved and applies when pit mode ends.
TEST(VtxRtc6705PitTest, PowerChangeDuringPitModeDoesNotPowerChipOn)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPitMode(device, 1);

    vtxCommonSetPowerByIndex(device, 2);

    EXPECT_EQ(0, enableCount);
    EXPECT_EQ(0, rfPowerCount);
    uint8_t index = 0xFF;
    EXPECT_TRUE(vtxCommonGetPowerIndex(device, &index));
    EXPECT_EQ(2, index);

    vtxCommonSetPitMode(device, 0);
    EXPECT_EQ(1, enableCount);
    EXPECT_EQ(2, lastRFPower);
}

TEST(VtxRtc6705PitTest, PowerChangeOnPoweredChipDuringPitModeIsOnlySaved)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 1);
    vtxCommonSetPitMode(device, 1);
    rfPowerCount = 0;

    vtxCommonSetPowerByIndex(device, 2);

    EXPECT_EQ(0, rfPowerCount);
    vtxCommonSetPitMode(device, 0);
    EXPECT_EQ(2, lastRFPower);
}

TEST(VtxRtc6705PitTest, PowerOffSetBeforePitOffNeverPowersChipOn)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 2);
    vtxCommonSetPitMode(device, 1);
    enableCount = 0;

    // CMS exit order when the user selects POWER=OFF and PIT=OFF together.
    vtxCommonSetPowerByIndex(device, 0);
    vtxCommonSetPitMode(device, 0);

    EXPECT_EQ(0, enableCount);
    EXPECT_EQ(0, pitState(device));
}

TEST(VtxRtc6705PitTest, PowerOffStoredWithPitOffNeverPowersChipOn)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 2);
    vtxCommonSetPitMode(device, 1);
    enableCount = 0;

    // MSP and Spektrum store the new power, then request pit off: the device still holds power 2.
    storedPower = 0;
    vtxCommonSetPitMode(device, 0);

    EXPECT_EQ(0, enableCount);
    EXPECT_EQ(0, device->powerIndex);
    EXPECT_EQ(0, pitState(device));
}

TEST(VtxRtc6705PitTest, NewPowerStoredWithPitOffApplies)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 1);
    vtxCommonSetPitMode(device, 1);
    enableCount = 0;

    storedPower = 2;
    vtxCommonSetPitMode(device, 0);

    EXPECT_EQ(1, enableCount);
    EXPECT_EQ(2, lastRFPower);
    EXPECT_EQ(2, device->powerIndex);
}

TEST(VtxRtc6705PitTest, PowerIndexAtThePowerCountAppliesTheHighestLevel)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 1);
    vtxCommonSetPitMode(device, 1);
    enableCount = 0;

    // A target default or an old setting of 3 (the count itself) must not leave the chip off: pit exit applies the highest level.
    storedPower = VTX_RTC6705_POWER_COUNT;
    vtxCommonSetPitMode(device, 0);

    EXPECT_EQ(VTX_RTC6705_POWER_COUNT - 1, device->powerIndex);
    EXPECT_EQ(VTX_RTC6705_POWER_COUNT - 1, lastRFPower);
    EXPECT_EQ(1, enableCount);
}

TEST(VtxRtc6705PitTest, PowerIndexAtThePowerCountPowersTheChipOnAtTheHighestLevel)
{
    vtxDevice_t *device = freshDevice();
    vtxCommonSetPowerByIndex(device, 0);
    enableCount = 0;

    // Target default 3 after a config reset: the chip starts off and must come on.
    vtxCommonSetPowerByIndex(device, VTX_RTC6705_POWER_COUNT);

    EXPECT_EQ(1, enableCount);
    EXPECT_EQ(VTX_RTC6705_POWER_COUNT - 1, device->powerIndex);
    EXPECT_EQ(VTX_RTC6705_POWER_COUNT - 1, lastRFPower);
}

TEST(VtxRtc6705PitTest, PowerOnIsIgnoredAndPowerOffAppliesWhileArmed)
{
    vtxDevice_t *device = freshDevice();

    // Chip off, armed: power on would wait VTX_RTC6705_BOOT_DELAY.
    armingFlags = ARMED;
    vtxCommonSetPowerByIndex(device, 2);
    EXPECT_EQ(0, enableCount);
    EXPECT_EQ(0, device->powerIndex);

    // Chip on, armed: an explicit power off request applies.
    armingFlags = 0;
    vtxCommonSetPowerByIndex(device, 2);
    EXPECT_EQ(1, enableCount);
    armingFlags = ARMED;
    disableCount = 0;
    vtxCommonSetPowerByIndex(device, 0);
    EXPECT_EQ(1, disableCount);
    EXPECT_EQ(0, device->powerIndex);

    // Level change on a powered chip stays allowed in flight.
    armingFlags = 0;
    vtxCommonSetPowerByIndex(device, 2);
    armingFlags = ARMED;
    rfPowerCount = 0;
    vtxCommonSetPowerByIndex(device, 1);
    EXPECT_EQ(1, rfPowerCount);
    EXPECT_EQ(1, lastRFPower);
}

extern "C" {
uint8_t armingFlags;
vtxSettingsConfig_t vtxGetEffectiveSettings(void)
{
    vtxSettingsConfig_t settings = {};
    settings.power = (storedPower >= 0) ? storedPower : vtxCommonDevice()->powerIndex;
    return settings;
}
// Stubs for the chip driver and timing.
void rtc6705SetFrequency(uint16_t frequency) { lastFrequency = frequency; }
void rtc6705SetRFPower(uint8_t power) { lastRFPower = power; rfPowerCount++; }
void rtc6705Disable(void) { disableCount++; }
void rtc6705Enable(void) { enableCount++; }
void delay(uint32_t) {}
}
