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

// A soft-SPI register write busy-waits about 51 ms, so the power setter ignores level changes while armed.
static int rfPowerCount;
static int lastRFPower;
static int disableCount;

static vtxDevice_t *freshDevice(void)
{
    armingFlags = 0;
    vtxSettingsConfigMutable()->lowPowerDisarm = 0;
    vtxSettingsConfigMutable()->power = 1;
    EXPECT_TRUE(vtxRTC6705Init());
    vtxDevice_t *device = vtxCommonDevice();
    vtxCommonSetPowerByIndex(device, 1);
    rfPowerCount = 0;
    disableCount = 0;
    lastRFPower = -1;
    return device;
}

TEST(VtxRtc6705SoftSpiArmedTest, LevelChangeIsIgnoredWhileArmed)
{
    vtxDevice_t *device = freshDevice();

    armingFlags = ARMED;
    vtxCommonSetPowerByIndex(device, 2);

    EXPECT_EQ(0, rfPowerCount);
    EXPECT_EQ(1, device->powerIndex);
}

TEST(VtxRtc6705SoftSpiArmedTest, LevelChangeAppliesWhenDisarmed)
{
    vtxDevice_t *device = freshDevice();

    vtxCommonSetPowerByIndex(device, 2);

    EXPECT_EQ(1, rfPowerCount);
    EXPECT_EQ(2, lastRFPower);
    EXPECT_EQ(2, device->powerIndex);
}

TEST(VtxRtc6705SoftSpiArmedTest, FlightPowerAppliesAtArmingWithLowPowerOnDisarm)
{
    vtxDevice_t *device = freshDevice();
    vtxSettingsConfigMutable()->lowPowerDisarm = 1;
    vtxSettingsConfigMutable()->power = 2;
    vtxCommonProcess(device, 0);

    // The shared loop writes the flight power once after arming.
    armingFlags = ARMED;
    vtxCommonSetPowerByIndex(device, 2);

    EXPECT_EQ(1, rfPowerCount);
    EXPECT_EQ(2, device->powerIndex);
    EXPECT_EQ(2, lastRFPower);
}

TEST(VtxRtc6705SoftSpiArmedTest, FlightPowerChangeIsIgnoredAfterTheArmingWrite)
{
    vtxDevice_t *device = freshDevice();
    vtxSettingsConfigMutable()->lowPowerDisarm = 1;
    vtxSettingsConfigMutable()->power = 2;
    vtxCommonProcess(device, 0);
    armingFlags = ARMED;
    vtxCommonSetPowerByIndex(device, 2);
    EXPECT_EQ(1, rfPowerCount);

    // An aux power change in flight must not reach the 51 ms register write.
    vtxCommonSetPowerByIndex(device, 1);
    EXPECT_EQ(1, rfPowerCount);
    EXPECT_EQ(2, device->powerIndex);
}

TEST(VtxRtc6705SoftSpiArmedTest, AuxPowerChangeAtGroundPowerIsIgnoredWhileArmed)
{
    vtxDevice_t *device = freshDevice();
    vtxSettingsConfigMutable()->lowPowerDisarm = 1;
    // Flight power equals the ground power: arming needs no write.
    vtxCommonProcess(device, 0);
    armingFlags = ARMED;

    // An aux power change in flight must not run the 51 ms register write.
    vtxCommonSetPowerByIndex(device, 2);

    EXPECT_EQ(0, rfPowerCount);
    EXPECT_EQ(1, device->powerIndex);
}

TEST(VtxRtc6705SoftSpiArmedTest, PowerOffAppliesWhileArmedWithoutRegisterWrite)
{
    vtxDevice_t *device = freshDevice();

    // Low power on disarm off: the off request must still pass, and a disabled chip needs no 51 ms register write.
    armingFlags = ARMED;
    vtxCommonSetPowerByIndex(device, 0);

    EXPECT_EQ(1, disableCount);
    EXPECT_EQ(0, rfPowerCount);
    EXPECT_EQ(0, device->powerIndex);
}

TEST(VtxRtc6705SoftSpiArmedTest, SameLevelWhileArmedKeepsState)
{
    vtxDevice_t *device = freshDevice();

    armingFlags = ARMED;
    vtxCommonSetPowerByIndex(device, 1);

    EXPECT_EQ(0, rfPowerCount);
    EXPECT_EQ(1, device->powerIndex);
}

extern "C" {
uint8_t armingFlags;
vtxSettingsConfig_t vtxSettingsConfig_System;
vtxSettingsConfig_t vtxGetEffectiveSettings(void) { return vtxSettingsConfig_System; }
void rtc6705SetFrequency(uint16_t) {}
void rtc6705SetRFPower(uint8_t power) { lastRFPower = power; rfPowerCount++; }
void rtc6705Disable(void) { disableCount++; }
void rtc6705Enable(void) {}
void delay(uint32_t) {}
}
