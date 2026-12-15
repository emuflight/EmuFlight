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
 */

#include <stdint.h>
#include <stdlib.h>

extern "C" {
#include "interface/msp_compass.h"
}

#include "gtest/gtest.h"

static const int kLimit = 1800;   // the CLI range, degrees * 10 (MAG_DECLINATION_MAX in compass.h)

// Spec: stored is degrees * 10 (compass.h); MSP is decimal degrees * 100.
TEST(MspCompassTest, StoredTenthsBecomeHundredths)
{
    EXPECT_EQ(mspCompassDeclinationFromStored(0), 0);
    EXPECT_EQ(mspCompassDeclinationFromStored(-66), -660);      // -6.6 degrees
    EXPECT_EQ(mspCompassDeclinationFromStored(66), 660);
    EXPECT_EQ(mspCompassDeclinationFromStored(-11), -110);      // -1.1 degrees
    EXPECT_EQ(mspCompassDeclinationFromStored(1800), 18000);
    EXPECT_EQ(mspCompassDeclinationFromStored(-1800), -18000);
}

TEST(MspCompassTest, MspHundredthsRoundToTheNearestTenth)
{
    EXPECT_EQ(mspCompassDeclinationToStored(0, kLimit), 0);
    EXPECT_EQ(mspCompassDeclinationToStored(-112, kLimit), -11);        // -1.12 degrees (the Configurator value)
    EXPECT_EQ(mspCompassDeclinationToStored(-115, kLimit), -12);        // halves round away from zero
    EXPECT_EQ(mspCompassDeclinationToStored(115, kLimit), 12);
    EXPECT_EQ(mspCompassDeclinationToStored(-4, kLimit), 0);            // below 0.05 degrees
    EXPECT_EQ(mspCompassDeclinationToStored(-5, kLimit), -1);
    EXPECT_EQ(mspCompassDeclinationToStored(18000, kLimit), 1800);
}

// A client value outside the CLI range is held to it (the CLI has the same limit).
TEST(MspCompassTest, MspValuesOutsideTheRangeAreClamped)
{
    EXPECT_EQ(mspCompassDeclinationToStored(18001, kLimit), 1800);
    EXPECT_EQ(mspCompassDeclinationToStored(32767, kLimit), 1800);
    EXPECT_EQ(mspCompassDeclinationToStored(-18001, kLimit), -1800);
    EXPECT_EQ(mspCompassDeclinationToStored(-32768, kLimit), -1800);
}

// Every stored value survives stored -> MSP -> stored.
TEST(MspCompassTest, EveryStoredValueRoundTrips)
{
    for (int stored = -kLimit; stored <= kLimit; stored++) {
        EXPECT_EQ(mspCompassDeclinationToStored(mspCompassDeclinationFromStored((int16_t)stored), kLimit), stored) << stored;
    }
}
