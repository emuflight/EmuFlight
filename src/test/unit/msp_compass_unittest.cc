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

// Spec: stored is [sign]dddmm (compass.h); MSP is decimal degrees * 100.
TEST(MspCompassTest, StoredDegreesMinutesBecomeHundredths)
{
    EXPECT_EQ(mspCompassDeclinationFromStored(0), 0);
    EXPECT_EQ(mspCompassDeclinationFromStored(-637), -662);     // -6 deg 37 min = -6.617
    EXPECT_EQ(mspCompassDeclinationFromStored(637), 662);
    EXPECT_EQ(mspCompassDeclinationFromStored(-11000), -11000); // -110 deg 00 min
    EXPECT_EQ(mspCompassDeclinationFromStored(-30), -50);       // -0 deg 30 min = -0.5
    EXPECT_EQ(mspCompassDeclinationFromStored(18000), 18000);
    EXPECT_EQ(mspCompassDeclinationFromStored(-18000), -18000);
}

TEST(MspCompassTest, MspHundredthsBecomeDegreesMinutes)
{
    EXPECT_EQ(mspCompassDeclinationToStored(0), 0);
    EXPECT_EQ(mspCompassDeclinationToStored(-662), -637);
    EXPECT_EQ(mspCompassDeclinationToStored(-11000), -11000);
    EXPECT_EQ(mspCompassDeclinationToStored(-50), -30);
    EXPECT_EQ(mspCompassDeclinationToStored(99), 59);           // 0.99 deg = 59.4 min, never 60
    EXPECT_EQ(mspCompassDeclinationToStored(18000), 18000);
}

TEST(MspCompassTest, EveryValidStoredValueRoundTrips)
{
    for (int deg = -180; deg <= 180; deg++) {
        for (int min = 0; min < 60; min++) {
            const int stored = (deg < 0 ? -1 : 1) * (abs(deg) * 100 + min);
            if (abs(stored) > 18000) continue;
            EXPECT_EQ(mspCompassDeclinationToStored(mspCompassDeclinationFromStored((int16_t)stored)), stored) << stored;
        }
    }
}

// Stored -1 to -59 minutes (no degrees) keep their sign; the loop above only builds positive values for degree 0.
TEST(MspCompassTest, NegativeSubDegreeValuesRoundTrip)
{
    for (int min = 1; min < 60; min++) {
        EXPECT_EQ(mspCompassDeclinationToStored(mspCompassDeclinationFromStored((int16_t)-min)), -min) << min;
        EXPECT_LT(mspCompassDeclinationFromStored((int16_t)-min), 0) << min;
    }
}
