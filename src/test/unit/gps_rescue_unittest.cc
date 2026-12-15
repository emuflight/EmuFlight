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

#include <stdint.h>
#include <stdbool.h>

extern "C" {
    #include "platform.h"

    #include "common/axis.h"
    #include "fc/runtime_config.h"
    #include "flight/gps_rescue.h"
    #include "io/gps.h"
    #include "pg/pg.h"

    void testRescueSetMicros(uint32_t us);
    void testRescueSetCrashRecovery(bool active);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// The sanity checks run at 1 Hz, from the first call that is one second after the last.
static uint32_t nowUs;

static void tick(rescuePhase_e phase, uint8_t numSat, uint16_t groundSpeed)
{
    nowUs += 1000000;
    testRescueSetMicros(nowUs);
    rescueState.phase = phase;
    rescueState.sensor.numSat = numSat;
    rescueState.sensor.groundSpeed = groundSpeed;
    performSanityChecks();
}

// An idle tick ends the last rescue attempt: the counters restart at 0 and the failure clears.
static void startFreshRescue(void)
{
    gpsRescueConfigMutable()->minSats = 8;
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_ON;
    testRescueSetCrashRecovery(false);
    ENABLE_STATE(GPS_FIX);
    tick(RESCUE_IDLE, 12, 2000);
}

TEST(GpsRescueSanityTest, LowSatellitesTripFlyawayOnTheFifthSecond)
{
    startFreshRescue();
    for (int i = 1; i <= 4; i++) {
        tick(RESCUE_CROSSTRACK, 4, 2000);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, 4, 2000);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
    // The failure aborts the rescue on the next call (sanity checks ON).
    tick(RESCUE_CROSSTRACK, 4, 2000);
    EXPECT_EQ(RESCUE_ABORT, rescueState.phase);
}

TEST(GpsRescueSanityTest, SatelliteCountEqualToTheMinimumIsHealthy)
{
    startFreshRescue();
    for (int i = 0; i < 20; i++) {
        tick(RESCUE_CROSSTRACK, 8, 2000);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, ShortLowSatelliteDipDoesNotTrip)
{
    startFreshRescue();
    for (int i = 0; i < 4; i++) {
        tick(RESCUE_CROSSTRACK, 4, 2000);
    }
    for (int i = 0; i < 30; i++) {
        tick(RESCUE_CROSSTRACK, 12, 2000);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
    }
}

TEST(GpsRescueSanityTest, CountersRestartForEachRescueAttempt)
{
    startFreshRescue();
    for (int i = 0; i < 4; i++) {
        tick(RESCUE_CROSSTRACK, 4, 2000);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
    // The pilot takes over: the rescue stops. A new rescue meets the same low count at once.
    tick(RESCUE_IDLE, 4, 2000);
    for (int i = 1; i <= 4; i++) {
        tick(RESCUE_CROSSTRACK, 4, 2000);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
}

TEST(GpsRescueSanityTest, LowSatellitesTripOnTheFifthSecondAfterALongHealthyStretch)
{
    startFreshRescue();
    for (int i = 0; i < 30; i++) {
        tick(RESCUE_CROSSTRACK, 12, 2000);
    }
    for (int i = 1; i <= 4; i++) {
        tick(RESCUE_CROSSTRACK, 4, 2000);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, 4, 2000);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
}

TEST(GpsRescueSanityTest, LostFixTripsEvenWithAnOldSatelliteCount)
{
    startFreshRescue();
    for (int i = 0; i < 30; i++) {
        tick(RESCUE_CROSSTRACK, 12, 2000);
    }
    // A receiver without a fix can keep sending its last count (NMEA GGA with no fix leaves it unchanged).
    DISABLE_STATE(GPS_FIX);
    for (int i = 1; i <= 4; i++) {
        tick(RESCUE_CROSSTRACK, 12, 2000);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, 12, 2000);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
}

TEST(GpsRescueSanityTest, StalledSecondsRestartForEachRescueAttempt)
{
    startFreshRescue();
    for (int i = 0; i < 9; i++) {
        tick(RESCUE_CROSSTRACK, 12, 100);
    }
    tick(RESCUE_IDLE, 12, 100);
    for (int i = 1; i <= 9; i++) {
        tick(RESCUE_CROSSTRACK, 12, 100);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
}

TEST(GpsRescueSanityTest, StalledMovementTripsCrashDetectedOnTheTenthSecond)
{
    startFreshRescue();
    for (int i = 1; i <= 9; i++) {
        tick(RESCUE_CROSSTRACK, 12, 100);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, 12, 100);
    EXPECT_EQ(RESCUE_CRASH_DETECTED, rescueState.failure);
}

TEST(GpsRescueSanityTest, GroundSpeedAtTheThresholdIsNotStalled)
{
    startFreshRescue();
    for (int i = 0; i < 40; i++) {
        tick(RESCUE_CROSSTRACK, 12, 150);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, StallIsOnlyCheckedInTheCrosstrackPhase)
{
    startFreshRescue();
    for (int i = 0; i < 40; i++) {
        tick(RESCUE_ATTAIN_ALT, 12, 0);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, SanityChecksOffKeepTheRescueFlying)
{
    startFreshRescue();
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    for (int i = 0; i < 20; i++) {
        tick(RESCUE_CROSSTRACK, 4, 2000);
    }
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
    EXPECT_EQ(RESCUE_CROSSTRACK, rescueState.phase);
}

TEST(GpsRescueSensorTest, LostReceiverZeroesTheSatelliteCountWithoutNewData)
{
    // The receiver sends nothing after it is lost, so no new-data call happens. gpsUpdate() sets the count to 0.
    gpsSol.numSat = 12;
    sensorUpdate();
    EXPECT_EQ(12, rescueState.sensor.numSat);
    gpsSol.numSat = 0;
    sensorUpdate();
    EXPECT_EQ(0, rescueState.sensor.numSat);
}

TEST(GpsRescueSensorTest, LostReceiverAbortsTheRescueEndToEnd)
{
    startFreshRescue();
    gpsSol.numSat = 12;
    sensorUpdate();
    // The receiver is lost: gpsUpdate() sets the count to 0 and no new GPS data arrives.
    gpsSol.numSat = 0;
    DISABLE_STATE(GPS_FIX);
    for (int i = 1; i <= 5; i++) {
        nowUs += 1000000;
        testRescueSetMicros(nowUs);
        rescueState.phase = RESCUE_CROSSTRACK;
        rescueState.sensor.groundSpeed = 2000;
        sensorUpdate();
        performSanityChecks();
        EXPECT_EQ(i == 5 ? RESCUE_FLYAWAY : RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    nowUs += 1000000;
    testRescueSetMicros(nowUs);
    sensorUpdate();
    performSanityChecks();
    EXPECT_EQ(RESCUE_ABORT, rescueState.phase);
}
