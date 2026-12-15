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

static const uint32_t kSecondUs = 1000000;
static const uint8_t kMinSats = 8;
static const uint8_t kHealthySats = 12;
static const uint8_t kLowSats = 4;
static const uint16_t kCruiseSpeed = 2000;      // cm/s, the default rescue ground speed
static const uint16_t kStalledSpeed = 100;      // cm/s, under the 150 cm/s stall limit
static const uint16_t kStallLimit = 150;        // cm/s
static const int kStallTripSeconds = 30;        // seconds below the stall limit that trip the crash check
static int32_t targetSpeed = kCruiseSpeed;

static void tick(rescuePhase_e phase, uint8_t numSat, uint16_t groundSpeed)
{
    nowUs += kSecondUs;
    testRescueSetMicros(nowUs);
    rescueState.phase = phase;
    rescueState.sensor.numSat = numSat;
    rescueState.sensor.groundSpeed = groundSpeed;
    rescueState.intent.targetGroundspeed = targetSpeed;
    performSanityChecks();
}

// An idle tick ends the last rescue attempt: the counters restart at 0 and the failure clears.
static void startFreshRescue(void)
{
    gpsRescueConfigMutable()->minSats = kMinSats;
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_ON;
    testRescueSetCrashRecovery(false);
    targetSpeed = kCruiseSpeed;
    ENABLE_STATE(GPS_FIX);
    tick(RESCUE_IDLE, kHealthySats, kCruiseSpeed);
}

TEST(GpsRescueSanityTest, LowSatellitesTripFlyawayOnTheFifthSecond)
{
    startFreshRescue();
    for (int i = 1; i <= 4; i++) {
        tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
    // The failure aborts the rescue on the next call (sanity checks ON).
    tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
    EXPECT_EQ(RESCUE_ABORT, rescueState.phase);
}

TEST(GpsRescueSanityTest, SatelliteCountEqualToTheMinimumIsHealthy)
{
    startFreshRescue();
    for (int i = 0; i < 20; i++) {
        tick(RESCUE_CROSSTRACK, kMinSats, kCruiseSpeed);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, ShortLowSatelliteDipDoesNotTrip)
{
    startFreshRescue();
    for (int i = 0; i < 4; i++) {
        tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
    }
    for (int i = 0; i < 30; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, kCruiseSpeed);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
    }
}

TEST(GpsRescueSanityTest, CountersRestartForEachRescueAttempt)
{
    startFreshRescue();
    for (int i = 0; i < 4; i++) {
        tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
    // The pilot takes over: the rescue stops. A new rescue meets the same low count at once.
    tick(RESCUE_IDLE, kLowSats, kCruiseSpeed);
    for (int i = 1; i <= 4; i++) {
        tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
}

TEST(GpsRescueSanityTest, LowSatellitesTripOnTheFifthSecondAfterALongHealthyStretch)
{
    startFreshRescue();
    for (int i = 0; i < 30; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, kCruiseSpeed);
    }
    for (int i = 1; i <= 4; i++) {
        tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
}

TEST(GpsRescueSanityTest, LostFixTripsEvenWithAnOldSatelliteCount)
{
    startFreshRescue();
    for (int i = 0; i < 30; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, kCruiseSpeed);
    }
    // A receiver without a fix can keep sending its last count (NMEA GGA with no fix leaves it unchanged).
    DISABLE_STATE(GPS_FIX);
    for (int i = 1; i <= 4; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, kCruiseSpeed);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, kHealthySats, kCruiseSpeed);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
}

TEST(GpsRescueSanityTest, StalledSecondsRestartForEachRescueAttempt)
{
    startFreshRescue();
    for (int i = 0; i < kStallTripSeconds - 1; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, kStalledSpeed);
    }
    tick(RESCUE_IDLE, kHealthySats, kStalledSpeed);
    for (int i = 1; i < kStallTripSeconds; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, kStalledSpeed);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
}

TEST(GpsRescueSanityTest, StalledMovementTripsCrashDetectedOnTheThirtiethSecond)
{
    startFreshRescue();
    for (int i = 1; i < kStallTripSeconds; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, kStalledSpeed);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, kHealthySats, kStalledSpeed);
    EXPECT_EQ(RESCUE_CRASH_DETECTED, rescueState.failure);
}

TEST(GpsRescueSanityTest, SlowRescueSpeedIsNotStalledWhenFlyingTheRequestedSpeed)
{
    startFreshRescue();
    targetSpeed = 100; // gps_rescue_ground_speed 100 cm/s: the stall limit drops to 50 cm/s
    for (int i = 0; i < 40; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, 100);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, SlowRescueSpeedStillTripsWhenFarBelowTheRequestedSpeed)
{
    startFreshRescue();
    targetSpeed = 100;
    for (int i = 1; i < kStallTripSeconds; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, 40);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, kHealthySats, 40);
    EXPECT_EQ(RESCUE_CRASH_DETECTED, rescueState.failure);
}

TEST(GpsRescueSanityTest, GroundSpeedAtTheThresholdIsNotStalled)
{
    startFreshRescue();
    for (int i = 0; i < 40; i++) {
        tick(RESCUE_CROSSTRACK, kHealthySats, kStallLimit);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, StallIsOnlyCheckedInTheCrosstrackPhase)
{
    startFreshRescue();
    for (int i = 0; i < 40; i++) {
        tick(RESCUE_ATTAIN_ALT, kHealthySats, 0);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, SanityChecksOffKeepTheRescueFlying)
{
    startFreshRescue();
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    for (int i = 0; i < 20; i++) {
        tick(RESCUE_CROSSTRACK, kLowSats, kCruiseSpeed);
    }
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
    EXPECT_EQ(RESCUE_CROSSTRACK, rescueState.phase);
}

TEST(GpsRescueSensorTest, LostReceiverZeroesTheSatelliteCountWithoutNewData)
{
    // The receiver sends nothing after it is lost, so no new-data call happens. gpsUpdate() sets the count to 0.
    gpsSol.numSat = kHealthySats;
    sensorUpdate();
    EXPECT_EQ(kHealthySats, rescueState.sensor.numSat);
    gpsSol.numSat = 0;
    sensorUpdate();
    EXPECT_EQ(0, rescueState.sensor.numSat);
}

TEST(GpsRescueSensorTest, LostReceiverAbortsTheRescueEndToEnd)
{
    startFreshRescue();
    gpsSol.numSat = kHealthySats;
    sensorUpdate();
    // The receiver is lost: gpsUpdate() sets the count to 0 and no new GPS data arrives.
    gpsSol.numSat = 0;
    DISABLE_STATE(GPS_FIX);
    for (int i = 1; i <= 5; i++) {
        nowUs += kSecondUs;
        testRescueSetMicros(nowUs);
        rescueState.phase = RESCUE_CROSSTRACK;
        rescueState.sensor.groundSpeed = kCruiseSpeed;
        sensorUpdate();
        performSanityChecks();
        EXPECT_EQ(i == 5 ? RESCUE_FLYAWAY : RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    nowUs += kSecondUs;
    testRescueSetMicros(nowUs);
    sensorUpdate();
    performSanityChecks();
    EXPECT_EQ(RESCUE_ABORT, rescueState.phase);
}
