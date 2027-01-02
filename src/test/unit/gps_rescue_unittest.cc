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
    #include "sensors/acceleration.h"

    void testRescueSetMicros(uint32_t us);
    void testRescueSetCrashRecovery(bool active);
    void testRescueSetFailsafe(bool active);
    extern uint16_t hoverThrottle;
    int testRescueDisarmCount(void);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// The sanity checks run at 1 Hz, from the first call that is one second after the last.
static uint32_t nowUs;

#define SECOND_US      1000000 // one sanity check step
#define MIN_SATS       8       // gps_rescue_min_sats used by the tests
#define HEALTHY_SATS   12
#define LOW_SATS       4
#define CRUISE_SPEED   2000    // cm/s, the default rescue ground speed
#define STALLED_SPEED  100     // cm/s, under the stall limit
#define LONG_RUN_SECONDS 40    // longer than any trip limit, for "never trips" runs

// The limits are fixed by the design: tests below take their sequences from the header, these pin the values.
static_assert(GPS_RESCUE_STALL_SPEED_MAX_CMS == 150, "stall limit is 1.5 m/s");
static_assert(GPS_RESCUE_STALL_SECONDS == 30, "stalled movement trips after 30 s");
static_assert(GPS_RESCUE_LOW_SAT_SECONDS == 5, "no fix or low satellites trips after 5 s");
static_assert(GPS_RESCUE_GROUND_SPEED_MIN == 200, "slowest rescue speed is 2 m/s");
static_assert(GPS_RESCUE_GROUND_SPEED_MAX == 3000, "fastest rescue speed is 30 m/s");
static_assert(GPS_RESCUE_GROUND_SPEED_MIN / 2 > 40, "the slow-speed trip test flies below the stall limit");
static_assert(LONG_RUN_SECONDS > GPS_RESCUE_STALL_SECONDS, "a long run outlasts every trip limit");
static int32_t targetSpeed = CRUISE_SPEED;

static void tick(rescuePhase_e phase, uint8_t numSat, uint16_t groundSpeed)
{
    nowUs += SECOND_US;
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
    gpsRescueConfigMutable()->minSats = MIN_SATS;
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_ON;
    gpsRescueConfigMutable()->throttleMin = 1200; // the hover throttle is clamped to these; each test sets them itself
    gpsRescueConfigMutable()->throttleMax = 1600;
    // Non-zero gains: with zero gains the controller adds nothing, so a test could pass with the guard removed.
    gpsRescueConfigMutable()->throttleP = 150;
    gpsRescueConfigMutable()->throttleI = 20;
    gpsRescueConfigMutable()->throttleD = 50;
    gpsRescueConfigMutable()->velP = 80;
    gpsRescueConfigMutable()->velI = 20;
    gpsRescueConfigMutable()->velD = 15;
    testRescueSetCrashRecovery(false);
    targetSpeed = CRUISE_SPEED;
    ENABLE_STATE(GPS_FIX);
    tick(RESCUE_IDLE, HEALTHY_SATS, CRUISE_SPEED);
}

TEST(GpsRescueSanityTest, LowSatellitesTripFlyawayOnTheFifthSecond)
{
    startFreshRescue();
    for (int i = 1; i < GPS_RESCUE_LOW_SAT_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
    // The failure aborts the rescue on the next call (sanity checks ON).
    tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
    EXPECT_EQ(RESCUE_ABORT, rescueState.phase);
}

TEST(GpsRescueSanityTest, SatelliteCountEqualToTheMinimumIsHealthy)
{
    startFreshRescue();
    for (int i = 0; i < 20; i++) {
        tick(RESCUE_CROSSTRACK, MIN_SATS, CRUISE_SPEED);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, ShortLowSatelliteDipDoesNotTrip)
{
    startFreshRescue();
    for (int i = 0; i < GPS_RESCUE_LOW_SAT_SECONDS - 1; i++) {
        tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
    }
    for (int i = 0; i < LONG_RUN_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, CRUISE_SPEED);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
    }
}

TEST(GpsRescueSanityTest, CountersRestartForEachRescueAttempt)
{
    startFreshRescue();
    for (int i = 0; i < GPS_RESCUE_LOW_SAT_SECONDS - 1; i++) {
        tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
    // The pilot takes over: the rescue stops. A new rescue meets the same low count at once.
    tick(RESCUE_IDLE, LOW_SATS, CRUISE_SPEED);
    for (int i = 1; i < GPS_RESCUE_LOW_SAT_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
}

TEST(GpsRescueSanityTest, LowSatellitesTripOnTheFifthSecondAfterALongHealthyStretch)
{
    startFreshRescue();
    for (int i = 0; i < LONG_RUN_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, CRUISE_SPEED);
    }
    for (int i = 1; i < GPS_RESCUE_LOW_SAT_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
}

TEST(GpsRescueSanityTest, LostFixTripsEvenWithAnOldSatelliteCount)
{
    startFreshRescue();
    for (int i = 0; i < LONG_RUN_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, CRUISE_SPEED);
    }
    // A receiver without a fix can keep sending its last count (NMEA GGA with no fix leaves it unchanged).
    DISABLE_STATE(GPS_FIX);
    for (int i = 1; i < GPS_RESCUE_LOW_SAT_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, CRUISE_SPEED);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, HEALTHY_SATS, CRUISE_SPEED);
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
}

TEST(GpsRescueSanityTest, StalledSecondsRestartForEachRescueAttempt)
{
    startFreshRescue();
    for (int i = 0; i < GPS_RESCUE_STALL_SECONDS - 1; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, STALLED_SPEED);
    }
    tick(RESCUE_IDLE, HEALTHY_SATS, STALLED_SPEED);
    for (int i = 1; i < GPS_RESCUE_STALL_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, STALLED_SPEED);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
}

TEST(GpsRescueSanityTest, StalledMovementTripsCrashDetectedOnTheThirtiethSecond)
{
    startFreshRescue();
    for (int i = 1; i < GPS_RESCUE_STALL_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, STALLED_SPEED);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, HEALTHY_SATS, STALLED_SPEED);
    EXPECT_EQ(RESCUE_CRASH_DETECTED, rescueState.failure);
}

TEST(GpsRescueSanityTest, SlowRescueSpeedIsNotStalledWhenFlyingTheRequestedSpeed)
{
    startFreshRescue();
    targetSpeed = GPS_RESCUE_GROUND_SPEED_MIN; // the slowest setting: the stall limit drops to half of it
    for (int i = 0; i < LONG_RUN_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, GPS_RESCUE_GROUND_SPEED_MIN);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, StallLimitIsHalfTheRequestedSpeedAtTheSlowestSetting)
{
    // The limit is 100 cm/s here, not the 150 cm/s of faster settings: 100 is healthy, 99 trips.
    startFreshRescue();
    targetSpeed = GPS_RESCUE_GROUND_SPEED_MIN;
    for (int i = 0; i < LONG_RUN_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, GPS_RESCUE_GROUND_SPEED_MIN / 2);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);

    startFreshRescue();
    targetSpeed = GPS_RESCUE_GROUND_SPEED_MIN;
    for (int i = 0; i < LONG_RUN_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, GPS_RESCUE_GROUND_SPEED_MIN / 2 - 1);
    }
    EXPECT_EQ(RESCUE_CRASH_DETECTED, rescueState.failure);
}

TEST(GpsRescueSanityTest, SlowRescueSpeedStillTripsWhenFarBelowTheRequestedSpeed)
{
    startFreshRescue();
    targetSpeed = GPS_RESCUE_GROUND_SPEED_MIN;
    for (int i = 1; i < GPS_RESCUE_STALL_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, 40);
        EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    tick(RESCUE_CROSSTRACK, HEALTHY_SATS, 40);
    EXPECT_EQ(RESCUE_CRASH_DETECTED, rescueState.failure);
}

TEST(GpsRescueSanityTest, GroundSpeedAtTheThresholdIsNotStalled)
{
    startFreshRescue();
    for (int i = 0; i < LONG_RUN_SECONDS; i++) {
        tick(RESCUE_CROSSTRACK, HEALTHY_SATS, GPS_RESCUE_STALL_SPEED_MAX_CMS);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, StallIsOnlyCheckedInTheCrosstrackPhase)
{
    startFreshRescue();
    for (int i = 0; i < LONG_RUN_SECONDS; i++) {
        tick(RESCUE_ATTAIN_ALT, HEALTHY_SATS, 0);
    }
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
}

TEST(GpsRescueSanityTest, SanityChecksOffKeepTheRescueFlying)
{
    startFreshRescue();
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    for (int i = 0; i < 20; i++) {
        tick(RESCUE_CROSSTRACK, LOW_SATS, CRUISE_SPEED);
    }
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
    EXPECT_EQ(RESCUE_CROSSTRACK, rescueState.phase);
}

TEST(GpsRescueSensorTest, LostReceiverZeroesTheSatelliteCountWithoutNewData)
{
    // The receiver sends nothing after it is lost, so no new-data call happens. gpsUpdate() sets the count to 0.
    gpsSol.numSat = HEALTHY_SATS;
    sensorUpdate();
    EXPECT_EQ(HEALTHY_SATS, rescueState.sensor.numSat);
    gpsSol.numSat = 0;
    sensorUpdate();
    EXPECT_EQ(0, rescueState.sensor.numSat);
}

#define ACC_1G_COUNTS 2048 // raw counts of one G in the test sensor

static void newDataSensorUpdate(void)
{
    nowUs += SECOND_US; // a zero time step would divide by zero in the climb-rate calculation
    testRescueSetMicros(nowUs);
    rescueNewGpsData();
    sensorUpdate();
}

TEST(GpsRescueSensorTest, AccMagnitudeIsTheWholeVectorInG)
{
    acc.dev.acc_1G = ACC_1G_COUNTS;
    acc.accADC[X] = 0;
    acc.accADC[Y] = 0;
    acc.accADC[Z] = ACC_1G_COUNTS;
    newDataSensorUpdate();
    EXPECT_NEAR(1.0f, rescueState.sensor.accMagnitude, 1e-4f); // at rest: 1 G

    acc.accADC[Y] = ACC_1G_COUNTS; // a lateral load must weigh as much as the vertical one
    newDataSensorUpdate();
    EXPECT_NEAR(1.41421356f, rescueState.sensor.accMagnitude, 1e-4f);

    acc.accADC[X] = ACC_1G_COUNTS;
    newDataSensorUpdate();
    EXPECT_NEAR(1.7320508f, rescueState.sensor.accMagnitude, 1e-4f);

    // Leave no state for later tests: this call clears the new-data flag, the sensor fields return to zero.
    nowUs += SECOND_US;
    testRescueSetMicros(nowUs);
    updateGPSRescueState();
    acc.dev.acc_1G = 0;
    rescueState.sensor.accMagnitude = 0;
    rescueState.sensor.accMagnitudeAvg = 0;
    rescueState.sensor.zVelocity = 0;
    rescueState.sensor.zVelocityAvg = 0;
    acc.accADC[X] = 0;
    acc.accADC[Y] = 0;
    acc.accADC[Z] = 0;
}

TEST(GpsRescueSensorTest, LostReceiverAbortsTheRescueEndToEnd)
{
    startFreshRescue();
    gpsSol.numSat = HEALTHY_SATS;
    sensorUpdate();
    // The receiver is lost: gpsUpdate() sets the count to 0 and no new GPS data arrives.
    gpsSol.numSat = 0;
    DISABLE_STATE(GPS_FIX);
    for (int i = 1; i <= GPS_RESCUE_LOW_SAT_SECONDS; i++) {
        nowUs += SECOND_US;
        testRescueSetMicros(nowUs);
        rescueState.phase = RESCUE_CROSSTRACK;
        rescueState.sensor.groundSpeed = CRUISE_SPEED;
        sensorUpdate();
        performSanityChecks();
        EXPECT_EQ(i == GPS_RESCUE_LOW_SAT_SECONDS ? RESCUE_FLYAWAY : RESCUE_HEALTHY, rescueState.failure) << "second " << i;
    }
    nowUs += SECOND_US;
    testRescueSetMicros(nowUs);
    sensorUpdate();
    performSanityChecks();
    EXPECT_EQ(RESCUE_ABORT, rescueState.phase);
}

// New configs need eight satellites to arm, set home and keep rescue healthy.
enum { EXPECTED_DEFAULT_MIN_SATS = 8 };

TEST(GpsRescueConfigTest, MinSatsDefaultIsEight)
{
    gpsRescueConfigMutable()->minSats = 0;
    pgResetAll();
    EXPECT_EQ(EXPECTED_DEFAULT_MIN_SATS, gpsRescueConfig()->minSats);
}

// The first home point stays until power-off with gps_set_home_point_once, so the highest altitude seen stays too.
TEST(GpsRescueHomeTest, MaxAltitudeStaysWhileDisarmedWhenTheFirstHomeIsKept)
{
    DISABLE_ARMING_FLAG(ARMED);
    gpsConfigMutable()->gps_set_home_point_once = true;
    rescueState.sensor.maxAltitude = 5000;
    idleTasks();
    EXPECT_EQ(5000, rescueState.sensor.maxAltitude);
}

TEST(GpsRescueHomeTest, MaxAltitudeResetsWhileDisarmedWhenHomeIsNotKept)
{
    DISABLE_ARMING_FLAG(ARMED);
    gpsConfigMutable()->gps_set_home_point_once = false;
    rescueState.sensor.maxAltitude = 5000;
    idleTasks();
    EXPECT_EQ(0, rescueState.sensor.maxAltitude);
}

// A rescue that starts without a home point cannot fly back. The sanity check disarms; with it off the aircraft holds level.
static void startRescueWithHome(bool homeSet)
{
    startFreshRescue();
    ENABLE_ARMING_FLAG(ARMED);
    ENABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
    if (homeSet) {
        ENABLE_STATE(GPS_FIX_HOME);
    } else {
        DISABLE_STATE(GPS_FIX_HOME);
    }
    rescueState.sensor.distanceToHome = 500;
    rescueState.intent.targetAltitude = 9999;
    rescueState.intent.targetGroundspeed = 1234;
    rescueState.intent.maxAngleDeg = 30;
}

static void endRescue(void)
{
    DISABLE_FLIGHT_MODE(GPS_RESCUE_MODE);
    DISABLE_ARMING_FLAG(ARMED);
    DISABLE_STATE(GPS_FIX_HOME);
}

TEST(GpsRescueHomeTest, NoHomePointAbortsTheRescueWhenSanityChecksAreOn)
{
    startRescueWithHome(false);
    updateGPSRescueState();
    EXPECT_EQ(RESCUE_NO_HOME_POINT, rescueState.failure);
    EXPECT_EQ(RESCUE_ABORT, rescueState.phase);
    endRescue();
}

TEST(GpsRescueHomeTest, NoHomePointHoldsLevelWhenSanityChecksAreOff)
{
    startRescueWithHome(false);
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    updateGPSRescueState();
    EXPECT_EQ(RESCUE_NO_HOME_POINT, rescueState.failure);
    EXPECT_EQ(RESCUE_INITIALIZE, rescueState.phase);
    EXPECT_EQ(0, rescueState.intent.targetGroundspeed);
    EXPECT_EQ(rescueState.sensor.currentAltitude, rescueState.intent.targetAltitude);
    EXPECT_NE(9999, rescueState.intent.targetAltitude);
    EXPECT_EQ(0, rescueState.intent.maxAngleDeg);
    EXPECT_FALSE(rescueState.intent.crosstrack);
    endRescue();
}

TEST(GpsRescueHomeTest, RescueWithAHomePointStartsAndStaysHealthy)
{
    startRescueWithHome(true);
    updateGPSRescueState();
    EXPECT_EQ(RESCUE_HEALTHY, rescueState.failure);
    EXPECT_EQ(RESCUE_ATTAIN_ALT, rescueState.phase);
    endRescue();
}

TEST(GpsRescueHomeTest, NoHomePointClearsOutputsLeftByAnEarlierRescue)
{
    startRescueWithHome(false);
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    setBearing(90); // leaves a yaw rate behind, as an earlier rescue would
    ASSERT_NE(0.0f, gpsRescueGetYawRate());
    gpsRescueAngle[AI_PITCH] = 1500;
    gpsRescueAngle[AI_ROLL] = 700;
    hoverThrottle = 1280;
    updateGPSRescueState();
    EXPECT_EQ(0.0f, gpsRescueGetYawRate());
    EXPECT_EQ(0, gpsRescueAngle[AI_PITCH]);
    EXPECT_EQ(0, gpsRescueAngle[AI_ROLL]);
    EXPECT_FLOAT_EQ(0.28f, gpsRescueGetThrottle());
    endRescue();
}

TEST(GpsRescueHomeTest, NoHomePointDisarmsOnTheNextUpdateWhenSanityChecksAreOn)
{
    startRescueWithHome(false);
    const int before = testRescueDisarmCount();
    updateGPSRescueState();
    EXPECT_EQ(before, testRescueDisarmCount());
    updateGPSRescueState();
    EXPECT_EQ(before + 1, testRescueDisarmCount());
    endRescue();
}

TEST(GpsRescueHomeTest, FailsafeOnlySanityChecksAbortOnlyDuringAFailsafe)
{
    startRescueWithHome(false);
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_FS_ONLY;
    testRescueSetFailsafe(false);
    updateGPSRescueState();
    EXPECT_EQ(RESCUE_INITIALIZE, rescueState.phase);
    endRescue();
    startRescueWithHome(false);
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_FS_ONLY;
    testRescueSetFailsafe(true);
    updateGPSRescueState();
    EXPECT_EQ(RESCUE_ABORT, rescueState.phase);
    testRescueSetFailsafe(false);
    endRescue();
}

TEST(GpsRescueHomeTest, NoHomePointKeepsTheHoverThrottleWithNewDataAndAltitudeHistory)
{
    startRescueWithHome(true);
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    hoverThrottle = 1280;
    // A rescue with home and an altitude error leaves integral and previous-error history in the controller.
    rescueState.intent.targetAltitude = 4000;
    rescueState.intent.targetGroundspeed = 0;
    for (int i = 0; i < 5; i++) {
        nowUs += SECOND_US;
        testRescueSetMicros(nowUs);
        rescueNewGpsData();
        updateGPSRescueState();
    }
    endRescue();
    startRescueWithHome(false);
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    for (int i = 0; i < 3; i++) {
        nowUs += SECOND_US;
        testRescueSetMicros(nowUs);
        rescueNewGpsData();
        updateGPSRescueState();
        EXPECT_FLOAT_EQ(0.28f, gpsRescueGetThrottle()) << "update " << i;
        EXPECT_EQ(0, gpsRescueAngle[AI_PITCH]);
    }
    endRescue();
}

TEST(GpsRescueHomeTest, NoHomePointOutputsSurviveALaterFailureAndCrashRecovery)
{
    startRescueWithHome(true);
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    hoverThrottle = 1280;
    rescueState.intent.targetAltitude = 4000;
    rescueState.intent.targetGroundspeed = 0;
    for (int i = 0; i < 5; i++) {
        nowUs += SECOND_US;
        testRescueSetMicros(nowUs);
        rescueNewGpsData();
        updateGPSRescueState();
    }
    endRescue();
    startRescueWithHome(false);
    gpsRescueConfigMutable()->sanityChecks = RESCUE_SANITY_OFF;
    gpsSol.numSat = LOW_SATS;
    ENABLE_STATE(GPS_FIX); // a valid fix with a count below the minimum, the normal low-satellite path
    // After the fifth low-satellite second the failure changes from no home to flyaway
    for (int i = 0; i < GPS_RESCUE_LOW_SAT_SECONDS + 2; i++) {
        nowUs += SECOND_US;
        testRescueSetMicros(nowUs);
        rescueNewGpsData();
        updateGPSRescueState();
        EXPECT_FLOAT_EQ(0.28f, gpsRescueGetThrottle()) << "second " << i;
    }
    EXPECT_EQ(RESCUE_FLYAWAY, rescueState.failure);
    gpsSol.numSat = HEALTHY_SATS; // a healthy count lets the crash failure stand; the flyaway counter only counts down
    testRescueSetCrashRecovery(true);
    nowUs += SECOND_US;
    testRescueSetMicros(nowUs);
    rescueNewGpsData();
    updateGPSRescueState();
    EXPECT_EQ(RESCUE_CRASH_DETECTED, rescueState.failure);
    EXPECT_FLOAT_EQ(0.28f, gpsRescueGetThrottle());
    testRescueSetCrashRecovery(false);
    endRescue();
}
