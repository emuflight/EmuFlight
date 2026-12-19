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

// Stubs for the GPS rescue unit test: the sanity checks and the sensor update run against these.
#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#include "build/debug.h"

#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "io/gps.h"
#include "pg/rx.h"
#include "sensors/acceleration.h"

static uint32_t testMicros;

uint32_t micros(void)
{
    return testMicros;
}

void testRescueSetMicros(uint32_t us)
{
    testMicros = us;
}

gpsSolutionData_t gpsSol;
uint16_t GPS_distanceToHome;
int16_t GPS_directionToHome;
acc_t acc;

static bool testCrashRecovery;

void testRescueSetCrashRecovery(bool active)
{
    testCrashRecovery = active;
}

bool crashRecoveryModeActive(void) { return testCrashRecovery; }
static bool testFailsafe;
static int testDisarmCount;

void testRescueSetFailsafe(bool active) { testFailsafe = active; }
int testRescueDisarmCount(void) { return testDisarmCount; }
bool failsafeIsActive(void) { return testFailsafe; }
bool isAltitudeOffset(void) { return true; }
int32_t getEstimatedAltitude(void) { return 0; }
void disarm(void) { testDisarmCount++; }

// Unused by the sanity checks and the sensor update: the linker needs them.
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
attitudeEulerAngles_t attitude;
float rcCommand[4];
rxConfig_t rxConfig_System;
rcControlsConfig_t rcControlsConfig_System;
failsafeConfig_t failsafeConfig_System;
gpsConfig_t gpsConfig_System;

bool isModeActivationConditionPresent(boxId_e boxId) { (void)boxId; return false; }
float getCosTiltAngle(void) { return 1.0f; }
void beeperConfirmationBeeps(uint8_t count) { (void)count; }
