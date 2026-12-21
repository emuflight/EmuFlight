/*
 * This file is part of EmuFlight. It is derived from Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <limits.h>
#include <cmath>

#include "unittest_macros.h"
#include "gtest/gtest.h"
#include "build/debug.h"

bool simulateMixerSaturated = false;
float simulatedSetpointRate[3] = { 0,0,0 };
float simulatedRcDeflection[3] = { 0,0,0 };
float simulatedThrottlePIDAttenuation = 1.0f;
float simulatedControllerMixRange = 0.0f;

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;

extern "C" {
    #include "build/debug.h"
    #include "common/axis.h"
    #include "common/maths.h"
    #include "common/filter.h"

    #include "config/config_reset.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"

    #include "drivers/sound_beeper.h"
    #include "drivers/time.h"

    #include "fc/fc_core.h"
    #include "fc/fc_rc.h"

    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"

    #include "flight/pid.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"

    #include "io/gps.h"

    #include "sensors/gyro.h"
    #include "sensors/acceleration.h"

    gyro_t gyro;
    attitudeEulerAngles_t attitude;

    float getThrottlePIDAttenuation(void) { return simulatedThrottlePIDAttenuation; }
    float getControllerMixRange(void) { return simulatedControllerMixRange; }
    float getSetpointRate(int axis) { return simulatedSetpointRate[axis]; }
    bool mixerIsOutputSaturated(int, float) { return simulateMixerSaturated; }
    float getRcDeflectionAbs(int axis) { return ABS(simulatedRcDeflection[axis]); }
    void systemBeep(bool) { }
    bool gyroOverflowDetected(void) { return false; }
    float getRcDeflection(int axis) { return simulatedRcDeflection[axis]; }
    void beeperConfirmationBeeps(uint8_t) { }

    // Additional stubs for pid testing
    void mixerInitProfile(void) { }
    
    bool linearThrustEnabled = false;
    float getThrottlePAttenuation(void) { return simulatedThrottlePIDAttenuation; }
    float getThrottleIAttenuation(void) { return simulatedThrottlePIDAttenuation; }
    float getThrottleDAttenuation(void) { return simulatedThrottlePIDAttenuation; }
    
    // Test-controlled angle targets for angle/horizon mode testing
    static float testAngleModeAngles[XYZ_AXIS_COUNT] = { 0.0f, 0.0f, 0.0f };
    
    float getAngleModeAngles(int axis) { 
        return (axis < XYZ_AXIS_COUNT) ? testAngleModeAngles[axis] : 0.0f;
    }
    
    float howUpsideDown(void) {
        return 0.0f;
    }

    // Test-controlled stubs for the D-term SVF dynamic notch (USE_GYRO_DATA_ANALYSE),
    // whose real implementations live in gyro.c/gyroanalyse.c, neither of which is linked here.
    bool simulatedDynamicFilterActive = true;
    bool isDynamicFilterActive(void) { return simulatedDynamicFilterActive; }

    static float simulatedCenterFreq[XYZ_AXIS_COUNT][5] = { { 0.0f } };
    float getCenterFreq(int axis, int peak) { return simulatedCenterFreq[axis][peak]; }

    extern svfNotchFilter_t dtermNotch[XYZ_AXIS_COUNT][5];
    extern float previousNotchCenterFreq[XYZ_AXIS_COUNT][5];
}

pidProfile_t *pidProfile;
rollAndPitchTrims_t rollAndPitchTrims = { { 0, 0 } };

// Stub for gyro configuration system
gyroConfig_t gyroConfig_System;

int loopIter = 0;

// Always use same defaults for testing in future releases even when defaults change
void setDefaultTestSettings(void) {
    pgResetAll();
    pidProfile = pidProfilesMutable(1);
    pidProfile->pid[PID_ROLL]  =  { 40, 40, 30, 0 };
    pidProfile->pid[PID_PITCH] =  { 58, 50, 35, 0 };
    pidProfile->pid[PID_YAW]   =  { 70, 45, 20, 0 };
    pidProfile->pid[PID_LEVEL_LOW] =  { 70, 0, 10, 40 };
    pidProfile->pid[PID_LEVEL_HIGH] =  { 35, 0, 1, 0 };


    pidProfile->pidSumLimit = PIDSUM_LIMIT;
    pidProfile->pidSumLimitYaw = PIDSUM_LIMIT_YAW;
    pidProfile->dFilter[ROLL].dLpf = 100;
    pidProfile->dFilter[ROLL].dLpf2 = 0;
    pidProfile->dterm_filter_type = FILTER_PT1;
    pidProfile->itermWindupPointPercent = 50;
    pidProfile->pidAtMinThrottle = PID_STABILISATION_ON;
    pidProfile->levelAngleLimit = 55;
    pidProfile->yawRateAccelLimit = 100;
    pidProfile->rateAccelLimit = 0;
    pidProfile->crash_time = 500;
    pidProfile->crash_delay = 0;
    pidProfile->crash_recovery_angle = 10;
    pidProfile->crash_recovery_rate = 100;
    pidProfile->crash_dthreshold = 50;
    pidProfile->crash_gthreshold = 400;
    pidProfile->crash_setpoint_threshold = 350;
    pidProfile->crash_recovery = PID_CRASH_RECOVERY_OFF;
    pidProfile->horizon_tilt_effect = 75;
    //pidProfile->horizon_tilt_expert_mode = false;
    pidProfile->crash_limit_yaw = 200;
    pidProfile->itermLimit = 150;
    pidProfile->throttle_boost = 0;
    pidProfile->throttle_boost_cutoff = 15;
    pidProfile->iterm_rotation = false;

    gyro.targetLooptime = 4000;
}

timeUs_t currentTestTime(void) {
    return targetPidLooptime * loopIter++;
}

void resetTest(void) {
    loopIter = 0;
    simulateMixerSaturated = false;
    simulatedThrottlePIDAttenuation = 1.0f;
    simulatedControllerMixRange = 0.0f;

    // Reset test angle targets (used by angle/horizon mode tests)
    testAngleModeAngles[FD_ROLL] = 0.0f;
    testAngleModeAngles[FD_PITCH] = 0.0f;
    testAngleModeAngles[FD_YAW] = 0.0f;

    // gyro.c is not linked into this test binary, so its PG_REGISTER for gyroConfig never
    // runs; pgResetAll() cannot apply real firmware defaults to gyroConfig_System here.
    // Zeroed for isolation; tests that need it set fields explicitly.
    memset(&gyroConfig_System, 0, sizeof(gyroConfig_t));

    simulatedDynamicFilterActive = true;
    memset(simulatedCenterFreq, 0, sizeof(simulatedCenterFreq));
    memset(dtermNotch, 0, sizeof(dtermNotch));
    memset(previousNotchCenterFreq, 0, sizeof(float) * XYZ_AXIS_COUNT * 5);

    pidStabilisationState(PID_STABILISATION_OFF);
    DISABLE_ARMING_FLAG(ARMED);

    setDefaultTestSettings();
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        pidData[axis].P = 0;
        pidData[axis].I = 0;
        pidData[axis].D = 0;
        pidData[axis].Sum = 0;
        simulatedSetpointRate[axis] = 0;
        simulatedRcDeflection[axis] = 0;
        gyro.gyroADCf[axis] = 0;
    }
    attitude.values.roll = 0;
    attitude.values.pitch = 0;
    attitude.values.yaw = 0;

    flightModeFlags = 0;
    pidInit(pidProfile);

    // Run pidloop for a while after reset
    for (int loop = 0; loop < 20; loop++) {
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    }
}

void setStickPosition(int axis, float stickRatio) {
    simulatedSetpointRate[axis] = 1998.0f * stickRatio;
    simulatedRcDeflection[axis] = stickRatio;
}

// All calculations will have 10% tolerance
float calculateTolerance(float input) {
    return fabs(input * 0.1f);
}

// Helper to ensure near-zero expected values get reasonable tolerance floor
// Uses max of percentage tolerance and minimum absolute tolerance (0.05)
float calculateToleranceWithFloor(float input, float minTolerance = 0.05f) {
    return fmaxf(fabs(input * 0.1f), minTolerance);
}

TEST(pidControllerTest, testInitialisation)
{
    resetTest();

    // In initial state PIDsums should be 0
    for (int axis = 0; axis <= FD_YAW; axis++) {
        EXPECT_FLOAT_EQ(0, pidData[axis].P);
        EXPECT_FLOAT_EQ(0, pidData[axis].I);
        EXPECT_FLOAT_EQ(0, pidData[axis].D);
    }
}

TEST(pidControllerTest, testStabilisationDisabled) {
    ENABLE_ARMING_FLAG(ARMED);
    // Run few loops to make sure there is no error building up when stabilisation disabled

    for (int loop = 0; loop < 10; loop++) {
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

        // PID controller should not do anything, while stabilisation disabled
        EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
        EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
        EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
        EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].I);
        EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
        EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
        EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
        EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
        EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);
    }
}

TEST(pidControllerTest, testPidLoop) {
    // Test fundamental PID controller behavior
    // Make sure to start with fresh values
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Loop 1 - No error, expect zero output
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // Add error on ROLL
    gyro.gyroADCf[FD_ROLL] = 100;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Loop 2 - Expect PID loop reaction to ROLL error.
    // D values: PT1 model, k = dT / (1 / (2 pi fc) + dT) with dT = 4 ms; roll fc = 100 Hz, pitch and yaw fc = 90 Hz (reset default).
    // Unfiltered D inputs (filters disabled): roll -396.75, pitch 462.875, yaw -264.5.
    ASSERT_NEAR(-128.12, pidData[FD_ROLL].P, calculateTolerance(-128.12));
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    ASSERT_NEAR(-3.91, pidData[FD_ROLL].I, calculateTolerance(-3.91));
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    ASSERT_NEAR(-283.82, pidData[FD_ROLL].D, calculateTolerance(-283.82));  // PT1 at 100 Hz, first sample: unfiltered D * k
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // Add error on PITCH (ROLL error still present)
    gyro.gyroADCf[FD_PITCH] = -100;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Loop 3 - Expect PID loop reaction to PITCH error, ROLL is still in error (updated values)
    ASSERT_NEAR(-128.12, pidData[FD_ROLL].P, calculateTolerance(-128.12));
    ASSERT_NEAR(185.78, pidData[FD_PITCH].P, calculateTolerance(185.78));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    ASSERT_NEAR(-7.82, pidData[FD_ROLL].I, calculateTolerance(-7.82));
    ASSERT_NEAR(4.89, pidData[FD_PITCH].I, calculateTolerance(4.89));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    ASSERT_NEAR(-80.79, pidData[FD_ROLL].D, calculateTolerance(-80.79));
    ASSERT_NEAR(320.97, pidData[FD_PITCH].D, calculateTolerance(320.97));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);

    // Add error on YAW
    gyro.gyroADCf[FD_YAW] = 100;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Loop 4 - Expect PID loop reaction to YAW error, ROLL and PITCH are still in error (updated values)
    ASSERT_NEAR(-128.12, pidData[FD_ROLL].P, calculateTolerance(-128.12));
    ASSERT_NEAR(185.78, pidData[FD_PITCH].P, calculateTolerance(185.78));
    ASSERT_NEAR(-224.31, pidData[FD_YAW].P, calculateTolerance(-224.31));
    ASSERT_NEAR(-11.73, pidData[FD_ROLL].I, calculateTolerance(-11.73));
    ASSERT_NEAR(9.78, pidData[FD_PITCH].I, calculateTolerance(9.78));
    ASSERT_NEAR(-4.40, pidData[FD_YAW].I, calculateTolerance(-4.40));
    ASSERT_NEAR(-22.99, pidData[FD_ROLL].D, calculateTolerance(-22.99));
    ASSERT_NEAR(98.40, pidData[FD_PITCH].D, calculateTolerance(98.40));
    ASSERT_NEAR(-183.41, pidData[FD_YAW].D, calculateTolerance(-183.41));

    // Simulate Iterm behaviour during mixer saturation
    simulatedControllerMixRange = 1.2f;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    // During saturation, I-terms should be constrained (updated values)
    ASSERT_NEAR(-11.73, pidData[FD_ROLL].I, calculateTolerance(-11.73));
    ASSERT_NEAR(9.78, pidData[FD_PITCH].I, calculateTolerance(9.78));
    ASSERT_NEAR(-4.41, pidData[FD_YAW].I, calculateTolerance(-4.41));
    simulatedControllerMixRange = 0;

    // Match stick to gyro to eliminate error
    simulatedSetpointRate[FD_ROLL] = 100;
    simulatedSetpointRate[FD_PITCH] = -100;
    simulatedSetpointRate[FD_YAW] = 100;

    for(int loop = 0; loop < 5; loop++) {
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    }
    
    // After error is removed, P goes to zero, I-terms remain, D has filtering lag (updated values)
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    ASSERT_NEAR(-11.73, pidData[FD_ROLL].I, calculateTolerance(-11.73));
    ASSERT_NEAR(9.78, pidData[FD_PITCH].I, calculateTolerance(9.78));
    ASSERT_NEAR(-7.92, pidData[FD_YAW].I, calculateTolerance(-7.92));
    // D-term has filtering, so doesn't instantly go to zero - verify small residual values.
    // PT1 decay over 6 loops with zero input: state(loop 4) * (1 - k)^6
    ASSERT_NEAR(-0.0122, pidData[FD_ROLL].D, calculateToleranceWithFloor(-0.0122));  // Near-zero: use tolerance floor
    ASSERT_NEAR(0.0817, pidData[FD_PITCH].D, calculateToleranceWithFloor(0.0817));
    ASSERT_NEAR(-0.1523, pidData[FD_YAW].D, calculateToleranceWithFloor(-0.1523));

    // Now disable Stabilisation
    pidStabilisationState(PID_STABILISATION_OFF);
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Should all be zero again
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].D);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].D);
}

TEST(pidControllerTest, testPidLevel) {
    // Test angle/level mode behavior
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    // Enter angle mode
    enableFlightMode(ANGLE_MODE);
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Loop 1 - No input, expect zero
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);

    // Set attitude error in angle mode
    setStickPosition(FD_ROLL, 1.0f);
    setStickPosition(FD_PITCH, -1.0f);
    attitude.values.roll = 550;
    attitude.values.pitch = -550;
    
    // Run several loops to establish stable values
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Check angle mode output values (updated for current firmware)
    ASSERT_NEAR(368.22, pidData[FD_ROLL].P, calculateTolerance(368.22));
    ASSERT_NEAR(-533.92, pidData[FD_PITCH].P, calculateTolerance(-533.92));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    ASSERT_NEAR(23.23, pidData[FD_ROLL].I, calculateTolerance(23.23));
    ASSERT_NEAR(-29.04, pidData[FD_PITCH].I, calculateTolerance(-29.04));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
    EXPECT_NEAR(0, pidData[FD_ROLL].D, 0.01);  // Small D-term noise is acceptable
    EXPECT_NEAR(0, pidData[FD_PITCH].D, 0.01);
    EXPECT_NEAR(0, pidData[FD_YAW].D, 0.01);

    // Now disable angle mode and run the same stick input in rate mode
    disableFlightMode(ANGLE_MODE);
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Rate mode should produce much higher values than angle mode (updated values)
    ASSERT_NEAR(2819.53, pidData[FD_ROLL].P, calculateTolerance(2819.53));
    ASSERT_NEAR(-4088.32, pidData[FD_PITCH].P, calculateTolerance(-4088.32));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    ASSERT_NEAR(89.72, pidData[FD_ROLL].I, calculateTolerance(89.72));
    ASSERT_NEAR(-112.16, pidData[FD_PITCH].I, calculateTolerance(-112.16));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
}


TEST(pidControllerTest, testPidHorizon) {
    // Test horizon mode behavior (blend between rate and angle)
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    enableFlightMode(HORIZON_MODE);

    // Loop 1 - No input
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);

    // Test with full stick input
    setStickPosition(FD_ROLL, 1.0f);
    setStickPosition(FD_PITCH, -1.0f);
    attitude.values.roll = 550;
    attitude.values.pitch = -550;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Horizon mode with full stick should produce full rate output (updated values)
    ASSERT_NEAR(2016.22, pidData[FD_ROLL].P, calculateTolerance(2016.22));
    ASSERT_NEAR(-2923.52, pidData[FD_PITCH].P, calculateTolerance(-2923.52));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    ASSERT_NEAR(47.55, pidData[FD_ROLL].I, calculateTolerance(47.55));
    ASSERT_NEAR(-59.44, pidData[FD_PITCH].I, calculateTolerance(-59.44));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);

    // Test with partial stick input
    setStickPosition(FD_ROLL, 0.1f);
    setStickPosition(FD_PITCH, -0.1f);
    attitude.values.roll = 536;
    attitude.values.pitch = -536;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Horizon mode with partial stick should blend angle + rate (updated values)
    ASSERT_NEAR(711.64, pidData[FD_ROLL].P, calculateTolerance(711.64));
    ASSERT_NEAR(-1031.87, pidData[FD_PITCH].P, calculateTolerance(-1031.87));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    ASSERT_NEAR(76.28, pidData[FD_ROLL].I, calculateTolerance(76.28));
    ASSERT_NEAR(-95.35, pidData[FD_PITCH].I, calculateTolerance(-95.35));
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
}

// Identical priming + step sequence under the given flight mode mask (0 = plain rate/acro) so pidLevel()'s internal state starts equal for any mode compared.
void primeAndStepUnderFlightMode(int flightModeMask) {
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    enableFlightMode(static_cast<flightModeFlags_e>(flightModeMask));

    // Default test profile has PID_LEVEL_LOW.I=0, which zeroes directFF entirely.
    pidProfile->pid[PID_LEVEL_LOW].I = 70;
    pidInitConfig(pidProfile);

    setStickPosition(FD_ROLL, 0.2f);
    setStickPosition(FD_PITCH, -0.2f);
    attitude.values.roll = 100;
    attitude.values.pitch = -100;
    for (int i = 0; i < 5; i++) {
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    }

    // Step change - D/F terms are non-zero on this single next call.
    setStickPosition(FD_ROLL, 1.0f);
    setStickPosition(FD_PITCH, -1.0f);
    attitude.values.roll = 550;
    attitude.values.pitch = -550;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    disableFlightMode(static_cast<flightModeFlags_e>(flightModeMask));
}

TEST(pidControllerTest, testGpsRescueUsesPidLevelDirectFF) {
    // GPS_RESCUE_MODE must select the same pure-P-term directFF path as ANGLE_MODE, not the pre-#1257 D/F-contaminated fallback.
    primeAndStepUnderFlightMode(ANGLE_MODE);
    const float angleModeRollSum = pidData[FD_ROLL].Sum;
    const float angleModePitchSum = pidData[FD_PITCH].Sum;

    primeAndStepUnderFlightMode(GPS_RESCUE_MODE);
    const float gpsRescueRollSum = pidData[FD_ROLL].Sum;
    const float gpsRescuePitchSum = pidData[FD_PITCH].Sum;

    // Transient must be non-zero or the two paths can't be distinguished.
    ASSERT_GT(fabs(angleModeRollSum), 1.0f);
    ASSERT_GT(fabs(angleModePitchSum), 1.0f);

    // ~0.03 residual noise when fixed vs ~7.8 divergence when GPS Rescue falls back to the D/F-contaminated path.
    EXPECT_NEAR(angleModeRollSum, gpsRescueRollSum, 1.0f);
    EXPECT_NEAR(angleModePitchSum, gpsRescuePitchSum, 1.0f);
}

TEST(pidControllerTest, testNfeRaceModeOnlyEngagesPidLevelOnRoll) {
    // NFE_RACE_MODE + ANGLE_MODE excludes pitch from the pidLevel() call site; pitch must match plain rate/acro exactly, with directFF actually non-zero (PID_LEVEL_LOW.I set via the shared helper).
    primeAndStepUnderFlightMode(ANGLE_MODE | NFE_RACE_MODE);
    const float nfeRollSum = pidData[FD_ROLL].Sum;
    const float nfePitchSum = pidData[FD_PITCH].Sum;

    primeAndStepUnderFlightMode(0);
    const float rateRollSum = pidData[FD_ROLL].Sum;
    const float ratePitchSum = pidData[FD_PITCH].Sum;

    // Roll engaged pidLevel() (angle mode P-term path) - output must differ from plain rate.
    EXPECT_GT(fabs(nfeRollSum - rateRollSum), 1.0f);
    // Pitch never engaged pidLevel() under NFE - output matches plain rate exactly.
    EXPECT_NEAR(ratePitchSum, nfePitchSum, 1.0f);
}

TEST(pidControllerTest, testMixerSaturation) {
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    // Test full stick response
    setStickPosition(FD_ROLL, 1.0f);
    setStickPosition(FD_PITCH, -1.0f);
    simulateMixerSaturated = true;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // Expect no iterm accumulation
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].P);
    EXPECT_FLOAT_EQ(0, pidData[FD_ROLL].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_PITCH].I);
    EXPECT_FLOAT_EQ(0, pidData[FD_YAW].I);
}

// TODO - Add more scenarios
TEST(pidControllerTest, testCrashRecoveryMode) {
    resetTest();
    pidProfile->crash_recovery = PID_CRASH_RECOVERY_ON;
    pidInit(pidProfile);
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    sensorsSet(SENSOR_ACC);

    EXPECT_FALSE(crashRecoveryModeActive());

    // Crash recovery requires multiple conditions to be met simultaneously:
    // 1. getControllerMixRange() >= 1.0f (set to 1.2f in test)
    // 2. !inCrashRecoveryMode (starts false)
    // 3. ABS(pidData[axis].D) > crashDtermThreshold (50)
    // 4. ABS(errorRate) > crashGyroThreshold (400)
    // 5. ABS(getSetpointRate(axis)) < crashSetpointThreshold (350)
    // These conditions must all be true on the same loop iteration
    
    // Build initial state
    for (int i = 0; i < 50; i++) {
        gyro.gyroADCf[FD_ROLL] = 100.0f;
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    }

    // Set up crash conditions
    simulatedControllerMixRange = 1.2f;
    
    // Run with high gyro to build D-term and error
    // Loop must persist long enough to satisfy crash_time threshold
    // crashTimeLoops: pidProfile->crash_time is in ms; multiply by 1000 to convert to µs,
    // divide by targetPidLooptime (in µs) to get loop iterations, +20 adds safety margin
    int crashTimeLoops = (int)((pidProfile->crash_time * 1000) / targetPidLooptime) + 20;
    
    int actualLoopsExecuted = 0;
    for (int loop = 0; loop < crashTimeLoops; loop++) {
        gyro.gyroADCf[FD_ROLL] = 500.0f;
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
        actualLoopsExecuted++;
        
        // Check if crash recovery was triggered
        if (crashRecoveryModeActive()) {
            break;  // Success!
        }
    }

    // Capture diagnostic state for failure context
    const float controllerMixRange = simulatedControllerMixRange;
    const float gyroRoll = gyro.gyroADCf[FD_ROLL];
    const float dTermRoll = pidData[FD_ROLL].D;
    const uint16_t crashDtermThreshold = pidProfile->crash_dthreshold;
    const uint16_t crashGyroThreshold = pidProfile->crash_gthreshold;
    const uint16_t crashSetpointThreshold = pidProfile->crash_setpoint_threshold;
    const uint16_t crashTime = pidProfile->crash_time;

    // Test with diagnostic context
    EXPECT_TRUE(crashRecoveryModeActive()) 
        << "Crash recovery not activated after " << actualLoopsExecuted << " loops\n"
        << "Controller mix range: " << controllerMixRange << " (threshold: >= 1.0)\n"
        << "Gyro roll: " << gyroRoll << " (threshold for selection: > " << crashGyroThreshold << ")\n"
        << "D-term roll: " << dTermRoll << " (threshold: > " << crashDtermThreshold << ")\n"
        << "Crash time buffer: " << crashTime << "ms\n"
        << "Expected loops: " << crashTimeLoops << ", Actual: " << actualLoopsExecuted << "\n"
        << "Setpoint threshold: " << crashSetpointThreshold;
}

TEST(pidControllerTest, pidSetpointTransition) {
    // Verify SetPoint Attenuation (SPA): scale applied to P/I/D based on stick deflection.
    // Default firmware values: setPointPTransition=110 (1.1x boost), setPointITransition=85 (0.85x cut)
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    // Run with constant gyro error and zero stick deflection
    gyro.gyroADCf[FD_ROLL] = 100.0f;
    simulatedRcDeflection[FD_ROLL] = 0.0f;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    const float pAtZeroStick = pidData[FD_ROLL].P;

    // Run with full stick deflection, same gyro error
    simulatedRcDeflection[FD_ROLL] = 1.0f;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    const float pAtFullStick = pidData[FD_ROLL].P;

    // P should be ~10% larger at full stick (transition=110 → factor=1.1)
    EXPECT_GT(fabsf(pAtFullStick), fabsf(pAtZeroStick))
        << "P at full stick (" << pAtFullStick << ") should be boosted vs zero stick ("
        << pAtZeroStick << ") with default setPointPTransition=110";
    EXPECT_NEAR(fabsf(pAtFullStick), fabsf(pAtZeroStick) * 1.1f, fabsf(pAtZeroStick) * 0.02f)
        << "Expected ~10% P boost at full stick with setPointPTransition=110";

    // Build I-term with zero stick, then verify attenuation at full stick
    simulatedRcDeflection[FD_ROLL] = 0.0f;
    for (int i = 0; i < 10; i++) {
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    }
    const float iAtZeroStick = pidData[FD_ROLL].I;

    // I at full stick should be reduced: attenuation = 1 + 1*(0.85-1) = 0.85
    simulatedRcDeflection[FD_ROLL] = 1.0f;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    const float iAtFullStick = pidData[FD_ROLL].I;

    EXPECT_LT(fabsf(iAtFullStick), fabsf(iAtZeroStick))
        << "I at full stick (" << iAtFullStick << ") should be attenuated vs zero stick ("
        << iAtZeroStick << ") with default setPointITransition=85";
}

TEST(pidControllerTest, testDtermFiltering) {
    // Verify D-term filter attenuates the step response vs no filter.
    // Default test setup: dFilter[ROLL].dLpf=100Hz PT1; dLpf=0 disables all LPFs.

    // Measure D with PT1 filter enabled (default)
    resetTest();
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    gyro.gyroADCf[FD_ROLL] = 100.0f;  // step from 0 → 100
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    const float dWithFilter = pidData[FD_ROLL].D;

    // Measure D with filter disabled
    resetTest();
    // dtermLowpassApplyFn is a single shared pointer set by the last axis with dLpf>0.
    // Must disable ALL three axes so no axis overrides it back to a filter.
    pidProfile->dFilter[ROLL].dLpf  = 0;
    pidProfile->dFilter[PITCH].dLpf = 0;
    pidProfile->dFilter[YAW].dLpf   = 0;
    pidProfile->dFilter[ROLL].dLpf2  = 0;
    pidProfile->dFilter[PITCH].dLpf2 = 0;
    pidProfile->dFilter[YAW].dLpf2   = 0;
    pidInit(pidProfile);  // reinit so dtermLowpassApplyFn → nullFilterApply
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    gyro.gyroADCf[FD_ROLL] = 100.0f;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    const float dWithoutFilter = pidData[FD_ROLL].D;

    // Filtered D must be smaller in magnitude: PT1 passes only a fraction k of the step on first sample
    EXPECT_LT(fabsf(dWithFilter), fabsf(dWithoutFilter))
        << "D-term with PT1 filter (" << dWithFilter
        << ") should be attenuated vs no filter (" << dWithoutFilter << ")";
    // Both must be non-zero (D should react to the gyro step)
    EXPECT_NE(0.0f, dWithoutFilter) << "Unfiltered D should be non-zero on gyro step";
    EXPECT_NE(0.0f, dWithFilter)    << "Filtered D should still be non-zero on gyro step";
}

TEST(pidControllerTest, testDtermLowpassOrderAttenuatesFirstSample) {
    // Higher PT order must attenuate the first sample of a step more than a lower order:
    // PT1 passes a fraction k, PT2 passes k^2, PT3 passes k^3 (k < 1).
    // This also proves the lowpass type value maps to the filter order after renumbering
    // (0 = PT1, 1 = PT2, 2 = PT3).
    float d[3] = {};
    const uint8_t types[3] = { FILTER_PT1, FILTER_PT2, FILTER_PT3 };
    for (int i = 0; i < 3; i++) {
        resetTest();
        pidProfile->dterm_filter_type = types[i];
        pidInit(pidProfile);
        ENABLE_ARMING_FLAG(ARMED);
        pidStabilisationState(PID_STABILISATION_ON);
        gyro.gyroADCf[FD_ROLL] = 100.0f;
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
        d[i] = fabsf(pidData[FD_ROLL].D);
    }
    // Spec values: a PT1 first sample equals the unfiltered D times k = dT / (1 / (2 pi fc) + dT);
    // a PTn stage of order n uses the cutoff scaled by 1 / sqrt(2^(1/n) - 1), applied n times.
    resetTest();
    pidProfile->dFilter[ROLL].dLpf = 0;
    pidProfile->dFilter[PITCH].dLpf = 0;
    pidProfile->dFilter[YAW].dLpf = 0;
    pidInit(pidProfile);
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    gyro.gyroADCf[FD_ROLL] = 100.0f;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    const float dUnfiltered = fabsf(pidData[FD_ROLL].D);
    const float dT = targetPidLooptime * 1e-6f;
    float expected[3] = {};
    for (int n = 1; n <= 3; n++) {
        const float fc = 100.0f / sqrtf(powf(2.0f, 1.0f / n) - 1.0f);
        const float k = dT / (1.0f / (2.0f * M_PIf * fc) + dT);
        expected[n - 1] = dUnfiltered * powf(k, (float)n);
        EXPECT_NEAR(expected[n - 1], d[n - 1], expected[n - 1] * 0.02f) << "PT" << n << " first sample";
    }
    EXPECT_EQ(0, FILTER_PT1);
    EXPECT_EQ(1, FILTER_PT2);
    EXPECT_EQ(2, FILTER_PT3);
    EXPECT_GT(d[0], 0.0f);
    EXPECT_LT(d[1], d[0]) << "PT2 first sample must be below PT1";
    EXPECT_LT(d[2], d[1]) << "PT3 first sample must be below PT2";
}

TEST(pidControllerTest, testItermRotationHandling) {
    // Verify iterm_rotation: when enabled, a YAW gyro rate rotates the iterm vector,
    // transferring accumulated ROLL iterm into PITCH even with zero PITCH error.

    // --- Without rotation: PITCH iterm stays near zero despite YAW gyro ---
    resetTest();
    pidProfile->iterm_rotation = false;
    pidInit(pidProfile);
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    // Build ROLL iterm; keep PITCH and YAW at zero error
    gyro.gyroADCf[FD_ROLL]  = 100.0f;
    gyro.gyroADCf[FD_PITCH] = 0.0f;
    gyro.gyroADCf[FD_YAW]   = 0.0f;
    for (int i = 0; i < 20; i++) {
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    }
    // Apply large YAW rate: without rotation, PITCH iterm must not change
    gyro.gyroADCf[FD_YAW] = 500.0f;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    const float pitchItermNoRotation = pidData[FD_PITCH].I;

    EXPECT_NEAR(0.0f, pitchItermNoRotation, 0.5f)
        << "With iterm_rotation=false, PITCH iterm should stay near zero despite YAW gyro input";

    // --- With rotation: YAW gyro rotates ROLL iterm into PITCH ---
    resetTest();
    pidProfile->iterm_rotation = true;
    pidInit(pidProfile);
    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    gyro.gyroADCf[FD_ROLL]  = 100.0f;
    gyro.gyroADCf[FD_PITCH] = 0.0f;
    gyro.gyroADCf[FD_YAW]   = 0.0f;
    for (int i = 0; i < 20; i++) {
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    }
    // Apply same large YAW rate: rotation must push ROLL iterm into PITCH
    gyro.gyroADCf[FD_YAW] = 500.0f;
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
    const float pitchItermWithRotation = pidData[FD_PITCH].I;

    EXPECT_GT(fabsf(pitchItermWithRotation), 0.5f)
        << "With iterm_rotation=true, PITCH iterm should be non-zero after YAW rotation of ROLL iterm"
        << " (pitchItermWithRotation=" << pitchItermWithRotation << ")";
    EXPECT_GT(fabsf(pitchItermWithRotation), fabsf(pitchItermNoRotation))
        << "iterm_rotation=true must produce larger |PITCH iterm| than rotation=false";
}

TEST(pidControllerTest, testDtermDynNotchSvfWiring) {
    // Exercises the D-term SVF dynamic notch end-to-end through pidInit()/pidController(),
    // rather than calling svfNotch* directly (the gap CodeRabbit flagged on PR #1329).
    // Verifies: (1) pidInitFilters() seeds dtermNotch at the fixed 400Hz using a real
    // seconds-based dT and gyroConfig()->dyn_notch_q; (2) the runtime update inside
    // pidController() re-seeds it using pidProfile->dterm_dyn_notch_q, not gyroConfig's Q.
    resetTest();

    gyroConfig_System.dyn_notch_axis = RPY;
    gyroConfig_System.dyn_notch_count = 1;
    gyroConfig_System.dyn_notch_q = 350;
    simulatedCenterFreq[FD_ROLL][0] = 300.0f;

    pidProfile->dtermDynNotch = true;
    pidProfile->dterm_dyn_notch_q = 250; // deliberately distinct from gyroConfig_System.dyn_notch_q

    pidInit(pidProfile);

    // dT per pidSetTargetLooptime(): gyro.targetLooptime * pidConfig()->pid_process_denom * 1e-6f
    const float dT = gyro.targetLooptime * pidConfig()->pid_process_denom * 1e-6f;

    // --- Init path: fixed 400Hz notch seeded with gyroConfig()->dyn_notch_q ---
    svfNotchFilter_t expectedAfterInit;
    svfNotchInit(&expectedAfterInit, 400.0f, dT, gyroConfig_System.dyn_notch_q / 100.0f);
    EXPECT_FLOAT_EQ(expectedAfterInit.a1,  dtermNotch[FD_ROLL][0].a1)
        << "dtermNotch init a1 must match svfNotchInit(400Hz, dT, gyroConfig dyn_notch_q)";
    EXPECT_FLOAT_EQ(expectedAfterInit.a2q, dtermNotch[FD_ROLL][0].a2q);
    EXPECT_FLOAT_EQ(expectedAfterInit.fq,  dtermNotch[FD_ROLL][0].fq);

    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);
    pidController(pidProfile, &rollAndPitchTrims, currentTestTime());

    // --- Runtime path: re-seeded at the simulated center freq using pidProfile->dterm_dyn_notch_q ---
    svfNotchFilter_t expectedAfterUpdate;
    svfNotchUpdate(&expectedAfterUpdate, simulatedCenterFreq[FD_ROLL][0], dT, pidProfile->dterm_dyn_notch_q / 100.0f);
    EXPECT_FLOAT_EQ(expectedAfterUpdate.a1,  dtermNotch[FD_ROLL][0].a1)
        << "dtermNotch runtime update a1 must match svfNotchUpdate() called with pidProfile->dterm_dyn_notch_q";
    EXPECT_FLOAT_EQ(expectedAfterUpdate.a2q, dtermNotch[FD_ROLL][0].a2q);
    EXPECT_FLOAT_EQ(expectedAfterUpdate.fq,  dtermNotch[FD_ROLL][0].fq);
    EXPECT_FLOAT_EQ(300.0f, previousNotchCenterFreq[FD_ROLL][0]);

    // Sanity: the two distinct Q values must actually produce distinct coefficients,
    // otherwise the assertions above would pass vacuously regardless of which Q is used.
    EXPECT_NE(expectedAfterInit.a2q, expectedAfterUpdate.a2q);
}

// Runs a sustained sine-wave "vibration" through the real pidInit()/pidController() path for
// several hundred iterations, simulating continuous motor/prop noise at a fixed frequency, and
// measures the settled D-term amplitude at that frequency with the D-term SVF dynamic notch
// enabled vs disabled. Complements testDtermDynNotchSvfWiring's coefficient-level check with a
// behavioral one: does the notch actually suppress the vibration it is tuned to, through the
// production call path. Not a substitute for real-aircraft flight testing (no ESC/motor/airframe
// dynamics, no real gyro noise floor) — a bounded simulated-signal check only.
static float runSimulatedVibration(bool dynNotchEnabled, float loopHz, float vibrationHz, float vibrationAmplitude) {
    resetTest();

    gyro.targetLooptime = static_cast<uint32_t>(1000000.0f / loopHz);
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        pidProfile->dFilter[axis].dLpf = 0;
        pidProfile->dFilter[axis].dLpf2 = 0;
    }
    pidProfile->dtermDynNotch = dynNotchEnabled;
    pidProfile->dterm_dyn_notch_q = 250;
    gyroConfig_System.dyn_notch_axis = RPY;
    gyroConfig_System.dyn_notch_count = 1;
    pidInit(pidProfile);

    simulatedCenterFreq[FD_ROLL][0] = vibrationHz;

    ENABLE_ARMING_FLAG(ARMED);
    pidStabilisationState(PID_STABILISATION_ON);

    const float dT = gyro.targetLooptime * pidConfig()->pid_process_denom * 1e-6f;
    const int settleSamples = 100;
    const int measureSamples = 200;
    float maxAbsD = 0.0f;
    for (int i = 0; i < settleSamples + measureSamples; i++) {
        const float t = i * dT;
        gyro.gyroADCf[FD_ROLL] = vibrationAmplitude * sinf(2.0f * M_PIf * vibrationHz * t);
        pidController(pidProfile, &rollAndPitchTrims, currentTestTime());
        if (i >= settleSamples) {
            maxAbsD = fmaxf(maxAbsD, fabsf(pidData[FD_ROLL].D));
        }
    }
    return maxAbsD;
}

TEST(pidControllerTest, testDtermDynNotchSvfAttenuatesSimulatedVibration) {
    const float loopHz = 1000.0f;              // 1kHz PID loop, clear of #1335's Nyquist-proximity gap
    const float vibrationHz = 120.0f;          // representative low-order motor/prop vibration frequency
    const float vibrationAmplitude = 200.0f;   // deg/s

    const float dNotchOff = runSimulatedVibration(false, loopHz, vibrationHz, vibrationAmplitude);
    const float dNotchOn  = runSimulatedVibration(true,  loopHz, vibrationHz, vibrationAmplitude);

    EXPECT_NE(0.0f, dNotchOff) << "Baseline (no dynamic notch) D-term should react to injected vibration";
    EXPECT_LT(dNotchOn, dNotchOff * 0.3f)
        << "D-term SVF dynamic notch tuned to the injected vibration frequency (" << vibrationHz
        << "Hz) should attenuate settled D-term amplitude by at least 70% vs no notch: "
        << "dNotchOn=" << dNotchOn << " dNotchOff=" << dNotchOff;
}
