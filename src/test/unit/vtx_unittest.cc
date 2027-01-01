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

extern "C" {
    #include "blackbox/blackbox.h"
    #include "build/debug.h"
    #include "common/maths.h"
    #include "config/feature.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"
    #include "fc/config.h"
    #include "fc/controlrate_profile.h"
    #include "fc/fc_core.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/servos.h"
    #include "drivers/vtx_rtc6705.h"
    #include "io/beeper.h"
    #include "io/gps.h"
    #include "io/vtx.h"
    #include "io/vtx_control.h"
    #include "io/vtx_string.h"
    #include "rx/rx.h"
    #include "scheduler/scheduler.h"
    #include "sensors/acceleration.h"
    #include "sensors/gyro.h"
    #include "telemetry/telemetry.h"

    vtxSettingsConfig_t vtxGetSettings(void);

    PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
    PG_REGISTER(blackboxConfig_t, blackboxConfig, PG_BLACKBOX_CONFIG, 0);
    PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
    PG_REGISTER(mixerConfig_t, mixerConfig, PG_MIXER_CONFIG, 0);
    PG_REGISTER(pidConfig_t, pidConfig, PG_PID_CONFIG, 0);
    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER(servoConfig_t, servoConfig, PG_SERVO_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER(telemetryConfig_t, telemetryConfig, PG_TELEMETRY_CONFIG, 0);
    PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);

    // rcCommand is defined in rc_controls.c (compiled), rcData needs to be provided
    int16_t rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    uint16_t averageSystemLoadPercent = 0;
    uint8_t cliMode = 0;
    uint8_t debugMode = 0;
    int16_t debug[DEBUG16_VALUE_COUNT];
    pidProfile_t *currentPidProfile;
    controlRateConfig_t *currentControlRateProfile;
    attitudeEulerAngles_t attitude;
    gpsSolutionData_t gpsSol;
    uint32_t targetPidLooptime;
    bool cmsInMenu = false;
    float axisPID_P[3], axisPID_I[3], axisPID_D[3], axisPIDSum[3];
    rxRuntimeConfig_t rxRuntimeConfig = {};

    void vtxUpdateActivatedChannel(void);
    extern uint8_t locked; // STATIC_UNIT_TESTED in vtx_control.c, reset per test
}

uint32_t simulationFeatureFlags = 0;
uint32_t simulationTime = 0;
bool gyroCalibDone = false;
bool simulationHaveRx = false;

const char * const powerNames[4] ={ "---", "LV1", "LV2", "LV3"} ;
static vtxDevice_t testVtxDevice = {
    .vTable = NULL,
    .capability = {
        .bandCount = 5,
        .channelCount = 8,
        .powerCount = 3,
        .filler = 0
    },
    .frequencyTable = NULL,
    .bandNames = (char **)vtx58BandNames,
    .channelNames = (char **)vtx58ChannelNames,
    .powerNames = (char **)powerNames,
    .frequency = 0,
    .band = 0,
    .channel = 0,
    .powerIndex = 0,
    .pitMode = 0
};

#include "gtest/gtest.h"

TEST(VtxTest, PitMode)
{
    // given
    modeActivationConditionsMutable(0)->auxChannelIndex = 0;
    modeActivationConditionsMutable(0)->modeId = BOXVTXPITMODE;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1750);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MAX);

    // and
    vtxSettingsConfigMutable()->band = 0;
    vtxSettingsConfigMutable()->freq = 5800;
    vtxSettingsConfigMutable()->pitModeFreq = 5300;

    // expect
    EXPECT_EQ(5800, vtxGetSettings().freq);

    // and
    // enable vtx pit mode
    rcData[AUX1] = 1800;

    // when
    updateActivatedModes();

    // expect
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXVTXPITMODE));
    EXPECT_EQ(5300, vtxGetSettings().freq);
}

static vtxDevType_e cycleTestType = VTXDEV_SMARTAUDIO;
static uint8_t cycleTestPower = 0;
static vtxDevType_e cycleTestGetDeviceType(const vtxDevice_t *) { return cycleTestType; }
static bool cycleTestGetPowerIndex(const vtxDevice_t *, uint8_t *pIndex) { *pIndex = cycleTestPower; return true; }
static const vtxVTable_t cycleTestVTable = {
    .process = NULL,
    .getDeviceType = cycleTestGetDeviceType,
    .isReady = NULL,
    .setBandAndChannel = NULL,
    .setPowerByIndex = NULL,
    .setPitMode = NULL,
    .setFrequency = NULL,
    .getBandAndChannel = NULL,
    .getPowerIndex = cycleTestGetPowerIndex,
    .getPitMode = NULL,
    .getFrequency = NULL,
};
static vtxDevice_t cycleDevice = {
    .vTable = &cycleTestVTable,
    .capability = { .bandCount = 0, .channelCount = 0, .powerCount = 0, .filler = 0 },
    .frequencyTable = NULL,
    .bandNames = NULL,
    .channelNames = NULL,
    .powerNames = NULL,
    .frequency = 0,
    .band = 0,
    .channel = 0,
    .powerIndex = 0,
    .pitMode = 0
};

// Runs one LED-button power cycle step from the given device power and returns the stored power.
static int cyclePowerFrom(vtxDevType_e type, uint8_t count, uint8_t devicePower)
{
    cycleDevice.capability.powerCount = count;
    cycleTestType = type;
    cycleTestPower = devicePower;
    vtxCommonSetDevice(&cycleDevice);
    vtxSettingsConfigMutable()->power = 99;
    vtxCyclePower(+1);
    const int stored = vtxSettingsConfig()->power;
    vtxCommonSetDevice(NULL);
    return stored;
}

TEST(VtxTest, CyclePowerOneOriginDriversWrapToLevelOne)
{
    const vtxDevType_e types[] = { VTXDEV_SMARTAUDIO, VTXDEV_TRAMP, VTXDEV_BEESIGN };
    const uint8_t counts[] = { 4, 5, 2 };
    for (int i = 0; i < 3; i++) {
        // top level wraps to 1, never to 0 (index 0 is ignored by these drivers)
        EXPECT_EQ(1, cyclePowerFrom(types[i], counts[i], counts[i])) << "type " << types[i];
        // lower levels step up by one
        EXPECT_EQ(2, cyclePowerFrom(types[i], counts[i], 1)) << "type " << types[i];
    }
}

// This test build defines neither a power pin nor dynamic power: index 0 cannot switch the chip off.
static_assert(VTX_RTC6705_MIN_POWER == 1, "the RTC6705 range tests assume the no-pin minimum");

TEST(VtxTest, CyclePowerRtc6705WrapsToTheLowestValidLevel)
{
    // indexes MIN..2 (this build has no power pin: MIN is 1, index 0 cannot switch the chip off)
    EXPECT_EQ(VTX_RTC6705_MIN_POWER + 1, cyclePowerFrom(VTXDEV_RTC6705, 3, VTX_RTC6705_MIN_POWER));
    EXPECT_EQ(2, cyclePowerFrom(VTXDEV_RTC6705, 3, 1));
    EXPECT_EQ(VTX_RTC6705_MIN_POWER, cyclePowerFrom(VTXDEV_RTC6705, 3, 2));
}

TEST(VtxTest, PowerIndexRangePerDeviceType)
{
    cycleDevice.capability.powerCount = 3;
    cycleTestType = VTXDEV_RTC6705;
    vtxCommonSetDevice(&cycleDevice);
    EXPECT_EQ(VTX_RTC6705_MIN_POWER == 0, vtxIsPowerIndexValid(&cycleDevice, 0));
    EXPECT_TRUE(vtxIsPowerIndexValid(&cycleDevice, 1));
    EXPECT_TRUE(vtxIsPowerIndexValid(&cycleDevice, 2));
    EXPECT_FALSE(vtxIsPowerIndexValid(&cycleDevice, 3));
    EXPECT_FALSE(vtxIsPowerIndexValid(&cycleDevice, 255));

    cycleDevice.capability.powerCount = 4;
    cycleTestType = VTXDEV_SMARTAUDIO;
    EXPECT_FALSE(vtxIsPowerIndexValid(&cycleDevice, 0));
    EXPECT_TRUE(vtxIsPowerIndexValid(&cycleDevice, 1));
    EXPECT_TRUE(vtxIsPowerIndexValid(&cycleDevice, 4));
    EXPECT_FALSE(vtxIsPowerIndexValid(&cycleDevice, 5));
    vtxCommonSetDevice(NULL);
}

void ResetVtxActivationConditions(void) {
    for (uint8_t index = 0; index < MAX_CHANNEL_ACTIVATION_CONDITION_COUNT; index++) {
        vtxChannelActivationCondition_t *cac = &vtxConfigMutable()->vtxChannelActivationConditions[index];
        memset(cac, 0, sizeof(*cac));
    }
}

void ResetVtxConfig(void) {
    vtxSettingsConfig_s *vtxConfig = vtxSettingsConfigMutable();
    vtxConfig->band = 0;
    vtxConfig->channel = 0;
    vtxConfig->power = 0;
    locked = 0;
    DISABLE_ARMING_FLAG(ARMED);
}



TEST(VtxTest, VtxCanUpdateVtxWithActivationCondition)
{
    vtxCommonSetDevice(&testVtxDevice);
    ResetVtxActivationConditions();
    ResetVtxConfig();

    const vtxSettingsConfig_s *actualVtxConfig = vtxSettingsConfig();
    vtxUpdateActivatedChannel();

    EXPECT_EQ(0, actualVtxConfig->band);
    EXPECT_EQ(0, actualVtxConfig->channel);
    EXPECT_EQ(0, actualVtxConfig->power);


    // let's set condition number 1
    vtxChannelActivationCondition_t *cac1 = &vtxConfigMutable()->vtxChannelActivationConditions[1];
    cac1->auxChannelIndex = 0; // zero indexed, 0 is aux1
    cac1->band = 5;
    cac1->channel = 2;
    cac1->power = 3;
    (&cac1->range)->startStep = CHANNEL_VALUE_TO_STEP(1900);
    (&cac1->range)->endStep = CHANNEL_VALUE_TO_STEP(2000);
    // setup condition number 2
    vtxChannelActivationCondition_t *cac2 = &vtxConfigMutable()->vtxChannelActivationConditions[2];
    cac2->auxChannelIndex = 0; // zero indexed, 0 is aux1
    cac2->band = 4;
    cac2->channel = 1;
    cac2->power = 1;
    (&cac2->range)->startStep = CHANNEL_VALUE_TO_STEP(1500);
    (&cac2->range)->endStep = CHANNEL_VALUE_TO_STEP(1800);

    // set actual channel to low "inactive" value
    rcData[AUX1] = 1000;
    vtxUpdateActivatedChannel(); // band, channel and power should remain at 0 as aux channel not active

    EXPECT_EQ(0, actualVtxConfig->band);
    EXPECT_EQ(0, actualVtxConfig->channel);
    EXPECT_EQ(0, actualVtxConfig->power);

    // set AUX1 to match condition 1
    rcData[AUX1] = 1950;
    // actualVtxConfig should be updated
    vtxUpdateActivatedChannel();

    EXPECT_EQ(cac1->band, actualVtxConfig->band);
    EXPECT_EQ(cac1->channel, actualVtxConfig->channel);
    EXPECT_EQ(cac1->power, actualVtxConfig->power);

    // set AUX1 to match condition 2
    rcData[AUX1] = 1650;
    // actualVtxConfig should be updated
    vtxUpdateActivatedChannel();

    EXPECT_EQ(cac2->band, actualVtxConfig->band);
    EXPECT_EQ(cac2->channel, actualVtxConfig->channel);
    EXPECT_EQ(cac2->power, actualVtxConfig->power);
}

TEST(VtxTest, VtxAppliesEveryActiveConditionInOnePass)
{
    vtxCommonSetDevice(&testVtxDevice);
    ResetVtxActivationConditions();
    ResetVtxConfig();

    // three conditions on one switch range, each setting a different field
    for (int index = 1; index <= 3; index++) {
        vtxChannelActivationCondition_t *cac = &vtxConfigMutable()->vtxChannelActivationConditions[index];
        cac->auxChannelIndex = 0;
        (&cac->range)->startStep = CHANNEL_VALUE_TO_STEP(1500);
        (&cac->range)->endStep = CHANNEL_VALUE_TO_STEP(2000);
    }
    vtxConfigMutable()->vtxChannelActivationConditions[1].band = 5;
    vtxConfigMutable()->vtxChannelActivationConditions[2].channel = 3;
    vtxConfigMutable()->vtxChannelActivationConditions[3].power = 2;

    rcData[AUX1] = 1800;
    vtxUpdateActivatedChannel();

    const vtxSettingsConfig_s *actualVtxConfig = vtxSettingsConfig();
    EXPECT_EQ(5, actualVtxConfig->band);
    EXPECT_EQ(3, actualVtxConfig->channel);
    EXPECT_EQ(2, actualVtxConfig->power);
}

TEST(VtxTest, VtxOverlappingConditionsDoNotAlternateAndHighestIndexWins)
{
    vtxCommonSetDevice(&testVtxDevice);
    ResetVtxActivationConditions();
    ResetVtxConfig();

    for (int index = 1; index <= 2; index++) {
        vtxChannelActivationCondition_t *cac = &vtxConfigMutable()->vtxChannelActivationConditions[index];
        cac->auxChannelIndex = 0;
        cac->channel = index;
        (&cac->range)->startStep = CHANNEL_VALUE_TO_STEP(1500);
        (&cac->range)->endStep = CHANNEL_VALUE_TO_STEP(2000);
    }

    rcData[AUX1] = 1800;
    const vtxSettingsConfig_s *actualVtxConfig = vtxSettingsConfig();
    for (int pass = 0; pass < 4; pass++) {
        vtxUpdateActivatedChannel();
        EXPECT_EQ(2, actualVtxConfig->channel) << "pass " << pass;
    }
}

TEST(VtxTest, VtxShouldNotUpdateBandAndChannelOnceArmed)
{
    vtxCommonSetDevice(&testVtxDevice);

    ResetVtxActivationConditions();
    ResetVtxConfig();

    const vtxSettingsConfig_s *actualVtxConfig = vtxSettingsConfig();
    vtxUpdateActivatedChannel();

    EXPECT_EQ(0, actualVtxConfig->band);
    EXPECT_EQ(0, actualVtxConfig->channel);
    EXPECT_EQ(0, actualVtxConfig->power);

    // let's set condition number 1
    vtxChannelActivationCondition_t *cac1 = &vtxConfigMutable()->vtxChannelActivationConditions[1];

    cac1->auxChannelIndex = 0;
    cac1->band = 5;
    cac1->channel = 2;
    cac1->power = 3;
    (&cac1->range)->startStep = CHANNEL_VALUE_TO_STEP(1000);
    (&cac1->range)->endStep = CHANNEL_VALUE_TO_STEP(1500);

    // setup condition number 2
    vtxChannelActivationCondition_t *cac2 = &vtxConfigMutable()->vtxChannelActivationConditions[2];
    cac2->auxChannelIndex = 0; // zero indexed, 0 is aux1
    cac2->band = 4;
    cac2->channel = 1;
    cac2->power = 1;
    (&cac2->range)->startStep = CHANNEL_VALUE_TO_STEP(1500);
    (&cac2->range)->endStep = CHANNEL_VALUE_TO_STEP(2000);

    rcData[AUX1] = 1200;
    // set actual channel to low "inactive" value
    vtxUpdateActivatedChannel(); // band, channel and power should remain at 0 as aux channel not active

    EXPECT_EQ(cac1->band, actualVtxConfig->band);
    EXPECT_EQ(cac1->channel, actualVtxConfig->channel);
    EXPECT_EQ(cac1->power, actualVtxConfig->power);

    // Arm the quad. this should lock band and channel settings
    ENABLE_ARMING_FLAG(ARMED);

    // set AUX1 to condition2 state
    rcData[AUX1] = 1800;
    vtxUpdateActivatedChannel();

    // band and channel should stay as condition1 because quad has been armed
    EXPECT_EQ(cac1->band, actualVtxConfig->band);
    EXPECT_EQ(cac1->channel, actualVtxConfig->channel);
    // power can change in flight, it should change to condition2
    EXPECT_EQ(cac2->power, actualVtxConfig->power);
}


TEST(VtxTest, ActivationConditionBandAboveDeviceBandCountIsNotApplied)
{
    vtxCommonSetDevice(&testVtxDevice); // five bands
    ResetVtxActivationConditions();
    ResetVtxConfig();
    vtxSettingsConfigMutable()->band = 2;
    vtxSettingsConfigMutable()->channel = 2;
    vtxChannelActivationCondition_t *cac = &vtxConfigMutable()->vtxChannelActivationConditions[0];
    cac->auxChannelIndex = 0;
    cac->band = 6;
    cac->channel = 7;
    (&cac->range)->startStep = CHANNEL_VALUE_TO_STEP(1000);
    (&cac->range)->endStep = CHANNEL_VALUE_TO_STEP(2000);
    rcData[AUX1] = 1500;
    vtxUpdateActivatedChannel();
    EXPECT_EQ(2, vtxSettingsConfig()->band);
    EXPECT_EQ(7, vtxSettingsConfig()->channel);
    vtxCommonSetDevice(NULL);
}


// Expected values come from the cited band tables (vendor manual, open-source flight stack, vtx table guides).
TEST(VtxStringTest, LowRaceBandIsBandSixAndKeepsBandsOneToFive)
{
    // Bands 1-5 keep their position and values
    EXPECT_EQ(5865, vtx58_Bandchan2Freq(1, 1));
    EXPECT_EQ(5725, vtx58_Bandchan2Freq(1, 8));
    EXPECT_EQ(5733, vtx58_Bandchan2Freq(2, 1));
    EXPECT_EQ(5945, vtx58_Bandchan2Freq(3, 8));
    EXPECT_EQ(5740, vtx58_Bandchan2Freq(4, 1));
    EXPECT_EQ(5658, vtx58_Bandchan2Freq(5, 1));
    EXPECT_EQ(5917, vtx58_Bandchan2Freq(5, 8));

    // Band 6 (LowRace, letter L): 5362 5399 5436 5473 5510 5547 5584 5621
    static const uint16_t lowRace[8] = { 5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621 };
    for (int ch = 1; ch <= 8; ch++) {
        EXPECT_EQ(lowRace[ch - 1], vtx58_Bandchan2Freq(6, ch)) << "channel " << ch;
        uint8_t band = 0, chan = 0;
        EXPECT_TRUE(vtx58_Freq2Bandchan(lowRace[ch - 1], &band, &chan));
        EXPECT_EQ(6, band);
        EXPECT_EQ(ch, chan);
    }
    EXPECT_EQ('L', vtx58BandLetter[6]);
    EXPECT_EQ('R', vtx58BandLetter[5]);
    EXPECT_STREQ("LOW RACE", vtx58BandNames[6]);
    EXPECT_EQ(6, VTX_SETTINGS_MAX_BAND);
}

TEST(VtxStringTest, OutOfRangeBandAndChannelReturnZero)
{
    EXPECT_EQ(0, vtx58_Bandchan2Freq(0, 1));
    EXPECT_EQ(0, vtx58_Bandchan2Freq(7, 1));
    EXPECT_EQ(0, vtx58_Bandchan2Freq(255, 1));
    EXPECT_EQ(0, vtx58_Bandchan2Freq(6, 0));
    EXPECT_EQ(0, vtx58_Bandchan2Freq(6, 9));
}

TEST(VtxStringTest, FrequencyLookupKeepsOverlapRuleAndRespectsBandLimit)
{
    uint8_t band = 0, chan = 0;
    // 5880 is in Fatshark 8 and Race 7; Race wins (unchanged)
    EXPECT_TRUE(vtx58_Freq2Bandchan(5880, &band, &chan));
    EXPECT_EQ(5, band);
    EXPECT_EQ(7, chan);
    // Unknown frequency
    EXPECT_FALSE(vtx58_Freq2Bandchan(5000, &band, &chan));
    EXPECT_EQ(0, band);
    EXPECT_EQ(0, chan);
    // A LowRace frequency is not found when the device supports five bands
    EXPECT_FALSE(vtx58_Freq2BandchanMax(5362, 5, &band, &chan));
    EXPECT_EQ(0, band);
    EXPECT_EQ(0, chan);
    EXPECT_TRUE(vtx58_Freq2BandchanMax(5362, 6, &band, &chan));
    EXPECT_EQ(6, band);
    EXPECT_EQ(1, chan);
    // A limit above the table size is capped
    EXPECT_TRUE(vtx58_Freq2BandchanMax(5621, 200, &band, &chan));
    EXPECT_EQ(6, band);
    EXPECT_EQ(8, chan);
    // Limit zero finds nothing
    EXPECT_FALSE(vtx58_Freq2BandchanMax(5865, 0, &band, &chan));
}

static int bandTestSetCalls = 0;
static uint8_t bandTestLastBand = 0;
static uint8_t bandTestLastChannel = 0;
static vtxDevType_e bandTestGetDeviceType(const vtxDevice_t *) { return VTXDEV_SMARTAUDIO; }
static bool bandTestGetBandAndChannel(const vtxDevice_t *, uint8_t *pBand, uint8_t *pChannel) { *pBand = 4; *pChannel = 1; return true; }
static bool bandTestGetPowerIndex(const vtxDevice_t *, uint8_t *pIndex) { *pIndex = 1; return true; }
static bool bandTestGetPitMode(const vtxDevice_t *, uint8_t *pOnOff) { *pOnOff = 0; return true; }
static bool bandTestGetFrequency(const vtxDevice_t *, uint16_t *pFreq) { *pFreq = 5740; return true; }
static void bandTestProcess(vtxDevice_t *, timeUs_t) {}
static void bandTestSetBandAndChannel(vtxDevice_t *, uint8_t band, uint8_t channel) { bandTestSetCalls++; bandTestLastBand = band; bandTestLastChannel = channel; }
static void bandTestSetPower(vtxDevice_t *, uint8_t) {}
static void bandTestSetPit(vtxDevice_t *, uint8_t) {}
static void bandTestSetFreq(vtxDevice_t *, uint16_t) {}
static const vtxVTable_t bandTestVTable = {
    .process = bandTestProcess,
    .getDeviceType = bandTestGetDeviceType,
    .isReady = NULL,
    .setBandAndChannel = bandTestSetBandAndChannel,
    .setPowerByIndex = bandTestSetPower,
    .setPitMode = bandTestSetPit,
    .setFrequency = bandTestSetFreq,
    .getBandAndChannel = bandTestGetBandAndChannel,
    .getPowerIndex = bandTestGetPowerIndex,
    .getPitMode = bandTestGetPitMode,
    .getFrequency = bandTestGetFrequency,
};
static vtxDevice_t bandTestDevice = {
    .vTable = &bandTestVTable,
    .capability = { .bandCount = 5, .channelCount = 8, .powerCount = 4, .filler = 0 },
    .frequencyTable = NULL,
    .bandNames = NULL,
    .channelNames = NULL,
    .powerNames = NULL,
    .frequency = 0,
    .band = 0,
    .channel = 0,
    .powerIndex = 0,
    .pitMode = 0
};

// Runs enough vtxUpdate passes to reach the band/channel step.
static void runVtxUpdatePasses(void)
{
    for (int i = 0; i < 8; i++) {
        vtxUpdate(i * 1000);
    }
}

TEST(VtxTest, BandAboveDeviceBandCountFallsBackToDefault)
{
    DISABLE_ARMING_FLAG(ARMED);
    ResetVtxActivationConditions();
    ResetVtxConfig();
    bandTestDevice.capability.bandCount = 5;
    vtxCommonSetDevice(&bandTestDevice);
    vtxSettingsConfigMutable()->pitModeFreq = 0; // an earlier test leaves pit mode frequency set
    vtxSettingsConfigMutable()->band = 6;
    vtxSettingsConfigMutable()->channel = 3;
    vtxSettingsConfigMutable()->freq = 5399;
    bandTestSetCalls = 0;
    runVtxUpdatePasses();
    // Five-band device: band 6 is replaced by the default and never sent
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_BAND, vtxSettingsConfig()->band);
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_CHANNEL, vtxSettingsConfig()->channel);
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_FREQ, vtxSettingsConfig()->freq);
    EXPECT_NE(6, bandTestLastBand);

    // Six-band device: band 6 is kept and sent
    bandTestDevice.capability.bandCount = 6;
    vtxSettingsConfigMutable()->band = 6;
    vtxSettingsConfigMutable()->channel = 3;
    runVtxUpdatePasses();
    EXPECT_EQ(6, vtxSettingsConfig()->band);
    EXPECT_EQ(3, vtxSettingsConfig()->channel);
    EXPECT_EQ(6, bandTestLastBand);
    EXPECT_EQ(3, bandTestLastChannel);

    // Band 5 stays valid on a five-band device
    bandTestDevice.capability.bandCount = 5;
    vtxSettingsConfigMutable()->band = 5;
    runVtxUpdatePasses();
    EXPECT_EQ(5, vtxSettingsConfig()->band);
    EXPECT_EQ(5, bandTestLastBand);
    vtxCommonSetDevice(NULL);
}


TEST(VtxTest, ArmingPowerIsTheFlightPowerSelectedWhenArmingStarts)
{
    vtxCommonSetDevice(&testVtxDevice);
    ResetVtxActivationConditions();
    ResetVtxConfig();
    vtxSettingsConfigMutable()->pitModeFreq = 0;
    vtxSettingsConfigMutable()->lowPowerDisarm = 0;
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();

    vtxChannelActivationCondition_t *low = &vtxConfigMutable()->vtxChannelActivationConditions[0];
    low->auxChannelIndex = 0;
    low->power = 2;
    (&low->range)->startStep = CHANNEL_VALUE_TO_STEP(1000);
    (&low->range)->endStep = CHANNEL_VALUE_TO_STEP(1500);
    vtxChannelActivationCondition_t *high = &vtxConfigMutable()->vtxChannelActivationConditions[1];
    high->auxChannelIndex = 0;
    high->power = 3;
    (&high->range)->startStep = CHANNEL_VALUE_TO_STEP(1500);
    (&high->range)->endStep = CHANNEL_VALUE_TO_STEP(2000);

    // The power switch moves just before arming, in the same loop pass as the arm.
    rcData[AUX1] = 1200;
    vtxUpdateActivatedChannel();
    ENABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    EXPECT_EQ(2, vtxGetArmingPower());

    // The switch moves before the shared loop requested the arming power: the new level is the arming request.
    rcData[AUX1] = 1800;
    vtxUpdateActivatedChannel();
    EXPECT_EQ(3, vtxSettingsConfig()->power);
    EXPECT_EQ(3, vtxGetArmingPower());

    // After the shared loop requested the power, no later request is the arming write.
    vtxCloseArmingWindow();
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_POWER, vtxGetArmingPower());
    rcData[AUX1] = 1200;
    vtxUpdateActivatedChannel();
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_POWER, vtxGetArmingPower());

    // The next arming captures again.
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    rcData[AUX1] = 1800;
    vtxUpdateActivatedChannel();
    ENABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    EXPECT_EQ(3, vtxGetArmingPower());
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
}

TEST(VtxTest, ArmingPowerCapturesTheAuxValueAppliedOnTheArmingPass)
{
    vtxCommonSetDevice(&testVtxDevice);
    ResetVtxActivationConditions();
    ResetVtxConfig();
    vtxSettingsConfigMutable()->pitModeFreq = 0;
    vtxSettingsConfigMutable()->lowPowerDisarm = 0;
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();

    vtxChannelActivationCondition_t *low = &vtxConfigMutable()->vtxChannelActivationConditions[0];
    low->auxChannelIndex = 0;
    low->power = 2;
    (&low->range)->startStep = CHANNEL_VALUE_TO_STEP(1000);
    (&low->range)->endStep = CHANNEL_VALUE_TO_STEP(1500);
    vtxChannelActivationCondition_t *high = &vtxConfigMutable()->vtxChannelActivationConditions[1];
    high->auxChannelIndex = 0;
    high->power = 3;
    (&high->range)->startStep = CHANNEL_VALUE_TO_STEP(1500);
    (&high->range)->endStep = CHANNEL_VALUE_TO_STEP(2000);

    rcData[AUX1] = 1200;
    vtxUpdateActivatedChannel();
    EXPECT_EQ(2, vtxSettingsConfig()->power);

    // The switch moves in the same pass that arms: the first call that sees ARMED applies it, then captures.
    rcData[AUX1] = 1800;
    ENABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    EXPECT_EQ(3, vtxSettingsConfig()->power);
    EXPECT_EQ(3, vtxGetArmingPower());

    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
}

static uint8_t windowTestPower = 1;
static vtxDevType_e windowTestGetDeviceType(const vtxDevice_t *) { return VTXDEV_RTC6705; }
static bool windowTestGetPowerIndex(const vtxDevice_t *, uint8_t *pIndex) { *pIndex = windowTestPower; return true; }
static void windowTestSetPowerByIndex(vtxDevice_t *, uint8_t index) { windowTestPower = index; }
static void windowTestProcess(vtxDevice_t *, timeUs_t) {}
static bool windowTestGetBandAndChannel(const vtxDevice_t *, uint8_t *pBand, uint8_t *pChannel) { *pBand = 0; *pChannel = 0; return true; }
static bool windowTestGetPitMode(const vtxDevice_t *, uint8_t *pOnOff) { *pOnOff = 0; return true; }
static bool windowTestGetFrequency(const vtxDevice_t *, uint16_t *pFrequency) { *pFrequency = 0; return true; }
static const vtxVTable_t windowTestVTable = {
    .process = windowTestProcess,
    .getDeviceType = windowTestGetDeviceType,
    .isReady = NULL,
    .setBandAndChannel = NULL,
    .setPowerByIndex = windowTestSetPowerByIndex,
    .setPitMode = NULL,
    .setFrequency = NULL,
    .getBandAndChannel = windowTestGetBandAndChannel,
    .getPowerIndex = windowTestGetPowerIndex,
    .getPitMode = windowTestGetPitMode,
    .getFrequency = windowTestGetFrequency,
};
static vtxDevice_t windowDevice = {
    .vTable = &windowTestVTable,
    .capability = { .bandCount = 0, .channelCount = 0, .powerCount = 3, .filler = 0 },
    .frequencyTable = NULL,
    .bandNames = NULL,
    .channelNames = NULL,
    .powerNames = NULL,
    .frequency = 0,
    .band = 0,
    .channel = 0,
    .powerIndex = 1,
    .pitMode = 0
};

TEST(VtxTest, ArmingPowerIsFixedOnceTheSharedLoopRequestedThePower)
{
    vtxCommonSetDevice(&windowDevice);
    ResetVtxActivationConditions();
    ResetVtxConfig();
    vtxSettingsConfigMutable()->pitModeFreq = 0;
    vtxSettingsConfigMutable()->lowPowerDisarm = 0;
    windowTestPower = 1;
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();

    vtxChannelActivationCondition_t *cac = &vtxConfigMutable()->vtxChannelActivationConditions[0];
    cac->auxChannelIndex = 0;
    cac->power = 2;
    (&cac->range)->startStep = CHANNEL_VALUE_TO_STEP(1000);
    (&cac->range)->endStep = CHANNEL_VALUE_TO_STEP(1500);
    rcData[AUX1] = 1200;
    vtxUpdateActivatedChannel();
    ENABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    EXPECT_EQ(2, vtxGetArmingPower());

    // One pass of the shared loop reaches the power request and closes the arming window.
    for (int i = 0; i < 4; i++) {
        vtxUpdate(0);
    }
    EXPECT_EQ(2, windowTestPower);

    EXPECT_EQ(VTX_SETTINGS_DEFAULT_POWER, vtxGetArmingPower());
    rcData[AUX1] = 1800; // condition inactive: the stored power stays as set below
    vtxSettingsConfigMutable()->power = 1;
    vtxUpdateActivatedChannel();
    vtxSettingsConfigMutable()->power = 2;
    vtxUpdateActivatedChannel();
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_POWER, vtxGetArmingPower());
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    vtxCommonSetDevice(NULL);
}

TEST(VtxTest, ArmingPowerEndsWithoutAWriteWhenPitFrequencyHoldsTheGroundPower)
{
    vtxCommonSetDevice(&windowDevice);
    ResetVtxActivationConditions();
    ResetVtxConfig();
    vtxSettingsConfigMutable()->band = 0;
    vtxSettingsConfigMutable()->lowPowerDisarm = 0;
    vtxSettingsConfigMutable()->pitModeFreq = 5300;
    modeActivationConditionsMutable(0)->auxChannelIndex = 1;
    modeActivationConditionsMutable(0)->modeId = BOXVTXPITMODE;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1750);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MAX);
    windowTestPower = 1;
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();

    vtxChannelActivationCondition_t *cac = &vtxConfigMutable()->vtxChannelActivationConditions[0];
    cac->auxChannelIndex = 0;
    cac->power = 2;
    (&cac->range)->startStep = CHANNEL_VALUE_TO_STEP(1000);
    (&cac->range)->endStep = CHANNEL_VALUE_TO_STEP(1500);
    rcData[AUX1] = 1200;
    rcData[AUX2] = 1000;
    updateActivatedModes();
    vtxUpdateActivatedChannel();
    ENABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    EXPECT_EQ(2, vtxGetArmingPower());

    // The pit frequency becomes active after arming and before the first power request: it holds the ground power.
    rcData[AUX2] = 1800;
    updateActivatedModes();
    for (int i = 0; i < 4; i++) {
        vtxUpdate(0);
    }
    EXPECT_EQ(1, windowTestPower); // no write

    // The override ends in flight: the stored power 2 must not pass as the arming write.
    rcData[AUX2] = 1000;
    updateActivatedModes();
    vtxUpdateActivatedChannel();
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_POWER, vtxGetArmingPower());

    modeActivationConditionsMutable(0)->modeId = (boxId_e)0;
    modeActivationConditionsMutable(0)->range.startStep = 0;
    modeActivationConditionsMutable(0)->range.endStep = 0;
    vtxSettingsConfigMutable()->pitModeFreq = 0;
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    vtxCommonSetDevice(NULL);
}

TEST(VtxTest, ArmingPowerFollowsThePitFrequencyReleasedBeforeTheFirstPowerRequest)
{
    vtxCommonSetDevice(&windowDevice);
    ResetVtxActivationConditions();
    ResetVtxConfig();
    vtxSettingsConfigMutable()->band = 0;
    vtxSettingsConfigMutable()->lowPowerDisarm = 0;
    vtxSettingsConfigMutable()->pitModeFreq = 5300;
    vtxSettingsConfigMutable()->power = 2;
    modeActivationConditionsMutable(0)->auxChannelIndex = 1;
    modeActivationConditionsMutable(0)->modeId = BOXVTXPITMODE;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1750);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MAX);
    windowTestPower = 1;
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();

    // Pit frequency active at arming: the effective power is the ground power.
    rcData[AUX2] = 1800;
    updateActivatedModes();
    ENABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_POWER, vtxGetArmingPower());

    // Released before the first power request: the stored power is the arming request.
    rcData[AUX2] = 1000;
    updateActivatedModes();
    vtxUpdateActivatedChannel();
    EXPECT_EQ(2, vtxGetArmingPower());
    for (int i = 0; i < 4; i++) {
        vtxUpdate(0);
    }
    EXPECT_EQ(2, windowTestPower);
    EXPECT_EQ(VTX_SETTINGS_DEFAULT_POWER, vtxGetArmingPower());

    modeActivationConditionsMutable(0)->modeId = (boxId_e)0;
    modeActivationConditionsMutable(0)->range.startStep = 0;
    modeActivationConditionsMutable(0)->range.endStep = 0;
    vtxSettingsConfigMutable()->pitModeFreq = 0;
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    vtxCommonSetDevice(NULL);
}

// STUBS
extern "C" {
bool vtxRTC6705CanUpdate(void) { return true; }
    uint32_t micros(void) { return simulationTime; }
    uint32_t millis(void) { return micros() / 1000; }
    bool rxIsReceivingSignal(void) { return simulationHaveRx; }

    bool feature(uint32_t f) { return simulationFeatureFlags & f; }
    void warningLedFlash(void) {}
    void warningLedDisable(void) {}
    void warningLedUpdate(void) {}
    void beeper(beeperMode_e) {}
    void beeperConfirmationBeeps(uint8_t) {}
    void beeperWarningBeeps(uint8_t) {}
    void beeperSilence(void) {}
    void systemBeep(bool) {}
    void saveConfigAndNotify(void) {}
    void blackboxFinish(void) {}
    bool accIsCalibrationComplete(void) { return true; }
    bool isBaroCalibrationComplete(void) { return true; }
    bool isGyroCalibrationComplete(void) { return gyroCalibDone; }
    void gyroStartCalibration(bool) {}
    bool isFirstArmingGyroCalibrationRunning(void) { return false; }
    void pidController(const pidProfile_t *, const rollAndPitchTrims_t *, timeUs_t) {}
    void pidStabilisationState(pidStabilisationState_e) {}
    void mixTable(timeUs_t) {};
    void writeMotors(void) {};
    void writeServos(void) {};
    bool calculateRxChannelsAndUpdateFailsafe(timeUs_t) { return true; }
    bool isMixerUsingServos(void) { return false; }
    void gyroUpdate(timeUs_t) {}
    timeDelta_t getTaskDeltaTime(cfTaskId_e) { return 0; }
    void updateRSSI(timeUs_t) {}
    bool failsafeIsMonitoring(void) { return false; }
    void failsafeStartMonitoring(void) {}
    void failsafeUpdateState(void) {}
    bool failsafeIsActive(void) { return false; }
    void pidResetITerm(void) {}
    void updateAdjustmentStates(void) {}
    void processRcAdjustments(controlRateConfig_t *) {}
    void updateGpsWaypointsAndMode(void) {}
    void mspSerialReleaseSharedTelemetryPorts(void) {}
    void telemetryCheckState(void) {}
    void mspSerialAllocatePorts(void) {}
    void gyroReadTemperature(void) {}
    void updateRcCommands(void) {}
    void applyAltHold(void) {}
    void resetYawAxis(void) {}
    int16_t calculateThrottleAngleCorrection(uint8_t) { return 0; }
    void processRcCommand(void) {}
    void updateGpsStateForHomeAndHoldMode(void) {}
    void blackboxUpdate(timeUs_t) {}
    void transponderUpdate(timeUs_t) {}
    void GPS_reset_home_position(void) {}
    uint8_t gnssGetMinSats(void) { return 4; } // GPS_MIN_SAT_COUNT: these tests build without GPS rescue
    void accSetCalibrationCycles(uint16_t) {}
    void baroSetCalibrationCycles(uint16_t) {}
    void changePidProfile(uint8_t) {}
    void changeControlRateProfile(uint8_t) {}
    void dashboardEnablePageCycling(void) {}
    void dashboardDisablePageCycling(void) {}
    void updateRcRefreshRate(timeUs_t) {};
    bool imuQuaternionHeadfreeOffsetSet(void) { return true; }
    void rescheduleTask(cfTaskId_e, uint32_t) {}
    bool usbCableIsInserted(void) { return false; }
    bool usbVcpIsConnected(void) { return false; }
}
