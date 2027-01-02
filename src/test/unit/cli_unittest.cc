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
#include <stdio.h>
#include <stdarg.h>  // Required for va_list, va_start, va_end

#include <limits.h>

#include <math.h>

extern "C" {
    #include "platform.h"
    #include "target.h"
    #include "build/version.h"
    #include "config/feature.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"
    #include "drivers/buf_writer.h"
    #include "drivers/dma.h"
    #include "drivers/dma_reqmap.h"
    #include "drivers/io_impl.h"
    #include "drivers/system.h"
    #include "drivers/vtx_common.h"
    #include "fc/config.h"
    #include "fc/rc_adjustments.h"
    #include "fc/runtime_config.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/servos.h"
    #include "interface/cli.h"
    #include "interface/msp.h"
    #include "interface/msp_box.h"
    #include "interface/settings.h"
    #include "io/beeper.h"
    #include "io/ledstrip.h"
    #include "io/osd.h"
    #include "build/debug.h"
    #include "io/serial.h"
    #include "io/vtx_control.h"
    #include "io/vtx.h"
    #include "pg/beeper.h"
    #include "pg/pg.h"
    #include "rx/rx.h"
    #include "scheduler/scheduler.h"
    #include "sensors/battery.h"

    void cliSet(char *cmdline);
    void cliGet(char *cmdline);
    void cliVtx(char *cmdline);
    void cliSleep(char *cmdline);
    void cliProcess(void);
    void cliEnter(struct serialPort_s *serialPort);
    bool cliIsSleeping(void);

    // dmaoptEntry_t stays opaque here -- its definition is private to cli.c; the test
    // only ever forwards a pointer obtained from findDmaoptEntry() back into
    // printDmaoptClaimStatus(), never dereferences a field directly.
    struct dmaoptEntry_s;
    typedef struct dmaoptEntry_s dmaoptEntry_t;
    const dmaoptEntry_t *findDmaoptEntry(const char *name);
    void printDmaoptClaimStatus(const dmaoptEntry_t *entry, int index, const dmaChannelSpec_t *dmaChannelSpec);
    void printResourceClaimStatus(uint8_t resourceIndex, uint8_t index, ioTag_t ioTag);

    static const int UNIT_TEST_DATA_LENGTH = 3;

    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wc99-designator"
    const clivalue_t valueTable[] = {
        { "array_unit_test",             VAR_INT8  | MODE_ARRAY | MASTER_VALUE, .config.array.length = UNIT_TEST_DATA_LENGTH, PG_RESERVED_FOR_TESTING_1, 0 },
        { "int32_unit_test",             VAR_INT32 | MASTER_VALUE, .config.minmax = { -180, 360 }, PG_RESERVED_FOR_TESTING_2, 0 }
    };
    #pragma GCC diagnostic pop
    const uint16_t valueTableEntryCount = ARRAYLEN(valueTable);
    const lookupTableEntry_t lookupTables[] = {};

    const char *osdGetChipName(void) { return NULL; }
    bool osdIsMspDisplayPort(void) { return false; }


    // storage only: cliSet() compares a value pointer against motorConfigMutable()
    motorConfig_t motorConfig_System;

    PG_REGISTER(osdConfig_t, osdConfig, PG_OSD_CONFIG, 0);
    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
    PG_REGISTER(ledStripConfig_t, ledStripConfig, PG_LED_STRIP_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER(pilotConfig_t, pilotConfig, PG_PILOT_CONFIG, 0);
    PG_REGISTER_ARRAY(adjustmentRange_t, MAX_ADJUSTMENT_RANGE_COUNT, adjustmentRanges, PG_ADJUSTMENT_RANGE_CONFIG, 0);
    PG_REGISTER_ARRAY(modeActivationCondition_t, MAX_MODE_ACTIVATION_CONDITION_COUNT, modeActivationConditions, PG_MODE_ACTIVATION_PROFILE, 0);
    PG_REGISTER(mixerConfig_t, mixerConfig, PG_MIXER_CONFIG, 0);
    PG_REGISTER_ARRAY(motorMixer_t, MAX_SUPPORTED_MOTORS, customMotorMixer, PG_MOTOR_MIXER, 0);
    PG_REGISTER_ARRAY(servoParam_t, MAX_SUPPORTED_SERVOS, servoParams, PG_SERVO_PARAMS, 0);
    PG_REGISTER_ARRAY(servoMixer_t, MAX_SERVO_RULES, customServoMixers, PG_SERVO_MIXER, 0);
    PG_REGISTER(beeperConfig_t, beeperConfig, PG_BEEPER_CONFIG, 0);
    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER(serialConfig_t, serialConfig, PG_SERIAL_CONFIG, 0);
    PG_REGISTER_ARRAY(rxChannelRangeConfig_t, NON_AUX_CHANNEL_COUNT, rxChannelRangeConfigs, PG_RX_CHANNEL_RANGE_CONFIG, 0);
    PG_REGISTER_ARRAY(rxFailsafeChannelConfig_t, MAX_SUPPORTED_RC_CHANNEL_COUNT, rxFailsafeChannelConfigs, PG_RX_FAILSAFE_CHANNEL_CONFIG, 0);
    PG_REGISTER(pidConfig_t, pidConfig, PG_PID_CONFIG, 0);
    PG_REGISTER_WITH_RESET_TEMPLATE(vtxConfig_t, vtxConfig, PG_VTX_CONFIG, 1);
    PG_RESET_TEMPLATE(vtxConfig_t, vtxConfig,
                      .vtxChannelActivationConditions = {},
                      .halfDuplex = true
                     );

    PG_REGISTER_ARRAY_WITH_RESET_FN(int8_t, UNIT_TEST_DATA_LENGTH, unitTestData, PG_RESERVED_FOR_TESTING_1, 0);

    typedef struct int32TestConfig_s {
        int32_t value;
    } int32TestConfig_t;
    PG_REGISTER(int32TestConfig_t, int32TestConfig, PG_RESERVED_FOR_TESTING_2, 0);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wc99-designator"

TEST(CLIUnittest, TestCliSet)
{

    cliSet((char *)"array_unit_test    =   123,  -3  , 1");

    const clivalue_t cval = {
        .name = "array_unit_test",
        .type = MODE_ARRAY | MASTER_VALUE | VAR_INT8,
        .config = {.array.length = UNIT_TEST_DATA_LENGTH},
        .pgn = PG_RESERVED_FOR_TESTING_1,
        .offset = 0
    };

    printf("\n===============================\n");
    int8_t *data = (int8_t *)cliGetValuePointer(&cval);
    for(int i=0; i<UNIT_TEST_DATA_LENGTH; i++){
        printf("data[%d] = %d\n", i, data[i]);
    }
    printf("\n===============================\n");


    EXPECT_EQ(123, data[0]);
    EXPECT_EQ( -3, data[1]);
    EXPECT_EQ(  1, data[2]);

    //cliGet((char *)"osd_item_vbat");
    //EXPECT_EQ(false, false);
}

TEST(CLIUnittest, TestCliSetInt32Signed)
{
    int32_t *value = &int32TestConfig_System.value;

    *value = 0x12345678;
    cliSet((char *)"int32_unit_test = -45");
    EXPECT_EQ(-45, *value);

    cliSet((char *)"int32_unit_test = 0");
    EXPECT_EQ(0, *value);

    cliSet((char *)"int32_unit_test = 360");
    EXPECT_EQ(360, *value);

    cliSet((char *)"int32_unit_test = -180");
    EXPECT_EQ(-180, *value);

    // past the limits: rejected, not clamped, so the value stays
    cliSet((char *)"int32_unit_test = 100");
    cliSet((char *)"int32_unit_test = -181");
    EXPECT_EQ(100, *value);
    cliSet((char *)"int32_unit_test = 361");
    EXPECT_EQ(100, *value);
}

static uint32_t unitTestMillis = 0;
static const char *unitTestRx = "";  // bytes the stub serial port hands to cliProcess()
static size_t unitTestRxPos = 0;

static_assert(CLI_SLEEP_SECONDS_MIN == 1, "sleep minimum is pinned");
static_assert(CLI_SLEEP_SECONDS_MAX == 255, "sleep maximum is pinned");

class CliSleepTest : public ::testing::Test {
protected:
    void SetUp() override {
        unitTestMillis += 256u * 1000u;  // past any earlier deadline
        EXPECT_FALSE(cliIsSleeping());    // clears the sleep state
        start = unitTestMillis;
    }
    uint32_t start;
};

TEST_F(CliSleepTest, MinimumPausesForOneSecond)
{
    char cmd[] = "1";
    cliSleep(cmd);
    EXPECT_TRUE(cliIsSleeping());
    unitTestMillis = start + 999;
    EXPECT_TRUE(cliIsSleeping());
    unitTestMillis = start + 1000;
    EXPECT_FALSE(cliIsSleeping());
}

TEST_F(CliSleepTest, MaximumPausesForFullRange)
{
    char cmd[] = "255";
    cliSleep(cmd);
    unitTestMillis = start + 254999;
    EXPECT_TRUE(cliIsSleeping());
    unitTestMillis = start + 255000;
    EXPECT_FALSE(cliIsSleeping());
}

TEST_F(CliSleepTest, PastLimitAndMalformedInputDoNotPause)
{
    const char *bad[] = { "0", "256", "5000", "-1", "x", "5x", "" };
    for (const char *text : bad) {
        char cmd[16];
        snprintf(cmd, sizeof(cmd), "%s", text);
        cliSleep(cmd);
        EXPECT_FALSE(cliIsSleeping()) << "input '" << text << "'";
    }
}

TEST_F(CliSleepTest, DeadlineSurvivesMillisWraparound)
{
    unitTestMillis = 0xFFFFFFFFu - 500u;
    start = unitTestMillis;
    char cmd[] = "1";
    cliSleep(cmd);
    EXPECT_TRUE(cliIsSleeping());
    unitTestMillis = start + 1000u;  // wraps to 499
    EXPECT_FALSE(cliIsSleeping());
}

TEST_F(CliSleepTest, RangeErrorIsPrintedForBoundsPastTheLimit)
{
    const char *bad[] = { "0", "256" };
    for (const char *text : bad) {
        char cmd[16];
        snprintf(cmd, sizeof(cmd), "%s", text);
        testing::internal::CaptureStdout();
        cliSleep(cmd);
        const std::string out = testing::internal::GetCapturedStdout();
        EXPECT_NE(std::string::npos, out.find("sleep <1-255> seconds")) << "input '" << text << "'";
    }
}

TEST_F(CliSleepTest, InputStaysUnreadDuringSleepAndIsReadAfter)
{
    serialPort_t port;
    memset(&port, 0, sizeof(port));
    cliEnter(&port);

    unitTestRx = "sleep 2\rabc\r";
    unitTestRxPos = 0;
    cliProcess();  // runs "sleep 2", then stops reading
    EXPECT_TRUE(cliIsSleeping());
    EXPECT_EQ(4u, serialRxBytesWaiting(&port));  // "abc\r" is still queued

    unitTestMillis = start + 1999;
    cliProcess();
    EXPECT_EQ(4u, serialRxBytesWaiting(&port));

    unitTestMillis = start + 2000;
    cliProcess();
    EXPECT_EQ(0u, serialRxBytesWaiting(&port));  // read once the pause ends
    unitTestRx = "";
    unitTestRxPos = 0;
}

TEST(CLIUnittest, TestCliVtx)
{
    // check condition 6 is empty to start with
    const vtxChannelActivationCondition_t *cac6 = &vtxConfig()->vtxChannelActivationConditions[6];
    EXPECT_EQ(0, cac6->auxChannelIndex);
    EXPECT_EQ(0, cac6->band);
    EXPECT_EQ(0, cac6->channel);
    EXPECT_EQ(0, cac6->power);
    EXPECT_EQ(0, cac6->power);
    EXPECT_EQ(900, MODE_STEP_TO_CHANNEL_VALUE(cac6->range.startStep));
    EXPECT_EQ(900, MODE_STEP_TO_CHANNEL_VALUE(cac6->range.endStep));

    // set condition 6
    char str[] = "6 6 1 2 3 925 1300";
    cliVtx(str);

    EXPECT_EQ(6, cac6->auxChannelIndex);
    EXPECT_EQ(1, cac6->band);
    EXPECT_EQ(2, cac6->channel);
    EXPECT_EQ(3, cac6->power);
    EXPECT_EQ(3, cac6->power);
    EXPECT_EQ(925, MODE_STEP_TO_CHANNEL_VALUE(cac6->range.startStep));
    EXPECT_EQ(1300, MODE_STEP_TO_CHANNEL_VALUE(cac6->range.endStep));

    // set condition 2
    char str2[] = "2 1 2 3 4 1500 2100";
    cliVtx(str2);

    const vtxChannelActivationCondition_t *cac2 = &vtxConfig()->vtxChannelActivationConditions[2];
    EXPECT_EQ(1, cac2->auxChannelIndex);
    EXPECT_EQ(2, cac2->band);
    EXPECT_EQ(3, cac2->channel);
    EXPECT_EQ(4, cac2->power);
    EXPECT_EQ(1500, MODE_STEP_TO_CHANNEL_VALUE(cac2->range.startStep));
    EXPECT_EQ(2100, MODE_STEP_TO_CHANNEL_VALUE(cac2->range.endStep));


    // test we can reset existing condition
    // by providing 0 vaues, the condition should be reset (and error shown to the user)
    char str3[] = "2 0 0 0 0 0 0";
    cliVtx(str3);

    EXPECT_EQ(0, cac2->auxChannelIndex);
    EXPECT_EQ(0, cac2->band);
    EXPECT_EQ(0, cac2->channel);
    EXPECT_EQ(0, cac2->power);
    EXPECT_EQ(900, MODE_STEP_TO_CHANNEL_VALUE(cac2->range.startStep));
    EXPECT_EQ(900, MODE_STEP_TO_CHANNEL_VALUE(cac2->range.endStep));
}
TEST(CLIUnittest, TestCliVtxInvalidArgumentCount)
{
    // cli expects 7 total arguments (condition index + 6 parameters)
    char correctCmd[] = "1 1 2 3 4 1000 2000";
    cliVtx(correctCmd);  // load some data into condition 1
    const vtxChannelActivationCondition_t *cac1 = &vtxConfig()->vtxChannelActivationConditions[1];
    EXPECT_EQ(1, cac1->auxChannelIndex);
    EXPECT_EQ(2, cac1->band);
    EXPECT_EQ(3, cac1->channel);
    EXPECT_EQ(4, cac1->power);
    EXPECT_EQ(1000, MODE_STEP_TO_CHANNEL_VALUE(cac1->range.startStep));
    EXPECT_EQ(2000, MODE_STEP_TO_CHANNEL_VALUE(cac1->range.endStep));
    char str[] = "1 0 0 0 0";  // 5 arguments, should throw an error and reset the line 1
    cliVtx(str);
    EXPECT_EQ(0, cac1->auxChannelIndex);
    EXPECT_EQ(0, cac1->band);
    EXPECT_EQ(0, cac1->channel);
    EXPECT_EQ(0, cac1->power);
    EXPECT_EQ(900, MODE_STEP_TO_CHANNEL_VALUE(cac1->range.startStep));
    EXPECT_EQ(900, MODE_STEP_TO_CHANNEL_VALUE(cac1->range.endStep));

    // Recreate correctCmd before second call—cliVtx may modify the buffer in-place
    char correctCmd2[] = "1 1 2 3 4 1000 2000";
    cliVtx(correctCmd2);  // load some more data into condition 1 so we have something to reset

    char tooManyArgs[] = "1 0 0 0 0 100 200 300";  // 8 tokens (index + 7 values), expects 6
    cliVtx(tooManyArgs); //should throw an cli error and reset the line 1
    EXPECT_EQ(0, cac1->auxChannelIndex);
    EXPECT_EQ(0, cac1->band);
    EXPECT_EQ(0, cac1->channel);
    EXPECT_EQ(0, cac1->power);
    EXPECT_EQ(900, MODE_STEP_TO_CHANNEL_VALUE(cac1->range.startStep));
    EXPECT_EQ(900, MODE_STEP_TO_CHANNEL_VALUE(cac1->range.endStep));
}

#pragma GCC diagnostic pop

// dmaGetIdentifier/dmaGetOwner/dmaGetResourceIndex are stubbed (below) as test-controllable
// fakes; these globals select what each call returns for the current test case.
static dmaIdentifier_e fakeDmaIdentifier;
static resourceOwner_e fakeDmaOwner;
static uint8_t fakeDmaResourceIndex;

class DmaoptClaimStatusTest : public ::testing::Test {
protected:
    void SetUp() override {
        cliMode = 1;
        fakeDmaIdentifier = static_cast<dmaIdentifier_e>(1); // any identifier != DMA_NONE
        fakeDmaOwner = OWNER_FREE;
        fakeDmaResourceIndex = 0;
        entry = findDmaoptEntry("UART_TX");
    }

    const dmaoptEntry_t *entry;
    dmaChannelSpec_t spec = {};
};

TEST_F(DmaoptClaimStatusTest, FindsUartTxEntry)
{
    ASSERT_NE(nullptr, entry);
}

TEST_F(DmaoptClaimStatusTest, OwnClaimPrintsNothing)
{
    fakeDmaOwner = OWNER_SERIAL_TX;
    fakeDmaResourceIndex = RESOURCE_INDEX(0);

    testing::internal::CaptureStdout();
    printDmaoptClaimStatus(entry, 0, &spec);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_TRUE(output.empty());
}

TEST_F(DmaoptClaimStatusTest, FreeOwnerPrintsNothing)
{
    fakeDmaOwner = OWNER_FREE;

    testing::internal::CaptureStdout();
    printDmaoptClaimStatus(entry, 0, &spec);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_TRUE(output.empty());
}

TEST_F(DmaoptClaimStatusTest, ConflictWithResourceIndexPrintsIndexSuffix)
{
    fakeDmaOwner = OWNER_SPI_SDI;
    fakeDmaResourceIndex = 3;

    testing::internal::CaptureStdout();
    printDmaoptClaimStatus(entry, 0, &spec);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(std::string::npos, output.find("# UART_TX 1: CLAIMED BY SPI_SDI 3"));
}

TEST_F(DmaoptClaimStatusTest, ConflictWithoutResourceIndexOmitsSuffix)
{
    fakeDmaOwner = OWNER_ADC;
    fakeDmaResourceIndex = 0;

    testing::internal::CaptureStdout();
    printDmaoptClaimStatus(entry, 0, &spec);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(std::string::npos, output.find("# UART_TX 1: CLAIMED BY ADC\r\n"));
}

TEST_F(DmaoptClaimStatusTest, InvalidIdentifierPrintsMapError)
{
    fakeDmaIdentifier = DMA_NONE;

    testing::internal::CaptureStdout();
    printDmaoptClaimStatus(entry, 0, &spec);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(std::string::npos, output.find("# UART_TX 1: DMA MAP ERROR"));
}

class DmaoptAdcClaimStatusTest : public DmaoptClaimStatusTest {
protected:
    void SetUp() override {
        DmaoptClaimStatusTest::SetUp();
        entry = findDmaoptEntry("ADC");
    }
};

TEST_F(DmaoptAdcClaimStatusTest, FindsAdcEntryCaseInsensitively)
{
    ASSERT_NE(nullptr, entry);
    EXPECT_EQ(entry, findDmaoptEntry("adc"));
}

TEST_F(DmaoptAdcClaimStatusTest, OwnClaimPrintsNothingForAnyDeviceIndex)
{
    // adcInit() claims its stream with resource index 0 regardless of which ADC device it drives.
    ASSERT_NE(nullptr, entry);
    fakeDmaOwner = OWNER_ADC;
    fakeDmaResourceIndex = 0;

    testing::internal::CaptureStdout();
    printDmaoptClaimStatus(entry, 0, &spec);
    printDmaoptClaimStatus(entry, 2, &spec);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_TRUE(output.empty());
}

TEST_F(DmaoptAdcClaimStatusTest, ForeignClaimNamesTheOtherOwner)
{
    ASSERT_NE(nullptr, entry);
    fakeDmaOwner = OWNER_SPI_SDI;
    fakeDmaResourceIndex = 2;

    testing::internal::CaptureStdout();
    printDmaoptClaimStatus(entry, 0, &spec);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(std::string::npos, output.find("# ADC 1: CLAIMED BY SPI_SDI 2"));
}

TEST_F(DmaoptAdcClaimStatusTest, FreeOwnerPrintsNothing)
{
    ASSERT_NE(nullptr, entry);
    fakeDmaOwner = OWNER_FREE;

    testing::internal::CaptureStdout();
    printDmaoptClaimStatus(entry, 1, &spec);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_TRUE(output.empty());
}

// timerGetOwner()/timerGetOwnerResourceIndex() are stubbed (below) as test-controllable fakes;
// these globals select what each returns for the current test case.
static resourceOwner_e fakeTimerOwner;
static uint8_t fakeTimerOwnerIndex;

class ResourceClaimStatusTest : public ::testing::Test {
protected:
    void SetUp() override {
        cliMode = 1;
        fakeTimerOwner = OWNER_FREE;
        fakeTimerOwnerIndex = 0;
    }

    // resourceTable[0] is OWNER_BEEPER (USE_BEEPER is on via test/unit/target.h); MOTOR is the
    // next unconditional entry, and multi-instance (maxIndex == MAX_SUPPORTED_MOTORS).
    static const uint8_t motorResourceIndex = 1;
    static const ioTag_t fakeIoTag = 1;
};

TEST_F(ResourceClaimStatusTest, OwnClaimPrintsNothing)
{
    fakeTimerOwner = OWNER_MOTOR;
    fakeTimerOwnerIndex = RESOURCE_INDEX(0);

    testing::internal::CaptureStdout();
    printResourceClaimStatus(motorResourceIndex, 0, fakeIoTag);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_TRUE(output.empty());
}

TEST_F(ResourceClaimStatusTest, FreeOwnerPrintsNothing)
{
    fakeTimerOwner = OWNER_FREE;

    testing::internal::CaptureStdout();
    printResourceClaimStatus(motorResourceIndex, 0, fakeIoTag);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_TRUE(output.empty());
}

TEST_F(ResourceClaimStatusTest, UnassignedTagPrintsNothing)
{
    fakeTimerOwner = OWNER_LED_STRIP;

    testing::internal::CaptureStdout();
    printResourceClaimStatus(motorResourceIndex, 0, IO_TAG_NONE);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_TRUE(output.empty());
}

TEST_F(ResourceClaimStatusTest, ConflictPrintsClaimedBy)
{
    fakeTimerOwner = OWNER_LED_STRIP;
    fakeTimerOwnerIndex = 0; // LED_STRIP is single-instance; its driver passes a literal 0

    testing::internal::CaptureStdout();
    printResourceClaimStatus(motorResourceIndex, 0, fakeIoTag);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(std::string::npos, output.find("# MOTOR 1: CLAIMED BY LED_STRIP\r\n"));
}

TEST_F(ResourceClaimStatusTest, SameOwnerDifferentIndexPrintsClaimedByWithIndex)
{
    // Two resourceTable MOTOR entries misconfigured to the same ioTag: this entry (index 0,
    // RESOURCE_INDEX 1) lost the timerAllocate() race to a different MOTOR instance (index 5).
    fakeTimerOwner = OWNER_MOTOR;
    fakeTimerOwnerIndex = 5;

    testing::internal::CaptureStdout();
    printResourceClaimStatus(motorResourceIndex, 0, fakeIoTag);
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(std::string::npos, output.find("# MOTOR 1: CLAIMED BY MOTOR 5\r\n"));
}

// STUBS
extern "C" {

// USE_RESOURCE_MGMT (enabled for this test to reach cliDma/dmaopt) also compiles
// cliResource()/printResource(), which this test suite does not exercise -- link-only stubs.
ioRec_t ioRecs[1];
int IO_GPIOPortIdx(IO_t) { return 0; }
int IO_GPIOPinIdx(IO_t) { return 0; }
IO_t IOGetByTag(ioTag_t) { return NULL; }
ioRec_t *IO_Rec(IO_t) { return &ioRecs[0]; }

int tfp_sprintf(char *s, const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const int ret = vsnprintf(s, 16, fmt, args);
    va_end(args);
    return ret;
}

dmaIdentifier_e dmaGetIdentifier(const dmaResource_t *) { return fakeDmaIdentifier; }
resourceOwner_e dmaGetOwner(dmaIdentifier_e) { return fakeDmaOwner; }
uint8_t dmaGetResourceIndex(dmaIdentifier_e) { return fakeDmaResourceIndex; }
const dmaChannelSpec_t *dmaGetChannelSpecByPeripheral(dmaPeripheral_e, uint8_t, int8_t) { return NULL; }
resourceOwner_e timerGetOwner(ioTag_t) { return fakeTimerOwner; }
uint8_t timerGetOwnerResourceIndex(ioTag_t) { return fakeTimerOwnerIndex; }

float motor_disarmed[MAX_SUPPORTED_MOTORS];

uint16_t batteryWarningVoltage;
uint8_t useHottAlarmSoundPeriod (void) { return 0; }
const uint32_t baudRates[] = {0, 9600, 19200, 38400, 57600, 115200, 230400, 250000, 400000}; // see baudRate_e

uint32_t micros(void) {return 0;}

int32_t getAmperage(void) {
    return 100;
}

uint16_t getBatteryVoltage(void) {
    return 42;
}

batteryState_e getBatteryState(void) {
    return BATTERY_OK;
}

uint8_t calculateBatteryPercentageRemaining(void) {
    return 67;
}

uint8_t getMotorCount() {
    return 4;
}


void setPrintfSerialPort(struct serialPort_s) {}

void tfp_printf(const char * expectedFormat, ...) {
    va_list args;

    va_start(args, expectedFormat);
    vprintf(expectedFormat, args);
    va_end(args);
}


void tfp_format(void *, void (*) (void *, char), const char * expectedFormat, va_list va) {
    vprintf(expectedFormat, va);
}

static const box_t boxes[] = { { 0, "DUMMYBOX", 0 } };
const box_t *findBoxByPermanentId(uint8_t) { return &boxes[0]; }
const box_t *findBoxByBoxId(boxId_e) { return &boxes[0]; }

int8_t unitTestDataArray[UNIT_TEST_DATA_LENGTH];

void pgResetFn_unitTestData(int8_t *ptr) {
    // Reset the full PG memory array (UNIT_TEST_DATA_LENGTH elements)
    memset(ptr, 0, UNIT_TEST_DATA_LENGTH * sizeof(int8_t));
}

uint32_t getBeeperOffMask(void) { return 0; }
uint32_t getPreferredBeeperOffMask(void) { return 0; }

void beeper(beeperMode_e) {}
void beeperSilence(void) {}
void beeperConfirmationBeeps(uint8_t) {}
void beeperWarningBeeps(uint8_t) {}
void beeperUpdate(timeUs_t) {}
uint32_t getArmingBeepTimeMicros(void) {return 0;}
beeperMode_e beeperModeForTableIndex(int) {return BEEPER_SILENCE;}
uint32_t beeperModeMaskForTableIndex(int idx) {UNUSED(idx); return 0;}
const char *beeperNameForTableIndex(int) {return NULL;}
int beeperTableEntryCount(void) {return 0;}
bool isBeeperOn(void) {return false;}
void beeperOffSetAll(uint8_t) {}
void setBeeperOffMask(uint32_t) {}
void setPreferredBeeperOffMask(uint32_t) {}

void beeperOffSet(uint32_t) {}
void beeperOffClear(uint32_t) {}
void beeperOffClearAll(void) {}
bool parseColor(int, const char *) {return false; }
void resetEEPROM(void) {}
void bufWriterFlush(bufWriter_t *) {}
void mixerResetDisarmedMotors(void) {}
void gpsEnablePassthrough(struct serialPort_s *) {}
bool parseLedStripConfig(int, const char *){return false; }
const char rcChannelLetters[] = "AERT12345678abcdefgh";

void parseRcChannels(const char *, rxConfig_t *){}
void mixerLoadMix(int, motorMixer_t *) {}
bool setModeColor(ledModeIndex_e, int, int) { return false; }
float convertExternalToMotor(uint16_t ){ return 1.0; }
uint8_t getCurrentPidProfileIndex(void){ return 1; }
uint8_t getCurrentControlRateProfileIndex(void){ return 1; }
void changeControlRateProfile(uint8_t) {}
void resetAllRxChannelRangeConfigurations(rxChannelRangeConfig_t *) {}
void writeEEPROM() {}
serialPortConfig_t *serialFindPortConfiguration(serialPortIdentifier_e) {return NULL; }
baudRate_e lookupBaudRateIndex(uint32_t){return BAUD_9600; }
serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e){ return NULL; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) { return NULL; }
void serialSetBaudRate(serialPort_t *, uint32_t) {}
void serialSetMode(serialPort_t *, portMode_e) {}
void serialPassthrough(serialPort_t *, serialPort_t *, serialConsumer *, serialConsumer *) {}
uint32_t millis(void) { return unitTestMillis; }
uint8_t getBatteryCellCount(void) { return 1; }
void servoMixerLoadMix(int) {}
const char * getBatteryStateString(void){ return "_getBatteryStateString_"; }
uint8_t debugMode;
int16_t debug[DEBUG16_VALUE_COUNT];
const char * const debugModeNames[DEBUG_COUNT] = { "NONE" };

uint32_t stackTotalSize(void) { return 0x4000; }
uint32_t stackHighMem(void) { return 0x80000000; }
uint16_t getEEPROMConfigSize(void) { return 1024; }

uint8_t __config_start = 0x00;
uint8_t __config_end = 0x10;
uint16_t averageSystemLoadPercent = 0;

timeDelta_t getTaskDeltaTime(cfTaskId_e){ return 0; }
uint16_t currentRxRefreshRate = 9000;
armingDisableFlags_e getArmingDisableFlags(void) { return ARMING_DISABLED_NO_GYRO; }

const char *armingDisableFlagNames[]= {
"DUMMYDISABLEFLAGNAME"
};

void getTaskInfo(cfTaskId_e, cfTaskInfo_t *) {}
void getCheckFuncInfo(cfCheckFuncInfo_t *) {}
void schedulerResetTaskMaxExecutionTime(cfTaskId_e) {}

const char * const targetName = "UNITTEST";
const char* const buildDate = "Jan 01 2017";
const char * const buildTime = "00:00:00";
const char * const shortGitRevision = "MASTER";

uint32_t serialRxBytesWaiting(const serialPort_t *) { return (uint32_t)(strlen(unitTestRx) - unitTestRxPos); }
uint8_t serialRead(serialPort_t *) { return (uint8_t)unitTestRx[unitTestRxPos++]; }

void bufWriterAppend(bufWriter_t *, uint8_t ch){ printf("%c", ch); }
void serialWriteBufShim(void *, const uint8_t *, int) {}
static uint8_t unitTestWriterStorage[16];
bufWriter_t *bufWriterInit(uint8_t *, int, bufWrite_t, void *) {return (bufWriter_t *)unitTestWriterStorage;}
void schedulerSetCalulateTaskStatistics(bool) {}
void setArmingDisabled(armingDisableFlags_e) {}

void waitForSerialPortToFinishTransmitting(serialPort_t *) {}
void stopPwmAllMotors(void) {}
void systemResetToBootloader(bootloaderRequestType_e) {}
void resetConfigs(void) {}
void systemReset(void) {}

void changePidProfile(uint8_t) {}
bool serialIsPortAvailable(serialPortIdentifier_e) { return false; }
void generateLedConfig(ledConfig_t *, char *, size_t) {}
bool isSerialTransmitBufferEmpty(const serialPort_t *) {return true; }
void serialWrite(serialPort_t *, uint8_t ch) { printf("%c", ch);}

void serialSetCtrlLineStateCb(serialPort_t *, void (*)(void *, uint16_t ), void *) {}
void serialSetCtrlLineStateDtrPin(serialPort_t *, ioTag_t ) {}
void serialSetCtrlLineState(serialPort_t *, uint16_t ) {}

void serialSetBaudRateCb(serialPort_t *, void (*)(serialPort_t *context, uint32_t baud), serialPort_t *) {}

char *getBoardName(void) { return NULL; };
char *getManufacturerId(void) { return NULL; };
bool boardInformationIsSet(void) { return true; };

bool setBoardName(char *newBoardName) { UNUSED(newBoardName); return true; };
bool setManufacturerId(char *newManufacturerId) { UNUSED(newManufacturerId); return true; };
bool persistBoardInformation(void) { return true; };

mspDescriptor_t mspDescriptorAlloc(void) { return 0; }
}
