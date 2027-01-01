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
#include <string.h>

extern "C" {

#include "platform.h"
#include "target.h"
#include "drivers/barometer/barometer.h"
#include "drivers/barometer/barometer_lps22df.h"
#include "drivers/bus.h"

extern bool lps22dfSampleValid;
extern int32_t lps22df_up;
extern int32_t lps22df_ut;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static_assert(LPS22DF_RESET_TIMEOUT_MAX_MS == 10, "datasheet: the software reset completes within 10 ms");
static_assert(LPS22DF_SPI_CLK_MAX_HZ == 10000000, "datasheet: SPI up to 10 MHz");
static_assert(LPS22DF_CONVERSION_DELAY_US == 10000, "read period in continuous mode");

// 3 bytes of pressure and 2 bytes of temperature
enum { FRAME_SIZE = 5 };

static const uint8_t REG_WHO_AM_I = 0x0F;
static const uint8_t REG_CTRL1 = 0x10;
static const uint8_t REG_CTRL2 = 0x11;
static const uint8_t REG_STATUS = 0x27;
static const uint8_t REG_TEMP_OUT_L = 0x2B;
static uint8_t statusValue = 0x01;          // STATUS: pressure data available
static unsigned readCount = 0;
static uint8_t readRegs[4];
static unsigned readLengths[4];

// pressure 0x3F5400 = 4150272 LSB = 1013.25 hPa, temperature 0x09C4 = 2500 = 25.00 C, least significant byte first
static const uint8_t roomFrame[FRAME_SIZE] = { 0x00, 0x54, 0x3F, 0xC4, 0x09 };
// datasheet example: 4191629 LSB = 1023.3 hPa, 2500 LSB = 25.00 C
static const uint8_t datasheetFrame[FRAME_SIZE] = { 0x8D, 0xF5, 0x3F, 0xC4, 0x09 };
// -5.00 C is 0xFE0C
static const uint8_t frostFrame[FRAME_SIZE] = { 0x00, 0x54, 0x3F, 0x0C, 0xFE };
// pressure 0xF00000 is negative as a 24 bit two's complement value: -1048576 LSB
static const uint8_t negativePressureFrame[FRAME_SIZE] = { 0x00, 0x00, 0xF0, 0xC4, 0x09 };
static const uint8_t *sampleFrame = roomFrame;

static bool idReadOk = true;
static uint8_t chipId = 0xB4;
static bool resetWriteOk = true;
static bool ctrl1WriteOk = true;
static int resetPollsUntilClear = 1;      // reads of CTRL_REG2 that still report the reset bit
static int ctrl2Reads = 0;
static bool ctrl2ReadOk = true;
static bool startOk = true;
static bool busyResult = false;
static bool busyError = false;
static uint8_t lastCtrl1Write = 0xFF;
static uint8_t lastCtrl2Write = 0xFF;
static int ctrl2WriteCount = 0;
static int failCtrl2WriteNumber = 0;       // 1-based write to CTRL_REG2 that fails; 0 for none
static uint8_t lastStartWrite = 0xFF;
static unsigned lastReadStartLength = 0;
static uint32_t requestedClock = 0;
static uint32_t fakeMillis = 0;

extern "C" {

void delay(uint32_t) {}
uint32_t millis(void) { return fakeMillis; }
uint16_t spiCalculateDivider(uint32_t freq) { requestedClock = freq; return 1; }
void spiSetClkDivisor(const extDevice_t*, uint16_t) {}
void spiPreinitCsByIO(IO_t) {}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void IOHi(IO_t) {}
void IOInit(IO_t, resourceOwner_e, uint8_t) {}

bool busReadRegisterBuffer(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (reg == REG_WHO_AM_I) {
        if (!idReadOk) {
            return false;
        }
        data[0] = chipId;
        return true;
    }
    if (reg == REG_CTRL2 && length == 1) {
        if (!ctrl2ReadOk) {
            return false;
        }
        fakeMillis++;                           // each poll takes 1 ms
        data[0] = (ctrl2Reads++ < resetPollsUntilClear) ? 0x04 : 0x00;
        return true;
    }
    return false;
}

bool busWriteRegister(const extDevice_t*, uint8_t reg, uint8_t value)
{
    if (reg == REG_CTRL2) {
        lastCtrl2Write = value;
        ctrl2WriteCount++;
        return resetWriteOk && ctrl2WriteCount != failCtrl2WriteNumber;
    }
    if (reg == REG_CTRL1) {
        lastCtrl1Write = value;
        return ctrl1WriteOk;
    }
    return true;
}

bool busWriteRegisterStart(const extDevice_t*, uint8_t reg, uint8_t value)
{
    if (reg == REG_CTRL2) {
        lastStartWrite = value;
    }
    return startOk;
}

bool busReadRegisterBufferStart(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    lastReadStartLength = length;
    if (readCount < 4) {
        readRegs[readCount] = reg;
        readLengths[readCount] = length;
    }
    readCount++;
    if (!startOk) {
        return false;
    }
    if (reg == REG_TEMP_OUT_L && length == 2) {
        memcpy(data, sampleFrame + 3, 2);
        return true;
    }
    if (reg == REG_STATUS && length == 4) {
        data[0] = statusValue;
        memcpy(data + 1, sampleFrame, 3);
        return true;
    }
    return false;
}

bool busBusy(const extDevice_t*, bool *error)
{
    if (error) {
        *error = busyError;
    }
    return busyResult;
}

}

static baroDev_t baro = {};
static busDevice_t bus = {};

static bool detectOn(busType_e type, uint8_t *addressAfter)
{
    memset(&baro, 0, sizeof(baro));
    memset(&bus, 0, sizeof(bus));
    bus.busType = type;
    baro.dev.bus = &bus;
    baro.dev.busType_u.i2c.address = 0;
    const bool detected = lps22dfDetect(&baro);
    if (addressAfter) {
        *addressAfter = baro.dev.busType_u.i2c.address;
    }
    return detected;
}

static void setUp(void)
{
    idReadOk = resetWriteOk = ctrl1WriteOk = ctrl2ReadOk = startOk = true;
    busyResult = busyError = false;
    chipId = 0xB4;
    resetPollsUntilClear = 1;
    ctrl2Reads = 0;
    sampleFrame = roomFrame;
    lastCtrl1Write = lastStartWrite = lastCtrl2Write = 0xFF;
    ctrl2WriteCount = failCtrl2WriteNumber = 0;
    lastReadStartLength = 0;
    statusValue = 0x01;
    readCount = 0;
    requestedClock = 0;
    fakeMillis = 0;
    lps22dfSampleValid = false;
}

static void readSample(void)
{
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
}

TEST(baroLps22dfTest, TestDetectAppliesTheDefaultAddressAndDeclaresCombinedRead)
{
    setUp();
    uint8_t address = 0;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0x5D, address);
    EXPECT_TRUE(baro.combined_read);
    EXPECT_EQ(0x1F, lastCtrl1Write);          // continuous 10 Hz (ODR 3), averaging 512 (AVG 7)
    EXPECT_EQ(0x38, lastCtrl2Write);          // low-pass filter ODR/9, block data update
}

TEST(baroLps22dfTest, TestDetectRejectsOtherIdsAndFailedReadsAndRestoresAddress)
{
    setUp();
    uint8_t address = 0x55;
    chipId = 0x00;                            // an unread register must not pass as a match
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);

    setUp();
    idReadOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
}

TEST(baroLps22dfTest, TestDetectWaitsForTheResetToComplete)
{
    setUp();
    resetPollsUntilClear = 3;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    EXPECT_EQ(4, ctrl2Reads);
}

TEST(baroLps22dfTest, TestResetSeenClearOnTheFirstPollPastTheDeadlineSucceeds)
{
    setUp();
    resetPollsUntilClear = LPS22DF_RESET_TIMEOUT_MAX_MS;
    // the bit is still set at the 10 ms poll and reads clear at 11 ms: a cleared bit is done, whatever the time
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
}

TEST(baroLps22dfTest, TestDetectFailsWhenTheResetNeverCompletes)
{
    setUp();
    resetPollsUntilClear = LPS22DF_RESET_TIMEOUT_MAX_MS + 1;    // the bit is still set 1 ms past the deadline
    uint8_t address = 0x55;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
    EXPECT_EQ(LPS22DF_RESET_TIMEOUT_MAX_MS + 1, ctrl2Reads);
}

TEST(baroLps22dfTest, TestDetectFailsWhenAConfigurationStepFails)
{
    setUp();
    resetWriteOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, NULL));

    setUp();
    ctrl2ReadOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, NULL));

    setUp();
    ctrl1WriteOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, NULL));
}

TEST(baroLps22dfTest, TestNoSampleIsValidAfterDetect)
{
    setUp();
    lps22dfSampleValid = true;
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    int32_t pressure = 5, temperature = 5;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

TEST(baroLps22dfTest, TestSampleGivesTheDatasheetValues)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    int32_t pressure = 0, temperature = 0;

    readSample();
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(101325, pressure);
    EXPECT_EQ(2500, temperature);
    EXPECT_EQ(2u, readCount);

    sampleFrame = datasheetFrame;
    readSample();
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(102334, pressure);              // 4191629 LSB / 4096 = 1023.347 hPa, 1023.3 in the datasheet
    EXPECT_EQ(2500, temperature);
}

TEST(baroLps22dfTest, TestNegativeTemperatureKeepsItsSign)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    sampleFrame = frostFrame;
    readSample();
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(-500, temperature);
    EXPECT_EQ(101325, pressure);
}

TEST(baroLps22dfTest, TestPressureIsSignExtendedFromTwentyFourBits)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    sampleFrame = negativePressureFrame;
    readSample();
    EXPECT_EQ(-1048576, lps22df_up);
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(-25600, pressure);
}

TEST(baroLps22dfTest, TestContinuousModeStartsNoMeasurement)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    const int writesBefore = ctrl2WriteCount;
    EXPECT_TRUE(baro.start_up(&baro));
    EXPECT_EQ(0xFF, lastStartWrite);          // no one-shot trigger by an asynchronous write
    EXPECT_EQ(writesBefore, ctrl2WriteCount); // and none by a synchronous write
}

TEST(baroLps22dfTest, TestDetectFailsWhenTheFilterConfigurationWriteFails)
{
    setUp();
    failCtrl2WriteNumber = 2;                 // the first write is the reset, the second the filter setup
    uint8_t address = 0x55;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
}

TEST(baroLps22dfTest, TestSpiUsesTheDatasheetClock)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_SPI, NULL));
    EXPECT_EQ((uint32_t)LPS22DF_SPI_CLK_MAX_HZ, requestedClock);
}

TEST(baroLps22dfTest, TestReadStartInvalidatesPreviousSample)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readSample();
    EXPECT_TRUE(lps22dfSampleValid);
    EXPECT_TRUE(baro.read_up(&baro));
    EXPECT_FALSE(lps22dfSampleValid);
}

TEST(baroLps22dfTest, TestBusErrorKeepsSampleInvalid)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    ASSERT_TRUE(baro.read_up(&baro));
    busyError = true;
    EXPECT_TRUE(baro.get_up(&baro));
    EXPECT_FALSE(lps22dfSampleValid);
}

TEST(baroLps22dfTest, TestPressureHighByteIsTheLastAddressRead)
{
    // datasheet: with block data update, PRESS_OUT_H (0x2A) must be the last address read
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readSample();
    ASSERT_EQ(2u, readCount);
    EXPECT_EQ(REG_TEMP_OUT_L, readRegs[0]);
    EXPECT_EQ(2u, readLengths[0]);
    EXPECT_EQ(REG_STATUS, readRegs[1]);
    EXPECT_EQ(REG_STATUS + readLengths[1] - 1u, 0x2Au);
}

TEST(baroLps22dfTest, TestAnOutputAlreadyReadIsNotTakenAgain)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    statusValue = 0x00;                       // STATUS.P_DA clear: no new pressure since the last read
    readSample();
    int32_t pressure = 555, temperature = 777;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);                   // invalid sample, not a repeated one
    statusValue = 0x02;                       // temperature data only: pressure still not new
    readSample();
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    statusValue = 0x03;
    readSample();
    baro.calculate(&pressure, &temperature);
    EXPECT_GT(pressure, 0);                   // a valid sample again
}

TEST(baroLps22dfTest, TestBusyBusReportsNotReady)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    busyResult = true;
    lastReadStartLength = 0;
    EXPECT_FALSE(baro.read_up(&baro));
    EXPECT_FALSE(baro.get_up(&baro));
    EXPECT_EQ(0u, lastReadStartLength);
}

TEST(baroLps22dfTest, TestFailedStartsReportFailure)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    startOk = false;
    EXPECT_FALSE(baro.read_up(&baro));
}
