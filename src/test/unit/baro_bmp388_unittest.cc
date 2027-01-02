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
#include "drivers/barometer/barometer_bmp388.h"
#include "drivers/bus.h"
#include "drivers/exti.h"

extern bool bmp388SampleValid;
extern uint32_t bmp388_up;
extern uint32_t bmp388_ut;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static const uint8_t BMP388_REG_CHIP_ID = 0x00;
static const uint8_t BMP388_REG_PWR_CTRL = 0x1B;
static const uint8_t BMP388_REG_OSR = 0x1C;
static const uint8_t BMP388_REG_DATA_0 = 0x04;
static const uint8_t BMP388_REG_CALIBRATION = 0x31;
static const unsigned CALIBRATION_SIZE = 21;
static const unsigned FRAME_SIZE = 6;
static const uint32_t DATASHEET_CONVERSION_TIME_US = 21530;   // datasheet table 22 maximum for pressure x8, temperature x1
static const int32_t TOLERANCE = 1;                           // integer algorithm against the float reference

// Little endian trimming coefficients as stored in the device (datasheet 3.11.1)
static const uint8_t calibration[CALIBRATION_SIZE] = {
    0x7C, 0x6C, 0xCE, 0x48, 0xF6, 0x6E, 0x03, 0x19, 0xF8, 0x23, 0x00,
    0x9C, 0x5F, 0x25, 0x77, 0xF3, 0xF6, 0xA1, 0x40, 0x15, 0xC4
};
// raw pressure 7323488, raw temperature 9937920, least significant byte first
static const uint8_t warmFrame[FRAME_SIZE] = { 0x60, 0xBF, 0x6F, 0x00, 0xA4, 0x97 };
// same pressure, raw temperature 6500000: below the 256 * T1 pivot of the coefficients
static const uint8_t coldFrame[FRAME_SIZE] = { 0x60, 0xBF, 0x6F, 0xA0, 0x2E, 0x63 };
// same temperature as warmFrame, raw pressure 8500000 (about 82.7 kPa)
static const uint8_t lowPressureFrame[FRAME_SIZE] = { 0x20, 0xB3, 0x81, 0x00, 0xA4, 0x97 };
static const uint8_t *sampleFrame = warmFrame;

static bool idReadOk = true;
static uint8_t chipId = 0x50;
static bool calibrationReadOk = true;
static bool startOk = true;
static bool osrWriteOk = true;
static bool intCtrlWriteOk = true;
static bool busyResult = false;
static bool busyError = false;
static int readStartCalls = 0;
static unsigned lastReadStartLength = 0;
static uint8_t lastOsrWrite = 0xFF;
static uint8_t lastPwrCtrlWrite = 0xFF;
static uint32_t requestedClock = 0;
static int extiConfigured = 0;
static int ioInitCount = 0;
static bool extiEnabled = false;
static int lastIntCtrlWrite = -1;

extern "C" {

void delay(uint32_t) {}
uint16_t spiCalculateDivider(uint32_t freq) { requestedClock = freq; return 1; }
void spiSetClkDivisor(const extDevice_t*, uint16_t) {}
void spiPreinitCsByIO(IO_t) {}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void IOHi(IO_t) {}
void IOInit(IO_t, resourceOwner_e, uint8_t) { ioInitCount++; }
IO_t IOGetByTag(ioTag_t tag) { return tag ? (IO_t)(uintptr_t)tag : (IO_t)0; }
void EXTIHandlerInit(extiCallbackRec_t *, extiHandlerCallback *) {}
void EXTIConfig(IO_t, extiCallbackRec_t *, int, ioConfig_t, extiTrigger_t) { extiConfigured++; }
void EXTIEnable(IO_t, bool enable) { extiEnabled = enable; }

bool busReadRegisterBuffer(const extDevice_t *dev, uint8_t reg, uint8_t *data, uint8_t length)
{
    // an SPI read returns a dummy byte first
    // a failed read leaves the destination untouched
    if ((reg == BMP388_REG_CHIP_ID && !idReadOk) || (reg == BMP388_REG_CALIBRATION && !calibrationReadOk)) {
        return false;
    }
    const unsigned skip = (dev->bus->busType == BUS_TYPE_SPI) ? 1 : 0;
    memset(data, 0xEE, length);
    if (reg == BMP388_REG_CHIP_ID) {
        data[skip] = chipId;
    } else if (reg == BMP388_REG_CALIBRATION) {
        memcpy(data + skip, calibration, length - skip);
    }
    return true;
}

bool busWriteRegister(const extDevice_t*, uint8_t reg, uint8_t value)
{
    if (reg == BMP388_REG_OSR) {
        lastOsrWrite = value;
        return osrWriteOk;
    }
    if (reg == 0x19) {
        lastIntCtrlWrite = value;
        return intCtrlWriteOk;
    }
    return true;
}

bool busWriteRegisterStart(const extDevice_t*, uint8_t reg, uint8_t value)
{
    if (reg == BMP388_REG_PWR_CTRL) {
        lastPwrCtrlWrite = value;
    }
    return startOk;
}

bool busReadRegisterBufferStart(const extDevice_t *dev, uint8_t reg, uint8_t *data, uint8_t length)
{
    readStartCalls++;
    lastReadStartLength = length;
    if (!startOk || reg != BMP388_REG_DATA_0) {
        return false;
    }
    const unsigned skip = (dev->bus->busType == BUS_TYPE_SPI) ? 1 : 0;
    memset(data, 0xEE, length);
    memcpy(data + skip, sampleFrame, length - skip);
    return true;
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
static bmp388Config_t config = { 0 };

static bool detectOn(busType_e type, uint8_t *addressAfter)
{
    memset(&baro, 0, sizeof(baro));
    memset(&bus, 0, sizeof(bus));
    bus.busType = type;
    baro.dev.bus = &bus;
    baro.dev.busType_u.i2c.address = 0;
    const bool detected = bmp388Detect(&config, &baro);
    if (addressAfter) {
        *addressAfter = baro.dev.busType_u.i2c.address;
    }
    return detected;
}

static void setUp(void)
{
    idReadOk = calibrationReadOk = startOk = osrWriteOk = intCtrlWriteOk = true;
    busyResult = busyError = false;
    chipId = 0x50;
    sampleFrame = warmFrame;
    readStartCalls = 0;
    lastReadStartLength = 0;
    lastOsrWrite = lastPwrCtrlWrite = 0xFF;
    requestedClock = 0;
    extiConfigured = 0;
    ioInitCount = 0;
    extiEnabled = false;
    lastIntCtrlWrite = -1;
    config.eocTag = 0;
    bmp388SampleValid = false;
    bmp388_up = bmp388_ut = 0;
}

static void expectInvalid(void)
{
    int32_t pressure = 5, temperature = 5;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

static void expectDatasheetSample(void)
{
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    // datasheet section 9 float compensation of the same raw values and coefficients:
    // 48.809 C and 101211.29 Pa
    EXPECT_NEAR(4880, temperature, TOLERANCE);
    EXPECT_NEAR(101211, pressure, TOLERANCE);
}

TEST(baroBmp388Test, TestDetectAcceptsBothChipIds)
{
    setUp();
    chipId = 0x50;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    chipId = 0x60;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
}

TEST(baroBmp388Test, TestDetectRejectsOtherIdsAndFailedReadsAndRestoresAddress)
{
    uint8_t address = 0xFF;
    setUp();
    chipId = 0x58;                                          // BMP280 id
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
    address = 0xFF;
    chipId = 0x50;
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));              // leaves a valid id in the driver
    idReadOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));         // a stale id must not count
    EXPECT_EQ(0, address);
    idReadOk = true;
    address = 0xFF;
    calibrationReadOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
}

TEST(baroBmp388Test, TestDetectConfiguresTheSensorAsDocumented)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    EXPECT_EQ(0x03, lastOsrWrite);                          // pressure x8 (3), temperature x1 (0)
    EXPECT_EQ(0x13, lastPwrCtrlWrite);                      // forced mode (01 << 4), pressure and temperature enabled
    EXPECT_GE(baro.up_delay, DATASHEET_CONVERSION_TIME_US);
    EXPECT_EQ(0u, baro.ut_delay);
    EXPECT_TRUE(baro.combined_read);                        // temperature comes with the pressure frame
}

TEST(baroBmp388Test, TestDetectFailsWhenTheOversamplingWriteFails)
{
    uint8_t address = 0xFF;
    setUp();
    osrWriteOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
}

TEST(baroBmp388Test, TestFailedOversamplingWriteDoesNotClaimTheDataReadyPin)
{
    setUp();
    config.eocTag = 5;
    osrWriteOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, NULL));
    EXPECT_EQ(0, extiConfigured);           // the pin is claimed only after every failable step
    EXPECT_EQ(0, ioInitCount);              // the pin owner is not set either
    EXPECT_EQ(-1, lastIntCtrlWrite);
}

TEST(baroBmp388Test, TestFailedDataReadyConfigurationFailsDetection)
{
    uint8_t address = 0xFF;
    setUp();
    config.eocTag = 5;
    intCtrlWriteOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
    EXPECT_EQ(0, extiConfigured);           // a pin that cannot deliver data ready is not claimed
    EXPECT_EQ(0, ioInitCount);              // the pin owner is not set either
}

TEST(baroBmp388Test, TestNoSampleIsInvalidAfterDetect)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    expectInvalid();
}

TEST(baroBmp388Test, TestSampleFrameGivesTheDatasheetValues)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    ASSERT_TRUE(baro.read_up(&baro));
    EXPECT_EQ(FRAME_SIZE, lastReadStartLength);
    ASSERT_TRUE(baro.get_up(&baro));
    EXPECT_EQ(7323488u, bmp388_up);
    EXPECT_EQ(9937920u, bmp388_ut);
    expectDatasheetSample();
}

TEST(baroBmp388Test, TestTemperatureBelowThePivotKeepsItsSign)
{
    setUp();
    sampleFrame = coldFrame;
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    EXPECT_EQ(6500000u, bmp388_ut);
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    // datasheet section 9 float compensation: -10.595 C and 87594.30 Pa
    EXPECT_NEAR(-1059, temperature, TOLERANCE);
    EXPECT_NEAR(87594, pressure, TOLERANCE);
}

TEST(baroBmp388Test, TestHighRawPressureDoesNotOverflowTheCompensation)
{
    setUp();
    sampleFrame = lowPressureFrame;
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    EXPECT_EQ(8500000u, bmp388_up);
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    // datasheet section 9 float compensation: 48.809 C and 82669.50 Pa
    EXPECT_NEAR(4880, temperature, TOLERANCE);
    EXPECT_NEAR(82669, pressure, TOLERANCE);
}

TEST(baroBmp388Test, TestSpiReadSkipsTheDummyByteAndUsesTheDatasheetClock)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_SPI, NULL));
    EXPECT_EQ(10000000u, requestedClock);
    ASSERT_TRUE(baro.read_up(&baro));
    EXPECT_EQ(FRAME_SIZE + 1, lastReadStartLength);
    ASSERT_TRUE(baro.get_up(&baro));
    expectDatasheetSample();
}

TEST(baroBmp388Test, TestReadStartInvalidatesPreviousSample)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    ASSERT_TRUE(baro.read_up(&baro));
    expectInvalid();
}

TEST(baroBmp388Test, TestBusErrorKeepsSampleInvalid)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    ASSERT_TRUE(baro.read_up(&baro));
    busyError = true;
    EXPECT_TRUE(baro.get_up(&baro));
    expectInvalid();
}

TEST(baroBmp388Test, TestBusyBusReportsNotReadyAndStartsNoTransfer)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    busyResult = true;
    EXPECT_FALSE(baro.read_up(&baro));
    EXPECT_FALSE(baro.get_up(&baro));
    EXPECT_EQ(0, readStartCalls);
}

TEST(baroBmp388Test, TestFailedStartsReportFailure)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    startOk = false;
    EXPECT_FALSE(baro.start_up(&baro));
    EXPECT_FALSE(baro.read_up(&baro));
}

TEST(baroBmp388Test, TestNoDataReadyPinLeavesTheInterruptOff)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    EXPECT_EQ(0, extiConfigured);
    EXPECT_EQ(0, ioInitCount);              // the pin owner is not set either
    EXPECT_EQ(-1, lastIntCtrlWrite);
}

TEST(baroBmp388Test, TestDataReadyPinEnablesThePulsedActiveHighInterrupt)
{
    setUp();
    config.eocTag = 5;
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    EXPECT_EQ(1, extiConfigured);
    EXPECT_TRUE(extiEnabled);
    EXPECT_EQ(0x42, lastIntCtrlWrite);      // datasheet INT_CTRL: drdy_en (bit 6), int_level high (bit 1), no latch
}

TEST(baroBmp388Test, TestAbsentChipDoesNotClaimTheDataReadyPin)
{
    setUp();
    config.eocTag = 5;
    chipId = 0x00;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, NULL));
    EXPECT_EQ(0, extiConfigured);
    EXPECT_EQ(0, ioInitCount);              // the pin owner is not set either
    EXPECT_EQ(-1, lastIntCtrlWrite);
}
