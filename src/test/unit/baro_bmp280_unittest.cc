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
#include "drivers/barometer/barometer_bmp280.h"
#include "drivers/bus.h"

void bmp280_calculate(int32_t *pressure, int32_t *temperature);
bool bmp280_read_up(baroDev_t *baro);
bool bmp280_get_up(baroDev_t *baro);

extern uint32_t bmp280_up;
extern uint32_t bmp280_ut;
extern bool bmp280SampleValid;



extern bmp280_calib_param_t bmp280_cal;
}


#include "unittest_macros.h"
#include "gtest/gtest.h"


TEST(baroBmp280Test, TestBmp280Calculate)
{
    // given
    int32_t pressure, temperature;
    bmp280_up = 415148; // Digital pressure value
    bmp280_ut = 519888; // Digital temperature value
    bmp280SampleValid = true;

    // and
    bmp280_cal.dig_T1 = 27504;
    bmp280_cal.dig_T2 = 26435;
    bmp280_cal.dig_T3 = -1000;
    bmp280_cal.dig_P1 = 36477;
    bmp280_cal.dig_P2 = -10685;
    bmp280_cal.dig_P3 = 3024;
    bmp280_cal.dig_P4 = 2855;
    bmp280_cal.dig_P5 = 140;
    bmp280_cal.dig_P6 = -7;
    bmp280_cal.dig_P7 = 15500;
    bmp280_cal.dig_P8 = -14600;
    bmp280_cal.dig_P9 = 6000;

    // when
    bmp280_calculate(&pressure, &temperature);

    // then
    EXPECT_EQ(100653, pressure); // 100653 Pa
    EXPECT_EQ(2508, temperature); // 25.08 degC
}

TEST(baroBmp280Test, TestBmp280CalculateHighP)
{
    // given
    int32_t pressure, temperature;
    bmp280_up = 215148; // Digital pressure value
    bmp280_ut = 519888; // Digital temperature value
    bmp280SampleValid = true;

    // and
    bmp280_cal.dig_T1 = 27504;
    bmp280_cal.dig_T2 = 26435;
    bmp280_cal.dig_T3 = -1000;
    bmp280_cal.dig_P1 = 36477;
    bmp280_cal.dig_P2 = -10685;
    bmp280_cal.dig_P3 = 3024;
    bmp280_cal.dig_P4 = 2855;
    bmp280_cal.dig_P5 = 140;
    bmp280_cal.dig_P6 = -7;
    bmp280_cal.dig_P7 = 15500;
    bmp280_cal.dig_P8 = -14600;
    bmp280_cal.dig_P9 = 6000;

    // when
    bmp280_calculate(&pressure, &temperature);

    // then
    EXPECT_EQ(135382, pressure); // 135385 Pa
    EXPECT_EQ(2508, temperature); // 25.08 degC
}

TEST(baroBmp280Test, TestBmp280CalculateZeroP)
{
    // given
    int32_t pressure, temperature;
    bmp280_up = 415148; // Digital pressure value
    bmp280_ut = 519888; // Digital temperature value
    bmp280SampleValid = true;

    // and
    bmp280_cal.dig_T1 = 27504;
    bmp280_cal.dig_T2 = 26435;
    bmp280_cal.dig_T3 = -1000;
    bmp280_cal.dig_P1 = 0;
    bmp280_cal.dig_P2 = -10685;
    bmp280_cal.dig_P3 = 3024;
    bmp280_cal.dig_P4 = 2855;
    bmp280_cal.dig_P5 = 140;
    bmp280_cal.dig_P6 = -7;
    bmp280_cal.dig_P7 = 15500;
    bmp280_cal.dig_P8 = -14600;
    bmp280_cal.dig_P9 = 6000;

    // when
    bmp280_calculate(&pressure, &temperature);

    // then
    EXPECT_EQ(0, pressure); // P1=0 trips pressure to 0 Pa, avoiding division by zero
    EXPECT_EQ(2508, temperature); // 25.08 degC
}

static bool testReadResult = true;
static const unsigned TEST_READ_SIZE = 24;     // calibration block, the longest read
static uint8_t testReadData[TEST_READ_SIZE];
static uint8_t testOnlyAddress = 0;      // 0: every address answers

static void setDatasheetCalibration(void)
{
    bmp280_cal.dig_T1 = 27504;
    bmp280_cal.dig_T2 = 26435;
    bmp280_cal.dig_T3 = -1000;
    bmp280_cal.dig_P1 = 36477;
    bmp280_cal.dig_P2 = -10685;
    bmp280_cal.dig_P3 = 3024;
    bmp280_cal.dig_P4 = 2855;
    bmp280_cal.dig_P5 = 140;
    bmp280_cal.dig_P6 = -7;
    bmp280_cal.dig_P7 = 15500;
    bmp280_cal.dig_P8 = -14600;
    bmp280_cal.dig_P9 = 6000;
}

// Datasheet example: raw pressure 415148 = 0x655AC, raw temperature 519888 = 0x7EED0,
// each a 20-bit value split as MSB, LSB, XLSB[7:4].
static void setDatasheetFrame(void)
{
    // the frame starts at CTRL_MEAS: the settings read back, config, reserved, then the data
    memset(testReadData, 0, sizeof(testReadData));
    testReadData[0] = BMP280_MODE & BMP280_CTRL_MEAS_SETTING_MASK;
    testReadData[3] = 0x65; testReadData[4] = 0x5A; testReadData[5] = 0xC0;
    testReadData[6] = 0x7E; testReadData[7] = 0xED; testReadData[8] = 0x00;
}

static bool testBusBusy = false;
static bool testBusError = false;
static uint16_t lastDivider = 0;
static uint32_t lastRequestedClock = 0;
static const uint16_t SENTINEL_DIVIDER = 0x1234;

// the state machine runs read_up, then get_up only when read_up succeeded
static bool readAndGet(baroDev_t *baro)
{
    return bmp280_read_up(baro) && bmp280_get_up(baro);
}

TEST(baroBmp280Test, TestBmp280GetUpValidFrame)
{
    baroDev_t baro = {};
    testBusBusy = false;
    testBusError = false;
    testReadResult = true;
    setDatasheetFrame();
    setDatasheetCalibration();
    bmp280_up = 0;
    bmp280_ut = 0;

    EXPECT_TRUE(readAndGet(&baro));

    int32_t pressure = -1, temperature = -1;
    bmp280_calculate(&pressure, &temperature);
    EXPECT_EQ(415148, bmp280_up);
    EXPECT_EQ(519888, bmp280_ut);
    EXPECT_EQ(100653, pressure);
    EXPECT_EQ(2508, temperature);
}

TEST(baroBmp280Test, TestSensorResetDuringTheMeasurementGivesAnInvalidSample)
{
    baroDev_t baro = {};
    testBusBusy = false;
    testBusError = false;
    testReadResult = true;
    setDatasheetCalibration();
    setDatasheetFrame();
    // a reset clears CTRL_MEAS and leaves the skipped value 0x80000 in both channels
    testReadData[0] = 0x00;
    testReadData[3] = 0x80; testReadData[4] = 0x00; testReadData[5] = 0x00;
    testReadData[6] = 0x80; testReadData[7] = 0x00; testReadData[8] = 0x00;
    EXPECT_TRUE(readAndGet(&baro));

    int32_t pressure = 555, temperature = 777;
    bmp280_calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
}

TEST(baroBmp280Test, TestTheModeBitsDoNotDecideTheSampleValidity)
{
    baroDev_t baro = {};
    testBusBusy = false;
    testBusError = false;
    testReadResult = true;
    setDatasheetCalibration();
    setDatasheetFrame();
    EXPECT_TRUE(readAndGet(&baro));
    int32_t baselinePressure = 0, baselineTemperature = 0;
    bmp280_calculate(&baselinePressure, &baselineTemperature);
    ASSERT_GT(baselinePressure, 0);

    testReadData[0] |= 0x01;                // a measurement still running reads back as forced mode
    EXPECT_TRUE(readAndGet(&baro));
    int32_t pressure = 0, temperature = 0;
    bmp280_calculate(&pressure, &temperature);
    EXPECT_TRUE(baselinePressure == pressure);  // the mode bits do not change the sample
}

TEST(baroBmp280Test, TestALegalMidScalePairIsStillAccepted)
{
    baroDev_t baro = {};
    testBusBusy = false;
    testBusError = false;
    testReadResult = true;
    setDatasheetCalibration();
    setDatasheetFrame();
    // raw 0x80000 in both channels is a real reading while the settings read back intact
    testReadData[3] = 0x80; testReadData[4] = 0x00; testReadData[5] = 0x00;
    testReadData[6] = 0x80; testReadData[7] = 0x00; testReadData[8] = 0x00;
    EXPECT_TRUE(readAndGet(&baro));
    EXPECT_EQ(0x80000, bmp280_up);
    EXPECT_EQ(0x80000, bmp280_ut);
}

TEST(baroBmp280Test, TestBmp280FailedReadIsReportedAndKeepsLastRaw)
{
    baroDev_t baro = {};
    testBusBusy = false;
    testBusError = false;
    setDatasheetCalibration();
    // a good sample first, so stale data exists
    testReadResult = true;
    setDatasheetFrame();
    EXPECT_TRUE(readAndGet(&baro));

    // then a failed read: read_up reports false, so the state machine never parses the buffer
    testReadResult = false;
    EXPECT_FALSE(bmp280_read_up(&baro));
    EXPECT_EQ(415148, bmp280_up);
    EXPECT_EQ(519888, bmp280_ut);
}

TEST(baroBmp280Test, TestBmp280ReadUpWaitsWhileBusBusy)
{
    baroDev_t baro = {};
    testReadResult = true;
    testBusBusy = true;
    EXPECT_FALSE(bmp280_read_up(&baro));
    EXPECT_FALSE(bmp280_get_up(&baro));
    testBusBusy = false;
}

TEST(baroBmp280Test, TestBmp280BusErrorYieldsInvalidPressure)
{
    baroDev_t baro = {};
    setDatasheetCalibration();
    testBusBusy = false;
    testBusError = false;
    testReadResult = true;
    setDatasheetFrame();
    EXPECT_TRUE(bmp280_read_up(&baro));
    testBusError = true;
    EXPECT_TRUE(bmp280_get_up(&baro)); // transfer finished, but with an error
    testBusError = false;

    int32_t pressure = 555, temperature = 777;
    bmp280_calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(777, temperature); // untouched
}

TEST(baroBmp280Test, TestBmp280RecoversAfterFailedRead)
{
    baroDev_t baro = {};
    setDatasheetCalibration();
    testBusBusy = false;
    testBusError = false;
    testReadResult = false;
    EXPECT_FALSE(readAndGet(&baro));

    testReadResult = true;
    setDatasheetFrame();
    EXPECT_TRUE(readAndGet(&baro));

    int32_t pressure = 0, temperature = 0;
    bmp280_calculate(&pressure, &temperature);
    EXPECT_EQ(100653, pressure);
    EXPECT_EQ(2508, temperature);
}

static const uint8_t BMP280_CHIP_ID = 0x58;
static const uint8_t BME280_CHIP_ID = 0x60;
static const uint32_t BMP280_MAX_SPI_CLOCK = 10000000;      // datasheet F_spi maximum

static bool detectWithChipId(uint8_t id, busType_e type, uint8_t *addressAfter)
{
    busDevice_t bus = {};
    bus.busType = type;
    baroDev_t baro = {};
    baro.dev.bus = &bus;
    baro.dev.busType_u.i2c.address = 0;
    testReadResult = true;
    memset(testReadData, 0, sizeof(testReadData));
    testReadData[0] = id;
    lastDivider = 0;
    lastRequestedClock = 0;
    const bool detected = bmp280Detect(&baro);
    if (addressAfter) {
        *addressAfter = baro.dev.busType_u.i2c.address;
    }
    return detected;
}

TEST(baroBmp280Test, TestDetectAcceptsBmp280ChipId)
{
    EXPECT_TRUE(detectWithChipId(BMP280_CHIP_ID, BUS_TYPE_I2C, NULL));
}

TEST(baroBmp280Test, TestDetectAcceptsBme280ChipId)
{
    EXPECT_TRUE(detectWithChipId(BME280_CHIP_ID, BUS_TYPE_I2C, NULL));
}

TEST(baroBmp280Test, TestDetectRejectsOtherChipIdsAndRestoresAddress)
{
    uint8_t address = 0xFF;
    EXPECT_FALSE(detectWithChipId(0x00, BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);                                  // default address is not kept
    address = 0xFF;
    EXPECT_FALSE(detectWithChipId(0x61, BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
    EXPECT_FALSE(detectWithChipId(0x56, BUS_TYPE_I2C, NULL));
}

TEST(baroBmp280Test, TestDetectFindsAModuleStrappedToTheAlternateAddress)
{
    uint8_t address = 0;
    testOnlyAddress = 0x77;
    EXPECT_TRUE(detectWithChipId(BMP280_CHIP_ID, BUS_TYPE_I2C, &address));
    testOnlyAddress = 0;
    EXPECT_EQ(0x77, address);
}

TEST(baroBmp280Test, TestDetectKeepsTheDefaultAddressWhenItAnswers)
{
    uint8_t address = 0;
    testOnlyAddress = 0x76;
    EXPECT_TRUE(detectWithChipId(BMP280_CHIP_ID, BUS_TYPE_I2C, &address));
    testOnlyAddress = 0;
    EXPECT_EQ(0x76, address);
}

TEST(baroBmp280Test, TestDetectDoesNotRetryAConfiguredAddress)
{
    busDevice_t bus = {};
    bus.busType = BUS_TYPE_I2C;
    baroDev_t baro = {};
    baro.dev.bus = &bus;
    baro.dev.busType_u.i2c.address = 0x55;      // user-configured, answers nothing
    testOnlyAddress = 0x77;
    testReadResult = true;
    testReadData[0] = BMP280_CHIP_ID;
    EXPECT_FALSE(bmp280Detect(&baro));
    testOnlyAddress = 0;
    EXPECT_EQ(0x55, baro.dev.busType_u.i2c.address);
}

TEST(baroBmp280Test, TestDetectFailsWhenNeitherAddressAnswers)
{
    uint8_t address = 0xFF;
    testOnlyAddress = 0x50;
    EXPECT_FALSE(detectWithChipId(BMP280_CHIP_ID, BUS_TYPE_I2C, &address));
    testOnlyAddress = 0;
    EXPECT_EQ(0, address);
}

TEST(baroBmp280Test, TestSpiDetectSetsTheDividerForTheDatasheetClock)
{
    EXPECT_TRUE(detectWithChipId(BMP280_CHIP_ID, BUS_TYPE_SPI, NULL));
    EXPECT_EQ(BMP280_MAX_SPI_CLOCK, lastRequestedClock);
    EXPECT_EQ(SENTINEL_DIVIDER, lastDivider);
}

TEST(baroBmp280Test, TestI2cDetectDoesNotTouchTheSpiClock)
{
    EXPECT_TRUE(detectWithChipId(BMP280_CHIP_ID, BUS_TYPE_I2C, NULL));
    EXPECT_EQ(0u, lastRequestedClock);
    EXPECT_EQ(0, lastDivider);
}

TEST(baroBmp280Test, TestBmp280CalculateInvalidSampleAcceptsNullTemperature)
{
    bmp280SampleValid = false;
    int32_t pressure = 9;
    bmp280_calculate(&pressure, NULL);
    EXPECT_EQ(0, pressure);
    bmp280_calculate(NULL, NULL);
}

// STUBS

extern "C" {

void delay(uint32_t) {}
bool busReadRegisterBuffer(const extDevice_t *dev, uint8_t, uint8_t *data, uint8_t length)
{
    if (testOnlyAddress && dev->busType_u.i2c.address != testOnlyAddress) {
        return false;
    }
    if (testReadResult) {
        for (uint8_t i = 0; i < length; i++) {
            data[i] = testReadData[i];
        }
    }
    return testReadResult;
}
bool busReadRegisterBufferStart(const extDevice_t *dev, uint8_t reg, uint8_t *data, uint8_t length)
{
    return busReadRegisterBuffer(dev, reg, data, length);
}
bool busWriteRegister(const extDevice_t*, uint8_t, uint8_t) {return true;}
bool busWriteRegisterStart(const extDevice_t*, uint8_t, uint8_t) {return true;}
bool busBusy(const extDevice_t*, bool *error)
{
    if (error) {
        *error = testBusError;
    }
    return testBusBusy;
}

uint16_t spiCalculateDivider(uint32_t freq)
{
    lastRequestedClock = freq;
    return SENTINEL_DIVIDER;
}

void spiSetClkDivisor(const extDevice_t*, uint16_t divider)
{
    lastDivider = divider;
}

void spiPreinitCsByIO() {
}

void IOConfigGPIO() {
}

void IOHi() {
}

void IOInit() {
}

void IORelease() {
}


}
