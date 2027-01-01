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
#include "drivers/barometer/barometer_2smpb_02b.h"
#include "drivers/bus.h"

extern bool b2smpbSampleValid;
bool b2smpbReadUP(baroDev_t *baro);
bool b2smpbGetUP(baroDev_t *baro);

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static_assert(B2SMPB_PRESSURE_MIN_PA == 0.0f, "a pressure of 0 Pa marks an invalid sample");
static_assert(B2SMPB_PRESSURE_MAX_PA == 1.0e6f, "wide guard above the 110 kPa sensor range");
static_assert(B2SMPB_TEMPERATURE_MIN_C == -100, "wide guard below the -40 C sensor range");
static_assert(B2SMPB_TEMPERATURE_MAX_C == 200, "wide guard above the 85 C sensor range");

static const uint8_t REG_CHIP_ID = 0xD1;
static const uint8_t REG_IIR_CNT = 0xF1;
static const uint8_t REG_CTRL_MEAS = 0xF4;
static const uint8_t REG_PRESS_TXD2 = 0xF7;

// Calibration registers: {register, byte count}, most significant byte first, two's complement
struct otpEntry_t { uint8_t reg; uint8_t length; int32_t value; };

// aa = 4.2e-4 * x / 32767 and so on per the device formula; values chosen for a 25 C, 101325 Pa sample
static const otpEntry_t otpBase[] = {
    { 0xB3, 2, 16384 },    // PTAT31
    { 0xB1, 2, 1000 },     // PTAT21
    { 0xAD, 3, 1100000 },  // PTAT11
    { 0xA5, 2, 16384 },    // PR31
    { 0xA3, 2, 8192 },     // PR21: gives the fractional 32.5 in bp
    { 0xA0, 3, 0 },        // PR11
    { 0xAB, 2, 0 },        // TEMP31
    { 0xA9, 2, 0 },        // TEMP21
    { 0xA7, 2, 0 },        // TEMP11
};
static const unsigned OTP_COUNT = sizeof(otpBase) / sizeof(otpBase[0]);
static otpEntry_t otp[OTP_COUNT];

// raw pressure 0xB479A3, raw temperature 0x815094: 25.0 C and 101325 Pa for otpBase (float reference)
static const uint8_t roomFrame[6] = { 0xB4, 0x79, 0xA3, 0x81, 0x50, 0x94 };
// 0 C and 95000 Pa
static const uint8_t coldFrame[6] = { 0xB3, 0x3A, 0xFA, 0x90, 0xC8, 0xE0 };
// -10 C and 85000 Pa
static const uint8_t frostFrame[6] = { 0xAE, 0x65, 0xE8, 0x97, 0x0B, 0xCF };
// 25 C and 101325 Pa when TEMP21 is -16384 (negative coefficient)
static const uint8_t negativeCoeffFrame[6] = { 0xB4, 0x31, 0xA4, 0x81, 0x50, 0x94 };
static const uint8_t zeroFrame[6] = { 0, 0, 0, 0, 0, 0 };
static const uint8_t *sampleFrame = roomFrame;

static bool idReadOk = true;
static uint8_t chipId = 0x5C;
static int failOtpRegister = -1;
static bool iirWriteOk = true;
static bool startOk = true;
static bool busyResult = false;
static bool busyError = false;
static int idReads = 0;
static uint8_t lastIirWrite = 0xFF;
static uint8_t lastCtrlMeasWrite = 0xFF;
static unsigned lastReadStartLength = 0;
static uint32_t requestedClock = 0;

extern "C" {

void delay(uint32_t) {}
uint16_t spiCalculateDivider(uint32_t freq) { requestedClock = freq; return 1; }
void spiSetClkDivisor(const extDevice_t*, uint16_t) {}
void spiPreinitCsByIO(IO_t) {}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void IOHi(IO_t) {}
void IOInit(IO_t, resourceOwner_e, uint8_t) {}

bool busReadRegisterBuffer(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (reg == REG_CHIP_ID) {
        idReads++;
        if (!idReadOk) {
            return false;
        }
        data[0] = chipId;
        return true;
    }
    for (unsigned i = 0; i < OTP_COUNT; i++) {
        if (otp[i].reg == reg) {
            if (length != otp[i].length) {
                return false;     // the register image has one width; a read of another width is a driver error
            }
            if ((int)reg == failOtpRegister) {
                return false;     // a failed read leaves the destination untouched
            }
            const uint32_t raw = (uint32_t)otp[i].value;
            for (unsigned b = 0; b < length; b++) {
                data[b] = (raw >> (8 * (length - 1 - b))) & 0xFF;
            }
            return true;
        }
    }
    return false;
}

bool busWriteRegister(const extDevice_t*, uint8_t reg, uint8_t value)
{
    if (reg == REG_IIR_CNT) {
        lastIirWrite = value;
        return iirWriteOk;
    }
    return true;
}

bool busWriteRegisterStart(const extDevice_t*, uint8_t reg, uint8_t value)
{
    if (reg == REG_CTRL_MEAS) {
        lastCtrlMeasWrite = value;
    }
    return startOk;
}

bool busReadRegisterBufferStart(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    lastReadStartLength = length;
    if (!startOk || reg != REG_PRESS_TXD2) {
        return false;
    }
    memcpy(data, sampleFrame, length);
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

static bool detectOn(busType_e type, uint8_t *addressAfter)
{
    memset(&baro, 0, sizeof(baro));
    memset(&bus, 0, sizeof(bus));
    bus.busType = type;
    baro.dev.bus = &bus;
    baro.dev.busType_u.i2c.address = 0;
    const bool detected = baro2SMPB02BDetect(&baro);
    if (addressAfter) {
        *addressAfter = baro.dev.busType_u.i2c.address;
    }
    return detected;
}

static void setUp(void)
{
    memcpy(otp, otpBase, sizeof(otp));
    idReadOk = iirWriteOk = startOk = true;
    busyResult = busyError = false;
    chipId = 0x5C;
    failOtpRegister = -1;
    idReads = 0;
    sampleFrame = roomFrame;
    lastIirWrite = lastCtrlMeasWrite = 0xFF;
    lastReadStartLength = 0;
    requestedClock = 0;
    b2smpbSampleValid = false;
}

static void setOtp(uint8_t reg, int32_t value)
{
    for (unsigned i = 0; i < OTP_COUNT; i++) {
        if (otp[i].reg == reg) {
            otp[i].value = value;
        }
    }
}

static void readSample(void)
{
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
}

static void expectSample(int32_t centiDegrees, int32_t pascal)
{
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    // float reference of the datasheet compensation in double precision
    EXPECT_NEAR(centiDegrees, temperature, 1);
    EXPECT_NEAR(pascal, pressure, 3);
}

TEST(baro2smpb02bTest, TestDetectAppliesTheDefaultAddressAndDeclaresCombinedRead)
{
    setUp();
    uint8_t address = 0;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0x70, address);
    EXPECT_TRUE(baro.combined_read);
    EXPECT_EQ(40000, baro.up_delay);
    EXPECT_EQ(0x03, lastIirWrite);
}

TEST(baro2smpb02bTest, TestDetectRejectsOtherIdsAndFailedReadsAndRestoresAddress)
{
    setUp();
    uint8_t address = 0x55;
    chipId = 0x50;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
    EXPECT_EQ(5, idReads);                       // retried, then gave up

    setUp();
    idReadOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address));
    EXPECT_EQ(0, address);
}

TEST(baro2smpb02bTest, TestDetectFailsWhenACalibrationReadFails)
{
    // a failed read must not leave uninitialised bytes in the coefficients
    for (unsigned i = 0; i < OTP_COUNT; i++) {
        setUp();
        failOtpRegister = otpBase[i].reg;
        uint8_t address = 0;
        EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address)) << "register " << (int)otpBase[i].reg;
        EXPECT_EQ(0, address);
    }
}

TEST(baro2smpb02bTest, TestDetectFailsWhenTheFilterWriteFails)
{
    setUp();
    iirWriteOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, NULL));
}

TEST(baro2smpb02bTest, TestNoSampleIsValidAfterDetect)
{
    setUp();
    b2smpbSampleValid = true;
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    int32_t pressure = 5, temperature = 5;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

TEST(baro2smpb02bTest, TestSampleGivesTheReferenceValues)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readSample();
    expectSample(2500, 101325);
    EXPECT_EQ(6u, lastReadStartLength);

    sampleFrame = coldFrame;
    readSample();
    expectSample(0, 95000);

    sampleFrame = frostFrame;
    readSample();
    expectSample(-1000, 85000);
}

TEST(baro2smpb02bTest, TestFractionalPressureCoefficientIsNotTruncated)
{
    // PR21 gives bp = 32.5: an integer division would give 32 and a pressure 1.4 kPa high
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readSample();
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_LT(pressure, 101330);
    EXPECT_GT(pressure, 101320);
}

TEST(baro2smpb02bTest, TestNegativeCoefficientKeepsItsSign)
{
    setUp();
    setOtp(0xA9, -16384);       // TEMP21 as 0xC000
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    sampleFrame = negativeCoeffFrame;
    readSample();
    expectSample(2500, 101325);
}

TEST(baro2smpb02bTest, TestRawDataWithNoRealSolutionGivesAnInvalidSample)
{
    // the largest pressure offset with the largest quadratic term leaves a negative discriminant
    setUp();
    setOtp(0xA5, 32767);        // PR31
    setOtp(0xA0, 0x7FFFFF);     // PR11
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    sampleFrame = zeroFrame;
    readSample();
    EXPECT_FALSE(b2smpbSampleValid);
    int32_t pressure = 5, temperature = 5;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

static void expectInvalidSample(void)
{
    EXPECT_FALSE(b2smpbSampleValid);
    int32_t pressure = 5, temperature = 5;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

TEST(baro2smpb02bTest, TestTemperatureDataWithNoRealSolutionGivesAnInvalidSample)
{
    // the largest temperature offset with the largest quadratic term leaves a negative discriminant
    setUp();
    setOtp(0xB3, 32767);        // PTAT31
    setOtp(0xAD, 0x7FFFFF);     // PTAT11
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    sampleFrame = zeroFrame;
    readSample();
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestCorruptTemperatureFrameGivesAnInvalidSample)
{
    // the largest coefficients with a raw temperature of 0x4CADA8 give a temperature root of about 73000 degC and a
    // negative pressure divisor
    setUp();
    setOtp(0xB3, 1);            // PTAT31
    setOtp(0xB1, 0);            // PTAT21
    setOtp(0xAD, 0x7FFFFF);     // PTAT11
    setOtp(0xA5, 32767);        // PR31
    setOtp(0xA3, 32767);        // PR21
    setOtp(0xA0, 0);            // PR11
    setOtp(0xAB, -32768);       // TEMP31
    setOtp(0xA9, -32768);       // TEMP21
    setOtp(0xA7, -32768);       // TEMP11
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    static const uint8_t corruptFrame[6] = { 0x86, 0x1A, 0x80, 0x4C, 0xAD, 0xA8 };
    sampleFrame = corruptFrame;
    readSample();
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestTemperatureOutOfRangeAloneGivesAnInvalidSample)
{
    // same frame and coefficients as the corrupt frame test, but TEMP31 is positive: the pressure stays inside its
    // bounds, so only the temperature bound rejects the sample
    setUp();
    setOtp(0xB3, 1);            // PTAT31
    setOtp(0xB1, 0);            // PTAT21
    setOtp(0xAD, 0x7FFFFF);     // PTAT11
    setOtp(0xA5, 32767);        // PR31
    setOtp(0xA3, 32767);        // PR21
    setOtp(0xA0, 0);            // PR11
    setOtp(0xAB, 32767);        // TEMP31
    setOtp(0xA9, -32768);       // TEMP21
    setOtp(0xA7, -32768);       // TEMP11
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    static const uint8_t corruptFrame[6] = { 0x86, 0x1A, 0x80, 0x4C, 0xAD, 0xA8 };
    sampleFrame = corruptFrame;
    readSample();
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestPressureAboveTheLimitAloneGivesAnInvalidSample)
{
    // the smallest PR21 and a tiny PR31 with the largest raw pressure give about 840 kPa before compensation, and the
    // temperature coefficient TEMP21 at its minimum with a temperature root of 30000 (117 degC, inside the limit)
    // lowers the divisor to 0.79: the pressure is 1.06 MPa, above its bound, with the temperature in range
    setUp();
    setOtp(0xA5, 1);            // PR31
    setOtp(0xA3, -32768);       // PR21
    setOtp(0xA0, -8388608);     // PR11
    setOtp(0xA9, -32768);       // TEMP21
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    static const uint8_t frame[6] = { 0xFF, 0xFF, 0xFF, 0x4A, 0x89, 0xCA };
    sampleFrame = frame;
    readSample();
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestPressureBelowTheLimitAloneGivesAnInvalidSample)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    static const uint8_t frame[6] = { 0x00, 0x00, 0x00, 0x81, 0x50, 0x94 };
    sampleFrame = frame;
    readSample();
    expectInvalidSample();
}

// A frame is the pressure bytes followed by the temperature bytes. The pairs below sit 0.3 to 0.5 percent of the
// limit inside and outside it: the compensation runs in float, so an exact edge would test the rounding.
static void readFrame(const uint8_t pressure[3], const uint8_t temperature[3])
{
    static uint8_t frame[6];
    memcpy(frame, pressure, 3);
    memcpy(frame + 3, temperature, 3);
    sampleFrame = frame;
    readSample();
}

static const uint8_t roomPressureBytes[3] = { 0xB4, 0x79, 0xA3 };
static const uint8_t roomTemperatureBytes[3] = { 0x81, 0x50, 0x94 };

TEST(baro2smpb02bTest, TestTemperatureUpperLimitAcceptsInsideAndRejectsOutside)
{
    // temperature roots 51199.7 and 51200.3 in 1/256 degC, limit 51200
    static const uint8_t inside[3] = { 0x1C, 0x60, 0x54 };
    static const uint8_t outside[3] = { 0x1C, 0x60, 0x04 };
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readFrame(roomPressureBytes, inside);
    EXPECT_TRUE(b2smpbSampleValid);
    readFrame(roomPressureBytes, outside);
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestTemperatureLowerLimitAcceptsInsideAndRejectsOutside)
{
    // temperature roots -25599.8 and -25600.2 in 1/256 degC, limit -25600
    static const uint8_t inside[3] = { 0xD1, 0x49, 0xEC };
    static const uint8_t outside[3] = { 0xD1, 0x4A, 0x3C };
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readFrame(roomPressureBytes, inside);
    EXPECT_TRUE(b2smpbSampleValid);
    readFrame(roomPressureBytes, outside);
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestPressureUpperLimitAcceptsInsideAndRejectsOutside)
{
    // PR21 and PR11 at their minimum, a large PR31 and the largest raw pressure give 0.81 MPa before the temperature
    // compensation; the temperature roots 27685 and 28671 (inside the limit) give 0.995 MPa and 1.005 MPa
    static const uint8_t pressure[3] = { 0xFF, 0xFF, 0xFF };
    static const uint8_t temperatureInside[3] = { 0x4F, 0xC1, 0x08 };
    static const uint8_t temperatureOutside[3] = { 0x4D, 0x87, 0x04 };
    setUp();
    setOtp(0xA5, 1000);         // PR31
    setOtp(0xA3, -32768);       // PR21
    setOtp(0xA0, -8388608);     // PR11
    setOtp(0xA9, -32768);       // TEMP21
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readFrame(pressure, temperatureInside);
    EXPECT_TRUE(b2smpbSampleValid);
    readFrame(pressure, temperatureOutside);
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestPressureLowerLimitAcceptsInsideAndRejectsOutside)
{
    // with PR11 at 0 the raw pressure 0x800000 compensates to 0 Pa: 1000 counts above it is about 30 Pa, below it
    // is negative
    static const uint8_t pressureInside[3] = { 0x80, 0x03, 0xE8 };
    static const uint8_t pressureOutside[3] = { 0x7F, 0xFC, 0x18 };
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    static const uint8_t pressureAtLimit[3] = { 0x80, 0x00, 0x00 };
    readFrame(pressureInside, roomTemperatureBytes);
    EXPECT_TRUE(b2smpbSampleValid);
    readFrame(pressureOutside, roomTemperatureBytes);
    expectInvalidSample();
    // the limit itself is exclusive
    readFrame(pressureAtLimit, roomTemperatureBytes);
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestZeroLeadingCoefficientGivesAnInvalidSample)
{
    setUp();
    setOtp(0xB3, 0);            // PTAT31: temperature quadratic term 0
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readSample();
    expectInvalidSample();

    setUp();
    setOtp(0xA5, 0);            // PR31: pressure quadratic term 0
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readSample();
    expectInvalidSample();
}

TEST(baro2smpb02bTest, TestStartWritesTheDocumentedMeasurementMode)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    EXPECT_TRUE(baro.start_up(&baro));
    EXPECT_EQ(0x79, lastCtrlMeasWrite);       // temp_average 011 (4x), press_average 110 (32x), forced; datasheet table
}

TEST(baro2smpb02bTest, TestSpiUsesTheDatasheetClock)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_SPI, NULL));
    EXPECT_EQ(10000000u, requestedClock);
}

TEST(baro2smpb02bTest, TestReadStartInvalidatesPreviousSample)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    readSample();
    EXPECT_TRUE(b2smpbSampleValid);
    EXPECT_TRUE(baro.read_up(&baro));
    EXPECT_FALSE(b2smpbSampleValid);
}

TEST(baro2smpb02bTest, TestBusErrorKeepsSampleInvalid)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    ASSERT_TRUE(baro.read_up(&baro));
    busyError = true;
    EXPECT_TRUE(baro.get_up(&baro));
    EXPECT_FALSE(b2smpbSampleValid);
}

TEST(baro2smpb02bTest, TestBusyBusReportsNotReady)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    busyResult = true;
    lastReadStartLength = 0;
    EXPECT_FALSE(baro.read_up(&baro));
    EXPECT_FALSE(baro.get_up(&baro));
    EXPECT_EQ(0u, lastReadStartLength);
}

TEST(baro2smpb02bTest, TestFailedStartsReportFailure)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL));
    startOk = false;
    EXPECT_FALSE(baro.start_up(&baro));
    EXPECT_FALSE(baro.read_up(&baro));
}

// STUBS
extern "C" {
}
