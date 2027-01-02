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
#include "drivers/bus.h"

bool qmp6988Detect(baroDev_t *baro);
void qmp6988_calculate(int32_t *pressure, int32_t *temperature);
bool qmp6988_read_up(baroDev_t *baro);
bool qmp6988_get_up(baroDev_t *baro);

extern int32_t qmp6988_up;
extern int32_t qmp6988_ut;
extern bool qmp6988SampleValid;

// same layout as qmp6988_calib_param_t in the driver
extern struct {
    float Coe_a0, Coe_a1, Coe_a2, Coe_b00, Coe_bt1, Coe_bt2;
    float Coe_bp1, Coe_b11, Coe_bp2, Coe_b12, Coe_b21, Coe_bp3;
} qmp6988_cal;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static bool testBusBusy, testBusError, testReadResult;
static int testChipIdOk, testOtpReadOk, testRegisterReads;
static int testReadStarts;
static uint8_t testFrame[6];

static void resetBus(void)
{
    testBusBusy = testBusError = false;
    testReadResult = true;
    testReadStarts = 0;
    testChipIdOk = testOtpReadOk = true;
    testRegisterReads = 0;
    // pressure 0x123456, temperature 0x89ABCD (datasheet data layout: MSB first)
    const uint8_t frame[6] = {0x12, 0x34, 0x56, 0x89, 0xAB, 0xCD};
    memcpy(testFrame, frame, sizeof(frame));
    qmp6988SampleValid = false;
    memset(&qmp6988_cal, 0, sizeof(qmp6988_cal));
    qmp6988_up = 0;
    qmp6988_ut = 0;
}

TEST(baroQmp6988Test, TestFrameIsParsedMsbFirstAndMarkedValid)
{
    resetBus();
    baroDev_t baro = {};
    qmp6988SampleValid = true;              // result of an earlier read
    ASSERT_TRUE(qmp6988_read_up(&baro));
    EXPECT_FALSE(qmp6988SampleValid);       // cleared at read start
    ASSERT_TRUE(qmp6988_get_up(&baro));
    EXPECT_TRUE(qmp6988SampleValid);
    EXPECT_EQ(0x123456, qmp6988_up);
    EXPECT_EQ(0x89ABCD, qmp6988_ut);
}

TEST(baroQmp6988Test, TestBusErrorKeepsSampleInvalidAndPressureZero)
{
    resetBus();
    baroDev_t baro = {};
    ASSERT_TRUE(qmp6988_read_up(&baro));
    testBusError = true;
    EXPECT_TRUE(qmp6988_get_up(&baro));     // completed with an error
    EXPECT_FALSE(qmp6988SampleValid);
    int32_t pressure = 12345, temperature = 678;
    qmp6988_calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

TEST(baroQmp6988Test, TestInvalidSampleAcceptsNullTemperature)
{
    resetBus();
    int32_t pressure = 12345;
    qmp6988_calculate(&pressure, NULL);
    EXPECT_EQ(0, pressure);
}

TEST(baroQmp6988Test, TestFailedReadStartIsRetried)
{
    resetBus();
    baroDev_t baro = {};
    testReadResult = false;
    EXPECT_FALSE(qmp6988_read_up(&baro));
    EXPECT_FALSE(qmp6988SampleValid);
    testReadResult = true;
    EXPECT_TRUE(qmp6988_read_up(&baro));
    EXPECT_EQ(2, testReadStarts);
}

TEST(baroQmp6988Test, TestReadAndGetWaitWhileBusBusy)
{
    resetBus();
    baroDev_t baro = {};
    testBusBusy = true;
    EXPECT_FALSE(qmp6988_read_up(&baro));
    EXPECT_FALSE(qmp6988_get_up(&baro));
    EXPECT_EQ(0, testReadStarts);           // no transfer started while busy
}

TEST(baroQmp6988Test, TestValidSampleIsCompensated)
{
    resetBus();
    qmp6988SampleValid = true;
    // temperature = a0 = 2560 (output 2560 / 256 = 10); pressure = b00 + bp1 * Dp
    qmp6988_cal.Coe_a0 = 2560.0f;
    qmp6988_cal.Coe_b00 = 100000.0f;
    qmp6988_cal.Coe_bp1 = 1.0f;
    qmp6988_up = 1024 * 1024 * 8 + 50;
    qmp6988_ut = 1024 * 1024 * 8;
    int32_t pressure = 777, temperature = 888;
    qmp6988_calculate(&pressure, &temperature);
    EXPECT_EQ(100050, pressure);
    EXPECT_EQ(10, temperature);
}

TEST(baroQmp6988Test, TestSameSampleIsZeroWhenInvalid)
{
    resetBus();
    qmp6988_cal.Coe_a0 = 2560.0f;
    qmp6988_cal.Coe_b00 = 100000.0f;
    qmp6988SampleValid = false;
    int32_t pressure = 777, temperature = 888;
    qmp6988_calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

static void detectOnI2c(bool *detected, uint8_t *addressAfter)
{
    busDevice_t bus = {};
    bus.busType = BUS_TYPE_I2C;
    baroDev_t baro = {};
    baro.dev.bus = &bus;
    baro.dev.busType_u.i2c.address = 0;
    *detected = qmp6988Detect(&baro);
    *addressAfter = baro.dev.busType_u.i2c.address;
}

TEST(baroQmp6988Test, TestDetectFailsAndRestoresAddressWhenChipIdReadFails)
{
    resetBus();
    testChipIdOk = false;
    bool detected = true;
    uint8_t address = 0xFF;
    detectOnI2c(&detected, &address);
    EXPECT_FALSE(detected);
    EXPECT_EQ(0, address);                  // default address undone
    EXPECT_EQ(1, testRegisterReads);        // stops before the coefficient read
}

TEST(baroQmp6988Test, TestDetectFailsAndRestoresAddressWhenCoefficientReadFails)
{
    resetBus();
    testOtpReadOk = false;
    bool detected = true;
    uint8_t address = 0xFF;
    detectOnI2c(&detected, &address);
    EXPECT_FALSE(detected);
    EXPECT_EQ(0, address);
    EXPECT_EQ(2, testRegisterReads);        // chip id, then the failed coefficient read
}

TEST(baroQmp6988Test, TestDetectSucceedsWhenReadsSucceed)
{
    resetBus();
    bool detected = false;
    uint8_t address = 0;
    detectOnI2c(&detected, &address);
    EXPECT_TRUE(detected);
    EXPECT_NE(0, address);                  // default address kept
}

// STUBS

extern "C" {

void delay(uint32_t) {}
bool busReadRegisterBuffer(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    testRegisterReads++;
    if (reg == 0xD1) { // chip id register
        data[0] = 0x5c;
        return testChipIdOk;
    }
    memset(data, 0, length);
    return testOtpReadOk;
}
bool busWriteRegister(const extDevice_t*, uint8_t, uint8_t) {return true;}
bool busWriteRegisterStart(const extDevice_t*, uint8_t, uint8_t) {return true;}
bool busReadRegisterBufferStart(const extDevice_t*, uint8_t, uint8_t *data, uint8_t length)
{
    testReadStarts++;
    if (testReadResult) {
        memcpy(data, testFrame, length);
    }
    return testReadResult;
}
bool busBusy(const extDevice_t*, bool *error)
{
    if (error) {
        *error = testBusError;
    }
    return testBusBusy;
}
uint16_t spiCalculateDivider(uint32_t) {return 2;}
void spiSetClkDivisor() {}
void spiPreinitCsByIO() {}
void IOConfigGPIO() {}
void IOHi() {}
void IOInit() {}
void IORelease() {}

}
