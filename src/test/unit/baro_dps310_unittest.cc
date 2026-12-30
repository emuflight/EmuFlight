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

bool baroDPS310Detect(baroDev_t *baro);

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static const uint8_t DPS310_REG_ID = 0x0D;
static const uint8_t DPS310_REG_COEF = 0x10;
static const uint8_t DPS310_PRODUCT_ID = 0x10;
static const unsigned DATA_FRAME_SIZE = 6;
static const unsigned COEFFICIENT_COUNT = 18;

static bool busyResult = false;
static bool busyError = false;
static bool startOk = true;
static int startCalls = 0;
static uint8_t frame[DATA_FRAME_SIZE] = {};

// c0 = 32 (temperature 16.0 C), c00 = 256, c10 = 1; every other coefficient is 0
static const uint8_t coefficients[COEFFICIENT_COUNT] = {
    0x02, 0x00, 0x00,
    0x00, 0x10, 0x00,
    0x00, 0x01
};

extern "C" {

void delay(uint32_t) {}
void busDeviceRegister(const extDevice_t*) {}
bool busWriteRegister(const extDevice_t*, uint8_t, uint8_t) { return true; }
uint8_t busReadRegister(const extDevice_t*, uint8_t) { return 0xFF; }   // coefficients and sensor ready

bool busReadRegisterBuffer(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (reg == DPS310_REG_ID) {
        data[0] = DPS310_PRODUCT_ID;
    } else {
        memset(data, 0, length);
        for (unsigned i = 0; i < length && (reg - DPS310_REG_COEF + i) < sizeof(coefficients); i++) {
            data[i] = coefficients[reg - DPS310_REG_COEF + i];
        }
    }
    return true;
}

bool busReadRegisterBufferStart(const extDevice_t*, uint8_t, uint8_t *data, uint8_t length)
{
    startCalls++;
    if (startOk) {
        memcpy(data, frame, length);
    }
    return startOk;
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

static void setUp(void)
{
    busyResult = busyError = false;
    startOk = true;
    startCalls = 0;
    memset(frame, 0, sizeof(frame));
    frame[0] = 0x03;                                        // raw pressure 253952, scaled 1.0
    frame[1] = 0xE0;
    memset(&baro, 0, sizeof(baro));
    memset(&bus, 0, sizeof(bus));
    bus.busType = BUS_TYPE_I2C;
    baro.dev.bus = &bus;
    ASSERT_TRUE(baroDPS310Detect(&baro));
}

static void expectInvalid(void)
{
    int32_t pressure = 5, temperature = 5;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

TEST(baroDps310Test, TestNoSampleIsInvalidAfterDetect)
{
    setUp();
    expectInvalid();
}

TEST(baroDps310Test, TestValidFrameGivesPressureAndTemperature)
{
    setUp();
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(257, pressure);                               // c00 + c10 * 1.0
    EXPECT_EQ(1600, temperature);                           // c0 / 2 in centidegrees
}

TEST(baroDps310Test, TestReadStartInvalidatesPreviousSample)
{
    setUp();
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    ASSERT_TRUE(baro.read_up(&baro));
    expectInvalid();                                        // the next get has not run
}

TEST(baroDps310Test, TestBusErrorKeepsSampleInvalid)
{
    setUp();
    ASSERT_TRUE(baro.read_up(&baro));
    busyError = true;
    EXPECT_TRUE(baro.get_up(&baro));                        // the state machine moves on
    expectInvalid();
}

TEST(baroDps310Test, TestBusErrorAfterValidSampleDoesNotReuseIt)
{
    setUp();
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    ASSERT_TRUE(baro.read_up(&baro));
    busyError = true;
    EXPECT_TRUE(baro.get_up(&baro));
    expectInvalid();
}

TEST(baroDps310Test, TestBusyGetReportsNotReady)
{
    setUp();
    ASSERT_TRUE(baro.read_up(&baro));
    busyResult = true;
    EXPECT_FALSE(baro.get_up(&baro));
    expectInvalid();
}

TEST(baroDps310Test, TestBusyReadStartsNoTransfer)
{
    setUp();
    busyResult = true;
    EXPECT_FALSE(baro.read_up(&baro));
    EXPECT_EQ(0, startCalls);
}

TEST(baroDps310Test, TestFailedReadStartReportsFailure)
{
    setUp();
    startOk = false;
    EXPECT_FALSE(baro.read_up(&baro));
    expectInvalid();
}

TEST(baroDps310Test, TestFailedReadStartAfterValidSampleThenRecovery)
{
    setUp();
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    startOk = false;
    EXPECT_FALSE(baro.read_up(&baro));                      // the bus reports the failed transfer
    startOk = true;
    ASSERT_TRUE(baro.read_up(&baro));
    expectInvalid();                                        // the retry starts a new sample
    ASSERT_TRUE(baro.get_up(&baro));
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(257, pressure);
}

TEST(baroDps310Test, TestRedetectInvalidatesSample)
{
    setUp();
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    ASSERT_TRUE(baroDPS310Detect(&baro));
    expectInvalid();
}
