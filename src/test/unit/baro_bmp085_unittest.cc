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
#include "drivers/barometer/barometer_bmp085.h"
#include "drivers/bus.h"

extern bool bmp085InitDone;
extern bool bmp085UtValid;
extern bool bmp085UpValid;
extern uint16_t bmp085_ut;
extern uint32_t bmp085_up;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static bool busyResult, busyError, startOk, writeOk;
static int readStartCalls, writeStartCalls;
static uint8_t readReg, readLength, writeReg, writeValue;
static uint8_t frame[3];

// datasheet calibration example, big endian
static const uint8_t calibration[22] = {
    0x01, 0x98, 0xFF, 0xB8, 0xC7, 0xD1, 0x7F, 0xE5, 0x7F, 0xF5, 0x5A, 0x71,
    0x18, 0x2E, 0x00, 0x04, 0x80, 0x00, 0xDD, 0xF9, 0x0B, 0x34
};

extern "C" {

void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}
IO_t IOGetByTag(ioTag_t) { return NULL; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void IOHi(IO_t) {}
void IOLo(IO_t) {}
bool IORead(IO_t) { return false; }

bool busReadRegisterBuffer(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (reg == 0xD0) {
        data[0] = 0x55;                                     // chip id
    } else if (reg == 0xAA) {
        memcpy(data, calibration, length);
    } else {
        memset(data, 0, length);
    }
    return true;
}

bool busWriteRegisterStart(const extDevice_t*, uint8_t reg, uint8_t value)
{
    writeStartCalls++;
    writeReg = reg;
    writeValue = value;
    return writeOk;
}

bool busReadRegisterBufferStart(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    readStartCalls++;
    readReg = reg;
    readLength = length;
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

static baroDev_t baro;
static busDevice_t bus;

// false when detection failed: the caller stops, the callbacks are not installed
static bool setUp(void)
{
    busyResult = busyError = false;
    startOk = writeOk = true;
    readStartCalls = writeStartCalls = 0;
    readReg = readLength = writeReg = writeValue = 0;
    memset(frame, 0, sizeof(frame));
    memset(&baro, 0, sizeof(baro));
    memset(&bus, 0, sizeof(bus));
    bus.busType = BUS_TYPE_I2C;
    baro.dev.bus = &bus;
    bmp085InitDone = false;
    return bmp085Detect(NULL, &baro);
}

static void expectInvalid(void)
{
    int32_t pressure = 5, temperature = 5;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

static void completeCycle(void)
{
    frame[0] = 0x6C;                                        // raw temperature 27898, datasheet example
    frame[1] = 0xFA;
    ASSERT_TRUE(baro.read_ut(&baro));
    ASSERT_TRUE(baro.get_ut(&baro));
    frame[0] = 0x0B;                                        // raw pressure 23843 << 5 at oversampling 3
    frame[1] = 0xA4;
    frame[2] = 0x60;
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
}

TEST(baroBmp085Test, TestNoSampleIsInvalidAfterDetect)
{
    ASSERT_TRUE(setUp());
    expectInvalid();
}

TEST(baroBmp085Test, TestCompleteCycleParsesFramesAndIsValid)
{
    ASSERT_TRUE(setUp());
    completeCycle();
    EXPECT_EQ(27898, bmp085_ut);
    EXPECT_EQ(23843u, bmp085_up);
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(1500, temperature);                           // 15.00 C from the datasheet example, in centidegrees
    EXPECT_NE(0, pressure);
}

TEST(baroBmp085Test, TestReadsUseTheAdcRegisterAndFrameLengths)
{
    ASSERT_TRUE(setUp());
    ASSERT_TRUE(baro.read_ut(&baro));
    EXPECT_EQ(0xF6, readReg);
    EXPECT_EQ(2, readLength);
    ASSERT_TRUE(baro.read_up(&baro));
    EXPECT_EQ(0xF6, readReg);
    EXPECT_EQ(3, readLength);
}

TEST(baroBmp085Test, TestStartsWriteTheControlRegisterAndReportTheResult)
{
    ASSERT_TRUE(setUp());
    EXPECT_TRUE(baro.start_ut(&baro));
    EXPECT_EQ(0xF4, writeReg);
    EXPECT_EQ(0x2E, writeValue);
    EXPECT_TRUE(baro.start_up(&baro));
    EXPECT_EQ(0xF4, writeReg);
    EXPECT_EQ(0xF4, writeValue);                            // 0x34 + (oversampling 3 << 6)
    writeOk = false;
    EXPECT_FALSE(baro.start_ut(&baro));
    EXPECT_FALSE(baro.start_up(&baro));
}

TEST(baroBmp085Test, TestReadStartInvalidatesPreviousResults)
{
    ASSERT_TRUE(setUp());
    completeCycle();
    ASSERT_TRUE(baro.read_ut(&baro));
    expectInvalid();                                        // temperature of the new cycle is not read yet
    ASSERT_TRUE(baro.get_ut(&baro));
    ASSERT_TRUE(baro.read_up(&baro));
    expectInvalid();                                        // pressure of the new cycle is not read yet
}

TEST(baroBmp085Test, TestBusErrorOnTemperatureKeepsSampleInvalid)
{
    ASSERT_TRUE(setUp());
    ASSERT_TRUE(baro.read_ut(&baro));
    busyError = true;
    EXPECT_TRUE(baro.get_ut(&baro));
    busyError = false;
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
    expectInvalid();
}

TEST(baroBmp085Test, TestBusErrorOnPressureKeepsSampleInvalid)
{
    ASSERT_TRUE(setUp());
    completeCycle();
    ASSERT_TRUE(baro.read_ut(&baro));
    ASSERT_TRUE(baro.get_ut(&baro));
    ASSERT_TRUE(baro.read_up(&baro));
    busyError = true;
    EXPECT_TRUE(baro.get_up(&baro));
    expectInvalid();
}

TEST(baroBmp085Test, TestBusyBusReportsNotReadyAndStartsNoTransfer)
{
    ASSERT_TRUE(setUp());
    busyResult = true;
    EXPECT_FALSE(baro.read_ut(&baro));
    EXPECT_FALSE(baro.read_up(&baro));
    EXPECT_FALSE(baro.get_ut(&baro));
    EXPECT_FALSE(baro.get_up(&baro));
    EXPECT_EQ(0, readStartCalls);
}

TEST(baroBmp085Test, TestFailedReadStartReportsFailure)
{
    ASSERT_TRUE(setUp());
    startOk = false;
    EXPECT_FALSE(baro.read_ut(&baro));
    EXPECT_FALSE(baro.read_up(&baro));
}
