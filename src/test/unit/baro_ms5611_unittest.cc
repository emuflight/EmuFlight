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

#include "platform.h"
#include "target.h"
#include "drivers/barometer/barometer.h"
#include "drivers/bus.h"

int8_t ms5611_crc(uint16_t *prom);
void ms5611_calculate(int32_t *pressure, int32_t *temperature);
bool ms5611_read_ut(baroDev_t *baro);
bool ms5611_get_ut(baroDev_t *baro);
bool ms5611_read_up(baroDev_t *baro);
bool ms5611_get_up(baroDev_t *baro);

extern uint16_t ms5611_c[8];
extern uint32_t ms5611_up;
extern uint32_t ms5611_ut;
extern bool ms5611UtValid;
extern bool ms5611UpValid;

}


#include "unittest_macros.h"
#include "gtest/gtest.h"


TEST(baroMS5611Test, TestValidMs5611Crc)
{
    // given
    uint16_t ms5611_prom[] = {0x3132,0x3334,0x3536,0x3738,0x3940,0x4142,0x4344,0x450B};

    // when
    int8_t result = ms5611_crc(ms5611_prom);

    // then
    EXPECT_EQ(0, result);
}

TEST(baroMS5611Test, TestInvalidMs5611Crc)
{
    // given
    uint16_t ms5611_prom[] = {0x3132,0x3334,0x3536,0x3738,0x3940,0x4142,0x4344,0x4500};

    // when
    int8_t result = ms5611_crc(ms5611_prom);

    // then
    EXPECT_EQ(-1, result);
}

TEST(baroMS5611Test, TestMs5611AllZeroProm)
{
    // given
    uint16_t ms5611_prom[] = {0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000};

    // when
    int8_t result = ms5611_crc(ms5611_prom);

    // then
    EXPECT_EQ(-1, result);
}

TEST(baroMS5611Test, TestMs5611AllOnesProm)
{
    // given
    uint16_t ms5611_prom[] = {0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF,0xFFFF};

    // when
    int8_t result = ms5611_crc(ms5611_prom);

    // then
    EXPECT_EQ(-1, result);
}

TEST(baroMS5611Test, TestMs5611CalculatePressureGT20Deg)
{
    // given
    int32_t pressure, temperature;
    uint16_t ms5611_c_test[] = {0x0000, 40127, 36924, 23317, 23282, 33464, 28312, 0x0000}; // calibration data from MS5611 datasheet
    memcpy(&ms5611_c, &ms5611_c_test, sizeof(ms5611_c_test));

    ms5611UtValid = ms5611UpValid = true;
    ms5611_up = 9085466; // Digital pressure value from MS5611 datasheet
    ms5611_ut = 8569150; // Digital temperature value from MS5611 datasheet

    // when
    ms5611_calculate(&pressure, &temperature);

    // then
    EXPECT_EQ(2007, temperature); // 20.07 deg C
    EXPECT_EQ(100009, pressure);  // 1000.09 mbar
}

TEST(baroMS5611Test, TestMs5611CalculatePressureLT20Deg)
{
    // given
    int32_t pressure, temperature;
    uint16_t ms5611_c_test[] = {0x0000, 40127, 36924, 23317, 23282, 33464, 28312, 0x0000}; // calibration data from MS5611 datasheet
    memcpy(&ms5611_c, &ms5611_c_test, sizeof(ms5611_c_test));

    ms5611UtValid = ms5611UpValid = true;
    ms5611_up = 9085466; // Digital pressure value from MS5611 datasheet
    ms5611_ut = 8069150; // Digital temperature value

    // when
    ms5611_calculate(&pressure, &temperature);

    // then
    EXPECT_EQ(205, temperature); // 2.05 deg C
    EXPECT_EQ(96512, pressure);  // 965.12 mbar
}

TEST(baroMS5611Test, TestMs5611CalculatePressureLTMinus15Deg)
{
    // given
    int32_t pressure, temperature;
    uint16_t ms5611_c_test[] = {0x0000, 40127, 36924, 23317, 23282, 33464, 28312, 0x0000}; // calibration data from MS5611 datasheet
    memcpy(&ms5611_c, &ms5611_c_test, sizeof(ms5611_c_test));

    ms5611UtValid = ms5611UpValid = true;
    ms5611_up = 9085466; // Digital pressure value from MS5611 datasheet
    ms5611_ut = 7369150; // Digital temperature value

    // when
    ms5611_calculate(&pressure, &temperature);

    // then
    EXPECT_EQ(-2710, temperature); // -27.10 deg C
    EXPECT_EQ(90613, pressure);  // 906.13 mbar
}

// Spec: a sample is valid only when both conversion reads completed without a bus error; an
// invalid sample reports a pressure of 0.
static bool busBusyResult, busErrorResult, readStartResult;
static int readStartCalls;
static uint8_t readStartReg;
static uint8_t adcFrame[3];

static void resetBus(void)
{
    busBusyResult = busErrorResult = false;
    readStartResult = true;
    readStartCalls = 0;
    readStartReg = 0xFF;
    adcFrame[0] = 0x8A; adcFrame[1] = 0xA2; adcFrame[2] = 0x1A; // 9085466 (datasheet value)
    ms5611UtValid = ms5611UpValid = false;
    ms5611_ut = ms5611_up = 1;              // never equal to the frame values
}

static void loadDatasheetProm(void)
{
    uint16_t ms5611_c_test[] = {0x0000, 40127, 36924, 23317, 23282, 33464, 28312, 0x0000};
    memcpy(&ms5611_c, &ms5611_c_test, sizeof(ms5611_c_test));
}

TEST(baroMS5611Test, TestMs5611SampleIsValidAfterCompletedReads)
{
    resetBus();
    loadDatasheetProm();
    baroDev_t baro = {};
    ms5611_ut = 8569150;
    ms5611UpValid = true;                   // result of an earlier read
    EXPECT_TRUE(ms5611_read_up(&baro));
    EXPECT_FALSE(ms5611UpValid);            // cleared at read start
    EXPECT_TRUE(ms5611_get_up(&baro));
    EXPECT_TRUE(ms5611UpValid);
    EXPECT_EQ(9085466u, ms5611_up);
    EXPECT_EQ(0x00, readStartReg);          // ADC read command goes out raw, not with the SPI read bit
    ms5611UtValid = true;
    int32_t pressure = -1, temperature = -1;
    ms5611_calculate(&pressure, &temperature);
    EXPECT_EQ(100009, pressure);
}

TEST(baroMS5611Test, TestMs5611ZeroAdcResultIsInvalid)
{
    resetBus();
    loadDatasheetProm();
    baroDev_t baro = {};
    adcFrame[0] = adcFrame[1] = adcFrame[2] = 0;    // datasheet: a repeated or early ADC read returns 0
    ASSERT_TRUE(ms5611_read_ut(&baro));
    EXPECT_TRUE(ms5611_get_ut(&baro));
    EXPECT_FALSE(ms5611UtValid);
    ASSERT_TRUE(ms5611_read_up(&baro));
    EXPECT_TRUE(ms5611_get_up(&baro));
    EXPECT_FALSE(ms5611UpValid);
    int32_t pressure = -1, temperature = -1;
    ms5611_calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
}

TEST(baroMS5611Test, TestMs5611FailedReadStartKeepsPressureInvalid)
{
    resetBus();
    loadDatasheetProm();
    baroDev_t baro = {};
    ms5611UtValid = true;
    readStartResult = false;
    EXPECT_FALSE(ms5611_read_up(&baro));    // retried by the state machine
    EXPECT_FALSE(ms5611UpValid);
}

TEST(baroMS5611Test, TestMs5611BusErrorYieldsInvalidPressure)
{
    resetBus();
    loadDatasheetProm();
    baroDev_t baro = {};
    ms5611_ut = 8569150;
    ms5611UtValid = true;
    ASSERT_TRUE(ms5611_read_up(&baro));
    busErrorResult = true;
    EXPECT_TRUE(ms5611_get_up(&baro));      // completed with an error
    EXPECT_FALSE(ms5611UpValid);
    int32_t pressure = -1, temperature = -1;
    ms5611_calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
}

TEST(baroMS5611Test, TestMs5611TemperatureErrorYieldsInvalidPressure)
{
    resetBus();
    loadDatasheetProm();
    baroDev_t baro = {};
    ms5611UtValid = true;                   // result of an earlier read
    ASSERT_TRUE(ms5611_read_ut(&baro));
    EXPECT_FALSE(ms5611UtValid);            // cleared at read start
    busErrorResult = true;
    EXPECT_TRUE(ms5611_get_ut(&baro));
    EXPECT_FALSE(ms5611UtValid);
    ms5611UpValid = true;
    ms5611_up = 9085466;
    int32_t pressure = -1;
    ms5611_calculate(&pressure, NULL);      // NULL temperature accepted
    EXPECT_EQ(0, pressure);
}

TEST(baroMS5611Test, TestMs5611ReadAndGetWaitWhileBusBusy)
{
    resetBus();
    baroDev_t baro = {};
    busBusyResult = true;
    EXPECT_FALSE(ms5611_read_up(&baro));
    EXPECT_FALSE(ms5611_get_up(&baro));
    EXPECT_FALSE(ms5611_read_ut(&baro));
    EXPECT_FALSE(ms5611_get_ut(&baro));
    EXPECT_EQ(0, readStartCalls);           // no transfer started while busy
}

// STUBS

extern "C" {

bool busBusy(const extDevice_t*, bool *error)
{
    if (error) {
        *error = busErrorResult;
    }
    return busBusyResult;
}
bool busRawReadRegisterBufferStart(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t len)
{
    readStartCalls++;
    readStartReg = reg;
    if (readStartResult) {
        memcpy(data, adcFrame, len);
    }
    return readStartResult;
}
bool busRawWriteRegisterStart(const extDevice_t*, uint8_t, uint8_t) {return true;}
bool busRawReadRegisterBuffer(const extDevice_t*, uint8_t, uint8_t*, uint8_t) {return true;}
bool busRawWriteRegister(const extDevice_t*, uint8_t, uint8_t) {return true;}
uint16_t spiCalculateDivider(uint32_t) {return 2;}

void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}

void spiSetClkDivisor() {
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
