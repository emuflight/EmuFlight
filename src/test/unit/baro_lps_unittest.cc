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
#include "drivers/bus_spi.h"

bool lpsDetect(baroDev_t *baro);
bool lps_read(baroDev_t *baro);
void lps_calculate(int32_t *pressure, int32_t *temperature);

extern uint32_t rawP;
extern uint16_t rawT;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static int statusReadOk, dataReadOk, ioInitCalls, readCalls;
static uint8_t statusValue;
static uint8_t dataFrame[5];

static void resetBus(void)
{
    statusReadOk = dataReadOk = true;
    ioInitCalls = readCalls = 0;
    statusValue = 0x03;
    memset(dataFrame, 0, sizeof(dataFrame));
    rawP = 0;
    rawT = 0;
}

TEST(baroLpsTest, TestDetectRejectsNonSpiBus)
{
    resetBus();
    busDevice_t bus = {};
    bus.busType = BUS_TYPE_I2C;
    baroDev_t baro = {};
    baro.dev.bus = &bus;
    EXPECT_FALSE(lpsDetect(&baro));
    EXPECT_EQ(0, ioInitCalls);              // no chip-select pin touched on an I2C device
    EXPECT_EQ(0, readCalls);
}

TEST(baroLpsTest, TestFailedStatusReadReportsFailureAndKeepsRawValues)
{
    resetBus();
    rawP = 111;
    rawT = 222;
    baroDev_t baro = {};
    statusReadOk = false;
    EXPECT_FALSE(lps_read(&baro));
    EXPECT_EQ(111u, rawP);
    EXPECT_EQ(222u, rawT);
}

TEST(baroLpsTest, TestFailedDataReadReportsFailureAndKeepsRawValues)
{
    resetBus();
    rawP = 111;
    rawT = 222;
    baroDev_t baro = {};
    dataReadOk = false;
    EXPECT_FALSE(lps_read(&baro));
    EXPECT_EQ(111u, rawP);
    EXPECT_EQ(222u, rawT);
}

TEST(baroLpsTest, TestDataIsConvertedWhenReadsSucceed)
{
    resetBus();
    baroDev_t baro = {};
    // OUT_XL, OUT_L, OUT_H, TEMP_L, TEMP_H: pressure 0x100000 LSB, temperature 0
    const uint8_t frame[5] = {0x00, 0x00, 0x10, 0x00, 0x00};
    memcpy(dataFrame, frame, sizeof(frame));
    EXPECT_TRUE(lps_read(&baro));
    EXPECT_EQ(0x100000u, rawP);
    int32_t pressure = 0, temperature = 0;
    lps_calculate(&pressure, &temperature);
    EXPECT_EQ(25600, pressure);             // 1048576 * 100 / 4096
    EXPECT_EQ(4250, temperature);           // rawT 0 gives the 42.5 degC offset
}

TEST(baroLpsTest, TestNoNewDataClearsRawValues)
{
    resetBus();
    rawP = 111;
    rawT = 222;
    statusValue = 0x00;
    baroDev_t baro = {};
    EXPECT_TRUE(lps_read(&baro));
    EXPECT_EQ(0u, rawP);
    EXPECT_EQ(0u, rawT);
}

// STUBS

extern "C" {

uint32_t millis(void) { return 0; }
bool spiWriteRegRB(const extDevice_t*, uint8_t, uint8_t) { return true; }
bool spiReadRegMskBufRB(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    readCalls++;
    // LPS_STATUS is register 0x27
    if ((reg & 0x3F) == 0x27) {
        if (!statusReadOk) {
            return false;
        }
        data[0] = statusValue;
        return true;
    }
    if (!dataReadOk) {
        return false;
    }
    memcpy(data, dataFrame, length);
    return true;
}
void spiWriteReg(const extDevice_t*, uint8_t, uint8_t) {}
void spiReadRegBuf(const extDevice_t*, uint8_t, uint8_t*, uint8_t) {}
uint16_t spiCalculateDivider(uint32_t) { return 2; }
void spiSetClkDivisor(const extDevice_t*, uint16_t) {}
void IOConfigGPIO() {}
void IOHi() {}
void IOInit() { ioInitCalls++; }

}
