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
#include "drivers/exti.h"

extern bool bmp085InitDone;
extern volatile bool isConversionComplete;
extern bool isEOCConnected;
void bmp085_extiHandler(extiCallbackRec_t *cb);

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static const uint8_t BMP085_REG_CHIP_ID = 0xD0;
static const uint8_t BMP085_CHIP_ID_VALUE = 0x55;

static bool idleLevel = false;
static bool convertedLevel = false;
static int ioReadCalls = 0;
static int extiConfigCalls = 0;
static int extiReleaseCalls = 0;
static int extiDisableCalls = 0;
static int ioReleaseCalls = 0;
static int readStartCalls = 0;
static uint8_t chipId = BMP085_CHIP_ID_VALUE;
static extiCallbackRec_t *registeredCallback = NULL;
static int dummyIo = 0;
static uint32_t nowUs = 0;
static const uint32_t EOC_TIMEOUT_US = BMP085_EOC_TIMEOUT_US;
static_assert(BMP085_EOC_TIMEOUT_US == 54000, "twice the 27 ms pressure conversion delay");

extern "C" {

void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}
uint32_t micros(void) { return nowUs; }
IO_t IOGetByTag(ioTag_t) { return (IO_t)&dummyIo; }
void IOInit(IO_t, resourceOwner_e, uint8_t) {}
void IOConfigGPIO(IO_t, ioConfig_t) {}
void IOHi(IO_t) {}
void IOLo(IO_t) {}

bool IORead(IO_t)
{
    // first read is the idle level, later reads follow the finished conversion
    return (ioReadCalls++ == 0) ? idleLevel : convertedLevel;
}

void EXTIHandlerInit(extiCallbackRec_t *cb, extiHandlerCallback *fn) { cb->fn = fn; }
void EXTIConfig(IO_t, extiCallbackRec_t *cb, int, ioConfig_t, extiTrigger_t)
{
    extiConfigCalls++;
    registeredCallback = cb;
}
void EXTIEnable(IO_t, bool enable) { if (!enable) extiDisableCalls++; }
void IORelease(IO_t) { ioReleaseCalls++; }
void EXTIRelease(IO_t) { extiReleaseCalls++; }

bool busReadRegisterBuffer(const extDevice_t*, uint8_t reg, uint8_t *data, uint8_t length)
{
    memset(data, 0, length);
    if (reg == BMP085_REG_CHIP_ID) {
        data[0] = chipId;
    }
    return true;
}

bool busWriteRegisterStart(const extDevice_t*, uint8_t, uint8_t) { return true; }

bool busReadRegisterBufferStart(const extDevice_t*, uint8_t, uint8_t *data, uint8_t length)
{
    readStartCalls++;
    memset(data, 0, length);
    return true;
}

bool busBusy(const extDevice_t*, bool *error)
{
    if (error) {
        *error = false;
    }
    return false;
}

}

static baroDev_t baro = {};
static busDevice_t bus = {};
static const bmp085Config_t config = { 0, 1 };

static bool detect(void)
{
    ioReadCalls = extiConfigCalls = extiReleaseCalls = readStartCalls = 0;
    extiDisableCalls = ioReleaseCalls = 0;
    registeredCallback = NULL;
    isConversionComplete = false;
    isEOCConnected = false;
    nowUs = 0;
    memset(&baro, 0, sizeof(baro));
    memset(&bus, 0, sizeof(bus));
    bus.busType = BUS_TYPE_I2C;
    baro.dev.bus = &bus;
    bmp085InitDone = false;
    return bmp085Detect(&config, &baro);
}

TEST(baroBmp085EocTest, TestConnectedEocWaitsForTheConversionInterrupt)
{
    idleLevel = false;
    convertedLevel = true;
    chipId = BMP085_CHIP_ID_VALUE;
    ASSERT_TRUE(detect());
    EXPECT_TRUE(isEOCConnected);
    EXPECT_EQ(1, extiConfigCalls);
    ASSERT_TRUE(registeredCallback != NULL);

    ASSERT_TRUE(baro.start_ut(&baro));
    EXPECT_FALSE(baro.read_ut(&baro));                      // conversion not finished
    EXPECT_EQ(0, readStartCalls);
    registeredCallback->fn(registeredCallback);             // end of conversion interrupt
    EXPECT_TRUE(baro.read_ut(&baro));
    EXPECT_EQ(1, readStartCalls);

    ASSERT_TRUE(baro.start_up(&baro));                      // a new conversion clears the flag
    EXPECT_FALSE(baro.read_up(&baro));
    registeredCallback->fn(registeredCallback);
    EXPECT_TRUE(baro.read_up(&baro));
}

TEST(baroBmp085EocTest, TestEocHighWhileIdleIsTreatedAsNotConnected)
{
    idleLevel = true;
    convertedLevel = true;
    chipId = BMP085_CHIP_ID_VALUE;
    ASSERT_TRUE(detect());
    EXPECT_FALSE(isEOCConnected);
    ASSERT_TRUE(baro.start_ut(&baro));
    EXPECT_TRUE(baro.read_ut(&baro));                       // no wait on a wire that does not work
}

TEST(baroBmp085EocTest, TestEocThatNeverGoesHighIsTreatedAsNotConnected)
{
    idleLevel = false;
    convertedLevel = false;
    chipId = BMP085_CHIP_ID_VALUE;
    ASSERT_TRUE(detect());
    EXPECT_FALSE(isEOCConnected);
    EXPECT_EQ(1, extiDisableCalls);                         // no interrupts from a pin that never answered
    ASSERT_TRUE(baro.start_up(&baro));
    EXPECT_TRUE(baro.read_up(&baro));
}

TEST(baroBmp085EocTest, TestFailedDetectReleasesTheInterrupt)
{
    idleLevel = false;
    convertedLevel = true;
    chipId = 0x00;
    EXPECT_FALSE(detect());
    EXPECT_EQ(1, extiConfigCalls);
    EXPECT_EQ(1, extiReleaseCalls);
    EXPECT_EQ(1, ioReleaseCalls);                           // the pin owner is cleared as well
}

TEST(baroBmp085EocTest, TestMissingInterruptFallsBackToTheDelayMode)
{
    idleLevel = false;
    convertedLevel = true;
    chipId = BMP085_CHIP_ID_VALUE;
    ASSERT_TRUE(detect());
    ASSERT_TRUE(isEOCConnected);

    nowUs = 1000;
    ASSERT_TRUE(baro.start_up(&baro));
    nowUs = 1000 + EOC_TIMEOUT_US - 1;
    EXPECT_FALSE(baro.read_up(&baro));                      // still within the allowed wait
    EXPECT_TRUE(isEOCConnected);
    nowUs = 1000 + EOC_TIMEOUT_US;
    EXPECT_EQ(0, extiDisableCalls);
    EXPECT_TRUE(baro.read_up(&baro));                       // dead pin: the read proceeds
    EXPECT_FALSE(isEOCConnected);
    EXPECT_EQ(1, extiDisableCalls);                         // the interrupt is switched off with the fallback

    ASSERT_TRUE(baro.start_ut(&baro));                      // later conversions do not wait
    EXPECT_TRUE(baro.read_ut(&baro));
}

TEST(baroBmp085EocTest, TestTimeoutRestartsWithEachConversion)
{
    idleLevel = false;
    convertedLevel = true;
    chipId = BMP085_CHIP_ID_VALUE;
    ASSERT_TRUE(detect());
    nowUs = 0;
    ASSERT_TRUE(baro.start_ut(&baro));
    nowUs = EOC_TIMEOUT_US - 1;
    ASSERT_TRUE(baro.start_up(&baro));                      // new conversion, new deadline
    nowUs = EOC_TIMEOUT_US + 1000;
    EXPECT_FALSE(baro.read_up(&baro));
    EXPECT_TRUE(isEOCConnected);
}
