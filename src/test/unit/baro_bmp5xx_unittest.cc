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
#include "drivers/barometer/barometer_bmp5xx.h"
#include "drivers/bus.h"
#include "drivers/exti.h"

extern bool bmp5xxSampleValid;
extern uint32_t bmp5xx_up;
extern uint32_t bmp5xx_ut;

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static const uint8_t REG_CHIP_ID = 0x01;
static const uint8_t REG_TEMP_DATA = 0x1D;
static const uint8_t REG_DSP_CONFIG = 0x30;
static const uint8_t REG_DSP_IIR = 0x31;
static const uint8_t REG_OSR_CONFIG = 0x36;
static int extiConfigured = 0;
static int ioInitCount = 0;
static bool extiEnabled = false;
static int lastIntConfigWrite = -1;
static int lastIntSourceWrite = -1;
static const uint8_t REG_ODR_CONFIG = 0x37;
static const uint8_t REG_CMD = 0x7E;

// temperature 0x190000 = 25.00 degC, pressure 0x62F340 = 101325 Pa, least significant byte first
static const uint8_t roomFrame[11] = { 0x00, 0x00, 0x19, 0x40, 0xF3, 0x62, 0, 0, 0, 0, 0x01 };   // last byte: INT_STATUS, data ready
// temperature -10.00 degC is 0xF60000 as a 24 bit two's complement value, pressure 85000 Pa = 0x530200
static const uint8_t frostFrame[11] = { 0x00, 0x00, 0xF6, 0x00, 0x02, 0x53, 0, 0, 0, 0, 0x01 };
// the same output again: INT_STATUS was cleared by the previous read
static const uint8_t repeatedFrame[11] = { 0x00, 0x00, 0x19, 0x40, 0xF3, 0x62, 0, 0, 0, 0, 0x00 };
// data ready together with the power-on-reset bit
static const uint8_t porFrame[11] = { 0x00, 0x00, 0x19, 0x40, 0xF3, 0x62, 0, 0, 0, 0, 0x11 };
static const uint8_t *sampleFrame = roomFrame;

static uint8_t chipId = 0x50;
static int presentAddress = 0x47;           // I2C address the chip answers on; -1 answers on SPI only
static bool idReadOk = true;
static int failWriteRegister = -1;
static bool startOk = true;
static bool busyResult = false;
static bool busyError = false;
static int resetWrites = 0;
static uint8_t lastOsrWrite = 0xFF;
static uint8_t lastOdrWrite = 0xFF;
static uint8_t lastDspWrite = 0xFF;
static uint8_t lastIirWrite = 0xFF;
static unsigned lastReadStartLength = 0;
static uint32_t requestedClock = 0;
static int chipIdReads = 0;
static bool spiNeedsActivation = true;     // the first SPI read after power up or reset returns invalid data
static int chipIdReadsAtReset = 0;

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
    const bool spi = dev->bus->busType == BUS_TYPE_SPI;
    if (reg != REG_CHIP_ID || !idReadOk) {
        return false;
    }
    if (!spi && dev->busType_u.i2c.address != presentAddress) {
        return false;                       // no acknowledge from another address
    }
    chipIdReads++;
    if (spi && spiNeedsActivation) {
        spiNeedsActivation = false;
        memset(data, 0x00, length);         // datasheet 4.1: the content of this first read is invalid
        return true;
    }
    // datasheet figure 10: the data follows the address byte, there is no dummy byte
    memset(data, 0xEE, length);
    data[0] = chipId;
    return true;
}

bool busWriteRegister(const extDevice_t*, uint8_t reg, uint8_t value)
{
    switch (reg) {
    case REG_CMD:
        resetWrites++;
        chipIdReadsAtReset = chipIdReads;
        spiNeedsActivation = true;
        break;
    case REG_DSP_CONFIG:
        lastDspWrite = value;
        break;
    case REG_DSP_IIR:
        lastIirWrite = value;
        break;
    case REG_OSR_CONFIG:
        lastOsrWrite = value;
        break;
    case 0x14:
        lastIntConfigWrite = value;
        break;
    case 0x15:
        lastIntSourceWrite = value;
        break;
    case REG_ODR_CONFIG:
        lastOdrWrite = value;
        break;
    }
    return reg != failWriteRegister;
}

bool busReadRegisterBufferStart(const extDevice_t *dev, uint8_t reg, uint8_t *data, uint8_t length)
{
    lastReadStartLength = length;
    if (!startOk || reg != REG_TEMP_DATA) {
        return false;
    }
    UNUSED(dev);
    memset(data, 0xEE, length);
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
static bmp5xxConfig_t config = { 0 };

static bool detectOn(busType_e type, uint8_t *addressAfter, uint8_t *chipAfter)
{
    memset(&baro, 0, sizeof(baro));
    memset(&bus, 0, sizeof(bus));
    bus.busType = type;
    baro.dev.bus = &bus;
    baro.dev.busType_u.i2c.address = 0;
    const bool detected = bmp5xxDetect(&config, &baro, chipAfter);
    if (addressAfter) {
        *addressAfter = baro.dev.busType_u.i2c.address;
    }
    return detected;
}

static void setUp(void)
{
    extiConfigured = 0;
    ioInitCount = 0;
    extiEnabled = false;
    lastIntConfigWrite = lastIntSourceWrite = -1;
    config.eocTag = 0;
    chipId = 0x50;
    presentAddress = 0x47;
    idReadOk = startOk = true;
    busyResult = busyError = false;
    failWriteRegister = -1;
    resetWrites = 0;
    lastOsrWrite = lastOdrWrite = lastDspWrite = lastIirWrite = 0xFF;
    lastReadStartLength = 0;
    requestedClock = 0;
    chipIdReads = chipIdReadsAtReset = 0;
    spiNeedsActivation = true;
    sampleFrame = roomFrame;
    bmp5xxSampleValid = false;
    bmp5xx_up = bmp5xx_ut = 0;
}

static void readSample(void)
{
    ASSERT_TRUE(baro.read_up(&baro));
    ASSERT_TRUE(baro.get_up(&baro));
}

TEST(baroBmp5xxTest, TestDetectUsesThePrimaryAddressAndReportsTheChip)
{
    setUp();
    uint8_t address = 0, chip = 0;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, &address, &chip));
    EXPECT_EQ(0x47, address);
    EXPECT_EQ(0x50, chip);
    EXPECT_TRUE(baro.combined_read);

    setUp();
    chipId = 0x51;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, NULL, &chip));
    EXPECT_EQ(0x51, chip);
}

TEST(baroBmp5xxTest, TestDetectFallsBackToTheSecondaryAddress)
{
    setUp();
    presentAddress = 0x46;                  // SDO strapped low
    uint8_t address = 0;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, &address, NULL));
    EXPECT_EQ(0x46, address);
}

TEST(baroBmp5xxTest, TestDetectRejectsOtherIdsAndFailedReadsAndRestoresAddress)
{
    uint8_t address = 0x55;
    setUp();
    chipId = 0x60;                          // a BMP390 answers on register 0x00, not this id
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address, NULL));
    EXPECT_EQ(0, address);

    setUp();
    idReadOk = false;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address, NULL));
    EXPECT_EQ(0, address);

    setUp();
    presentAddress = 0x10;                  // nothing at either BMP5xx address
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address, NULL));
    EXPECT_EQ(0, address);
}

TEST(baroBmp5xxTest, TestDetectKeepsAnExplicitAddress)
{
    setUp();
    presentAddress = 0x46;
    memset(&baro, 0, sizeof(baro));
    memset(&bus, 0, sizeof(bus));
    bus.busType = BUS_TYPE_I2C;
    baro.dev.bus = &bus;
    baro.dev.busType_u.i2c.address = 0x47;  // the user set the primary address but the chip is at 0x46
    EXPECT_FALSE(bmp5xxDetect(&config, &baro, NULL));
    EXPECT_EQ(0x47, baro.dev.busType_u.i2c.address);
}

TEST(baroBmp5xxTest, TestDetectConfiguresAValidOversamplingAndRate)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    EXPECT_EQ(1, resetWrites);
    EXPECT_EQ(0x2B, lastDspWrite);          // compensation on, IIR output for temperature and pressure
    EXPECT_EQ(0x24, lastIirWrite);          // IIR coefficient 15 for pressure and temperature
    EXPECT_EQ(0x7A, lastOsrWrite);          // osr_p (bits 5:3) 128x, osr_t (bits 2:0) 4x, pressure enabled
    // datasheet table 7: pressure 128x with temperature 4x allows at most 10 Hz (ODR code 0x17) in normal mode
    EXPECT_EQ(0x17, (lastOdrWrite >> 2) & 0x1F);
    EXPECT_EQ(0x01, lastOdrWrite & 0x03);   // normal mode
    EXPECT_EQ(65000u, baro.up_delay);       // at most one repeated result per 100 ms output period
}

TEST(baroBmp5xxTest, TestDetectFailsWhenAConfigurationWriteFails)
{
    const int registers[] = { REG_DSP_CONFIG, REG_DSP_IIR, REG_OSR_CONFIG, REG_ODR_CONFIG };
    for (unsigned i = 0; i < sizeof(registers) / sizeof(registers[0]); i++) {
        setUp();
        failWriteRegister = registers[i];
        uint8_t address = 0x55;
        EXPECT_FALSE(detectOn(BUS_TYPE_I2C, &address, NULL)) << "register " << registers[i];
        EXPECT_EQ(0, address);
    }
}

TEST(baroBmp5xxTest, TestDetectAcceptsAnUnacknowledgedResetCommand)
{
    // datasheet 7.36: over I2C the sensor sends no acknowledge for the reset command
    setUp();
    failWriteRegister = REG_CMD;
    EXPECT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    EXPECT_EQ(1, resetWrites);
    EXPECT_EQ(0x7A, lastOsrWrite);          // the configuration still follows
}

TEST(baroBmp5xxTest, TestNoSampleIsValidAfterDetect)
{
    setUp();
    bmp5xxSampleValid = true;
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    int32_t pressure = 5, temperature = 5;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);
    EXPECT_EQ(0, temperature);
}

TEST(baroBmp5xxTest, TestSampleGivesTheDatasheetValues)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    readSample();
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(101325, pressure);            // raw / 64
    EXPECT_EQ(2500, temperature);           // raw / 65536 degC
    EXPECT_EQ(11u, lastReadStartLength);
}

TEST(baroBmp5xxTest, TestNegativeTemperatureKeepsItsSign)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    sampleFrame = frostFrame;
    readSample();
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(-1000, temperature);
    EXPECT_EQ(85000, pressure);
}

TEST(baroBmp5xxTest, TestSpiReadsTheFrameWithoutADummyByteAtTheDatasheetClock)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_SPI, NULL, NULL));
    EXPECT_EQ(10000000u, requestedClock);
    readSample();
    EXPECT_EQ(11u, lastReadStartLength);
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(101325, pressure);
    EXPECT_EQ(2500, temperature);
}

TEST(baroBmp5xxTest, TestSpiIsActivatedBeforeTheIdReadAndAfterTheReset)
{
    // datasheet 4.1: the first SPI access is a read whose data is invalid
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_SPI, NULL, NULL));
    EXPECT_EQ(2, chipIdReadsAtReset);       // activation read and the id read
    EXPECT_EQ(3, chipIdReads);              // and one activation read after the reset

    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    EXPECT_EQ(1, chipIdReadsAtReset);       // I2C needs no activation read
    EXPECT_EQ(1, chipIdReads);
}

TEST(baroBmp5xxTest, TestReadStartInvalidatesPreviousSample)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    readSample();
    EXPECT_TRUE(bmp5xxSampleValid);
    EXPECT_TRUE(baro.read_up(&baro));
    EXPECT_FALSE(bmp5xxSampleValid);
}

TEST(baroBmp5xxTest, TestBusErrorKeepsSampleInvalid)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    ASSERT_TRUE(baro.read_up(&baro));
    busyError = true;
    EXPECT_TRUE(baro.get_up(&baro));
    EXPECT_FALSE(bmp5xxSampleValid);
}

TEST(baroBmp5xxTest, TestBusyBusReportsNotReady)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    busyResult = true;
    lastReadStartLength = 0;
    EXPECT_FALSE(baro.read_up(&baro));
    EXPECT_FALSE(baro.get_up(&baro));
    EXPECT_EQ(0u, lastReadStartLength);
}

TEST(baroBmp5xxTest, TestFailedReadStartReportsFailure)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    startOk = false;
    EXPECT_FALSE(baro.read_up(&baro));
    EXPECT_TRUE(baro.start_up(&baro));      // normal mode needs no start
}

TEST(baroBmp5xxTest, TestNoDataReadyPinStillEnablesTheStatusBit)
{
    // polling reads accept a sample only when INT_STATUS.drdy is set, so INT_SOURCE must enable it
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    EXPECT_EQ(0, extiConfigured);
    EXPECT_EQ(0, ioInitCount);              // the pin owner is not set either
    EXPECT_EQ(-1, lastIntConfigWrite);      // the pin output stays off
    EXPECT_EQ(0x01, lastIntSourceWrite);
}

TEST(baroBmp5xxTest, TestDataReadyPinEnablesThePulsedActiveHighInterrupt)
{
    setUp();
    config.eocTag = 5;
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    EXPECT_EQ(1, extiConfigured);
    EXPECT_TRUE(extiEnabled);
    EXPECT_EQ(0x0A, lastIntConfigWrite);    // datasheet INT_CONFIG: int_en (bit 3), int_pol high (bit 1), pulsed, push-pull
    EXPECT_EQ(0x01, lastIntSourceWrite);    // INT_SOURCE: data ready
}

TEST(baroBmp5xxTest, TestAbsentChipDoesNotClaimTheDataReadyPin)
{
    setUp();
    config.eocTag = 5;
    chipId = 0x00;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    EXPECT_EQ(0, extiConfigured);
    EXPECT_EQ(0, ioInitCount);              // the pin owner is not set either
}

TEST(baroBmp5xxTest, TestFailedInterruptSetupFailsDetectionAndDoesNotClaimThePin)
{
    setUp();
    config.eocTag = 5;
    failWriteRegister = 0x15;
    EXPECT_FALSE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    EXPECT_EQ(0, extiConfigured);
    EXPECT_EQ(0, ioInitCount);              // the pin owner is not set either
    EXPECT_FALSE(extiEnabled);
}

TEST(baroBmp5xxTest, TestAnOutputAlreadyReadIsNotTakenAgain)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    readSample();
    sampleFrame = repeatedFrame;
    readSample();
    int32_t pressure = 555, temperature = 777;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(0, pressure);                 // no new output: an invalid sample, not a repeated one
}

TEST(baroBmp5xxTest, TestOtherStatusBitsDoNotHideANewOutput)
{
    setUp();
    ASSERT_TRUE(detectOn(BUS_TYPE_I2C, NULL, NULL));
    readSample();
    int32_t baselinePressure = 0, baselineTemperature = 0;
    baro.calculate(&baselinePressure, &baselineTemperature);
    ASSERT_GT(baselinePressure, 0);

    sampleFrame = porFrame;
    readSample();
    int32_t pressure = 0, temperature = 0;
    baro.calculate(&pressure, &temperature);
    EXPECT_EQ(baselinePressure, pressure);
}
