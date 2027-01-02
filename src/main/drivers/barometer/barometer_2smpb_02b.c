/*
 * This file is part of EmuFlight. It is derived from Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 *
 * Copyright: INAVFLIGHT OU
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "build/build_config.h"
#include "common/utils.h"

#include "drivers/barometer/barometer.h"
#include "drivers/bus.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_busdev.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/time.h"

#include "barometer_2smpb_02b.h"

// 10 MHz max SPI frequency
#define BARO_2SMBP_MAX_SPI_CLK_HZ 10000000

#if defined(USE_BARO) && (defined(USE_BARO_2SMBP_02B) || defined(USE_BARO_SPI_2SMBP_02B))

#define BARO_2SMBP_I2C_ADDRESS 0x70

#define BARO_2SMBP_CHIP_ID 0x5C

#define REG_CHIP_ID 0xD1

#define REG_COE_PR11 0xA0
#define REG_COE_PR21 0xA3
#define REG_COE_PR31 0xA5
#define REG_COE_TEMP11 0xA7
#define REG_COE_TEMP21 0xA9
#define REG_COE_TEMP31 0xAB
#define REG_COE_PTAT11 0xAD
#define REG_COE_PTAT21 0xB1
#define REG_COE_PTAT31 0xB3

#define REG_IIR_CNT 0xF1
#define REG_CTRL_MEAS 0xF4
#define REG_PRESS_TXD2 0xF7

// 4x temperature averaging, 32x pressure averaging, forced mode
#define REG_CTRL_MEAS_VAL_TAVG4X_PAVG32X_FORCED ((0x03 << 5) | (0x06 << 2) | 0x01)

// IIR coefficient setting 8x
#define REG_IIR_CNT_VAL_8X 0x03

#define BARO_2SMBP_DATA_LENGTH 6

typedef struct {
    float aa;
    float ba;
    int32_t ca;
    float ap;
    float bp;
    int32_t cp;
    float at;
    float bt;
    float ct;
} calibrationCoefficients_t;

typedef struct {
    calibrationCoefficients_t   calib;
    float                       pressure;       // Pa
    float                       temperature;    // DegC
} baroState_t;

STATIC_UNIT_TESTED baroState_t baroState;
static DMA_DATA_ZERO_INIT uint8_t baroDataBuf[BARO_2SMBP_DATA_LENGTH];
// the sample is valid only after its read completed without a bus error and the compensation gave finite values
STATIC_UNIT_TESTED bool b2smpbSampleValid;

static bool readSignedRegister(const extDevice_t *dev, uint8_t reg, uint8_t nBytes, int32_t *value)
{
    uint8_t buf[3];
    uint32_t rawValue = 0;

    if (!busReadRegisterBuffer(dev, reg, &buf[0], nBytes)) {
        return false;
    }

    for (int i = 0; i < nBytes; i++) {
        rawValue += (uint32_t)buf[i] << (8 * (nBytes - i - 1));
    }

    // 2's complement
    if (rawValue & ((uint32_t)1 << (8 * nBytes - 1))) {
        *value = (int32_t)rawValue - ((int32_t)1 << (8 * nBytes));
    } else {
        *value = (int32_t)rawValue;
    }
    return true;
}

// the raw data is offset binary: subtract 2^23
static int32_t getSigned24bitValue(const uint8_t *pData)
{
    const uint32_t raw = (((uint32_t)pData[0] << 16) | ((uint32_t)pData[1] << 8) | (uint32_t)pData[2]) - ((uint32_t)1 << 23);

    return (int32_t)raw;
}

static bool deviceConfigure(const extDevice_t *dev)
{
    // A chip reset causes an I2C error (missing ACK) that stops interrupt based reads, so no reset is written.
    int32_t c[9];

    if (!readSignedRegister(dev, REG_COE_PTAT31, 2, &c[0]) ||
        !readSignedRegister(dev, REG_COE_PTAT21, 2, &c[1]) ||
        !readSignedRegister(dev, REG_COE_PTAT11, 3, &c[2]) ||
        !readSignedRegister(dev, REG_COE_PR31, 2, &c[3]) ||
        !readSignedRegister(dev, REG_COE_PR21, 2, &c[4]) ||
        !readSignedRegister(dev, REG_COE_PR11, 3, &c[5]) ||
        !readSignedRegister(dev, REG_COE_TEMP31, 2, &c[6]) ||
        !readSignedRegister(dev, REG_COE_TEMP21, 2, &c[7]) ||
        !readSignedRegister(dev, REG_COE_TEMP11, 2, &c[8])) {
        return false;
    }

    baroState.calib.aa = (4.2e-4f * c[0]) / 32767;
    baroState.calib.ba = (8.0e0f * c[1]) / 32767 - 1.6e2f;
    baroState.calib.ca = c[2];
    baroState.calib.ap = (3.0e-5f * c[3]) / 32767;
    baroState.calib.bp = (10.0f * c[4]) / 32767 + 3.0e1f;
    baroState.calib.cp = c[5];
    baroState.calib.at = (8.0e-11f * c[6]) / 32767;
    baroState.calib.bt = (1.6e-6f * c[7]) / 32767 - 6.6e-6f;
    baroState.calib.ct = (8.5e-3f * c[8]) / 32767 + 4.0e-2f;

    // Configure IIR filter
    return busWriteRegister(dev, REG_IIR_CNT, REG_IIR_CNT_VAL_8X);
}

#define DETECTION_MAX_RETRY_COUNT   5
static bool deviceDetect(const extDevice_t *dev)
{
    for (int retry = 0; retry < DETECTION_MAX_RETRY_COUNT; retry++) {
        uint8_t chipId;

        if (busReadRegisterBuffer(dev, REG_CHIP_ID, &chipId, 1) && chipId == BARO_2SMBP_CHIP_ID) {
            return true;
        }

        delay(50);
    }

    return false;
}

static void deviceInit(const extDevice_t *dev)
{
#ifdef USE_BARO_SPI_2SMBP_02B
    if (dev->bus->busType == BUS_TYPE_SPI) {
        IOHi(dev->busType_u.spi.csnPin); // Disable
        IOInit(dev->busType_u.spi.csnPin, OWNER_BARO_CS, 0);
        IOConfigGPIO(dev->busType_u.spi.csnPin, IOCFG_OUT_PP);
        spiSetClkDivisor(dev, spiCalculateDivider(BARO_2SMBP_MAX_SPI_CLK_HZ));
    }
#else
    UNUSED(dev);
#endif
}

static void busDeviceDeInit(const extDevice_t *dev)
{
#ifdef USE_BARO_SPI_2SMBP_02B
    if (dev->bus->busType == BUS_TYPE_SPI) {
        spiPreinitCsByIO(dev->busType_u.spi.csnPin);
    }
#else
    UNUSED(dev);
#endif
}

static bool b2smpbStartUP(baroDev_t *baro)
{
    // start a forced measurement
    return busWriteRegisterStart(&baro->dev, REG_CTRL_MEAS, REG_CTRL_MEAS_VAL_TAVG4X_PAVG32X_FORCED);
}

STATIC_UNIT_TESTED bool b2smpbReadUP(baroDev_t *baro)
{
    if (busBusy(&baro->dev, NULL)) {
        return false;
    }

    // Start reading temperature and pressure data
    const bool started = busReadRegisterBufferStart(&baro->dev, REG_PRESS_TXD2, baroDataBuf, BARO_2SMBP_DATA_LENGTH);
    if (started) {
        b2smpbSampleValid = false;
    }
    return started;
}

STATIC_UNIT_TESTED bool b2smpbGetUP(baroDev_t *baro)
{
    bool error = false;
    if (busBusy(&baro->dev, &error)) {
        return false;
    }

    if (error) {
        return true; // the sample stays invalid
    }

    // Calculate compensated temperature
    int32_t dtp = getSigned24bitValue(&baroDataBuf[3]);

    // A quadratic with no real solution or a zero leading coefficient gives no sample. The checks compare before the
    // square root: the build allows finite-only maths, so a test for NaN afterwards can be removed by the compiler.
    float tmp = baroState.calib.ba * baroState.calib.ba;
    float discriminant = tmp - 4 * baroState.calib.aa * (baroState.calib.ca - dtp);
    if (baroState.calib.aa == 0.0f || discriminant < 0.0f) {
        return true; // the sample stays invalid
    }
    const float tr = (-1 * baroState.calib.ba - sqrtf(discriminant)) / (2 * baroState.calib.aa);

    // Calculate raw pressure
    dtp = getSigned24bitValue(&baroDataBuf[0]);

    tmp = baroState.calib.bp * baroState.calib.bp;
    discriminant = tmp - 4 * baroState.calib.ap * (baroState.calib.cp - dtp);
    if (baroState.calib.ap == 0.0f || discriminant < 0.0f) {
        return true; // the sample stays invalid
    }
    const float pl = (sqrtf(discriminant) - baroState.calib.bp) / (2 * baroState.calib.ap);

    // Calculate temperature compensated pressure
    const float divisor = baroState.calib.at * tr * tr + baroState.calib.bt * tr + baroState.calib.ct + 1;
    if (divisor == 0.0f) {
        return true; // the sample stays invalid
    }
    const float pressure = pl / divisor;

    // A corrupted frame gives a temperature or pressure far outside the sensor range, and a float that does not fit
    // the integer result is undefined behaviour.
    if (!(pressure > B2SMPB_PRESSURE_MIN_PA && pressure < B2SMPB_PRESSURE_MAX_PA) ||
        !(tr > B2SMPB_TEMPERATURE_MIN_C * 256.0f && tr < B2SMPB_TEMPERATURE_MAX_C * 256.0f)) {
        return true; // the sample stays invalid
    }

    baroState.temperature = tr / 256;
    baroState.pressure = pressure;
    b2smpbSampleValid = true;
    return true;
}

static bool b2smpbDummy(baroDev_t *baro)
{
    UNUSED(baro);

    return true;
}

STATIC_UNIT_TESTED void deviceCalculate(int32_t *pressure, int32_t *temperature)
{
    if (!b2smpbSampleValid) {
        // a pressure of 0 marks an invalid sample
        if (pressure) {
            *pressure = 0;
        }
        if (temperature) {
            *temperature = 0;
        }
        return;
    }

    if (pressure) {
        *pressure = baroState.pressure;
    }

    if (temperature) {
        *temperature = (baroState.temperature * 100);   // to centidegrees
    }
}

bool baro2SMPB02BDetect(baroDev_t *baro)
{
    extDevice_t *dev = &baro->dev;
    bool defaultAddressApplied = false;

    deviceInit(dev);

    if ((dev->bus->busType == BUS_TYPE_I2C) && (dev->busType_u.i2c.address == 0)) {
        dev->busType_u.i2c.address = BARO_2SMBP_I2C_ADDRESS;
        defaultAddressApplied = true;
    }

    b2smpbSampleValid = false;

    if (!deviceDetect(dev) || !deviceConfigure(dev)) {
        busDeviceDeInit(dev);
        if (defaultAddressApplied) {
            dev->busType_u.i2c.address = 0;
        }
        return false;
    }

    // temperature is part of the pressure frame
    baro->combined_read = true;
    baro->up_delay = 40000; // measurement takes 33.7 ms typical with 4x / 32x averaging; the rest is margin
    baro->start_up = b2smpbStartUP;
    baro->read_up = b2smpbReadUP;
    baro->get_up = b2smpbGetUP;

    // these are dummies
    baro->ut_delay = 0;
    baro->start_ut = b2smpbDummy;
    baro->read_ut = b2smpbDummy;
    baro->get_ut = b2smpbDummy;

    baro->calculate = deviceCalculate;

    return true;
}

#endif
