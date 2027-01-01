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
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"

#include "platform.h"

#include "common/maths.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "drivers/bus.h"
#include "drivers/bus_i2c_busdev.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"

#include "drivers/barometer/barometer.h"
#include "drivers/barometer/barometer_bmp085.h"
#include "drivers/barometer/barometer_bmp388.h"
#include "drivers/barometer/barometer_2smpb_02b.h"
#include "drivers/barometer/barometer_lps22df.h"
#include "drivers/barometer/barometer_bmp5xx.h"
#include "drivers/barometer/barometer_bmp280.h"
#include "drivers/barometer/barometer_dps310.h"
#include "drivers/barometer/barometer_qmp6988.h"
#include "drivers/barometer/barometer_virtual.h"
#include "drivers/barometer/barometer_ms5611.h"
#include "drivers/barometer/barometer_lps.h"

#include "fc/runtime_config.h"

#include "scheduler/scheduler.h"

#include "sensors/barometer.h"
#include "sensors/sensors.h"

#ifdef USE_HARDWARE_REVISION_DETECTION
#include "hardware_revision.h"
#endif

baro_t baro;                        // barometer access functions

#ifndef BARO_EOC_PIN
#define BARO_EOC_PIN NONE
#endif

PG_REGISTER_WITH_RESET_FN(barometerConfig_t, barometerConfig, PG_BAROMETER_CONFIG, 1);

void pgResetFn_barometerConfig(barometerConfig_t *barometerConfig) {
    barometerConfig->baro_sample_count = 21;
    barometerConfig->baro_noise_lpf = 600;
    barometerConfig->baro_cf_vel = 985;
    barometerConfig->baro_cf_alt = 965;
    barometerConfig->baro_eoc_tag = IO_TAG(BARO_EOC_PIN);
    barometerConfig->baro_hardware = BARO_DEFAULT;
    // For backward compatibility; ceate a valid default value for bus parameters
    //
    // 1. If DEFAULT_BARO_xxx is defined, use it.
    // 2. Determine default based on USE_BARO_xxx
    //   a. Precedence is in the order of popularity; BMP280, MS5611 then BMP085, then
    //   b. If SPI variant is specified, it is likely onboard, so take it.
#if !(defined(DEFAULT_BARO_SPI_BMP280) || defined(DEFAULT_BARO_BMP280) || defined(DEFAULT_BARO_SPI_MS5611) || defined(DEFAULT_BARO_MS5611) || defined(DEFAULT_BARO_BMP085) || defined(DEFAULT_BARO_SPI_LPS) || defined(DEFAULT_BARO_SPI_QMP6988) || defined(DEFAULT_BARO_QMP6988) || defined(DEFAULT_BARO_SPI_DPS310) || defined(DEFAULT_BARO_DPS310) || defined(DEFAULT_BARO_SPI_BMP388) || defined(DEFAULT_BARO_BMP388) || defined(DEFAULT_BARO_SPI_2SMBP_02B) || defined(DEFAULT_BARO_2SMBP_02B) || defined(DEFAULT_BARO_SPI_LPS22DF) || defined(DEFAULT_BARO_LPS22DF) || defined(DEFAULT_BARO_SPI_BMP5XX) || defined(DEFAULT_BARO_BMP5XX))
#if defined(USE_BARO_BMP280) || defined(USE_BARO_SPI_BMP280)
#if defined(USE_BARO_SPI_BMP280)
#define DEFAULT_BARO_SPI_BMP280
#else
#define DEFAULT_BARO_BMP280
#endif
#elif defined(USE_BARO_MS5611) || defined(USE_BARO_SPI_MS5611)
#if defined(USE_BARO_SPI_MS5611)
#define DEFAULT_BARO_SPI_MS5611
#else
#define DEFAULT_BARO_MS5611
#endif
#elif defined(USE_BARO_QMP6988) || defined(USE_BARO_SPI_QMP6988)
#if defined(USE_BARO_SPI_QMP6988)
#define DEFAULT_BARO_SPI_QMP6988
#else
#define DEFAULT_BARO_QMP6988
#endif
#elif defined(USE_BARO_DPS310) || defined(USE_BARO_SPI_DPS310)
#if defined(USE_BARO_SPI_DPS310)
#define DEFAULT_BARO_SPI_DPS310
#else
#define DEFAULT_BARO_DPS310
#endif
#elif defined(USE_BARO_BMP388) || defined(USE_BARO_SPI_BMP388)
#if defined(USE_BARO_SPI_BMP388)
#define DEFAULT_BARO_SPI_BMP388
#else
#define DEFAULT_BARO_BMP388
#endif
#elif defined(USE_BARO_2SMBP_02B) || defined(USE_BARO_SPI_2SMBP_02B)
#if defined(USE_BARO_SPI_2SMBP_02B)
#define DEFAULT_BARO_SPI_2SMBP_02B
#else
#define DEFAULT_BARO_2SMBP_02B
#endif
#elif defined(USE_BARO_LPS22DF) || defined(USE_BARO_SPI_LPS22DF)
#if defined(USE_BARO_SPI_LPS22DF)
#define DEFAULT_BARO_SPI_LPS22DF
#else
#define DEFAULT_BARO_LPS22DF
#endif
#elif defined(USE_BARO_BMP580) || defined(USE_BARO_SPI_BMP580) || defined(USE_BARO_BMP581) || defined(USE_BARO_SPI_BMP581)
#if defined(USE_BARO_SPI_BMP580) || defined(USE_BARO_SPI_BMP581)
#define DEFAULT_BARO_SPI_BMP5XX
#else
#define DEFAULT_BARO_BMP5XX
#endif
#elif defined(USE_BARO_SPI_LPS)
#define DEFAULT_BARO_SPI_LPS
#elif defined(DEFAULT_BARO_BMP085)
#define DEFAULT_BARO_BMP085
#endif
#endif
#if defined(DEFAULT_BARO_SPI_BMP280)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(BMP280_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(BMP280_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_SPI_MS5611)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(MS5611_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(MS5611_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_SPI_QMP6988)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(QMP6988_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(QMP6988_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_SPI_DPS310)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(DPS310_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(DPS310_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_SPI_BMP388)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(BMP388_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(BMP388_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_SPI_2SMBP_02B)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(BARO_2SMPB_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(BARO_2SMPB_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_SPI_LPS22DF)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(LPS22DF_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(LPS22DF_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_SPI_BMP5XX)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(BMP5XX_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(BMP5XX_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_SPI_LPS)
    barometerConfig->baro_bustype = BUS_TYPE_SPI;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(spiDeviceByInstance(LPS_SPI_INSTANCE));
    barometerConfig->baro_spi_csn = IO_TAG(LPS_CS_PIN);
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
#elif defined(DEFAULT_BARO_MS5611) || defined(DEFAULT_BARO_BMP280) || defined(DEFAULT_BARO_BMP085)||defined(DEFAULT_BARO_QMP6988) || defined(DEFAULT_BARO_DPS310) || defined(DEFAULT_BARO_BMP388) || defined(DEFAULT_BARO_2SMBP_02B) || defined(DEFAULT_BARO_LPS22DF) || defined(DEFAULT_BARO_BMP5XX)
    // All I2C devices shares a default config with address = 0 (per device default)
    barometerConfig->baro_bustype = BUS_TYPE_I2C;
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(BARO_I2C_INSTANCE);
    barometerConfig->baro_i2c_address = 0;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(SPIINVALID);
    barometerConfig->baro_spi_csn = IO_TAG_NONE;
#else
#ifndef USE_VIRTUAL_BARO
    // a target with the virtual sensor keeps AUTO, which reaches it; an explicit NONE disables it
    barometerConfig->baro_hardware = BARO_NONE;
#endif
    barometerConfig->baro_bustype = BUS_TYPE_NONE;
    barometerConfig->baro_i2c_device = I2C_DEV_TO_CFG(I2CINVALID);
    barometerConfig->baro_i2c_address = 0;
    barometerConfig->baro_spi_device = SPI_DEV_TO_CFG(SPIINVALID);
    barometerConfig->baro_spi_csn = IO_TAG_NONE;
#endif
}

#ifdef USE_BARO

static uint16_t calibratingB = 0;      // baro calibration = get new ground pressure value
static int32_t baroPressure = 0;
static int32_t baroTemperature = 0;

static int32_t baroGroundAltitude = 0;
static int32_t baroGroundPressure = 8 * 101325;
static uint32_t baroPressureSum = 0;

bool baroDetect(baroDev_t *dev, baroSensor_e baroHardwareToUse) {
    // Detect what pressure sensors are available. baro->update() is set to sensor-specific update function
    baroSensor_e baroHardware = baroHardwareToUse;
#if !defined(USE_BARO_BMP085) && !defined(USE_BARO_MS5611) && !defined(USE_BARO_SPI_MS5611) && !defined(USE_BARO_BMP280) && !defined(USE_BARO_SPI_BMP280)&& !defined(USE_BARO_QMP6988) && !defined(USE_BARO_SPI_QMP6988) && !defined(USE_BARO_DPS310) && !defined(USE_BARO_SPI_DPS310) && !defined(USE_BARO_BMP388) && !defined(USE_BARO_SPI_BMP388) && !defined(USE_BARO_2SMBP_02B) && !defined(USE_BARO_SPI_2SMBP_02B) && !defined(USE_BARO_LPS22DF) && !defined(USE_BARO_SPI_LPS22DF) && !defined(USE_BARO_BMP580) && !defined(USE_BARO_SPI_BMP580) && !defined(USE_BARO_BMP581) && !defined(USE_BARO_SPI_BMP581) && !defined(USE_VIRTUAL_BARO)
    UNUSED(dev);
#endif
#ifndef USE_VIRTUAL_BARO
    switch (barometerConfig()->baro_bustype) {
    case BUS_TYPE_I2C:
#ifdef USE_I2C
        if (!i2cBusSetInstance(&dev->dev, barometerConfig()->baro_i2c_device)) {
            return false;
        }
        dev->dev.busType_u.i2c.address = barometerConfig()->baro_i2c_address;
#endif
        break;
    case BUS_TYPE_SPI:
#ifdef USE_SPI
        if (!spiSetBusInstance(&dev->dev, barometerConfig()->baro_spi_device)) {
            return false;
        }
        dev->dev.busType_u.spi.csnPin = IOGetByTag(barometerConfig()->baro_spi_csn);
#endif
        break;
    default:
        return false;
    }
#endif // USE_VIRTUAL_BARO
    switch (baroHardware) {
    case BARO_DEFAULT:
        FALLTHROUGH;
    case BARO_BMP085:
#ifdef USE_BARO_BMP085
    {
        const bmp085Config_t *bmp085Config = NULL;
#if defined(BARO_XCLR_GPIO) && defined(BARO_EOC_GPIO)
        static const bmp085Config_t defaultBMP085Config = {
            .xclrIO = IO_TAG(BARO_XCLR_PIN),
            .eocIO = IO_TAG(BARO_EOC_PIN),
        };
        bmp085Config = &defaultBMP085Config;
#endif
        if (bmp085Detect(bmp085Config, dev)) {
            baroHardware = BARO_BMP085;
            break;
        }
    }
#endif
    FALLTHROUGH;
    case BARO_MS5611:
#if defined(USE_BARO_MS5611) || defined(USE_BARO_SPI_MS5611)
        if (ms5611Detect(dev)) {
            baroHardware = BARO_MS5611;
            break;
        }
#endif
        FALLTHROUGH;
    case BARO_LPS:
#if defined(USE_BARO_SPI_LPS)
        if (lpsDetect(dev)) {
            baroHardware = BARO_LPS;
            break;
        }
#endif
        FALLTHROUGH;
    case BARO_BMP280:
#if defined(USE_BARO_BMP280) || defined(USE_BARO_SPI_BMP280)
        if (bmp280Detect(dev)) {
            baroHardware = BARO_BMP280;
            break;
        }
#endif
        FALLTHROUGH;
    case BARO_QMP6988:
#if defined(USE_BARO_QMP6988) || defined(USE_BARO_SPI_QMP6988)
        if (qmp6988Detect(dev)) {
            baroHardware = BARO_QMP6988;
            break;
        }
#endif
        FALLTHROUGH;
    case BARO_DPS310:
#if defined(USE_BARO_DPS310) || defined(USE_BARO_SPI_DPS310)
        if (baroDPS310Detect(dev)) {
            baroHardware = BARO_DPS310;
            break;
        }
#endif
        FALLTHROUGH;
    case BARO_BMP388:
#if defined(USE_BARO_BMP388) || defined(USE_BARO_SPI_BMP388)
        {
            const bmp388Config_t bmp388Config = { .eocTag = barometerConfig()->baro_eoc_tag };
            if (bmp388Detect(&bmp388Config, dev)) {
                baroHardware = BARO_BMP388;
                break;
            }
        }
#endif
        FALLTHROUGH;
    case BARO_2SMPB_02B:
#if defined(USE_BARO_2SMBP_02B) || defined(USE_BARO_SPI_2SMBP_02B)
        if (baro2SMPB02BDetect(dev)) {
            baroHardware = BARO_2SMPB_02B;
            break;
        }
#endif
        FALLTHROUGH;
    case BARO_LPS22DF:
#if defined(USE_BARO_LPS22DF) || defined(USE_BARO_SPI_LPS22DF)
        if (lps22dfDetect(dev)) {
            baroHardware = BARO_LPS22DF;
            break;
        }
#endif
        FALLTHROUGH;
    case BARO_BMP580:
    case BARO_BMP581:
#if defined(USE_BARO_BMP580) || defined(USE_BARO_SPI_BMP580) || defined(USE_BARO_BMP581) || defined(USE_BARO_SPI_BMP581)
        {
            uint8_t detectedChip = 0;
            const bmp5xxConfig_t bmp5xxConfig = { .eocTag = barometerConfig()->baro_eoc_tag };
            if (bmp5xxDetect(&bmp5xxConfig, dev, &detectedChip)) {
                // BMP580 = 0x50, BMP581 = 0x51
                baroHardware = (detectedChip == 0x51) ? BARO_BMP581 : BARO_BMP580;
                break;
            }
        }
#endif
        FALLTHROUGH;
    case BARO_VIRTUAL:
#ifdef USE_VIRTUAL_BARO
        if (virtualBaroDetect(dev)) {
            baroHardware = BARO_VIRTUAL;
            break;
        }
#endif
        FALLTHROUGH;
    case BARO_NONE:
        baroHardware = BARO_NONE;
        break;
    }
    if (baroHardware == BARO_NONE) {
        return false;
    }
    detectedSensors[SENSOR_INDEX_BARO] = baroHardware;
    sensorsSet(SENSOR_BARO);
    return true;
}

bool isBaroCalibrationComplete(void) {
    return calibratingB == 0;
}

void baroSetCalibrationCycles(uint16_t calibrationCyclesRequired) {
    calibratingB = calibrationCyclesRequired;
}

static bool baroReady = false;
static bool baroSampleAccepted = false;

#define PRESSURE_SAMPLES_MEDIAN 3

static int32_t applyBarometerMedianFilter(int32_t newPressureReading) {
    static int32_t barometerFilterSamples[PRESSURE_SAMPLES_MEDIAN];
    static int currentFilterSampleIndex = 0;
    static bool medianFilterReady = false;
    int nextSampleIndex;
    nextSampleIndex = (currentFilterSampleIndex + 1);
    if (nextSampleIndex == PRESSURE_SAMPLES_MEDIAN) {
        nextSampleIndex = 0;
        medianFilterReady = true;
    }
    barometerFilterSamples[currentFilterSampleIndex] = newPressureReading;
    currentFilterSampleIndex = nextSampleIndex;
    if (medianFilterReady)
        return quickMedianFilter3(barometerFilterSamples);
    else
        return newPressureReading;
}

static uint32_t recalculateBarometerTotal(uint32_t pressureTotal, int32_t newPressureReading) {
    static int32_t barometerSamples[BARO_SAMPLE_COUNT_MAX + 1];
    static int currentSampleIndex = 0;
    int nextSampleIndex;
    // store current pressure in barometerSamples
    if (currentSampleIndex >= barometerConfig()->baro_sample_count) {
        nextSampleIndex = 0;
        baroReady = true;
    } else {
	    nextSampleIndex = (currentSampleIndex + 1);
    }
    barometerSamples[currentSampleIndex] = applyBarometerMedianFilter(newPressureReading);
    // recalculate pressure total
    pressureTotal += barometerSamples[currentSampleIndex];
    pressureTotal -= barometerSamples[nextSampleIndex];
    currentSampleIndex = nextSampleIndex;
    return pressureTotal;
}

typedef enum {
    BARO_STATE_PRESSURE_START = 0,
    BARO_STATE_PRESSURE_READ,
    BARO_STATE_PRESSURE_SAMPLE,
    BARO_STATE_TEMPERATURE_START,
    BARO_STATE_TEMPERATURE_READ,
    BARO_STATE_TEMPERATURE_SAMPLE
} barometerState_e;


bool isBaroReady(void) {
    return baroReady;
}

uint32_t baroUpdate(void) {
    static barometerState_e state = BARO_STATE_PRESSURE_START;
    uint32_t sleepTime = 1000; // Wait 1ms between states
    if (busBusy(&baro.dev.dev, NULL)) {
        // If the bus is busy, simply return to have another go later
        schedulerIgnoreTaskStateTime();
        return sleepTime;
    }
    // The bus calls are synchronous: a false result is a failed or refused transfer (an I2C
    // fault has already blocked until its timeout), so its time stays in the task statistics.
    // Retry once per conversion period, never at the 1 ms state pace.
    const uint32_t failSleepTime = MAX(sleepTime, (uint32_t)baro.dev.up_delay);
    switch (state) {
    default:
    case BARO_STATE_TEMPERATURE_START:
        if (baro.dev.start_ut(&baro.dev)) {
            state = BARO_STATE_TEMPERATURE_READ;
            sleepTime = baro.dev.ut_delay;
        } else {
            // the conversion did not start: a later read would return the old result
            baroSampleAccepted = false; // stale sum must not feed calibration
            sleepTime = failSleepTime;
        }
        break;
    case BARO_STATE_TEMPERATURE_READ:
        if (baro.dev.read_ut(&baro.dev)) {
            state = BARO_STATE_TEMPERATURE_SAMPLE;
        } else {
            // No action was taken as the read has not completed
            baroSampleAccepted = false; // stale sum must not feed calibration
            sleepTime = failSleepTime;
        }
        break;
    case BARO_STATE_TEMPERATURE_SAMPLE:
        if (baro.dev.get_ut(&baro.dev)) {
            state = BARO_STATE_PRESSURE_START;
        } else {
            // No action was taken as the read has not completed
            baroSampleAccepted = false; // stale sum must not feed calibration
            sleepTime = failSleepTime;
        }
        break;
    case BARO_STATE_PRESSURE_START:
        if (baro.dev.start_up(&baro.dev)) {
            state = BARO_STATE_PRESSURE_READ;
            sleepTime = baro.dev.up_delay;
        } else {
            // the conversion did not start: a later read would return the old result
            baroSampleAccepted = false; // stale sum must not feed calibration
            sleepTime = failSleepTime;
        }
        break;
    case BARO_STATE_PRESSURE_READ:
        if (baro.dev.read_up(&baro.dev)) {
            state = BARO_STATE_PRESSURE_SAMPLE;
        } else {
            // No action was taken as the read has not completed
            baroSampleAccepted = false; // stale sum must not feed calibration
            sleepTime = failSleepTime;
        }
        break;
    case BARO_STATE_PRESSURE_SAMPLE:
        if (!baro.dev.get_up(&baro.dev)) {
            // No action was taken as the read has not completed
            baroSampleAccepted = false; // stale sum must not feed calibration
            sleepTime = failSleepTime;
            break;
        }
        baro.dev.calculate(&baroPressure, &baroTemperature);
        // a pressure of 0 marks an invalid sample: keep the last valid values
        baroSampleAccepted = baroPressure > 0;
        if (baroSampleAccepted) {
            baro.baroPressure = baroPressure;
            baro.baroTemperature = baroTemperature;
            baroPressureSum = recalculateBarometerTotal(baroPressureSum, baroPressure);
        }
        if (baro.dev.combined_read) {
            state = BARO_STATE_PRESSURE_START;
        } else {
            state = BARO_STATE_TEMPERATURE_START;
        }
        break;
    }
    return sleepTime;
}

int32_t baroCalculateAltitude(void) {
    int32_t BaroAlt_tmp;
    // calculates height from ground via baro readings
    // see: https://github.com/diydrones/ardupilot/blob/master/libraries/AP_Baro/AP_Baro.cpp#L140
    if (isBaroCalibrationComplete()) {
        BaroAlt_tmp = lrintf((1.0f - pow_approx((float)(baroPressureSum / barometerConfig()->baro_sample_count) / 101325.0f, 0.190295f)) * 4433000.0f); // in cm
        BaroAlt_tmp -= baroGroundAltitude;
        baro.BaroAlt = lrintf((float)baro.BaroAlt * CONVERT_PARAMETER_TO_FLOAT(barometerConfig()->baro_noise_lpf) + (float)BaroAlt_tmp * (1.0f - CONVERT_PARAMETER_TO_FLOAT(barometerConfig()->baro_noise_lpf))); // additional LPF to reduce baro noise
    } else {
        baro.BaroAlt = 0;
    }
    return baro.BaroAlt;
}

void performBaroCalibrationCycle(void) {
    static int32_t savedGroundPressure = 0;
    // calibrate only from accepted samples and a full history
    if (!baroReady || !baroSampleAccepted) {
        return;
    }
    baroGroundPressure -= baroGroundPressure / 8;
    baroGroundPressure += baroPressureSum / barometerConfig()->baro_sample_count;
    baroGroundAltitude = (1.0f - pow_approx((baroGroundPressure / 8) / 101325.0f, 0.190295f)) * 4433000.0f;
    if (baroGroundPressure == savedGroundPressure)
        calibratingB = 0;
    else {
        calibratingB--;
        savedGroundPressure = baroGroundPressure;
    }

#pragma GCC diagnostic pop
}

#endif /* BARO */
