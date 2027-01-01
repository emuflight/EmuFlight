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
 * BMP388 Driver author: Dominic Clifton
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "build/build_config.h"

#include "drivers/barometer/barometer.h"
#include "drivers/bus.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_i2c_busdev.h"
#include "drivers/bus_spi.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/time.h"

#include "barometer_bmp388.h"

// 10 MHz max SPI frequency
#define BMP388_MAX_SPI_CLK_HZ 10000000

#if defined(USE_BARO) && (defined(USE_BARO_BMP388) || defined(USE_BARO_SPI_BMP388))

#define BMP388_I2C_ADDR                                 (0x76) // same as BMP280/BMP180
#define BMP388_CHIP_ID_BMP3                             (0x50)
#define BMP388_CHIP_ID_BMP390                           (0x60)

#define BMP388_PWR_CTRL_REG                             (0x1B)
#define BMP388_OSR_REG                                  (0x1C)
#define BMP388_DATA_0_REG                               (0x04)
#define BMP388_CHIP_ID_REG                              (0x00)
#define BMP388_INT_CTRL_REG                             (0x19)

// INT_CTRL: data-ready interrupt, active high, push-pull, pulsed (not latched)
#define BMP388_INT_LEVEL_BIT                            1
#define BMP388_INT_DRDY_EN_BIT                          6
#define BMP388_INT_CTRL_DRDY                            ((1 << BMP388_INT_DRDY_EN_BIT) | (1 << BMP388_INT_LEVEL_BIT))

#define BMP388_DATA_FRAME_SIZE                          (6)  // 3 bytes pressure, 3 bytes temperature, LSB first

// from datasheet 3.3
#define BMP388_MODE_FORCED                              (0x01)

#define BMP388_TRIMMING_NVM_PAR_T1_LSB_REG              (0x31) // datasheet 3.11.1 "Memory map trimming coefficients"
#define BMP388_TRIMMING_NVM_PAR_P11_REG                 (0x45)
#define BMP388_TRIMMING_DATA_LENGTH                     ((BMP388_TRIMMING_NVM_PAR_P11_REG - BMP388_TRIMMING_NVM_PAR_T1_LSB_REG) + 1) // +1 for inclusive

#define BMP388_OVERSAMP_1X               (0x00)
#define BMP388_OVERSAMP_8X               (0x03)

// OSR register
#define BMP388_OSR_P_BIT                    0 // to 2
#define BMP388_OSR4_T_BIT                   3 // to 5
#define BMP388_OSR_P_MASK                   (0x07)  // -----111
#define BMP388_OSR4_T_MASK                  (0x38)  // --111---

// configure pressure and temperature oversampling, forced sampling mode
#define BMP388_PRESSURE_OSR              (BMP388_OVERSAMP_8X)
#define BMP388_TEMPERATURE_OSR           (BMP388_OVERSAMP_1X)

// see datasheet 3.11.1 Memory Map Trimming Coefficients
typedef struct bmp388_calib_param_s {
    uint16_t T1;
    uint16_t T2;
    int8_t T3;
    int16_t P1;
    int16_t P2;
    int8_t P3;
    int8_t P4;
    uint16_t P5;
    uint16_t P6;
    int8_t P7;
    int8_t P8;
    int16_t P9;
    int8_t P10;
    int8_t P11;
} __attribute__((packed)) bmp388_calib_param_t; // packed as we read directly from the device into this structure.

STATIC_ASSERT(sizeof(bmp388_calib_param_t) == BMP388_TRIMMING_DATA_LENGTH, bmp388_calibration_structure_incorrectly_packed);

static uint8_t bmp388_chip_id = 0;
STATIC_UNIT_TESTED bmp388_calib_param_t bmp388_cal;
// uncompensated pressure and temperature
STATIC_UNIT_TESTED uint32_t bmp388_up = 0;
STATIC_UNIT_TESTED uint32_t bmp388_ut = 0;

// room for the dummy byte that an SPI read returns first
static DMA_DATA_ZERO_INIT uint8_t sensor_data_buffer[BMP388_DATA_FRAME_SIZE + 1];
static uint8_t *sensor_data = sensor_data_buffer;
// the sample is valid only after its read completed without a bus error
STATIC_UNIT_TESTED bool bmp388SampleValid;

STATIC_UNIT_TESTED int64_t t_lin = 0;

static bool bmp388_start_ut(baroDev_t *baro);
static bool bmp388_read_ut(baroDev_t *baro);
static bool bmp388_get_ut(baroDev_t *baro);
static bool bmp388_start_up(baroDev_t *baro);
STATIC_UNIT_TESTED bool bmp388_read_up(baroDev_t *baro);
STATIC_UNIT_TESTED bool bmp388_get_up(baroDev_t *baro);

STATIC_UNIT_TESTED void bmp388_calculate(int32_t *pressure, int32_t *temperature);

static bool bmp388ReadRegisterBuffer(const extDevice_t *dev, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (dev->bus->busType == BUS_TYPE_SPI) {
        // a dummy byte is returned first on a BMP3xx SPI read
        uint8_t buf[BMP388_TRIMMING_DATA_LENGTH + 1];
        if (length > BMP388_TRIMMING_DATA_LENGTH) {
            return false;
        }
        const bool ret = busReadRegisterBuffer(dev, reg, buf, length + 1);
        if (ret) {
            memcpy(data, buf + 1, length);
        }
        return ret;
    } else {
        return busReadRegisterBuffer(dev, reg, data, length);
    }
}

static void bmp388BusInit(const extDevice_t *dev)
{
#ifdef USE_BARO_SPI_BMP388
    if (dev->bus->busType == BUS_TYPE_SPI) {
        IOHi(dev->busType_u.spi.csnPin); // Disable
        IOInit(dev->busType_u.spi.csnPin, OWNER_BARO_CS, 0);
        IOConfigGPIO(dev->busType_u.spi.csnPin, IOCFG_OUT_PP);
        spiSetClkDivisor(dev, spiCalculateDivider(BMP388_MAX_SPI_CLK_HZ));
    }
#else
    UNUSED(dev);
#endif
}

static void bmp388BusDeinit(const extDevice_t *dev)
{
#ifdef USE_BARO_SPI_BMP388
    if (dev->bus->busType == BUS_TYPE_SPI) {
        spiPreinitCsByIO(dev->busType_u.spi.csnPin);
    }
#else
    UNUSED(dev);
#endif
}

static bool bmp388BeginForcedMeasurement(const extDevice_t *dev)
{
    // enable pressure measurement, temperature measurement, set power mode and start sampling
    const uint8_t mode = BMP388_MODE_FORCED << 4 | 1 << 1 | 1 << 0;
    return busWriteRegisterStart(dev, BMP388_PWR_CTRL_REG, mode);
}

#ifdef USE_EXTI
static extiCallbackRec_t bmp388_extiCallbackRec;

static void bmp388_extiHandler(extiCallbackRec_t *cb)
{
    // pulsed interrupt: it clears itself, and a bus transfer is not allowed in interrupt context
    UNUSED(cb);
}
#endif

static bool bmp388EnableDataReadyInterrupt(const bmp388Config_t *config, const extDevice_t *dev)
{
#ifdef USE_EXTI
    const IO_t eocIO = config ? IOGetByTag(config->eocTag) : IO_NONE;
    if (eocIO) {
        if (!busWriteRegister(dev, BMP388_INT_CTRL_REG, BMP388_INT_CTRL_DRDY)) {
            return false;
        }
        IOInit(eocIO, OWNER_BARO_EXTI, 0);
        IOConfigGPIO(eocIO, IOCFG_IN_FLOATING);
        EXTIHandlerInit(&bmp388_extiCallbackRec, bmp388_extiHandler);
        EXTIConfig(eocIO, &bmp388_extiCallbackRec, NVIC_PRIO_BARO_EXTI, IOCFG_IN_FLOATING, EXTI_TRIGGER_RISING);
        EXTIEnable(eocIO, true);
    }
#else
    UNUSED(config);
    UNUSED(dev);
#endif
    return true;
}

bool bmp388Detect(const bmp388Config_t *config, baroDev_t *baro)
{
    delay(20);

    extDevice_t *dev = &baro->dev;
    bool defaultAddressApplied = false;

    bmp388BusInit(dev);

    if ((dev->bus->busType == BUS_TYPE_I2C) && (dev->busType_u.i2c.address == 0)) {
        // Default address for BMP388
        dev->busType_u.i2c.address = BMP388_I2C_ADDR;
        defaultAddressApplied = true;
    }
    // the dummy byte of an SPI read is skipped in the frame
    sensor_data = (dev->bus->busType == BUS_TYPE_SPI) ? sensor_data_buffer + 1 : sensor_data_buffer;
    bmp388SampleValid = false;

    const bool idRead = bmp388ReadRegisterBuffer(dev, BMP388_CHIP_ID_REG, &bmp388_chip_id, 1);

    if (!idRead || (bmp388_chip_id != BMP388_CHIP_ID_BMP3 && bmp388_chip_id != BMP388_CHIP_ID_BMP390)) {
        bmp388BusDeinit(dev);
        if (defaultAddressApplied) {
            dev->busType_u.i2c.address = 0;
        }
        return false;
    }

    // read calibration
    if (!bmp388ReadRegisterBuffer(dev, BMP388_TRIMMING_NVM_PAR_T1_LSB_REG, (uint8_t *)&bmp388_cal, sizeof(bmp388_calib_param_t))) {
        bmp388BusDeinit(dev);
        if (defaultAddressApplied) {
            dev->busType_u.i2c.address = 0;
        }
        return false;
    }

    // set oversampling
    if (!busWriteRegister(dev, BMP388_OSR_REG,
        ((BMP388_PRESSURE_OSR << BMP388_OSR_P_BIT) & BMP388_OSR_P_MASK) |
        ((BMP388_TEMPERATURE_OSR << BMP388_OSR4_T_BIT) & BMP388_OSR4_T_MASK))) {
        bmp388BusDeinit(dev);
        if (defaultAddressApplied) {
            dev->busType_u.i2c.address = 0;
        }
        return false;
    }

    // the pin is claimed only after every step that can fail
    if (!bmp388EnableDataReadyInterrupt(config, dev)) {
        bmp388BusDeinit(dev);
        if (defaultAddressApplied) {
            dev->busType_u.i2c.address = 0;
        }
        return false;
    }

    bmp388BeginForcedMeasurement(dev);

    // these are dummy as temperature is measured as part of pressure
    baro->combined_read = true;
    baro->ut_delay = 0;
    baro->start_ut = bmp388_start_ut;
    baro->get_ut = bmp388_get_ut;
    baro->read_ut = bmp388_read_ut;
    // only _up part is executed, and gets both temperature and pressure
    baro->start_up = bmp388_start_up;
    baro->get_up = bmp388_get_up;
    baro->read_up = bmp388_read_up;

    // See datasheet 3.9.2 "Measurement rate in forced mode and normal mode"
    baro->up_delay = 234 +
        (392 + (powf(2, BMP388_PRESSURE_OSR + 1) * 2000)) +
        (313 + (powf(2, BMP388_TEMPERATURE_OSR + 1) * 2000));

    baro->calculate = bmp388_calculate;

    return true;
}

static bool bmp388_start_ut(baroDev_t *baro)
{
    UNUSED(baro);
    // dummy
    return true;
}

static bool bmp388_read_ut(baroDev_t *baro)
{
    UNUSED(baro);
    // dummy
    return true;
}

static bool bmp388_get_ut(baroDev_t *baro)
{
    UNUSED(baro);
    // dummy
    return true;
}

static bool bmp388_start_up(baroDev_t *baro)
{
    // start measurement
    return bmp388BeginForcedMeasurement(&baro->dev);
}

STATIC_UNIT_TESTED bool bmp388_read_up(baroDev_t *baro)
{
    if (busBusy(&baro->dev, NULL)) {
        return false;
    }

    // read data from sensor
    const bool started = busReadRegisterBufferStart(&baro->dev, BMP388_DATA_0_REG, sensor_data_buffer, BMP388_DATA_FRAME_SIZE + (sensor_data - sensor_data_buffer));
    if (started) {
        bmp388SampleValid = false;
    }
    return started;
}

STATIC_UNIT_TESTED bool bmp388_get_up(baroDev_t *baro)
{
    bool error = false;
    if (busBusy(&baro->dev, &error)) {
        return false;
    }

    if (error) {
        return true; // the sample stays invalid
    }

    bmp388_up = (uint32_t)sensor_data[0] | ((uint32_t)sensor_data[1] << 8) | ((uint32_t)sensor_data[2] << 16);
    bmp388_ut = (uint32_t)sensor_data[3] | ((uint32_t)sensor_data[4] << 8) | ((uint32_t)sensor_data[5] << 16);
    bmp388SampleValid = true;
    return true;
}

// Returns temperature in DegC, resolution is 0.01 DegC. Output value of "5123" equals 51.23 DegC
static int64_t bmp388CompensateTemperature(uint32_t uncomp_temperature)
{
    int64_t partial_data1;
    int64_t partial_data2;
    int64_t partial_data3;
    int64_t partial_data4;
    int64_t partial_data5;
    int64_t partial_data6;
    int64_t comp_temp;

    // signed: the difference is negative below the 25 C reference of the coefficients
    partial_data1 = (int64_t)uncomp_temperature - (256 * (int64_t)bmp388_cal.T1);
    partial_data2 = bmp388_cal.T2 * partial_data1;
    partial_data3 = partial_data1 * partial_data1;
    partial_data4 = partial_data3 * bmp388_cal.T3;
    partial_data5 = (partial_data2 * 262144) + partial_data4;
    partial_data6 = partial_data5 / 4294967296;
    /* Update t_lin, needed for pressure calculation */
    t_lin = partial_data6;
    comp_temp = (int64_t)((partial_data6 * 25)  / 16384);

    return comp_temp;
}

static uint64_t bmp388CompensatePressure(uint32_t uncomp_pressure)
{
    int64_t partial_data1;
    int64_t partial_data2;
    int64_t partial_data3;
    int64_t partial_data4;
    int64_t partial_data5;
    int64_t partial_data6;
    int64_t offset;
    int64_t sensitivity;
    uint64_t comp_press;

    partial_data1 = t_lin * t_lin;
    partial_data2 = partial_data1 / 64;
    partial_data3 = (partial_data2 * t_lin) / 256;
    partial_data4 = (bmp388_cal.P8 * partial_data3) / 32;
    partial_data5 = (bmp388_cal.P7 * partial_data1) * 16;
    partial_data6 = (bmp388_cal.P6 * t_lin) * 4194304;
    offset = (bmp388_cal.P5 * 140737488355328) + partial_data4 + partial_data5 + partial_data6;

    partial_data2 = (bmp388_cal.P4 * partial_data3) / 32;
    partial_data4 = (bmp388_cal.P3 * partial_data1) * 4;
    partial_data5 = (bmp388_cal.P2 - 16384) * t_lin * 2097152;
    sensitivity = ((bmp388_cal.P1 - 16384) * 70368744177664) + partial_data2 + partial_data4
            + partial_data5;

    partial_data1 = (sensitivity / 16777216) * uncomp_pressure;
    partial_data2 = bmp388_cal.P10 * t_lin;
    partial_data3 = partial_data2 + (65536 * bmp388_cal.P9);
    partial_data4 = (partial_data3 * uncomp_pressure) / 8192;
    // divide before the second multiplication: the product overflows int64 above about 8.2 million raw
    partial_data5 = (partial_data4 / 512) * uncomp_pressure;
    partial_data6 = (int64_t)((uint64_t)uncomp_pressure * (uint64_t)uncomp_pressure);
    partial_data2 = (bmp388_cal.P11 * partial_data6) / 65536;
    partial_data3 = (partial_data2 * uncomp_pressure) / 128;
    partial_data4 = (offset / 4) + partial_data1 + partial_data5 + partial_data3;
    comp_press = (((uint64_t)partial_data4 * 25) / (uint64_t)1099511627776);

    return comp_press;
}

STATIC_UNIT_TESTED void bmp388_calculate(int32_t *pressure, int32_t *temperature)
{
    if (!bmp388SampleValid) {
        // a pressure of 0 marks an invalid sample
        if (pressure) {
            *pressure = 0;
        }
        if (temperature) {
            *temperature = 0;
        }
        return;
    }

    const int64_t t = bmp388CompensateTemperature(bmp388_ut);
    const int64_t p = bmp388CompensatePressure(bmp388_up);

    if (pressure) {
        *pressure = (int32_t)(p / 100); // the integer compensation returns Pa * 100
    }
    if (temperature) {
        *temperature = t;
    }
}

#endif
