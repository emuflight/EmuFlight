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
 * BMP5xx driver for the BMP580 and BMP581 (Bosch BMP581 datasheet BST-BMP581-DS004).
 */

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
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/nvic.h"
#include "drivers/time.h"

#include "barometer_bmp5xx.h"

// 10 MHz max SPI frequency
#define BMP5XX_MAX_SPI_CLK_HZ 10000000

#if defined(USE_BARO) && \
    (defined(USE_BARO_BMP580) || defined(USE_BARO_SPI_BMP580) || \
     defined(USE_BARO_BMP581) || defined(USE_BARO_SPI_BMP581))

#define BMP5XX_I2C_ADDR_PRIMARY     (0x47)  // SDO high
#define BMP5XX_I2C_ADDR_SECONDARY   (0x46)  // SDO low

#define BMP580_CHIP_ID              (0x50)
#define BMP581_CHIP_ID              (0x51)

#define BMP5XX_REG_CHIP_ID          (0x01)
#define BMP5XX_REG_TEMP_DATA_XLSB   (0x1D)
#define BMP5XX_REG_INT_CONFIG       (0x14)
#define BMP5XX_REG_INT_SOURCE       (0x15)
#define BMP5XX_REG_DSP_CONFIG       (0x30)
#define BMP5XX_REG_DSP_IIR          (0x31)
#define BMP5XX_REG_OSR_CONFIG       (0x36)
#define BMP5XX_REG_ODR_CONFIG       (0x37)
#define BMP5XX_REG_CMD              (0x7E)

#define BMP5XX_CMD_SOFT_RESET       (0xB6)
#define BMP5XX_SOFT_RESET_DELAY_MS  5       // datasheet t_soft_res: 2 ms

#define BMP5XX_MODE_NORMAL          (0x01)  // continuous at the set ODR

// INT_CONFIG: pulsed, active high, push-pull, enabled; INT_SOURCE: data ready
#define BMP5XX_INT_POL_ACTIVE_HIGH  (0x01 << 1)
#define BMP5XX_INT_EN               (0x01 << 3)
#define BMP5XX_INT_SRC_DRDY         (0x01)
#define BMP5XX_ODR_10_HZ            (0x17 << 2)

// OSR_CONFIG: osr_t in bits 2:0, osr_p in bits 5:3
#define BMP5XX_OSR_TEMP_4X          (0x02)
#define BMP5XX_OSR_PRESS_128X       (0x07 << 3)
#define BMP5XX_OSR_PRESS_EN         (0x01 << 6)

#define BMP5XX_DSP_COMP_PRESS_TEMP  (0x03)       // pressure and temperature compensation
#define BMP5XX_DSP_SHDW_SEL_IIR_T   (0x01 << 3)  // filtered temperature in the data registers
#define BMP5XX_DSP_SHDW_SEL_IIR_P   (0x01 << 5)  // filtered pressure in the data registers
#define BMP5XX_IIR_COEF_15          (0x04)
// DSP_IIR: set_iir_t in bits 2:0, set_iir_p in bits 5:3
#define BMP5XX_IIR_TEMP(x)          ((x) & 0x07)
#define BMP5XX_IIR_PRESS(x)         (((x) & 0x07) << 3)

// Pressure 128x with temperature 4x is valid up to 10 Hz in normal mode (datasheet table 7). A faster ODR makes
// the sensor fall back to 2x oversampling for both.
#define BMP5XX_READ_DELAY_US        65000   // longest delay up_delay (16 bit) holds; the 10 Hz output period is 100 ms
// one read from the temperature data to INT_STATUS: 3 bytes temperature, 3 bytes pressure (least significant byte first),
// 4 bytes not used, INT_STATUS. The read clears the data-ready bit, so each output is taken once.
#define BMP5XX_INT_STATUS_OFFSET    10
#define BMP5XX_INT_STATUS_DRDY      (0x01)
#define BMP5XX_DATA_FRAME_SIZE      (BMP5XX_INT_STATUS_OFFSET + 1)

// uncompensated values are already compensated by the sensor: temperature raw / 65536 degC, pressure raw / 64 Pa
STATIC_UNIT_TESTED uint32_t bmp5xx_up = 0;
STATIC_UNIT_TESTED uint32_t bmp5xx_ut = 0;

static DMA_DATA_ZERO_INIT uint8_t sensor_data[BMP5XX_DATA_FRAME_SIZE];
// the sample is valid only after its read completed without a bus error
STATIC_UNIT_TESTED bool bmp5xxSampleValid;

// After power up or a soft reset the interface can still be I2C or I3C. The sensor switches to SPI on a first read
// whose data is invalid, so that read is made and its result discarded.
static void bmp5xxActivateSpi(const extDevice_t *dev)
{
    if (dev->bus->busType == BUS_TYPE_SPI) {
        uint8_t discarded;
        busReadRegisterBuffer(dev, BMP5XX_REG_CHIP_ID, &discarded, 1);
    }
}

static void bmp5xxBusInit(const extDevice_t *dev)
{
#if defined(USE_BARO_SPI_BMP580) || defined(USE_BARO_SPI_BMP581)
    if (dev->bus->busType == BUS_TYPE_SPI) {
        IOHi(dev->busType_u.spi.csnPin); // Disable
        IOInit(dev->busType_u.spi.csnPin, OWNER_BARO_CS, 0);
        IOConfigGPIO(dev->busType_u.spi.csnPin, IOCFG_OUT_PP);
        spiSetClkDivisor(dev, spiCalculateDivider(BMP5XX_MAX_SPI_CLK_HZ));
    }
#else
    UNUSED(dev);
#endif
}

static void bmp5xxBusDeinit(const extDevice_t *dev)
{
#if defined(USE_BARO_SPI_BMP580) || defined(USE_BARO_SPI_BMP581)
    if (dev->bus->busType == BUS_TYPE_SPI) {
        spiPreinitCsByIO(dev->busType_u.spi.csnPin);
    }
#else
    UNUSED(dev);
#endif
}

static bool bmp5xxConfigure(const extDevice_t *dev, bool dataReadyInterrupt)
{
    // Over I2C the sensor does not acknowledge the reset command (datasheet 7.36), so a failed write is expected. The
    // writes that follow show whether the sensor came back.
    busWriteRegister(dev, BMP5XX_REG_CMD, BMP5XX_CMD_SOFT_RESET);
    delay(BMP5XX_SOFT_RESET_DELAY_MS);
    bmp5xxActivateSpi(dev);

    // the data-ready source feeds INT_STATUS, which the sample read checks; the pin is enabled only when one is wired
    if (!busWriteRegister(dev, BMP5XX_REG_INT_SOURCE, BMP5XX_INT_SRC_DRDY)) {
        return false;
    }
    if (dataReadyInterrupt && !busWriteRegister(dev, BMP5XX_REG_INT_CONFIG, BMP5XX_INT_POL_ACTIVE_HIGH | BMP5XX_INT_EN)) {
        return false;
    }

    return busWriteRegister(dev, BMP5XX_REG_DSP_CONFIG, BMP5XX_DSP_COMP_PRESS_TEMP | BMP5XX_DSP_SHDW_SEL_IIR_T | BMP5XX_DSP_SHDW_SEL_IIR_P) &&
           busWriteRegister(dev, BMP5XX_REG_DSP_IIR, BMP5XX_IIR_PRESS(BMP5XX_IIR_COEF_15) | BMP5XX_IIR_TEMP(BMP5XX_IIR_COEF_15)) &&
           busWriteRegister(dev, BMP5XX_REG_OSR_CONFIG, BMP5XX_OSR_PRESS_128X | BMP5XX_OSR_TEMP_4X | BMP5XX_OSR_PRESS_EN) &&
           busWriteRegister(dev, BMP5XX_REG_ODR_CONFIG, BMP5XX_ODR_10_HZ | BMP5XX_MODE_NORMAL);
}

static bool bmp5xxIsKnownChip(uint8_t chipId)
{
    return chipId == BMP580_CHIP_ID || chipId == BMP581_CHIP_ID;
}

static bool bmp5xxReadChipId(const extDevice_t *dev, uint8_t *chipId)
{
    *chipId = 0;
    return busReadRegisterBuffer(dev, BMP5XX_REG_CHIP_ID, chipId, 1) && bmp5xxIsKnownChip(*chipId);
}

static bool bmp5xxDummy(baroDev_t *baro)
{
    UNUSED(baro);
    // dummy: temperature is read with the pressure
    return true;
}

static bool bmp5xxStartUP(baroDev_t *baro)
{
    UNUSED(baro);
    // normal mode measures continuously: nothing to start
    return true;
}

STATIC_UNIT_TESTED bool bmp5xxReadUP(baroDev_t *baro)
{
    if (busBusy(&baro->dev, NULL)) {
        return false;
    }

    const bool started = busReadRegisterBufferStart(&baro->dev, BMP5XX_REG_TEMP_DATA_XLSB, sensor_data, BMP5XX_DATA_FRAME_SIZE);
    if (started) {
        bmp5xxSampleValid = false;
    }
    return started;
}

STATIC_UNIT_TESTED bool bmp5xxGetUP(baroDev_t *baro)
{
    bool error = false;
    if (busBusy(&baro->dev, &error)) {
        return false;
    }

    if (error) {
        return true; // the sample stays invalid
    }

    if (!(sensor_data[BMP5XX_INT_STATUS_OFFSET] & BMP5XX_INT_STATUS_DRDY)) {
        return true; // no new output since the last read: the sample stays invalid
    }

    bmp5xx_ut = (uint32_t)sensor_data[0] | ((uint32_t)sensor_data[1] << 8) | ((uint32_t)sensor_data[2] << 16);
    bmp5xx_up = (uint32_t)sensor_data[3] | ((uint32_t)sensor_data[4] << 8) | ((uint32_t)sensor_data[5] << 16);
    bmp5xxSampleValid = true;
    return true;
}

STATIC_UNIT_TESTED void bmp5xxCalculate(int32_t *pressure, int32_t *temperature)
{
    if (!bmp5xxSampleValid) {
        // a pressure of 0 marks an invalid sample
        if (pressure) {
            *pressure = 0;
        }
        if (temperature) {
            *temperature = 0;
        }
        return;
    }

    // temperature is a 24 bit two's complement value
    const int32_t temperatureRaw = ((int32_t)(bmp5xx_ut << 8)) >> 8;

    if (temperature) {
        *temperature = (int32_t)(((int64_t)temperatureRaw * 100) / 65536);    // 0.01 degC
    }
    if (pressure) {
        *pressure = (int32_t)(bmp5xx_up / 64);                                // Pa
    }
}

#ifdef USE_EXTI
static extiCallbackRec_t bmp5xx_extiCallbackRec;

static void bmp5xx_extiHandler(extiCallbackRec_t *cb)
{
    // pulsed interrupt: it clears itself, and a bus transfer is not allowed in interrupt context
    UNUSED(cb);
}
#endif

bool bmp5xxDetect(const bmp5xxConfig_t *config, baroDev_t *baro, uint8_t *detectedChip)
{
    delay(20);

    extDevice_t *dev = &baro->dev;
    bool defaultAddressApplied = false;
    uint8_t chipId = 0;

    bmp5xxBusInit(dev);

    if ((dev->bus->busType == BUS_TYPE_I2C) && (dev->busType_u.i2c.address == 0)) {
        dev->busType_u.i2c.address = BMP5XX_I2C_ADDR_PRIMARY;
        defaultAddressApplied = true;
    }
    bmp5xxSampleValid = false;
    bmp5xxActivateSpi(dev);

    bool found = bmp5xxReadChipId(dev, &chipId);
    if (!found && defaultAddressApplied) {
        // SDO strapped low
        dev->busType_u.i2c.address = BMP5XX_I2C_ADDR_SECONDARY;
        found = bmp5xxReadChipId(dev, &chipId);
    }

    IO_t eocIO = IO_NONE;
#ifdef USE_EXTI
    if (found && config) {
        eocIO = IOGetByTag(config->eocTag);
    }
    if (eocIO) {
        IOInit(eocIO, OWNER_BARO_EXTI, 0);
        IOConfigGPIO(eocIO, IOCFG_IN_FLOATING);
        EXTIHandlerInit(&bmp5xx_extiCallbackRec, bmp5xx_extiHandler);
        EXTIConfig(eocIO, &bmp5xx_extiCallbackRec, NVIC_PRIO_BARO_EXTI, IOCFG_IN_FLOATING, EXTI_TRIGGER_RISING);
        EXTIEnable(eocIO, true);
    }
#else
    UNUSED(config);
#endif

    if (!found || !bmp5xxConfigure(dev, eocIO != IO_NONE)) {
#ifdef USE_EXTI
        if (eocIO) {
            EXTIEnable(eocIO, false);
        }
#endif
        bmp5xxBusDeinit(dev);
        if (defaultAddressApplied) {
            dev->busType_u.i2c.address = 0;
        }
        return false;
    }

    // temperature is part of the pressure frame
    baro->combined_read = true;
    baro->ut_delay = 0;
    baro->start_ut = bmp5xxDummy;
    baro->get_ut = bmp5xxDummy;
    baro->read_ut = bmp5xxDummy;
    baro->start_up = bmp5xxStartUP;
    baro->get_up = bmp5xxGetUP;
    baro->read_up = bmp5xxReadUP;
    baro->up_delay = BMP5XX_READ_DELAY_US;   // the output updates every 100 ms: a short delay repeats a result in the median filter
    baro->calculate = bmp5xxCalculate;

    if (detectedChip) {
        *detectedChip = chipId;
    }

    return true;
}

#endif
