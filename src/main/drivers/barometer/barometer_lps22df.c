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

#include "barometer_lps22df.h"

#if defined(USE_BARO) && (defined(USE_BARO_LPS22DF) || defined(USE_BARO_SPI_LPS22DF))

// Register map and data format: LPS22DF datasheet DS13316

#define LPS22DF_WHO_AM_I                    0x0F
#define LPS22DF_CHIP_ID                     0xB4

#define LPS22DF_CTRL_REG1                   0x10
#define LPS22DF_CTRL_REG1_ODR_MASK          0x78
#define LPS22DF_CTRL_REG1_ODR_SHIFT         3
#define LPS22DF_CTRL_REG1_ODR_10HZ          3
#define LPS22DF_CTRL_REG1_AVG_MASK          0x07
#define LPS22DF_CTRL_REG1_AVG_SHIFT         0
#define LPS22DF_CTRL_REG1_AVG_512           7

#define LPS22DF_CTRL_REG2                   0x11
#define LPS22DF_CTRL_REG2_LFPF_CFG          0x20    // low-pass bandwidth ODR/9
#define LPS22DF_CTRL_REG2_EN_LPFP           0x10
#define LPS22DF_CTRL_REG2_BDU               0x08
#define LPS22DF_CTRL_REG2_SWRESET           0x04

#define LPS22DF_STATUS                      0x27
#define LPS22DF_STATUS_P_DA                 0x01
#define LPS22DF_PRESSURE_OUT_XL             0x28
#define LPS22DF_TEMP_OUT_H                  0x2C

#define LPS22DF_I2C_ADDR                    0x5D

// 3 bytes of pressure followed by two bytes of temperature
// Two reads, because the datasheet wants PRESS_OUT_H to be the last address read (block data update):
// temperature (2 bytes) first, then STATUS with the 3 pressure bytes (4 bytes, ending at PRESS_OUT_H).
#define LPS22DF_TEMP_OUT_L                  0x2B
#define LPS22DF_TEMP_FRAME_SIZE             2
#define LPS22DF_PRESSURE_FRAME_SIZE         4
#define LPS22DF_DATA_FRAME_SIZE             (LPS22DF_TEMP_FRAME_SIZE + LPS22DF_PRESSURE_FRAME_SIZE)

#define LPS22DF_ENCODE_BITS(val, mask, shift)   ((val << shift) & mask)

static uint8_t lps22df_chip_id = 0;

// pressure: 24 bit two's complement, 4096 LSB/hPa. temperature: 16 bit two's complement, 100 LSB/degC
STATIC_UNIT_TESTED int32_t lps22df_up = 0;
STATIC_UNIT_TESTED int32_t lps22df_ut = 0;

static DMA_DATA_ZERO_INIT uint8_t sensor_data[LPS22DF_DATA_FRAME_SIZE];
// the sample is valid only after its read completed without a bus error
STATIC_UNIT_TESTED bool lps22dfSampleValid;

static void lps22dfBusInit(const extDevice_t *dev)
{
#ifdef USE_BARO_SPI_LPS22DF
    if (dev->bus->busType == BUS_TYPE_SPI) {
        IOHi(dev->busType_u.spi.csnPin); // Disable
        IOInit(dev->busType_u.spi.csnPin, OWNER_BARO_CS, 0);
        IOConfigGPIO(dev->busType_u.spi.csnPin, IOCFG_OUT_PP);
        spiSetClkDivisor(dev, spiCalculateDivider(LPS22DF_SPI_CLK_MAX_HZ));
    }
#else
    UNUSED(dev);
#endif
}

static void lps22dfBusDeinit(const extDevice_t *dev)
{
#ifdef USE_BARO_SPI_LPS22DF
    if (dev->bus->busType == BUS_TYPE_SPI) {
        spiPreinitCsByIO(dev->busType_u.spi.csnPin);
    }
#else
    UNUSED(dev);
#endif
}

static bool lps22dfConfigure(const extDevice_t *dev)
{
    // Reset the device and wait for the self-clearing reset bit
    if (!busWriteRegister(dev, LPS22DF_CTRL_REG2, LPS22DF_CTRL_REG2_SWRESET)) {
        return false;
    }

    const timeMs_t pollStart = millis();
    uint8_t ctrl2 = LPS22DF_CTRL_REG2_SWRESET;
    do {
        if (!busReadRegisterBuffer(dev, LPS22DF_CTRL_REG2, &ctrl2, 1)) {
            return false;
        }
        if ((ctrl2 & LPS22DF_CTRL_REG2_SWRESET) && (millis() - pollStart) > LPS22DF_RESET_TIMEOUT_MAX_MS) {
            return false;
        }
    } while (ctrl2 & LPS22DF_CTRL_REG2_SWRESET);

    // pressure low-pass filter on, block data update so the bytes of a sample belong together
    if (!busWriteRegister(dev, LPS22DF_CTRL_REG2, LPS22DF_CTRL_REG2_EN_LPFP | LPS22DF_CTRL_REG2_LFPF_CFG | LPS22DF_CTRL_REG2_BDU)) {
        return false;
    }

    // continuous mode at 10 Hz with averaging 512 (datasheet table 19 lists this pair)
    return busWriteRegister(dev, LPS22DF_CTRL_REG1,
                            LPS22DF_ENCODE_BITS(LPS22DF_CTRL_REG1_ODR_10HZ, LPS22DF_CTRL_REG1_ODR_MASK, LPS22DF_CTRL_REG1_ODR_SHIFT) |
                            LPS22DF_ENCODE_BITS(LPS22DF_CTRL_REG1_AVG_512, LPS22DF_CTRL_REG1_AVG_MASK, LPS22DF_CTRL_REG1_AVG_SHIFT));
}

static bool lps22dfDummy(baroDev_t *baro)
{
    UNUSED(baro);
    // dummy: temperature is read with the pressure
    return true;
}

static bool lps22dfStartUP(baroDev_t *baro)
{
    UNUSED(baro);
    // continuous mode measures on its own: nothing to start
    return true;
}

STATIC_UNIT_TESTED bool lps22dfReadUP(baroDev_t *baro)
{
    if (busBusy(&baro->dev, NULL)) {
        return false;
    }

    const bool started = busReadRegisterBufferStart(&baro->dev, LPS22DF_TEMP_OUT_L, sensor_data, LPS22DF_TEMP_FRAME_SIZE) &&
                         busReadRegisterBufferStart(&baro->dev, LPS22DF_STATUS, sensor_data + LPS22DF_TEMP_FRAME_SIZE, LPS22DF_PRESSURE_FRAME_SIZE);
    if (started) {
        lps22dfSampleValid = false;
    }
    return started;
}

STATIC_UNIT_TESTED bool lps22dfGetUP(baroDev_t *baro)
{
    bool error = false;
    if (busBusy(&baro->dev, &error)) {
        return false;
    }

    if (error) {
        return true; // the sample stays invalid
    }

    if (!(sensor_data[2] & LPS22DF_STATUS_P_DA)) {
        return true; // no new output since the last read: the sample stays invalid
    }

    // sign extend the 24 bit pressure and the 16 bit temperature
    lps22df_up = ((int32_t)((uint32_t)sensor_data[3] << 8 | (uint32_t)sensor_data[4] << 16 | (uint32_t)sensor_data[5] << 24)) >> 8;
    lps22df_ut = (int16_t)((uint16_t)sensor_data[0] | (uint16_t)sensor_data[1] << 8);
    lps22dfSampleValid = true;
    return true;
}

STATIC_UNIT_TESTED void lps22dfCalculate(int32_t *pressure, int32_t *temperature)
{
    if (!lps22dfSampleValid) {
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
        *pressure = (lps22df_up * 100) / 4096;  // Pa: LSB / 4096 = hPa
    }
    if (temperature) {
        *temperature = lps22df_ut;              // already 0.01 degC
    }
}

bool lps22dfDetect(baroDev_t *baro)
{
    delay(LPS22DF_STARTUP_DELAY_MS);

    extDevice_t *dev = &baro->dev;
    bool defaultAddressApplied = false;

    lps22dfBusInit(dev);

    if ((dev->bus->busType == BUS_TYPE_I2C) && (dev->busType_u.i2c.address == 0)) {
        // Default address for LPS22DF
        dev->busType_u.i2c.address = LPS22DF_I2C_ADDR;
        defaultAddressApplied = true;
    }

    lps22df_chip_id = 0;
    lps22dfSampleValid = false;

    if (!busReadRegisterBuffer(dev, LPS22DF_WHO_AM_I, &lps22df_chip_id, 1) ||
        lps22df_chip_id != LPS22DF_CHIP_ID ||
        !lps22dfConfigure(dev)) {
        lps22dfBusDeinit(dev);
        if (defaultAddressApplied) {
            dev->busType_u.i2c.address = 0;
        }
        return false;
    }

    // temperature is part of the pressure frame
    baro->combined_read = true;
    baro->ut_delay = 0;
    baro->start_ut = lps22dfDummy;
    baro->get_ut = lps22dfDummy;
    baro->read_ut = lps22dfDummy;
    baro->start_up = lps22dfStartUP;
    baro->get_up = lps22dfGetUP;
    baro->read_up = lps22dfReadUP;
    baro->up_delay = LPS22DF_CONVERSION_DELAY_US;
    baro->calculate = lps22dfCalculate;

    return true;
}

#endif
