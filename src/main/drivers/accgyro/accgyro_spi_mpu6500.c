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

#if defined(USE_ACC_SPI_MPU6500) \
    || defined(USE_GYRO_SPI_MPU6500)

#include "common/axis.h"
#include "common/maths.h"

#include "drivers/bus_spi.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/sensor.h"
#include "drivers/time.h"

#include "accgyro.h"
#include "accgyro_mpu.h"
#include "accgyro_mpu6500.h"
#include "accgyro_spi_mpu6500.h"

#define BIT_SLEEP                   0x40

// Datasheet: 20 MHz for reading sensor and interrupt registers, 1 MHz for all others.
#define MPU6500_MAX_SPI_CLK_HZ 20000000

static void mpu6500SpiInit(const extDevice_t *dev) {
#ifndef USE_DUAL_GYRO
    IOInit(dev->busType_u.spi.csnPin, OWNER_MPU_CS, 0);
    IOConfigGPIO(dev->busType_u.spi.csnPin, SPI_IO_CS_CFG);
    IOHi(dev->busType_u.spi.csnPin);
#endif
    spiSetClkDivisor(dev, SPI_CLOCK_INITIALIZATION);
}

uint8_t mpu6500SpiDetect(const extDevice_t *dev) {
    mpu6500SpiInit(dev);
    const uint8_t whoAmI = spiReadRegMsk(dev, MPU_RA_WHO_AM_I);
    uint8_t mpuDetected = MPU_NONE;
    switch (whoAmI) {
    case MPU6500_WHO_AM_I_CONST:
        mpuDetected = MPU_65xx_SPI;
        break;
    case MPU9250_WHO_AM_I_CONST:
    case MPU9255_WHO_AM_I_CONST:
        mpuDetected = MPU_9250_SPI;
        break;
    case ICM20601_WHO_AM_I_CONST:
        mpuDetected = ICM_20601_SPI;
        break;
    case ICM20602_WHO_AM_I_CONST:
        mpuDetected = ICM_20602_SPI;
        break;
    case ICM20608G_WHO_AM_I_CONST:
        mpuDetected = ICM_20608_SPI;
        break;
    case ICM42605_WHO_AM_I_CONST:
        mpuDetected = ICM_42605_SPI;
        break;
    case ICM42688P_WHO_AM_I_CONST:
        mpuDetected = ICM_42688P_SPI;
        break;
    default:
        mpuDetected = MPU_NONE;
    }
    return mpuDetected;
}

void mpu6500SpiAccInit(accDev_t *acc) {
    mpu6500AccInit(acc);
}

void mpu6500SpiGyroInit(gyroDev_t *gyro) {
    spiSetClkDivisor(&gyro->dev, SPI_CLOCK_SLOW);
    delayMicroseconds(1);
    mpu6500GyroInit(gyro);
    // Disable Primary I2C Interface
    spiWriteReg(&gyro->dev, MPU_RA_USER_CTRL, MPU6500_BIT_I2C_IF_DIS);
    delay(100);
    spiSetClkDivisor(&gyro->dev, spiCalculateDivider(MPU6500_MAX_SPI_CLK_HZ));
    delayMicroseconds(1);
}

bool mpu6500SpiAccDetect(accDev_t *acc) {
    // MPU6500 is used as a equivalent of other accelerometers by some flight controllers
    switch (acc->mpuDetectionResult.sensor) {
    case MPU_65xx_SPI:
    case MPU_9250_SPI:
    case ICM_20608_SPI:
    case ICM_20602_SPI:
    case ICM_20601_SPI:
        break;
    default:
        return false;
    }
    acc->initFn = mpu6500SpiAccInit;
    acc->readFn = mpuAccRead;
    return true;
}

bool mpu6500SpiGyroDetect(gyroDev_t *gyro) {
    // MPU6500 is used as a equivalent of other gyros by some flight controllers
    switch (gyro->mpuDetectionResult.sensor) {
    case MPU_65xx_SPI:
    case MPU_9250_SPI:
    case ICM_20608_SPI:
    case ICM_20602_SPI:
        // 16.4 dps/lsb scalefactor
        gyro->scale = 1.0f / 16.4f;
        break;
    case ICM_20601_SPI:
        gyro->scale = 1.0f / (gyro->gyro_high_fsr ? 8.2f : 16.4f);
        break;
    default:
        return false;
    }
    gyro->initFn = mpu6500SpiGyroInit;
    gyro->readFn = mpuGyroReadSPI;
    return true;
}

#endif // USE_ACC_SPI_MPU6500 / USE_GYRO_SPI_MPU6500
