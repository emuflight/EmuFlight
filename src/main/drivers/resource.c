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

#include "resource.h"

const char * const ownerNames[OWNER_TOTAL_COUNT] = {
    "FREE",
    "PWM",
    "PPM",
    "MOTOR",
    "SERVO",
    "LED",
    "ADC",
    "ADC_BATT",
    "ADC_CURR",
    "ADC_EXT",
    "ADC_RSSI",
    "SERIAL_TX",
    "SERIAL_RX",
    "DEBUG",
    "TIMER",
    "SONAR_TRIGGER",
    "SONAR_ECHO",
    "SYSTEM",
    "SPI_SCK",
    "SPI_MISO",
    "SPI_MOSI",
    "SPI_SDO",
    "SPI_SDI",
    "I2C_SCL",
    "I2C_SDA",
    "SDCARD",
    "SDCARD_CS",
    "SDCARD_DETECT",
    "SDIO_CK",
    "SDIO_CMD",
    "SDIO_D0",
    "SDIO_D1",
    "SDIO_D2",
    "SDIO_D3",
    "FLASH_CS",
    "QUADSPI_CLK",
    "QUADSPI_BK1IO0",
    "QUADSPI_BK1IO1",
    "QUADSPI_BK1IO2",
    "QUADSPI_BK1IO3",
    "QUADSPI_BK1CS",
    "QUADSPI_BK2IO0",
    "QUADSPI_BK2IO1",
    "QUADSPI_BK2IO2",
    "QUADSPI_BK2IO3",
    "QUADSPI_BK2CS",
    "BARO_CS",
    "MPU_CS",
    "OSD_CS",
    "RX_SPI_CS",
    "SPI_CS",
    "MPU_EXTI",
    "BARO_EXTI",
    "COMPASS_EXTI",
    "USB",
    "USB_DETECT",
    "BEEPER",
    "OSD",
    "RX_BIND",
    "INVERTER",
    "LED_STRIP",
    "TRANSPONDER",
    "VTX",
    "COMPASS_CS",
    "RX_BIND_PLUG",
    "ESCSERIAL",
    "CAMERA_CONTROL",
    "TIMUP",
    "RANGEFINDER",
    "RX_SPI",
    "PINIO",
    "USB_MSC_PIN",
    "SPI_PREINIT_IPU",
    "SPI_PREINIT_OPU",
    "SWD",
    "RX_SPI_BIND",
    "RX_SPI_LED",
    "RX_SPI_EXTI",
    "RX_SPI_ELRS_RESET",
    "RX_SPI_ELRS_BUSY",
    "DSHOT_BITBANG",
};
