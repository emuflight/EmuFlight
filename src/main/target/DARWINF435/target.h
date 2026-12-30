/*
 * This file is part of EmuFlight. It is derived from Cleanflight and Betaflight.
 *
 * This is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 * You should have received a copy of the GNU General Public
 * License along with this software.
 * If not, see <http://www.gnu.org/licenses/>.
 */

// This resource file generated using https://github.com/nerdCopter/target-convert
// Commit: 3b7bef5

#pragma once

#define BOARD_NAME           DARWINF435
#define MANUFACTURER_ID      DAFP
#define FC_TARGET_MCU        AT32F435G
#define TARGET_BOARD_IDENTIFIER "A435"
#define FLASH_PAGE_SIZE ((uint32_t)0x0800) // 2K sectors

#define TIMER_PIN_MAPPING       TIMER_PIN_MAP(0, PA8, 1, 7) \
                                TIMER_PIN_MAP(1, PB6, 1, 0) \
                                TIMER_PIN_MAP(2, PB7, 1, 1) \
                                TIMER_PIN_MAP(3, PA3, 1, 2) \
                                TIMER_PIN_MAP(4, PB1, 2, 3)
#define MOTOR1_PIN              PB6
#define MOTOR2_PIN              PB7
#define MOTOR3_PIN              PA3
#define MOTOR4_PIN              PB1
#define LED_STRIP_PIN           PA8

#define USE_ACC
#define USE_GYRO
#define USE_ACC_SPI_MPU6000
#define USE_GYRO_SPI_MPU6000
#define USE_ACC_SPI_ICM42688P
#define USE_GYRO_SPI_ICM42688P
#define USE_BARO
#define USE_BARO_DPS310
#define USE_FLASH
#define USE_FLASH_W25Q128FV
#define USE_MAX7456
#define USE_I2C_PULLUP

#define USE_VCP
#define USE_FLASHFS
#define USE_FLASH_M25P16    // 16MB Micron M25P16 driver; drives all unless QSPI
#define USE_OSD

#define USE_LED
#define LED0_PIN                PC13
#define LED1_PIN                PC14
#define USE_LED_STRIP
#define USE_BEEPER
#define BEEPER_PIN              PC15
#define BEEPER_INVERTED

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN        PA6
#define SPI1_SDO_PIN        PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN        PB14
#define SPI2_SDO_PIN        PB15

#define USE_SPI_GYRO
#define USE_EXTI
#define USE_GYRO_EXTI

#define USE_MPU_DATA_READY_SIGNAL

#define MPU_INT_EXTI         PA15

#define ACC_MPU6000_ALIGN        CW180_DEG
#define GYRO_MPU6000_ALIGN       CW180_DEG
#define MPU6000_CS_PIN           PA4
#define MPU6000_SPI_BUS          SPIDEV_1

#define ACC_ICM42688P_ALIGN      CW180_DEG
#define GYRO_ICM42688P_ALIGN     CW180_DEG
#define ICM42688P_CS_PIN         PA4
#define ICM42688P_SPI_BUS        SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN            PA9
#define UART1_RX_PIN            PA10
#define USE_UART2
#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PB0
#define USE_UART3
#define UART3_TX_PIN            PB11
#define UART3_RX_PIN            PB10
#define USE_UART5
#define UART5_TX_PIN            PB9
#define UART5_RX_PIN            PB8
#define USE_UART7
#define UART7_TX_PIN            PB4
#define UART7_RX_PIN            PB3
#define SERIAL_PORT_COUNT 6

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C_DEVICE_2      (I2CDEV_2)
#define BARO_I2C_INSTANCE       I2CDEV_2
#define MAG_I2C_INSTANCE                I2CDEV_2
#define I2C2_SCL_PIN PH2
#define I2C2_SDA_PIN PH3

#define FLASH_CS_PIN            PB5
#define FLASH_SPI_INSTANCE      SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN      PB12
#define MAX7456_SPI_INSTANCE    SPI2

#define USE_ADC
#define VBAT_ADC_PIN PA0
#define CURRENT_METER_ADC_PIN PA1
#define ADC1_DMA_OPT            11
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 125
#define ADC_INSTANCE            ADC1



#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL
