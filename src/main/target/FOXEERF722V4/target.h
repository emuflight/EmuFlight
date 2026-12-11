/*
 * This file is part of EmuFlight. It is derived from Cleanflight and Betaflight.
 *
 * This is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */
 
// This resource file generated using https://github.com/nerdCopter/target-convert
// Commit: bc7d9ef

#pragma once

#define TARGET_MANUFACTURER_IDENTIFIER "FOXE"
#define USBD_PRODUCT_STRING "FOXEERF722V4"

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        FOXEERF722V4
#define MANUFACTURER_ID   FOXE

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_GYRO_SPI_ICM42688P
#define USE_ACC_SPI_ICM42688P
#define USE_BARO
#define USE_BARO_DPS310
#define USE_BARO_BMP280
#define USE_FLASH
#define USE_FLASH_W25Q128FV
#define USE_MAX7456
#define USE_ADC
#define USE_SPI_GYRO

#define USE_VCP
#define USE_FLASHFS
#define USE_FLASH_M25P16  //works in place of W25Q128FV
#define USE_OSD

#define USE_LED
#define LED0_PIN             PC15
#define LED_STRIP_PIN        PA15
#define USE_BEEPER
#define BEEPER_PIN           PA4
#define BEEPER_INVERTED
#define CAMERA_CONTROL_PIN   PB3

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN         PA5
#define SPI1_SDI_PIN         PA6
#define SPI1_SDO_PIN         PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN         PB13
#define SPI2_SDI_PIN         PB14
#define SPI2_SDO_PIN         PB15
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN         PC10
#define SPI3_SDI_PIN         PC11
#define SPI3_SDO_PIN         PB5

#define GYRO_1_ALIGN         CW270_DEG
#define ACC_1_ALIGN          CW270_DEG
#define GYRO_1_CS_PIN        PB2
#define GYRO_1_EXTI_PIN      PC4
#define GYRO_1_SPI_BUS  SPIDEV_1
#define MPU_INT_EXTI         PC4

#define USE_EXTI // notice - REQUIRED when USE_GYRO_EXTI
#define USE_GYRO_EXTI

#define USE_MPU_DATA_READY_SIGNAL

#define ACC_MPU6000_ALIGN        CW270_DEG
#define GYRO_MPU6000_ALIGN       CW270_DEG
#define MPU6000_CS_PIN           PB2
#define MPU6000_SPI_BUS     SPIDEV_1

#define ACC_ICM42688P_ALIGN      CW270_DEG
#define GYRO_ICM42688P_ALIGN     CW270_DEG
#define ICM42688P_CS_PIN         PB2
#define ICM42688P_SPI_BUS   SPIDEV_1

#define USE_UART1
#define USE_UART2
#define USE_UART3
#define USE_UART4
#define USE_UART5
#define USE_UART6
#define UART1_TX_PIN         PB6
#define UART2_TX_PIN         PA2
#define UART3_TX_PIN         PB10
#define UART4_TX_PIN         PA0
#define UART5_TX_PIN         PC12
#define UART6_TX_PIN         PC6
#define UART1_RX_PIN         PB7
#define UART2_RX_PIN         PA3
#define UART3_RX_PIN         PB11
#define UART4_RX_PIN         PA1
#define UART5_RX_PIN         PD2
#define UART6_RX_PIN         PC7
#define RX_PPM_PIN           PB7
#define SERIAL_PORT_COUNT 7

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE        (I2CDEV_1)
#define MAG_I2C_INSTANCE  (I2CDEV_1)
#define BARO_I2C_INSTANCE (I2CDEV_1)
#define I2C1_SCL_PIN      PB8
#define I2C1_SDA_PIN      PB9

#define FLASH_CS_PIN       PB12
#define FLASH_SPI_INSTANCE SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PC3
#define MAX7456_SPI_INSTANCE SPI3

#define VBAT_ADC_PIN          PC0
#define CURRENT_METER_ADC_PIN PC2
#define RSSI_ADC_PIN          PA0
#define ADC3_DMA_OPT 0
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define ADC_INSTANCE          ADC3

#define ENABLE_DSHOT_DMAR true

#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL

// PA9 and PA8 share DMA2 Stream 6 on option 0; motor 2 uses option 1 (DMA2 Stream 1) so each motor has its own stream with DShot burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP(0, PA9, 1, 0) /* motor 1 */ \
    TIMER_PIN_MAP(1, PA8, 1, 1) /* motor 2 */ \
    TIMER_PIN_MAP(2, PC9, 2, 0) /* motor 3 */ \
    TIMER_PIN_MAP(3, PC8, 2, 1) /* motor 4 */ \
    TIMER_PIN_MAP(4, PB7, 1, 0) /* ppm */ \
    TIMER_PIN_MAP(5, PC6, 2, 1) /* could not determine TIM_USE_xxxxx - please check */ \
    TIMER_PIN_MAP(6, PC7, 2, 1) /* could not determine TIM_USE_xxxxx - please check */ \
    TIMER_PIN_MAP(7, PA15, 1, 0) /* led */ \
    TIMER_PIN_MAP(8, PB3, 1, 0) /* cam ctrl */

#define MOTOR1_PIN              PA9
#define MOTOR2_PIN              PA8
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PC8

// notice - this file was programmatically generated and may be incomplete.
