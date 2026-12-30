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
// Commit: d5aa0d4

#pragma once

#define BOARD_NAME        BAYCK_DOLPHIN_MINI
#define MANUFACTURER_ID   BKRC
#define FC_TARGET_MCU     AT32F435G
#define TARGET_BOARD_IDENTIFIER "A435"
#define FLASH_PAGE_SIZE ((uint32_t)0x0800) // 2K sectors

#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, MOTOR1_PIN        , 2,  0) \
    TIMER_PIN_MAP( 1, MOTOR2_PIN        , 2,  1) \
    TIMER_PIN_MAP( 2, MOTOR3_PIN        , 2,  2) \
    TIMER_PIN_MAP( 3, MOTOR4_PIN        , 2,  3) \
    TIMER_PIN_MAP( 4, MOTOR5_PIN        , 1,  4) \
    TIMER_PIN_MAP( 5, MOTOR6_PIN        , 1,  5) \
    TIMER_PIN_MAP( 6, LED_STRIP_PIN     , 1,  6) \
    TIMER_PIN_MAP( 7, CAMERA_CONTROL_PIN, 1, -1)
#define MOTOR1_PIN           PB1
#define MOTOR2_PIN           PB0
#define MOTOR3_PIN           PA3
#define MOTOR4_PIN           PA2
#define MOTOR5_PIN           PB6
#define MOTOR6_PIN           PB7
#define LED_STRIP_PIN        PA8
#define CAMERA_CONTROL_PIN   PB10

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500
#define USE_GYRO_SPI_ICM42688P
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500
#define USE_ACC_SPI_ICM42688P
#define USE_BARO
#define USE_BARO_SPI_BMP280
#define USE_FLASH
#define USE_FLASH_W25Q128FV
#define USE_FLASH_W25N01G
#define USE_MAX7456

#define USE_VCP
#define USE_FLASHFS
#define USE_FLASH_M25P16    // 16MB Micron M25P16 driver; drives all unless QSPI
#define USE_OSD

#define USE_LED
#define LED0_PIN             PC13
#define USE_LED_STRIP
#define USE_BEEPER
#define BEEPER_PIN           PA13
#define BEEPER_INVERTED

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN         PA5
#define SPI1_SDI_PIN        PA6
#define SPI1_SDO_PIN        PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN         PB13
#define SPI2_SDI_PIN        PB14
#define SPI2_SDO_PIN        PB15
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN         PB3
#define SPI3_SDI_PIN        PB4
#define SPI3_SDO_PIN        PB5

#define USE_SPI_GYRO
#define USE_EXTI
#define USE_GYRO_EXTI

#define USE_MPU_DATA_READY_SIGNAL

#define MPU_INT_EXTI         PH2

#define ACC_MPU6000_ALIGN        CW270_DEG
#define GYRO_MPU6000_ALIGN       CW270_DEG
#define MPU6000_CS_PIN           PA4
#define MPU6000_SPI_BUS          SPIDEV_1

#define ACC_MPU6500_ALIGN        CW270_DEG
#define GYRO_MPU6500_ALIGN       CW270_DEG
#define MPU6500_CS_PIN           PA4
#define MPU6500_SPI_BUS          SPIDEV_1

#define ACC_ICM42688P_ALIGN      CW270_DEG
#define GYRO_ICM42688P_ALIGN     CW270_DEG
#define ICM42688P_CS_PIN         PA4
#define ICM42688P_SPI_BUS        SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN         PA9
#define UART1_RX_PIN         PA10
#define USE_UART2
#define UART2_TX_PIN         PA14
#define UART2_RX_PIN         PA15
#define USE_UART3
#define UART3_RX_PIN         PB11
#define USE_UART4
#define UART4_TX_PIN         PH3
#define USE_UART5
#define UART5_TX_PIN         PB9
#define UART5_RX_PIN         PB8
#define SERIAL_PORT_COUNT 6

#define BARO_CS_PIN          PC15
#define BARO_SPI_INSTANCE SPI3
#define BMP280_CS_PIN       PC15
#define BMP280_SPI_INSTANCE SPI3

#define FLASH_CS_PIN         PB12
#define FLASH_SPI_INSTANCE SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PC14
#define MAX7456_SPI_INSTANCE SPI3

#define USE_ADC
#define VBAT_ADC_PIN PA0
#define CURRENT_METER_ADC_PIN PA1
#define ADC1_DMA_OPT         11
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define ADC_INSTANCE         ADC1


#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL
