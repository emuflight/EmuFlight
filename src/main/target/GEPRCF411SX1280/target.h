/*
 * This file is part of EmuFlight. It is derived from Betaflight.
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

#define USE_TARGET_CONFIG

#define BOARD_NAME        GEPRCF411SX1280
#define MANUFACTURER_ID   GEPR
#define FC_TARGET_MCU     STM32F411

#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB1 , 2,  0) \
    TIMER_PIN_MAP( 1, PB8 , 1,  0) \
    TIMER_PIN_MAP( 2, PA0 , 1,  0) \
    TIMER_PIN_MAP( 3, PB10, 1,  0) \
    TIMER_PIN_MAP( 4, PB7 , 1,  0)
#define MOTOR1_PIN           PB8
#define MOTOR2_PIN           PA0
#define MOTOR3_PIN           PB10
#define MOTOR4_PIN           PB7
#define LED_STRIP_PIN        PB1

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_ACC_SPI_MPU6500
#define USE_GYRO_SPI_MPU6500
#define USE_ACC_SPI_ICM20689
#define USE_GYRO_SPI_ICM20689
#define USE_ACCGYRO_BMI270
#define USE_GYRO_SPI_ICM42605
#define USE_GYRO_SPI_ICM42688P
#define USE_ACC_SPI_ICM42605
#define USE_ACC_SPI_ICM42688P
#define USE_FLASH
#define USE_FLASH_W25Q128FV
#define USE_MAX7456
#define USE_RX_SPI
#define USE_RX_EXPRESSLRS
// #define USE_RX_EXPRESSLRS_TELEMETRY
#define USE_RX_SX1280

#define USE_VCP
#define USE_FLASHFS
#define USE_FLASH_M25P16    // 16MB Micron M25P16 driver; drives all unless QSPI
#define USE_OSD

#define USE_LED
#define LED0_PIN             PC14
#define USE_LED_STRIP
#define USE_BEEPER
#define BEEPER_PIN           PA14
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

#define MPU_INT_EXTI         PB6

#define ACC_MPU6000_ALIGN        CW0_DEG
#define GYRO_MPU6000_ALIGN       CW0_DEG
#define MPU6000_CS_PIN           PA4
#define MPU6000_SPI_BUS          SPIDEV_1

#define ACC_MPU6500_ALIGN        CW0_DEG
#define GYRO_MPU6500_ALIGN       CW0_DEG
#define MPU6500_CS_PIN           PA4
#define MPU6500_SPI_BUS          SPIDEV_1

#define ACC_ICM20689_ALIGN       CW0_DEG
#define GYRO_ICM20689_ALIGN      CW0_DEG
#define ICM20689_CS_PIN          PA4
#define ICM20689_SPI_BUS         SPIDEV_1

#define ACC_ICM42688P_ALIGN      CW0_DEG
#define GYRO_ICM42688P_ALIGN     CW0_DEG
#define ACC_ICM42605_ALIGN       CW0_DEG
#define GYRO_ICM42605_ALIGN      CW0_DEG
#define ICM42688P_CS_PIN         PA4
#define ICM42688P_SPI_BUS        SPIDEV_1
#define ICM42605_CS_PIN          PA4
#define ICM42605_SPI_BUS         SPIDEV_1

#define ACC_BMI270_ALIGN         CW0_DEG
#define GYRO_BMI270_ALIGN        CW0_DEG
#define BMI270_CS_PIN            PA4
#define BMI270_SPI_BUS           SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN         PA9
#define UART1_RX_PIN         PA10
#define USE_UART2
#define UART2_TX_PIN         PA2
#define UART2_RX_PIN         PA3
#define SERIAL_PORT_COUNT 3

#define RX_SPI_DEFAULT_PROTOCOL         RX_SPI_EXPRESSLRS
#define RX_SPI_CS_PIN        PA15
#define RX_SPI_EXTI_PIN      PC13
#define RX_SPI_BIND_PIN      PB2
#define RX_SPI_LED_PIN       PC15
#define RX_EXPRESSLRS_SPI_RESET_PIN PB9
#define RX_EXPRESSLRS_SPI_BUSY_PIN PA13
#define RX_SPI_INSTANCE SPI3
#define RX_SPI_LED_INVERTED
#define RX_EXPRESSLRS_TIMER_INSTANCE    TIM5


#define FLASH_CS_PIN         PA8
#define FLASH_SPI_INSTANCE SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PB12
#define MAX7456_SPI_INSTANCE SPI2

#define USE_ADC
#define VBAT_ADC_PIN PA1
#define CURRENT_METER_ADC_PIN PB0
#define ADC1_DMA_OPT        0
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 165

#define ENABLE_DSHOT_DMAR false


#define DEFAULT_RX_FEATURE     FEATURE_RX_SPI
