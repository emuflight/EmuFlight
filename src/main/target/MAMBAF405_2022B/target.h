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
 
#pragma once

#define FC_TARGET_MCU     STM32F405
#define BOARD_NAME        MAMBAF405_2022B
#define MANUFACTURER_ID   DIAT
#define TARGET_BOARD_IDENTIFIER "DIAT"
#define USBD_PRODUCT_STRING "MAMBAF405_2022B"

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_ACC_SPI_MPU6500
#define USE_GYRO_SPI_MPU6500
#define USE_GYRO_SPI_ICM42688P
#define USE_ACC_SPI_ICM42688P
#define USE_BARO_DPS310
#define USE_FLASH
#define USE_FLASH_M25P16
#define USE_MAX7456
#define USE_BARO
#define USE_ADC
#define USE_SPI_GYRO

#define USE_VCP
#define USE_FLASHFS
#define USE_OSD

#define USE_LED
#define LED0_PIN             PC15
#define LED1_PIN             PC14
#define LED_STRIP_PIN        PB3
#define USE_BEEPER
#define BEEPER_PIN           PC13
#define BEEPER_INVERTED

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

#define USE_EXTI
#define USE_MPU_DATA_READY_SIGNAL

#define MPU_INT_EXTI               PC4

#define ACC_MPU6000_ALIGN          CW270_DEG
#define GYRO_MPU6000_ALIGN         CW270_DEG
#define MPU6000_CS_PIN             PA4
#define MPU6000_SPI_BUS       SPIDEV_1

#define ACC_MPU6500_ALIGN          CW270_DEG
#define GYRO_MPU6500_ALIGN         CW270_DEG
#define MPU6500_CS_PIN             PA4
#define MPU6500_SPI_BUS       SPIDEV_1

#define ACC_ICM42688P_ALIGN        CW270_DEG
#define GYRO_ICM42688P_ALIGN       CW270_DEG
#define ICM42688P_CS_PIN           PA4
#define ICM42688P_SPI_BUS     SPIDEV_1

#define MAG_I2C_INSTANCE (I2CDEV_1)
#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE        (I2CDEV_1)
#define MAG_I2C_INSTANCE (I2CDEV_1)
#define BARO_I2C_INSTANCE (I2CDEV_1)
#define I2C1_SCL_PIN PB8
#define I2C1_SDA_PIN PB9
// notice - this file was programmatically generated and likely needs MAG/BARO manually added and/or verified.

#define FLASH_CS_PIN         PA15
#define FLASH_SPI_INSTANCE   SPI3
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PB12
#define MAX7456_SPI_INSTANCE SPI2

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
#define INVERTER_PIN_UART1   PC0
#define SERIAL_PORT_COUNT 7
// notice - UART/USART were programmatically generated

#define VBAT_ADC_PIN PC1
#define CURRENT_METER_ADC_PIN PC3
#define ADC3_DMA_OPT 0
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 183
#define ADC_INSTANCE ADC3
// notice - DMA conversion were programmatically generated and may be incomplete.

#define ENABLE_DSHOT_DMAR true

#define PINIO1_PIN           PC2
#define PINIO2_PIN           PC5
#define PINIO1_CONFIG 129
#define PINIO2_CONFIG 129
#define PINIO1_BOX 0
#define PINIO2_BOX 40
// notice - this file was programmatically generated and may not have accounted for any config instance of "#define TLM_INVERTED ON", etc.

#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL

// PA9 and PA8 share DMA2 Stream 6 channel 0 on option 0; PA9 uses option 1 (DMA2 Stream 2) and PA8 uses option 1 (DMA2 Stream 1) and PC8 uses option 1 (DMA2 Stream 4) so motors 1 to 4 have their own streams and request channels with DShot burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB3 , 1,  0) /* LED_STRIP, */ \
    TIMER_PIN_MAP( 1, PB8 , 1,  0) /* baro/mag // no dps310 in EmuFlight, */ \
    TIMER_PIN_MAP( 2, PB9 , 2, -1) /* baro/mag // no dps310 in EmuFlight, */ \
    TIMER_PIN_MAP( 3, PA9 , 1,  1) /* M1 */ \
    TIMER_PIN_MAP( 4, PA8 , 1,  1) /* M2 */ \
    TIMER_PIN_MAP( 5, PC9 , 2,  0) /* M3 */ \
    TIMER_PIN_MAP( 6, PC8 , 2,  1) /* M4 */ \
    TIMER_PIN_MAP( 7, PB0 , 2,  0) /* M5 */ \
    TIMER_PIN_MAP( 8, PB1 , 2,  0) /* M6 */

#define MOTOR1_PIN              PA9
#define MOTOR2_PIN              PA8
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PC8
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB1

// notice - this file was programmatically generated and may be incomplete.
