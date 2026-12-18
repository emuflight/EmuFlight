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
// Commit: 0808fa2

#pragma once

#define TARGET_MANUFACTURER_IDENTIFIER "DIAT"
#define USBD_PRODUCT_STRING "MAMBAF722_2022A"

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        MAMBAF722_2022A
#define MANUFACTURER_ID   DIAT

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACCGYRO_BMI270
#define USE_FLASH
#define USE_FLASH_M25P16
#define USE_MAX7456
#define USE_BARO_DPS310
#define USE_BARO

#define USE_VCP
#define USE_FLASHFS
#define USE_FLASH_M25P16    // 16MB Micron M25P16 and others (ref: https://github.com/betaflight/betaflight/blob/master/src/main/drivers/flash_m25p16.c)
#define USE_OSD

#define USE_LED
#define LED0_PIN             PC15
#define LED1_PIN             PC14
#define LED_STRIP_PIN        PB3
#define USE_BEEPER
#define BEEPER_PIN           PB2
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

#define USE_SPI_GYRO
#define USE_EXTI // notice - REQUIRED when USE_GYRO_EXTI
#define USE_GYRO_EXTI

#define USE_MPU_DATA_READY_SIGNAL

#define GYRO_1_ALIGN CW180_DEG
#define ACC_1_ALIGN          CW180_DEG
#define GYRO_1_CS_PIN        PA4
#define GYRO_1_EXTI_PIN      PC4
#define GYRO_1_SPI_BUS SPIDEV_1
#define MPU_INT_EXTI         PC4

#define ACC_MPU6000_ALIGN         CW180_DEG
#define GYRO_MPU6000_ALIGN        CW180_DEG
#define MPU6000_CS_PIN            PA4
#define MPU6000_SPI_BUS      SPIDEV_1

#define ACC_BMI270_ALIGN         CW180_DEG
#define GYRO_BMI270_ALIGN        CW180_DEG
#define BMI270_CS_PIN            PA4
#define BMI270_SPI_BUS      SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN         PB6
#define UART1_RX_PIN         PB7
#define USE_UART2
#define UART2_TX_PIN         PA2
#define UART2_RX_PIN         PA3
#define USE_UART3
#define UART3_TX_PIN         PB10
#define UART3_RX_PIN         PB11
#define USE_UART4
#define UART4_TX_PIN         PA0
#define UART4_RX_PIN         PA1
#define USE_UART5
#define UART5_TX_PIN         PC12
#define UART5_RX_PIN         PD2
#define USE_UART6
#define UART6_TX_PIN         PC6
#define UART6_RX_PIN         PC7
#define SERIAL_PORT_COUNT 7

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE        (I2CDEV_1)
#define MAG_I2C_INSTANCE (I2CDEV_1)
#define BARO_I2C_INSTANCE (I2CDEV_1)
#define I2C1_SCL_PIN PB8
#define I2C1_SDA_PIN PB9

#define FLASH_CS_PIN         PA15
#define FLASH_SPI_INSTANCE SPI3
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PB12
#define MAX7456_SPI_INSTANCE SPI2

#define USE_ADC
#define VBAT_ADC_PIN PC1
#define CURRENT_METER_ADC_PIN PC3
#define ADC3_DMA_OPT        0
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 115
#define ADC_INSTANCE ADC3

#define ENABLE_DSHOT_DMAR true

#define PINIO1_PIN           PC2
#define PINIO2_PIN           PC0
#define PINIO1_BOX 0
#define PINIO2_BOX 40
#define PINIO1_CONFIG 129
#define PINIO2_CONFIG 129

#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL

// PA8 and PA9 share DMA2 Stream 6 on option 0; PA8 uses option 1 (DMA2 Stream 1) so motors 1 to 4 have their own streams with DShot burst off
// PA9 stays on option 0, which shares DMA2 Stream 6 channel 0 with TIM1 CH1 requests; its other option is DMA2 Stream 2, which SPI1 receive needs, so with DShot burst off it keeps option 0
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PC8 , 2,  1) /* motor 1 */ \
    TIMER_PIN_MAP( 1, PC9 , 2,  0) /* motor 2 */ \
    TIMER_PIN_MAP( 2, PA8 , 1,  1) /* motor 3 */ \
    TIMER_PIN_MAP( 3, PA9 , 1,  0) /* motor 4 */ \
    TIMER_PIN_MAP( 4, PB0 , 2,  0) /* motor 5 */ \
    TIMER_PIN_MAP( 5, PB1 , 2,  0) /* motor 6 */ \
    TIMER_PIN_MAP( 6, PA10 , 1,  0) /* motor 7 */ \
    TIMER_PIN_MAP( 7, PB4 , 1,  0) /* motor 8 */ \
    TIMER_PIN_MAP( 8, PB9 , 2, -1) \
    TIMER_PIN_MAP( 9, PB8 , 1,  0) \
    TIMER_PIN_MAP( 10, PB3 , 1,  0) /* led */

#define MOTOR1_PIN              PC8
#define MOTOR2_PIN              PC9
#define MOTOR3_PIN              PA8
#define MOTOR4_PIN              PA9
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB1
#define MOTOR7_PIN              PA10
#define MOTOR8_PIN              PB4

// notice - this file was programmatically generated and may be incomplete.
