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
// Commit: d84474d + 1 file changed, 24 deletions(-)

#pragma once

#define BOARD_NAME STELLARF4
#define MANUFACTURER_ID STBE
#define FC_TARGET_MCU STM32F405

#define USE_ACC
#define USE_BARO
#define USE_FLASH
#define USE_GYRO
#define USE_ACCGYRO_BMI270
#define USE_BARO_BMP280
#define USE_BARO_DPS310
#define USE_FLASH_M25P16
#define USE_MAX7456

#define USE_VCP
#define USE_FLASHFS
#define USE_FLASH_M25P16    // 16MB Micron M25P16 driver; drives all unless QSPI
#define USE_OSD

#define USE_LED
#define LED0_PIN PC8
#define USE_BEEPER
#define BEEPER_PIN PC5
#define BEEPER_INVERTED

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN PA5
#define SPI1_SDI_PIN         PA6
#define SPI1_SDO_PIN         PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN PB13
#define SPI2_SDI_PIN         PB14
#define SPI2_SDO_PIN         PB15
#define USE_SPI_DEVICE_3

#define USE_EXTI
#define USE_GYRO_EXTI

#define MPU_INT_EXTI         PC4

#define USE_SPI_GYRO
#define ACC_BMI270_ALIGN         CW0_DEG
#define GYRO_BMI270_ALIGN        CW0_DEG
#define BMI270_CS_PIN            PA4
#define BMI270_SPI_BUS      SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN PA9
#define UART1_RX_PIN PA10
#define USE_UART2
#define UART2_TX_PIN PA2
#define UART2_RX_PIN PA3
#define USE_UART3
#define UART3_TX_PIN PC10
#define UART3_RX_PIN PC11
#define USE_UART4
#define UART4_TX_PIN PA0
#define UART4_RX_PIN PA1
#define USE_UART5
#define UART5_TX_PIN PC12
#define UART5_RX_PIN PD2
#define USE_UART6
#define UART6_TX_PIN PC6
#define UART6_RX_PIN PC7
#define SERIALRX_UART SERIAL_PORT_USART2
#define SERIAL_PORT_COUNT 7

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C_DEVICE_2      (I2CDEV_2)
#define MAG_I2C_INSTANCE (I2CDEV_2)
#define BARO_I2C_INSTANCE (I2CDEV_2)
#define DASHBOARD_I2C_INSTANCE (I2CDEV_2)
#define I2C2_SCL_PIN PB10
#define I2C2_SDA_PIN PB11

#define FLASH_CS_PIN PA15
#define FLASH_SPI_INSTANCE SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN PB12
#define MAX7456_SPI_INSTANCE SPI2

#define USE_ADC
#define VBAT_ADC_PIN PC0
#define CURRENT_METER_ADC_PIN PC1
#define RSSI_ADC_PIN PC2
#define ADC1_DMA_OPT 0
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 188

#define ENABLE_DSHOT_DMAR true

#define PINIO1_PIN PC3
#define PINIO1_BOX 40

#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL

// PC9 stays on TIM8 CH4; TIM3 CH4 on PC9 would repeat the motor 6 output on PB1
// PB0 and PB8 share DMA1 Stream 7; with DShot burst off only one of them gets DMA
// PB9 sits on TIM4 CH4, which has no DMA request, so DShot cannot drive it with burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB6 , 1,  0) /* motor 1 */ \
    TIMER_PIN_MAP( 1, PB7 , 1,  0) /* motor 2 */ \
    TIMER_PIN_MAP( 2, PB8 , 1,  0) /* motor 3 */ \
    TIMER_PIN_MAP( 3, PB9 , 1, -1) /* motor 4 */ \
    TIMER_PIN_MAP( 4, PB0 , 2,  0) /* motor 5 */ \
    TIMER_PIN_MAP( 5, PB1 , 2,  0) /* motor 6 */ \
    TIMER_PIN_MAP( 6, PB5 , 1,  0) /* motor 7 */ \
    TIMER_PIN_MAP( 7, PB4 , 1,  0) /* motor 8 */ \
    TIMER_PIN_MAP( 8, PA8 , 1,  0) /* servo 1 */ \
    TIMER_PIN_MAP( 9, PA3 , 2,  0) /* ppm RX_PPM_PIN */ \
    TIMER_PIN_MAP( 10, PB3 , 1,  0) /* could not determine TIM_USE_xxxxx - please check */ \
    TIMER_PIN_MAP( 11, PC9 , 2,  0) /* servo 2 */

#define MOTOR1_PIN              PB6
#define MOTOR2_PIN              PB7
#define MOTOR3_PIN              PB8
#define MOTOR4_PIN              PB9
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB1
#define MOTOR7_PIN              PB5
#define MOTOR8_PIN              PB4
#define RX_PPM_PIN              PA3

#define SERVO1_PIN            PA8
#define SERVO2_PIN            PC9
// notice - this file was programmatically generated and may be incomplete.
