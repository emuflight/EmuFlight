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

#define BOARD_NAME        ALIENFLIGHTNGF7_ELRS
#define MANUFACTURER_ID   AFNG
#define FC_TARGET_MCU     STM32F7X2

// ELRS timer is TIM2: TIM5 carries M5 (PA0) and M7 (PA1), and one timer has one time base.
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA8 , 1,  1) \
    TIMER_PIN_MAP( 1, PC6 , 2,  0) \
    TIMER_PIN_MAP( 2, PC7 , 1,  0) \
    TIMER_PIN_MAP( 3, PB14, 2,  1) \
    TIMER_PIN_MAP( 4, PB0 , 2,  0) \
    TIMER_PIN_MAP( 5, PA0 , 2,  0) \
    TIMER_PIN_MAP( 6, PC8 , 2,  1) \
    TIMER_PIN_MAP( 7, PA1 , 2,  0) \
    TIMER_PIN_MAP( 8, PC9 , 2,  0)
#define MOTOR1_PIN           PC6
#define MOTOR2_PIN           PC7
#define MOTOR3_PIN           PB14
#define MOTOR4_PIN           PB0
#define MOTOR5_PIN           PA0
#define MOTOR6_PIN           PC8
#define MOTOR7_PIN           PA1
#define MOTOR8_PIN           PC9
#define RX_PPM_PIN           PA8
#define LED_STRIP_PIN        PA8

#define USE_GYRO
#define USE_GYRO_SPI_MPU9250
#define USE_ACC
#define USE_ACC_SPI_MPU9250
#define USE_GYRO_SPI_MPU6500
#define USE_ACC_SPI_MPU6500
#define USE_GYRO_SPI_ICM20602
#define USE_ACC_SPI_ICM20602
#define USE_MAX7456
#define USE_SDCARD
#define USE_RX_SPI
#define USE_RX_EXPRESSLRS
// #define USE_RX_EXPRESSLRS_TELEMETRY
#define USE_RX_SX1280
#define USE_SDCARD_SPI

#define USE_VCP
#define USE_OSD

#define USE_LED
#define LED0_PIN             PC12
#define LED1_PIN             PD2
#define USE_LED_STRIP
#define USE_BEEPER
#define BEEPER_PIN           PC13
#define BEEPER_INVERTED

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN         PA5
#define SPI1_SDI_PIN        PA6
#define SPI1_SDO_PIN        PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN         PB13
#define SPI2_SDI_PIN        PC2
#define SPI2_SDO_PIN        PC3
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN         PB3
#define SPI3_SDI_PIN        PB4
#define SPI3_SDO_PIN        PB5

#define USE_SPI_GYRO
#define USE_EXTI
#define USE_GYRO_EXTI

#define USE_MPU_DATA_READY_SIGNAL

#define MPU_INT_EXTI         PC14

#define ACC_MPU9250_ALIGN        CW270_DEG
#define GYRO_MPU9250_ALIGN       CW270_DEG
#define MPU9250_CS_PIN           PA4
#define MPU9250_SPI_BUS          SPIDEV_1

// ICM2060x detected by MPU6500 driver
#define ACC_MPU6500_ALIGN        CW270_DEG
#define GYRO_MPU6500_ALIGN       CW270_DEG
#define MPU6500_CS_PIN           PA4
#define MPU6500_SPI_BUS          SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN         PA9
#define UART1_RX_PIN         PA10
#define USE_UART2
#define UART2_TX_PIN         PA2
#define UART2_RX_PIN         PA3
#define USE_UART4
#define UART4_TX_PIN         PC10
#define UART4_RX_PIN         PC11
#define SERIAL_PORT_COUNT 4

#define RX_SPI_DEFAULT_PROTOCOL         RX_SPI_EXPRESSLRS
#define RX_SPI_CS_PIN        PA15
#define RX_SPI_EXTI_PIN      PB15
#define RX_SPI_BIND_PIN      PB2
#define RX_SPI_LED_PIN       PB9
#define RX_EXPRESSLRS_SPI_RESET_PIN PB6
#define RX_EXPRESSLRS_SPI_BUSY_PIN PB7
#define RX_SPI_INSTANCE SPI3
#define RX_EXPRESSLRS_TIMER_INSTANCE    TIM2


#define SDCARD_SPI_CS_PIN    PB10
#define SDCARD_SPI_INSTANCE SPI2
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER     4
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256
#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT
#define SDCARD_DETECT_INVERTED

#define MAX7456_SPI_CS_PIN   PB12
#define MAX7456_SPI_INSTANCE SPI3

#define USE_ADC
#define VBAT_ADC_PIN PC0
#define CURRENT_METER_ADC_PIN PC1
#define RSSI_ADC_PIN PC4
#define ADC1_DMA_OPT        0
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC

#define ENABLE_DSHOT_DMAR true


#define DEFAULT_RX_FEATURE     FEATURE_RX_SPI

#define SDCARD_DETECT_PIN    PB11
