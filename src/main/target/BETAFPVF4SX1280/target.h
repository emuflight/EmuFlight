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

#pragma once

#define FC_TARGET_MCU     STM32F411
#define BOARD_NAME        BETAFPVF4SX1280
#define MANUFACTURER_ID   BEFH

#define LED0_PIN                PC14

#define USE_TARGET_CONFIG

#define USE_BEEPER
#define BEEPER_PIN              PA14
#define BEEPER_INVERTED

// *************** Gyro & ACC **********************
#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_EXTI
#define USE_GYRO_EXTI
#define GYRO_1_EXTI_PIN         PB6
#define MPU_INT_EXTI            PB6
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_ACC
#define USE_GYRO_SPI_ICM20689
#define USE_ACC_SPI_ICM20689
#define USE_GYRO_SPI_MPU6000
#define USE_ACC_SPI_MPU6000
#define USE_ACCGYRO_BMI270

#define ICM20689_CS_PIN         PA4
#define ICM20689_SPI_BUS        SPIDEV_1
#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS         SPIDEV_1
#define BMI270_CS_PIN           PA4
#define BMI270_SPI_BUS          SPIDEV_1

#define GYRO_ICM20689_ALIGN     CW90_DEG
#define ACC_ICM20689_ALIGN      CW90_DEG
#define GYRO_MPU6000_ALIGN      CW90_DEG
#define ACC_MPU6000_ALIGN       CW90_DEG
#define GYRO_BMI270_ALIGN       CW90_DEG
#define ACC_BMI270_ALIGN        CW90_DEG

// *************** OSD *****************************
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12

#define USE_SMARTAUDIO_NOPULLDOWN

// *************** ExpressLRS SX1280 on SPI3 ******
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define USE_RX_SPI
#define USE_RX_EXPRESSLRS
#define USE_RX_SX1280
#define RX_SPI_INSTANCE                 SPI3
#define RX_SPI_CS_PIN                   PA15
#define RX_SPI_EXTI_PIN                 PC13
#define RX_SPI_BIND_PIN                 PB2
#define RX_SPI_LED_PIN                  PC15
#define RX_SPI_LED_INVERTED
#define RX_EXPRESSLRS_SPI_RESET_PIN     PB9
#define RX_EXPRESSLRS_SPI_BUSY_PIN      PA13
// TIM5 has no motor or LED; its table entry below enables the timer clock
#define RX_EXPRESSLRS_TIMER_INSTANCE    TIM5
#define RX_SPI_DEFAULT_PROTOCOL         RX_SPI_EXPRESSLRS
#define DEFAULT_RX_FEATURE              FEATURE_RX_SPI

// *************** UART *****************************
#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_SOFTSERIAL1
#define SOFTSERIAL1_RX_PIN     PA8
#define SOFTSERIAL1_TX_PIN     PA8

#define SERIAL_PORT_COUNT       4

// *************** ADC *****************************
#define USE_ADC
#define ADC1_DMA_OPT            0
#define VBAT_ADC_PIN            PA1
#define CURRENT_METER_ADC_PIN   PB0
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE     800

#define DEFAULT_FEATURES                (FEATURE_SOFTSERIAL)

// M5 and M6 stay NONE by default; PA8 serves soft serial. Their timer rows allow `resource MOTOR 5|6`, which needs burst (TIM1, DMA2 Stream6)
#define ENABLE_DSHOT_DMAR               true

#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB8 , 1,  0) /* M1 */ \
    TIMER_PIN_MAP( 1, PA0 , 1,  0) /* M2 */ \
    TIMER_PIN_MAP( 2, PB10, 1,  0) /* M3 */ \
    TIMER_PIN_MAP( 3, PB7 , 1,  0) /* M4 */ \
    TIMER_PIN_MAP( 4, PA8 , 1,  0) /* M5 */ \
    TIMER_PIN_MAP( 5, PA10, 1,  0) /* M6 */ \
    TIMER_PIN_MAP( 6, PB1 , 2,  0) /* LED */ \
    TIMER_PIN_MAP( 7, PA1 , 2, -1) /* TIM5 clock enable for the ELRS timer; PA1 stays ADC */

#define MOTOR1_PIN              PB8
#define MOTOR2_PIN              PA0
#define MOTOR3_PIN              PB10
#define MOTOR4_PIN              PB7
#define LED_STRIP_PIN           PB1
