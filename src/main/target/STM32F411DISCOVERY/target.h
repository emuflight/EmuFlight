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

#pragma once

#define FC_TARGET_MCU     STM32F411
#define BOARD_NAME        STM32F411DISCOVERY
#define MANUFACTURER_ID   STMI
#define USBD_PRODUCT_STRING     "DISCF411"

#define USE_SENSOR_NAMES

#define LED0_PIN                PD15 // Blue
#define LED1_PIN                PD13 // Orange

#define USE_BEEPER
#define BEEPER_PIN              PD12 // Green LED
#define BEEPER_PWM_HZ           2000 // Beeper PWM frequency in Hz

// Gyro
#define USE_SPI
#define USE_SPI_DEVICE_1

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_GYRO

#define USE_GYRO_L3GD20
#define L3GD20_SPI              SPI1
#define L3GD20_CS_PIN           PE3
#define GYRO_L3GD20_ALIGN       CW180_DEG

// Acc
#define USE_ACC

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB6
#define I2C1_SDA_PIN            PB9

#define MPU_I2C_INSTANCE        (I2CDEV_1)
#define USE_ACC_LSM303DLHC
#define ACC_1_ALIGN             CW0_DEG

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883

// Serial
#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PA9

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA15

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define SERIAL_PORT_COUNT       4 // VCP, USART1, USART2, USART6

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS

// ADC
#define USE_ADC
#define VBAT_ADC_PIN            PC1
#define CURRENT_METER_ADC_PIN   PC2

#define ESCSERIAL_TIMER_TX_PIN  PB8

#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC

// Buses & Timers
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB8 , 1,  0) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PD12 , 1,  0) /* BEEPER OUT */ \
    TIMER_PIN_MAP( 2, PB1 , 2,  0) /* S1_OUT */ \
    TIMER_PIN_MAP( 3, PB0 , 2,  0) /* S2_OUT */ \
    TIMER_PIN_MAP( 4, PA2 , 1,  0) /* S3_OUT */ \
    TIMER_PIN_MAP( 5, PA3 , 1,  1) /* S4_OUT */ \
    TIMER_PIN_MAP( 6, PA10 , 1,  1) /* S5_OUT */ \
    TIMER_PIN_MAP( 7, PA8 , 1,  1) /* S6_OUT */

#define MOTOR1_PIN              PB1
#define MOTOR2_PIN              PB0
#define MOTOR3_PIN              PA2
#define MOTOR4_PIN              PA3
#define MOTOR5_PIN              PA10
#define MOTOR6_PIN              PA8
#define RX_PPM_PIN              PB8
#define LED_STRIP_PIN           PB8

