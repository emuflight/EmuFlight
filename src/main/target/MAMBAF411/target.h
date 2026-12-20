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
#define BOARD_NAME        MAMBAF411
#define MANUFACTURER_ID   DIAT
#define TARGET_BOARD_IDENTIFIER "MB41"
#define USBD_PRODUCT_STRING     "MAMBA411"

// ******* LEDs and BEEPER ********

#define LED0_PIN                PC13
#define LED1_PIN                PC14

#define USE_BEEPER
#define BEEPER_PIN              PB2
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true

// ******* INVERTER PIN ********

#define INVERTER_PIN_UART1      PB10

// ******* GYRO and ACC ********

#define USE_EXTI
#define MPU_INT_EXTI            PB0
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO

#define USE_ACC

#define MPU6000_CS_PIN           PA4
#define MPU6000_SPI_BUS     SPIDEV_1

#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW180_DEG

#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW180_DEG

// ******* OSD ********

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12

// ******* SERIAL ********

#define USE_VCP

#define USE_UART1
#define UART1_TX_PIN            PA9
#define UART1_RX_PIN            PA10

#define USE_UART2
#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PA3

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       5 //VCP, USART1, USART2, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PB9  // (HARDARE=0,PPM)

// ******* SPI ********

#define USE_SPI

#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

// ******* ADC ********

#define USE_ADC
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define ADC_INSTANCE            ADC1  // Default added
#define ADC1_DMA_OPT 1
#define VBAT_ADC_PIN            PA0
#define RSSI_ADC_PIN            PB1
#define CURRENT_METER_ADC_PIN   PA1

// ******* FEATURES ********

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_UART           SERIAL_PORT_USART1
#define SERIALRX_PROVIDER       SERIALRX_SBUS

#define DEFAULT_FEATURES                (FEATURE_SOFTSERIAL)
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC


//DEF_TIM(TIM3,   CH2,  PB5,  TIM_USE_ANY,   0, 0 ), // FC CAM – DMA1_ST5
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB9 , 2, -1) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PB3 , 1,  0) /* S1_OUT - DMA1_ST6_CH3 */ \
    TIMER_PIN_MAP( 2, PB4 , 1,  0) /* S2_OUT - DMA1_ST4_CH5 */ \
    TIMER_PIN_MAP( 3, PB6 , 1,  0) /* S3_OUT - DMA1_ST0_CH2 */ \
    TIMER_PIN_MAP( 4, PB7 , 1,  0) /* S4_OUT - DMA1_ST3_CH2 */ \
    TIMER_PIN_MAP( 5, PA15 , 1,  0) /* S5_OUT - DMA1_ST5_CH3 */ \
    TIMER_PIN_MAP( 6, PB8 , 2, -1) /* S6_OUT - DMA NONE */ \
    TIMER_PIN_MAP( 7, PA8 , 1,  0) /* LED_STRIP - DMA2_ST3_CH6 */

#define MOTOR1_PIN              PB3
#define MOTOR2_PIN              PB4
#define MOTOR3_PIN              PB6
#define MOTOR4_PIN              PB7
#define RX_PPM_PIN              PB9
#define LED_STRIP_PIN           PA8
