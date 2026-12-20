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

#define FC_TARGET_MCU     STM32F405
#define BOARD_NAME        STM32F4DISCOVERY
#define MANUFACTURER_ID   STMI
#define TARGET_BOARD_IDENTIFIER "SDF4"
#define USBD_PRODUCT_STRING     "DISCF4"

//LEDs
#define LED0_PIN                PD12
#define LED1_PIN                PD13

#define LED0_INVERTED
#define LED1_INVERTED

// MPU6500 interrupt
#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL
//#define DEBUG_MPU_DATA_READY_INTERRUPT

#define MPU6500_CS_PIN          PC4
#define MPU6500_SPI_BUS    SPIDEV_1

// ACC section -- start
#define USE_ACC
#define USE_FAKE_ACC
#define USE_ACC_MPU6500
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN       CW180_DEG_FLIP
// ACC section -- end

// GYRO section -- start
#define USE_GYRO
#define USE_FAKE_GYRO
#define USE_GYRO_MPU6500
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN      CW180_DEG_FLIP
// GYRO section -- end

#define USE_VCP
#define USB_MSC_BUTTON_PIN      PA0
#define USB_DETECT_PIN          PA9
#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PB6

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART4
#define UART4_RX_PIN            PA1
#define UART4_TX_PIN            PA0

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define SERIAL_PORT_COUNT       6 //VCP, USART1, USART3, USART4, USART6

#define ESCSERIAL_TIMER_TX_PIN  PB9

//SPI
#define USE_SPI

#define USE_SPI_DEVICE_1

#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_SDCARD
#define SDCARD_SPI_INSTANCE             SPI2
#define SDCARD_SPI_CS_PIN               PD8
// SPI2 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER 4 // 5,5MHz


#define USE_ADC
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define VBAT_ADC_PIN            PC1
#define CURRENT_METER_ADC_PIN   PC2

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS


// PB9: the removed legacy table marked this pad TIMER_OUTPUT_INVERTED; the full table applies no inversion.
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB9 , 1, -1) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PB1 , 2,  0) /* S1_OUT - TIM3_UP - BURST */ \
    TIMER_PIN_MAP( 2, PB0 , 2,  0) /* S2_OUT - TIM3_UP - BURST */ \
    TIMER_PIN_MAP( 3, PA2 , 1,  0) /* S3_OUT - TIM2_UP - BURST */ \
    TIMER_PIN_MAP( 4, PA3 , 1,  1) /* S4_OUT - TIM2_UP - BURST */ \
    TIMER_PIN_MAP( 5, PA10 , 1,  1) /* S5_OUT - TIM1_UP - BURST */ \
    TIMER_PIN_MAP( 6, PA8 , 1,  1) /* S6_OUT - TIM1_UP - BURST */

#define MOTOR1_PIN              PB1
#define MOTOR2_PIN              PB0
#define MOTOR3_PIN              PA2
#define MOTOR4_PIN              PA3
#define MOTOR5_PIN              PA10
#define MOTOR6_PIN              PA8
#define RX_PPM_PIN              PB9
#define LED_STRIP_PIN           PB9
