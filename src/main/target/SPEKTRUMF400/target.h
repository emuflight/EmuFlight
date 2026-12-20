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

#define FC_TARGET_MCU     STM32F446
#define BOARD_NAME        SPEKTRUMF400
#define TARGET_BOARD_IDENTIFIER "SKF4"

#define USBD_PRODUCT_STRING "SpektrumF400"

#define LED0_PIN                PA15
#define LED1_PIN                PC8

#define USE_BEEPER
#define BEEPER_PIN              PC2
#define BEEPER_INVERTED

#define USE_SPI

#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN PA4
#define SPI1_SCK_PIN PA5
#define SPI1_SDI_PIN  PA6
#define SPI1_SDO_PIN  PA7

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN PB12
#define SPI2_SCK_PIN PB13
#define SPI2_SDI_PIN  PB14
#define SPI2_SDO_PIN  PB15

//#define USE_FLASHFS
//#define USE_FLASH_M25P16

//#define FLASH_CS_PIN            PB12
//#define FLASH_SPI_INSTANCE      SPI2

#define USE_GYRO
#define USE_GYRO_SPI_MPU6500
#define USE_GYRO_SPI_MPU9250
#define GYRO_MPU9250_ALIGN CW270_DEG

#define USE_ACC
#define USE_ACC_SPI_MPU6500
#define USE_ACC_SPI_MPU9250
#define ACC_MPU9250_ALIGN CW270_DEG

#define MPU9250_CS_PIN          PB12
#define MPU9250_SPI_BUS    SPIDEV_2

#define MPU6500_CS_PIN          PB12
#define MPU6500_SPI_BUS    SPIDEV_2

#define USE_EXTI
#define MPU_INT_EXTI PC13
#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define USE_VCP

#define USE_UART1
#define UART1_TX_PIN            PA9
#define UART1_RX_PIN            PA10

#define USE_UART2
#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PA3

#define USE_UART3
#define UART3_RX_PIN            PC11
#define UART3_TX_PIN            PC10

#define USE_UART4
#define UART4_RX_PIN            PA1
#define UART4_TX_PIN            PA0

#define USE_UART5
//#define UART5_RX_PIN PC12     // XXX ???
#define UART5_TX_PIN            PC12

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       8

#define ESCSERIAL_TIMER_TX_PIN  PB8

#define USE_I2C

#define USE_I2C_DEVICE_1
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB9

#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            NONE // PB10, Shared with UART3_TX
#define I2C2_SDA_PIN            NONE // PB11, Shared with UART3_RX

#define I2C_DEVICE              (I2CDEV_1)

#define USE_ADC
#define ADC_INSTANCE            ADC1
#define VBAT_ADC_PIN            PC0
#define CURRENT_METER_ADC_PIN   PC3

#define SYSTEM_HSE_MHZ         12


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB1 , 2,  0) /* pin 27 - M1 - DMA1_ST2 */ \
    TIMER_PIN_MAP( 1, PB0 , 2,  0) /* pin 26 - M2 - DMA1_ST7 */ \
    TIMER_PIN_MAP( 2, PB5 , 1,  0) /* pin 57 - M3 - DMA1_ST5 */ \
    TIMER_PIN_MAP( 3, PB4 , 1,  0) /* pin 56 - M4 - DMA1_ST4 */ \
    TIMER_PIN_MAP( 4, PC6 , 2,  0) /* LED_STRIP - DMA2_ST2 */ \
    TIMER_PIN_MAP( 5, PA9 , 1,  0) /* UART1_TX T1C2 */ \
    TIMER_PIN_MAP( 6, PA10 , 1,  0) /* UART1_RX T1C3 */ \
    TIMER_PIN_MAP( 7, PA2 , 1,  0) /* UART2_TX T5C3,T9C1,T2C3 */ \
    TIMER_PIN_MAP( 8, PA3 , 3, -1) /* UART2_RX T5C4,T9C2,T2C4 */ \
    TIMER_PIN_MAP( 9, PA0 , 2,  0) /* UART4_TX T5C1 */ \
    TIMER_PIN_MAP( 10, PA1 , 2,  0) /* UART4_RX T5C2,T2C2 */

#define MOTOR1_PIN              PB1
#define MOTOR2_PIN              PB0
#define MOTOR3_PIN              PB5
#define MOTOR4_PIN              PB4
#define LED_STRIP_PIN           PC6
