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

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        FPVCYCLEF710
#define MANUFACTURER_ID   TURC
#define TARGET_BOARD_IDENTIFIER "TURC"
#define USBD_PRODUCT_STRING  "FPVCYCLE F710"

#define ENABLE_DSHOT_DMAR       true
#define LED0_PIN                PB14
#define LED1_PIN                PB15

#define CAMERA_CONTROL_PIN      PB3 // PB3 is TIM2 CH2 only; TIM2 also drives LED strip PA15 and motor 7 PA3, so no mapping row

#define USE_BEEPER
#define BEEPER_PIN              PB2
#define BEEPER_INVERTED

#define USE_ACC
#define USE_GYRO
#define USE_EXTI
#define USE_MPU_DATA_READY_SIGNAL
#define USE_ACC_MPU6000
#define USE_ACC_SPI_MPU6000
#define USE_GYRO_MPU6000
#define USE_GYRO_SPI_MPU6000

#define MPU_INT_EXTI            PC4
#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1
#define GYRO_MPU6000_ALIGN      CW270_DEG_FLIP
#define ACC_MPU6000_ALIGN       CW270_DEG_FLIP

#define USE_BARO
#define USE_BARO_MS5611

#define USE_MAG
#define USE_MAG_HMC5883

#define USE_VCP
#define USE_UART1
#define USE_UART3
#define USE_UART4
#define USE_UART5

#define UART1_TX_PIN            PA9
#define UART1_RX_PIN            PA10

#define UART3_TX_PIN            PB10
#define UART3_RX_PIN            PB11

#define UART4_TX_PIN            PC10
#define UART4_RX_PIN            PC11

#define UART5_TX_PIN            PC12
#define UART5_RX_PIN            PD2

#define UART6_TX_PIN            PC6
#define UART6_RX_PIN            PC7

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       8

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              I2CDEV_1
#define I2C1_SCL_PIN            PB6
#define I2C1_SDA_PIN            PB9

#define USE_SPI
#define USE_SPI_DEVICE_1 //GYRO/ACC
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2 //MAX7456
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PC2
#define SPI2_SDO_PIN            PC1

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PC3

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            PB12
#define FLASH_SPI_INSTANCE      SPI2

#define USE_ADC
//#define ADC_INSTANCE                        ADC1

#define VBAT_ADC_PIN                        PC0
#define CURRENT_METER_ADC_PIN               PA2
#define RSSI_ADC_PIN                        PB1

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define USE_OSD
#define USE_LED_STRIP

#define DEFAULT_RX_FEATURE                  FEATURE_RX_SERIAL
#define SERIALRX_UART                       SERIAL_PORT_USART2
#define SERIALRX_PROVIDER                   SERIALRX_SBUS

#define USE_SERIAL_4WAY_BLHELI_INTERFACE


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA15 , 1,  0) /* PPM&SBUS */ \
    TIMER_PIN_MAP( 1, PB8 , 1,  0) /* S1 */ \
    TIMER_PIN_MAP( 2, PB7 , 1,  0) /* S2 */ \
    TIMER_PIN_MAP( 3, PB5 , 1,  0) /* S3 */ \
    TIMER_PIN_MAP( 4, PB4 , 1,  0) /* S4 */ \
    TIMER_PIN_MAP( 5, PA0 , 2,  0) /* S5 */ \
    TIMER_PIN_MAP( 6, PA1 , 2,  0) /* S6 */ \
    TIMER_PIN_MAP( 7, PA3 , 1,  1) /* S7 */ \
    TIMER_PIN_MAP( 8, PB0 , 1,  1) /* S8 */ \
    TIMER_PIN_MAP( 9, PB14 , 3, -1) /* led1 */ \
    TIMER_PIN_MAP( 10, PB15 , 3, -1) /* led2 */

#define MOTOR1_PIN              PB8
#define MOTOR2_PIN              PB7
#define MOTOR3_PIN              PB5
#define MOTOR4_PIN              PB4
#define MOTOR5_PIN              PA0
#define MOTOR6_PIN              PA1
#define MOTOR7_PIN              PA3
#define MOTOR8_PIN              PB0
#define LED_STRIP_PIN           PA15
