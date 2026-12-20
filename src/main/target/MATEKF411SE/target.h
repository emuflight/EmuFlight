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
#define BOARD_NAME        MATEKF411SE
#define MANUFACTURER_ID   MTKS
#define TARGET_BOARD_IDENTIFIER "MK41"
#define USBD_PRODUCT_STRING     "MatekF411SE"

#define LED0_PIN                PC13
#define LED1_PIN                PC14

#define USE_LED_STRIP

#define USE_BEEPER
#define BEEPER_PIN              PB2
#define BEEPER_INVERTED

// *************** Gyro & ACC **********************
#define USE_SPI
#define USE_SPI_DEVICE_1

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1

#define MPU6500_CS_PIN          PA4
#define MPU6500_SPI_BUS    SPIDEV_1

#define USE_EXTI
#define MPU_INT_EXTI            PA14
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW180_DEG
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW180_DEG

#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN      CW180_DEG
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN       CW180_DEG

// *************** Baro **************************
#define USE_I2C

#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB6        // SCL pad
#define I2C1_SDA_PIN            PB7        // SDA pad
#define BARO_I2C_INSTANCE       (I2CDEV_1)

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define USE_BARO_BMP085

// *************** UART *****************************
#define USE_VCP
#define USB_DETECT_PIN          PC15
#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN            PB3
#define UART1_TX_PIN            PA15

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_SOFTSERIAL1
#define SOFTSERIAL1_RX_PIN  NONE
#define SOFTSERIAL1_TX_PIN  PB9

#define USE_SOFTSERIAL2
#define SOFTSERIAL2_RX_PIN  NONE
#define SOFTSERIAL2_TX_PIN  PA2 //shared pad with UART2_TX

#define SERIAL_PORT_COUNT       5

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART2

// *************** OSD *****************************
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12

// *************** ADC *****************************
#define USE_ADC
#define ADC1_DMA_OPT 1
#define VBAT_ADC_PIN            PB0
#define CURRENT_METER_ADC_PIN   PB1
#define RSSI_ADC_PIN            PA0

#define CAMERA_CONTROL_PIN  PA1

#define USE_PINIO
#define USE_PINIOBOX
#define PINIO1_PIN              PA13 //VTX switch
#define USE_TARGET_CONFIG

#define DEFAULT_FEATURES                (FEATURE_SOFTSERIAL)
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA3 , 3, -1) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PB4 , 1,  0) /* S1_OUT */ \
    TIMER_PIN_MAP( 2, PB5 , 1,  0) /* S2_OUT */ \
    TIMER_PIN_MAP( 3, PA8 , 1,  1) /* S3_OUT */ \
    TIMER_PIN_MAP( 4, PA9 , 1,  1) /* S4_OUT */ \
    TIMER_PIN_MAP( 5, PA10 , 1,  1) /* S5 */ \
    TIMER_PIN_MAP( 6, PB8 , 1,  0) /* S6 */ \
    TIMER_PIN_MAP( 7, PA1 , 2,  0) /* RSSI ADC pad */ \
    TIMER_PIN_MAP( 8, PA2 , 3, -1) /* TX2 */ \
    TIMER_PIN_MAP( 9, PB9 , 2, -1) /* SOFTSERIAL1 */ \
    TIMER_PIN_MAP( 10, PB10 , 1,  0) /* LED STRIP */

#define MOTOR1_PIN              PB4
#define MOTOR2_PIN              PB5
#define MOTOR3_PIN              PA8
#define MOTOR4_PIN              PA9
#define MOTOR5_PIN              PA10
#define MOTOR6_PIN              PB8
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PB10
