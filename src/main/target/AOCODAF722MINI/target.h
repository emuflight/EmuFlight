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
 *
 * Prepared by Kaio
 */
#pragma once

//#define USE_TARGET_CONFIG

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        AOCODAF722MINI
#define MANUFACTURER_ID   SJET
#define TARGET_BOARD_IDENTIFIER "SBF7"
#define USBD_PRODUCT_STRING "AOCODAF722MINI"
#define TARGET_MANUFACTURER_IDENTIFIER "SJET"

#define LED0_PIN PA13

#define USE_BEEPER
#define BEEPER_PIN PC13
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR  true

#define USE_EXTI
#define MPU_INT_EXTI PC4
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6000_ALIGN      CW0_DEG
#define GYRO_MPU6500_ALIGN    CW0_DEG
#define MPU6000_CS_PIN          PB2
#define MPU6000_SPI_BUS    SPIDEV_1
#define MPU6500_CS_PIN         MPU6000_CS_PIN
#define MPU6500_SPI_BUS   MPU6000_SPI_BUS

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6000_1_ALIGN     CW0_DEG
#define ACC_MPU6500_ALIGN     CW0_DEG

#define USE_BARO
#define USE_BARO_BMP280
#define BARO_I2C_INSTANCE (I2CDEV_1)

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_I2C_INSTANCE (I2CDEV_1)

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE SPI2
#define MAX7456_SPI_CS_PIN PB12

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_SPI_INSTANCE SPI3
#define FLASH_CS_PIN PD2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN   PC14

#define USE_UART1
#define UART1_RX_PIN PA10
#define UART1_TX_PIN PA9

#define USE_UART2
#define UART2_RX_PIN PA3
#define UART2_TX_PIN PA2

#define USE_UART3
#define UART3_RX_PIN PB11
#define UART3_TX_PIN PB10

#define USE_UART4
#define UART4_RX_PIN PA1
#define UART4_TX_PIN PA0

#define USE_UART6
#define UART6_RX_PIN PC7
#define UART6_TX_PIN PC6

#define SERIAL_PORT_COUNT 6     //USB + 5 UARTS

//#define ESCSERIAL_TIMER_TX_PIN PA3  //PPM

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN PA5
#define SPI1_SDI_PIN  PA6
#define SPI1_SDO_PIN  PA7

#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN PB13
#define SPI2_SDI_PIN  PB14
#define SPI2_SDO_PIN  PB15

#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN PC10
#define SPI3_SDI_PIN  PC11
#define SPI3_SDO_PIN  PC12

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C1_SCL_PIN PB8
#define I2C1_SDA_PIN PB9
#define I2C_DEVICE (I2CDEV_1)

//For Bluetooth on/off with arming
//#define USE_PINIO
//#define PINIO1_PIN P
//#define PINIO2_PIN P
//#define USE_PINIOBOX

#define USE_LED_STRIP

#define USE_ADC

#define ADC1_DMA_OPT 1
#define VBAT_ADC_PIN PC2
#define CURRENT_METER_ADC_PIN PC1
#define RSSI_ADC_PIN PC0
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 400

#define SERIALRX_PROVIDER SERIALRX_SBUS
#define SERIALRX_UART SERIAL_PORT_USART1
//#define SBUS_TELEMETRY_UART SERIAL_PORT_USART2

#define DEFAULT_RX_FEATURE FEATURE_RX_SERIAL


// PA15 and PB5 share DMA1 Stream 5; with DShot burst off only one of them gets DMA
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA10 , 1,  0) /* PPM */ \
    TIMER_PIN_MAP( 1, PB4 , 1,  0) /* MOTOR1 */ \
    TIMER_PIN_MAP( 2, PB5 , 1,  0) /* MOTOR2 */ \
    TIMER_PIN_MAP( 3, PB0 , 2,  0) /* MOTOR 3 */ \
    TIMER_PIN_MAP( 4, PB1 , 2,  0) /* MOTOR 4 */ \
    TIMER_PIN_MAP( 5, PB6 , 1,  0) /* MOTOR6 */ \
    TIMER_PIN_MAP( 6, PB3 , 1,  0) /* MOTOR7 */ \
    TIMER_PIN_MAP( 7, PA15 , 1,  0) /* MOTOR7 */ \
    TIMER_PIN_MAP( 8, PB7 , 1,  0) /* MOTOR8 */ \
    TIMER_PIN_MAP( 9, PA8 , 1,  2) /* LED */

#define MOTOR1_PIN              PB4
#define MOTOR2_PIN              PB5
#define MOTOR3_PIN              PB0
#define MOTOR4_PIN              PB1
#define MOTOR5_PIN              PB6
#define MOTOR6_PIN              PB3
#define MOTOR7_PIN              PA15
#define MOTOR8_PIN              PB7
#define RX_PPM_PIN              PA10
#define LED_STRIP_PIN           PA8
