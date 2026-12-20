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

#define USE_TARGET_CONFIG

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        LUXMINIF7
#define MANUFACTURER_ID   LMNR
#define TARGET_BOARD_IDENTIFIER "LMF7"
#define USBD_PRODUCT_STRING     "Lux Mini F7"

#define LED0_PIN                PC15
#define USE_BEEPER
#define BEEPER_PIN              PB0
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true



// *************** Gyro & ACC **********************
#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PC4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_GYRO
#define USE_EXTI
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500
#define USE_MPU_DATA_READY_SIGNAL
#define MPU_INT_EXTI           NONE
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500

#define MPU6000_CS_PIN         SPI1_NSS_PIN
#define MPU6000_SPI_BUS   SPIDEV_1
#define ACC_MPU6000_ALIGN      CW180_DEG
#define GYRO_MPU6000_ALIGN     CW180_DEG

#define MPU6500_CS_PIN         MPU6000_CS_PIN
#define MPU6500_SPI_BUS   MPU6000_SPI_BUS
#define ACC_MPU6500_ALIGN      CW180_DEG
#define GYRO_MPU6500_ALIGN     CW180_DEG

// *************** OSD *****************************
#define USE_SPI
#define USE_SPI_DEVICE_3

#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      PD2

// *************** UART *****************************
#define USE_VCP
#define USE_USB_DETECT


#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART2
#define UART2_RX_PIN            PA3

#define USE_UART3
#define UART3_RX_PIN            PC11
#define UART3_TX_PIN            PC10

#define USE_UART4
#define UART4_RX_PIN            PA1
#define UART4_TX_PIN            PA0

#define USE_UART5
#define UART5_TX_PIN            PC12

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1

#define SERIAL_PORT_COUNT       8

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART1


// *************** PIN *****************************
#define USE_PINIO
#define PINIO1_PIN             PB10
#define USE_PINIOBOX

// *************** I2C *****************************

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB9
#define I2C_DEVICE              (I2CDEV_1)

//****************FLASH*****************************
#define USE_SPI
#define USE_SPI_DEVICE_2

#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN            PB12
#define FLASH_SPI_INSTANCE      SPI2

// *************** ADC *****************************
#define USE_ADC
#define ADC3_DMA_OPT            0
#define VBAT_ADC_PIN            PC0
#define CURRENT_METER_ADC_PIN   PC1
#define RSSI_ADC_PIN            PC2

#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 179

#define ESCSERIAL_TIMER_TX_PIN  PA3


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA15 , 1,  0) /* ONBOARD LED */ \
    TIMER_PIN_MAP( 1, PA8 , 1,  0) /* CAM CONTROL */ \
    TIMER_PIN_MAP( 2, PB6 , 1,  0) /* S1 */ \
    TIMER_PIN_MAP( 3, PC8 , 2,  0) /* S2 */ \
    TIMER_PIN_MAP( 4, PB7 , 1,  0) /* S3 */ \
    TIMER_PIN_MAP( 5, PC9 , 2,  0) /* S4 */

#define MOTOR1_PIN              PB6
#define MOTOR2_PIN              PC8
#define MOTOR3_PIN              PB7
#define MOTOR4_PIN              PC9
#define LED_STRIP_PIN           PA15
