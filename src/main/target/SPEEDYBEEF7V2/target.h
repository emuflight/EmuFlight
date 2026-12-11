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
#define BOARD_NAME        SPEEDYBEEF7V2
#define MANUFACTURER_ID   SPBE
#define TARGET_BOARD_IDENTIFIER "SB72"
#define USBD_PRODUCT_STRING  "SpeedyBeeF7V2"
#define USE_TARGET_CONFIG

#define LED0_PIN                PC13

#define USE_BEEPER
#define BEEPER_PIN              PB2
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true

// *************** Gyro & ACC **********************
#define USE_SPI
#define USE_SPI_DEVICE_1

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define MPU6000_CS_PIN           PA4
#define MPU6000_SPI_BUS     SPIDEV_1

#define USE_EXTI
#define USE_GYRO_EXTI
#define MPU_INT_EXTI         PC4
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000

#define USE_ACC
#define USE_ACC_SPI_MPU6000

// *************** Built-in Baro **************************
#define USE_I2C

#define USE_I2C_DEVICE_1
#define I2C1_SCL_PIN            PB8        
#define I2C1_SDA_PIN            PB9        
#define BARO_I2C_INSTANCE       (I2CDEV_1)

#define USE_BARO
#define USE_BARO_BMP280
#define DEFAULT_BARO_BMP280

// *************** I2C2 Pads for external device **************************

#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            PB10
#define I2C2_SDA_PIN            PB11

#define USE_MAG
#define MAG_I2C_INSTANCE         (I2CDEV_2)

// *************** Flash **************************
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN            PA14
#define FLASH_SPI_INSTANCE      SPI3
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

// *************** OSD *****************************
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12

// *************** UART *****************************
#define USE_VCP
#define USB_DETECT_PIN          PC15
#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PB6

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PC11
#define UART3_TX_PIN            PC10

#define USE_UART4
#define UART4_RX_PIN            PA1

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2


#define SERIAL_PORT_COUNT       9

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART1

// *************** Cam **************************

#define CAMERA_CONTROL_PIN      PA0

// *************** ADC *****************************
#define USE_ADC
#define ADC_INSTANCE         ADC1
#define ADC1_DMA_OPT            1

#define CURRENT_METER_ADC_PIN   PC1
#define VBAT_ADC_PIN            PC2
#define RSSI_ADC_PIN            PC3

#define DEFAULT_FEATURES        (FEATURE_ESC_SENSOR | FEATURE_LED_STRIP)
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 168

#define ESCSERIAL_TIMER_TX_PIN PA3


// *************** activate/deactivate Bluetooth When disarmed/armed using PINIO_BOX *****************************
#define PINIO1_PIN PA15

// PA9 and PB0 share DMA2 Stream 2; with DShot burst off only one of them gets DMA
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB7 , 1,  0) /* PPM, RX1 */ \
    TIMER_PIN_MAP( 1, PA8 , 1,  1) /* S1 */ \
    TIMER_PIN_MAP( 2, PA9 , 1,  1) /* S2 */ \
    TIMER_PIN_MAP( 3, PA10 , 1,  1) /* S3 */ \
    TIMER_PIN_MAP( 4, PC9 , 1,  0) /* S4 */ \
    TIMER_PIN_MAP( 5, PB0 , 3,  0) /* LED */ \
    TIMER_PIN_MAP( 6, PA0 , 2,  0) /* BF Camera Control */

#define MOTOR1_PIN              PA8
#define MOTOR2_PIN              PA9
#define MOTOR3_PIN              PA10
#define MOTOR4_PIN              PC9
#define RX_PPM_PIN              PB7
#define LED_STRIP_PIN           PB0