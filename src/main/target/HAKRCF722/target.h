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
#define BOARD_NAME        HAKRCF722
#define MANUFACTURER_ID   HARC
#define TARGET_BOARD_IDENTIFIER "HRF7"

#define USBD_PRODUCT_STRING     "HAKRCF722"

#define CAMERA_CONTROL_PIN      PA5

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB9
#define USE_I2C_PULLUP

#define USE_BARO
#define USE_BARO_BMP085
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define USE_BARO_QMP6988
#define BARO_I2C_INSTANCE       (I2CDEV_1)
#define DEFAULT_BARO_QMP6988

#define USE_SPI
#define USE_SPI_DEVICE_1

#define SPI1_SCK_PIN            PB3
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1

#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW270_DEG

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW270_DEG

#define LED0_PIN                PC13

#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PB5

#define USE_OSD
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      PA15

#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PC3

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN           PB12
#define FLASH_SPI_INSTANCE     SPI2

#define ENABLE_DSHOT_DMAR       true

#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PA9

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART4
#define UART4_RX_PIN            PA1
#define UART4_TX_PIN            PA0

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       8

#define USE_BEEPER
#define BEEPER_PIN              PC14
#define BEEPER_INVERTED

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_UART           SERIAL_PORT_USART1
#define SERIALRX_PROVIDER       SERIALRX_SBUS

#define USE_ADC
#define ADC1_DMA_OPT 1
#define VBAT_ADC_PIN            PC1
#define CURRENT_METER_ADC_PIN   PC2
#define RSSI_ADC_PIN            PC0

#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC

#define ESCSERIAL_TIMER_TX_PIN PA3



// PA10 and PA8 share DMA2 Stream 6 channel 0 on option 0; PA10 uses option 1 (DMA2 Stream 6 channel 6) and PA8 uses option 1 (DMA2 Stream 1) so motors 1 to 4 have their own streams and request channels with DShot burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB15 , 3, -1) /* PPM */ \
    TIMER_PIN_MAP( 1, PB1 , 2,  0) /* S1 */ \
    TIMER_PIN_MAP( 2, PC6 , 2,  1) /* S2 */ \
    TIMER_PIN_MAP( 3, PA10 , 1,  1) /* S3 */ \
    TIMER_PIN_MAP( 4, PA8 , 1,  1) /* S4 */ \
    TIMER_PIN_MAP( 5, PC7 , 1,  0) /* S5 */ \
    TIMER_PIN_MAP( 6, PC9 , 2,  0) /* S6 */ \
    TIMER_PIN_MAP( 7, PB6 , 1,  0) \
    TIMER_PIN_MAP( 8, PA5 , 1,  0)

#define MOTOR1_PIN              PB1
#define MOTOR2_PIN              PC6
#define MOTOR3_PIN              PA10
#define MOTOR4_PIN              PA8
#define MOTOR5_PIN              PC7
#define MOTOR6_PIN              PC9
#define RX_PPM_PIN              PB15
#define LED_STRIP_PIN           PB6
