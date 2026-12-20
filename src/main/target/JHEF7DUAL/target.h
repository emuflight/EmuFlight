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

#define USE_TARGET_CONFIG

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        JHEF7DUAL
#define MANUFACTURER_ID   JHEF
#define TARGET_BOARD_IDENTIFIER "JH7D"
#define USBD_PRODUCT_STRING     "JHEF7DUAL"

#define CAMERA_CONTROL_PIN      PB8

#define ENABLE_DSHOT_DMAR       true

#define LED0_PIN                PA15

#define USE_BEEPER
#define BEEPER_PIN              PC15
#define BEEPER_INVERTED

#define USE_DUAL_GYRO
#define USE_EXTI
#define USE_GYRO_EXTI
#define GYRO_1_EXTI_PIN         PC4
#define GYRO_2_EXTI_PIN         PC3

#define GYRO_1_CS_PIN           PB2
#define GYRO_1_SPI_BUS     SPIDEV_1

#define GYRO_2_CS_PIN           PA4
#define GYRO_2_SPI_BUS     SPIDEV_1

#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_ICM20689
#define USE_GYRO_SPI_ICM42688P

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_ICM20689
#define USE_ACC_SPI_ICM42688P

// per-slot alignment; a per-chip *_ALIGN macro would override these at detect
#define GYRO_1_ALIGN            CW90_DEG
#define ACC_1_ALIGN             CW90_DEG
#define GYRO_2_ALIGN            CW270_DEG
#define ACC_2_ALIGN             CW270_DEG

#define GYRO_CONFIG_USE_GYRO_DEFAULT GYRO_CONFIG_USE_GYRO_2

// *************** Baro **************************
#define USE_I2C

#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB6        // SCL pad
#define I2C1_SDA_PIN            PB7        // SDA pad
#define BARO_I2C_INSTANCE       (I2CDEV_1)

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_DPS310

#define USE_VCP

#define USE_UART1
#define UART1_TX_PIN            PA9
#define UART1_RX_PIN            PA10

#define USE_UART2
#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PA3

#define USE_UART3
#define UART3_TX_PIN            PB10
#define UART3_RX_PIN            PB11

#define USE_UART4
#define UART4_TX_PIN            PA0
#define UART4_RX_PIN            PA1

#define USE_UART5
#define UART5_TX_PIN            PC12
#define UART5_RX_PIN            PD2

#define USE_UART6
#define UART6_TX_PIN            PC6
#define UART6_RX_PIN            PC7

#define SERIAL_PORT_COUNT       7

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_OSD
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      SPI2_NSS_PIN

#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PB5

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            PC13
#define FLASH_SPI_INSTANCE      SPI3

#define USE_ADC
#define ADC_INSTANCE            ADC3
#define ADC3_DMA_OPT            1  // DMA 2 Stream 1 Channel 2

#define CURRENT_METER_ADC_PIN   PC1
#define VBAT_ADC_PIN            PC2
#define RSSI_ADC_PIN            PC0

#define DEFAULT_CURRENT_METER_SCALE         450
#define DEFAULT_VOLTAGE_METER_SOURCE        VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE        CURRENT_METER_ADC

#define DEFAULT_RX_FEATURE                  FEATURE_RX_SERIAL
#define DEFAULT_FEATURES                    (FEATURE_RSSI_ADC | FEATURE_LED_STRIP)
#define SERIALRX_UART                       SERIAL_PORT_USART2
#define SERIALRX_PROVIDER                   SERIALRX_SBUS

#define USE_LED_STRIP

#define USE_SERIAL_4WAY_BLHELI_INTERFACE

#define USE_PINIO
#define PINIO1_PIN              PC14 // VTX power switcher
#define PINIO2_PIN              PB9  // 2xCamera switcher
#define USE_PINIOBOX


// With six-motor burst DShot, TIM8 update DMA and ADC3 both use DMA2 Stream1; ADC3 then gets no DMA.
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA3 , 3, -1) /* PPM */ \
    TIMER_PIN_MAP( 1, PB0 , 2,  0) /* S1 */ \
    TIMER_PIN_MAP( 2, PB1 , 2,  0) /* S2 */ \
    TIMER_PIN_MAP( 3, PB4 , 1,  0) /* S3 */ \
    TIMER_PIN_MAP( 4, PB3 , 1,  0) /* S4 */ \
    TIMER_PIN_MAP( 5, PC9 , 2,  0) /* S5 */ \
    TIMER_PIN_MAP( 6, PC8 , 2,  0) /* S6 */ \
    TIMER_PIN_MAP( 7, PA8 , 1,  0) /* LED STRIP */ \
    TIMER_PIN_MAP( 8, PB8 , 1,  0) /* FC CAM */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PB4
#define MOTOR4_PIN              PB3
#define MOTOR5_PIN              PC9
#define MOTOR6_PIN              PC8
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PA8
