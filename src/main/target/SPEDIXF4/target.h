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
#define BOARD_NAME        SPEDIXF4
#define MANUFACTURER_ID   SPDX
#define TARGET_BOARD_IDENTIFIER "SPD4"
#define USBD_PRODUCT_STRING     "SPEDIXF4"

#define USE_TARGET_CONFIG

#define CAMERA_CONTROL_PIN      PC9
#define LED0_PIN                PC5

#define USE_BEEPER
#define BEEPER_PIN              PC13
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true

#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500
#define MPU6000_CS_PIN          SPI1_NSS_PIN
#define MPU6000_SPI_BUS    SPIDEV_1
#define MPU6500_CS_PIN          SPI1_NSS_PIN
#define MPU6500_SPI_BUS    SPIDEV_1
#define GYRO_MPU6000_ALIGN      CW0_DEG
#define GYRO_MPU6500_ALIGN      CW0_DEG

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6000_ALIGN       CW0_DEG
#define ACC_MPU6500_ALIGN       CW0_DEG

#define USE_BARO
#define USE_BARO_SPI_BMP280
#define DEFAULT_BARO_SPI_BMP280
#define BMP280_SPI_INSTANCE     SPI3
#define BMP280_CS_PIN           PC0

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_I2C_INSTANCE       (I2CDEV_2)

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      SPI2_NSS_PIN
#define MAX7456_SPI_CLK         ( SPI_CLOCK_STANDARD )
#define MAX7456_RESTORE_CLK     ( SPI_CLOCK_FAST )

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_SPI_INSTANCE      SPI3
#define FLASH_CS_PIN            SPI3_NSS_PIN
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9
#define INVERTER_PIN_UART1      PC14

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PC11
#define UART3_TX_PIN            PC10

#define USE_UART4
#define UART4_RX_PIN            PA1
#define UART4_TX_PIN            PA0

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12
#define INVERTER_PIN_UART5      PC15

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define SERIAL_PORT_COUNT       7

#define ESCSERIAL_TIMER_TX_PIN  PA8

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

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PC8
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            PB10
#define I2C2_SDA_PIN            PB11
#define I2C_DEVICE              (I2CDEV_2)

#define USE_ADC
#define CURRENT_METER_ADC_PIN   PC3
#define VBAT_ADC_PIN            PC1
#define RSSI_ADC_PIN            PC2
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_UART5
#define SBUS_TELEMETRY_UART     SERIAL_PORT_USART1

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL


// PB9 sits on TIM4 CH4, which has no DMA request, so DShot cannot drive it with burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB6 , 1,  0) /* M1 */ \
    TIMER_PIN_MAP( 1, PB7 , 1,  0) /* M2 */ \
    TIMER_PIN_MAP( 2, PB8 , 1,  0) /* M3 */ \
    TIMER_PIN_MAP( 3, PB9 , 1, -1) /* M4 */ \
    TIMER_PIN_MAP( 4, PB0 , 2,  0) /* M5 */ \
    TIMER_PIN_MAP( 5, PB1 , 2,  0) /* M6 */ \
    TIMER_PIN_MAP( 6, PC6 , 1,  0) /* UART6_TX, M7 */ \
    TIMER_PIN_MAP( 7, PC7 , 1,  0) /* UART6_RX, M8 */ \
    TIMER_PIN_MAP( 8, PA8 , 1,  0) \
    TIMER_PIN_MAP( 9, PA15 , 1,  0) \
    TIMER_PIN_MAP( 10, PC9 , 2,  0)

#define MOTOR1_PIN              PB6
#define MOTOR2_PIN              PB7
#define MOTOR3_PIN              PB8
#define MOTOR4_PIN              PB9
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB1
#define RX_PPM_PIN              PA8
#define LED_STRIP_PIN           PA15
