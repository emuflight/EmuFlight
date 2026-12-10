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

#define TARGET_MANUFACTURER_IDENTIFIER "IFRC"
#define USBD_PRODUCT_STRING "IFLIGHT_SUCCEX_E_F7"

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        IFLIGHT_SUCCEX_E_F7
#define MANUFACTURER_ID   IFRC

#define ENABLE_DSHOT_DMAR       true

#define USE_TARGET_CONFIG

#define CAMERA_CONTROL_PIN      PA0

#define LED0_PIN                PC4

#define USE_PINIO
#define USE_PINIOBOX
#define PINIO1_PIN              PC13
#define PINIO2_PIN              PC14
#define PINIO3_PIN              PB8

#define USE_BEEPER
#define BEEPER_PIN              PC15
#define BEEPER_INVERTED

#define USE_EXTI
#define MPU_INT_EXTI            PA8
#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define MPU6000_SPI_BUS     SPIDEV_1
#define MPU6000_CS_PIN           PA15

#define USE_GYRO
#define USE_ACC

#define USE_ACC_SPI_MPU6000
#define USE_GYRO_SPI_MPU6000

#define ACC_MPU6000_ALIGN        CW180_DEG
#define GYRO_MPU6000_ALIGN       CW180_DEG

#define USE_GYRO_SPI_ICM20689
#define USE_ACC_SPI_ICM20689
#define ACC_ICM20689_ALIGN       CW180_DEG
#define GYRO_ICM20689_ALIGN      CW180_DEG
#define ICM20689_CS_PIN          PA15
#define ICM20689_SPI_BUS    SPIDEV_1

#define USE_SPI_GYRO
#define USE_GYRO_EXTI
#define USE_ACCGYRO_BMI270
#define ACC_BMI270_ALIGN         CW180_DEG
#define GYRO_BMI270_ALIGN        CW180_DEG
#define BMI270_CS_PIN            PA15
#define BMI270_SPI_BUS      SPIDEV_1

#define USE_VCP
#define USE_UART1
#define USE_UART2
#define USE_UART4
#define USE_UART5
#define SERIAL_PORT_COUNT       5

#define UART1_TX_PIN            PA9
#define UART1_RX_PIN            PA10

#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PA3

#define UART4_TX_PIN            PC10
#define UART4_RX_PIN            PC11

#define UART5_TX_PIN            PC12
#define UART5_RX_PIN            PD2

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C_DEVICE_2            (I2CDEV_2)
#define I2C2_SCL_PIN            PB10
#define I2C2_SDA_PIN            PB11

#define BARO_I2C_INSTANCE       (I2CDEV_2)
#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define USE_BARO_DPS310

#define MAG_I2C_INSTANCE        (I2CDEV_2)
#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883

#define USE_SPI

#define USE_SPI_DEVICE_1 // 2 x MPU
#define SPI1_NSS_PIN            PA15
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2 // MAX7456
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_OSD
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12

#define USE_SPI_DEVICE_3 // FLASH
#define SPI3_NSS_PIN            PB9
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            PB9
#define FLASH_SPI_INSTANCE      SPI3

#define USE_ADC
#define ADC_INSTANCE            ADC3
#define ADC3_DMA_OPT 0

#define VBAT_ADC_PIN            PC1
#define CURRENT_METER_ADC_PIN   PC2
#define RSSI_ADC_PIN            PC0

#define DEFAULT_CURRENT_METER_SCALE 100

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define DEFAULT_RX_FEATURE                  FEATURE_RX_SERIAL
#define DEFAULT_FEATURES                    (FEATURE_TRANSPONDER | FEATURE_RSSI_ADC | FEATURE_LED_STRIP)

#define SERIALRX_UART                       SERIAL_PORT_USART2
#define SERIALRX_PROVIDER                   SERIALRX_SBUS

#define SENSORS_SET             (SENSOR_ACC | SENSOR_BARO)


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA0 , 2,  0) \
    TIMER_PIN_MAP( 1, PA3 , 3, -1) /* PPM */ \
    TIMER_PIN_MAP( 2, PC8 , 2,  1) /* ESC 1 */ \
    TIMER_PIN_MAP( 3, PC6 , 2,  1) /* ESC 2 */ \
    TIMER_PIN_MAP( 4, PC9 , 2,  0) /* ESC 3 */ \
    TIMER_PIN_MAP( 5, PC7 , 2,  1) /* ESC 4 */ \
    TIMER_PIN_MAP( 6, PB6 , 1,  0) /* ESC 5 */ \
    TIMER_PIN_MAP( 7, PB7 , 1,  0) /* ESC 6 */ \
    TIMER_PIN_MAP( 8, PB1 , 2,  0) /* ESC 7 */ \
    TIMER_PIN_MAP( 9, PB0 , 2,  0) /* ESC 8 */ \
    TIMER_PIN_MAP( 10, PA1 , 1,  0) /* LED Strip */

#define MOTOR1_PIN              PC8
#define MOTOR2_PIN              PC6
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PC7
#define MOTOR5_PIN              PB6
#define MOTOR6_PIN              PB7
#define MOTOR7_PIN              PB1
#define MOTOR8_PIN              PB0
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PA1
