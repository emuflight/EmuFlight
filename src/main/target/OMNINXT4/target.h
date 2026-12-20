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
#define USE_HARDWARE_REVISION_DETECTION

#define FC_TARGET_MCU     STM32F405
#define BOARD_NAME        OMNINXT4
#define MANUFACTURER_ID   AIRB
#define TARGET_BOARD_IDENTIFIER "ONX4"
#define USBD_PRODUCT_STRING "OmniNXT4"

#define LED0_PIN                PB2

#define USE_BEEPER
#define BEEPER_PIN              PC13
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true

#define USE_INVERTER
#define INVERTER_PIN_UART2      PC5

#define USE_ACC
#define USE_GYRO

// For debugging with NUC405RG
#define USE_FAKE_ACC
#define USE_FAKE_GYRO

#define USE_ACC_SPI_MPU6000
#define USE_GYRO_SPI_MPU6000

#define USE_ACC_SPI_MPU6500
#define USE_GYRO_SPI_MPU6500

#define USE_DUAL_GYRO

#define GYRO_1_SPI_BUS     SPIDEV_1
#define GYRO_1_CS_PIN           PB12          // Onboard IMU
#define GYRO_1_ALIGN            CW0_DEG
#define ACC_1_ALIGN             CW0_DEG

#define GYRO_2_SPI_BUS     SPIDEV_1
#define GYRO_2_CS_PIN           PA8           // External IMU
#define GYRO_2_ALIGN            CW0_DEG
#define ACC_2_ALIGN             CW0_DEG

#define GYRO_CONFIG_USE_GYRO_DEFAULT GYRO_CONFIG_USE_GYRO_1

// MPU interrupts
//#define USE_EXTI
//#define MPU_INT_EXTI            PC4
//#define USE_MPU_DATA_READY_SIGNAL

#define USE_MAG
#define MAG_I2C_INSTANCE        (I2CDEV_1)
#define USE_MAG_HMC5883

#define USE_BARO
#define USE_BARO_SPI_LPS
#define LPS_SPI_INSTANCE        SPI2
#define LPS_CS_PIN              PA10
#define DEFAULT_BARO_SPI_LPS

#define BARO_I2C_INSTANCE       (I2CDEV_1)
#define USE_BARO_BMP085
#define USE_BARO_BMP280
#define USE_BARO_MS5611

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PA15
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_SPI_INSTANCE      SPI2
#define FLASH_CS_PIN            PC14

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define USE_VCP
#define VBUS_SENSING_PIN        PC15

#define USE_UART1
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PB6

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PB11          // PB11, shared with I2C2
#define UART3_TX_PIN            PB10          // PB10, shared with I2C2

#define USE_UART4
#define UART4_RX_PIN            PA1
#define UART4_TX_PIN            PA0

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            NONE          // PC12, alt SPI3_MOSI

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       9             // VCP, UART x 6, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PB7

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PC3

#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN            PC10          // PC10, alt UART3_TX, UART4_TX
#define SPI3_SDI_PIN            PC11          // PC11, alt UART3_RX, UART4_RX
#define SPI3_SDO_PIN            PC12          // PC12, alt UART5_TX

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C1_SCL_PIN            PB8           // PB8, alt MST8
#define I2C1_SDA_PIN            PB9           // PB9, alt MST7

#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            NONE          // PB10 alt UART3TX
#define I2C2_SDA_PIN            NONE          // PB11 alt UART3RX

#define USE_I2C_DEVICE_3
#define I2C3_SCL_PIN            NONE
#define I2C3_SDA_PIN            NONE

#define I2C_DEVICE              (I2CDEV_1)

#define USE_ADC
#define ADC_INSTANCE            ADC1
#define VBAT_ADC_PIN            PC0  // 11:1 (10K + 1K) divider
#define CURRENT_METER_ADC_PIN   PC1
#define RSSI_ADC_PIN            PC4
#define EXTERNAL1_ADC_PIN       PA4

#define CAMERA_CONTROL_PIN      PB15

#define USE_TRANSPONDER

#define USE_RANGEFINDER
#define USE_RANGEFINDER_HCSR04
#define USE_RANGEFINDER_TF

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL

#define DEFAULT_FEATURES        (FEATURE_LED_STRIP)

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC


// PC8 and ADC1 share DMA2 Stream 4; with DShot burst off only one of them gets DMA
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB5 , 1,  0) /* M1 */ \
    TIMER_PIN_MAP( 1, PB4 , 1,  0) /* M2 */ \
    TIMER_PIN_MAP( 2, PB0 , 2,  0) /* M3 */ \
    TIMER_PIN_MAP( 3, PB1 , 2,  0) /* M4 */ \
    TIMER_PIN_MAP( 4, PC9 , 2,  0) /* MST5 Collision with TX/RX6 (useful for OCTO) */ \
    TIMER_PIN_MAP( 5, PC8 , 2,  1) /* MST6 Collision with TX/RX6 (useful for OCTO) */ \
    TIMER_PIN_MAP( 6, PB9 , 2, -1) /* I2C1_SDA, MST7 */ \
    TIMER_PIN_MAP( 7, PB8 , 2, -1) /* I2C1_SCL, MST8 */ \
    TIMER_PIN_MAP( 8, PB7 , 1,  0) /* Overloaded with UART1_RX */ \
    TIMER_PIN_MAP( 9, PA9 , 1,  0) \
    TIMER_PIN_MAP( 10, PB15 , 3, -1) \
    TIMER_PIN_MAP( 11, PB6 , 1,  0) /* UART1_TX Collision with PPM */ \
    TIMER_PIN_MAP( 12, PA2 , 3, -1) /* UART2_TX */ \
    TIMER_PIN_MAP( 13, PA3 , 3, -1) /* UART2_RX */ \
    TIMER_PIN_MAP( 14, PB10 , 1,  0) /* UART3_TX */ \
    TIMER_PIN_MAP( 15, PB11 , 1,  0) /* UART3_RX */ \
    TIMER_PIN_MAP( 16, PA0 , 2,  0) /* UART4_TX */ \
    TIMER_PIN_MAP( 17, PA1 , 2,  0) /* UART4_RX */ \
    TIMER_PIN_MAP( 18, PC6 , 2,  0) /* UART6_TX Collision with MS1&2 (useful for OCTO) */ \
    TIMER_PIN_MAP( 19, PC7 , 2,  1) /* UART6_RX Collision with MS1&2 (useful for OCTO) */ \
    TIMER_PIN_MAP( 20, PA10 , 1,  0) /* CS_ExtIMU, Collision with LED_STRIP */

#define MOTOR1_PIN              PB5
#define MOTOR2_PIN              PB4
#define MOTOR3_PIN              PB0
#define MOTOR4_PIN              PB1
#define RX_PPM_PIN              PB7
#define LED_STRIP_PIN           PA9
