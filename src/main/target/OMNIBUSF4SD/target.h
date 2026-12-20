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

#define FC_TARGET_MCU     STM32F405
#define BOARD_NAME        OMNIBUSF4SD
#define MANUFACTURER_ID   AIRB
#define TARGET_BOARD_IDENTIFIER "OBSD"

#define USBD_PRODUCT_STRING "OmnibusF4"

#define LED0_PIN                PB5
#define USE_BEEPER
#define BEEPER_PIN              PB4
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true

// These inverter control pins collide with timer channels on CH5 and CH6 pads.
// Users of these timers/pads must un-map the inverter assignment explicitly.
#define INVERTER_PIN_UART6      PC8 // Omnibus F4 V3 and later
#define INVERTER_PIN_UART3      PC9 // Omnibus F4 Pro Corners

#define USE_ACC
#define USE_ACC_SPI_MPU6000

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000

#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1

// MPU6000 interrupts
#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL

#define GYRO_MPU6000_ALIGN       CW270_DEG
#define ACC_MPU6000_ALIGN        CW270_DEG

// Support for iFlight OMNIBUS F4 V3
// Has ICM20608 instead of MPU6000
// OMNIBUSF4SD is linked with both MPU6000 and MPU6500 drivers
#define USE_ACC_SPI_MPU6500
#define USE_GYRO_SPI_MPU6500
#define MPU6500_CS_PIN          MPU6000_CS_PIN
#define MPU6500_SPI_BUS    MPU6000_SPI_BUS
#define GYRO_MPU6500_ALIGN      GYRO_MPU6000_ALIGN
#define ACC_MPU6500_ALIGN       ACC_MPU6000_ALIGN

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_HMC5883_ALIGN       CW90_DEG

#define USE_BARO
#define USE_BARO_SPI_BMP280
#define BMP280_SPI_INSTANCE     SPI3
#define BMP280_CS_PIN           PB3 // v1
#define USE_BARO_BMP085
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define BARO_I2C_INSTANCE       (I2CDEV_2)

#define DEFAULT_BARO_SPI_BMP280

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      PA15
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

// Globally configure flashfs and drivers for various flash chips
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25M512

#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT
#define USE_SDCARD
#define SDCARD_DETECT_INVERTED
#define SDCARD_DETECT_PIN               PB7
#define SDCARD_SPI_INSTANCE             SPI2
#define SDCARD_SPI_CS_PIN               SPI2_NSS_PIN
// SPI2 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER 4 // 21MHz


// For variants with SDcard replaced with flash chip
#define FLASH_CS_PIN            SDCARD_SPI_CS_PIN
#define FLASH_SPI_INSTANCE      SDCARD_SPI_INSTANCE

#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN   PC5

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       6 // VCP, USART1, USART3, USART6, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PB8  // (Hardware=0)

#define USE_SPI
#define USE_SPI_DEVICE_1

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN          PA15
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            NONE // PB10, shared with UART3TX
#define I2C2_SDA_PIN            NONE // PB11, shared with UART3RX
#define USE_I2C_DEVICE_3
#define I2C3_SCL_PIN            NONE // PA8, PWM6
#define I2C3_SDA_PIN            NONE // PC9, CH6
#define I2C_DEVICE              (I2CDEV_2)

#define USE_ADC
#define ADC_INSTANCE            ADC2
//#define ADC_INSTANCE            ADC1

#define CURRENT_METER_ADC_PIN   PC1  // Direct from CRNT pad (part of onboard sensor for Pro)
#define VBAT_ADC_PIN            PC2  // 11:1 (10K + 1K) divider
#define RSSI_ADC_PIN            PA0  // Direct from RSSI pad

#define USE_TRANSPONDER

#define USE_RANGEFINDER
#define USE_RANGEFINDER_HCSR04
#define RANGEFINDER_HCSR04_TRIGGER_PIN     PA1
#define RANGEFINDER_HCSR04_ECHO_PIN        PA8
#define USE_RANGEFINDER_TF


#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB8 , 2, -1) /* PPM */ \
    TIMER_PIN_MAP( 1, PB9 , 1, -1) /* S2_IN */ \
    TIMER_PIN_MAP( 2, PC6 , 2,  0) /* S3_IN, UART6_TX */ \
    TIMER_PIN_MAP( 3, PC7 , 2,  0) /* S4_IN, UART6_RX */ \
    TIMER_PIN_MAP( 4, PC8 , 2,  0) /* S5_IN */ \
    TIMER_PIN_MAP( 5, PC9 , 2,  0) /* S6_IN */ \
    TIMER_PIN_MAP( 6, PB0 , 2,  0) /* S1_OUT D1_ST7 */ \
    TIMER_PIN_MAP( 7, PB1 , 2,  0) /* S2_OUT D1_ST2 */ \
    TIMER_PIN_MAP( 8, PA3 , 1,  1) /* S3_OUT D1_ST6 */ \
    TIMER_PIN_MAP( 9, PA2 , 1,  0) /* S4_OUT D1_ST1 */ \
    TIMER_PIN_MAP( 10, PA1 , 2,  0) /* S5_OUT */ \
    TIMER_PIN_MAP( 11, PB6 , 1,  0) /* LED strip for F4 V2 / F4-Pro-0X and later (RCD_CS for F4) */ \
    TIMER_PIN_MAP( 12, PA8 , 1,  0) /* S6_OUT */ \
    TIMER_PIN_MAP( 13, PA9 , 1,  0) /* UART1_TX */ \
    TIMER_PIN_MAP( 14, PA10 , 1,  0) /* UART1_RX */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PA3
#define MOTOR4_PIN              PA2
#define MOTOR5_PIN              PA1
#define MOTOR6_PIN              PA8
#define RX_PWM1_PIN             PB8
#define RX_PWM2_PIN             PB9
#define RX_PWM3_PIN             PC6
#define RX_PWM4_PIN             PC7
#define RX_PWM5_PIN             PC8
#define RX_PWM6_PIN             PC9
#define RX_PPM_PIN              PB8
#define LED_STRIP_PIN           PB6
