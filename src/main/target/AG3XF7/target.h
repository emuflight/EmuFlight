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
#define BOARD_NAME        AG3XF7
#define MANUFACTURER_ID   AIRB
#define TARGET_BOARD_IDENTIFIER "AGX7"
#define USBD_PRODUCT_STRING "Asgard32 F7"

#define ENABLE_DSHOT_DMAR       true

// Note, beeper is on the LED pin
#define LED0_PIN                PC13

#define USE_BEEPER
#define BEEPER_PIN              NONE
#define BEEPER_INVERTED

#define USE_ACC
#define USE_GYRO

#define USE_ACC_SPI_MPU6000
#define USE_GYRO_SPI_MPU6000
#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1
#define ACC_MPU6000_ALIGN       CW0_DEG_FLIP
#define GYRO_MPU6000_ALIGN      CW0_DEG_FLIP

#define USE_ACC_SPI_MPU6500
#define USE_GYRO_SPI_MPU6500
#define MPU6500_CS_PIN          MPU6000_CS_PIN
#define MPU6500_SPI_BUS    MPU6000_SPI_BUS
#define ACC_MPU6500_ALIGN       CW0_DEG_FLIP
#define GYRO_MPU6500_ALIGN      CW0_DEG_FLIP

#define USE_MAG
#define USE_MAG_HMC5883

#define USE_BARO
#define USE_BARO_SPI_BMP280
#define DEFAULT_BARO_SPI_BMP280
#define BMP280_SPI_INSTANCE     SPI2
#define BMP280_CS_PIN           PB9

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      PA15
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            PB12
#define FLASH_SPI_INSTANCE      SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

// Done, VBUS is set
#define USE_VCP
#define VBUS_SENSING_PIN        PB2

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART2
#define UART2_RX_PIN            NONE // PA3, shared with CAMERA_CONTROL_PIN
#define UART2_TX_PIN            NONE // PA2, Labelled S/A, Used for LED strip

#define USE_UART3
#define UART3_RX_PIN            PC11
#define UART3_TX_PIN            PC10

#define USE_UART4
#define UART4_RX_PIN            PA1  // ESC Telemetry
#define UART4_TX_PIN            NONE // Not connected

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1
#define SOFTSERIAL1_TX_PIN      NONE // PA9 for TX1

#define USE_SOFTSERIAL2
#define SOFTSERIAL2_TX_PIN      NONE // PB14 for M7

#define SERIAL_PORT_COUNT       9 //VCP, UART1, UART2, UART3, UART4, UART5, UART6, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PA8  // PPM

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PC2
#define SPI2_SDO_PIN            PC3

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            PB10
#define I2C2_SDA_PIN            PB11
#define I2C_DEVICE              (I2CDEV_2)

#define USE_ADC
#define CURRENT_METER_ADC_PIN   PC1
#define VBAT_ADC_PIN            PC0
#define RSSI_ADC_PIN            PC4
#define EXTERNAL1_ADC_PIN       PA0

#define USE_TRANSPONDER

#define USE_RANGEFINDER
#define USE_RANGEFINDER_HCSR04
//#define USE_RANGEFINDER_TF

#define CAMERA_CONTROL_PIN      PA3

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS

#define DEFAULT_FEATURES        (FEATURE_SOFTSERIAL | FEATURE_ESC_SENSOR)

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ESC


// PB0 and PB8 share DMA1 Stream 7; with DShot burst off only one of them gets DMA
// DEF_TIM(TIM4,  CH1, PB6,  TIM_USE_LED, 0, 0), // LED strip XXX Collision with M4
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA8 , 1,  0) /* PPM    D(1,0) */ \
    TIMER_PIN_MAP( 1, PC8 , 2,  0) /* MOTOR1 U(2,1) D(2,2) D(2,4) */ \
    TIMER_PIN_MAP( 2, PB0 , 2,  0) /* MOTOR2 U(1,2) D(1,7) */ \
    TIMER_PIN_MAP( 3, PB1 , 2,  0) /* MOTOR3 U(1,2) D(1,2) */ \
    TIMER_PIN_MAP( 4, PB7 , 1,  0) /* MOTOR4 U(1,6) D(1,3) */ \
    TIMER_PIN_MAP( 5, PB8 , 1,  0) /* MOTOR5 U(1,6) D(1,7) */ \
    TIMER_PIN_MAP( 6, PC9 , 2,  0) /* MOTOR6 U(2,1) D(2,7) */ \
    TIMER_PIN_MAP( 7, PB14 , 3, -1) /* MOTOR7 ; SS2 */ \
    TIMER_PIN_MAP( 8, PB15 , 3, -1) /* MOTOR8 */ \
    TIMER_PIN_MAP( 9, PA9 , 1,  1) /* TX1    D(2,6) D(2,2) ; SS1 */ \
    TIMER_PIN_MAP( 10, PA10 , 1,  0) /* RX1    D(2,6) D(2,6) */ \
    TIMER_PIN_MAP( 11, PA2 , 2,  0) /* TX2    D(1,0) ; SA port ---> LED */ \
    TIMER_PIN_MAP( 12, PA3 , 3, -1) /* RX2           ; CAMC port */ \
    TIMER_PIN_MAP( 13, PB10 , 1,  0) /* SCL2   D(1,1) */ \
    TIMER_PIN_MAP( 14, PB11 , 1,  0) /* SDA2   D(1,7) D(1,6) */

#define MOTOR1_PIN              PC8
#define MOTOR2_PIN              PB0
#define MOTOR3_PIN              PB1
#define MOTOR4_PIN              PB7
#define MOTOR5_PIN              PB8
#define MOTOR6_PIN              PC9
#define MOTOR7_PIN              PB14
#define MOTOR8_PIN              PB15
#define RX_PPM_PIN              PA8
#define LED_STRIP_PIN           PA2
