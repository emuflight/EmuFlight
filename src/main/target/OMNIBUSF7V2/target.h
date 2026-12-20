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

//OMNIBUSF7 TARGETS-------------------------
#define USE_TARGET_CONFIG
#define FC_TARGET_MCU     STM32F745
#define BOARD_NAME        OMNIBUSF7V2
#define MANUFACTURER_ID   AIRB
#define TARGET_BOARD_IDENTIFIER "OB72"
#define USBD_PRODUCT_STRING "OmnibusF7V2"

//LED & BEEPER------------------------------
#define LED0_PIN                PE0

#define USE_BEEPER
#define BEEPER_PIN              PD15
#define BEEPER_INVERTED

//GYRO & ACC--------------------------------
#define USE_ACC
#define USE_GYRO
#define USE_DUAL_GYRO
// ICM-20608-G
#define USE_ACC_MPU6500
#define USE_ACC_SPI_MPU6500
#define USE_GYRO_MPU6500
#define USE_GYRO_SPI_MPU6500
//#define MPU_INT_EXTI            PE8

// MPU6000
#define USE_ACC_MPU6000
#define USE_ACC_SPI_MPU6000
#define USE_GYRO_MPU6000
#define USE_GYRO_SPI_MPU6000
//#define MPU_INT_EXTI            PD0

#define MPU6000_CS_PIN          SPI1_NSS_PIN
#define MPU6000_SPI_BUS    SPIDEV_1
#define MPU6500_CS_PIN          SPI3_NSS_PIN
#define MPU6500_SPI_BUS    SPIDEV_3
#define GYRO_1_CS_PIN           MPU6500_CS_PIN
#define GYRO_2_CS_PIN           MPU6000_CS_PIN
#define GYRO_MPU6500_ALIGN      CW90_DEG
#define ACC_MPU6500_ALIGN       CW90_DEG
#define GYRO_MPU6000_ALIGN      ALIGN_DEFAULT
#define ACC_MPU6000_ALIGN       ALIGN_DEFAULT
#define ACC_1_ALIGN             ACC_MPU6500_ALIGN
#define ACC_2_ALIGN             ACC_MPU6000_ALIGN
#define GYRO_1_ALIGN            GYRO_MPU6500_ALIGN
#define GYRO_2_ALIGN            GYRO_MPU6000_ALIGN
#define GYRO_1_SPI_BUS     MPU6500_SPI_BUS
#define GYRO_2_SPI_BUS     MPU6000_SPI_BUS

// TODO: dual gyro support
//#define USE_MPU_DATA_READY_SIGNAL
#define USE_EXTI

//UARTS-------------------------------------
#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PC4

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

//#define AVOID_UART2_FOR_PWM_PPM // PPM is not working on RC pin anyway
#define USE_UART2
#define UART2_TX_PIN            NONE
#define UART2_RX_PIN            PA3

// Assigned to shared output I2C2
#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_UART7
#define UART7_RX_PIN            PE7

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT 8

#define ESCSERIAL_TIMER_TX_PIN  PA2 // (Unwired UART2_TX)

//SPI---------------------------------------
#define USE_SPI
#define USE_SPI_DEVICE_1
#define USE_SPI_DEVICE_2
#define USE_SPI_DEVICE_3
#define USE_SPI_DEVICE_4

#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define SPI4_NSS_PIN            PE4
#define SPI4_SCK_PIN            PE2
#define SPI4_SDI_PIN            PE5
#define SPI4_SDO_PIN            PE6

//OSD----------------------------------------
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      SPI2_NSS_PIN
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

//SD-----------------------------------------
#define USE_SDCARD
#define SDCARD_DETECT_INVERTED
#define SDCARD_DETECT_PIN                   PE3

#define SDCARD_SPI_INSTANCE                 SPI4
#define SDCARD_SPI_CS_PIN                   SPI4_NSS_PIN

#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 422kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER 8 // 27MHz


//I2C---------------------------------------
#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C_DEVICE              (I2CDEV_2)
#define I2C2_SCL_PIN            NONE        // PB10 (UART3_TX)
#define I2C2_SDA_PIN            NONE        // PB11 (UART3_RX)

//BARO & Mag--------------------------------
#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_SPI_BMP280
#define BMP280_SPI_INSTANCE     SPI1
#define BMP280_CS_PIN           PA1

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883

#define SENSORS_SET (SENSOR_ACC | SENSOR_BARO)
//ADC---------------------------------------
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define USE_ADC
#define ADC_INSTANCE            ADC1
#define CURRENT_METER_ADC_PIN   PC2
#define VBAT_ADC_PIN            PC3
#define RSSI_ADC_PIN            PC5

//DEFAULTS----------------------------------

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT
#define SERIALRX_UART           SERIAL_PORT_USART2
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define ESC_SENSOR_UART         SERIAL_PORT_USART7

//PORT'S & TIMERS---------------------------


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PE13 , 1,  1) /* RC1 / PPM, unusable */ \
    TIMER_PIN_MAP( 1, PB0 , 2,  0) /* M1 */ \
    TIMER_PIN_MAP( 2, PB1 , 2,  0) /* M2 */ \
    TIMER_PIN_MAP( 3, PE9 , 1,  2) /* M3 */ \
    TIMER_PIN_MAP( 4, PE11 , 1,  1) /* M4 */ \
    TIMER_PIN_MAP( 5, PD12 , 1,  0) /* LED */ \
    TIMER_PIN_MAP( 6, PB10 , 1,  0) /* UART3_TX, I2C2_SCL */ \
    TIMER_PIN_MAP( 7, PB11 , 1,  0) /* UART3_RX, I2C2_SDA */ \
    TIMER_PIN_MAP( 8, PC6 , 2,  1) /* UART6_TX */ \
    TIMER_PIN_MAP( 9, PC7 , 2,  1) /* UART6_RX */ \
    TIMER_PIN_MAP( 10, PA3 , 1,  0) /* UART2_RX, joined with PE13 */ \
    TIMER_PIN_MAP( 11, PA2 , 3, -1) /* UART2_TX (unwired) */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PE9
#define MOTOR4_PIN              PE11
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PD12
