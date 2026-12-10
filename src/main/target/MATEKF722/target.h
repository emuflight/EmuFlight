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
#define BOARD_NAME        MATEKF722
#define MANUFACTURER_ID   MTKS
#define TARGET_BOARD_IDENTIFIER "MKF7"

#define USBD_PRODUCT_STRING  "MatekF7"

#define ENABLE_DSHOT_DMAR       true

#define LED0_PIN                PB9
#define LED1_PIN                PA14

#define USE_BEEPER
#define BEEPER_PIN              PC13
#define BEEPER_INVERTED

// *************** Gyro & ACC **********************
#define USE_SPI
#define USE_SPI_DEVICE_1

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define MPU6500_CS_PIN          PC2
#define MPU6500_SPI_BUS    SPIDEV_1

#define ICM20689_CS_PIN         PC2
#define ICM20689_SPI_BUS   SPIDEV_1

#define USE_EXTI
#define MPU_INT_EXTI            PC3
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN      CW180_DEG

#define USE_GYRO_SPI_ICM20689
#define GYRO_ICM20689_ALIGN     CW90_DEG

#define USE_ACC
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN       CW180_DEG

#define USE_ACC_SPI_ICM20689
#define ACC_ICM20689_ALIGN      CW90_DEG

// *************** Baro **************************
#define USE_I2C

#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB6        // SCL pad
#define I2C1_SDA_PIN            PB7        // SDA pad
#define BARO_I2C_INSTANCE       (I2CDEV_1)

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define USE_BARO_BMP085

//*********** Magnetometer / Compass *************
#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883

// *************** SD Card **************************
#define USE_SDCARD
#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT

#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define SDCARD_SPI_INSTANCE     SPI3
#define SDCARD_SPI_CS_PIN       PC1

// SPI3 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER     4 // 21MHz


// *************** OSD *****************************
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB10
// *************** UART *****************************
#define USE_VCP
#define USB_DETECT_PIN          PB12
#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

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

#define USE_SOFTSERIAL1

#define SERIAL_PORT_COUNT       7

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART2

// *************** ADC *****************************
#define USE_ADC
#define ADC1_DMA_OPT 0
#define VBAT_ADC_PIN            PC0
#define CURRENT_METER_ADC_PIN   PC4
#define RSSI_ADC_PIN            PB0

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 179


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA3 , 3, -1) /* PPM */ \
    TIMER_PIN_MAP( 1, PC6 , 2,  1) /* S1   DMA1_ST4 */ \
    TIMER_PIN_MAP( 2, PC7 , 2,  1) /* S2   DMA2_ST3 */ \
    TIMER_PIN_MAP( 3, PC8 , 2,  1) /* S3   DMA2_ST4 */ \
    TIMER_PIN_MAP( 4, PC9 , 2,  0) /* S4   DMA2_ST7 */ \
    TIMER_PIN_MAP( 5, PB1 , 2,  0) /* S5   DMA1_ST2 */ \
    TIMER_PIN_MAP( 6, PA8 , 1,  0) /* S6   DMA2_ST6 */ \
    TIMER_PIN_MAP( 7, PB8 , 1,  0) /* pwm/S7  DMA1_ST7 */ \
    TIMER_PIN_MAP( 8, PA2 , 2,  0) /* TX2/S8  DMA1_ST0 */ \
    TIMER_PIN_MAP( 9, PA0 , 2,  0) /* TX4 */ \
    TIMER_PIN_MAP( 10, PA1 , 2,  0) /* RX4 */ \
    TIMER_PIN_MAP( 11, PA15 , 1,  0) /* LED STRIP  DMA1_ST5 */

#define MOTOR1_PIN              PC6
#define MOTOR2_PIN              PC7
#define MOTOR3_PIN              PC8
#define MOTOR4_PIN              PC9
#define MOTOR5_PIN              PB1
#define MOTOR6_PIN              PA8
#define MOTOR7_PIN              PB8
#define MOTOR8_PIN              PA2
#define RX_PWM1_PIN             PA0
#define RX_PWM2_PIN             PA1
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PA15
