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

#define FC_TARGET_MCU     STM32F745
#define BOARD_NAME        ANYFCF7
#define MANUFACTURER_ID   FOSS
#define TARGET_BOARD_IDENTIFIER "ANY7"

#define USBD_PRODUCT_STRING "AnyFCF7"

#define LED0_PIN   PB7
#define LED1_PIN   PB6

#define USE_BEEPER
#define BEEPER_PIN PB2 // Unused pin, can be mapped to elsewhere
#define BEEPER_INVERTED

#define MPU6000_CS_PIN        PA4
#define MPU6000_SPI_BUS  SPIDEV_1

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN CW270_DEG

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN CW270_DEG

// MPU6000 interrupts
#define USE_MPU_DATA_READY_SIGNAL
#define MPU_INT_EXTI PC4
#define USE_EXTI

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_I2C_INSTANCE           (I2CDEV_2)

//#define MAG_HMC5883_ALIGN CW270_DEG_FLIP
//#define MAG_HMC5883_ALIGN CW90_DEG

#define USE_BARO
#define USE_BARO_MS5611
#define USE_BARO_BMP280
#define BARO_I2C_INSTANCE           (I2CDEV_2)


#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN   PA8

#define USE_UART1
#define UART1_RX_PIN PA10
#define UART1_TX_PIN PA9

#define USE_UART2
#define UART2_RX_PIN PD6
#define UART2_TX_PIN PD5

#define USE_UART3
#define UART3_RX_PIN PD9
#define UART3_TX_PIN PD8

#define USE_UART4
#define UART4_RX_PIN PC11
#define UART4_TX_PIN PC10

#define USE_UART5
#define UART5_RX_PIN PD2
#define UART5_TX_PIN PC12

#define USE_UART6
#define UART6_RX_PIN PC7
#define UART6_TX_PIN PC6

#define USE_UART7
#define UART7_RX_PIN PE7
#define UART7_TX_PIN PE8

#define USE_UART8
#define UART8_RX_PIN PE0
#define UART8_TX_PIN PE1

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT 11 //VCP, USART1, USART2, USART3, UART4, UART5, USART6, USART7, USART8, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PB14 // (Hardware=0, PPM)

#define USE_SPI
#define USE_SPI_DEVICE_1
#define USE_SPI_DEVICE_3
#define USE_SPI_DEVICE_4

#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define SPI3_NSS_PIN            PD2
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define SPI4_NSS_PIN            PE11
#define SPI4_SCK_PIN            PE12
#define SPI4_SDI_PIN            PE13
#define SPI4_SDO_PIN            PE14

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      SPI3_NSS_PIN
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define USE_SDCARD
#define SDCARD_DETECT_INVERTED
#define SDCARD_DETECT_PIN                   PD3

#define SDCARD_SPI_INSTANCE                 SPI4
#define SDCARD_SPI_CS_PIN                   SPI4_NSS_PIN

#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 422kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER 8 // 27MHz


#define USE_I2C
#define USE_I2C_DEVICE_2  // External I2C
#define USE_I2C_DEVICE_4  // Onboard I2C
#define I2C_DEVICE                  (I2CDEV_2)

#define USE_ADC
#define VBAT_ADC_PIN                PC0
#define CURRENT_METER_ADC_PIN       PC1
#define RSSI_ADC_PIN                PC2

#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB14 , 3, -1) /* S1_IN */ \
    TIMER_PIN_MAP( 1, PB15 , 3, -1) /* S2_IN */ \
    TIMER_PIN_MAP( 2, PC6 , 2,  1) /* S3_IN DMA2_ST2 DMA2_ST2 */ \
    TIMER_PIN_MAP( 3, PC7 , 2,  1) /* S4_IN DMA2_ST3 DMA2_ST2 */ \
    TIMER_PIN_MAP( 4, PC8 , 2,  1) /* S5_IN DMA2_ST4 DMA2_ST2 */ \
    TIMER_PIN_MAP( 5, PC9 , 2,  0) /* S6_IN DMA2_ST7 */ \
    TIMER_PIN_MAP( 6, PB8 , 1,  0) /* S10_OUT 1 DMA1_ST7 */ \
    TIMER_PIN_MAP( 7, PA2 , 2,  0) /* S6_OUT  2 DMA1_ST0 */ \
    TIMER_PIN_MAP( 8, PA1 , 2,  0) /* S2_OUT  3 DMA1_ST4 */ \
    TIMER_PIN_MAP( 9, PA3 , 2,  0) /* S1_OUT  4 DMA1_ST1 DMA1_ST3 */ \
    TIMER_PIN_MAP( 10, PB5 , 1,  0) /* S4_OUT DMA1_ST5 */ \
    TIMER_PIN_MAP( 11, PA0 , 2,  0) /* S7_OUT DMA1_ST2 */ \
    TIMER_PIN_MAP( 12, PB9 , 1, -1) /* S5_OUT */ \
    TIMER_PIN_MAP( 13, PE6 , 1, -1) /* S3_OUT */ \
    TIMER_PIN_MAP( 14, PB3 , 1,  0) /* S8_OUT DMA1_ST6 */ \
    TIMER_PIN_MAP( 15, PB4 , 1,  0) /* S9_OUT DMA1_ST4 */

#define MOTOR1_PIN              PB8
#define MOTOR2_PIN              PA2
#define MOTOR3_PIN              PA1
#define MOTOR4_PIN              PA3
#define MOTOR5_PIN              PB5
#define MOTOR6_PIN              PA0
#define MOTOR7_PIN              PB9
#define MOTOR8_PIN              PE6
#define RX_PWM1_PIN             PB14
#define RX_PWM2_PIN             PB15
#define RX_PWM3_PIN             PC6
#define RX_PWM4_PIN             PC7
#define RX_PWM5_PIN             PC8
#define RX_PWM6_PIN             PC9
#define RX_PPM_PIN              PB14
#define LED_STRIP_PIN           PB3
