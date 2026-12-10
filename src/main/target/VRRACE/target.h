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
#define BOARD_NAME        VRRACE
#define MANUFACTURER_ID   LEGA
#define TARGET_BOARD_IDENTIFIER "VRRA"

#define USBD_PRODUCT_STRING "VRRACE"

#define LED0_PIN PD14
#define LED1_PIN PD15
#define USE_BEEPER
#define BEEPER_PIN PA0
#define BEEPER_INVERTED

#define INVERTER_PIN_UART6 PD7

#define MPU6500_CS_PIN        PE10
#define MPU6500_SPI_BUS  SPIDEV_2

#define USE_ACC
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN CW270_DEG

#define USE_GYRO
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN CW270_DEG

// MPU6500 interrupts
#define USE_EXTI
#define MPU_INT_EXTI PD10
#define USE_MPU_DATA_READY_SIGNAL

/*
#define USE_BARO
#define USE_BARO_MS5611
#define MS5611_I2C_INSTANCE I2CDEV_1

#define USE_SDCARD

#define SDCARD_DETECT_INVERTED

#define SDCARD_DETECT_PIN                   PD2
#define SDCARD_SPI_INSTANCE                 SPI2
#define SDCARD_SPI_CS_PIN                   PB12
*/

/*
#define SDCARD_DETECT_PIN                   PD2

#define SDCARD_SPI_INSTANCE                 SPI3
#define SDCARD_SPI_CS_PIN                   PB3
*/

// SPI2 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
/*
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
*/
// Divide to under 25MHz for normal operation:
/*
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER     4 // 21MHz
*/


/*
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN          PB3
#define FLASH_SPI_INSTANCE    SPI3
*/

#define USE_VCP
#define USB_DETECT_PIN   PA9
//#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN PB7
#define UART1_TX_PIN PB6

#define USE_UART2
#define UART2_RX_PIN PD6
#define UART2_TX_PIN PD5

#define USE_UART3
#define UART3_RX_PIN PD9
#define UART3_TX_PIN PD8

#define USE_UART6
#define UART6_RX_PIN PC7
#define UART6_TX_PIN PC6

#define USE_SOFTSERIAL1

#define SOFTSERIAL1_RX_PIN      PE13 // PWM 3
#define SOFTSERIAL1_TX_PIN      PE11 // PWM 2

#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT 8 //VCP, USART1, USART2, USART3, USART6, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PE9  // (HARDARE=0,PPM)


#define USE_SPI
#define USE_MAX7456

#define USE_SPI_DEVICE_1

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PE10
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

/*
#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PB3
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define USE_I2C_PULLUP
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB9
*/

#define USE_ADC
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define VBAT_ADC_PIN                PC0
#define RSSI_ADC_PIN                PB1
#define CURRENT_METER_ADC_PIN       PA5

#undef USE_LED_STRIP

#define DEFAULT_FEATURES        (FEATURE_SOFTSERIAL)
#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS

//#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA1 , 1,  0) /* M1 */ \
    TIMER_PIN_MAP( 1, PA2 , 1,  0) /* M2 */ \
    TIMER_PIN_MAP( 2, PA3 , 1,  0) /* M3 */ \
    TIMER_PIN_MAP( 3, PB5 , 1,  0) /* M4 */ \
    TIMER_PIN_MAP( 4, PB0 , 2,  0) /* M5 */ \
    TIMER_PIN_MAP( 5, PB1 , 2,  0) /* M6 */ \
    TIMER_PIN_MAP( 6, PE9 , 1,  0) /* PPM,R1 */ \
    TIMER_PIN_MAP( 7, PE11, 1,  0) /* R2 */ \
    TIMER_PIN_MAP( 8, PE13, 1,  0) /* R3 */ \
    TIMER_PIN_MAP( 9, PE14, 1,  0) /* R4 */

#define MOTOR1_PIN              PA1
#define MOTOR2_PIN              PA2
#define MOTOR3_PIN              PA3
#define MOTOR4_PIN              PB5
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB1
#define RX_PWM1_PIN             PE9
#define RX_PWM2_PIN             PE11
#define RX_PWM3_PIN             PE13
#define RX_PWM4_PIN             PE14
#define RX_PPM_PIN              PE9
