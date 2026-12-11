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
#define BOARD_NAME        NUCLEOF722
#define MANUFACTURER_ID   STMI
#define TARGET_BOARD_IDENTIFIER "NU72"

#define USBD_PRODUCT_STRING "NucleoF722"

//#define USE_ESC_TELEMETRY

#define LED0_PIN   PB7  // blue
#define LED1_PIN   PB14 // red

//#define USE_BEEPER
//#define BEEPER_PIN PA0
//#define BEEPER_INVERTED

#define USE_ACC
#define USE_FAKE_ACC
#define USE_ACC_MPU6050
#define ACC_MPU6050_ALIGN CW270_DEG

#define USE_GYRO
#define USE_FAKE_GYRO
#define USE_GYRO_MPU6050
#define GYRO_MPU6050_ALIGN CW270_DEG

// MPU6050 interrupts
#define USE_MPU_DATA_READY_SIGNAL
#define MPU_INT_EXTI PB15
#define USE_EXTI

#define USE_MAG
#define USE_FAKE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_HMC5883_ALIGN CW270_DEG_FLIP

#define USE_BARO
#define USE_FAKE_BARO
#define USE_BARO_MS5611


#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN   PA9

//#define USE_UART1
//#define UART1_RX_PIN PA10
//#define UART1_TX_PIN PA9

#define USE_UART2
#define UART2_RX_PIN PD6
#define UART2_TX_PIN PD5

#define USE_UART3
#define UART3_RX_PIN PD9
#define UART3_TX_PIN PD8

#define USE_UART4
//#define UART4_RX_PIN PC11  // Used for SDIO
//#define UART4_TX_PIN PC10  // Used for SDIO
#define UART4_RX_PIN PA1
#define UART4_TX_PIN PA0

//#define USE_UART5
//#define UART5_RX_PIN PD2  // Used for SDIO
//#define UART5_TX_PIN PC12  // Used for SDIO

//#define USE_UART6
#define UART6_RX_PIN PC7
#define UART6_TX_PIN PC6

//#define USE_UART7
#define UART7_RX_PIN PE7
#define UART7_TX_PIN PE8

//#define USE_UART8
#define UART8_RX_PIN PE0
#define UART8_TX_PIN PE1

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT 6 //VCP, USART2, USART3, UART4, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PB15 // (Hardware=0, PPM)

#define USE_SPI
#define USE_SPI_DEVICE_1
#define USE_SPI_DEVICE_4

#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define SPI4_NSS_PIN            PE11
#define SPI4_SCK_PIN            PE12
#define SPI4_SDI_PIN            PE13
#define SPI4_SDO_PIN            PE14

#define USE_SDCARD

//#define SDCARD_DETECT_INVERTED
//#define SDCARD_DETECT_PIN                   PF14

//#define SDCARD_SPI_INSTANCE                 SPI4
//#define SDCARD_SPI_CS_PIN                   SPI4_NSS_PIN

//#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 422kHz
// Divide to under 25MHz for normal operation:
//#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER 8 // 27MHz


#define USE_SDCARD_SDIO
#define SDCARD_SDIO_DMA_OPT 0
#define SDCARD_SPI_CS_PIN NONE //This is not used on SDIO, has to be kept for now to keep compiler happy

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE                  (I2CDEV_1)
#define I2C1_SCL_PIN                PB8
#define I2C1_SDA_PIN                PB9

#define USE_ADC
#define VBAT_ADC_PIN                PA3
#define CURRENT_METER_ADC_PIN       PC0
#define RSSI_ADC_PIN                PC3

//#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS

// Burst DShot shares one TIM_UP stream per timer, so motors need no per-channel stream
#define ENABLE_DSHOT_DMAR true
// PB9 sits on TIM4 CH4, which has no DMA request, so DShot cannot drive it with burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB15, 3, -1) /* PPM,R1 */ \
    TIMER_PIN_MAP( 1, PC6 , 2,  0) /* R2 */ \
    TIMER_PIN_MAP( 2, PC7 , 2,  1) /* R3 */ \
    TIMER_PIN_MAP( 3, PB8 , 1,  0) /* M1 */ \
    TIMER_PIN_MAP( 4, PA3 , 1,  1) /* M2 */ \
    TIMER_PIN_MAP( 5, PB5 , 1,  0) /* M3 */ \
    TIMER_PIN_MAP( 6, PB9 , 1, -1) /* M4 */ \
    TIMER_PIN_MAP( 7, PE6 , 1, -1) /* M5 */ \
    TIMER_PIN_MAP( 8, PB4 , 1,  0) /* M6 */

#define MOTOR1_PIN              PB8
#define MOTOR2_PIN              PA3
#define MOTOR3_PIN              PB5
#define MOTOR4_PIN              PB9
#define MOTOR5_PIN              PE6
#define MOTOR6_PIN              PB4
#define RX_PWM1_PIN             PB15
#define RX_PWM2_PIN             PC6
#define RX_PWM3_PIN             PC7
#define RX_PPM_PIN              PB15
