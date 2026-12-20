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
#define BOARD_NAME        F4BY
#define MANUFACTURER_ID   FOSS
#define TARGET_BOARD_IDENTIFIER "F4BY"

#define USBD_PRODUCT_STRING     "Swift-Flyer F4BY"

#define LED0_PIN                PE3 // Blue LED
#define LED1_PIN                PE2 // Red LED
#define LED2_PIN                PE1 // Blue LED

#define USE_BEEPER
#define BEEPER_PIN              PE5

#define INVERTER_PIN_UART6      PD3



// MPU6000 interrupts
#define USE_EXTI
#define MPU_INT_EXTI            PB0
#define USE_MPU_DATA_READY_SIGNAL

#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW90_DEG

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW90_DEG

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_HMC5883_ALIGN       CW90_DEG

#define USE_BARO
#define USE_BARO_MS5611

#define USE_SDCARD

#define SDCARD_SPI_INSTANCE     SPI2
#define SDCARD_SPI_CS_PIN       PE15

// SPI2 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER     4 // 21MHz



#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PA9

#define USE_UART1
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PB6
#define UART1_AHB1_PERIPHERALS  RCC_AHB1Periph_DMA2

#define USE_UART2
#define UART2_RX_PIN            PD6
#define UART2_TX_PIN            PD5

#define USE_UART3
#define UART3_RX_PIN            PD9
#define UART3_TX_PIN            PD8

#define USE_UART4
#define UART4_RX_PIN            PC11
#define UART4_TX_PIN            PC10

//#define USE_UART5  - error in DMA!!!
//#define UART5_RX_PIN            PD2
//#define UART5_TX_PIN            PC12

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       8 //VCP, UART1, UART2, UART3, UART4, UART6, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PA0  // (HARDARE=8)

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7
#define SPI1_NSS_PIN            NONE

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            NONE
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5


#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C_DEVICE              (I2CDEV_2)
#define USE_I2C_PULLUP
#define I2C2_SCL_PIN            PB10
#define I2C2_SDA_PIN            PB11

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define USE_ADC
#define VBAT_ADC_PIN            PC3
#define CURRENT_METER_ADC_PIN   PC2
#define RSSI_ADC_PIN            PC1

#undef USE_LED_STRIP

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS

#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PC9 , 1,  0) /* S1_IN */ \
    TIMER_PIN_MAP( 1, PC8 , 1,  0) /* S2_IN */ \
    TIMER_PIN_MAP( 2, PC6 , 1,  0) /* S3_IN */ \
    TIMER_PIN_MAP( 3, PC7 , 1,  0) /* S4_IN */ \
    TIMER_PIN_MAP( 4, PD15 , 1, -1) /* S5_IN */ \
    TIMER_PIN_MAP( 5, PD14 , 1,  0) /* S6_IN */ \
    TIMER_PIN_MAP( 6, PD13 , 1,  0) /* S7_IN */ \
    TIMER_PIN_MAP( 7, PD12 , 1,  0) /* S8_IN */ \
    TIMER_PIN_MAP( 8, PA0 , 1,  0) /* S1_OUT */ \
    TIMER_PIN_MAP( 9, PA1 , 1,  0) /* S2_OUT */ \
    TIMER_PIN_MAP( 10, PA2 , 2,  0) /* S3_OUT */ \
    TIMER_PIN_MAP( 11, PA3 , 2,  0) /* S4_OUT */ \
    TIMER_PIN_MAP( 12, PE9 , 1,  0) /* S5_OUT */ \
    TIMER_PIN_MAP( 13, PE11 , 1,  0) /* S6_OUT */ \
    TIMER_PIN_MAP( 14, PE13 , 1,  0) /* S7_OUT */ \
    TIMER_PIN_MAP( 15, PE14 , 1,  0) /* S8_OUT */ \
    TIMER_PIN_MAP( 16, PE6 , 1, -1) /* sonar echo if needed */

#define MOTOR1_PIN              PA0
#define MOTOR2_PIN              PA1
#define MOTOR3_PIN              PA2
#define MOTOR4_PIN              PA3
#define MOTOR5_PIN              PE9
#define MOTOR6_PIN              PE11
#define MOTOR7_PIN              PE13
#define MOTOR8_PIN              PE14
#define RX_PWM1_PIN             PC9
#define RX_PWM2_PIN             PC8
#define RX_PWM3_PIN             PC6
#define RX_PWM4_PIN             PC7
#define RX_PWM5_PIN             PD15
#define RX_PWM6_PIN             PD14
#define RX_PWM7_PIN             PD13
#define RX_PWM8_PIN             PD12
