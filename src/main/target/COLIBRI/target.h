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
#define BOARD_NAME        COLIBRI
#define MANUFACTURER_ID   TEBS
#define TARGET_BOARD_IDENTIFIER "COLI"

#define USBD_PRODUCT_STRING "Colibri"

#define SYSTEM_HSE_MHZ         16

#define LED0_PIN                PC14
#define LED1_PIN                PC13

#define USE_BEEPER
#define BEEPER_PIN              PC5

#define INVERTER_PIN_UART2      PB2 // PB2 used as inverter select GPIO

#define MPU6000_CS_PIN          PC4
#define MPU6000_SPI_BUS    SPIDEV_1

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW270_DEG_FLIP

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW270_DEG_FLIP

// MPU6000 interrupts
#define USE_EXTI
#define MPU_INT_EXTI            PC0
#define USE_MPU_DATA_READY_SIGNAL

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_HMC5883_ALIGN       CW270_DEG_FLIP

#define MAG_INT_EXTI            PC1
#define USE_MAG_DATA_READY_SIGNAL
#define ENSURE_MAG_DATA_READY_IS_HIGH

#define USE_BARO
#define USE_BARO_MS5611

#define FLASH_CS_PIN            PB12
#define FLASH_SPI_INSTANCE      SPI2

#define USE_FLASHFS
#define USE_FLASH_M25P16


#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PA9

#define USE_UART1
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PB6
#define UART1_AHB1_PERIPHERALS  RCC_AHB1Periph_DMA2

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

//#define USE_UART4
#define UART4_RX_PIN PC11
#define UART4_TX_PIN PC10

//#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       6 //VCP, UART1, UART2, UART3, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PA10  // (HARDARE=0,PPM)

#define USE_SPI

#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PC4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PC2
#define SPI2_SDO_PIN            PC3

#define USE_I2C
#define USE_I2C_DEVICE_3
#define I2C_DEVICE              (I2CDEV_3)
#define I2C3_SCL_PIN            PA8
#define I2C3_SDA_PIN            PC9

// alternative defaults for Colibri/Gemini target
#define USE_TARGET_CONFIG

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL


// Motor pads PB15, PB14, PB8 and PB9 sit on timers without DMA; only bitbang DShot can drive them
#define DEFAULT_DSHOT_BITBANG   DSHOT_BITBANG_ON

#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA10 , 1,  0) /* S1_IN */ \
    TIMER_PIN_MAP( 1, PC6 , 2,  0) /* S2_IN */ \
    TIMER_PIN_MAP( 2, PC7 , 2,  0) /* S3_IN */ \
    TIMER_PIN_MAP( 3, PC8 , 2,  0) /* S4_IN */ \
    TIMER_PIN_MAP( 4, PA15 , 1,  0) /* S5_IN */ \
    TIMER_PIN_MAP( 5, PB3 , 1,  0) /* S6_IN */ \
    TIMER_PIN_MAP( 6, PA0 , 2,  0) /* S7_IN */ \
    TIMER_PIN_MAP( 7, PA1 , 2,  0) /* S8_IN */ \
    TIMER_PIN_MAP( 8, PB0 , 2,  0) /* S1_OUT */ \
    TIMER_PIN_MAP( 9, PB4 , 1,  0) /* S2_OUT */ \
    TIMER_PIN_MAP( 10, PB1 , 2,  0) /* S3_OUT */ \
    TIMER_PIN_MAP( 11, PB15 , 3, -1) /* S4_OUT */ \
    TIMER_PIN_MAP( 12, PB5 , 1,  0) /* S5_OUT */ \
    TIMER_PIN_MAP( 13, PB14 , 3, -1) /* S6_OUT */ \
    TIMER_PIN_MAP( 14, PB8 , 2, -1) /* S7_OUT */ \
    TIMER_PIN_MAP( 15, PB9 , 2, -1) /* S8_OUT */ \
    TIMER_PIN_MAP( 16, PB7 , 1,  0) /* S8_OUT */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB4
#define MOTOR3_PIN              PB1
#define MOTOR4_PIN              PB15
#define MOTOR5_PIN              PB5
#define MOTOR6_PIN              PB14
#define MOTOR7_PIN              PB8
#define MOTOR8_PIN              PB9
#define RX_PWM1_PIN             PA10
#define RX_PWM2_PIN             PC6
#define RX_PWM3_PIN             PC7
#define RX_PWM4_PIN             PC8
#define RX_PWM5_PIN             PA15
#define RX_PWM6_PIN             PB3
#define RX_PWM7_PIN             PA0
#define RX_PWM8_PIN             PA1
#define RX_PPM_PIN              PA10
#define LED_STRIP_PIN           PB7
