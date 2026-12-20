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
#define BOARD_NAME        BLUEJAYF4
#define MANUFACTURER_ID   BKMN
#define TARGET_BOARD_IDENTIFIER "BJF4"
#define USE_TARGET_CONFIG
#define TARGET_VALIDATECONFIG
#define TARGET_PREINIT

#define USBD_PRODUCT_STRING     "BlueJayF4"

#define USE_HARDWARE_REVISION_DETECTION
#define HW_PIN                  PB2

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC

#define LED0_PIN                PB6
#define LED1_PIN                PB5
#define LED2_PIN                PB4

#define USE_BEEPER
#define BEEPER_PIN              PC1
#define BEEPER_OPT              PB7
#define BEEPER_INVERTED

#define INVERTER_PIN_UART6      PB15
//#define INVERTER_PIN_UART1     PC9

#define UART1_INVERTER          PC9

// MPU6500 interrupt
#define USE_EXTI
#define MPU_INT_EXTI            PC5
#define USE_MPU_DATA_READY_SIGNAL
//#define DEBUG_MPU_DATA_READY_INTERRUPT

#define MPU6500_CS_PIN          PC4
#define MPU6500_SPI_BUS    SPIDEV_1

#define USE_ACC
#define USE_ACC_MPU6500
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN       CW0_DEG

#define USE_GYRO
#define USE_GYRO_MPU6500
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN      CW0_DEG

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
//#define USE_MAG_AK8963
#define HMC5883_I2C_INSTANCE    I2CDEV_1

#define USE_BARO
#define USE_BARO_MS5611
#define MS5611_I2C_INSTANCE     I2CDEV_1

#define USE_SDCARD

#define SDCARD_DETECT_INVERTED

#define SDCARD_DETECT_PIN                   PD2
#define SDCARD_SPI_INSTANCE                 SPI3
#define SDCARD_SPI_CS_PIN                   PA15

// SPI2 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER     4 // 21MHz


// Performance logging for SD card operations:
// #define AFATFS_USE_INTROSPECTIVE_LOGGING

#define FLASH_CS_PIN            PB7
#define FLASH_SPI_INSTANCE      SPI3

#define USE_FLASHFS
#define USE_FLASH_M25P16

#define USE_VCP
//#define USB_DETECT_PIN   PA8
//#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

// Provisioning for UART4 on motor outputs 1 & 2
// Keep pins NONE here to avoid UART4 showing up unless explicitly resource-mapped.
#define USE_UART4
#define UART4_RX_PIN            NONE // PA1
#define UART4_TX_PIN            NONE // PA0

#define USE_SOFTSERIAL1
// Since PB0 (motor 5) and PB1 (motor 6) are assigned with N-channels, these pin can not handle input.
// Therefore, receiving function of SOFTSERIAL1 can only be assigned to PB3 (DEBUG).
// Default defined here is to use DEBUG for half-duplex serial, suitable for VTX (SmartAudio or Tramp) controls.
// For non-half-duplex requirement (full-duplex or simplex in either direction), assign PB3 to RX and PB0 or PB1 to TX.
#define SOFTSERIAL1_RX_PIN      NONE
#define SOFTSERIAL1_TX_PIN      PB3  // DEBUG

#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       7

#define ESCSERIAL_TIMER_TX_PIN  PC7  // (HARDARE=0,PPM)

#define USE_SPI

#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PC4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PB7
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB9
#define USE_I2C_PULLUP

#define USE_ADC
#define VBAT_ADC_PIN            PC3
#define CURRENT_METER_ADC_PIN   PC2

#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART6


// * - Support HEXA-Dshot - S5_OUT, S6_OUT are N-channels, which are only capable of outputs. (E.g., motors, servos, LED strip, PWM outputs.) - Input is only available on DEBUG pad. See comment on SOFTSERIAL1 in target.h for details.
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PC7 , 1,  0) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PA0 , 2,  0) /* S1_OUT - DMA1_ST2 */ \
    TIMER_PIN_MAP( 2, PA1 , 2,  0) /* S2_OUT - DMA1_ST4 */ \
    TIMER_PIN_MAP( 3, PA2 , 2,  0) /* S3_OUT - DMA1_ST0 */ \
    TIMER_PIN_MAP( 4, PA3 , 2,  1) /* S4_OUT - DMA1_ST3 (Could be DMA1_ST1 with dmaopt=0) */ \
    TIMER_PIN_MAP( 5, PB0 , 1,  0) /* S5_OUT - DMA2_ST6 */ \
    TIMER_PIN_MAP( 6, PB1 , 3,  0) /* S6_OUT - DMA2_ST2 */ \
    TIMER_PIN_MAP( 7, PB3 , 1,  0) /* DEBUG  - DMA1_ST6 */

#define MOTOR1_PIN              PA0
#define MOTOR2_PIN              PA1
#define MOTOR3_PIN              PA2
#define MOTOR4_PIN              PA3
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB1
#define RX_PPM_PIN              PC7
#define LED_STRIP_PIN           PB0
