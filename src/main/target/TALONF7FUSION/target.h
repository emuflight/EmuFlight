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
#define BOARD_NAME        TALONF7FUSION
#define MANUFACTURER_ID   HENA
#define TARGET_BOARD_IDENTIFIER "TALN"
#define USBD_PRODUCT_STRING "TALONF7FUSION"

#define USE_TARGET_CONFIG

#define ENABLE_DSHOT_DMAR       true

#define USE_PINIO
#define PINIO1_PIN              PA14
#define USE_PINIOBOX

#define LED0_PIN                PB0
#define USE_BEEPER
#define BEEPER_PIN              PB4
#define BEEPER_INVERTED

//define camera control
#define CAMERA_CONTROL_PIN      PB3

#define USE_DUAL_GYRO
#define USE_MPU_DATA_READY_SIGNAL

#define USE_EXTI
#define GYRO_1_EXTI_PIN         PC4
#define GYRO_2_EXTI_PIN         PC14
#define MPU_INT_EXTI

#define USE_GYRO
#define USE_GYRO_SPI_MPU6500
#define USE_ACC
#define USE_ACC_SPI_MPU6500

#define GYRO_1_CS_PIN           PA4
#define GYRO_1_SPI_BUS     SPIDEV_1
#define GYRO_2_CS_PIN           PC13
#define GYRO_2_SPI_BUS     SPIDEV_1

#define ACC_MPU6500_1_ALIGN          CW0_DEG
#define GYRO_MPU6500_1_ALIGN         CW0_DEG
#define ACC_MPU6500_2_ALIGN          CW90_DEG
#define GYRO_MPU6500_2_ALIGN         CW90_DEG
#define GYRO_1_ALIGN                 GYRO_MPU6500_1_ALIGN
#define GYRO_2_ALIGN                 GYRO_MPU6500_2_ALIGN
#define ACC_1_ALIGN                  ACC_MPU6500_1_ALIGN
#define ACC_2_ALIGN                  ACC_MPU6500_2_ALIGN
#define GYRO_CONFIG_USE_GYRO_DEFAULT GYRO_CONFIG_USE_GYRO_BOTH

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      PA15
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN            PB12
#define FLASH_SPI_INSTANCE      SPI2

#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART4
#define UART4_RX_PIN            PA1
#define UART4_TX_PIN            PA0

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

//#define USE_SOFTSERIAL1
#define SERIAL_PORT_COUNT       7 //VCP, USART1, USART2,USART3,USART4,USART5,USART6

#define ESCSERIAL_TIMER_TX_PIN  PB8 // (Hardware=0, PPM)


#define USE_SPI
#define USE_SPI_DEVICE_1
#define USE_SPI_DEVICE_2
#define USE_SPI_DEVICE_3

#define SPI1_NSS_PIN             PA4
#define SPI1_SCK_PIN             PA5
#define SPI1_SDI_PIN             PA6
#define SPI1_SDO_PIN             PA7

#define SPI2_NSS_PIN             PB12
#define SPI2_SCK_PIN             PB13
#define SPI2_SDI_PIN             PB14
#define SPI2_SDO_PIN             PB15

#define SPI3_NSS_PIN             PA15
#define SPI3_SCK_PIN             PC10
#define SPI3_SDI_PIN             PC11
#define SPI3_SDO_PIN             PB5

#define USE_ADC
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define CURRENT_METER_ADC_PIN   PC1
#define VBAT_ADC_PIN            PC2
#define DEFAULT_VOLTAGE_METER_SCALE                 160
#define RSSI_ADC_PIN            PC3
#define DEFAULT_CURRENT_METER_SCALE        150                     // 3.3/120A  = 25mv/A

#define BINDPLUG_PIN            PB2
#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_UART           SERIAL_PORT_UART5


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB6 , 1,  0) /* M1 */ \
    TIMER_PIN_MAP( 1, PB7 , 1,  0) /* M2 */ \
    TIMER_PIN_MAP( 2, PB8 , 1,  0) /* M3 */ \
    TIMER_PIN_MAP( 3, PC8 , 2,  0) /* M4 */ \
    TIMER_PIN_MAP( 4, PA1 , 2,  0) /* M5 */ \
    TIMER_PIN_MAP( 5, PB9 , 1, -1) /* M6 */ \
    TIMER_PIN_MAP( 6, PC9 , 2,  0) /* M7 */ \
    TIMER_PIN_MAP( 7, PB1 , 2,  0) /* LED,M8 */ \
    TIMER_PIN_MAP( 8, PB3 , 1,  0) /* ANY */

#define MOTOR1_PIN              PB6
#define MOTOR2_PIN              PB7
#define MOTOR3_PIN              PB8
#define MOTOR4_PIN              PC8
#define MOTOR5_PIN              PA1
#define MOTOR6_PIN              PB9
#define MOTOR7_PIN              PC9
#define MOTOR8_PIN              PB1
#define LED_STRIP_PIN           PB1
