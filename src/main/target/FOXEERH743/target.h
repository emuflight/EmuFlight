/*
 * This file is part of EmuFlight. It is derived from Cleanflight and Betaflight.
 *
 * This is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 * You should have received a copy of the GNU General Public
 * License along with this software.
 * If not, see <http://www.gnu.org/licenses/>.
 */

// This resource file generated using https://github.com/nerdCopter/target-convert
// Commit: 215ae87 + 1 file changed, 31 insertions(+), 8 deletions(-)

#pragma once

#define BOARD_NAME        FOXEERH743
#define MANUFACTURER_ID   FOXE
#define FC_TARGET_MCU     STM32H743

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500
#define USE_GYRO_SPI_ICM42688P
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500
#define USE_ACC_SPI_ICM42688P
#define USE_BARO_DPS310
#define USE_FLASH
#define USE_FLASH_W25Q128FV
#define USE_MAX7456
#define USE_BARO

#define USE_VCP
#define USE_FLASHFS
#define USE_FLASH_M25P16    // 16MB Micron M25P16 driver; drives all unless QSPI
#define USE_OSD

#define USE_LED
#define LED0_PIN             PC13
#define LED_STRIP_PIN        PA8
#define USE_BEEPER
#define BEEPER_PIN           PD2
#define BEEPER_INVERTED
#define CAMERA_CONTROL_PIN   PB3

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN         PA5
#define SPI1_SDI_PIN         PA6
#define SPI1_SDO_PIN         PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN         PB13
#define SPI2_SDI_PIN         PB14
#define SPI2_SDO_PIN         PB15
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN         PC10
#define SPI3_SDI_PIN         PC11
#define SPI3_SDO_PIN         PC12

#define USE_SPI_GYRO
#define USE_EXTI
#define USE_GYRO_EXTI

#define USE_MPU_DATA_READY_SIGNAL

#define MPU_INT_EXTI         PD0

#define ACC_MPU6000_ALIGN        CW0_DEG
#define GYRO_MPU6000_ALIGN       CW0_DEG
#define MPU6000_CS_PIN           PB12
#define MPU6000_SPI_BUS          SPIDEV_2

#define ACC_MPU6500_ALIGN        CW0_DEG
#define GYRO_MPU6500_ALIGN       CW0_DEG
#define MPU6500_CS_PIN           PB12
#define MPU6500_SPI_BUS          SPIDEV_2

#define ACC_ICM42688P_ALIGN      CW0_DEG
#define GYRO_ICM42688P_ALIGN     CW0_DEG
#define ICM42688P_CS_PIN         PB12
#define ICM42688P_SPI_BUS        SPIDEV_2

#define USE_UART1
#define UART1_TX_PIN         PA9
#define UART1_RX_PIN         PA10
#define USE_UART2
#define UART2_TX_PIN         PA2
#define UART2_RX_PIN         PA3
#define USE_UART3
#define UART3_TX_PIN         PB10
#define UART3_RX_PIN         PB11
#define USE_UART4
#define UART4_TX_PIN         PA0
#define UART4_RX_PIN         PA1
#define USE_UART6
#define UART6_TX_PIN         PC6
#define UART6_RX_PIN         PC7
#define USE_UART7
#define UART7_TX_PIN         PE8
#define UART7_RX_PIN         PE7
#define USE_UART8
#define UART8_TX_PIN         PE1
#define UART8_RX_PIN         PE0
#define SERIALRX_UART                   SERIAL_PORT_USART1
#define SERIAL_PORT_COUNT 8

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE_1      (I2CDEV_1)
#define MAG_I2C_INSTANCE                I2CDEV_1
#define BARO_I2C_INSTANCE               I2CDEV_1
#define I2C1_SCL_PIN PB8
#define I2C1_SDA_PIN PB9

#define FLASH_CS_PIN         PA15
#define FLASH_SPI_INSTANCE              SPI3
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PA4
#define MAX7456_SPI_INSTANCE            SPI1

#define USE_ADC
#define VBAT_ADC_PIN PC3
#define CURRENT_METER_ADC_PIN PC2
#define RSSI_ADC_PIN PC5
#define ADC1_DMA_OPT                    8
#define ADC2_DMA_OPT                    9
#define ADC3_DMA_OPT                    10
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE 100


#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL

// Burst DShot shares one TIM_UP stream per timer, so motors need no per-channel stream
#define ENABLE_DSHOT_DMAR true
// PB4, PB5, PB0 and PB1 share DMA1 Stream 0 on option 0; motors 2 to 4 use options 1, 4 and 5 (DMA1 Streams 1, 4 and 5) so motors 1 to 4 have their own streams with DShot burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA8 , 1,  0) /* led strip */ \
    TIMER_PIN_MAP( 1, PB3 , 1,  0) /* cam ctrl */ \
    TIMER_PIN_MAP( 2, PB0 , 2,  4) /* motor 3 */ \
    TIMER_PIN_MAP( 3, PB1 , 2,  5) /* motor 4 */ \
    TIMER_PIN_MAP( 4, PB4 , 1,  0) /* motor 1 */ \
    TIMER_PIN_MAP( 5, PB5 , 1,  1) /* motor 2 */ \
    TIMER_PIN_MAP( 6, PD12 , 1,  6) /* motor 5 */ \
    TIMER_PIN_MAP( 7, PD13 , 1,  7) /* motor 6 */ \
    TIMER_PIN_MAP( 8, PC8 , 2,  2) /* motor 7 */ \
    TIMER_PIN_MAP( 9, PC9 , 2,  3) /* motor 8 */ \
    TIMER_PIN_MAP( 10, PE5 , 1, -1) /* servo 1; dma -1 in config (input only) */ \
    TIMER_PIN_MAP( 11, PE6 , 1, -1) /* servo 2; dma -1 in config (input only) */

#define MOTOR1_PIN              PB4
#define MOTOR2_PIN              PB5
#define MOTOR3_PIN              PB0
#define MOTOR4_PIN              PB1
#define MOTOR5_PIN              PD12
#define MOTOR6_PIN              PD13
#define MOTOR7_PIN              PC8
#define MOTOR8_PIN              PC9
#define SERVO1_PIN              PE5
#define SERVO2_PIN              PE6

// notice - this file was programmatically generated and may be incomplete.
