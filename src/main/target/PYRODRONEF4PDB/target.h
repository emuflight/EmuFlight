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
#define BOARD_NAME        PYRODRONEF4PDB
#define MANUFACTURER_ID   PYDR
#define TARGET_BOARD_IDENTIFIER "PYRO"
#define USBD_PRODUCT_STRING "PYRODRONEF4"

#define USE_TARGET_CONFIG

#define LED0_PIN                  PB4
#define USE_BEEPER
#define BEEPER_PIN                PB5
#define BEEPER_INVERTED

#define INVERTER_PIN_UART1        PC3       // PC3 used as sBUS inverter select GPIO
#define CAMERA_CONTROL_PIN        PB9       // define dedicated camera_osd_control pin

#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL

// DEFINE SPI USAGE
#define USE_SPI
#define USE_SPI_DEVICE_1

//  MPU 6000
#define MPU6000_CS_PIN            PA4
#define MPU6000_SPI_BUS      SPIDEV_1
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN       CW0_DEG
#define ACC_MPU6000_ALIGN        CW0_DEG

// DEFINE OSD
#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define USE_FLASH_W25Q128FV
#define USE_FLASH_M25P16    // 16MB Micron M25P16 driver; drives all unless QSPI
#define FLASH_CS_PIN         PC13
#define FLASH_SPI_INSTANCE   SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT



// DEFINE UART AND VCP
#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9
#define UART1_AHB1_PERIPHERALS  RCC_AHB1Periph_DMA2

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
#define SERIAL_PORT_COUNT       7 //VCP, USART1, USART2,USART3,USART4, USART5,USART6


#define ESCSERIAL_TIMER_TX_PIN  PB9  // (HARDARE=0,PPM)



//DEFINE BATTERY METER
#define USE_ADC
#define CURRENT_METER_ADC_PIN   PC1
#define VBAT_ADC_PIN            PC2
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_NONE
#define DEFAULT_CURRENT_METER_SCALE        250
#define DEFAULT_VOLTAGE_METER_SCALE                 160
#define USE_TRANSPONDER

// DEFINE DEFAULT FEATURE
#define DEFAULT_RX_FEATURE          FEATURE_RX_SERIAL


// DEFINE TIMERS
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB9 , 2, -1) /* CAMERA_CONTROL_PIN */ \
    TIMER_PIN_MAP( 1, PB1 , 2,  0) /* M1_OUT - D1_ST2_CH5 */ \
    TIMER_PIN_MAP( 2, PB0 , 3,  0) /* M2_OUT - D2_ST3_CH7 */ \
    TIMER_PIN_MAP( 3, PC9 , 2,  0) /* M3_OUT - D2_ST7_CH7 */ \
    TIMER_PIN_MAP( 4, PA8 , 1,  1) /* M4_OUT - D2_ST1_CH6 */ \
    TIMER_PIN_MAP( 5, PB8 , 1,  0) /* LED & MOTOR5 D1_ST7_CH2 */

#define MOTOR1_PIN              PB1
#define MOTOR2_PIN              PB0
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PA8
#define LED_STRIP_PIN           PB8
