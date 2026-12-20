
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
#define BOARD_NAME        PYRODRONEF7
#define MANUFACTURER_ID   PYDR
#define TARGET_BOARD_IDENTIFIER "PYDR"
#define USBD_PRODUCT_STRING "PYRODRONEF7"
#define USE_TARGET_CONFIG

#define ENABLE_DSHOT_DMAR       true

#define LED0_PIN                PB0
#define USE_BEEPER
#define BEEPER_PIN              PB4
#define BEEPER_INVERTED


#define USE_PINIO
#define PINIO1_PIN              PC13                  // VTX power switcher
#define USE_PINIOBOX

//define camera control
#define CAMERA_CONTROL_PIN PB3

#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL
//MPU-6000
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_GYRO
#define USE_GYRO_SPI_MPU6000

#define GYRO_MPU6000_ALIGN      CW0_DEG
#define ACC_MPU6000_ALIGN       CW0_DEG
#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      PA15
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define USE_VCP
#define USE_FLASH_M25P16    // 16MB Micron M25P16 driver; drives all unless QSPI
#define FLASH_CS_PIN         PB12
#define FLASH_SPI_INSTANCE   SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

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

#define USE_I2C
#define USE_I2C_DEVICE_2       // External I2C
#define I2C_DEVICE               (I2CDEV_2)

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
#define DEFAULT_VOLTAGE_METER_SCALE                 110
#define RSSI_ADC_PIN            PC3
#define DEFAULT_CURRENT_METER_SCALE 250                     // 3.3/120A  = 25mv/A

#define BINDPLUG_PIN            PB2
#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_UART           SERIAL_PORT_UART5


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB3 , 1,  0) /* pin B03: TIM2 CH2 (AF1) // USE FOR CAMERA CONTROL */ \
    TIMER_PIN_MAP( 1, PB6 , 1,  0) /* pin B06: TIM4 CH1 (AF2) // D1-ST0                   MOTOR1 */ \
    TIMER_PIN_MAP( 2, PB7 , 1,  0) /* pin B07: TIM4 CH2 (AF2) // D1-ST3                   MOTOR2 */ \
    TIMER_PIN_MAP( 3, PB8 , 1,  0) /* pin B08: TIM4 CH3 (AF2) // D1-ST7                   MOTOR3 */ \
    TIMER_PIN_MAP( 4, PC8 , 2,  0) /* pin C08: TIM8 CH3 (AF3) // D2-ST2/D2-ST4            MOTOR4 */ \
    TIMER_PIN_MAP( 5, PA1 , 2,  0) /* pin A01: TIM5 CH2 (AF2) // D1-ST4                   MOTOR5 */ \
    TIMER_PIN_MAP( 6, PB9 , 1, -1) /* pin B09: TIM4 CH4 (AF2) // NONE  TIM4_UP_D1-ST6     MOTOR6 */ \
    TIMER_PIN_MAP( 7, PC9 , 2,  0) /* pin C09: TIM8 CH4 (AF3) // D2-ST7                   MOTOR7 */ \
    TIMER_PIN_MAP( 8, PB1 , 2,  0) /* pin B01: TIM3 CH4 (AF2) // D1-ST2                   LED/MOTOR5 */ \
    TIMER_PIN_MAP( 9, PA3 , 3, -1) /* pin A03: TIM9 CH2 (AF3) */ \
    TIMER_PIN_MAP( 10, PB0 , 1,  0) /* pin B00: TIM1 CH2N (AF1) */ \
    TIMER_PIN_MAP( 11, PA0 , 2,  0) /* pin A00: TIM5 CH1 (AF2) */ \
    TIMER_PIN_MAP( 12, PC6 , 1,  0) /* pin C06: TIM3 CH1 (AF2) */ \
    TIMER_PIN_MAP( 13, PC7 , 2,  1) /* pin C07: TIM8 CH2 (AF3) */ \
    TIMER_PIN_MAP( 14, PB5 , 1,  0) /* pin B05: TIM3 CH2 (AF2) */

#define MOTOR1_PIN              PB6
#define MOTOR2_PIN              PB7
#define MOTOR3_PIN              PB8
#define MOTOR4_PIN              PC8
#define MOTOR5_PIN              PA1
#define MOTOR6_PIN              PB9
#define MOTOR7_PIN              PC9
#define MOTOR8_PIN              PB1
#define LED_STRIP_PIN           PB1
