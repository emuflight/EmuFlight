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
#define BOARD_NAME        FF_RACEPIT_MINI
#define MANUFACTURER_ID   FFPV
#define TARGET_BOARD_IDENTIFIER "RACE"
#define USBD_PRODUCT_STRING     "RacePit"
#define USE_TARGET_CONFIG
#define ENABLE_DSHOT_DMAR          true

/*--------------LED----------------*/
#define LED0_PIN                PB9
#define LED1_PIN                PB8
/*---------------------------------*/

/*------------BEEPER---------------*/
#define USE_BEEPER
#define BEEPER_PIN              PC3
#define BEEPER_INVERTED
/*---------------------------------*/

/*---------- VTX POWER SWITCH---------*/
#define USE_PINIO
#define PINIO1_PIN              PC0 // VTX power switcher
#define USE_PINIOBOX
#define USE_PINIO2
#define PINIO2_PIN              PC8
#define USE_PINIOBOX2

/*----------CAMERA CONTROL---------*/
#define CAMERA_CONTROL_PIN      PA10
/*---------------------------------*/

/*------------SENSORS--------------*/
// MPU interrupt
#define USE_EXTI
#define MPU_INT_EXTI            PC4

#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define USE_GYRO
#define USE_ACC

#define MPU6000_CS_PIN          SPI1_NSS_PIN
#define MPU6000_SPI_BUS    SPIDEV_1

#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW180_DEG

#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW180_DEG
/*---------------------------------*/


/*-------------OSD-----------------*/
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      SPI2_NSS_PIN
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)
/*---------------------------------*/

/*------------FLASH----------------*/
#define FLASH_CS_PIN            PA15
#define FLASH_SPI_INSTANCE      SPI3

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
/*---------------------------------*/

/*-----------USB-UARTs-------------*/
#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PA9

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PC11
#define UART3_TX_PIN            PC10
#define INVERTER_PIN_UART3      PC15

#define USE_UART4
#define UART4_TX_PIN            PA0
#define UART4_RX_PIN            PA1

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define SERIAL_PORT_COUNT       7
/*---------------------------------*/

/*-------------SPIs----------------*/
#define USE_SPI

#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5
/*---------------------------------*/

/*-------------I2C-----------------*/
#define USE_I2C
#define USE_I2C_PULLUP
#define USE_I2C_DEVICE_3
#define I2C_DEVICE              (I2CDEV_3)
#define I2C3_SCL_PIN            PA8
#define I2C3_SDA_PIN            PC9
/*---------------------------------*/

/*-------------ADCs----------------*/
#define USE_ADC
#define ADC_INSTANCE ADC2
#define ADC2_DMA_OPT 1
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define VBAT_ADC_PIN                    PC2
#define CURRENT_METER_ADC_PIN           PC1
/*---------------------------------*/

/*-------------ESCs----------------*/
#define USE_SERIAL_4WAY_BLHELI_INTERFACE
#define ESCSERIAL_TIMER_TX_PIN  PB0  // (HARDWARE=0)
/*---------------------------------*/

/*--------DEFAULT VALUES-----------*/
#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART3
#define DEFAULT_FEATURES        (FEATURE_LED_STRIP | FEATURE_MOTOR_STOP)

/*---------------------------------*/

/*--------------TIMERS-------------*/
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB0 , 2,  0) /* S1_OUT - DMA1_ST7 */ \
    TIMER_PIN_MAP( 1, PB1 , 2,  0) /* S2_OUT - DMA1_ST2 */ \
    TIMER_PIN_MAP( 2, PB11 , 1,  1) /* S3_OUT - DMA1_ST6 */ \
    TIMER_PIN_MAP( 3, PB10 , 1,  0) /* S4_OUT - DMA1_ST1 */ \
    TIMER_PIN_MAP( 4, PA10 , 1,  -1) /* FC CAM - DMA1_ST3 */ \
    TIMER_PIN_MAP( 5, PB6 , 1,  0) /* LED    - DMA1_ST3 */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PB11
#define MOTOR4_PIN              PB10
#define LED_STRIP_PIN           PB6
/*---------------------------------*/
