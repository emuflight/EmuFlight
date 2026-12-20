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
#define BOARD_NAME        FF_PIKOF4OSD
#define MANUFACTURER_ID   FFPV
#define TARGET_BOARD_IDENTIFIER "PKOS"
#define USBD_PRODUCT_STRING     "PikoF4OSD"
#define USE_TARGET_CONFIG
/*--------------LED----------------*/
#define LED0_PIN                PB5
#define LED1_PIN                PB4
/*---------------------------------*/

/*------------BEEPER---------------*/
#define USE_BEEPER
#define BEEPER_PIN              PA14
#define BEEPER_INVERTED
/*---------------------------------*/

/*----------CAMERA CONTROL---------*/
// #define CAMERA_CONTROL_PIN      PB7
/*---------------------------------*/

/*------------SENSORS--------------*/
// MPU interrupt
#define USE_EXTI
#define MPU_INT_EXTI            PC4
//#define DEBUG_MPU_DATA_READY_INTERRUPT
#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define MPU6000_CS_PIN          PA15
#define MPU6000_SPI_BUS    SPIDEV_3

#define MPU6500_CS_PIN          PA15
#define MPU6500_SPI_BUS    SPIDEV_3

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW180_DEG

#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN      CW180_DEG

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW180_DEG

#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN       CW180_DEG
/*---------------------------------*/

/*-------------OSD-----------------*/
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI1
#define MAX7456_SPI_CS_PIN      PA4
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)
/*---------------------------------*/

/*-----------USB-UARTs-------------*/
#define USE_VCP
//#define USB_DETECT_PIN   PA8
//#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10
#define INVERTER_PIN_UART3      PC3

#define USE_UART4
#define UART4_TX_PIN            PA0
#define UART4_RX_PIN            PA1

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define SERIAL_PORT_COUNT       5


/*---------------------------------*/

/*-------------SPIs----------------*/
#define USE_SPI

#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12
/*---------------------------------*/

/*-------------ADCs----------------*/
#define USE_ADC
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define VBAT_ADC_PIN                    PC2
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define CURRENT_METER_ADC_PIN           PC1
#define DEFAULT_CURRENT_METER_SCALE     250
/*---------------------------------*/

/*-------------ESCs----------------*/
#define ESCSERIAL_TIMER_TX_PIN  PA3  // (HARDARE=0)
/*---------------------------------*/

/*--------DEFAULT VALUES-----------*/
#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART3

/*---------------------------------*/

/*--------------TIMERS-------------*/
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA3 , 1,  1) /* M1 */ \
    TIMER_PIN_MAP( 1, PB0 , 2,  0) /* M2 */ \
    TIMER_PIN_MAP( 2, PA2 , 1,  0) /* M3 */ \
    TIMER_PIN_MAP( 3, PB1 , 2,  0) /* M4 */ \
    TIMER_PIN_MAP( 4, PB14, 2,  0) /* M5 */ \
    TIMER_PIN_MAP( 5, PB15, 1,  0) /* M6 */ \
    TIMER_PIN_MAP( 6, PB7 , 1,  0) /* LED */

#define MOTOR1_PIN              PA3
#define MOTOR2_PIN              PB0
#define MOTOR3_PIN              PA2
#define MOTOR4_PIN              PB1
#define MOTOR5_PIN              PB14
#define MOTOR6_PIN              PB15
#define LED_STRIP_PIN           PB7
/*---------------------------------*/
