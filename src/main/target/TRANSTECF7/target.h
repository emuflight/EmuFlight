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
#define BOARD_NAME        TRANSTECF7
#define MANUFACTURER_ID   TTRH
#define USBD_PRODUCT_STRING             "TRANSTECF7"
#define TARGET_MANUFACTURER_IDENTIFIER  "TTRH"
#define USE_TARGET_CONFIG


#define ENABLE_DSHOT_DMAR               true

//Aux
#define LED0_PIN                        PA14

#define USE_PINIO
#define PINIO1_PIN                      PB12        //VTX Power Switch
#define USE_PINIOBOX

#define USE_BEEPER
// XXX CAMERA_CONTROL_PIN is deprecated.
// XXX Target maintainer must add a TIMER_PIN_MAPPING entry for PB8 and define CAMERA_CONTROL_PIN
//#define CAMERA_CONTROL_PIN              PB8         //Camera OSD


// *************** Gyro & ACC ***************
#define USE_ACC
#define USE_ACC_SPI_MPU6000


#define USE_EXTI
#define MPU_INT_EXTI                    PC3
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN              CW180_DEG_FLIP
#define MPU6000_CS_PIN                  PC2
#define MPU6000_SPI_BUS            SPIDEV_1


#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN                    PA5
#define SPI1_SDI_PIN                    PA6
#define SPI1_SDO_PIN                    PA7

// *************** I2C ***************
#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE                      (I2CDEV_1)
#define I2C1_SCL_PIN                    PB6         // SCL pad
#define I2C1_SDA_PIN                    PB7         // SDA pad
#define USE_I2C_PULLUP

// *************** OSD ***************
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN                    PB13
#define SPI2_SDI_PIN                    PB14
#define SPI2_SDO_PIN                    PB15

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE            SPI2
#define MAX7456_SPI_CS_PIN              PB10
#define MAX7456_SPI_CLK                 (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK             (SPI_CLOCK_FAST)

// *************** UART ***************
#define USE_VCP
#define USB_DETECT_PIN                  PA4
#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN                    PA10
#define UART1_TX_PIN                    PA9

#define USE_UART2
#define UART2_RX_PIN                    PA3
#define UART2_TX_PIN                    PA2

#define USE_UART3
#define UART3_RX_PIN                    PC11
#define UART3_TX_PIN                    PC10

#define USE_UART4
#define UART4_RX_PIN                    PA1
#define UART4_TX_PIN                    PA0

#define USE_UART5
#define UART5_RX_PIN                    PD2
#define UART5_TX_PIN                    PC12

#define SERIAL_PORT_COUNT               6


#define USE_OSD
#define DEFAULT_FEATURES                (FEATURE_SOFTSERIAL)
#define DEFAULT_RX_FEATURE              FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER               SERIALRX_SBUS
#define SERIALRX_UART                   SERIAL_PORT_UART5

// *************** ADC ****************************
#define USE_ADC
#define ADC_INSTANCE                    ADC1    // Default added
#define ADC1_DMA_OPT                    1       // DMA 2 Stream 4 Channel 0

#define VBAT_ADC_PIN                    PC0
#define CURRENT_METER_ADC_PIN           PC1
#define RSSI_ADC_PIN                    PB5

#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB0 , 2,  0) /* S1 */ \
    TIMER_PIN_MAP( 1, PB1 , 2,  0) /* S2 */ \
    TIMER_PIN_MAP( 2, PC6 , 2,  1) /* S3 */ \
    TIMER_PIN_MAP( 3, PC7 , 2,  1) /* S4 */ \
    TIMER_PIN_MAP( 4, PB3 , 1,  0) /* S5 */ \
    TIMER_PIN_MAP( 5, PB4 , 1,  0) /* S6 */ \
    TIMER_PIN_MAP( 6, PB8 , 1,  0) /* Cam Control */ \
    TIMER_PIN_MAP( 7, PA15 , 1,  0) /* LED STRIP */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PC6
#define MOTOR4_PIN              PC7
#define MOTOR5_PIN PB3
#define MOTOR6_PIN PB4
#define RX_PWM1_PIN             PB8
#define LED_STRIP_PIN           PA15
