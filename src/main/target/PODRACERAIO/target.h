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

#define FC_TARGET_MCU     STM32F411
#define BOARD_NAME        PODRACERAIO
#define MANUFACTURER_ID   TEBS
#define TARGET_BOARD_IDENTIFIER "TEBS"
#define USBD_PRODUCT_STRING     "PODRACERAIO"

// ******* LEDs and BEEPER ********

#define LED0_PIN                PC13


#define USE_BEEPER
#define BEEPER_PIN              PB2
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true

// ******* INVERTER PIN ********

//#define INVERTER_PIN_UART1      PB10

// ******* GYRO and ACC ********

#define USE_EXTI
#define MPU_INT_EXTI            PC15
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO

#define USE_ACC

#define MPU6000_CS_PIN           PA15
#define MPU6000_SPI_BUS     SPIDEV_3

#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW90_DEG

#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW90_DEG

// *************** Baro **************************
#define USE_I2C

#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB8        // SCL pad
#define I2C1_SDA_PIN            PB9        // SDA pad
#define BARO_I2C_INSTANCE       (I2CDEV_1)

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define USE_BARO_BMP085

// ******* OSD ********

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI1
#define MAX7456_SPI_CS_PIN      PB10

// ******* SERIAL ********

#define USE_VCP

#define USE_UART1
#define UART1_TX_PIN            PA9
#define UART1_RX_PIN            PA10

#define USE_UART2
#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PA3

// Soft-serial is off by default. Vendor GPS install remaps the LED pad (PA8) and the
// SmartAudio pad (PA9, shared with UART1_TX) to soft-serial and disables LED and SmartAudio.
// To follow it, wire the GPS per the vendor diagram, then in the CLI:
//   feature SOFTSERIAL
//   resource SERIAL_RX 11 A09   (and SERIAL_TX 11 A08 if the GPS needs TX)
// PA9 stays in TIMER_PIN_MAPPING so this remap can claim the pin.
#define USE_SOFTSERIAL1
//#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       4 //VCP, USART1, USART2, SOFTSERIAL

//#define ESCSERIAL_TIMER_TX_PIN  PB9  // (HARDARE=0,PPM)

// ******* SPI ********

#define USE_SPI

#define USE_SPI_DEVICE_1
//#define SPI1_NSS_PIN            PB10
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_3
//#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

// ******* ADC ********

#define USE_ADC
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define ADC_INSTANCE            ADC1  // Default added
#define ADC1_DMA_OPT 0
#define VBAT_ADC_PIN            PB1
//#define RSSI_ADC_PIN            PB1
#define CURRENT_METER_ADC_PIN   PA4


// ******* FEATURES ********

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_UART           SERIAL_PORT_USART2
#define SERIALRX_PROVIDER       SERIALRX_CRSF

#define DEFAULT_CURRENT_METER_SCALE                      250                    // 3.3/120A  = 25mv/A


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA0 , 1,  0) /* M1 */ \
    TIMER_PIN_MAP( 1, PA1 , 1,  0) /* M2 */ \
    TIMER_PIN_MAP( 2, PB6 , 1,  0) /* M3 */ \
    TIMER_PIN_MAP( 3, PB7 , 1,  0) /* M4 */ \
    TIMER_PIN_MAP( 4, PA3 , 3, -1) /* PPM */ \
    TIMER_PIN_MAP( 5, PA8 , 1,  0) /* LED */ \
    TIMER_PIN_MAP( 6, PA9 , 1,  0) /* vendor GPS soft-serial remap */

#define MOTOR1_PIN              PA0
#define MOTOR2_PIN              PA1
#define MOTOR3_PIN              PB6
#define MOTOR4_PIN              PB7
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PA8
