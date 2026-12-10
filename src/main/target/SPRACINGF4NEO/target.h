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
#define BOARD_NAME        SPRACINGF4NEO
#define MANUFACTURER_ID   SPRO
#define TARGET_BOARD_IDENTIFIER             "SP4N"
#define USE_TARGET_CONFIG

#define USBD_PRODUCT_STRING                 "SP Racing F4 NEO"

#define LED0_PIN                        PA0
#define LED1_PIN                        PB1

#define USE_BEEPER
#define BEEPER_PIN                          PC15
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR                   true

#define INVERTER_PIN_UART2              PB2

#define USE_EXTI
#define MPU_INT_EXTI                        PC13

#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define USE_MAG_DATA_READY_SIGNAL
#define ENSURE_MAG_DATA_READY_IS_HIGH

#define USE_GYRO
#define USE_GYRO_SPI_MPU6500

#define USE_ACC
#define USE_ACC_SPI_MPU6500

#define ACC_MPU6500_ALIGN                   CW0_DEG
#define GYRO_MPU6500_ALIGN                  CW0_DEG

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_MS5611

#define USE_MAG
#define USE_MAG_AK8975
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883

#define USE_VCP
#define USE_UART1
#define USE_UART2
#define USE_UART3
#define USE_UART4
#define USE_UART5
#define SERIAL_PORT_COUNT                   6

#define UART1_TX_PIN                        PA9
#define UART1_RX_PIN                        PA10

#define UART2_TX_PIN                        PA2
#define UART2_RX_PIN                        PA3

#define UART3_TX_PIN                        PB10
#define UART3_RX_PIN                        PB11

#define UART4_TX_PIN                        PC10
#define UART4_RX_PIN                        PC11

#define UART5_TX_PIN                        PC12
#define UART5_RX_PIN                        PD2

#define ESCSERIAL_TIMER_TX_PIN              PA3  // (Hardware=0)

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE                          (I2CDEV_1) // PB6/SCL, PB7/SDA

#define I2C1_SCL_PIN                    PB8
#define I2C1_SDA_PIN                    PB9

#define USE_SPI
#define USE_SPI_DEVICE_1 // MPU
#define USE_SPI_DEVICE_2 // SDCard
#define USE_SPI_DEVICE_3 // External (MAX7456 & RTC6705)

#define SPI1_NSS_PIN                        PA4
#define SPI1_SCK_PIN                        PA5
#define SPI1_SDI_PIN                        PA6
#define SPI1_SDO_PIN                        PA7

#define SPI2_NSS_PIN                        PB12
#define SPI2_SCK_PIN                        PB13
#define SPI2_SDI_PIN                        PB14
#define SPI2_SDO_PIN                        PB15

#define SPI3_NSS_PIN                        PA15
#define SPI3_SCK_PIN                        PB3
#define SPI3_SDI_PIN                        PB4
#define SPI3_SDO_PIN                        PB5

// Bus Switched Device, Device B.
#define USE_VTX_RTC6705
#define VTX_RTC6705_OPTIONAL    // VTX/OSD board is OPTIONAL

#define RTC6705_CS_PIN                      PC4
#define RTC6705_SPI_INSTANCE                SPI3
#define RTC6705_POWER_PIN                   PC3

#define USE_RTC6705_CLK_HACK
#define RTC6705_CLK_PIN                     SPI3_SCK_PIN

// Bus Switched Device, Device A.
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE                SPI3
#define MAX7456_SPI_CS_PIN                  PA15

//#define MAX7456_DMA_CHANNEL_TX              DMA1_Stream5
//#define MAX7456_DMA_CHANNEL_RX              DMA1_Stream0
//#define MAX7456_DMA_IRQ_HANDLER_ID          DMA1_ST0_HANDLER

#define USE_SDCARD

#define SDCARD_DETECT_INVERTED
#define SDCARD_DETECT_PIN                   PC14

#define SDCARD_SPI_INSTANCE                 SPI2
#define SDCARD_SPI_CS_PIN                   SPI2_NSS_PIN

// SPI3 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER     4 // 21MHz


#define MPU6500_CS_PIN                      SPI1_NSS_PIN
#define MPU6500_SPI_BUS                SPIDEV_1

#define USE_ADC
#define ADC_INSTANCE                        ADC1
#define ADC1_DMA_OPT 0

#define VBAT_ADC_PIN                        PC1
#define CURRENT_METER_ADC_PIN               PC2
#define RSSI_ADC_PIN                        PC0

#define DEFAULT_CURRENT_METER_SCALE         300

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define USE_TRANSPONDER

#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT

#define DEFAULT_RX_FEATURE                  FEATURE_RX_SERIAL
#define DEFAULT_FEATURES                    (FEATURE_TRANSPONDER | FEATURE_RSSI_ADC | FEATURE_LED_STRIP)

#define GPS_UART                            SERIAL_PORT_USART3

#define SERIALRX_UART                       SERIAL_PORT_USART2
#define SERIALRX_PROVIDER                   SERIALRX_SBUS

#define TELEMETRY_UART                      SERIAL_PORT_UART5
#define TELEMETRY_PROVIDER_DEFAULT          FUNCTION_TELEMETRY_SMARTPORT

#define USE_BUTTONS // Physically located on the optional OSD/VTX board.
#define BUTTON_A_PIN                    PB0

// FIXME While it's possible to use the button on the OSD/VTX board for binding enabling it here will break binding unless you have the OSD/VTX connected.
//#define BINDPLUG_PIN                        BUTTON_A_PIN


// Additional 2 PWM channels available on UART3 RX/TX pins
// However, when using led strip the timer cannot be used, but no code appears to prevent that right now
// Additional 2 PWM channels available on UART1 RX/TX pins
// However, when using transponder the timer cannot be used, but no code appears to prevent that right now
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA3 , 3, -1) \
    TIMER_PIN_MAP( 1, PA2 , 3, -1) /* PPM / PWM1 / UART2 RX */ \
    TIMER_PIN_MAP( 2, PC8 , 2,  1) /* D(2,4,7) ESC 1 */ \
    TIMER_PIN_MAP( 3, PC7 , 2,  1) /* D(2,3,7) ESC 2 */ \
    TIMER_PIN_MAP( 4, PC9 , 2,  0) /* D(2,7,7) ESC 3 */ \
    TIMER_PIN_MAP( 5, PC6 , 2,  1) /* D(2,2,7) ESC 4 */ \
    TIMER_PIN_MAP( 6, PB6 , 1,  0) /* D(1,0,2) ESC 5 / Conflicts with USART5_RX / SPI3_RX - SPI3_RX can be mapped to DMA1_ST3_CH0 */ \
    TIMER_PIN_MAP( 7, PB7 , 1,  0) /* D(1,3,2) ESC 6 / Conflicts with USART3_RX */ \
    TIMER_PIN_MAP( 8, PA1 , 1,  0) /* D(1,6,3) LED Strip */ \
    TIMER_PIN_MAP( 9, PB10 , 1,  0) /* D(1,1,3) ESC 7 / Shared with UART3 TX PIN and SPI3 TX (OSD) */ \
    TIMER_PIN_MAP( 10, PB11 , 1,  1) /* D(1,6,3) ESC 8 / Shared with UART3 RX PIN */ \
    TIMER_PIN_MAP( 11, PA8 , 1,  0) /* D(2,6,0) Transponder */ \
    TIMER_PIN_MAP( 12, PA9 , 1,  0) /* PWM3 */ \
    TIMER_PIN_MAP( 13, PA10 , 1,  0) /* PWM3 */

#define MOTOR1_PIN              PC8
#define MOTOR2_PIN              PC7
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PC6
#define MOTOR5_PIN              PB6
#define MOTOR6_PIN              PB7
#define MOTOR7_PIN              PB10
#define MOTOR8_PIN              PB11
#define SERVO1_PIN              PA9
#define SERVO2_PIN              PA10
#define RX_PWM1_PIN             PA3
#define RX_PWM2_PIN             PA2
#define RX_PWM3_PIN             PA9
#define RX_PWM4_PIN             PA10
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PA1
#define TRANSPONDER_PIN         PA8
