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
#define BOARD_NAME        BEEROTORF4
#define MANUFACTURER_ID   RCTI
#define TARGET_BOARD_IDENTIFIER "BRF4"

#define USBD_PRODUCT_STRING "BeeRotorF4"

#define LED0_PIN                PB4

#define USE_BEEPER
#define BEEPER_PIN              PB3
#define BEEPER_INVERTED

// Burst required: per-channel DShot puts M4 and M7 on DMA1_ST5, shared with OSD TX
#define ENABLE_DSHOT_DMAR       true

// ICM20689 interrupt
#define USE_EXTI
#define MPU_INT_EXTI            PA8
//#define DEBUG_MPU_DATA_READY_INTERRUPT
#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define ICM20689_CS_PIN          SPI1_NSS_PIN
#define ICM20689_SPI_BUS    SPIDEV_1

#define USE_ACC
#define USE_ACC_SPI_ICM20689
#define ACC_ICM20689_ALIGN       CW270_DEG

#define USE_GYRO
#define USE_GYRO_SPI_ICM20689
#define GYRO_ICM20689_ALIGN      CW270_DEG

#define USE_BARO
#define USE_BARO_BMP280

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      SPI3_NSS_PIN

#define MAX7456_DMA_CHANNEL_TX              DMA1_Stream5
#define MAX7456_DMA_CHANNEL_RX              DMA1_Stream0
#define MAX7456_DMA_IRQ_HANDLER_ID          DMA1_ST0_HANDLER

#define USE_SDCARD

#define SDCARD_DETECT_PIN       PC3
#define SDCARD_DETECT_INVERTED
#define SDCARD_SPI_INSTANCE     SPI2
#define SDCARD_SPI_CS_PIN       SPI2_NSS_PIN

// SPI2 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER     4 // 21MHz


#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PC5

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9
#define UART1_AHB1_PERIPHERALS  RCC_AHB1Periph_DMA2

//SerialRX
#define USE_UART2
#define UART2_RX_PIN            PA3 //Shared with PPM
#define UART2_TX_PIN            PA2

#define INVERTER_PIN_UART2      PC15

//Telemetry
#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define INVERTER_PIN_UART3      PC14

#define SERIAL_PORT_COUNT 4

#define ESCSERIAL_TIMER_TX_PIN  PA3  // (HARDARE=0,PPM)

#define USE_SPI

//ICM20689
#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

//SDCard
#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

//MAX7456 / SPI RX
#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12
//#define SPI_RX_CS_PIN           PD2

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB6
#define I2C1_SDA_PIN            PB7

#define USE_ADC
#define ADC1_DMA_OPT 0

#define VBAT_ADC_PIN            PC0

#define CURRENT_METER_ADC_PIN   PC1

#define RSSI_ADC_PIN            PC2

#define USE_TRANSPONDER

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART2

#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA3 , 3, -1) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PB0 , 1,  0) /* M1 - DMAR: DMA2_ST5 */ \
    TIMER_PIN_MAP( 2, PB1 , 3,  1) /* M2 - DMAR: DMA2_ST1 */ \
    TIMER_PIN_MAP( 3, PA1 , 1,  0) /* M3 - DMAR: DMA1_ST7 */ \
    TIMER_PIN_MAP( 4, PA0 , 1,  0) /* M4 - per-channel DMA1_ST5 (conflicts with M7, OSD TX); TIM5_UP burst is DMA1_ST0 = OSD RX */ \
    TIMER_PIN_MAP( 5, PC6 , 1,  0) /* M5 - DMAR: DMA1_ST2 */ \
    TIMER_PIN_MAP( 6, PC7 , 2,  0) /* M6 - */ \
    TIMER_PIN_MAP( 7, PB5 , 1,  0) /* M7 - DMAR: DMA1_ST2 */ \
    TIMER_PIN_MAP( 8, PB9 , 1, -1) /* M8 - DMAR: DMA1_ST6 */ \
    TIMER_PIN_MAP( 9, PB8 , 1,  0) /* LED_STRIP / TRANSPONDER - DMA1_ST7 (can be used for DShot, conflicts with OSD TX) */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PA1
#define MOTOR4_PIN              PA0
#define MOTOR5_PIN              PC6
#define MOTOR6_PIN              PC7
#define MOTOR7_PIN              PB5
#define MOTOR8_PIN              PB9
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PB8
#define TRANSPONDER_PIN         PB8 // EF-only: not in the reference config
