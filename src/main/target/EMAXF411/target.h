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

#define USE_TARGET_CONFIG

#define FC_TARGET_MCU     STM32F411
#define BOARD_NAME        EMAXF411
#define MANUFACTURER_ID   EMAX
#define USBD_PRODUCT_STRING     "EMAXF411"

#define LED0_PIN                PC13

#define USE_BEEPER
#define BEEPER_PIN              PC14
#define BEEPER_INVERTED

#define USE_SERIAL_4WAY_BLHELI_INTERFACE

// *************** Gyro & ACC **********************
#define USE_SPI
#define USE_SPI_DEVICE_1

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define MPU6000_CS_PIN          PA4
#define ICM20689_CS_PIN         PA4
#define MPU6000_SPI_BUS    SPIDEV_1
#define ICM20689_SPI_BUS   SPIDEV_1

#define USE_EXTI
#define USE_GYRO_EXTI
#define MPU_INT_EXTI         PB3
#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW180_DEG
#define USE_GYRO_SPI_ICM20689
#define ACC_ICM20689_ALIGN       CW180_DEG
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW180_DEG
#define USE_ACC_SPI_ICM20689
#define ACC_ICM20689_ALIGN       CW180_DEG
// *************** Baro **************************
#define USE_I2C

#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB8        // SCL pad
#define I2C1_SDA_PIN            PB9        // SDA pad

#define BARO_I2C_INSTANCE       (I2CDEV_1)

#define USE_GPS
#define USE_GPS_UBLOX
#define USE_GPS_NMEA

#define USE_BARO                          //External, connect to I2C1
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define USE_BARO_BMP085

#define USE_MAG
#define USE_MAG_HMC5883                   //External, connect to I2C1
#define USE_MAG_QMC5883

// *************** UART *****************************
#define USE_VCP
#define USB_DETECT_PIN          PC15
#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PB6

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       5

//#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
//#define SERIALRX_PROVIDER       SERIALRX_CRSF
//#define SERIALRX_UART           SERIAL_PORT_USART1

// *************** SPI3 CC2500 ***************************


#define SPI3_NSS_PIN            PA15
#define RX_SPI_CS_PIN           SPI3_NSS_PIN


#define USE_RX_SPI
#define RX_SPI_INSTANCE         SPI3
#define RX_CC2500_SPI_DISABLE_CHIP_DETECTION
#define RX_SPI_EXTI_PIN             PC14 //RX_SPI_EXTI
#define RX_SPI_LED_PIN              PB9 //RX_SPI_led
#define RX_SPI_LED_INVERTED
#define USE_RX_CC2500_SPI_PA_LNA
#define RX_CC2500_SPI_TX_EN_PIN      PA8 //RX_SPI_CC2500_TX_EN
#define RX_CC2500_SPI_LNA_EN_PIN     PA13 //RX_SPI_CC2500_LNA_EN
#define USE_RX_CC2500_SPI_DIVERSITY
#define RX_CC2500_SPI_ANT_SEL_PIN    PA14 //RX_SPI_C250_ANT_SEL
#define RX_SPI_BIND_PIN            PB2
#define USE_RX_FRSKY_SPI_D
#define USE_RX_FRSKY_SPI_X
#define USE_RX_REDPINE_SPI
#define USE_RX_SFHSS_SPI
#define DEFAULT_RX_FEATURE      FEATURE_RX_SPI
#define RX_SPI_DEFAULT_PROTOCOL RX_SPI_FRSKY_X
#define USE_RX_FRSKY_SPI_TELEMETRY

// *************** OSD/FLASH *****************************
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_OSD
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            PB2
#define FLASH_SPI_INSTANCE      SPI2

// *************** ADC *****************************
#define USE_ADC
#define ADC_INSTANCE         ADC1
#define ADC1_DMA_OPT            1  // DMA 2 Stream 4 Channel 0

#define VBAT_ADC_PIN            PA0
#define CURRENT_METER_ADC_PIN   PA1
#define RSSI_ADC_PIN            PB1
//#define EXTERNAL1_ADC_PIN       PA4

#define USE_LED_STRIP

#define CAMERA_CONTROL_PIN      PB10

#define ENABLE_DSHOT_DMAR       true
#define USE_PINIO
#define PINIO1_PIN              PB5  // VTX  switcher
//#define PINIO2_PIN              PA15 // Camera switcher
#define USE_PINIOBOX

#define DEFAULT_FEATURES                (FEATURE_SOFTSERIAL | FEATURE_LED_STRIP)
#define DEFAULT_CURRENT_METER_SCALE         179
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC


// PA10 uses option 1 (DMA2 Stream 6 channel 6); channel 0 would also take TIM1 CH1 and CH2 requests with DShot burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA2 , 3, -1) /* PWM1   1,2 */ \
    TIMER_PIN_MAP( 1, PA8 , 1,  1) /* S1_OUT 2,1 */ \
    TIMER_PIN_MAP( 2, PA9 , 1,  1) /* S2_OUT PWM2 2,2 */ \
    TIMER_PIN_MAP( 3, PA10 , 1,  1) /* S3_OUT PWM3 2,6 */ \
    TIMER_PIN_MAP( 4, PB0 , 2,  0) /* S4_OUT 1,7 */ \
    TIMER_PIN_MAP( 5, PB4 , 1,  0) /* S5_OUT 1,4 */ \
    TIMER_PIN_MAP( 6, PB1 , 2,  0) /* RSSI 1,1 */ \
    TIMER_PIN_MAP( 7, PA3 , 2,  1) /* PPM IN */ \
    TIMER_PIN_MAP( 8, PB10 , 1,  0) /* CAM CONTROL    1,5 */ \
    TIMER_PIN_MAP( 9, PA15 , 1,  0) /* Correct LED pad    1,5 */ \
    TIMER_PIN_MAP( 10, PB6 , 1,  0) /* TX1    1,5 */ \
    TIMER_PIN_MAP( 11, PB7 , 1,  0) /* RX1    1,5 */ \
    TIMER_PIN_MAP( 12, PB8 , 1,  0) /* I2C_SCL    1,5 */ \
    TIMER_PIN_MAP( 13, PA0 , 2,  0) /* NOT ACTUALLY LED    1,5 */

#define MOTOR1_PIN              PA8
#define MOTOR2_PIN              PA9
#define MOTOR3_PIN              PA10
#define MOTOR4_PIN              PB0
#define MOTOR5_PIN              PB4
#define RX_PWM1_PIN             PA2
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PA15
