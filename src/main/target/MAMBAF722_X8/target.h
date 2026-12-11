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

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        MAMBAF722_X8
#define MANUFACTURER_ID   DIAT
#define TARGET_BOARD_IDENTIFIER "MBF7"
#define USBD_PRODUCT_STRING     "MAMBAF722"

// ******* LEDs and BEEPER ********

#define LED0_PIN                PC15
#define LED1_PIN                PC14

#define USE_BEEPER
#define BEEPER_PIN              PB2
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true

#define USE_PINIO
#define PINIO1_PIN PB0 // Bluetooth mode control, PB0 is connected to the 36 pin (P2.0) of the Bluetooth chip. Replace PB0 with the pin for your flight control and 36-pin connection

#define CAMERA_CONTROL_PIN      NONE  // define dedicated camera osd pin

// ******* GYRO and ACC ********

#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_ACC

#define MPU6000_CS_PIN           PA4
#define MPU6000_SPI_BUS     SPIDEV_1
#define MPU6500_CS_PIN         MPU6000_CS_PIN
#define MPU6500_SPI_BUS   MPU6000_SPI_BUS

#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6000_ALIGN      CW180_DEG
#define GYRO_MPU6500_ALIGN    CW180_DEG

#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6000_ALIGN       CW180_DEG
#define ACC_MPU6500_ALIGN     CW180_DEG

// *************** Baro ************************
#define USE_BARO
#define USE_BARO_MS5611
#define USE_BARO_BMP280
#define USE_BARO_BMP085

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define BARO_I2C_INSTANCE       (I2CDEV_1)
#define I2C1_SCL_PIN            PB8        // SCL pad  PB10, shared with UART3TX
#define I2C1_SDA_PIN            PB9       // SDA pad  PB11, shared with UART3RX

//*********** Magnetometer / Compass *************
#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_I2C_INSTANCE        (I2CDEV_1)

// ******* SERIAL ********

#define USE_VCP
#define USE_UART1
#define USE_UART2
#define USE_UART3
#define USE_UART4
#define USE_UART5
#define USE_UART6

#define UART1_TX_PIN            PB6
#define UART1_RX_PIN            PB7

#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PA3

#define UART3_TX_PIN            PB10
#define UART3_RX_PIN            PB11

#define UART4_TX_PIN            PA0
#define UART4_RX_PIN            PA1

#define UART5_TX_PIN            PC12
#define UART5_RX_PIN            PD2

#define UART6_TX_PIN            PC6
#define UART6_RX_PIN            PC7

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       9 //VCP, UART1-UART6 , 2 x Soft Serial

// ******* SPI ********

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
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PB5

// ******* ADC ********

#define USE_ADC
#define ADC_INSTANCE            ADC3
#define ADC3_DMA_OPT 0

#define VBAT_ADC_PIN            PC1
#define RSSI_ADC_PIN            PC2
#define CURRENT_METER_ADC_PIN   PC3
#define EXTERNAL1_ADC_PIN       PC0

// ******* OSD ********

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      SPI2_NSS_PIN

//******* FLASH ********

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN            SPI3_NSS_PIN
#define FLASH_SPI_INSTANCE      SPI3

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

// ******* FEATURES ********

#define USE_OSD

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_UART           SERIAL_PORT_USART1
#define SERIALRX_PROVIDER       SERIALRX_SBUS

#define DEFAULT_FEATURES                (FEATURE_SOFTSERIAL)
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC

#define ESCSERIAL_TIMER_TX_PIN NONE


// PA8 and PA9 share DMA2 Stream 6 on option 0; PA8 uses option 1 (DMA2 Stream 1) so motors 1 to 4 have their own streams with DShot burst off
// PA9 stays on option 0, which shares DMA2 Stream 6 channel 0 with TIM1 CH1 requests; its other option is DMA2 Stream 2, which SPI1 receive needs, so with DShot burst off it keeps option 0
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB9 , 2, -1) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PC8 , 2,  1) /* S1_OUT – UP2-1 */ \
    TIMER_PIN_MAP( 2, PC9 , 2,  0) /* S2_OUT – UP2-1 */ \
    TIMER_PIN_MAP( 3, PA8 , 1,  1) /* S3_OUT – UP2-5 */ \
    TIMER_PIN_MAP( 4, PA9 , 1,  0) /* S4_OUT – UP2-5 */ \
    TIMER_PIN_MAP( 5, PB0 , 2,  0) /* S5_OUT - */ \
    TIMER_PIN_MAP( 6, PB1 , 2,  0) /* S6_OUT - */ \
    TIMER_PIN_MAP( 7, PA10 , 1,  0) /* S7_OUT – */ \
    TIMER_PIN_MAP( 8, PB4 , 1,  0) /* S8_OUT - */ \
    TIMER_PIN_MAP( 9, PB8 , 1,  0) /* FC CAM – DMA1_ST7 */ \
    TIMER_PIN_MAP( 10, PB3 , 1,  0) /* LED_STRIP – DMA1_ST6 */

#define MOTOR1_PIN              PC8
#define MOTOR2_PIN              PC9
#define MOTOR3_PIN              PA8
#define MOTOR4_PIN              PA9
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB1
#define MOTOR7_PIN              PA10
#define MOTOR8_PIN              PB4
#define RX_PPM_PIN              PB9 // EF-only: not in the reference config
#define LED_STRIP_PIN           PB3
