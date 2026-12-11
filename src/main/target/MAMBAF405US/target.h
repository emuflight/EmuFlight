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
#define BOARD_NAME        MAMBAF405US
#define MANUFACTURER_ID   DIAT
#define USBD_PRODUCT_STRING "MAMBAF405US"

#define USE_TARGET_CONFIG

#define LED0_PIN                  PC15
#define LED1_PIN                  PC14

#define USE_BEEPER
#define BEEPER_PIN                PC13
#define BEEPER_INVERTED

#define USE_PINIO
#define PINIO1_PIN                PB0
#define USE_PINIOBOX

#define ENABLE_DSHOT_DMAR        true

#define CAMERA_CONTROL_PIN        PB8
#define INVERTER_PIN_UART1        PC0

#define USE_EXTI
#define MPU_INT_EXTI              PC4
#define USE_MPU_DATA_READY_SIGNAL

#define MPU6000_CS_PIN            PA4
#define MPU6000_SPI_BUS      SPIDEV_1
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN        CW180_DEG
#define ACC_MPU6000_ALIGN         CW180_DEG

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE      SPI2
#define MAX7456_SPI_CS_PIN        PB12
#define MAX7456_SPI_CLK           (SPI_CLOCK_STANDARD)
#define MAX7456_RESTORE_CLK       (SPI_CLOCK_FAST)

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN              PA15
#define FLASH_SPI_INSTANCE        SPI3

#define USE_BARO
#define USE_BARO_MS5611
#define USE_BARO_BMP280
#define USE_BARO_BMP085

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C_DEVICE              (I2CDEV_2)
#define I2C2_SCL_PIN            NONE        // SCL pad  PB10, shared with UART3TX
#define I2C2_SDA_PIN            NONE        // SDA pad  PB11, shared with UART3RX
#define BARO_I2C_INSTANCE       (I2CDEV_2)

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883

#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN            PC5

#define USE_UART1
#define UART1_RX_PIN              PB7
#define UART1_TX_PIN              PB6

#define USE_UART2
#define UART2_RX_PIN              PA3
#define UART2_TX_PIN              PA2

#define USE_UART3
#define UART3_RX_PIN              PB11
#define UART3_TX_PIN              PB10

#define USE_UART4
#define UART4_RX_PIN              PA1
#define UART4_TX_PIN              PA0

#define USE_UART5
#define UART5_RX_PIN              PD2
#define UART5_TX_PIN              PC12

#define USE_UART6
#define UART6_RX_PIN              PC7
#define UART6_TX_PIN              PC6

#define USE_SOFTSERIAL1

#define SERIAL_PORT_COUNT        8 //VCP, USART1, USART3,USART4, USART6, SOFT_SERIAL1

#define ESCSERIAL_TIMER_TX_PIN    PB9

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN              PA4
#define SPI1_SCK_PIN              PA5
#define SPI1_SDI_PIN              PA6
#define SPI1_SDO_PIN              PA7

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN              PB12
#define SPI2_SCK_PIN              PB13
#define SPI2_SDI_PIN              PB14
#define SPI2_SDO_PIN              PB15

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN              PA15
#define SPI3_SCK_PIN              PC10
#define SPI3_SDI_PIN              PC11
#define SPI3_SDO_PIN              PB5

#define USE_ADC
#define CURRENT_METER_ADC_PIN     PC3
#define VBAT_ADC_PIN              PC1
#define RSSI_ADC_PIN              PC2
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define DEFAULT_RX_FEATURE        FEATURE_RX_SERIAL
#define DEFAULT_CURRENT_METER_SCALE 250


// PA9 and PA8 share DMA2 Stream 6 on option 0; PA8 uses option 1 (DMA2 Stream 1) so motors 1 to 4 have their own streams with DShot burst off
// PA9 stays on option 0, which shares DMA2 Stream 6 channel 0 with TIM1 CH1 requests; its other option is DMA2 Stream 2, held by PC8 whose other option is ADC1's DMA2 Stream 4
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB8 , 1,  0) \
    TIMER_PIN_MAP( 1, PA9 , 1,  0) \
    TIMER_PIN_MAP( 2, PA8 , 1,  1) \
    TIMER_PIN_MAP( 3, PC9 , 2,  0) \
    TIMER_PIN_MAP( 4, PC8 , 2,  0) \
    TIMER_PIN_MAP( 5, PB3 , 1,  0) \
    TIMER_PIN_MAP( 6, PB9 , 2, -1)

#define MOTOR1_PIN              PA9
#define MOTOR2_PIN              PA8
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PC8
#define RX_PPM_PIN              PB9
#define LED_STRIP_PIN           PB3
