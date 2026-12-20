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

#define TARGET_MANUFACTURER_IDENTIFIER "IFRC"
#define USBD_PRODUCT_STRING "IFLIGHT_F745_AIO"

#define FC_TARGET_MCU     STM32F745
#define BOARD_NAME        IFLIGHT_F745_AIO
#define MANUFACTURER_ID   IFRC

#define LED0_PIN   PC13

#define USE_BEEPER
#define BEEPER_PIN PD15
#define BEEPER_INVERTED

#define MPU6000_CS_PIN        PA4
#define MPU6000_SPI_BUS  SPIDEV_1

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN CW0_DEG

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN CW0_DEG

// MPU6000 interrupts
#define USE_MPU_DATA_READY_SIGNAL
#define MPU_INT_EXTI PD0
#define USE_EXTI

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_I2C_INSTANCE           (I2CDEV_2)

//#define MAG_HMC5883_ALIGN CW270_DEG_FLIP
//#define MAG_HMC5883_ALIGN CW90_DEG

#define USE_BARO
#define USE_BARO_MS5611
#define USE_BARO_BMP280
#define USE_BARO_DPS310
#define BARO_I2C_INSTANCE           (I2CDEV_1)


#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN   PC4

#define USE_UART1
#define UART1_RX_PIN PA10
#define UART1_TX_PIN PA9

#define USE_UART2
#define UART2_RX_PIN PA3
#define UART2_TX_PIN PA2

#define USE_UART3
#define UART3_RX_PIN PB11
#define UART3_TX_PIN PB10

#define USE_UART4
#define UART4_RX_PIN PA1
#define UART4_TX_PIN PA0

#define USE_UART7
#define UART7_RX_PIN PE7
#define UART7_TX_PIN PE8

#define SERIAL_PORT_COUNT 6 //VCP, USART1, USART2, USART3, UART4, USART7

#define USE_SPI
#define USE_SPI_DEVICE_1
#define USE_SPI_DEVICE_3
#define USE_SPI_DEVICE_4

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define SPI4_SCK_PIN            PE2
#define SPI4_SDI_PIN            PE5
#define SPI4_SDO_PIN            PE6

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI4
#define MAX7456_SPI_CS_PIN      PE4
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25N01G
#define FLASH_CS_PIN            PA15
#define FLASH_SPI_INSTANCE      SPI3

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE                  (I2CDEV_1)
#define I2C1_SCL_PIN           PB8
#define I2C1_SDA_PIN           PB9

#define USE_ADC
#define VBAT_ADC_PIN                PC3
#define CURRENT_METER_ADC_PIN       PC2
#define RSSI_ADC_PIN                PC5
#define ADC_INSTANCE                ADC1
#define ADC1_DMA_OPT 1
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define DEFAULT_CURRENT_METER_SCALE     100

#define USE_LED_STRIP

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB0 , 2,  0) /* M1 */ \
    TIMER_PIN_MAP( 1, PB1 , 2,  0) /* M2 */ \
    TIMER_PIN_MAP( 2, PE9 , 1,  2) /* M3 */ \
    TIMER_PIN_MAP( 3, PE11, 1,  1) /* M4 */ \
    TIMER_PIN_MAP( 4, PB4 , 1,  0) /* M5 */ \
    TIMER_PIN_MAP( 5, PB5 , 1,  0) /* M6 */ \
    TIMER_PIN_MAP( 6, PC8 , 2,  1) /* ANY */ \
    TIMER_PIN_MAP( 7, PE13, 1,  1) \
    TIMER_PIN_MAP( 8, PD12, 1,  0) /* LED */ \
    TIMER_PIN_MAP( 9, PB10, 1,  0) /* UART3_TX */ \
    TIMER_PIN_MAP(10, PB11, 1,  0) /* UART3_RX */ \
    TIMER_PIN_MAP(11, PC6 , 2,  0) \
    TIMER_PIN_MAP(12, PC7 , 2,  1) \
    TIMER_PIN_MAP(13, PA3 , 1,  0) /* UART2_RX */ \
    TIMER_PIN_MAP(14, PA2 , 3, -1) /* UART2_TX */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PE9
#define MOTOR4_PIN              PE11
#define MOTOR5_PIN              PB4
#define MOTOR6_PIN              PB5
#define LED_STRIP_PIN           PD12
