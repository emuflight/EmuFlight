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
 *
 * Prepared by Kaio
 */
#pragma once

#define USE_TARGET_CONFIG

#define BOARD_NAME        GEPRCF722BT
#define MANUFACTURER_ID   GEPR
#define FC_TARGET_MCU     STM32F7X2

#define LED0_PIN PC15
#define LED1_PIN PC14

#define USE_BEEPER
#define BEEPER_PIN PB2
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR  true

#define USE_EXTI
#define MPU_INT_EXTI PC4
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500
#define USE_ACCGYRO_BMI270

#define ACC_MPU6000_ALIGN    CW0_DEG
#define GYRO_MPU6000_ALIGN   CW0_DEG
#define MPU6000_CS_PIN       PA4
#define MPU6000_SPI_BUS SPIDEV_1

// MPU6500 validity is doubtful
#define ACC_MPU6500_ALIGN    CW0_DEG
#define GYRO_MPU6500_ALIGN   CW0_DEG
#define MPU6500_CS_PIN       PA4
#define MPU6500_SPI_BUS SPIDEV_1

#define ACC_BMI270_ALIGN     CW0_DEG
#define GYRO_BMI270_ALIGN    CW0_DEG
#define BMI270_CS_PIN        PA4
#define BMI270_SPI_BUS  SPIDEV_1

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_BMP085
#define USE_BARO_MS5611
#define BARO_I2C_INSTANCE (I2CDEV_1)

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_I2C_INSTANCE (I2CDEV_2)

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE SPI2
#define MAX7456_SPI_CS_PIN PB12

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_SPI_INSTANCE SPI3
#define FLASH_CS_PIN PA15
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define USE_VCP
#define USE_USB_DETECT

#define USE_UART1
#define UART1_RX_PIN PB7
#define UART1_TX_PIN PB6

#define USE_UART2
#define UART2_RX_PIN PA3
#define UART2_TX_PIN PA2

#define USE_UART3
#define UART3_RX_PIN PB11
#define UART3_TX_PIN PB10

#define USE_UART4
#define UART4_RX_PIN PA1
#define UART4_TX_PIN PA0

#define USE_UART5
#define UART5_RX_PIN PD2
#define UART5_TX_PIN PC12

#define USE_UART6
#define UART6_RX_PIN PC7
#define UART6_TX_PIN PC6

#define SERIAL_PORT_COUNT 7     //USB + 6 UARTS

//#define ESCSERIAL_TIMER_TX_PIN PA3  //PPM

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN PA5
#define SPI1_SDI_PIN  PA6
#define SPI1_SDO_PIN  PA7

#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN PB13
#define SPI2_SDI_PIN  PB14
#define SPI2_SDO_PIN  PB15

#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN PC10
#define SPI3_SDI_PIN  PC11
#define SPI3_SDO_PIN  PB5

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C1_SCL_PIN PB8
#define I2C1_SDA_PIN PB9
#define I2C_DEVICE_1 (I2CDEV_1)

#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN PB10
#define I2C2_SDA_PIN PB11
#define I2C_DEVICE_2 (I2CDEV_2)

//For Bluetooth on/off with arming
#define USE_PINIO
#define PINIO1_PIN PB0
#define USE_PINIOBOX

#define USE_ADC
#define ADC3_DMA_OPT 0
#define VBAT_ADC_PIN PC1
#define CURRENT_METER_ADC_PIN PC3
#define RSSI_ADC_PIN PC2
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC


#define SERIALRX_PROVIDER SERIALRX_SBUS
#define SERIALRX_UART SERIAL_PORT_USART2

#define DEFAULT_RX_FEATURE FEATURE_RX_SERIAL


// PA9 and PA8 share DMA2 Stream 6 on option 0; PA8 uses option 1 (DMA2 Stream 1) so motors 1 to 4 have their own streams with DShot burst off
// PA9 stays on option 0, which shares DMA2 Stream 6 channel 0 with TIM1 CH1 requests; its other option is DMA2 Stream 2, held by PC8 whose other option is ADC1's DMA2 Stream 4
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PC8 , 2,  0) /* MOTOR4 */ \
    TIMER_PIN_MAP( 1, PC9 , 2,  0) /* MOTOR3 */ \
    TIMER_PIN_MAP( 2, PA8 , 1,  1) /* MOTOR 2 */ \
    TIMER_PIN_MAP( 3, PA9 , 1,  0) /* MOTOR 1 */ \
    TIMER_PIN_MAP( 4, PB3 , 1,  0) /* LED */

#define MOTOR1_PIN              PA9
#define MOTOR2_PIN              PA8
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PC8
#define LED_STRIP_PIN           PB3
