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
#define TARGET_VALIDATECONFIG

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        DALRCF722DUAL
#define MANUFACTURER_ID   DALR
#define TARGET_BOARD_IDENTIFIER "DLF7"
#define USBD_PRODUCT_STRING  "DALRCF722DUAL"

#define ENABLE_DSHOT_DMAR       true
#define LED0_PIN                PC14
#define CAMERA_CONTROL_PIN      PB1

#define USE_BEEPER
#define BEEPER_PIN              PC13
#define BEEPER_INVERTED

#define USE_DUAL_GYRO
#define USE_EXTI
#define GYRO_1_EXTI_PIN         PB10
#define GYRO_2_EXTI_PIN         PC4
#define MPU_INT_EXTI

#define GYRO_1_CS_PIN                       PB0
#define GYRO_1_SPI_BUS                 SPIDEV_1
#define GYRO_2_CS_PIN                       PA4
#define GYRO_2_SPI_BUS                 SPIDEV_1

#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500

#define ACC_MPU6000_1_ALIGN           CW180_DEG
#define GYRO_MPU6000_1_ALIGN          CW180_DEG
#define GYRO_1_ALIGN                GYRO_MPU6000_1_ALIGN
#define ACC_1_ALIGN                 ACC_MPU6000_1_ALIGN

#define ACC_MPU6500_2_ALIGN         CW0_DEG
#define GYRO_MPU6500_2_ALIGN        CW0_DEG
#define GYRO_2_ALIGN                GYRO_MPU6500_2_ALIGN
#define ACC_2_ALIGN                 ACC_MPU6500_2_ALIGN

#define GYRO_CONFIG_USE_GYRO_DEFAULT GYRO_CONFIG_USE_GYRO_1

#define USE_BARO
#define USE_BARO_MS5611

#define USE_MAG
#define USE_MAG_HMC5883

#define USE_VCP
#define USE_UART1
#define USE_UART2
#define USE_UART3
#define USE_UART4
#define USE_UART5

#define UART1_TX_PIN            PB6
#define UART1_RX_PIN            PB7

#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PA3

#define UART3_TX_PIN            PC10
#define UART3_RX_PIN            PC11

#define UART4_TX_PIN            PA0
#define UART4_RX_PIN            PA1

#define UART5_TX_PIN            PC12
#define UART5_RX_PIN            PD2
#define SERIAL_PORT_COUNT       6

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              I2CDEV_1
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB9

#define USE_SPI

#define USE_SPI_DEVICE_1 // 2xGYRO/ACC
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_2 // MAX7456
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      SPI2_NSS_PIN

#define USE_SPI_DEVICE_3 // FLASH
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN            PB2
#define FLASH_SPI_INSTANCE      SPI3

#define USE_ADC
#define ADC_INSTANCE                        ADC3
#define ADC3_DMA_OPT 0

#define VBAT_ADC_PIN                        PC1
#define CURRENT_METER_ADC_PIN               PC0
#define RSSI_ADC_PIN                        PA0

#define DEFAULT_CURRENT_METER_SCALE         166
#define DEFAULT_VOLTAGE_METER_SCALE          160

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define USE_OSD

#define DEFAULT_RX_FEATURE                  FEATURE_RX_SERIAL
#define SERIALRX_UART                       SERIAL_PORT_USART1
#define SERIALRX_PROVIDER                   SERIALRX_SBUS



#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB7 , 1,  0) /* PPM&SBUS */ \
    TIMER_PIN_MAP( 1, PC6 , 2,  1) /* S1 (2,5) */ \
    TIMER_PIN_MAP( 2, PC7 , 2,  1) /* S2 (2,5) */ \
    TIMER_PIN_MAP( 3, PC8 , 2,  1) /* S3 (2,5) */ \
    TIMER_PIN_MAP( 4, PC9 , 2,  0) /* S4 (2,5) */ \
    TIMER_PIN_MAP( 5, PA8 , 1,  0) /* S5 (2,1) */ \
    TIMER_PIN_MAP( 6, PA9 , 1,  0) /* S6 (2,1) */ \
    TIMER_PIN_MAP( 7, PA15 , 1,  0) /* LED STRIP(1,5) */ \
    TIMER_PIN_MAP( 8, PB1 , 2,  0) /* FC CAM */

#define MOTOR1_PIN              PC6
#define MOTOR2_PIN              PC7
#define MOTOR3_PIN              PC8
#define MOTOR4_PIN              PC9
#define MOTOR5_PIN              PA8
#define MOTOR6_PIN              PA9
#define RX_PWM1_PIN             PB1 // EF-only: not in the reference config
#define RX_PPM_PIN              PB7
#define LED_STRIP_PIN           PA15


