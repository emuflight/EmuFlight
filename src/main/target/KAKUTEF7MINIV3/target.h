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

#define TARGET_MANUFACTURER_IDENTIFIER "HBRO"
#define USBD_PRODUCT_STRING            "KAKUTEF7MINIV3"

#define FC_TARGET_MCU                  STM32F7X2
#define BOARD_NAME        KAKUTEF7MINIV3
#define MANUFACTURER_ID   HBRO

#define LED0_PIN                  PD2

#define USE_BEEPER
#define BEEPER_PIN                PC8
#define BEEPER_INVERTED

#define USE_ACC
#define USE_GYRO

#define USE_SPI_GYRO
#define USE_EXTI // notice - REQUIRED when USE_GYRO_EXTI
#define USE_GYRO_EXTI

#define USE_MPU_DATA_READY_SIGNAL

#define GYRO_1_ALIGN             CW270_DEG
#define ACC_1_ALIGN              CW270_DEG
#define GYRO_1_CS_PIN            PB2
#define GYRO_1_EXTI_PIN          PA4
#define GYRO_1_SPI_BUS      SPIDEV_1
#define MPU_INT_EXTI             PA4

#define USE_DUAL_GYRO

#define GYRO_2_ALIGN             CW0_DEG
#define ACC_2_ALIGN              CW0_DEG
#define GYRO_2_SPI_BUS      SPIDEV_1

#define USE_ACC_SPI_MPU6000
#define USE_GYRO_SPI_MPU6000
#define ACC_MPU6000_ALIGN        CW270_DEG
#define GYRO_MPU6000_ALIGN       CW270_DEG
#define MPU6000_CS_PIN           PB2
#define MPU6000_SPI_BUS     SPIDEV_1

#define USE_ACC_SPI_ICM42688P
#define USE_GYRO_SPI_ICM42688P
#define ACC_ICM42688P_ALIGN      CW270_DEG
#define GYRO_ICM42688P_ALIGN     CW270_DEG
#define ICM42688P_CS_PIN         PB2
#define ICM42688P_SPI_BUS   SPIDEV_1

#define USE_MPU_DATA_READY_SIGNAL
#define USE_EXTI

#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN            PC9

#define USE_UART1
#define UART1_TX_PIN              PA9
#define UART1_RX_PIN              PA10

#define USE_UART2
#define UART2_TX_PIN              PA2
#define UART2_RX_PIN              PA3

#define USE_UART3
#define UART3_TX_PIN              PB10
#define UART3_RX_PIN              PB11

#define USE_UART4
#define UART4_TX_PIN              PA0
#define UART4_RX_PIN              PA1

#define USE_UART6
#define UART6_TX_PIN              PC6
#define UART6_RX_PIN              PC7

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT 8 //VCP,UART1,UART2,UART3,UAER4,UART6,UART7

#define USE_SPI
#define USE_SPI_DEVICE_1   //MPU6000
#define USE_SPI_DEVICE_2   //FLASH
#define USE_SPI_DEVICE_3   //MAX7456

#define SPI1_NSS_PIN              PB2
#define SPI1_SCK_PIN              PA5
#define SPI1_SDI_PIN              PA6
#define SPI1_SDO_PIN              PA7

#define SPI2_NSS_PIN              PB12
#define SPI2_SCK_PIN              PB13
#define SPI2_SDI_PIN              PB14
#define SPI2_SDO_PIN              PB15

#define SPI3_NSS_PIN              PA15
#define SPI3_SCK_PIN              PC10
#define SPI3_SDI_PIN              PC11
#define SPI3_SDO_PIN              PC12

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE      SPI3
#define MAX7456_SPI_CS_PIN        SPI3_NSS_PIN
#define MAX7456_SPI_CLK           (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK       (SPI_CLOCK_FAST)

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN              SPI2_NSS_PIN
#define FLASH_SPI_INSTANCE        SPI2

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE                (I2CDEV_1)
#define I2C1_SCL_PIN              PB8
#define I2C1_SDA_PIN              PB9

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_DPS310
#define BARO_I2C_INSTANCE         I2C_DEVICE

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_I2C_INSTANCE          I2C_DEVICE

#define SENSORS_SET (SENSOR_ACC | SENSOR_BARO)

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define USE_ADC
#define CURRENT_METER_ADC_PIN     PC1
#define VBAT_ADC_PIN              PC0
#define DEFAULT_CURRENT_METER_SCALE        275
#define RSSI_ADC_PIN              PC2

#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT

#define DEFAULT_RX_FEATURE        FEATURE_RX_SERIAL
#define SERIALRX_UART             SERIAL_PORT_USART6
#define SERIALRX_PROVIDER         SERIALRX_SBUS
#define ESC_SENSOR_UART           SERIAL_PORT_USART7



#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA3 , 3, -1) /* PPM, DMA2_ST6 */ \
    TIMER_PIN_MAP( 1, PB3 , 1,  -1) /* CAM_CONTROL */ \
    TIMER_PIN_MAP( 2, PB0 , 2,  0) /* M1 , DMA1_ST7 */ \
    TIMER_PIN_MAP( 3, PB1 , 2,  0) /* M2 , DMA1_ST2 */ \
    TIMER_PIN_MAP( 4, PB4 , 1,  0) /* M3 , DMA2_ST2 */ \
    TIMER_PIN_MAP( 5, PB5 , 1,  0) /* M4 , DMA2_ST4 */ \
    TIMER_PIN_MAP( 6, PB6 , 1,  0) /* M5 , DMA2_ST7 */ \
    TIMER_PIN_MAP( 7, PB7 , 1,  0) /* M6 , DMA1_ST1 */ \
    TIMER_PIN_MAP( 8, PA8 , 1,  2) /* LED_TRIP, DMA1_ST0 */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PB4
#define MOTOR4_PIN              PB5
#define MOTOR5_PIN              PB6
#define MOTOR6_PIN              PB7
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PA8
