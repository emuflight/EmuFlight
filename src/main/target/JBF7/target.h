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
#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        JBF7
#define MANUFACTURER_ID   IFRC
#define TARGET_BOARD_IDENTIFIER "IFRC"
#define USBD_PRODUCT_STRING "JBF7_DJI"

#define USE_TARGET_CONFIG

#define ENABLE_DSHOT_DMAR       true

#define USE_BEEPER
#define BEEPER_PIN              PC15
#define BEEPER_INVERTED

#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART4
#define UART4_RX_PIN            PC11
#define UART4_TX_PIN            PC10

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define USE_SOFTSERIAL1

#define SERIAL_PORT_COUNT       7 //VCP, USART1, USART2,USART3,USART4,USART5,USART6

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            PB10
#define I2C2_SDA_PIN            PB11
#define I2C_DEVICE              (I2CDEV_2)

#define LED0_PIN                PC4

#define USE_SPI
#define USE_SPI_DEVICE_1
#define USE_SPI_DEVICE_2
#define USE_SPI_DEVICE_3

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define CAMERA_CONTROL_PIN      PA0

#define USE_ADC
#define ADC_INSTANCE ADC3
#define ADC3_DMA_OPT 0
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define CURRENT_METER_ADC_PIN   PC2
#define VBAT_ADC_PIN            PC1
#define RSSI_ADC_PIN            PC0
#define DEFAULT_CURRENT_METER_SCALE 100
//#define DEFAULT_VOLTAGE_METER_SCALE              100

#define USE_SDCARD
#define SDCARD_DETECT_INVERTED
//#define SDCARD_DETECT_PIN       PA4
#define SDCARD_SPI_INSTANCE     SPI3
#define SDCARD_SPI_CS_PIN       PA4

#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 422kHz
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER      8 // 27MHz

#define USE_PINIO
#define PINIO1_PIN              PC13
#define PINIO2_PIN              PC14
#define PINIO3_PIN              PB8
#define USE_PINIOBOX

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            PB9
#define FLASH_SPI_INSTANCE      SPI3

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define USE_DUAL_GYRO
#define USE_MPU_DATA_READY_SIGNAL

#define USE_EXTI
#define GYRO_1_EXTI_PIN         PA8
#define GYRO_2_EXTI_PIN         PB2
#define MPU_INT_EXTI

#define USE_GYRO
#define USE_GYRO_SPI_MPU6500
#define USE_ACC
#define USE_ACC_SPI_MPU6500

#define GYRO_1_CS_PIN           PA15
#define GYRO_1_SPI_BUS     SPIDEV_1
#define GYRO_2_CS_PIN           PC3
#define GYRO_2_SPI_BUS     SPIDEV_1

#define ACC_MPU6500_1_ALIGN     CW0_DEG
#define GYRO_MPU6500_1_ALIGN    CW0_DEG
#define ACC_MPU6500_2_ALIGN     CW90_DEG
#define GYRO_MPU6500_2_ALIGN    CW90_DEG
#define GYRO_1_ALIGN            GYRO_MPU6500_1_ALIGN
#define GYRO_2_ALIGN            GYRO_MPU6500_2_ALIGN
#define ACC_1_ALIGN             ACC_MPU6500_1_ALIGN
#define ACC_2_ALIGN             ACC_MPU6500_2_ALIGN

#define GYRO_CONFIG_USE_GYRO_DEFAULT GYRO_CONFIG_USE_GYRO_BOTH

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_UART           SERIAL_PORT_UART5

#define USE_GPS

#define USE_BARO
#define USE_BARO_BMP280
#define BARO_I2C_INSTANCE     I2CDEV_2

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_I2C_INSTANCE      I2CDEV_2

#define SENSORS_SET (SENSOR_ACC | SENSOR_BARO)


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PA0 , 2,  0) /* USE FOR CAMERA CONTROL */ \
    TIMER_PIN_MAP( 1, PC8 , 2,  1) /* D1-ST0                   MOTOR1 */ \
    TIMER_PIN_MAP( 2, PC6 , 2,  1) /* D1-ST3                   MOTOR2 */ \
    TIMER_PIN_MAP( 3, PC9 , 2,  0) /* D1-ST7                   MOTOR3 */ \
    TIMER_PIN_MAP( 4, PC7 , 2,  1) /* D2-ST2/D2-ST4            MOTOR4 */ \
    TIMER_PIN_MAP( 5, PB6 , 1,  0) /* NONE  TIM4_UP_D1-ST6     MOTOR5 */ \
    TIMER_PIN_MAP( 6, PB7 , 1,  0) /* D1-ST4                   MOTOR6 */ \
    TIMER_PIN_MAP( 7, PB1 , 2,  0) /* D2-ST7                   MOTOR7 */ \
    TIMER_PIN_MAP( 8, PB0 , 2,  0) /* D1-ST2                   MOTOR8 */ \
    TIMER_PIN_MAP( 9, PA1 , 1,  0) /* D1-ST2                   LED */ \
    TIMER_PIN_MAP( 10, PA3 , 3, -1) /* D1-ST2                   SERIAL RX | PPM */

#define MOTOR1_PIN              PC8
#define MOTOR2_PIN              PC6
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PC7
#define MOTOR5_PIN              PB6
#define MOTOR6_PIN              PB7
#define MOTOR7_PIN              PB1
#define MOTOR8_PIN              PB0
#define RX_PPM_PIN              PA3
#define LED_STRIP_PIN           PA1
