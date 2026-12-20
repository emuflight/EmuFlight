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
#define BOARD_NAME        HOBBYWING_XROTORF7CONV
#define MANUFACTURER_ID   HOWI
#define USBD_PRODUCT_STRING                              "HOBBYWING_XROTORF7_CONV"
#define TARGET_MANUFACTURER_IDENTIFIER                   "HOWI"

#define ENABLE_DSHOT_DMAR                                true

//Aux
#define LED0_PIN                                         PC15

#define USE_BEEPER
#define BEEPER_PIN                                       PC14
#define BEEPER_INVERTED

#define USE_PINIO
#define PINIO1_PIN                                       PB0
#define PINIO2_PIN                                       PB9                   // VTX power switcher
#define USE_PINIOBOX


//define camera control
#define CAMERA_CONTROL_PIN                               PB8

//MPU-6500
#define USE_DUAL_GYRO
#define USE_MPU_DATA_READY_SIGNAL

#define USE_EXTI
#define GYRO_1_EXTI_PIN         PC3
#define GYRO_2_EXTI_PIN         PC4
#define MPU_INT_EXTI

#define USE_GYRO
#define USE_GYRO_SPI_MPU6500
#define USE_ACC
#define USE_ACC_SPI_MPU6500

#define GYRO_1_CS_PIN           PA4
#define GYRO_1_SPI_BUS     SPIDEV_1
#define GYRO_2_CS_PIN           PB2
#define GYRO_2_SPI_BUS     SPIDEV_1

#define ACC_MPU6500_1_ALIGN          CW90_DEG
#define GYRO_MPU6500_1_ALIGN         CW90_DEG
#define ACC_MPU6500_2_ALIGN          CW270_DEG
#define GYRO_MPU6500_2_ALIGN         CW270_DEG
#define GYRO_1_ALIGN                 GYRO_MPU6500_1_ALIGN
#define GYRO_2_ALIGN                 GYRO_MPU6500_2_ALIGN
#define ACC_1_ALIGN                  ACC_MPU6500_1_ALIGN
#define ACC_2_ALIGN                  ACC_MPU6500_2_ALIGN
#define GYRO_CONFIG_USE_GYRO_DEFAULT GYRO_CONFIG_USE_GYRO_1
// OSD
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE                             SPI2
#define MAX7456_SPI_CS_PIN                               PB12
#define MAX7456_SPI_CLK                                  (SPI_CLOCK_STANDARD)   // 10MHz
#define MAX7456_RESTORE_CLK                              (SPI_CLOCK_FAST)

// Blackbox
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN                                     PC13
#define FLASH_SPI_INSTANCE                               SPI3

// Uarts
#define USE_UART1
#define UART1_RX_PIN                                     PA10
#define UART1_TX_PIN                                     PA9

#define USE_UART2
#define UART2_RX_PIN                                     PA3
#define UART2_TX_PIN                                     PA2

#define USE_UART3
#define UART3_RX_PIN                                     PB11
#define UART3_TX_PIN                                     PB10

#define USE_UART4
#define UART4_RX_PIN                                     PA1
#define UART4_TX_PIN                                     PA0

#define USE_UART5
#define UART5_RX_PIN                                     PD2
#define UART5_TX_PIN                                     PC12

#define USE_UART6
#define UART6_RX_PIN                                     PC7
#define UART6_TX_PIN                                     PC6

//#define USE_SOFTSERIAL1
#define SERIAL_PORT_COUNT                                7                      //VCP, USART1, USART2,USART3,USART4,USART5,USART6

// ESC
#define USE_ADC
#define ADC_INSTANCE                   ADC3
#define DEFAULT_VOLTAGE_METER_SOURCE                     VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE                     CURRENT_METER_ADC
#define CURRENT_METER_ADC_PIN                            PC0
#define VBAT_ADC_PIN                                     PC1
#define RSSI_ADC_PIN                                     PC2
#define DEFAULT_CURRENT_METER_SCALE                      170                    // 3.3/120A  = 25mv/A

// SPI devices
#define USE_SPI
#define USE_SPI_DEVICE_1
#define USE_SPI_DEVICE_2
#define USE_SPI_DEVICE_3

#define SPI1_SCK_PIN                                    PA5
#define SPI1_SDI_PIN                                    PA6
#define SPI1_SDO_PIN                                    PA7

#define SPI2_SCK_PIN                                    PB13
#define SPI2_SDI_PIN                                    PB14
#define SPI2_SDO_PIN                                    PB15

#define SPI3_SCK_PIN                                    PC10
#define SPI3_SDI_PIN                                    PC11
#define SPI3_SDO_PIN                                    PB5

//I2C
#define USE_I2C

#define USE_I2C_DEVICE_1
#define I2C_DEVICE_1            (I2CDEV_1)
#define I2C1_SCL_PIN            PB6
#define I2C1_SDA_PIN            PB7

#define BARO_I2C_INSTANCE       (I2CDEV_1)
#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define USE_BARO_DPS310

#define MAG_I2C_INSTANCE        (I2CDEV_1)
#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883

// USB
#define USE_VCP
#define DEFAULT_RX_FEATURE                              FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER                               SERIALRX_SBUS
#define SERIALRX_UART                                   SERIAL_PORT_USART3

// IO Ports

// timers
// PB10 PWM input shares TIM2 with motors 3 and 4; parallel PWM input with DShot output resets the shared timer base
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB1 , 2,  0) /* D1-ST0                   MOTOR1 */ \
    TIMER_PIN_MAP( 1, PB4 , 1,  0) /* D1-ST3                   MOTOR2 */ \
    TIMER_PIN_MAP( 2, PB3 , 1,  0) /* D1-ST7                   MOTOR3 */ \
    TIMER_PIN_MAP( 3, PA15 , 1,  0) /* D2-ST2/D2-ST4            MOTOR4 */ \
    TIMER_PIN_MAP( 4, PC8 , 2,  1) /* D1-ST4                   MOTOR5 */ \
    TIMER_PIN_MAP( 5, PC9 , 2,  0) /* NONE  TIM4_UP_D1-ST6     MOTOR6    DEF_TIM(TIM8,  CH4,  PC9, TIM_USE_MOTOR,               0, 0), // D2-ST7                   MOTOR7 */ \
    TIMER_PIN_MAP( 6, PC6 , 2,  1) /* D1-ST2                   LED/MOTOR5 */ \
    TIMER_PIN_MAP( 7, PB10 , 1,  0) /* D1-ST2                   LED/MOTOR5 */ \
    TIMER_PIN_MAP( 8, PA2 , 2,  0) /* D1-ST2                   LED/MOTOR5 */ \
    TIMER_PIN_MAP( 9, PA3 , 2,  1) /* D1-ST2                   LED/MOTOR5 */ \
    TIMER_PIN_MAP( 10, PB8 , 2, -1) /* D1-ST2                   LED/MOTOR5 */ \
    TIMER_PIN_MAP( 11, PA8 , 1,  0) /* D1-ST2                   LED/MOTOR5 */

#define MOTOR1_PIN              PB1
#define MOTOR2_PIN              PB4
#define MOTOR3_PIN              PB3
#define MOTOR4_PIN              PA15
#define MOTOR5_PIN              PC8
#define MOTOR6_PIN              PC9
#define RX_PPM_PIN              PC6
#define RX_PWM1_PIN PB10
#define RX_PWM2_PIN PA2
#define RX_PWM3_PIN PA3
#define LED_STRIP_PIN           PA8
