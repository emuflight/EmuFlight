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
#define BOARD_NAME        KROOZX
#define MANUFACTURER_ID   LEGA
#define TARGET_BOARD_IDENTIFIER "KROOZX"

#define CONFIG_START_FLASH_ADDRESS (0x08080000) //0x08080000 to 0x080A0000 (FLASH_Sector_8)
#define SYSTEM_HSE_MHZ         16

#define USBD_PRODUCT_STRING     "KroozX"

#define USE_TARGET_CONFIG
#define TARGET_PREINIT

#define LED0_PIN                PA14 // Red LED
#define LED1_PIN                PA13 // Green LED

#define USE_BEEPER
#define BEEPER_PIN              PC1

#define INVERTER_PIN_UART1      PB13
#define INVERTER_PIN_UART6      PB12

#define MPU6000_CS_PIN          PB2
#define MPU6000_SPI_BUS    SPIDEV_1

// MPU6000 interrupts
#define USE_EXTI
#define USE_MPU_DATA_READY_SIGNAL
#define GYRO_1_EXTI_PIN         NONE
#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW90_DEG

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW270_DEG

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_HMC5883_ALIGN       CW180_DEG
#define MAG_I2C_INSTANCE        I2CDEV_1

#define USE_BARO
#define USE_BARO_MS5611

#define USE_SDCARD
#define SDCARD_DETECT_INVERTED
#define SDCARD_DETECT_PIN                   PC13
#define SDCARD_SPI_INSTANCE                 SPI3
#define SDCARD_SPI_CS_PIN                   PA15
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER     4 // 21MHz


#ifdef USE_MSP_DISPLAYPORT
#undef USE_MSP_DISPLAYPORT
#endif
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI1
#define MAX7456_SPI_CS_PIN      PC4
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define OSD_CH_SWITCH           PC5

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define USE_ADC
#define ADC_INSTANCE            ADC1
#define VBAT_ADC_PIN            PC3
#define CURRENT_METER_ADC_PIN   PC2
#define RSSI_ADC_PIN            PC0

#define DEFAULT_CURRENT_METER_SCALE    1000
#define CURRENT_METER_OFFSET_DEFAULT   0

#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART4
#define UART4_RX_PIN            PC11
#define UART4_TX_PIN            PC10

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define SERIAL_PORT_COUNT       6

#define USE_I2C
#define I2C_DEVICE              (I2CDEV_3)

#define USE_I2C_DEVICE_1
#define I2C1_SCL_PIN            PB6
#define I2C1_SDA_PIN            PB7

#define USE_I2C_DEVICE_3
#define I2C3_SCL_PIN            PA8
#define I2C3_SDA_PIN            PC9

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PC4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN            PB3
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT

#define DEFAULT_RX_FEATURE      FEATURE_RX_PPM
#define RX_CHANNELS_TAER


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PC7 , 2,  0) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PA2 , 2,  0) /* PWM1 */ \
    TIMER_PIN_MAP( 2, PA3 , 2,  0) /* PWM2 */ \
    TIMER_PIN_MAP( 3, PA0 , 2,  0) /* PWM3 */ \
    TIMER_PIN_MAP( 4, PA1 , 2,  0) /* PWM4 */ \
    TIMER_PIN_MAP( 5, PB1 , 2,  0) /* PWM5 */ \
    TIMER_PIN_MAP( 6, PB0 , 2,  0) /* PWM6 */ \
    TIMER_PIN_MAP( 7, PB8 , 1,  0) /* PWM7 */ \
    TIMER_PIN_MAP( 8, PB9 , 1, -1) /* PWM8 */ \
    TIMER_PIN_MAP( 9, PC6 , 2,  0) /* LED_STRIP */

#define MOTOR1_PIN              PA2
#define MOTOR2_PIN              PA3
#define MOTOR3_PIN              PA0
#define MOTOR4_PIN              PA1
#define MOTOR5_PIN              PB1
#define MOTOR6_PIN              PB0
#define MOTOR7_PIN              PB8
#define MOTOR8_PIN              PB9
#define RX_PPM_PIN              PC7
#define LED_STRIP_PIN           PC6
