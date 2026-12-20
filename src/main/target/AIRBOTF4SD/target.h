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
#define BOARD_NAME        AIRBOTF4SD
#define MANUFACTURER_ID   AIRB
#define TARGET_BOARD_IDENTIFIER "A4SD"
#define USBD_PRODUCT_STRING     "AirbotF4SD"

#define LED0_PIN                PB5

// Disable LED1, conflicts with AirbotF4/Flip32F4 beeper
#define USE_BEEPER
#define BEEPER_PIN              PB4
#define BEEPER_INVERTED

// PC0 used as inverter select GPIO
#define INVERTER_PIN_UART6      PD2

#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1

#define MPU6500_CS_PIN          PA4
#define MPU6500_SPI_BUS    SPIDEV_1

#define USE_GYRO
#define USE_ACC

#undef MPU6000_CS_PIN
#define MPU6000_CS_PIN          PB13
#define USE_GYRO_SPI_ICM20601
#define ICM20601_CS_PIN         PA4 // served through MPU6500 code
#define ICM20601_SPI_BUS   SPIDEV_1
#define USE_DUAL_GYRO
#define GYRO_1_CS_PIN           MPU6000_CS_PIN
#define GYRO_2_CS_PIN           ICM20601_CS_PIN
#define GYRO_1_SPI_BUS     MPU6000_SPI_BUS
#define GYRO_2_SPI_BUS     ICM20601_SPI_BUS
#define ACC_1_ALIGN             ALIGN_DEFAULT
#define ACC_2_ALIGN             ALIGN_DEFAULT

#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW270_DEG

#define USE_GYRO_MPU6500
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN      CW270_DEG

#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW270_DEG

#define USE_ACC_MPU6500
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN       CW270_DEG

// MPU6000 interrupts
#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL

// Configure MAG and BARO unconditionally.
#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define MAG_HMC5883_ALIGN       CW90_DEG

#define USE_BARO
#define USE_BARO_MS5611
#define USE_BARO_BMP085
#define USE_BARO_BMP280

#define USE_BARO_SPI_BMP280
#define BMP280_SPI_INSTANCE     SPI1
#define BMP280_CS_PIN           PC13

// SDCARD support for AIRBOTF4SD
#define ENABLE_BLACKBOX_LOGGING_ON_SDCARD_BY_DEFAULT
#define USE_SDCARD
#define SDCARD_DETECT_INVERTED
#define SDCARD_DETECT_PIN       PC0
#define SDCARD_SPI_INSTANCE     SPI3
#define SDCARD_SPI_CS_PIN       SPI3_NSS_PIN

// SPI2 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER 4 // 21MHz


#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PC5

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9
#define UART1_AHB1_PERIPHERALS  RCC_AHB1Periph_DMA2

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART4
#define UART4_RX_PIN            PA1
#define UART4_TX_PIN            PA0

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define PINIO1_PIN              PC8 // DTR pin

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       7 //VCP, USART1, USART3, UART4,  USART6, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PB14  // (HARDARE=0,PPM)

#define USE_SPI
#define USE_MAX7456

#define USE_SPI_DEVICE_1

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PB3
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define USE_I2C
// On AIRBOTF4 and AIRBOTF4SD, I2C2 and I2C3 are configurable
#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            NONE // PB10, shared with UART3TX
#define I2C2_SDA_PIN            NONE // PB11, shared with UART3RX
#define USE_I2C_DEVICE_3
#define I2C3_SCL_PIN            NONE // PA8, PWM6
#define I2C3_SDA_PIN            NONE // PC9, CH6
#define I2C_DEVICE              (I2CDEV_2)

#define USE_ADC
#define CURRENT_METER_ADC_PIN   PC1
#define VBAT_ADC_PIN            PC2
#define RSSI_ADC_PIN            PA0

#define USE_TRANSPONDER

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL


#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB14 , 3, -1) /* PPM (5th pin on FlexiIO port) */ \
    TIMER_PIN_MAP( 1, PB15 , 3, -1) /* S2_IN */ \
    TIMER_PIN_MAP( 2, PC6 , 2,  0) /* S3_IN */ \
    TIMER_PIN_MAP( 3, PC7 , 2,  0) /* S4_IN */ \
    TIMER_PIN_MAP( 4, PC8 , 2,  0) /* S5_IN */ \
    TIMER_PIN_MAP( 5, PC9 , 2,  0) /* S6_IN */ \
    TIMER_PIN_MAP( 6, PB0 , 2,  0) /* S1_OUT D1_ST7 */ \
    TIMER_PIN_MAP( 7, PB1 , 2,  0) /* S2_OUT D1_ST2 */ \
    TIMER_PIN_MAP( 8, PA3 , 1,  1) /* S3_OUT D1_ST6 */ \
    TIMER_PIN_MAP( 9, PA2 , 1,  0) /* S4_OUT D1_ST1 */ \
    TIMER_PIN_MAP( 10, PA1 , 2,  0) /* S5_OUT */ \
    TIMER_PIN_MAP( 11, PA8 , 1,  0) /* S6_OUT */ \
    TIMER_PIN_MAP( 12, PB6 , 1,  0) /* LED D1_ST0, n/a on older AIRBOTF4 */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PA3
#define MOTOR4_PIN              PA2
#define MOTOR5_PIN              PA1
#define MOTOR6_PIN              PA8
#define RX_PWM1_PIN             PB14
#define RX_PWM2_PIN             PB15
#define RX_PWM3_PIN             PC6
#define RX_PWM4_PIN             PC7
#define RX_PWM5_PIN             PC8
#define RX_PWM6_PIN             PC9
#define RX_PPM_PIN              PB14
#define LED_STRIP_PIN           PB6
