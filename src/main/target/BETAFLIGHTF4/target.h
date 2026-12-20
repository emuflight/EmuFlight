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

#define TARGET_MANUFACTURER_IDENTIFIER "FPVM"
#define USBD_PRODUCT_STRING "BETAFLIGHTF4"

#define FC_TARGET_MCU     STM32F405
#define BOARD_NAME        BETAFLIGHTF4
#define MANUFACTURER_ID   FPVM

#define LED0_PIN                PB5

#define USE_BEEPER
#define BEEPER_PIN              PB4
#define BEEPER_INVERTED

// PC13 used as inverter select GPIO for UART2
#define INVERTER_PIN_UART2      PC13

#define USE_ACC
#define USE_ACC_SPI_MPU6000

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000

#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1

#define ACC_MPU6000_ALIGN       CW180_DEG
#define GYRO_MPU6000_ALIGN      CW180_DEG
#define MPU6000_CS_PIN          PA4
#define MPU6000_SPI_BUS    SPIDEV_1

#define ACC_BMI270_ALIGN        CW180_DEG
#define GYRO_BMI270_ALIGN       CW180_DEG
#define BMI270_CS_PIN           PA4
#define BMI270_SPI_BUS     SPIDEV_1

// MPU6000 interrupts
#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_MS5611

#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define FLASH_CS_PIN            PA15
#define FLASH_SPI_INSTANCE      SPI3

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV

#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PC5


#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9
#define UART1_AHB1_PERIPHERALS  RCC_AHB1Periph_DMA2

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2


#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       7 //VCP, USART1, USART2, USART3, USART6, SOFTSERIAL1, SOFTSERIAL2

#define ESCSERIAL_TIMER_TX_PIN  PB8 // (Hardware=0, PPM)

#define USE_SPI

#define USE_SPI_DEVICE_1

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            NONE // PB10, UART3_TX
#define I2C2_SDA_PIN            NONE // PB11, UART3_RX
#define I2C_DEVICE              (I2CDEV_2)
#define MAG_I2C_INSTANCE        (I2CDEV_2)
#define BARO_I2C_INSTANCE       (I2CDEV_2)
#define DASHBOARD_I2C_INSTANCE  (I2CDEV_2)

#define USE_ADC
#define CURRENT_METER_ADC_PIN   PC1
#define VBAT_ADC_PIN            PC2

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART6
#define SBUS_TELEMETRY_UART     SERIAL_PORT_USART2

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT



#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB8 , 2, -1) /* PPM */ \
    TIMER_PIN_MAP( 1, PB0 , 2,  0) /* S1_OUT D1_ST7 */ \
    TIMER_PIN_MAP( 2, PB1 , 2,  0) /* S2_OUT D1_ST2 */ \
    TIMER_PIN_MAP( 3, PC9 , 2,  0) /* S3_OUT D1_ST6 */ \
    TIMER_PIN_MAP( 4, PC8 , 2,  0) /* S4_OUT D1_ST1 */ \
    TIMER_PIN_MAP( 5, PB6 , 1,  0) /* D1_ST0 */ \
    TIMER_PIN_MAP( 6, PA9 , 1,  0) /* TX1 Bidir */ \
    TIMER_PIN_MAP( 7, PA10 , 1,  0) /* RX1 Bidir */ \
    TIMER_PIN_MAP( 8, PA2 , 2,  0) /* TX2 TX only */ \
    TIMER_PIN_MAP( 9, PA3 , 3, -1) /* RX2 RX only */ \
    TIMER_PIN_MAP( 10, PB10 , 1,  0) /* TX3 Bidir */ \
    TIMER_PIN_MAP( 11, PB11 , 1,  0) /* RX3 Bidir */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PC9
#define MOTOR4_PIN              PC8
#define MOTOR5_PIN              PB6
#define RX_PWM1_PIN             PB8
#define RX_PPM_PIN              PB8
#define LED_STRIP_PIN           PB6
