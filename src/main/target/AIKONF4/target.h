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

#define BOARD_NAME        AIKONF4
#define MANUFACTURER_ID   AIKO
#define FC_TARGET_MCU     STM32F405

#define LED0_PIN                PB4
#define USE_BEEPER
#define BEEPER_PIN              PB5
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR       true

#define INVERTER_PIN_UART1      PC0

#define CAMERA_CONTROL_PIN      PB3

#define USE_EXTI
#define MPU_INT_EXTI            PC4
#define USE_MPU_DATA_READY_SIGNAL

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_ICM20602
#define USE_GYRO_SPI_ICM20602
#define USE_ACCGYRO_BMI270
#define USE_GYRO_SPI_MPU6500
#define USE_ACC_SPI_MPU6500

#define MPU6000_CS_PIN          SPI1_NSS_PIN
#define MPU6000_SPI_BUS    SPIDEV_1
#define GYRO_MPU6000_ALIGN      CW0_DEG
#define ACC_MPU6000_ALIGN       CW0_DEG

// ICM2060x detected by MPU6500 driver
#define MPU6500_CS_PIN          MPU6000_CS_PIN
#define MPU6500_SPI_BUS    MPU6000_SPI_BUS
#define GYRO_MPU6500_ALIGN      GYRO_MPU6000_ALIGN
#define ACC_MPU6500_ALIGN       ACC_MPU6000_ALIGN

#define ACC_BMI270_ALIGN         CW0_DEG
#define GYRO_BMI270_ALIGN        CW0_DEG
#define BMI270_CS_PIN            PA4
#define BMI270_SPI_BUS      SPIDEV_1

#define USE_BARO
#define USE_BARO_BMP280
#define USE_BARO_DPS310

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      SPI3_NSS_PIN
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD)
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            SPI2_NSS_PIN
#define FLASH_SPI_INSTANCE      SPI2

#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PD2

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_AHB1_PERIPHERALS  RCC_AHB1Periph_DMA2

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART4
#define UART4_TX_PIN            PA0

#define USE_SOFTSERIAL1
#define SOFTSERIAL1_TX_PIN      PA9

#define USE_SOFTSERIAL2
#define SOFTSERIAL2_RX_PIN      PA1

#define SERIAL_PORT_COUNT       7 // VCP, USART1, USART3, USART4, USART6, SOFT_SERIAL1, SOFT_SERIAL2

#define ESCSERIAL_TIMER_TX_PIN  PB6  // (HARDARE=0,PPM)

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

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
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB9

#define USE_ADC
#define CURRENT_METER_ADC_PIN   PC1
#define VBAT_ADC_PIN            PC2
#define RSSI_ADC_PIN            PC3
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART1

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define DEFAULT_FEATURES        (FEATURE_SOFTSERIAL)

// TIM8_UP (DMA2_ST1_CH7)
// TIM3_UP (DMA1_ST2_CH5)
// PC6, PC7 and PC8 share DMA2 Stream 2 on option 0; PC8's other option is DMA2 Stream 4, which ADC1 uses, so with DShot burst off one motor gets no DMA
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB3 , 1,  0) /* CAMERA_CONTROL_PIN */ \
    TIMER_PIN_MAP( 1, PC6 , 2,  0) /* M1 */ \
    TIMER_PIN_MAP( 2, PC7 , 2,  0) /* M2 */ \
    TIMER_PIN_MAP( 3, PC8 , 2,  0) /* M3 */ \
    TIMER_PIN_MAP( 4, PC9 , 2,  0) /* M4 */ \
    TIMER_PIN_MAP( 5, PB0 , 2,  0) /* M5 */ \
    TIMER_PIN_MAP( 6, PB1 , 2,  0) /* M6 */ \
    TIMER_PIN_MAP( 7, PA9 , 1,  0) /* UART1_TX */ \
    TIMER_PIN_MAP( 8, PA2 , 3,  -1) /* UART2_TX */ \
    TIMER_PIN_MAP( 9, PA3 , 3,  -1) /* UART2_RX */ \
    TIMER_PIN_MAP( 10, PA0 , 2,  0) /* UART4_TX */ \
    TIMER_PIN_MAP( 11, PA1 , 2,  0) /* UART4_RX */ \
    TIMER_PIN_MAP( 12, PB6 , 1,  0) /* LED & PPM (DMA1_ST0_CH2) */

#define MOTOR1_PIN              PC6
#define MOTOR2_PIN              PC7
#define MOTOR3_PIN              PC8
#define MOTOR4_PIN              PC9
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB1
#define RX_PPM_PIN              PB6
#define LED_STRIP_PIN           PB6
