/*
  * This file is part of Cleanflight.
  *
  * Cleanflight is free software: you can redistribute it and/or modify
  * it under the terms of the GNU General Public License as published by
  * the Free Software Foundation, either version 3 of the License, or
  * (at your option) any later version.
  *
  * Cleanflight is distributed in the hope that it will be useful,
  * but WITHOUT ANY WARRANTY; without even the implied warranty of
  * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  * GNU General Public License for more details.
  *
  * You should have received a copy of the GNU General Public License
  * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
  */

#pragma once

#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        STRIXF10
#define MANUFACTURER_ID   HESP
#define TARGET_BOARD_IDENTIFIER "SX10"
#define USBD_PRODUCT_STRING     "STRIX Binary F10 by Helio"

#define LED0_PIN                PB7

#define USE_BEEPER
#define BEEPER_PIN                  PC15
#define BEEPER_INVERTED

#define USE_GYRO
#define USE_ACC

#define DEFAULT_ATTITUDE_UPDATE_INTERVAL 400
#define DEFAULT_ACC_SAMPLE_INTERVAL      1000

#define USE_FAST_SPI_DRIVER
#define USE_GYRO_IMUF9001
#define USE_QUAT_IMUF9001
#define USE_ACC_IMUF9001
#define IMUF9001_CS_PIN           PB1
#define IMUF9001_RST_PIN          PA4
#define IMUF9001_SPI_BUS     SPIDEV_1
#define USE_EXTI
#define MPU_INT_EXTI              PB0
#define USE_MPU_DATA_READY_SIGNAL
#define IMUF_RST_PIN              GPIO_PIN_4
#define IMUF_RST_PORT             GPIOA
#define IMUF_EXTI_PIN             GPIO_PIN_0
#define IMUF_EXTI_PORT            GPIOB


// DMAR masks a live TIM8 CH1/CH3 DMA2 stream collision (motors PC6-9). TIM3/DMA1 migration rejected: collides with flash DMA. Never disable or remove.
#define USE_DSHOT_DMAR
#define ENABLE_DSHOT_DMAR       true

#define FLASH_CS_PIN            PC14
#define M25P16_CS_PIN           PC14
#define FLASH_SPI_INSTANCE      SPI3
#define M25P16_SPI_INSTANCE     SPI3
#define USE_FLASH
#define USE_FLASHFS
#define USE_FLASH_M25P16

#define USE_VCP

#define VBUS_SENSING_PIN        PC5

#define USE_OSD
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      PA15
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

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

#define USE_UART5
#define UART5_RX_PIN            PD2
#define UART5_TX_PIN            PC12

#define SERIAL_PORT_COUNT       6 //VCP, USART1, USART2, USART3, UART4, USART5

#define USE_SPI

#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN            PB1
#define SPI1_SCK_PIN            PB3
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7


#define USE_HAL_F7_CRC

#define USE_SPI_DEVICE_2
#define SPI2_NSS_PIN            PB12
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PC2
#define SPI2_SDO_PIN            PC3

#define USE_SPI_DEVICE_3
#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PB4
#define SPI3_SDO_PIN            PB5

#define USE_I2C
#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            NONE // PB10, UART3_TX
#define I2C2_SDA_PIN            NONE // PB11, UART3_RX
#define I2C_DEVICE              (I2CDEV_2)

#define USE_TARGET_CONFIG
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_CRSF
#define SERIALRX_UART           SERIAL_PORT_USART2

#define USE_GPS
#define USE_MAG
#define ESCSERIAL_TIMER_TX_PIN  NONE  // (HARDARE=0,PPM)
#define USE_SERIAL_4WAY_BLHELI_INTERFACE


// PC6 and PC8 share DMA2 Stream 2; PC8's other option is DMA2 Stream 4, which ADC1 uses, so with DShot burst off one motor gets no DMA
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB6 , 1,  0) /* CAMERA_CONTROL_PIN */ \
    TIMER_PIN_MAP( 1, PB14 , 3, -1) \
    TIMER_PIN_MAP( 2, PC6 , 2,  1) /* S1_OUT D1_ST7 */ \
    TIMER_PIN_MAP( 3, PC7 , 2,  1) /* S2_OUT D1_ST2 */ \
    TIMER_PIN_MAP( 4, PC8 , 2,  0) /* S3_OUT D1_ST6 */ \
    TIMER_PIN_MAP( 5, PC9 , 2,  0) /* S4_OUT D1_ST1 */ \
    TIMER_PIN_MAP( 6, PA8 , 1,  0) /* D1_ST0 */

#define MOTOR1_PIN              PC6
#define MOTOR2_PIN              PC7
#define MOTOR3_PIN              PC8
#define MOTOR4_PIN              PC9
#define RX_PWM1_PIN             PB14
#define RX_PPM_PIN              PB14
#define LED_STRIP_PIN           PA8

#define IMUF_BIT_I2C_IF_DIS              (1 << 4)


#define USE_ADC
#define ADC_INSTANCE                   ADC1
#define DEFAULT_VOLTAGE_METER_SOURCE   VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE   CURRENT_METER_ADC
#define CURRENT_METER_ADC_PIN          PA1
#define VBAT_ADC_PIN                   PA0
#define DEFAULT_CURRENT_METER_SCALE    250
#define DEFAULT_VOLTAGE_METER_SCALE                     109

#define CAMERA_CONTROL_PIN             PB6    // define dedicated camera_osd_control pin

#define IMUF_DEFAULT_LPF_HZ   90.0f
#define IMUF_DEFAULT_ACC_LPF_HZ   40.0f
