/*
 * This file is part of EmuFlight. It is derived from Cleanflight and Betaflight.
 *
 * This is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 * You should have received a copy of the GNU General Public
 * License along with this software.
 * If not, see <http://www.gnu.org/licenses/>.
 */

// This resource file generated using https://github.com/nerdCopter/target-convert
// Commit: 3b7bef5

#pragma once

#define BOARD_NAME                          BETAFPVF435
#define MANUFACTURER_ID                     BEFH
#define FC_TARGET_MCU                       AT32F435G
#define TARGET_BOARD_IDENTIFIER "A435"
#define FLASH_PAGE_SIZE ((uint32_t)0x0800) // 2K sectors

#define TIMER_PIN_MAPPING                   TIMER_PIN_MAP( 0, PB0, 2,  1 ) \
                                            TIMER_PIN_MAP( 1, PB1, 2,  2 ) \
                                            TIMER_PIN_MAP( 2, PA3, 1,  7 ) \
                                            TIMER_PIN_MAP( 3, PA2, 1,  6 ) \
                                            TIMER_PIN_MAP( 4, PC8, 2,  4 ) \
                                            TIMER_PIN_MAP( 5, PA8, 1,  5 ) \
                                            TIMER_PIN_MAP( 6, PB6, 1,  0 )
#define MOTOR1_PIN           PB0
#define MOTOR2_PIN           PB1
#define MOTOR3_PIN           PA3
#define MOTOR4_PIN           PA2
// Motors 5 and 6 have no default pin: PC8 is also the UART6 inverter pin, which the inverter setup makes an output at boot.
// The PC8 and PA8 timer rows stay for a manual resource assignment.
#define RX_PPM_PIN           PB8
#define LED_STRIP_PIN        PB6

#define USE_ACC
#define USE_ACC_SPI_ICM42688P
#define USE_BARO
#define USE_BARO_SPI_BMP280
#define USE_GYRO
#define USE_GYRO_SPI_ICM42688P
#define USE_FLASH
#define USE_FLASH_W25Q128FV
#define USE_MAX7456

#define USE_VCP
#define USE_FLASHFS
#define USE_FLASH_M25P16    // 16MB Micron M25P16 driver; drives all unless QSPI
#define USE_OSD

#define USE_LED
#define LED0_PIN             PB5
#define USE_LED_STRIP
#define USE_BEEPER
#define BEEPER_PIN           PB4
#define BEEPER_INVERTED
#define USE_USB_DETECT
#define USB_DETECT_PIN       PC5

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_SCK_PIN         PA5
#define SPI1_SDI_PIN        PA6
#define SPI1_SDO_PIN        PA7
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN         PB13
#define SPI2_SDI_PIN        PB14
#define SPI2_SDO_PIN        PB15
#define USE_SPI_DEVICE_3
#define SPI3_SCK_PIN         PC10
#define SPI3_SDI_PIN        PC11
#define SPI3_SDO_PIN        PC12

#define USE_SPI_GYRO
#define USE_EXTI
#define USE_GYRO_EXTI

#define MPU_INT_EXTI         PC4

#define ACC_ICM42688P_ALIGN      CW270_DEG
#define GYRO_ICM42688P_ALIGN     CW270_DEG
#define ICM42688P_CS_PIN         PA4
#define ICM42688P_SPI_BUS        SPIDEV_1

#define USE_UART1
#define UART1_TX_PIN         PA9
#define UART1_RX_PIN         PA10
#define USE_UART3
#define UART3_TX_PIN         PB10
#define UART3_RX_PIN         PB11
#define USE_UART4
#define UART4_TX_PIN         PA0
#define UART4_RX_PIN         PA1
#define USE_UART5
#define UART5_RX_PIN         PD2
#define USE_UART6
#define UART6_TX_PIN         PC6
#define UART6_RX_PIN         PC7
#define INVERTER_PIN_UART3   PC9
#define INVERTER_PIN_UART6   PC8
#define SERIALRX_UART		SERIAL_PORT_USART3
#define SERIAL_PORT_COUNT 6

#define BARO_CS_PIN          PB3
#define BARO_SPI_INSTANCE SPI3
#define BMP280_CS_PIN       PB3
#define BMP280_SPI_INSTANCE SPI3

#define FLASH_CS_PIN         PB12
#define FLASH_SPI_INSTANCE SPI2
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define MAX7456_SPI_CS_PIN   PA15
#define MAX7456_SPI_INSTANCE SPI3

#define USE_ADC
#define VBAT_ADC_PIN PC2
#define CURRENT_METER_ADC_PIN PC1
#define RSSI_ADC_PIN PC0
#define ADC1_DMA_OPT 11
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define ADC_INSTANCE ADC1

#define ENABLE_DSHOT_DMAR true

#define ESCSERIAL_TIMER_TX_PIN PB8


#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL
