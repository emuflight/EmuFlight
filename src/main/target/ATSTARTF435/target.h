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

#define BOARD_NAME        ATSTARTF435
#define MANUFACTURER_ID   ATRY
#define FC_TARGET_MCU     AT32F435M
#define TARGET_BOARD_IDENTIFIER "A435"
#define FLASH_PAGE_SIZE ((uint32_t)0x1000) // 4K sectors


#define USE_EXTI
#define USE_GYRO
#define USE_GYRO_EXTI
#define USE_ACC
#define USE_ACCGYRO_BMI160
#define USE_MSP_UART SERIAL_PORT_USART1

#define USE_VCP

#define USE_LED
#define LED0_PIN                PD13 // Labelled LED2 Red
#define LED1_PIN                PD14 // Labelled LED3 Amber
#define LED2_PIN                PD15 // Labelled LED4 Green

#define USE_SPI
#define USE_SPI_DEVICE_2
#define SPI2_SCK_PIN            PD1
#define SPI2_SDI_PIN        PC2
#define SPI2_SDO_PIN        PD4


#define MPU_INT_EXTI         PB11

#define USE_SPI_GYRO
#define USE_MPU_DATA_READY_SIGNAL
#define ACC_BMI160_ALIGN         CW0_DEG
#define GYRO_BMI160_ALIGN        CW0_DEG
#define BMI160_CS_PIN            J7_NSS
#define BMI160_SPI_BUS           SPIDEV_2
#define BMI160_INT_EXTI          PB11
#define BMI160_SPI_DIVISOR       16

#define USE_UART1
#define UART1_RX_PIN PA10
#define UART1_TX_PIN PA9
#define SERIAL_PORT_COUNT 2


#define USE_ADC
#define ADC1_DMA_OPT                    1


#define DEFAULT_RX_FEATURE     FEATURE_RX_SERIAL

#define J7_NSS PD0
