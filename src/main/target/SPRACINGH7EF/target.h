/*
 * This file is part of EmuFlight. It is derived from Cleanflight and Betaflight.
 *
 * This is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// This resource file generated using https://github.com/nerdCopter/target-convert
// Commit: d7caf4a

#pragma once

#define BOARD_NAME              SPRACINGH7EF
#define MANUFACTURER_ID         SPRO
#define TARGET_BOARD_IDENTIFIER "SP7E"
#define FC_TARGET_MCU           STM32H730
#define FC_VMA_ADDRESS          0x90100000
#define EEPROM_SIZE             8192

// Config storage: a partition of the SPI6 onboard flash chip (same chip blackbox logging
// uses), matching BF's real config for this board - not OctoSPI, which is bootloader-
// configured (memory-mapped mode) and never touched by firmware.
#define CONFIG_IN_EXTERNAL_FLASH

#define USE_SPRACING_PERSISTENT_RTC_WORKAROUND
#define USE_BUTTONS
#define BUTTON_A_PIN            PD10
#define BUTTON_A_PIN_INVERTED
#define BUTTON_B_PIN            PD10
#define BUTTON_B_PIN_INVERTED
#define USE_SPI
#define USE_SPI_DEVICE_2
#define USE_SPI_DEVICE_3
#define USE_SPI_DEVICE_6
#define USE_I2C
// I2C1 (PB6/PB7) shares pins with UART1 — hardware design; mutually exclusive at runtime.
// Disable USE_I2C_DEVICE_1 if UART1 is needed, and vice versa.
#define USE_I2C_DEVICE_1
#define I2C1_SCL_PIN            PB6
#define I2C1_SDA_PIN            PB7
#define USE_I2C_DEVICE_4
#define I2C4_SCL_PIN            PD12  // J8:5
#define I2C4_SDA_PIN            PD13  // J8:6
#define BARO_I2C_INSTANCE               I2CDEV_4
#define MAG_I2C_INSTANCE                I2CDEV_4
#define USE_PINIO
#define USE_PINIOBOX
#define PINIO1_PIN              PB11 // VTX enable
#define PINIO1_BOX              40
#define USE_ACC
#define USE_ACC_SPI_ICM42605
#define USE_ACC_SPI_ICM42688P
#define USE_GYRO
#define USE_GYRO_SPI_ICM42605
#define USE_GYRO_SPI_ICM42688P
#define USE_MULTI_GYRO
#define USE_BARO
#define USE_BARO_BMP388
#define USE_MAG
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define USE_LED_STRIP
#define USE_OSD

// Pixel OSD: needs the pixel OSD library image flashed to external flash. Without the image the OSD stays off.
// The library debug pins (PE5, PE6, PB0, PB1) are LEDs and motors 7 and 8 on this board and stay unclaimed.
#define USE_SPRACING_PIXEL_OSD
#define SPRACING_PIXEL_OSD_BLACK_PIN                    PE12
#define SPRACING_PIXEL_OSD_WHITE_PIN                    PE13
#define SPRACING_PIXEL_OSD_MASK_ENABLE_PIN              PE14
#define SPRACING_PIXEL_OSD_WHITE_SOURCE_SELECT_PIN      PE15
#define SPRACING_PIXEL_OSD_SYNC_IN_PIN                  PE11 // COMP2_INP
#define SPRACING_PIXEL_OSD_SYNC_OUT_PIN                 PA8  // TIM1_CH1
#define SPRACING_PIXEL_OSD_WHITE_SOURCE_PIN             PA4  // DAC1_OUT1
#define SPRACING_PIXEL_OSD_VIDEO_THRESHOLD_DEBUG_PIN    PA5  // DAC1_OUT2
#define VIDEO_IN_ADC_PIN                                PC5  // ADC1_INP4, reserved for video
#define VIDEO_OUT_ADC_PIN                               PC4  // ADC1_INP8, reserved for video

#define USE_VCP

#define USE_LED
#define LED0_PIN             PE5
#define LED1_PIN             PE6
#define LED2_PIN             NONE
#define LED_STRIP_PIN        PB8
#define USE_BEEPER
#define BEEPER_PIN           PD11
#define BEEPER_INVERTED

#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PB14
#define SPI2_SDO_PIN            PB15
#define SPI2_NSS_PIN            PB12
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12
#define SPI3_NSS_PIN            PA15
#define SPI6_SCK_PIN            PB3
#define SPI6_SDI_PIN            PB4
#define SPI6_SDO_PIN            PB5

// SPI6 has no DMA on H7; the SPI driver falls back to polled transfers.
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            PD7 // software CS, not SPI6_NSS
#define FLASH_SPI_INSTANCE      SPI6
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT

#define USE_ADC
#define ADC_INSTANCE            ADC3
#define ADC3_DMA_OPT 10
#define VBAT_ADC_PIN            PC3
#define CURRENT_METER_ADC_PIN   PC0
#define EXTERNAL1_ADC_PIN       PC1
#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC
#define DEFAULT_FEATURES        (FEATURE_LED_STRIP)

#define USE_SPI_GYRO
#define USE_EXTI
#define USE_GYRO_EXTI

#define ACC_1_ALIGN          CW0_DEG
#define GYRO_1_ALIGN         CW0_DEG
#define GYRO_1_CS_PIN           SPI3_NSS_PIN
#define GYRO_1_EXTI_PIN         PC6 // TIM8 CH1
#define GYRO_1_SPI_BUS     SPIDEV_3

#define USE_DUAL_GYRO

#define ACC_2_ALIGN          CW180_DEG
#define GYRO_2_ALIGN         CW180_DEG
#define GYRO_2_CS_PIN           SPI2_NSS_PIN
#define GYRO_2_EXTI_PIN         PC8 // TIM8 CH3
#define GYRO_2_SPI_BUS     SPIDEV_2

// UART1 (PB6/PB7) shares pins with I2C1 — hardware design; mutually exclusive at runtime.
#define USE_UART1
#define UART1_TX_PIN         PB6
#define UART1_RX_PIN         PB7
#define USE_UART2
#define UART2_TX_PIN         PD5
#define UART2_RX_PIN         PD6
#define USE_UART3
#define UART3_TX_PIN         PD8
#define UART3_RX_PIN         PD9
#define USE_UART4
#define UART4_TX_PIN         PD1
#define UART4_RX_PIN         PD0
#define USE_UART5
#define UART5_TX_PIN         NONE
#define UART5_RX_PIN         PD2
// UART6 and UART7 omitted: both TX and RX pins are NONE on this board — no physical connection.
#define USE_UART8
#define UART8_TX_PIN         PE1
#define UART8_RX_PIN         PE0
#define USE_UART9
#define UART9_TX_PIN         PD15
#define UART9_RX_PIN         PD14
#define USE_UART10
#define UART10_TX_PIN        PE3
#define UART10_RX_PIN        PE2
#define SERIAL_PORT_COUNT    9

// RX-SPI pins present in BF's reference config, kept for BF parity, but not enabled
// (USE_RX_SPI is never defined for this board): this board has no ELRS RX-SPI hardware.
// #define RX_SPI_CS_PIN        PB12
// #define RX_SPI_BIND_PIN      NONE
// #define RX_SPI_LED_PIN       NONE
// #define RX_SPI_EXPRESSLRS_RESET_PIN PD10
// #define RX_SPI_EXPRESSLRS_BUSY_PIN  PC7
#define BINDPLUG_PIN         NONE

// PB2/PB10/PE7-PE10 carry OCTOSPI flash the MCU executes firmware from (EXST, bootloader-mapped);
// reassigning them via the resource CLI would disrupt live code fetches.
#undef TARGET_IO_PORTB
#define TARGET_IO_PORTB (0xffff & ~(BIT(2)|BIT(10)))
#undef TARGET_IO_PORTE
#define TARGET_IO_PORTE (0xffff & ~(BIT(7)|BIT(8)|BIT(9)|BIT(10)))

#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP(0, PA0, 2, 0) /* motor 1 */ \
    TIMER_PIN_MAP(1, PA1, 2, 1) /* motor 2 */ \
    TIMER_PIN_MAP(2, PA2, 2, 2) /* motor 3 */ \
    TIMER_PIN_MAP(3, PA3, 2, 3) /* motor 4 */ \
    TIMER_PIN_MAP(4, PA6, 1, 4) /* motor 5 */ \
    TIMER_PIN_MAP(5, PA7, 2, 5) /* motor 6 */ \
    TIMER_PIN_MAP(6, PB0, 2, 6) /* motor 7 */ \
    TIMER_PIN_MAP(7, PB1, 2, 7) /* motor 8 */ \
    TIMER_PIN_MAP(8, PB8, 1, 8) /* led strip */ \
    TIMER_PIN_MAP(9, PB9, 1, 9) /* camera control (TIM17_CH1/PB9 per BF config; TIM_USE_CAMERA_CONTROL not yet in EF timer.h) */

#define MOTOR1_PIN              PA0
#define MOTOR2_PIN              PA1
#define MOTOR3_PIN              PA2
#define MOTOR4_PIN              PA3
#define MOTOR5_PIN              PA6
#define MOTOR6_PIN              PA7
#define MOTOR7_PIN              PB0
#define MOTOR8_PIN              PB1
