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

#define USE_TARGET_CONFIG

// OMNIBUSF4FW for Version 2

#define FC_TARGET_MCU     STM32F405
#define BOARD_NAME        OMNIBUSF4FW
#define MANUFACTURER_ID   AIRB
#define TARGET_BOARD_IDENTIFIER "OBFW"

#define USBD_PRODUCT_STRING "OmnibusF4 Fireworks"

#define LED0_PIN                PA8

#define USE_BEEPER
#define BEEPER_PIN              PB4
#define BEEPER_INVERTED

#define USE_ACC
#define USE_ACC_SPI_MPU6000
#define USE_ACC_SPI_MPU6500

#define USE_GYRO
#define USE_GYRO_SPI_MPU6000
#define USE_GYRO_SPI_MPU6500

#define USE_DUAL_GYRO

#define GYRO_1_CS_PIN           PD2
#define GYRO_1_SPI_BUS     SPIDEV_3
#define GYRO_2_CS_PIN           PA4
#define GYRO_2_SPI_BUS     SPIDEV_1

#define GYRO_1_ALIGN            CW180_DEG
#define ACC_1_ALIGN             CW180_DEG

#define GYRO_2_ALIGN            CW0_DEG_FLIP
#define ACC_2_ALIGN             CW0_DEG_FLIP

#define GYRO_CONFIG_USE_GYRO_DEFAULT GYRO_CONFIG_USE_GYRO_1

// Gyro 1 (SPIDEV_3) shares its SPI bus with the MAX7456 OSD (also SPI3);
// interrupt-driven gyro reads conflict with OSD SPI transactions on this
// shared bus, so polling is used instead (confirmed via Betaflight's own
// unified-targets history for this board: "Disabling GYRO_EXTI since gyro
// and OSD are on same SPI bus").

#define USE_MAG
#define MAG_I2C_INSTANCE        (I2CDEV_1)
#define USE_MAG_HMC5883
#define MAG_HMC5883_ALIGN       CW90_DEG

#define USE_BARO
#define BARO_I2C_INSTANCE       (I2CDEV_1)
#define USE_BARO_SPI_BMP280
#define BMP280_SPI_INSTANCE     SPI3
#define BMP280_CS_PIN           PB3
#define DEFAULT_BARO_SPI_BMP280

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI3
#define MAX7456_SPI_CS_PIN      PA15
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define FLASH_SPI_INSTANCE      SPI2
#define FLASH_CS_PIN            PB12

#define USE_VCP
#define VBUS_SENSING_PIN        PC5

#define USE_UART1
#define UART1_RX_PIN            PA10  // Inverted serial RX
#define UART1_TX_PIN            PA9   // Non-inverted Half-duplex (exclusive with serial RX

#define USE_UART2
#define UART2_RX_PIN            NONE
#define UART2_TX_PIN            PA2   // Half-duplex

#define USE_UART3
#define UART3_RX_PIN            PB11  // Shared with I2C2 (SDA)
#define UART3_TX_PIN            PB10  // Shared with I2C2 (SCL)

#define USE_UART4
#define UART4_RX_PIN            PA1   // Simplex RX, ESC telemetry
#define UART4_TX_PIN            NONE

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1
//#define SOFTSERIAL1_TX_PIN      PA9   // SmartPort, shared with UART1_TX, doesn't work (timer collision)

#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       8 // VCP, UART1,2,3,4,6, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PB8  // (PPM)

#define USE_SPI
#define USE_SPI_DEVICE_1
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
#define USE_I2C_DEVICE_2
#define I2C2_SCL_PIN            NONE // PB10, shared with UART3TX
#define I2C2_SDA_PIN            NONE // PB11, shared with UART3RX
#define I2C_DEVICE              (I2CDEV_2)

#define CAMERA_CONTROL_PIN      PB9

#define USE_ADC
#define ADC_INSTANCE            ADC2
#define CURRENT_METER_ADC_PIN   PC1  // Direct from CRNT pad (part of onboard sensor for Pro)
#define VBAT_ADC_PIN            PC2  // 11:1 (10K + 1K) divider
#define RSSI_ADC_PIN            PA0  // Direct from RSSI pad

// Allegro Systems ACS781KLRTR-150U-T
#define DEFAULT_CURRENT_METER_SCALE  176
#define CURRENT_METER_OFFSET_DEFAULT -18500

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

#define USE_TRANSPONDER

#define USE_SONAR

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL




#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB0 , 2,  0) /* D(1,7) U(1,2) */ \
    TIMER_PIN_MAP( 1, PB1 , 2,  0) /* D(1,2) U(1,2) */ \
    TIMER_PIN_MAP( 2, PA3 , 1,  1) /* D(1,6) U(1,7) */ \
    TIMER_PIN_MAP( 3, PB5 , 1,  0) /* D(1,5) U(1,2) */ \
    TIMER_PIN_MAP( 4, PB6 , 1,  0) /* D(1,0) */ \
    TIMER_PIN_MAP( 5, PB8 , 2, -1) /* PPM */ \
    TIMER_PIN_MAP( 6, PB9 , 2, -1) /* CAM_CTL */ \
    TIMER_PIN_MAP( 7, PC6 , 2,  0) /* UART6_TX */ \
    TIMER_PIN_MAP( 8, PC7 , 2,  0) /* UART6_RX */ \
    TIMER_PIN_MAP( 9, PC8 , 2,  0) /* SJ1 */ \
    TIMER_PIN_MAP( 10, PC9 , 2,  0) /* SJ2 */ \
    TIMER_PIN_MAP( 11, PA9 , 1,  0) /* UART1_TX */ \
    TIMER_PIN_MAP( 12, PA10 , 1,  0) /* UART1_RX */ \
    TIMER_PIN_MAP( 13, PA1 , 2,  0) /* UART4_RX */ \
    TIMER_PIN_MAP( 14, PA2 , 3, -1) /* UART2_TX */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PA3
#define MOTOR4_PIN              PB5
#define RX_PPM_PIN              PB8
#define LED_STRIP_PIN           PB6
