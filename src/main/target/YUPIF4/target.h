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
#define BOARD_NAME        YUPIF4
#define MANUFACTURER_ID   YUPF
#define TARGET_BOARD_IDENTIFIER "YPF4"
#define USE_TARGET_CONFIG

#define USBD_PRODUCT_STRING     "YupiF4"

#define USE_HARDWARE_REVISION_DETECTION

#define LED0_PIN                PB6
#define LED1_PIN                PB4
#define LED2_PIN                PB5

//define camera control
#define CAMERA_CONTROL_PIN      PB7 // Camera control

#define USE_BEEPER
#define BEEPER_PIN              PC9
#define BEEPER_OPT              PB14
#define BEEPER_PWM_HZ           3150 // Beeper PWM frequency in Hz

// Gyro interrupt
#define USE_EXTI
#define USE_MPU_DATA_READY_SIGNAL
#define GYRO_1_EXTI_PIN         NONE
//ICM 20689
#define ICM20689_CS_PIN         PA4
#define ICM20689_SPI_BUS   SPIDEV_1

#define USE_ACC
#define USE_ACC_SPI_ICM20689
#define ACC_ICM20689_ALIGN      CW90_DEG

#define USE_GYRO
#define USE_GYRO_SPI_ICM20689
#define GYRO_ICM20689_ALIGN     CW90_DEG

// MPU 6500
#define MPU6500_CS_PIN          PA4
#define MPU6500_SPI_BUS    SPIDEV_1

#define USE_ACC
#define USE_ACC_MPU6500
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN       CW90_DEG

#define USE_GYRO
#define USE_GYRO_MPU6500
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN      CW90_DEG


#define USE_VCP

// UART Ports
#define USE_UART1
#define INVERTER_PIN_UART1      PB12
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART6
#define INVERTER_PIN_UART6      PB15
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6

#define USE_SOFTSERIAL1
#define SOFTSERIAL1_RX_PIN      PB1 // PWM7
#define SOFTSERIAL1_TX_PIN      PB0 // PWM5

#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       6 // VCP, UART1, UART3, UART6, SOFTSERIAL x 2

#define ESCSERIAL_TIMER_TX_PIN  PC8  // (HARDARE=0,PPM)

// SD Card
#define USE_SDCARD
#define SDCARD_DETECT_INVERTED

#define SDCARD_DETECT_PIN               PD2
#define SDCARD_SPI_INSTANCE             SPI3
#define SDCARD_SPI_CS_PIN               PA15

// SPI2 is on the APB1 bus whose clock runs at 84MHz. Divide to under 400kHz for init:
#define SDCARD_SPI_INITIALIZATION_CLOCK_DIVIDER 256 // 328kHz
// Divide to under 25MHz for normal operation:
#define SDCARD_SPI_FULL_SPEED_CLOCK_DIVIDER 4 // 21MHz


// SPI Ports
#define USE_SPI

#define USE_SPI_DEVICE_1 //Gyro
#define SPI1_NSS_PIN            PA4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_3 //dataslash - SD Card
#define SPI3_NSS_PIN            PA15
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

// OSD
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI1
#define MAX7456_SPI_CS_PIN      PA14
#define MAX7456_SPI_CLK         (SPI_CLOCK_STANDARD) // 10MHz
#define MAX7456_RESTORE_CLK     (SPI_CLOCK_FAST)

// ADC inputs
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define USE_ADC
#define RSSI_ADC_PIN            PC0
#define VBAT_ADC_PIN            PC1
#define CURRENT_METER_ADC_PIN   PC2
#define DEFAULT_CURRENT_METER_SCALE 150

// Default configuration
#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART6

// Target IO and timers

#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PC8 , 2,  0) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PA0 , 2,  0) /* S1_OUT - DMA1_ST2 */ \
    TIMER_PIN_MAP( 2, PA1 , 2,  0) /* S2_OUT - DMA1_ST4 */ \
    TIMER_PIN_MAP( 3, PA2 , 1,  0) /* S3_OUT - DMA1_ST1 */ \
    TIMER_PIN_MAP( 4, PA3 , 1,  1) /* S4_OUT - DMA1_ST6 */ \
    TIMER_PIN_MAP( 5, PB0 , 2,  0) /* S5_OUT - DMA1_ST7 */ \
    TIMER_PIN_MAP( 6, PB7 , 1,  0) /* S6_OUT - DMA1_ST3 */ \
    TIMER_PIN_MAP( 7, PB1 , 2,  0) /* Camera control */ \
    TIMER_PIN_MAP( 8, PC9 , 1,  0) /* BEEPER PWM */ \
    TIMER_PIN_MAP( 9, PB14 , 3, -1) /* BEEPER PWM OPT */

#define MOTOR1_PIN              PA0
#define MOTOR2_PIN              PA1
#define MOTOR3_PIN              PA2
#define MOTOR4_PIN              PA3
#define MOTOR5_PIN              PB0
#define MOTOR6_PIN              PB7
#define RX_PPM_PIN              PC8
#define LED_STRIP_PIN           PB7
