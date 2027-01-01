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
#define FC_TARGET_MCU     STM32F411
#define BOARD_NAME        REVONANO
#define MANUFACTURER_ID   OPEN
#define TARGET_BOARD_IDENTIFIER "REVN"

#define USBD_PRODUCT_STRING "Revo Nano"
#ifdef OPBL
#define USBD_SERIALNUMBER_STRING "0x8010000"
#endif

#define LED0_PIN                PC14
#define LED1_PIN                PC13

#define USE_BEEPER
#define BEEPER_PIN              PC13

#define MPU6500_CS_PIN          PB12
#define MPU6500_SPI_BUS    SPIDEV_2

#define USE_ACC
#define USE_ACC_MPU6500
#define USE_ACC_SPI_MPU6500
#define ACC_MPU6500_ALIGN       CW270_DEG

#define USE_GYRO
#define USE_GYRO_MPU6500
#define USE_GYRO_SPI_MPU6500
#define GYRO_MPU6500_ALIGN      CW270_DEG

#define USE_BARO
#define USE_BARO_MS5611

// MPU6500 interrupts
#define USE_EXTI
#define MPU_INT_EXTI            PA15
#define USE_MPU_DATA_READY_SIGNAL

#define USE_VCP
#define USE_USB_DETECT
//#define USB_DETECT_PIN          PA9

// The Flexi Port can be used for either UART1 or I2CDEV_1, see I2C section below
#define USE_UART1 // Flexi Port
#define UART1_RX_PIN            PB7
#define UART1_TX_PIN            PB6
#define PINIO1_PIN              PB10 // DTR pin

#define USE_UART2 // Main Port
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2
#define INVERTER_PIN_UART2      PC15 //Sbus on USART 2 of nano.

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       5

#define ESCSERIAL_TIMER_TX_PIN  PB10  // (HARDARE=0,PPM)

#define USE_SPI
#define USE_SPI_DEVICE_2

#define USE_I2C
/* The Flexi Port can be used for either UART1 or I2CDEV_1
 * I2C resources undefined by default
 * To use I2C use the following CLI commands:
 *   resource SERIAL_RX 1 NONE
 *   resource SERIAL_TX 1 NONE
 *   resource I2C1_SCL 1 PB6
 *   resource I2C1_SDA 1 PB7
 */
#define USE_I2C_DEVICE_1        // UART1/FlexiPort (PB6,PB7)
#define I2C_DEVICE              I2CDEV_1
#define I2C1_SCL_PIN            NONE // Define as PB6 if required
#define I2C1_SDA_PIN            NONE // Define as PB7 if required
#define USE_I2C_DEVICE_3
#define I2C3_SCL_PIN            PA8
#define I2C3_SDA_PIN            PB4
#define BARO_I2C_INSTANCE       I2CDEV_3

#undef USE_LED_STRIP

#define USE_ADC
#define CURRENT_METER_ADC_PIN   PA7
#define VBAT_ADC_PIN            PA6
#define RSSI_ADC_PIN            PA5

// Burst DShot shares one TIM_UP stream per timer, so motors need no per-channel stream
#define ENABLE_DSHOT_DMAR true
// PB9 sits on TIM4 CH4, which has no DMA request, so DShot cannot drive it with burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB10 , 1,  0) /* PPM */ \
    TIMER_PIN_MAP( 1, PB1 , 2,  0) /* S2_IN */ \
    TIMER_PIN_MAP( 2, PB0 , 2,  0) /* S3_IN */ \
    TIMER_PIN_MAP( 3, PA7 , 2,  0) /* S4_IN */ \
    TIMER_PIN_MAP( 4, PA6 , 1,  0) /* S5_IN */ \
    TIMER_PIN_MAP( 5, PA5 , 1,  0) /* S6_IN */ \
    TIMER_PIN_MAP( 6, PA10 , 1,  0) /* S1_OUT */ \
    TIMER_PIN_MAP( 7, PB3 , 1,  0) /* S2_OUT */ \
    TIMER_PIN_MAP( 8, PB8 , 1,  0) /* S3_OUT */ \
    TIMER_PIN_MAP( 9, PB9 , 1, -1) /* S4_OUT */ \
    TIMER_PIN_MAP( 10, PA0 , 2,  0) /* S5_OUT */ \
    TIMER_PIN_MAP( 11, PA1 , 2,  0) /* S6_OUT */

#define MOTOR1_PIN              PA10
#define MOTOR2_PIN              PB3
#define MOTOR3_PIN              PB8
#define MOTOR4_PIN              PB9
#define MOTOR5_PIN              PA0
#define MOTOR6_PIN              PA1
#define RX_PWM1_PIN             PB10
#define RX_PWM2_PIN             PB1
#define RX_PWM3_PIN             PB0
#define RX_PWM4_PIN             PA7
#define RX_PWM5_PIN             PA6
#define RX_PWM6_PIN             PA5
#define RX_PPM_PIN              PB10
#define LED_STRIP_PIN           PA0 // EF-only: not in the reference config
