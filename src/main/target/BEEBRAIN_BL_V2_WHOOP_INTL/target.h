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
#define BOARD_NAME        BEEBRAIN_BL_V2_WHOOP_INTL
#define MANUFACTURER_ID   NEBD
#define TARGET_BOARD_IDENTIFIER         "BeeBrain BL V2" // BeeBrain BL
#define USBD_PRODUCT_STRING             "BeeBrain BL V2"

#define USE_TARGET_CONFIG

// *************** SPI *****************************
#define USE_SPI
#define USE_SPI_DEVICE_2
#define USE_SPI_DEVICE_3

#define SPI2_NSS_PIN                    PB12
#define SPI2_SCK_PIN                    PB13
#define SPI2_SDI_PIN                    PB14
#define SPI2_SDO_PIN                    PB15

#define SPI3_NSS_PIN                    PA15
#define SPI3_SCK_PIN                    PB3
#define SPI3_SDI_PIN                    PB4
#define SPI3_SDO_PIN                    PB5

// *************** UART *****************************
#define USE_VCP
#define USE_UART1
#define USE_UART2

#define UART1_TX_PIN                    PA9
#define UART1_RX_PIN                    PA10

#define UART2_TX_PIN                    PA2
#define UART2_RX_PIN                    PA3

#define SERIAL_PORT_COUNT               3
#define USE_MSP_UART

// *************** Gyro & ACC **********************
#define USE_GYRO
#define USE_ACC

#define USE_SPI_GYRO
#define USE_ACCGYRO_BMI160
#define BMI160_SPI_DIVISOR              16

#define GYRO_BMI160_ALIGN               CW0_DEG

#define BMI160_CS_PIN                   PA4
#define BMI160_SPI_BUS             SPIDEV_3

#define USE_EXTI
#define MPU_INT_EXTI                    PB0
#define BMI160_INT_EXTI                 PB0
#define USE_MPU_DATA_READY_SIGNAL


// *************** RX ******************************
#define DJTS
#define USE_RX_SPI
#define RX_SPI_INSTANCE                 SPI2
#define RX_SCK_PIN                      SPI2_SCK_PIN
#define RX_MISO_PIN                     SPI2_SDI_PIN
#define RX_MOSI_PIN                     SPI2_SDO_PIN
#define RX_SPI_CS_PIN                   SPI2_NSS_PIN
#define RX_SPI_EXTI_PIN                 PB2
#define RX_SPI_LED_PIN                  PA13
#define RX_CC2500_SPI_TX_EN_PIN         PB10
#define RX_CC2500_SPI_ANT_SEL_PIN       PA7
#define RX_SPI_BIND_PIN                    PC15
#define RX_CC2500_SPI_LNA_EN_PIN        NONE
#define DEFAULT_RX_FEATURE              FEATURE_RX_SPI
#define RX_SPI_DEFAULT_PROTOCOL         RX_SPI_FRSKY_D
#define USE_RX_FRSKY_SPI_TELEMETRY
#define USE_RX_CC2500_SPI_DIVERSITY
#define USE_RX_CC2500_SPI_PA_LNA
#define USE_RX_FRSKY_SPI_D
#define USE_RX_FRSKY_SPI_X
#define USE_RX_SFHSS_SPI
#define USE_RX_REDPINE_SPI

// *************** OSD *****************************
#define USE_MAX7456
#define USE_NBD7456


#define MAX7456_SPI_INSTANCE            SPI3
#define MAX7456_SPI_CS_PIN              SPI3_NSS_PIN

// *************** VTX *****************************
#define USE_VTX_RTC6705
#undef USE_VTX_SMARTAUDIO
#undef USE_VTX_TRAMP
#define RTC6705_SPI_INSTANCE            SPI3
#define RTC6705_CS_PIN                  PA14

#define USE_VTX_RTC6705_SOFTSPI
#define RTC6705_SPI_MOSI_PIN            SPI3_SDO_PIN
#define RTC6705_SPICLK_PIN              SPI3_SCK_PIN
#define USE_RTC6705_SOFTSPI_ON_HW_SPI
#define RTC6705_POWER_PIN               PA6
#define RTC6705_POWER_PIN_HIGH_ENABLE
#define USE_RTC6705_PITMODE_CTRL

// *************** ADC *****************************
#define USE_ADC
#define ADC_INSTANCE                    ADC1
#define ADC1_DMA_OPT                    0
#define VBAT_ADC_PIN                    PB1
#define CURRENT_METER_ADC_PIN           PA5

#define DEFAULT_VOLTAGE_METER_SCALE              110
#define DEFAULT_CURRENT_METER_SCALE     510

#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC

// *************** OTHERS **************************
#define LED0_PIN                        PC13
#define LED1_PIN                        PC14

#define USE_BEEPER
// BEEPER_PIN shares PB10 with RX_CC2500_SPI_TX_EN_PIN above. Sibling
// BEEBRAIN_BL_V3_WHOOP boards use PA6 for RX_CC2500_SPI_TX_EN_PIN instead
// (no conflict there), but V3's RTC6705_POWER_PIN is PA8, not this board's
// PA6 - the two revisions do not share an identical pinout.
#define BEEPER_PIN                      PB10
#define BEEPER_INVERTED

#define ENABLE_DSHOT_DMAR               true

#define DEFAULT_FEATURES                (FEATURE_LED_STRIP)


// PB9 sits on TIM4 CH4, which has no DMA request, so DShot cannot drive it with burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB9 , 1, -1) /* PWM1 */ \
    TIMER_PIN_MAP( 1, PB7 , 1,  0) /* PWM2 */ \
    TIMER_PIN_MAP( 2, PB6 , 1,  0) /* PWM3 */ \
    TIMER_PIN_MAP( 3, PB8 , 1,  0) /* PWM4 */ \
    TIMER_PIN_MAP( 4, PA0 , 2,  0)

#define MOTOR1_PIN              PB9
#define MOTOR2_PIN              PB7
#define MOTOR3_PIN              PB6
#define MOTOR4_PIN              PB8
#define LED_STRIP_PIN           PA0
