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
#define BOARD_NAME        SPARKY2
#define MANUFACTURER_ID   FOSS
#define TARGET_BOARD_IDENTIFIER "SPK2"

#define USBD_PRODUCT_STRING "Sparky 2.0"
#ifdef OPBL
#define USBD_SERIALNUMBER_STRING "0x8020000"
#endif

#define LED0_PIN                PB5
#define LED1_PIN                PB4
#define LED2_PIN                PB6

#define USE_BEEPER
#define BEEPER_PIN              PC9
#define BEEPER_INVERTED

#define INVERTER_PIN_UART6      PC6

// MPU9250 interrupt
#define USE_EXTI
#define MPU_INT_EXTI            PC5
//#define DEBUG_MPU_DATA_READY_INTERRUPT
#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define MPU9250_CS_PIN          PC4
#define MPU9250_SPI_BUS    SPIDEV_1

#define USE_ACC
#define USE_ACC_SPI_MPU9250
#define ACC_MPU9250_ALIGN       CW270_DEG

#define USE_GYRO
#define USE_GYRO_SPI_MPU9250
#define GYRO_MPU9250_ALIGN      CW270_DEG

#define USE_MAG
//#define USE_MAG_HMC5883
#define USE_MAG_AK8963

//#define MAG_HMC5883_ALIGN       CW180_DEG
#define MAG_AK8963_ALIGN        CW270_DEG

#define USE_BARO
#define USE_BARO_MS5611
//#define USE_BARO_BMP280

#define FLASH_CS_PIN            PB3
#define FLASH_SPI_INSTANCE      SPI3

//#define RFM22B_CS_PIN           PA15
//#define RFM22B_SPI_INSTANCE     SPI3

#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_TOOLS

#define USE_VCP
#define USE_USB_DETECT
#define USB_DETECT_PIN          PA8

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9
#define UART1_AHB1_PERIPHERALS  RCC_AHB1Periph_DMA2

#define USE_UART3
#define UART3_RX_PIN            PB11
#define UART3_TX_PIN            PB10

#define USE_UART6
#define UART6_RX_PIN            PC7
#define UART6_TX_PIN            PC6 //inverter

#define SERIAL_PORT_COUNT 4

#define ESCSERIAL_TIMER_TX_PIN  PC7  // (HARDARE=0,PPM)

#define USE_SPI

#define USE_SPI_DEVICE_1 //MPU9250
#define SPI1_NSS_PIN            PC4
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_SPI_DEVICE_3 //dataflash
#define SPI3_NSS_PIN            PB3
#define SPI3_SCK_PIN            PC10
#define SPI3_SDI_PIN            PC11
#define SPI3_SDO_PIN            PC12

#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)

#define USE_ADC
#define VBAT_ADC_PIN            PC1
#define CURRENT_METER_ADC_PIN   PC2

#undef USE_LED_STRIP

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS
#define SERIALRX_UART           SERIAL_PORT_USART6


// Burst DShot shares one TIM_UP stream per timer, so motors need no per-channel stream
#define ENABLE_DSHOT_DMAR true
// PB0 and PA3 share DMA1 Stream 7 on option 0; PA3 uses option 1 (DMA1 Stream 6) so motors 1 to 4 have their own streams with DShot burst off
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PC7 , 2,  0) /* PPM IN */ \
    TIMER_PIN_MAP( 1, PB14 , 3, -1) /* S2_IN */ \
    TIMER_PIN_MAP( 2, PB15 , 3, -1) /* S3_IN - GPIO_PartialRemap_TIM3 */ \
    TIMER_PIN_MAP( 3, PC8 , 2,  0) /* S4_IN */ \
    TIMER_PIN_MAP( 4, PC9 , 2,  0) /* S5_IN */ \
    TIMER_PIN_MAP( 5, PB0 , 2,  0) /* S1_OUT */ \
    TIMER_PIN_MAP( 6, PB1 , 2,  0) /* S2_OUT */ \
    TIMER_PIN_MAP( 7, PA3 , 1,  1) /* S3_OUT */ \
    TIMER_PIN_MAP( 8, PA2 , 1,  0) /* S4_OUT */ \
    TIMER_PIN_MAP( 9, PA1 , 2,  0) /* S5_OUT - GPIO_PartialRemap_TIM3 */ \
    TIMER_PIN_MAP( 10, PA0 , 2,  0) /* S6_OUT */

#define MOTOR1_PIN              PB0
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PA3
#define MOTOR4_PIN              PA2
#define MOTOR5_PIN              PA1
#define MOTOR6_PIN              PA0
#define RX_PWM1_PIN             PC7
#define RX_PWM2_PIN             PB14
#define RX_PWM3_PIN             PB15
#define RX_PWM4_PIN             PC8
#define RX_PWM5_PIN             PC9
#define RX_PPM_PIN              PC7
