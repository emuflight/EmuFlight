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


#define FC_TARGET_MCU     STM32F7X2
#define BOARD_NAME        GRAVITYF7
#define MANUFACTURER_ID   FLMO
#define TARGET_BOARD_IDENTIFIER         "FLMD"
#define USBD_PRODUCT_STRING             "GRAVITYF7"


#define ENABLE_DSHOT_DMAR               true

// led & beep
#define LED0_PIN                        PC14

#define USE_BEEPER
#define BEEPER_PIN                      PC13
#define BEEPER_INVERTED

// SPIs & Gyro
#define USE_EXTI
#define MPU_INT_EXTI                    PB10
#define USE_MPU_DATA_READY_SIGNAL
#define ENSURE_MPU_DATA_READY_IS_LOW

#define USE_GYRO
#define USE_ACC
#define USE_GYRO_SPI_MPU6000
#define USE_ACC_SPI_MPU6000
#define MPU6000_CS_PIN                  SPI1_NSS_PIN
#define MPU6000_SPI_BUS            SPIDEV_1
#define GYRO_MPU6000_ALIGN              CW0_DEG_FLIP
#define ACC_MPU6000_ALIGN               GYRO_MPU6000_ALIGN

#define GYRO_1_CS_PIN                   MPU6000_CS_PIN
#define GYRO_1_SPI_BUS             MPU6000_SPI_BUS
#define GYRO_1_ALIGN                    CW0_DEG_FLIP

#define USE_SPI
#define USE_SPI_DEVICE_1
#define SPI1_NSS_PIN                    PB0
#define SPI1_SCK_PIN                    PA5
#define SPI1_SDI_PIN                    PA6
#define SPI1_SDO_PIN                    PA7

// Baro
#define BARO_I2C_INSTANCE               (I2CDEV_1)
#define USE_BARO
#define USE_BARO_BMP280

// i2c
#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE_1                    (I2CDEV_1)
#define I2C1_SCL_PIN                    PB8
#define I2C1_SDA_PIN                    PB9

// mag
#define MAG_I2C_INSTANCE                (I2CDEV_1)
#define USE_MAG

// USB
#define USE_VCP
#define USB_DETECT_PIN                  PA10
#define USE_USB_DETECT

// UARTs
#define USE_UART1
#define UART1_TX_PIN                    PB6
#define UART1_RX_PIN                    PB7

#define USE_UART2
#define UART2_TX_PIN                    PA2
#define UART2_RX_PIN                    PA3

#define USE_UART3
#define UART3_TX_PIN                    PC10
#define UART3_RX_PIN                    PC11

#define USE_UART4
#define UART4_TX_PIN                    PA0
#define UART4_RX_PIN                    PA1

#define USE_UART5
#define UART5_TX_PIN                    PC12
#define UART5_RX_PIN                    PD2

#define USE_UART6
#define UART6_TX_PIN                    PC6
#define UART6_RX_PIN                    PC7

#define SERIAL_PORT_COUNT               7

// USER pin
#define USE_PINIO
#define PINIO1_PIN                      PC2 // VTX power switcher
#define USE_PINIOBOX

// OSD
#define USE_OSD
#define USE_SPI_DEVICE_2 // MAX7456
#define SPI2_NSS_PIN                    PB12
#define SPI2_SCK_PIN                    PB13
#define SPI2_SDI_PIN                    PB14
#define SPI2_SDO_PIN                    PB15

#define USE_MAX7456
#define MAX7456_SPI_INSTANCE            SPI2
#define MAX7456_SPI_CS_PIN              SPI2_NSS_PIN

// BLACKBOX
#define USE_SPI_DEVICE_3 // FLASH
#define SPI3_NSS_PIN                    PB2
#define SPI3_SCK_PIN                    PB3
#define SPI3_SDI_PIN                    PB4
#define SPI3_SDO_PIN                    PB5

#define ENABLE_BLACKBOX_LOGGING_ON_SPIFLASH_BY_DEFAULT
#define USE_FLASHFS
#define USE_FLASH_M25P16
#define USE_FLASH_W25Q128FV
#define FLASH_CS_PIN                    SPI3_NSS_PIN
#define FLASH_SPI_INSTANCE              SPI3

// ADC
#define USE_ADC
#define ADC1_DMA_OPT 1
#define ADC_INSTANCE                     ADC1

#define VBAT_ADC_PIN                     PC1
#define CURRENT_METER_ADC_PIN            PC0

#define DEFAULT_CURRENT_METER_SCALE      182
#define DEFAULT_VOLTAGE_METER_SCALE                 111

#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC

// Telem ESC
#define ESCSERIAL_TIMER_TX_PIN           PC7  // (HARDWARE=0)

// DEFAULT FEATURE
#define DEFAULT_RX_FEATURE              FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER               SERIALRX_SBUS
#define SERIALRX_UART                   SERIAL_PORT_USART1

/*--------Camera comtrol-----------*/
#define USE_CAMERA_CONTROL
#define CAMERA_CONTROL_PIN              PB1 //  and PC4 Hardware DAC_1
/*---------------------------------*/


// PA9 and PA8 share DMA2 Stream 6 on option 0; PA8 uses option 1 (DMA2 Stream 1) so motors 1 to 4 have their own streams with DShot burst off
// PA9 stays on option 0, which shares DMA2 Stream 6 channel 0 with TIM1 CH1 requests; its other option is DMA2 Stream 2, held by PC8 whose other option is ADC1's DMA2 Stream 4
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB7 , 1,  0) /* PPM&SBUS */ \
    TIMER_PIN_MAP( 1, PA9 , 1,  0) /* S1 (2,1) */ \
    TIMER_PIN_MAP( 2, PA8 , 1,  1) /* S2 (2,1) */ \
    TIMER_PIN_MAP( 3, PC8 , 2,  0) /* S3 (2,5) */ \
    TIMER_PIN_MAP( 4, PC9 , 2,  0) /* S4 (2,5) */ \
    TIMER_PIN_MAP( 5, PA15 , 1,  0) /* LED STRIP(1,5) */ \
    TIMER_PIN_MAP( 6, PB1 , 2,  0) /* FC CAM */

#define MOTOR1_PIN              PA9
#define MOTOR2_PIN              PA8
#define MOTOR3_PIN              PC8
#define MOTOR4_PIN              PC9
#define RX_PPM_PIN              PB7
#define LED_STRIP_PIN           PA15