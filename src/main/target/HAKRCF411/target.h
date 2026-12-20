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
#define BOARD_NAME        HAKRCF411
#define MANUFACTURER_ID   HARC
#define TARGET_BOARD_IDENTIFIER "HK41"
#define USBD_PRODUCT_STRING  "HAKRCF411"


#define USE_I2C
#define USE_I2C_DEVICE_1
#define I2C_DEVICE              (I2CDEV_1)
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB9
#define USE_I2C_PULLUP

#define USE_BARO
#define USE_BARO_BMP085
#define USE_BARO_BMP280
#define USE_BARO_MS5611
#define USE_BARO_QMP6988
#define BARO_I2C_INSTANCE       (I2CDEV_1)
#define DEFAULT_BARO_QMP6988

#define CAMERA_CONTROL_PIN  PB5 // PB5 is TIM3 CH2 only; TIM3 also drives motors 3 and 4 (PB1, PB0), so no mapping row

#define USE_SPI
#define USE_SPI_DEVICE_1

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6
#define SPI1_SDO_PIN            PA7

#define USE_EXTI
#define MPU_INT_EXTI            PB2
#define USE_MPU_DATA_READY_SIGNALW

#define USE_GYRO
#define USE_ACC

#define ICM20689_CS_PIN          PA4
#define ICM20689_SPI_BUS    SPIDEV_1

#define USE_GYRO_SPI_ICM20689
#define GYRO_ICM20689_ALIGN      CW270_DEG

#define USE_ACC_SPI_ICM20689
#define ACC_ICM20689_ALIGN       CW270_DEG

#define MPU6000_CS_PIN           PA4
#define MPU6000_SPI_BUS     SPIDEV_1

#define USE_GYRO_SPI_MPU6000
#define GYRO_MPU6000_ALIGN      CW270_DEG

#define USE_ACC_SPI_MPU6000
#define ACC_MPU6000_ALIGN       CW270_DEG


#define LED0_PIN                PC13

#define USE_VCP

#define USE_UART1
#define UART1_RX_PIN            PA10
#define UART1_TX_PIN            PA9

#define USE_UART2
#define UART2_RX_PIN            PA3
#define UART2_TX_PIN            PA2

#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2

#define SERIAL_PORT_COUNT       5

#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define SERIALRX_PROVIDER       SERIALRX_SBUS


#define USE_GPS
#define USE_GPS_UBLOX
#define USE_GPS_NMEA

#define USE_SPI_DEVICE_2
#define SPI3_SCK_PIN            PB13
#define SPI3_SDI_PIN            PB14
#define SPI3_SDO_PIN            PB15

#define USE_OSD
#define USE_MAX7456
#define MAX7456_SPI_INSTANCE    SPI2
#define MAX7456_SPI_CS_PIN      PB12

#define USE_ADC
#define ADC1_DMA_OPT 1
#define VBAT_ADC_PIN            PA0
#define CURRENT_METER_ADC_PIN   PA1


#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE    CURRENT_METER_ADC

#define ENABLE_DSHOT_DMAR       true

#define USE_BEEPER
#define BEEPER_PIN              PC14
#define BEEPER_INVERTED

#define ESCSERIAL_TIMER_TX_PIN PA3
#define USE_SERIAL_4WAY_BLHELI_INTERFACE

#define INVERTER_PIN_UART1      PB4



#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, PB7 , 1,  0) \
    TIMER_PIN_MAP( 1, PA8 , 1,  0) \
    TIMER_PIN_MAP( 2, PB10 , 1,  0) \
    TIMER_PIN_MAP( 3, PB1 , 2,  0) \
    TIMER_PIN_MAP( 4, PB0 , 2,  0) \
    TIMER_PIN_MAP( 5, PA15 , 1,  0) \
    TIMER_PIN_MAP( 6, PB3 , 1,  0) \
    TIMER_PIN_MAP( 7, PB6 , 1,  0)

#define MOTOR1_PIN              PA8
#define MOTOR2_PIN              PB10
#define MOTOR3_PIN              PB1
#define MOTOR4_PIN              PB0
#define MOTOR5_PIN              PA15
#define MOTOR6_PIN              PB3
#define RX_PPM_PIN              PB7
#define LED_STRIP_PIN           PB6



