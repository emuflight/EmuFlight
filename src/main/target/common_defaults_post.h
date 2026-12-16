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

// fc/config

#ifndef TARGET_BOARD_IDENTIFIER
#if defined(STM32F405xx)
#define TARGET_BOARD_IDENTIFIER "S405"
#elif defined(STM32F411xE)
#define TARGET_BOARD_IDENTIFIER "S411"
#elif defined(STM32F446xx)
#define TARGET_BOARD_IDENTIFIER "S446"
#elif defined(STM32F722xx)
#define TARGET_BOARD_IDENTIFIER "S7X2"
#elif defined(STM32F745xx)
#define TARGET_BOARD_IDENTIFIER "S745"
#elif defined(STM32H743xx)
#define TARGET_BOARD_IDENTIFIER "SH74"
#elif defined(STM32H723xx) || defined(STM32H725xx)
#define TARGET_BOARD_IDENTIFIER "SH72"
#endif
#endif

// pg/max7456

#ifdef USE_MAX7456
#ifndef MAX7456_CLOCK_CONFIG_DEFAULT
#define MAX7456_CLOCK_CONFIG_DEFAULT    MAX7456_CLOCK_CONFIG_OC
#endif

#ifndef MAX7456_SPI_CS_PIN
#define MAX7456_SPI_CS_PIN              NONE
#endif

#ifndef MAX7456_SPI_INSTANCE
#define MAX7456_SPI_INSTANCE            NULL
#endif
#endif

// pg/bus_i2c

#ifdef I2C_FULL_RECONFIGURABILITY
#ifdef USE_I2C_DEVICE_1
#define I2C1_SCL_PIN NONE
#define I2C1_SDA_PIN NONE
#endif

#ifdef USE_I2C_DEVICE_2
#define I2C2_SCL_PIN NONE
#define I2C2_SDA_PIN NONE
#endif

#ifdef USE_I2C_DEVICE_3
#define I2C3_SCL_PIN NONE
#define I2C3_SDA_PIN NONE
#endif

#ifdef USE_I2C_DEVICE_4
#define I2C4_SCL_PIN NONE
#define I2C4_SDA_PIN NONE
#endif

#else // I2C_FULL_RECONFIGURABILITY

// Backward compatibility for exisiting targets

#ifdef STM32F4
#ifndef I2C1_SCL_PIN
#define I2C1_SCL_PIN PB6
#endif
#ifndef I2C1_SDA_PIN
#define I2C1_SDA_PIN PB7
#endif
#ifndef I2C2_SCL_PIN
#define I2C2_SCL_PIN PB10
#endif
#ifndef I2C2_SDA_PIN
#define I2C2_SDA_PIN PB11
#endif
#ifndef I2C3_SCL_PIN
#define I2C3_SCL_PIN PA8
#endif
#ifndef I2C3_SDA_PIN
#define I2C3_SDA_PIN PC9
#endif
#endif // STM32F4

#ifdef STM32F7
#ifndef I2C1_SCL_PIN
#define I2C1_SCL_PIN PB6
#endif
#ifndef I2C1_SDA_PIN
#define I2C1_SDA_PIN PB7
#endif
#ifndef I2C2_SCL_PIN
#define I2C2_SCL_PIN PB10
#endif
#ifndef I2C2_SDA_PIN
#define I2C2_SDA_PIN PB11
#endif
#ifndef I2C3_SCL_PIN
#define I2C3_SCL_PIN PA8
#endif
#ifndef I2C3_SDA_PIN
#define I2C3_SDA_PIN PB4
#endif
#ifndef I2C4_SCL_PIN
#define I2C4_SCL_PIN PD12
#endif
#ifndef I2C4_SDA_PIN
#define I2C4_SDA_PIN PD13
#endif
#endif // STM32F7

#ifdef STM32H7
#ifndef I2C1_SCL_PIN
#define I2C1_SCL_PIN PB6
#endif
#ifndef I2C1_SDA_PIN
#define I2C1_SDA_PIN PB7
#endif
#ifndef I2C2_SCL_PIN
#define I2C2_SCL_PIN PB10
#endif
#ifndef I2C2_SDA_PIN
#define I2C2_SDA_PIN PB11
#endif
#ifndef I2C3_SCL_PIN
#define I2C3_SCL_PIN PA8
#endif
#ifndef I2C3_SDA_PIN
#define I2C3_SDA_PIN PB4
#endif
#ifndef I2C4_SCL_PIN
#define I2C4_SCL_PIN PD12
#endif
#ifndef I2C4_SDA_PIN
#define I2C4_SDA_PIN PD13
#endif
#endif // STM32H7

#endif // I2C_FULL_RECONFIGURABILITY

// Default values for internal pullup

#if defined(USE_I2C_PULLUP)
#define I2C1_PULLUP true
#define I2C2_PULLUP true
#define I2C3_PULLUP true
#define I2C4_PULLUP true
#else
#define I2C1_PULLUP false
#define I2C2_PULLUP false
#define I2C3_PULLUP false
#define I2C4_PULLUP false
#endif

// pg/bus_spi

#ifdef SPI_FULL_RECONFIGURABILITY

#ifdef USE_SPI_DEVICE_1
#define SPI1_SCK_PIN    NONE
#define SPI1_SDI_PIN    NONE
#define SPI1_SDO_PIN    NONE
#endif

#ifdef USE_SPI_DEVICE_2
#define SPI2_SCK_PIN    NONE
#define SPI2_SDI_PIN    NONE
#define SPI2_SDO_PIN    NONE
#endif

#ifdef USE_SPI_DEVICE_3
#define SPI3_SCK_PIN    NONE
#define SPI3_SDI_PIN    NONE
#define SPI3_SDO_PIN    NONE
#endif

#ifdef USE_SPI_DEVICE_4
#define SPI4_SCK_PIN    NONE
#define SPI4_SDI_PIN    NONE
#define SPI4_SDO_PIN    NONE
#endif

#ifdef USE_SPI_DEVICE_5
#define SPI5_SCK_PIN    NONE
#define SPI5_SDI_PIN    NONE
#define SPI5_SDO_PIN    NONE
#endif

#ifdef USE_SPI_DEVICE_6
#define SPI6_SCK_PIN    NONE
#define SPI6_SDI_PIN    NONE
#define SPI6_SDO_PIN    NONE
#endif

#else

// Pin defaults for backward compatibility

#ifndef SPI1_SCK_PIN
#define SPI1_SCK_PIN    PA5
#define SPI1_SDI_PIN    PA6
#define SPI1_SDO_PIN    PA7
#endif

#ifndef SPI2_SCK_PIN
#define SPI2_SCK_PIN    PB13
#define SPI2_SDI_PIN    PB14
#define SPI2_SDO_PIN    PB15
#endif

#ifndef SPI3_SCK_PIN
#define SPI3_SCK_PIN    PB3
#define SPI3_SDI_PIN    PB4
#define SPI3_SDO_PIN    PB5
#endif
#endif

#ifdef USE_SPI
#ifdef USE_SPI_DEVICE_1
#ifndef SPI1_TX_DMA_OPT
#define SPI1_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef SPI1_RX_DMA_OPT
#define SPI1_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#endif
#ifdef USE_SPI_DEVICE_2
#ifndef SPI2_TX_DMA_OPT
#define SPI2_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef SPI2_RX_DMA_OPT
#define SPI2_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#endif
#ifdef USE_SPI_DEVICE_3
#ifndef SPI3_TX_DMA_OPT
#define SPI3_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef SPI3_RX_DMA_OPT
#define SPI3_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#endif
#ifdef USE_SPI_DEVICE_4
#ifndef SPI4_TX_DMA_OPT
#define SPI4_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef SPI4_RX_DMA_OPT
#define SPI4_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#endif
#ifdef USE_SPI_DEVICE_5
#ifndef SPI5_TX_DMA_OPT
#define SPI5_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef SPI5_RX_DMA_OPT
#define SPI5_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#endif
#ifdef USE_SPI_DEVICE_6
#ifndef SPI6_TX_DMA_OPT
#define SPI6_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef SPI6_RX_DMA_OPT
#define SPI6_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#endif
#endif

// Extracted from rx/rx.c and rx/rx.h

#define RX_MAPPABLE_CHANNEL_COUNT 8

#ifndef RX_SPI_DEFAULT_PROTOCOL
#define RX_SPI_DEFAULT_PROTOCOL 0
#endif
#ifndef SERIALRX_PROVIDER
#define SERIALRX_PROVIDER SERIALRX_CRSF
#endif

#define RX_MIN_USEC 885
#define RX_MAX_USEC 2115
#define RX_MID_USEC 1500

#ifndef SPEKTRUM_BIND_PIN
#define SPEKTRUM_BIND_PIN NONE
#endif

#ifndef BINDPLUG_PIN
#define BINDPLUG_PIN NONE
#endif

#ifndef RX_SPI_BIND_PIN
#define RX_SPI_BIND_PIN NONE
#endif

#ifndef RX_SPI_LED_PIN
#define RX_SPI_LED_PIN NONE
#endif

#ifndef RX_SPI_EXTI_PIN
#define RX_SPI_EXTI_PIN NONE
#endif

#ifndef DEFAULT_RX_FEATURE
#define DEFAULT_RX_FEATURE FEATURE_RX_SERIAL
#endif

// pg/serial_uart
//
// F4/F7/H7 serialUART() all resolve DMA via serialUartConfig(); these UARTn_TX/RX_DMA_OPT
// macros are the only default-value mechanism, so no per-target macro exists for H7 here
// (unlike F4/F7's block below) -- every H7 UART gets the blanket DMA_OPT_UNUSED default
// from pg/serial_uart.c's reset function unconditionally, since H7's dmaopt selects among
// 16 DMAMUX-routable streams rather than a small fixed set (see issue #1373).
//
// Every UARTn_TX/RX_DMA_OPT below defaults to DMA_OPT_UNUSED (off) fleet-wide. A single
// valid stream/channel per UART removes ambiguity about which option to try, but not
// contention: the same boot sequence lets SPI (gyro/flash/OSD) claim DMA streams after
// every UART has already opened, so a UART defaulting to active can win a stream SPI
// needed. Some UART pairs also share a stream with each other (e.g. F7's UART3 TX and
// UART7 RX both list DMA1 Stream3 as their only/primary option) -- both need checking.
// Enabling a specific UART's DMA is a per-target decision requiring a collision check
// against that target's other SPI and UART DMA usage, not a safe fleet default.
#if defined(STM32F4) || defined(STM32F7)
#ifndef UART1_TX_DMA_OPT
#define UART1_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART1_RX_DMA_OPT
#define UART1_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART2_TX_DMA_OPT
#define UART2_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART2_RX_DMA_OPT
#define UART2_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART3_TX_DMA_OPT
#define UART3_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART3_RX_DMA_OPT
#define UART3_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART4_TX_DMA_OPT
#define UART4_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART4_RX_DMA_OPT
#define UART4_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART5_TX_DMA_OPT
#define UART5_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART5_RX_DMA_OPT
#define UART5_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART6_TX_DMA_OPT
#define UART6_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART6_RX_DMA_OPT
#define UART6_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#endif // STM32F4 || STM32F7

#if defined(STM32F7)
#ifndef UART7_TX_DMA_OPT
#define UART7_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART7_RX_DMA_OPT
#define UART7_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART8_TX_DMA_OPT
#define UART8_TX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#ifndef UART8_RX_DMA_OPT
#define UART8_RX_DMA_OPT (DMA_OPT_UNUSED)
#endif
#endif // STM32F7

// pg/timerio

#ifdef USE_TIMER_MGMT
#ifndef MAX_TIMER_PINMAP_COUNT
#define MAX_TIMER_PINMAP_COUNT 21 // largest known F405RG pinmap count
#endif
#endif
