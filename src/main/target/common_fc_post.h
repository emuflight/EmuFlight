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

// Touch up configuration

#pragma once

#include "build/version.h"

// Targets with built-in vtx do not need external vtx
#if defined(USE_VTX_RTC6705) && !defined(VTX_RTC6705_OPTIONAL)
#undef USE_VTX_SMARTAUDIO
#undef USE_VTX_TRAMP
#endif

// IMUF9001 boards own SPI1 DMA directly (accgyro_mpu.c); spiInitBusDMA() itself
// skips SPIDEV_1 under USE_GYRO_IMUF9001, so SPI2/SPI3 on these boards still
// activate the generic path here.

#ifndef USE_DSHOT
#undef USE_ESC_SENSOR
#endif

// XXX Followup implicit dependencies among DASHBOARD, display_xxx and USE_I2C.
// XXX This should eventually be cleaned up.
#ifndef USE_I2C
#undef USE_I2C_OLED_DISPLAY
#undef USE_DASHBOARD
#else
#ifdef USE_DASHBOARD
#define USE_I2C_OLED_DISPLAY
#endif
#endif

// XXX Remove USE_BARO_BMP280 and USE_BARO_MS5611 if USE_I2C is not defined.
// XXX This should go away buy editing relevant target.h files
#if !defined(USE_I2C)
#if defined(USE_BARO_BMP280)
#undef USE_BARO_BMP280
#endif
#if defined(USE_BARO_MS5611)
#undef USE_BARO_MS5611
#endif
#endif

// Compass: a board with no compass bus and no named compass driver cannot use a compass.
#if defined(USE_MAG) && !(defined(USE_I2C) && (defined(MAG_I2C_INSTANCE) || defined(I2C_DEVICE))) \
    && !defined(USE_MAG_HMC5883) && !defined(USE_MAG_QMC5883) && !defined(USE_MAG_LIS3MDL) \
    && !defined(USE_MAG_LIS2MDL) && !defined(USE_MAG_IST8310) \
    && !defined(USE_MAG_AK8963) && !defined(USE_MAG_AK8975) && !defined(USE_MAG_SPI_HMC5883) \
    && !defined(USE_MAG_SPI_AK8963) && !defined(USE_FAKE_MAG)
#undef USE_MAG
#endif

// A target that names an HMC5883, QMC5883, AK89xx or SPI compass driver keeps its choice; otherwise it gets the default set.
#if defined(USE_MAG) && !defined(USE_MAG_HMC5883) && !defined(USE_MAG_QMC5883) \
    && !defined(USE_MAG_AK8963) && !defined(USE_MAG_AK8975) && !defined(USE_MAG_SPI_HMC5883) \
    && !defined(USE_MAG_SPI_AK8963) && !defined(USE_FAKE_MAG)
#define USE_MAG_HMC5883
#define USE_MAG_QMC5883
#define USE_MAG_LIS2MDL
#define USE_MAG_LIS3MDL
#define USE_MAG_IST8310
#endif

#if !defined(USE_SERIALRX)
#undef USE_SERIALRX_CRSF
#undef USE_SERIALRX_IBUS
#undef USE_SERIALRX_JETIEXBUS
#undef USE_SERIALRX_SBUS
#undef USE_SERIALRX_SPEKTRUM
#undef USE_SERIALRX_SUMD
#undef USE_SERIALRX_SUMH
#undef USE_SERIALRX_XBUS
#undef USE_SERIALRX_FPORT
#endif

#if !defined(USE_TELEMETRY)
#undef USE_CRSF_CMS_TELEMETRY
#undef USE_TELEMETRY_CRSF
#undef USE_TELEMETRY_GHST
#undef USE_TELEMETRY_FRSKY_HUB
#undef USE_TELEMETRY_HOTT
#undef USE_TELEMETRY_IBUS
#undef USE_TELEMETRY_IBUS_EXTENDED
#undef USE_TELEMETRY_JETIEXBUS
#undef USE_TELEMETRY_LTM
#undef USE_TELEMETRY_MAVLINK
#undef USE_TELEMETRY_SMARTPORT
#undef USE_TELEMETRY_SRXL
#undef USE_SERIALRX_FPORT
#endif

#if !defined(USE_SERIALRX_GHST)
#undef USE_TELEMETRY_GHST
#endif

#if !defined(USE_SERIALRX_CRSF)
#undef USE_TELEMETRY_CRSF
#endif

#if !defined(USE_TELEMETRY_CRSF) || !defined(USE_CMS)
#undef USE_CRSF_CMS_TELEMETRY
#endif

#if !defined(USE_SERIALRX_JETIEXBUS)
#undef USE_TELEMETRY_JETIEXBUS
#endif

#if !defined(USE_TELEMETRY_IBUS)
#undef USE_TELEMETRY_IBUS_EXTENDED
#endif

// If USE_SERIALRX_SPEKTRUM was dropped by a target, drop all related options
#ifndef USE_SERIALRX_SPEKTRUM
#undef USE_SPEKTRUM_BIND
#undef USE_SPEKTRUM_BIND_PLUG
#undef USE_SPEKTRUM_REAL_RSSI
#undef USE_SPEKTRUM_FAKE_RSSI
#undef USE_SPEKTRUM_RSSI_PERCENT_CONVERSION
#undef USE_SPEKTRUM_VTX_CONTROL
#undef USE_SPEKTRUM_VTX_TELEMETRY
#undef USE_SPEKTRUM_CMS_TELEMETRY
#undef USE_TELEMETRY_SRXL
#endif

#if !defined(USE_TELEMETRY_SMARTPORT) && !defined(USE_TELEMETRY_CRSF)
#undef USE_MSP_OVER_TELEMETRY
#endif

/* If either VTX_CONTROL or VTX_COMMON is undefined then remove common code and device drivers */
#if !defined(USE_VTX_COMMON) || !defined(USE_VTX_CONTROL)
#undef USE_VTX_COMMON
#undef USE_VTX_CONTROL
#undef USE_VTX_TRAMP
#undef USE_VTX_SMARTAUDIO
#endif

#if defined(USE_RX_FRSKY_SPI_D) || defined(USE_RX_FRSKY_SPI_X) || defined(USE_RX_REDPINE_SPI)
#define USE_RX_CC2500
#define USE_RX_CC2500_BIND
#define USE_RX_FRSKY_SPI
#endif

#if defined(USE_RX_SFHSS_SPI)
#define USE_RX_CC2500
#define USE_RX_CC2500_BIND
#endif

#if defined(USE_RX_CC2500_BIND) || defined(USE_RX_FLYSKY) || defined(USE_RX_EXPRESSLRS)
#define USE_RX_BIND
#endif

// Burst dshot to default off if not configured explicitly by target
#ifndef ENABLE_DSHOT_DMAR
#define ENABLE_DSHOT_DMAR false
#endif

// Some target doesn't define USE_ADC which USE_ADC_INTERNAL depends on
#ifndef USE_ADC
#undef USE_ADC_INTERNAL
#endif

#if !defined(USE_VCP) || defined(STM32F7) || defined(STM32H7)
#undef USE_USB_CDC_HID
#endif

// Determine if the target could have a 32KHz capable gyro
#if defined(USE_GYRO_SPI_MPU6500) || defined(USE_GYRO_SPI_MPU9250) || defined(USE_GYRO_SPI_ICM20689)
#define USE_32K_CAPABLE_GYRO
#endif

// Flash chip-variant → NOR interface (flash_m25p16.c guard)
#if (defined(USE_FLASH_W25M512) || defined(USE_FLASH_W25Q128FV) || defined(USE_FLASH_PY25Q128HA)) && !defined(USE_FLASH_M25P16)
#define USE_FLASH_M25P16
#endif

// W25M02G is two stacked W25N01G NAND dies; activate the per-die driver
#if defined(USE_FLASH_W25M02G) && !defined(USE_FLASH_W25N01G)
#define USE_FLASH_W25N01G
#endif

// W25N01G or W25N02K → USE_FLASH_W25N (flash_w25n.c guard)
#if defined(USE_FLASH_W25N02K) || defined(USE_FLASH_W25N01G)
#define USE_FLASH_W25N
#endif

// M25P16 or W25N → USE_FLASH_W25M (flash_w25m.c dispatcher guard)
#if (defined(USE_FLASH_M25P16) || defined(USE_FLASH_W25N)) && !defined(USE_FLASH_W25M)
#define USE_FLASH_W25M
#endif

// Aggregate: any valid chip driver present → USE_FLASH_CHIP
#if defined(USE_FLASH_M25P16) || defined(USE_FLASH_W25M) || defined(USE_FLASH_W25N) || defined(USE_FLASH_W25Q128FV)
#if !defined(USE_FLASH_CHIP)
#define USE_FLASH_CHIP
#endif
#endif

// Derive USE_FLASH for targets that omit it in target.h
#if (defined(USE_FLASH_M25P16) || defined(USE_FLASH_W25N) || defined(USE_FLASH_W25Q128FV)) && !defined(USE_FLASH)
#define USE_FLASH
#endif

// SPI bus selector used by flash_impl.h
#if defined(USE_SPI) && (defined(USE_FLASH_M25P16) || defined(USE_FLASH_W25M512) || defined(USE_FLASH_W25N) || defined(USE_FLASH_W25M02G))
#if !defined(USE_FLASH_SPI)
#define USE_FLASH_SPI
#endif
#endif

// Auto-enable tools and filesystem when flash is present
#ifdef USE_FLASH
#if !defined(USE_FLASH_TOOLS)
#define USE_FLASH_TOOLS
#endif
#if !defined(USE_FLASHFS)
#define USE_FLASHFS
#endif
#endif

// Roll back tools/fs if no valid chip driver was activated
#ifndef USE_FLASH_CHIP
#undef USE_FLASH_TOOLS
#undef USE_FLASHFS
#endif

// USE_USB_MSC requires a storage backend (SDCARD or FLASHFS, after auto-derivation) and F4/F7/H7/AT32F4 MCU.
// This check must come after the flash auto-derivation above so that targets using USE_FLASH_W25*
// (which auto-derive USE_FLASHFS) are not incorrectly stripped.
#if (!defined(USE_SDCARD) && !defined(USE_FLASHFS)) || !(defined(STM32F4) || defined(STM32F7) || defined(STM32H7) || defined(AT32F4))
#undef USE_USB_MSC
#endif

// The AT32 MSC path shares the USB core and disconnect pulse with the VCP code.
#if defined(AT32F4) && !defined(USE_VCP)
#undef USE_USB_MSC
#endif

#if defined(USE_USB_CDC_HID) || defined(USE_USB_MSC)
#define USE_USB_ADVANCED_PROFILES
#endif

#if defined(USE_MAX7456)
#define USE_OSD
#endif

#if defined(USE_GPS_RESCUE)
#define USE_GPS
#endif

// CX10 is a special case of SPI RX which requires XN297
#if defined(USE_RX_CX10)
#define USE_RX_XN297
#endif

#ifndef USE_BLACKBOX
#undef USE_USB_MSC
#endif

#ifndef USE_GPS_RESCUE
#undef USE_CMS_GPS_RESCUE_MENU
#endif

#ifndef USE_CMS
#undef USE_CMS_FAILSAFE_MENU
#endif

#if (!defined(USE_GPS_RESCUE) || !defined(USE_CMS_FAILSAFE_MENU))
#undef USE_CMS_GPS_RESCUE_MENU
#endif

#if !defined(USE_SERIAL_4WAY_BLHELI_BOOTLOADER) && !defined(USE_SERIAL_4WAY_SK_BOOTLOADER)
#undef  USE_SERIAL_4WAY_BLHELI_INTERFACE
#elif !defined(USE_SERIAL_4WAY_BLHELI_INTERFACE) && (defined(USE_SERIAL_4WAY_BLHELI_BOOTLOADER) || defined(USE_SERIAL_4WAY_SK_BOOTLOADER))
#define USE_SERIAL_4WAY_BLHELI_INTERFACE
#endif

// CONFIG_IN_RAM: firmware uses a RAM array as config storage (no flash write needed).
// Required for EXST targets where the linker script has no FLASH_CONFIG section
// (e.g. H730 running from OctoSPI, bootloader-managed memory-mapped mode).
// CONFIG_IN_EXTERNAL_FLASH stages config in the same RAM array, then streams it out to a
// partition on an external SPI flash chip (see config_eeprom.c/config_streamer.c) - it does
// NOT define EEPROM_IN_RAM, since a real backing store exists.
// Aliases __config_start/__config_end to eepromData[] so config_eeprom.c and
// config_streamer.c see valid addresses without linker-script symbols.
#if defined(CONFIG_IN_RAM) || defined(CONFIG_IN_EXTERNAL_FLASH)
#if defined(CONFIG_IN_RAM) && !defined(EEPROM_IN_RAM)
#define EEPROM_IN_RAM
#endif
#ifndef EEPROM_SIZE
#define EEPROM_SIZE     4096
#endif
extern uint8_t eepromData[EEPROM_SIZE];
#define __config_start  (*eepromData)
#define __config_end    (*(eepromData + EEPROM_SIZE))
#endif

// 16 KB ITCM MCUs are short of ITCM RAM: FAST_CODE_PREF stays empty there, so decorated functions run from flash.
#if !defined(FAST_CODE_PREF) && (defined(STM32F722xx) || defined(STM32F745xx))
#define FAST_CODE_PREF
#endif

// Every other target places FAST_CODE_PREF as FAST_CODE.
#ifndef FAST_CODE_PREF
#define FAST_CODE_PREF  FAST_CODE
#endif

// F7 has 16 KB of ITCM: cold helpers called from FAST_CODE stay out of line so LTO does not inline them into ITCM.
#if defined(STM32F7)
#define COLD_CODE_NOINLINE  NOINLINE
#else
#define COLD_CODE_NOINLINE
#endif

#if defined(USABLE_TIMER_CHANNEL_COUNT) && (USABLE_TIMER_CHANNEL_COUNT + 0) > 0
#error "The per-board timerHardware[] array was removed: define TIMER_PIN_MAPPING and the MOTORn_PIN, SERVOn_PIN, RX_PPM_PIN, LED_STRIP_PIN macros in target.h"
#endif
