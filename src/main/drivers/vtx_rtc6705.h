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

/*
 * Author: Giles Burgess (giles@multiflite.co.uk)
 *
 * This source code is provided as is and can be used/modified so long
 * as this header is maintained with the file at all times.
 */

#pragma once

#include <stdint.h>

#define VTX_RTC6705_BAND_COUNT      5
#define VTX_RTC6705_CHANNEL_COUNT   8
#ifndef ENABLE_RTC6705_DYNAMIC_POWER_CTRL
#define ENABLE_RTC6705_DYNAMIC_POWER_CTRL 0
#endif

#if ENABLE_RTC6705_DYNAMIC_POWER_CTRL
#if !defined(RTC6705_EX_POWER_1_PIN) || !defined(RTC6705_EX_POWER_2_PIN)
#error "ENABLE_RTC6705_DYNAMIC_POWER_CTRL needs RTC6705_EX_POWER_1_PIN and RTC6705_EX_POWER_2_PIN"
#endif
#if defined(RTC6705_POWER_PIN)
#error "ENABLE_RTC6705_DYNAMIC_POWER_CTRL and RTC6705_POWER_PIN cannot both be defined"
#endif
#if defined(USE_VTX_RTC6705_SOFTSPI)
#error "ENABLE_RTC6705_DYNAMIC_POWER_CTRL is not supported with USE_VTX_RTC6705_SOFTSPI"
#endif
#define VTX_RTC6705_POWER_COUNT     3   // index 0 to 2 = external codes 00, 01, 10 (code 11 is undefined and unsafe)
#else
#define VTX_RTC6705_POWER_COUNT     3
#endif
#if ENABLE_RTC6705_DYNAMIC_POWER_CTRL
#define VTX_RTC6705_DEFAULT_POWER   0   // lowest level: used for low power on disarm and pit mode
#else
#define VTX_RTC6705_DEFAULT_POWER   1
#endif

#if defined(RTC6705_POWER_PIN) || ENABLE_RTC6705_DYNAMIC_POWER_CTRL
#define VTX_RTC6705_MIN_POWER   0
#else
#define VTX_RTC6705_MIN_POWER   1
#endif

#define VTX_RTC6705_FREQ_MIN    5600
#define VTX_RTC6705_FREQ_MAX    5950

#define VTX_RTC6705_BOOT_DELAY  350 // milliseconds

void rtc6705IOInit(void);
void rtc6705SetFrequency(uint16_t freq);
void rtc6705SetRFPower(uint8_t rf_power);
void rtc6705Disable(void);
void rtc6705Enable(void);
