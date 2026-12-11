/*
 * This file is part of EmuFlight.
 *
 * EmuFlight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * EmuFlight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 */

#pragma once

#include <stdint.h>

// Compass declination over MSP. The stored value (compassConfig()->mag_declination) is [sign]dddmm: degrees and minutes.
// The MSP value is decimal degrees * 100 (EmuConfigurator divides by 100). Minutes round to the nearest 0.01 degree.

static inline int16_t mspCompassDeclinationFromStored(int16_t stored)
{
    const int deg = stored / 100;
    const int min = stored % 100; // same sign as stored
    return (int16_t)(deg * 100 + (min * 100 + (min >= 0 ? 30 : -30)) / 60);
}

static inline int16_t mspCompassDeclinationToStored(int16_t msp)
{
    const int deg = msp / 100;
    const int frac = msp % 100; // same sign as msp
    const int min = (frac * 60 + (frac >= 0 ? 50 : -50)) / 100;
    return (int16_t)(deg * 100 + min);
}
