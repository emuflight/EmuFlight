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

// Compass declination over MSP. The stored value (compassConfig()->mag_declination) is degrees * 10.
// The MSP value is degrees * 100 (EmuConfigurator divides by 100). A value from the client rounds to the nearest 0.1 degree
// and is held to the CLI range.

static inline int16_t mspCompassDeclinationFromStored(int16_t stored)
{
    return (int16_t)(stored * 10);
}

static inline int16_t mspCompassDeclinationToStored(int16_t msp, int limit)
{
    int stored = (msp + (msp >= 0 ? 5 : -5)) / 10;
    if (stored > limit) {
        stored = limit;
    } else if (stored < -limit) {
        stored = -limit;
    }
    return (int16_t)stored;
}
