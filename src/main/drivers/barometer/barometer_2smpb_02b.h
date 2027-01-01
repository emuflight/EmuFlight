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

// A sample outside these limits comes from a corrupt frame and stays invalid. The sensor measures 30 to 110 kPa and
// -40 to 85 C; the limits are wide, and both ends are exclusive.
#define B2SMPB_PRESSURE_MIN_PA      0.0f
#define B2SMPB_PRESSURE_MAX_PA      1.0e6f
#define B2SMPB_TEMPERATURE_MIN_C    (-100)
#define B2SMPB_TEMPERATURE_MAX_C    200

bool baro2SMPB02BDetect(baroDev_t *baro);
