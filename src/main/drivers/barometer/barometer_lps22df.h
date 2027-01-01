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

// 10 MHz max SPI frequency
#define LPS22DF_SPI_CLK_MAX_HZ              10000000

// the software reset must clear its bit within this time
#define LPS22DF_RESET_TIMEOUT_MAX_MS        10

// wait after power up before the first access
#define LPS22DF_STARTUP_DELAY_MS            20

// a one-shot measurement with averaging 16 takes about 3.3 ms; the wait keeps a margin
#define LPS22DF_CONVERSION_DELAY_US         10000   // read period; the output updates every 100 ms

bool lps22dfDetect(baroDev_t *baro);
