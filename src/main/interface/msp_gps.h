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
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "common/maths.h"
#include "common/streambuf.h"
#include "io/gps.h"

#ifdef USE_GPS

// MSP_RAW_GPS: fix, satellites, latitude, longitude, altitude (m), speed, course, then (API 1.55.1, Betaflight 1.44 slot) DOP.
// The DOP value is gpsSol.pdop, as Betaflight sends it: the receiver pDOP (*100) on u-blox, the GSA PDOP (*100) on NMEA.
static inline void mspGpsWriteRaw(sbuf_t *dst, bool fix, const gpsSolutionData_t *sol)
{
    sbufWriteU8(dst, fix);
    sbufWriteU8(dst, sol->numSat);
    sbufWriteU32(dst, sol->llh.lat);
    sbufWriteU32(dst, sol->llh.lon);
    // alt changed from 1m to 0.01m per lsb since MSP API 1.39 by RTH. To maintain backwards compatibility compensate to 1m per lsb in MSP again.
    sbufWriteU16(dst, (uint16_t)constrain(sol->llh.alt / 100, 0, UINT16_MAX));
    sbufWriteU16(dst, sol->groundSpeed);
    sbufWriteU16(dst, sol->groundCourse);
    sbufWriteU16(dst, sol->pdop);
}

// MSP_GPSSVINFO: entry count, then chn, svid, quality, cno per entry. More than GPS_SV_MAXSATS_LEGACY entries means u-blox NAV-SAT
// (the Betaflight rule): chn is the gnssId and unused entries have chn 255. The layout and the API version are unchanged.
static inline void mspGpsWriteSvInfo(sbuf_t *dst)
{
    const uint8_t count = MIN(GPS_numCh, GPS_SV_MAXSATS_M8N);
    sbufWriteU8(dst, count);
    for (int i = 0; i < count; i++) {
        sbufWriteU8(dst, GPS_svinfo_chn[i]);
        sbufWriteU8(dst, GPS_svinfo_svid[i]);
        sbufWriteU8(dst, GPS_svinfo_quality[i]);
        sbufWriteU8(dst, GPS_svinfo_cno[i]);
    }
}

// MSP_GPS_CONFIG: provider, SBAS mode, auto config, auto baud, then (API 1.55.1, Betaflight 1.43 layout)
// set-home-point-once and u-blox Galileo.
static inline void mspGpsWriteConfig(sbuf_t *dst, const gpsConfig_t *config)
{
    sbufWriteU8(dst, config->provider);
    sbufWriteU8(dst, config->sbasMode);
    sbufWriteU8(dst, config->autoConfig);
    sbufWriteU8(dst, config->autoBaud);
    sbufWriteU8(dst, config->gps_set_home_point_once);
    sbufWriteU8(dst, config->gps_ublox_use_galileo);
}

// MSP_SET_GPS_CONFIG: a client that sends only the first four bytes leaves the two later settings as they are.
// A request shorter than four bytes changes nothing and returns false (the caller answers with an MSP error).
static inline bool mspGpsReadConfig(sbuf_t *src, gpsConfig_t *config)
{
    if (sbufBytesRemaining(src) < 4) {
        return false;
    }
    config->provider = (gpsProvider_e)sbufReadU8(src);
    config->sbasMode = (sbasMode_e)sbufReadU8(src);
    config->autoConfig = (gpsAutoConfig_e)sbufReadU8(src);
    config->autoBaud = (gpsAutoBaud_e)sbufReadU8(src);
    if (sbufBytesRemaining(src) >= 2) {
        config->gps_set_home_point_once = !!sbufReadU8(src);
        config->gps_ublox_use_galileo = !!sbufReadU8(src);
    }
    return true;
}

#endif // USE_GPS
