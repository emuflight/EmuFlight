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

#include "io/gps.c"

// Rescue setting storage: only the minimum satellite count is read, the rescue code is not linked.
gpsRescueConfig_t gpsRescueConfig_System = {0};

void rescueNewGpsData(void) {}

// Clock stub: the parser reads millis() to age the last GSA fix mode.
static uint32_t testMillis;

uint32_t millis(void)
{
    return testMillis;
}

void testGpsNmeaSetMillis(uint32_t ms)
{
    testMillis = ms;
}

void testGpsNmeaReset(void)
{
    // End any half-fed frame first: CR clears the checksum phase, '$' restarts the field state.
    // Doing this before the state reset keeps a frame it completes from leaving data behind.
    gpsNewFrameNMEA('\r');
    gpsNewFrameNMEA('$');
    DISABLE_STATE(GPS_FIX);
    DISABLE_STATE(GPS_FIX_HOME);
    memset(GPS_home, 0, sizeof(GPS_home));
    gpsRescueConfigMutable()->minSats = 0;
    gpsConfigMutable()->gps_set_home_point_once = false;
    nmeaFixMode = NMEA_FIX_MODE_UNKNOWN;
    nmeaFixModeTimeMs = 0;
    testMillis = 0;
    gpsSol.numSat = 0;
    gpsSol.llh.lat = 0;
    gpsSol.llh.lon = 0;
    gpsSol.llh.alt = 0;
    gpsSol.hdop = 0;
    gpsSol.pdop = 0;
    gpsSol.groundSpeed = 0;
    gpsSol.groundCourse = 0;
    GPS_packetCount = 0;
    GPS_numCh = 0;
    GPS_svInfoReceivedCount = 0;
    memset(GPS_svinfo_chn, 0, sizeof(GPS_svinfo_chn));
    memset(GPS_svinfo_svid, 0, sizeof(GPS_svinfo_svid));
    memset(GPS_svinfo_quality, 0, sizeof(GPS_svinfo_quality));
    memset(GPS_svinfo_cno, 0, sizeof(GPS_svinfo_cno));
    rtcClearForTest();
}

// Feed one NMEA text to the parser; return how many times it reported a complete GGA frame (the only type it reports).
unsigned testGpsNmeaFeed(const char *text)
{
    unsigned accepted = 0;
    while (*text) {
        if (gpsNewFrameNMEA(*text++)) {
            accepted++;
        }
    }
    return accepted;
}

unsigned testGpsNmeaFeedBytes(const char *data, size_t length)
{
    unsigned accepted = 0;
    for (size_t i = 0; i < length; i++) {
        if (gpsNewFrameNMEA(data[i])) {
            accepted++;
        }
    }
    return accepted;
}

uint32_t testGpsNmeaPacketCount(void)
{
    return GPS_packetCount;
}

bool testGpsNmeaFix(void)
{
    return STATE(GPS_FIX);
}

// RTC stub: keep the last time the parser stored, so tests read what it parsed.
static dateTime_t storedTime;
static bool storedValid;

void rtcClearForTest(void)
{
    storedValid = false;
}

bool rtcHasTime(void)
{
    return storedValid;
}

bool rtcSetDateTime(dateTime_t *dt)
{
    storedTime = *dt;
    storedValid = true;
    return true;
}

bool testGpsNmeaRtc(dateTime_t *dt)
{
    *dt = storedTime;
    return storedValid;
}
