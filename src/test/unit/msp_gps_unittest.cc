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

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

extern "C" {
#include "platform.h"
#include "common/streambuf.h"
#include "io/gps.h"
#include "interface/msp_gps.h"
}

#include "gtest/gtest.h"

extern "C" {
uint8_t GPS_numCh;
gpsSolutionData_t gpsSol;
uint8_t GPS_svinfo_chn[GPS_SV_MAXSATS_M8N];
uint8_t GPS_svinfo_svid[GPS_SV_MAXSATS_M8N];
uint8_t GPS_svinfo_quality[GPS_SV_MAXSATS_M8N];
uint8_t GPS_svinfo_cno[GPS_SV_MAXSATS_M8N];
}

// Byte layouts follow Betaflight MSP_RAW_GPS (1.44 DOP slot) and MSP_GPS_CONFIG (1.43 extension), little endian.

static size_t writeRaw(uint8_t *buf, bool fix, const gpsSolutionData_t &sol)
{
    sbuf_t dst = {};
    sbufInit(&dst, buf, buf + 64);
    mspGpsWriteRaw(&dst, fix, &sol);
    return dst.ptr - buf;
}

TEST(MspGpsTest, RawGpsHasDopAsTheLastTwoBytes)
{
    gpsSolutionData_t sol;
    memset(&sol, 0, sizeof(sol));
    sol.numSat = 9;
    sol.llh.lat = 0x01020304;
    sol.llh.lon = (int32_t)0xFFFFFFFE;        // -2
    sol.llh.alt = 123456;                      // cm
    sol.groundSpeed = 0x0506;
    sol.groundCourse = 0x0708;
    sol.pdop = 0x01F4;                         // 500
    sol.hdop = 0x0111;                         // not sent: the slot holds the position DOP
    uint8_t b[64] = {};
    ASSERT_EQ(18u, writeRaw(b, true, sol));
    EXPECT_EQ(1, b[0]);
    EXPECT_EQ(9, b[1]);
    EXPECT_EQ(0x04, b[2]); EXPECT_EQ(0x03, b[3]); EXPECT_EQ(0x02, b[4]); EXPECT_EQ(0x01, b[5]);
    EXPECT_EQ(0xFE, b[6]); EXPECT_EQ(0xFF, b[7]); EXPECT_EQ(0xFF, b[8]); EXPECT_EQ(0xFF, b[9]);
    EXPECT_EQ((uint8_t)(1234u & 0xFFu), b[10]); EXPECT_EQ((uint8_t)(1234u >> 8), b[11]);   // metres
    EXPECT_EQ(0x06, b[12]); EXPECT_EQ(0x05, b[13]);
    EXPECT_EQ(0x08, b[14]); EXPECT_EQ(0x07, b[15]);
    EXPECT_EQ(0xF4, b[16]); EXPECT_EQ(0x01, b[17]);
}

TEST(MspGpsTest, RawGpsFixFlagFollowsTheArgument)
{
    gpsSolutionData_t sol;
    memset(&sol, 0, sizeof(sol));
    uint8_t b[64] = {};
    writeRaw(b, false, sol);
    EXPECT_EQ(0, b[0]);
}

TEST(MspGpsTest, RawGpsAltitudeIsClampedToTheU16Range)
{
    gpsSolutionData_t sol;
    memset(&sol, 0, sizeof(sol));
    uint8_t b[64] = {};
    sol.llh.alt = -500000;                     // below sea level
    writeRaw(b, true, sol);
    EXPECT_EQ(0, b[10]); EXPECT_EQ(0, b[11]);
    sol.llh.alt = 2000000000;
    writeRaw(b, true, sol);
    EXPECT_EQ(0xFF, b[10]); EXPECT_EQ(0xFF, b[11]);
}

TEST(MspGpsTest, ConfigIsSixBytesWithHomeOnceBeforeGalileo)
{
    gpsConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.provider = GPS_UBLOX;
    cfg.sbasMode = SBAS_EGNOS;
    cfg.autoConfig = GPS_AUTOCONFIG_ON;
    cfg.autoBaud = GPS_AUTOBAUD_ON;
    cfg.gps_set_home_point_once = 1;
    cfg.gps_ublox_use_galileo = 0;
    uint8_t b[16] = {};
    sbuf_t dst = {};
    sbufInit(&dst, b, b + sizeof(b));
    mspGpsWriteConfig(&dst, &cfg);
    ASSERT_EQ(6, dst.ptr - b);
    EXPECT_EQ(GPS_UBLOX, b[0]);
    EXPECT_EQ(SBAS_EGNOS, b[1]);
    EXPECT_EQ(GPS_AUTOCONFIG_ON, b[2]);
    EXPECT_EQ(GPS_AUTOBAUD_ON, b[3]);
    EXPECT_EQ(1, b[4]);   // set home point once
    EXPECT_EQ(0, b[5]);   // Galileo
}

TEST(MspGpsTest, SetConfigWithFourBytesLeavesTheLaterSettingsAlone)
{
    gpsConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.gps_set_home_point_once = 1;
    cfg.gps_ublox_use_galileo = 1;
    uint8_t in[4] = {GPS_UBLOX, SBAS_WAAS, GPS_AUTOCONFIG_OFF, GPS_AUTOBAUD_OFF};
    sbuf_t src = {};
    sbufInit(&src, in, in + sizeof(in));
    mspGpsReadConfig(&src, &cfg);
    EXPECT_EQ(GPS_UBLOX, cfg.provider);
    EXPECT_EQ(SBAS_WAAS, cfg.sbasMode);
    EXPECT_EQ(1, cfg.gps_set_home_point_once);
    EXPECT_EQ(1, cfg.gps_ublox_use_galileo);
}

TEST(MspGpsTest, DopForTrustPrefersThePositionDopAndFallsBackToTheGgaHdop)
{
    gpsSol.pdop = 250; gpsSol.hdop = 90;
    EXPECT_EQ(250, gpsDopForTrust());
    gpsSol.pdop = 0;                       // an NMEA receiver that sends no GSA sentence
    EXPECT_EQ(90, gpsDopForTrust());
    gpsSol.hdop = 0;
    EXPECT_EQ(0, gpsDopForTrust());
}

TEST(MspGpsTest, SetConfigShorterThanFourBytesChangesNothing)
{
    gpsConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.provider = GPS_UBLOX;
    cfg.sbasMode = SBAS_WAAS;
    cfg.autoConfig = GPS_AUTOCONFIG_ON;
    cfg.autoBaud = GPS_AUTOBAUD_ON;
    for (size_t length = 0; length < 4; length++) {
        uint8_t in[4] = {GPS_NMEA, SBAS_AUTO, GPS_AUTOCONFIG_OFF, GPS_AUTOBAUD_OFF};
        sbuf_t src = {};
        sbufInit(&src, in, in + length);
        EXPECT_FALSE(mspGpsReadConfig(&src, &cfg));
        EXPECT_EQ(GPS_UBLOX, cfg.provider);
        EXPECT_EQ(SBAS_WAAS, cfg.sbasMode);
        EXPECT_EQ(GPS_AUTOCONFIG_ON, cfg.autoConfig);
        EXPECT_EQ(GPS_AUTOBAUD_ON, cfg.autoBaud);
    }
}

TEST(MspGpsTest, SetConfigOfFourBytesOrMoreReportsSuccess)
{
    gpsConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    uint8_t in[4] = {GPS_UBLOX, SBAS_WAAS, GPS_AUTOCONFIG_OFF, GPS_AUTOBAUD_OFF};
    sbuf_t src = {};
    sbufInit(&src, in, in + sizeof(in));
    EXPECT_TRUE(mspGpsReadConfig(&src, &cfg));
}

TEST(MspGpsTest, SetConfigWithOneExtensionByteIgnoresIt)
{
    gpsConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.gps_set_home_point_once = 1;
    cfg.gps_ublox_use_galileo = 1;
    uint8_t in[5] = {GPS_NMEA, SBAS_AUTO, GPS_AUTOCONFIG_ON, GPS_AUTOBAUD_OFF, 0};   // the pair is incomplete
    sbuf_t src = {};
    sbufInit(&src, in, in + sizeof(in));
    mspGpsReadConfig(&src, &cfg);
    EXPECT_EQ(1, cfg.gps_set_home_point_once);
    EXPECT_EQ(1, cfg.gps_ublox_use_galileo);
}

TEST(MspGpsTest, SetConfigWithSixBytesSetsBothAndNormalisesToOne)
{
    gpsConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    uint8_t in[6] = {GPS_UBLOX, SBAS_AUTO, GPS_AUTOCONFIG_ON, GPS_AUTOBAUD_OFF, 7, 0x80};
    sbuf_t src = {};
    sbufInit(&src, in, in + sizeof(in));
    mspGpsReadConfig(&src, &cfg);
    EXPECT_EQ(1, cfg.gps_set_home_point_once);
    EXPECT_EQ(1, cfg.gps_ublox_use_galileo);
}

TEST(MspGpsTest, ConfigRoundTrip)
{
    gpsConfig_t a;
    memset(&a, 0, sizeof(a));
    a.provider = GPS_UBLOX; a.sbasMode = SBAS_MSAS; a.autoConfig = GPS_AUTOCONFIG_ON;
    a.autoBaud = GPS_AUTOBAUD_ON; a.gps_set_home_point_once = 1; a.gps_ublox_use_galileo = 1;
    uint8_t b[16] = {};
    sbuf_t dst = {};
    sbufInit(&dst, b, b + sizeof(b));
    mspGpsWriteConfig(&dst, &a);
    sbuf_t src = {};
    sbufInit(&src, b, dst.ptr);
    gpsConfig_t c;
    memset(&c, 0, sizeof(c));
    mspGpsReadConfig(&src, &c);
    EXPECT_EQ(a.provider, c.provider);
    EXPECT_EQ(a.sbasMode, c.sbasMode);
    EXPECT_EQ(a.autoConfig, c.autoConfig);
    EXPECT_EQ(a.autoBaud, c.autoBaud);
    EXPECT_EQ(a.gps_set_home_point_once, c.gps_set_home_point_once);
    EXPECT_EQ(a.gps_ublox_use_galileo, c.gps_ublox_use_galileo);
}

// The satellite count and the four arrays are globals; each test of the satellite reply starts from cleared state.
class MspGpsSvInfoTest : public ::testing::Test {
protected:
    void SetUp() override {
        GPS_numCh = 0;
        memset(GPS_svinfo_chn, 0, sizeof(GPS_svinfo_chn));
        memset(GPS_svinfo_svid, 0, sizeof(GPS_svinfo_svid));
        memset(GPS_svinfo_quality, 0, sizeof(GPS_svinfo_quality));
        memset(GPS_svinfo_cno, 0, sizeof(GPS_svinfo_cno));
    }
};

// MSP_GPSSVINFO keeps its layout: one count byte, then four bytes per entry. NAV-SAT reports 32 entries (129 bytes, below the 256 byte reply buffer).
TEST_F(MspGpsSvInfoTest, SvInfoReplyLengthFollowsTheEntryCount)
{
    uint8_t b[160] = {};
    sbuf_t dst = {};
    GPS_numCh = 0;
    sbufInit(&dst, b, b + sizeof(b));
    mspGpsWriteSvInfo(&dst);
    EXPECT_EQ(1, dst.ptr - b);
    EXPECT_EQ(0, b[0]);
    GPS_numCh = GPS_SV_MAXSATS_LEGACY;
    sbufInit(&dst, b, b + sizeof(b));
    mspGpsWriteSvInfo(&dst);
    EXPECT_EQ(1 + 4 * 16, dst.ptr - b);
    GPS_numCh = GPS_SV_MAXSATS_M8N;
    GPS_svinfo_chn[31] = 255;
    GPS_svinfo_svid[31] = 0;
    GPS_svinfo_quality[31] = 3;
    GPS_svinfo_cno[31] = 44;
    sbufInit(&dst, b, b + sizeof(b));
    mspGpsWriteSvInfo(&dst);
    ASSERT_EQ(129, dst.ptr - b);
    EXPECT_EQ(32, b[0]);
    EXPECT_EQ(255, b[1 + 4 * 31]);
    EXPECT_EQ(3, b[1 + 4 * 31 + 2]);
    EXPECT_EQ(44, b[1 + 4 * 31 + 3]);
}

// A count above the array size (a bug elsewhere) must not read past the arrays.
TEST_F(MspGpsSvInfoTest, SvInfoCountIsBoundedByTheArraySize)
{
    uint8_t b[300] = {};
    sbuf_t dst = {};
    GPS_numCh = 200;
    sbufInit(&dst, b, b + sizeof(b));
    mspGpsWriteSvInfo(&dst);
    EXPECT_EQ(129, dst.ptr - b);
    EXPECT_EQ(32, b[0]);
}
