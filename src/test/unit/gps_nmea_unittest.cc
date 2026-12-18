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
#include <stdio.h>
#include <string>

extern "C" {
#include "platform.h"

#include "common/gps_conversion.h"
#include "common/time.h"
#include "fc/runtime_config.h"
#include "flight/gps_rescue.h"
#include "io/gps.h"

void testGpsNmeaReset(void);
void testGpsNmeaSetMillis(uint32_t ms);
unsigned testGpsNmeaFeed(const char *text);
unsigned testGpsNmeaFeedBytes(const char *data, size_t length);
uint32_t testGpsNmeaPacketCount(void);
bool testGpsNmeaFix(void);
bool testGpsNmeaRtc(dateTime_t *dt);

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// NMEA 0183: the checksum is the XOR of every character between '$' and '*'.
static std::string frame(const std::string &body)
{
    uint8_t x = 0;
    for (char c : body) {
        x ^= static_cast<uint8_t>(c);
    }
    char tail[8];
    snprintf(tail, sizeof(tail), "*%02X\r\n", x);
    return "$" + body + tail;
}

static const char *const GGA_FIELDS = ",123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";

class GpsNmeaTest : public ::testing::Test {
protected:
    void SetUp() override { testGpsNmeaReset(); }
};

// Reference frame from the NMEA 0183 description: 48 07.038 N, 11 31.000 E, 8 satellites.
TEST_F(GpsNmeaTest, GpTalkerGgaAccepted)
{
    EXPECT_EQ(1u, testGpsNmeaFeed(frame(std::string("GPGGA") + GGA_FIELDS).c_str()));
    EXPECT_TRUE(testGpsNmeaFix());
    EXPECT_EQ(8, gpsSol.numSat);
    EXPECT_EQ(481173000, gpsSol.llh.lat);   // 48 + 7.038/60 degrees, 1e7 scale
    EXPECT_EQ(115166666, gpsSol.llh.lon);   // 11 + 31.000/60 degrees, 1e7 scale
}

TEST_F(GpsNmeaTest, GnTalkerGgaAccepted)
{
    EXPECT_EQ(1u, testGpsNmeaFeed(frame(std::string("GNGGA") + GGA_FIELDS).c_str()));
    EXPECT_TRUE(testGpsNmeaFix());
    EXPECT_EQ(8, gpsSol.numSat);
    EXPECT_EQ(481173000, gpsSol.llh.lat);
    EXPECT_EQ(115166666, gpsSol.llh.lon);
}

TEST_F(GpsNmeaTest, GnTalkerRmcAccepted)
{
    // 22.4 knots = 1152 cm/s (1 knot = 51.4444 cm/s); course 84.4 degrees as 844.
    testGpsNmeaFeed(frame("GNRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W").c_str());
    EXPECT_EQ(1u, testGpsNmeaPacketCount());
    EXPECT_EQ(1152, gpsSol.groundSpeed);
    EXPECT_EQ(844, gpsSol.groundCourse);
}

// NMEA numeric fields may omit the fraction or end in a bare point: 22 and 22. both mean 22.0 knots.
TEST_F(GpsNmeaTest, RmcFieldWithoutFractionDigitsKeepsScale)
{
    for (const char *fields : {"22,84", "22.,84.", "22.0,84.0"}) {
        testGpsNmeaReset();
        testGpsNmeaFeed(frame(std::string("GNRMC,123519,A,4807.038,N,01131.000,E,") + fields + ",230394,003.1,W").c_str());
        EXPECT_EQ(1131, gpsSol.groundSpeed) << fields;
        EXPECT_EQ(840, gpsSol.groundCourse) << fields;
    }
}

// gpsSol.hdop is in hundredths. A GGA without fraction digits must not change the scale.
TEST_F(GpsNmeaTest, GgaHdopIsInHundredths)
{
    const struct { const char *hdop; uint16_t expected; } cases[] = {{"1", 100}, {"1.", 100}, {"1.0", 100}, {"1.2", 120}, {"1.23", 123}, {"0.9", 90}};
    for (const auto &c : cases) {
        testGpsNmeaReset();
        testGpsNmeaFeed(frame(std::string("GNGGA,123519,4807.038,N,01131.000,E,1,08,") + c.hdop + ",545.4,M,46.9,M,,").c_str());
        testGpsNmeaFeed(frame("GNRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W").c_str());
        EXPECT_EQ(c.expected, gpsSol.hdop) << c.hdop;
    }
}

TEST_F(GpsNmeaTest, OtherTalkerIdsAccepted)
{
    EXPECT_EQ(1u, testGpsNmeaFeed(frame(std::string("GLGGA") + GGA_FIELDS).c_str()));
    EXPECT_EQ(1u, testGpsNmeaFeed(frame(std::string("BDGGA") + GGA_FIELDS).c_str()));
}

TEST_F(GpsNmeaTest, UnknownSentenceTypeIgnored)
{
    testGpsNmeaFeed(frame("GNGLL,4916.45,N,12311.12,W,225444,A").c_str());
    EXPECT_EQ(1u, testGpsNmeaPacketCount());   // checksum valid, counted
    EXPECT_FALSE(testGpsNmeaFix());
    EXPECT_EQ(0, gpsSol.numSat);
}

TEST_F(GpsNmeaTest, BadChecksumRejected)
{
    std::string f = frame(std::string("GNGGA") + GGA_FIELDS);
    f.replace(f.find('*') + 1, 2, "00");   // the correct value is 59
    EXPECT_EQ(0u, testGpsNmeaFeed(f.c_str()));
    EXPECT_EQ(0u, testGpsNmeaPacketCount());
    EXPECT_EQ(0, gpsSol.numSat);
}

// A field of 15 or more characters must not corrupt the parser; the next frame still decodes.
TEST_F(GpsNmeaTest, OverlongFieldDoesNotCorruptParser)
{
    const char *longField = "12345678901234567890123456789012345678901234567890";
    testGpsNmeaFeed(frame(std::string("GPGGA,123519,4807.038,N,01131.000,E,1,08,") + longField + ",545.4,M,46.9,M,,").c_str());
    testGpsNmeaFeed(frame(std::string("GNGGA,123519,4807.038,N,01131.000,E,1,08,0.9,") + std::string(15, '9') + ",M,46.9,M,,").c_str());
    testGpsNmeaReset();
    EXPECT_EQ(1u, testGpsNmeaFeed(frame(std::string("GNGGA") + GGA_FIELDS).c_str()));
    EXPECT_EQ(8, gpsSol.numSat);
    EXPECT_EQ(481173000, gpsSol.llh.lat);
}

// A one-character sentence ID must not match a stale type left by the previous frame.
TEST_F(GpsNmeaTest, ShortSentenceIdIgnored)
{
    testGpsNmeaFeed(frame(std::string("GPGGA") + GGA_FIELDS).c_str());
    testGpsNmeaReset();
    testGpsNmeaFeed(frame(std::string("X") + GGA_FIELDS).c_str());
    EXPECT_FALSE(testGpsNmeaFix());
    EXPECT_EQ(0, gpsSol.numSat);
    EXPECT_EQ(0, gpsSol.llh.lat);
}

// NMEA 0183 RMC time is hhmmss.s...: the fraction has any digit count. 23 March 2026 is 230326.
static bool rmcTime(const char *time, dateTime_t *dt)
{
    testGpsNmeaReset();
    testGpsNmeaFeed(frame(std::string("GNRMC,") + time + ",A,4807.038,N,01131.000,E,022.4,084.4,230326,003.1,W").c_str());
    return testGpsNmeaRtc(dt);
}

// GSV: only the GP talker fills the satellite count and arrays.
TEST_F(GpsNmeaTest, GsvOnlyFromGpTalker)
{
    GPS_numCh = 0;
    GPS_svinfo_svid[0] = 0;
    testGpsNmeaFeed(frame("GLGSV,1,1,05,71,10,100,30").c_str());
    EXPECT_EQ(0, GPS_numCh);
    EXPECT_EQ(0, GPS_svinfo_svid[0]);
    testGpsNmeaFeed(frame("GPGSV,1,1,07,12,10,100,30").c_str());
    EXPECT_EQ(7, GPS_numCh);
    EXPECT_EQ(12, GPS_svinfo_svid[0]);
}

// MSP_GPSSVINFO reads GPS_numCh entries from the first GPS_SV_MAXSATS_LEGACY (16) entries of the arrays. A receiver can report more satellites in view.
TEST_F(GpsNmeaTest, GsvSatelliteCountCappedAtArraySize)
{
    GPS_numCh = 0;
    testGpsNmeaFeed(frame("GPGSV,3,1,32,12,10,100,30").c_str());
    EXPECT_EQ(16, GPS_numCh);
    testGpsNmeaFeed(frame("GPGSV,3,1,16,12,10,100,30").c_str());
    EXPECT_EQ(16, GPS_numCh);
    testGpsNmeaFeed(frame("GPGSV,3,1,15,12,10,100,30").c_str());
    EXPECT_EQ(15, GPS_numCh);
    testGpsNmeaFeed(frame("GPGSV,3,1,256,12,10,100,30").c_str());
    EXPECT_EQ(16, GPS_numCh);
}

// Proprietary sentences start with 'P' (PGRMC is a Garmin configuration sentence, not RMC); IDs need two capital letters.
TEST_F(GpsNmeaTest, ProprietaryAndMalformedIdsIgnored)
{
    testGpsNmeaFeed(frame("PGRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230326,003.1,W").c_str());
    testGpsNmeaFeed(frame(std::string("12GGA") + GGA_FIELDS).c_str());
    testGpsNmeaFeed(frame(std::string("gnGGA") + GGA_FIELDS).c_str());
    dateTime_t dt;
    EXPECT_FALSE(testGpsNmeaRtc(&dt));
    EXPECT_EQ(0, gpsSol.groundSpeed);
    EXPECT_EQ(0, gpsSol.numSat);
}

// A time field with more than six integer digits is not a time and must not set the clock (no wrap-around).
TEST_F(GpsNmeaTest, OverlongTimeFieldIgnored)
{
    dateTime_t dt;
    EXPECT_FALSE(rmcTime("4294968", &dt));
}

// A character other than a digit or the decimal point ends the field as not a time: no prefix is accepted.
TEST_F(GpsNmeaTest, TimeFieldWithTrailingNonDigitIgnored)
{
    dateTime_t dt;
    EXPECT_FALSE(rmcTime("123519abc", &dt));
    EXPECT_FALSE(rmcTime("123519.5x", &dt));
    EXPECT_FALSE(rmcTime("123519.12345x", &dt));
    EXPECT_TRUE(rmcTime("123519.12345", &dt));
}

// GSV message number 64 with a fourth satellite made the global satellite index wrap to zero (write before the array, found with ASan).
TEST_F(GpsNmeaTest, GsvMessageNumberOutOfRangeStaysInBounds)
{
    const char *sats = ",01,10,100,30,02,10,100,30,03,10,100,30,04,10,100,30";
    testGpsNmeaFeed(frame(std::string("GPGSV,65,64,16") + sats).c_str());
    testGpsNmeaFeed(frame(std::string("GPGSV,1,0,16") + sats).c_str());
    testGpsNmeaFeed(frame(std::string("GPGSV,65,255,16") + sats).c_str());
    // Every satellite of these messages is out of range: no array entry changes (reset cleared them).
    for (int i = 0; i < 16; i++) {
        EXPECT_EQ(0, GPS_svinfo_svid[i]);
        EXPECT_EQ(0, GPS_svinfo_chn[i]);
    }
}

// A GSV sentence that fails its checksum must not change the satellite arrays (values were stored field by field before).
TEST_F(GpsNmeaTest, GsvBadChecksumStoresNothing)
{
    std::string good = frame("GPGSV,1,1,04,01,10,100,30,02,10,100,31,03,10,100,32,04,10,100,33");
    testGpsNmeaFeed(good.c_str());
    EXPECT_EQ(33, GPS_svinfo_cno[3]);
    std::string bad = frame("GPGSV,1,1,06,11,10,100,40,12,10,100,41,13,10,100,42,14,10,100,43");
    bad[bad.size() - 4] = (bad[bad.size() - 4] == '0') ? '1' : '0'; // corrupt the checksum
    testGpsNmeaFeed(bad.c_str());
    EXPECT_EQ(4, GPS_numCh);
    EXPECT_EQ(1, GPS_svinfo_svid[0]);
    EXPECT_EQ(30, GPS_svinfo_cno[0]);
    EXPECT_EQ(33, GPS_svinfo_cno[3]);
}

// NMEA 4.10 and later add a signal ID after the satellites. It must not land in the next satellite slot.
TEST_F(GpsNmeaTest, GsvSignalIdIsNotASatellite)
{
    // Four satellites then signal ID 1: the ID sits where satellite 5 would start.
    testGpsNmeaFeed(frame("GPGSV,3,1,09,01,10,100,30,02,10,100,31,03,10,100,32,04,10,100,33,1").c_str());
    EXPECT_EQ(4, GPS_svinfo_svid[3]);
    EXPECT_EQ(0, GPS_svinfo_svid[4]);
    EXPECT_EQ(0, GPS_svinfo_chn[4]);
    // Two satellites then signal ID 1: the ID sits where satellite 3 would start.
    // 10 satellites in view: message 3 holds the 9th and 10th (slots 8 and 9).
    testGpsNmeaFeed(frame("GPGSV,3,3,10,21,10,100,20,22,10,100,21,1").c_str());
    EXPECT_EQ(21, GPS_svinfo_svid[8]);
    EXPECT_EQ(22, GPS_svinfo_svid[9]);
    EXPECT_EQ(21, GPS_svinfo_cno[9]);
    EXPECT_EQ(0, GPS_svinfo_svid[10]);
    EXPECT_EQ(10, GPS_numCh);
}

// u-blox sends two GSV sets per epoch: signal ID 1 (tracked, with strength) and signal ID 0 (in view, not tracked, empty strength).
// Both count messages from 1; the second set must not overwrite the tracked satellites or change the count.
TEST_F(GpsNmeaTest, GsvSignalIdZeroSetDoesNotOverwriteTrackedSatellites)
{
    testGpsNmeaFeed(frame("GPGSV,2,1,08,03,10,100,17,04,10,100,14,16,10,100,18,26,10,100,07,1").c_str());
    testGpsNmeaFeed(frame("GPGSV,2,2,08,28,10,100,17,29,10,100,11,31,10,100,20,32,10,100,33,1").c_str());
    EXPECT_EQ(8, GPS_numCh);
    EXPECT_EQ(3, GPS_svinfo_svid[0]);
    EXPECT_EQ(17, GPS_svinfo_cno[0]);
    EXPECT_EQ(32, GPS_svinfo_svid[7]);
    // untracked set: satellites 1 and 27, empty strength, signal ID 0
    testGpsNmeaFeed(frame("GPGSV,1,1,02,01,,,,27,,,,0").c_str());
    EXPECT_EQ(8, GPS_numCh);
    EXPECT_EQ(3, GPS_svinfo_svid[0]);
    EXPECT_EQ(17, GPS_svinfo_cno[0]);
    EXPECT_EQ(4, GPS_svinfo_svid[1]);
    EXPECT_EQ(14, GPS_svinfo_cno[1]);
    // the same layout with signal ID 1 is stored
    testGpsNmeaFeed(frame("GPGSV,1,1,02,01,10,100,22,27,10,100,23,1").c_str());
    EXPECT_EQ(2, GPS_numCh);
    EXPECT_EQ(1, GPS_svinfo_svid[0]);
    EXPECT_EQ(27, GPS_svinfo_svid[1]);
    // a sentence without a signal ID field (NMEA before 4.10) is stored
    testGpsNmeaFeed(frame("GPGSV,1,1,01,05,10,100,25").c_str());
    EXPECT_EQ(5, GPS_svinfo_svid[0]);
}

// A receiver that uses signal ID 0 for all signals (no non-zero set arrives) must still be stored.
TEST_F(GpsNmeaTest, GsvSignalIdZeroIsStoredWhenNoOtherSetArrives)
{
    testGpsNmeaSetMillis(100000);   // earlier tests may have seen a non-zero signal ID
    testGpsNmeaFeed(frame("GPGSV,1,1,02,01,10,100,30,02,10,100,31,0").c_str());
    EXPECT_EQ(2, GPS_numCh);
    EXPECT_EQ(1, GPS_svinfo_svid[0]);
    EXPECT_EQ(31, GPS_svinfo_cno[1]);
    // a non-zero set starts the skip; once it stops for more than 2 s the zero set is stored again
    testGpsNmeaFeed(frame("GPGSV,1,1,01,05,10,100,25,1").c_str());
    testGpsNmeaFeed(frame("GPGSV,1,1,01,09,10,100,,0").c_str());
    EXPECT_EQ(5, GPS_svinfo_svid[0]);
    testGpsNmeaSetMillis(103000);
    testGpsNmeaFeed(frame("GPGSV,1,1,01,09,10,100,,0").c_str());
    EXPECT_EQ(9, GPS_svinfo_svid[0]);
}

// A signal ID 0 sentence that carries a strength is tracked data: it is stored even right after a non-zero set.
TEST_F(GpsNmeaTest, GsvSignalIdZeroWithStrengthIsStored)
{
    testGpsNmeaSetMillis(200000);
    testGpsNmeaFeed(frame("GPGSV,1,1,01,05,10,100,25,1").c_str());
    testGpsNmeaSetMillis(200500);
    testGpsNmeaFeed(frame("GPGSV,1,1,01,11,45,100,40,0").c_str());
    EXPECT_EQ(11, GPS_svinfo_svid[0]);
    EXPECT_EQ(40, GPS_svinfo_cno[0]);
    // a signal ID 0 sentence with all strengths empty is still skipped in the same window
    testGpsNmeaFeed(frame("GPGSV,1,1,01,09,10,100,,0").c_str());
    EXPECT_EQ(11, GPS_svinfo_svid[0]);
}

// The skip state must not come back after the millis() difference wraps (about 24.9 days of uptime).
TEST_F(GpsNmeaTest, GsvSkipStateExpiresAcrossMillisWrap)
{
    testGpsNmeaSetMillis(300000);
    testGpsNmeaFeed(frame("GPGSV,1,1,01,05,10,100,25,1").c_str());
    testGpsNmeaSetMillis(303000);   // more than 2 s later: the empty signal ID 0 sentence is stored and the skip state is cleared
    testGpsNmeaFeed(frame("GPGSV,1,1,01,09,10,100,,0").c_str());
    EXPECT_EQ(9, GPS_svinfo_svid[0]);
    testGpsNmeaSetMillis(303000u + 0x80000000u);   // signed difference to the old timestamp is now negative
    testGpsNmeaFeed(frame("GPGSV,1,1,01,12,10,100,,0").c_str());
    EXPECT_EQ(12, GPS_svinfo_svid[0]);
}

// The skip state is still set when the time jumps by more than 24.9 days: an unsigned difference expires it.
TEST_F(GpsNmeaTest, GsvSkipStateExpiresAfterLongTimeJump)
{
    testGpsNmeaSetMillis(400000);
    testGpsNmeaFeed(frame("GPGSV,1,1,01,05,10,100,25,1").c_str());
    testGpsNmeaSetMillis(400000u + 0x80000000u);   // the flag was never cleared; a signed difference is negative here
    testGpsNmeaFeed(frame("GPGSV,1,1,01,13,10,100,,0").c_str());
    EXPECT_EQ(13, GPS_svinfo_svid[0]);
}

// A GSA sentence cut after '*' followed by "$00" and a line end must not pass the checksum with the old frame type:
// the staged PDOP stays unpublished.
TEST_F(GpsNmeaTest, InterruptedGsaDoesNotPublishItsValues)
{
    testGpsNmeaFeed("$GPGSA,A,3,04,05,,,,,,,,,,,9.9,1.3,2.1*$00\r");
    EXPECT_EQ(0, gpsSol.pdop);
}

// A sentence cut right after '*' must not read its last field as the checksum digits: "10" here equals the parity.
TEST_F(GpsNmeaTest, MissingChecksumDigitsAreRejected)
{
    testGpsNmeaFeed("$GPGSA,A,3,28,05,,,,,,,,,,,9.9,1.3,10*\r");
    EXPECT_EQ(0, gpsSol.pdop);
    testGpsNmeaFeed("$GPGSA,A,3,28,05,,,,,,,,,,,9.9,1.3,10*1\r");   // one digit
    EXPECT_EQ(0, gpsSol.pdop);
}

// A second star or a comma after the checksum star must not restart the digit count: "**10" ends with digits that
// equal the parity.
TEST_F(GpsNmeaTest, DelimiterAfterTheChecksumStarRejectsTheSentence)
{
    testGpsNmeaFeed("$GPGSA,A,3,28,05,,,,,,,,,,,9.9,1.3,10**10\r");
    EXPECT_EQ(0, gpsSol.pdop);
    testGpsNmeaFeed("$GPGSA,A,3,28,05,,,,,,,,,,,9.9,1.3,10*,10\r");
    EXPECT_EQ(0, gpsSol.pdop);
}

// A line ending before the star ends the sentence: a later "*10" line must not complete it (the body parity is 0x10).
TEST_F(GpsNmeaTest, LineEndBeforeTheChecksumStarRejectsTheSentence)
{
    testGpsNmeaFeed("$GPGSA,A,3,28,05,,,,,,,,,,,9.9,1.3,10\r*10\r");
    EXPECT_EQ(0, gpsSol.pdop);
    testGpsNmeaFeed("$GPGSA,A,3,28,05,,,,,,,,,,,9.9,1.3,10\n*10\n");
    EXPECT_EQ(0, gpsSol.pdop);
}

// A line end inside the identification field, or bytes with no leading "$", must not form a sentence.
TEST_F(GpsNmeaTest, LineEndInsideTheIdentificationAndSentencesWithoutDollarAreIgnored)
{
    testGpsNmeaFeed("$GPGSA\r,A,3,28,05,,,,,,,,,,,9.9,1.3,10*10\r");
    EXPECT_EQ(0, gpsSol.pdop);
    testGpsNmeaFeed(frame("GPGSA,A,3,28,05,,,,,,,,,,,2.5,1.3,2.1").substr(1).c_str());   // a valid sentence without its "$"
    EXPECT_EQ(0, gpsSol.pdop);
}

// The next complete sentence after an interrupted one is accepted.
TEST_F(GpsNmeaTest, SentenceAfterAnInterruptedOneIsAccepted)
{
    testGpsNmeaFeed("$GPGSA,A,3,04,05,,,,,,,,,,,9.9,1.3,2.1*");
    testGpsNmeaFeed(frame("GPGSA,A,3,04,05,,,,,,,,,,,2.5,1.3,2.1").c_str());
    EXPECT_EQ(250, gpsSol.pdop);
}

// An empty SNR field (satellite in view, not tracked) is stored as 0 for that satellite only.
TEST_F(GpsNmeaTest, GsvEmptySnrOnlyZeroesThatSatellite)
{
    testGpsNmeaFeed(frame("GPGSV,1,1,03,01,10,100,30,02,10,100,,03,10,100,32").c_str());
    EXPECT_EQ(30, GPS_svinfo_cno[0]);
    EXPECT_EQ(0, GPS_svinfo_cno[1]);
    EXPECT_EQ(2, GPS_svinfo_svid[1]);
    EXPECT_EQ(32, GPS_svinfo_cno[2]);
}

TEST_F(GpsNmeaTest, RmcTimeFractionDigits)
{
    const struct { const char *text; uint16_t millis; } cases[] = {
        {"123519", 0}, {"123519.", 0}, {"123519.0", 0}, {"123519.5", 500}, {"123519.05", 50},
        {"123519.50", 500}, {"123519.25", 250}, {"123519.500", 500}, {"123519.123", 123},
        {"123519.1234", 123}, {"123519.12345678", 123},
    };
    for (const auto &c : cases) {
        dateTime_t dt;
        ASSERT_TRUE(rmcTime(c.text, &dt)) << c.text;
        EXPECT_EQ(2026, dt.year) << c.text;
        EXPECT_EQ(3, dt.month) << c.text;
        EXPECT_EQ(23, dt.day) << c.text;
        EXPECT_EQ(12, dt.hours) << c.text;
        EXPECT_EQ(35, dt.minutes) << c.text;
        EXPECT_EQ(19, dt.seconds) << c.text;
        EXPECT_EQ(c.millis, dt.millis) << c.text;
    }
}

TEST_F(GpsNmeaTest, RmcTimeWithGpTalker)
{
    testGpsNmeaFeed(frame("GPRMC,235959.99,A,4807.038,N,01131.000,E,022.4,084.4,311299,003.1,W").c_str());
    dateTime_t dt;
    ASSERT_TRUE(testGpsNmeaRtc(&dt));
    EXPECT_EQ(23, dt.hours);
    EXPECT_EQ(59, dt.minutes);
    EXPECT_EQ(59, dt.seconds);
    EXPECT_EQ(990, dt.millis);
}

TEST_F(GpsNmeaTest, TruncatedSentenceIgnored)
{
    std::string f = frame("GNRMC,123519.5,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W");
    f.erase(f.find('*'));   // checksum never arrives
    EXPECT_EQ(0u, testGpsNmeaFeed(f.c_str()));
    EXPECT_EQ(0u, testGpsNmeaPacketCount());
    dateTime_t dt;
    EXPECT_FALSE(testGpsNmeaRtc(&dt));
}

TEST_F(GpsNmeaTest, RmcBadChecksumDoesNotSetClock)
{
    std::string f = frame("GNRMC,123519.5,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W");
    f.replace(f.find('*') + 1, 2, "00");
    testGpsNmeaFeed(f.c_str());
    dateTime_t dt;
    EXPECT_FALSE(testGpsNmeaRtc(&dt));
}

// A number field with its '.' near the end of the buffer must not write past it; an ASan build detects it, otherwise it corrupts the next parser state.
TEST_F(GpsNmeaTest, LateDecimalPointInFieldStaysInBounds)
{
    for (int dot = 10; dot <= 14; dot++) {
        std::string field(dot, '1');
        field += ".5";
        testGpsNmeaFeed(frame("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9," + field + ",M,46.9,M,,").c_str());
        testGpsNmeaFeed(frame("GPRMC,123519," + field + ",A,4807.038,N,01131.000,E," + field + ",084.4,230394,003.1,W").c_str());
    }
    testGpsNmeaReset();
    EXPECT_EQ(1u, testGpsNmeaFeed(frame(std::string("GNGGA") + GGA_FIELDS).c_str()));
}

// GSA: field 2 is the fix mode (1 none, 2 2D, 3 3D). GGA quality 1 alone also covers a 2D fix.
static std::string gsa(const char *talker, const char *mode)
{
    return frame(std::string(talker) + "GSA,A," + mode + ",04,05,,,,,,,,,,2.5,1.3,2.1");
}

static std::string gga(const char *talker)
{
    return frame(std::string(talker) + "GGA" + GGA_FIELDS);
}

// GSA data that stops arriving while GGA sentences continue: the PDOP expires with the GSA fix mode (2 s).
TEST_F(GpsNmeaTest, GsaPdopExpiresWhenGsaStops)
{
    testGpsNmeaSetMillis(10000);
    testGpsNmeaFeed(frame("GPGSA,A,3,04,05,,,,,,,,,,,2.5,1.3,2.1").c_str());
    ASSERT_EQ(250, gpsSol.pdop);
    testGpsNmeaSetMillis(11000);
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_EQ(250, gpsSol.pdop);   // inside the 2 s window
    testGpsNmeaSetMillis(13500);
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_EQ(0, gpsSol.pdop);
}

// MSP_RAW_GPS sends the position DOP: on NMEA it is the PDOP of the GSA sentence (field 15), in hundredths.
TEST_F(GpsNmeaTest, GsaPdopIsStoredInHundredths)
{
    // twelve satellite slots (fields 3 to 14), then 2.5 (PDOP, field 15), 1.3 (HDOP), 2.1 (VDOP)
    testGpsNmeaFeed(frame("GPGSA,A,3,04,05,,,,,,,,,,,2.5,1.3,2.1").c_str());
    EXPECT_EQ(250, gpsSol.pdop);
    testGpsNmeaFeed(frame("GPGSA,A,3,04,05,,,,,,,,,,,1.5,1.0,1.1").c_str());
    EXPECT_EQ(150, gpsSol.pdop);
}

// A GSA sentence without the PDOP field must not keep the value of the sentence before it.
TEST_F(GpsNmeaTest, GsaWithoutPdopClearsTheValue)
{
    testGpsNmeaFeed(frame("GPGSA,A,3,04,05,,,,,,,,,,,2.5,1.3,2.1").c_str());
    ASSERT_EQ(250, gpsSol.pdop);
    testGpsNmeaFeed(frame("GPGSA,A,3,04,05").c_str());
    EXPECT_EQ(0, gpsSol.pdop);
    testGpsNmeaFeed(frame("GPGSA,A,3,04,05,,,,,,,,,,,2.5,1.3,2.1").c_str());
    ASSERT_EQ(250, gpsSol.pdop);
    testGpsNmeaFeed(frame("GPGSA,A").c_str());   // never reaches field 2
    EXPECT_EQ(0, gpsSol.pdop);
}

TEST_F(GpsNmeaTest, GgaQualityWithGsa2dIsNoFix)
{
    testGpsNmeaFeed(gsa("GP", "2").c_str());
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_FALSE(testGpsNmeaFix());
    EXPECT_EQ(0, gpsSol.numSat);
}

TEST_F(GpsNmeaTest, GgaQualityWithGsa3dIsFix)
{
    testGpsNmeaFeed(gsa("GP", "3").c_str());
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_TRUE(testGpsNmeaFix());
    EXPECT_EQ(8, gpsSol.numSat);
}

TEST_F(GpsNmeaTest, FixFollowsTheLatestGsaMode)
{
    testGpsNmeaFeed(gsa("GN", "3").c_str());
    testGpsNmeaFeed(gga("GN").c_str());
    EXPECT_TRUE(testGpsNmeaFix());
    testGpsNmeaFeed(gsa("GN", "2").c_str());
    testGpsNmeaFeed(gga("GN").c_str());
    EXPECT_FALSE(testGpsNmeaFix());
    testGpsNmeaFeed(gsa("GN", "1").c_str());
    testGpsNmeaFeed(gga("GN").c_str());
    EXPECT_FALSE(testGpsNmeaFix());
}

// GGA quality is a number: text that is not a digit string is not a fix.
static std::string ggaQuality(const char *quality)
{
    std::string fields = GGA_FIELDS;
    fields.replace(fields.find(",1,08,"), 6, std::string(",") + quality + ",08,");
    return frame(std::string("GPGGA") + fields);
}

TEST_F(GpsNmeaTest, GgaQualityTextIsNotAFix)
{
    for (const char *quality : {"X", "A", "", "0", "00", "0X1", "1X", "-1", "10"}) {
        testGpsNmeaReset();
        testGpsNmeaFeed(ggaQuality(quality).c_str());
        EXPECT_FALSE(testGpsNmeaFix()) << "quality '" << quality << "'";
    }
    for (const char *quality : {"1", "2", "4", "8"}) {
        testGpsNmeaReset();
        testGpsNmeaFeed(ggaQuality(quality).c_str());
        EXPECT_TRUE(testGpsNmeaFix()) << "quality '" << quality << "'";
    }
}

// A NUL byte inside the quality field makes it longer than one character.
TEST_F(GpsNmeaTest, GgaQualityWithEmbeddedNulIsNotAFix)
{
    std::string fields = GGA_FIELDS;
    fields.replace(fields.find(",1,08,"), 6, std::string(",1\0X,08,", 8));
    const std::string sentence = frame(std::string("GPGGA") + fields);
    testGpsNmeaFeedBytes(sentence.data(), sentence.size());
    EXPECT_FALSE(testGpsNmeaFix());
}

TEST_F(GpsNmeaTest, ReceiverWithoutGsaUsesGgaQuality)
{
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_TRUE(testGpsNmeaFix());
}

// A 2D mode older than the timeout no longer vetoes the GGA quality.
TEST_F(GpsNmeaTest, StaleGsaModeIsIgnored)
{
    testGpsNmeaSetMillis(1000);
    testGpsNmeaFeed(gsa("GP", "2").c_str());
    testGpsNmeaSetMillis(3000);
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_FALSE(testGpsNmeaFix());      // exactly the timeout: still valid
    testGpsNmeaSetMillis(3001);
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_TRUE(testGpsNmeaFix());
}

TEST_F(GpsNmeaTest, GgaQualityZeroIsNoFixWithGsa3d)
{
    testGpsNmeaFeed(gsa("GP", "3").c_str());
    testGpsNmeaFeed(frame("GPGGA,123519,4807.038,N,01131.000,E,0,00,,,M,,M,,").c_str());
    EXPECT_FALSE(testGpsNmeaFix());
}

TEST_F(GpsNmeaTest, GsaOutOfRangeModeIsUnknown)
{
    testGpsNmeaFeed(gsa("GP", "9").c_str());
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_TRUE(testGpsNmeaFix());
    testGpsNmeaFeed(gsa("GP", "").c_str());
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_TRUE(testGpsNmeaFix());
}

// A mode field that is not exactly one digit 1 to 3 does not veto the fix.
TEST_F(GpsNmeaTest, GsaModeWithExtraCharactersIsUnknown)
{
    for (const char *mode : {"X2", "2X", "23", "2.0", "02"}) {
        testGpsNmeaFeed(gsa("GP", mode).c_str());
        testGpsNmeaFeed(gga("GP").c_str());
        EXPECT_TRUE(testGpsNmeaFix()) << mode;
        testGpsNmeaReset();
    }
}

// The fix state changes only when the sentence checksum passes.
TEST_F(GpsNmeaTest, BadChecksumLeavesFixStateUnchanged)
{
    std::string bad = gga("GP");
    bad[bad.size() - 4] = (bad[bad.size() - 4] == '0') ? '1' : '0';
    testGpsNmeaFeed(bad.c_str());
    EXPECT_FALSE(testGpsNmeaFix());
    testGpsNmeaFeed(gga("GP").c_str());
    ASSERT_TRUE(testGpsNmeaFix());
    std::string noFix = frame("GPGGA,123519,4807.038,N,01131.000,E,0,00,,,M,,M,,");
    noFix[noFix.size() - 4] = (noFix[noFix.size() - 4] == '0') ? '1' : '0';
    testGpsNmeaFeed(noFix.c_str());
    EXPECT_TRUE(testGpsNmeaFix());
}

TEST_F(GpsNmeaTest, GsaWithBadChecksumIsIgnored)
{
    std::string bad = gsa("GP", "2");
    bad[bad.size() - 4] = (bad[bad.size() - 4] == '0') ? '1' : '0';
    testGpsNmeaFeed(bad.c_str());
    testGpsNmeaFeed(gga("GP").c_str());
    EXPECT_TRUE(testGpsNmeaFix());
}

// A GGA that ends before the fix field must not reuse the previous sentence's quality.
TEST_F(GpsNmeaTest, TruncatedGgaDoesNotKeepEarlierQuality)
{
    testGpsNmeaFeed(gga("GP").c_str());
    ASSERT_TRUE(testGpsNmeaFix());
    testGpsNmeaFeed(frame("GPGGA,123519,4807.038,N,01131.000,E").c_str());
    EXPECT_FALSE(testGpsNmeaFix());
}

// A GGA cut inside a field, then a complete GGA that ends before the satellite, HDOP and altitude fields: the second
// sentence must not publish what the cut one staged.
TEST_F(GpsNmeaTest, ShortGgaAfterCutGgaDoesNotPublishStagedFields)
{
    testGpsNmeaFeed("$GNGGA,123519,4807.038,N,01131.000,E,1,08,1.2,545.4,");   // altitude field complete; no checksum, no line end
    testGpsNmeaFeed(frame("GNGGA,123519,4807.038,N,01131.000,E,1").c_str());
    ASSERT_TRUE(testGpsNmeaFix());
    EXPECT_EQ(0, gpsSol.numSat);
    EXPECT_EQ(0, gpsSol.hdop);
    EXPECT_EQ(0, gpsSol.llh.alt);
}

// Entries beyond the satellite count of the latest GSV are stale: the OLED dashboard reads the arrays directly.
TEST_F(GpsNmeaTest, GsvClearsEntriesBeyondTheSatelliteCount)
{
    GPS_svinfo_chn[10] = 11;
    GPS_svinfo_svid[10] = 9;
    GPS_svinfo_cno[10] = 40;
    GPS_svinfo_cno[6] = 5;
    testGpsNmeaFeed(frame("GPGSV,1,1,07,12,10,100,30").c_str());
    EXPECT_EQ(7, GPS_numCh);
    EXPECT_EQ(0, GPS_svinfo_chn[10]);
    EXPECT_EQ(0, GPS_svinfo_svid[10]);
    EXPECT_EQ(0, GPS_svinfo_cno[10]);
    EXPECT_EQ(5, GPS_svinfo_cno[6]);   // inside the count: left for the sentences that fill it
}

// A three-sentence GSV cycle with 10 satellites in view: every slot of the cycle stays filled, the slots after it are cleared.
TEST_F(GpsNmeaTest, GsvCycleKeepsEverySlotInsideTheCount)
{
    GPS_svinfo_svid[12] = 99;   // stale entry beyond the count
    testGpsNmeaFeed(frame("GPGSV,3,1,10,01,10,100,30,02,10,100,31,03,10,100,32,04,10,100,33").c_str());
    testGpsNmeaFeed(frame("GPGSV,3,2,10,05,10,100,34,06,10,100,35,07,10,100,36,08,10,100,37").c_str());
    testGpsNmeaFeed(frame("GPGSV,3,3,10,09,10,100,38,10,10,100,39").c_str());
    EXPECT_EQ(10, GPS_numCh);
    for (int slot = 0; slot < 10; slot++) {
        EXPECT_EQ(slot + 1, GPS_svinfo_svid[slot]) << slot;
        EXPECT_EQ(30 + slot, GPS_svinfo_cno[slot]) << slot;
    }
    EXPECT_EQ(0, GPS_svinfo_svid[12]);
}

// A GGA that ends before the altitude field leaves the altitude as it was: it does not publish 0 as a measurement.
TEST_F(GpsNmeaTest, GgaWithoutAltitudeKeepsThePreviousAltitude)
{
    testGpsNmeaFeed(frame("GNGGA,123519,4807.038,N,01131.000,E,1,08,1.2,545.4,M,46.9,M,,").c_str());
    const int32_t altitude = gpsSol.llh.alt;
    ASSERT_NE(0, altitude);
    testGpsNmeaFeed(frame("GNGGA,123519,4807.038,N,01131.000,E,1,09,1.3").c_str());
    EXPECT_EQ(9, gpsSol.numSat);
    EXPECT_EQ(130, gpsSol.hdop);
    EXPECT_EQ(altitude, gpsSol.llh.alt);
}

TEST_F(GpsNmeaTest, ClearProviderDataClearsTheDopValuesAndTheSatelliteTable)
{
    gpsSol.hdop = 90;
    gpsSol.pdop = 120;
    GPS_numCh = 12;
    GPS_svinfo_svid[3] = 7;
    GPS_svinfo_cno[11] = 30;
    gpsClearProviderData();
    EXPECT_EQ(0, gpsSol.hdop);
    EXPECT_EQ(0, gpsSol.pdop);
    EXPECT_EQ(0, GPS_numCh);
    EXPECT_EQ(0, GPS_svinfo_svid[3]);
    EXPECT_EQ(0, GPS_svinfo_cno[11]);
}

// Settings of the 0 to 50 CLI range: 0 disables the minimum, then the below-floor, default and maximum values.
static const uint8_t minSatsSettings[] = {0, GPS_MIN_SAT_COUNT, 5, 8, 50};
enum { TEST_MIN_SATS = 6, TEST_BELOW_MIN_SATS = TEST_MIN_SATS - 1 };

// Arming, home point, LED and arming beep read this count.
TEST_F(GpsNmeaTest, MinSatsFollowsTheRescueSetting)
{
    for (uint8_t value : minSatsSettings) {
        gpsRescueConfigMutable()->minSats = value;
        EXPECT_EQ(value, gnssGetMinSats());
    }
}

TEST_F(GpsNmeaTest, HomePointNeedsTheConfiguredSatelliteCount)
{
    gpsSol.llh.lat = 481173000;
    gpsSol.llh.lon = 115166666;
    ENABLE_STATE(GPS_FIX);
    gpsRescueConfigMutable()->minSats = TEST_MIN_SATS;
    gpsSol.numSat = TEST_BELOW_MIN_SATS;
    GPS_reset_home_position();
    EXPECT_FALSE(STATE(GPS_FIX_HOME));
    gpsSol.numSat = TEST_MIN_SATS;
    GPS_reset_home_position();
    EXPECT_TRUE(STATE(GPS_FIX_HOME));
}

// The home point is dropped between arms without a fix, unless the first one is kept (as the reference firmware does).
TEST_F(GpsNmeaTest, HomeIsDroppedWhileDisarmedWithoutAFix)
{
    gpsConfigMutable()->gps_set_home_point_once = false;
    ENABLE_STATE(GPS_FIX_HOME);
    DISABLE_STATE(GPS_FIX);
    gpsSol.numSat = 0;
    GPS_drop_home_while_disarmed();
    EXPECT_FALSE(STATE(GPS_FIX_HOME));
}

TEST_F(GpsNmeaTest, FirstHomeStaysWhileDisarmedWhenKept)
{
    gpsConfigMutable()->gps_set_home_point_once = true;
    ENABLE_STATE(GPS_FIX_HOME);
    GPS_drop_home_while_disarmed();
    EXPECT_TRUE(STATE(GPS_FIX_HOME));
}

// Land, disarm and rearm after a lost fix and a relock: the first home point is not replaced.
TEST_F(GpsNmeaTest, FirstHomeSurvivesRearmAndRelock)
{
    gpsConfigMutable()->gps_set_home_point_once = true;
    gpsRescueConfigMutable()->minSats = TEST_MIN_SATS;
    gpsSol.llh.lat = 481173000;
    gpsSol.llh.lon = 115166666;
    gpsSol.numSat = TEST_MIN_SATS;
    ENABLE_STATE(GPS_FIX);
    GPS_reset_home_position();
    EXPECT_TRUE(STATE(GPS_FIX_HOME));
    const int32_t firstLat = GPS_home[LAT];
    DISABLE_STATE(GPS_FIX);
    GPS_drop_home_while_disarmed();
    ENABLE_STATE(GPS_FIX);
    gpsSol.llh.lat = 481200000;
    GPS_reset_home_position();
    EXPECT_TRUE(STATE(GPS_FIX_HOME));
    EXPECT_EQ(firstLat, GPS_home[LAT]);
}

// The home point is set at arming and gyro calibration only; a new GPS frame in flight never sets it.
TEST_F(GpsNmeaTest, NewGpsDataDoesNotSetHomeWhileArmed)
{
    ENABLE_ARMING_FLAG(ARMED);
    DISABLE_STATE(GPS_FIX_HOME);
    ENABLE_STATE(GPS_FIX);
    gpsSol.numSat = 12;
    gpsSol.llh.lat = 481173000;
    gpsSol.llh.lon = 115166666;
    gpsRescueConfigMutable()->minSats = TEST_MIN_SATS;
    onGpsNewData();
    EXPECT_FALSE(STATE(GPS_FIX_HOME));
    DISABLE_ARMING_FLAG(ARMED);
}

// Two position frames handled in one millisecond make the navigation time step 0; the speed must not be computed from it.
// The arming requirement with a rescue configured, minimum 8
TEST_F(GpsNmeaTest, ArmingRequirementNeedsAFixAndTheMinimumCount)
{
    gpsRescueConfigMutable()->minSats = 8;
    DISABLE_ARMING_FLAG(WAS_EVER_ARMED);
    ENABLE_STATE(GPS_FIX);
    gpsSol.numSat = 7;
    EXPECT_FALSE(gpsRescueArmingAllowed(false));
    gpsSol.numSat = 8;
    EXPECT_TRUE(gpsRescueArmingAllowed(false));
    DISABLE_STATE(GPS_FIX);
    EXPECT_FALSE(gpsRescueArmingAllowed(false)); // a count with no fix does not count
}

TEST_F(GpsNmeaTest, ArmingRequirementBypasses)
{
    gpsRescueConfigMutable()->minSats = 8;
    DISABLE_STATE(GPS_FIX);
    gpsSol.numSat = 0;
    DISABLE_ARMING_FLAG(WAS_EVER_ARMED);
    EXPECT_TRUE(gpsRescueArmingAllowed(true));   // crash-flip switch
    EXPECT_FALSE(gpsRescueArmingAllowed(false));
    ENABLE_ARMING_FLAG(WAS_EVER_ARMED);
    EXPECT_TRUE(gpsRescueArmingAllowed(false));  // later arms
    DISABLE_ARMING_FLAG(WAS_EVER_ARMED);
    gpsRescueConfigMutable()->minSats = 0;
    EXPECT_TRUE(gpsRescueArmingAllowed(false));  // 0 disables the minimum
}

TEST_F(GpsNmeaTest, VelocityIsNotComputedWhenTwoFramesShareAMillisecond)
{
    ENABLE_STATE(GPS_FIX);
    gpsSol.numSat = GPS_MIN_SAT_COUNT + 1;
    gpsSol.llh.lat = 481173000;
    gpsSol.llh.lon = 115166666;
    testGpsNmeaSetMillis(1000);
    onGpsNewData();
    actual_speed[GPS_X] = 123;
    actual_speed[GPS_Y] = 456;
    gpsSol.llh.lat += 1000;
    gpsSol.llh.lon += 1000;
    onGpsNewData();
    EXPECT_EQ(123, actual_speed[GPS_X]);
    EXPECT_EQ(456, actual_speed[GPS_Y]);
    actual_speed[GPS_X] = 0;
    actual_speed[GPS_Y] = 0;
}

static_assert(GPS_MIN_SAT_COUNT == 4, "the GPS beeper and heading correction need more than four satellites");
