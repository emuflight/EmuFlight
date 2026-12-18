/*
 * This file is part of EmuFlight. It is derived from Betaflight.
 *
 * This is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * This software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <string.h>
#include <algorithm>
#include <vector>

extern "C" {
    #include "platform.h"
    #include "pg/pg.h"
    #include "io/gps.h"
    #include "io/serial.h"
    #include "fc/runtime_config.h"
    #include "io/dashboard.h"
    #include "drivers/serial.h"
    #include "common/time.h"

    extern bool gpsNewFrame(uint8_t c);
    extern void gpsInitUblox(void);
    extern void gpsInitNmea(void);
    extern bool testTxBusy;
    extern uint32_t testMillis;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Frames are built from the u-blox protocol spec (offsets and Fletcher-8 checksum), not from the parser.
static std::vector<uint8_t> ubxFrame(uint8_t cls, uint8_t id, const std::vector<uint8_t> &payload)
{
    std::vector<uint8_t> f = {0xB5, 0x62, cls, id, (uint8_t)(payload.size() & 0xFF), (uint8_t)(payload.size() >> 8)};
    f.insert(f.end(), payload.begin(), payload.end());
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < f.size(); i++) {
        a += f[i];
        b += a;
    }
    f.push_back(a);
    f.push_back(b);
    return f;
}

static std::vector<uint8_t> navPvtPayload(uint8_t numSV, uint16_t pDop)
{
    std::vector<uint8_t> p(92, 0);
    p[20] = 3;                // fixType: 3D
    p[21] = 0x01;             // flags: gnssFixOK
    p[23] = numSV;            // numSV, offset 23
    p[76] = pDop & 0xFF;      // pDOP, offset 76
    p[77] = pDop >> 8;
    return p;
}

static std::vector<uint8_t> navSolPayload(uint8_t numSV, uint16_t pDop)
{
    std::vector<uint8_t> p(52, 0);
    p[10] = 3;                // gpsFix: 3D
    p[11] = 0x01;             // flags: gpsFixOk
    p[44] = pDop & 0xFF;      // pDOP, offset 44
    p[45] = pDop >> 8;
    p[47] = numSV;            // numSV, offset 47
    return p;
}

// NAV-SAT per the u-blox spec: 8-byte header (iTOW, version, numSvs, reserved), then 12 bytes per satellite:
// gnssId, svId, cno, elev, azim (I2), prRes (I2), flags (U4, bits 0-2 = qualityInd).
static std::vector<uint8_t> navSatPayload(uint8_t numSvsField, uint8_t countInPayload, uint8_t firstSvId, uint8_t gnssId = 0)
{
    std::vector<uint8_t> p(8 + 12 * countInPayload, 0);
    p[4] = 1;                 // version
    p[5] = numSvsField;       // numSvs
    for (uint8_t i = 0; i < countInPayload; i++) {
        uint8_t *sv = &p[8 + 12 * i];
        sv[0] = gnssId;                   // gnssId (0 = GPS)
        sv[1] = firstSvId + i;            // svId
        sv[2] = 20 + i;                   // cno
        sv[8] = 0x0D;                     // flags low byte: qualityInd 5 (bits 0-2), svUsed (bit 3)
    }
    return p;
}

static void feed(const std::vector<uint8_t> &f)
{
    for (uint8_t c : f) {
        gpsNewFrame(c);
    }
}

static std::vector<uint8_t> monVerPayload(const char *hw, size_t extensions = 2)
{
    std::vector<uint8_t> p(40 + 30 * extensions, 0);
    strncpy((char *)&p[0], "EXT CORE 1.00", 30);
    strncpy((char *)&p[30], hw, 10);
    return p;
}

// Runs the configure state machine to its end so the parser sees the generation the message set was chosen for
// (hw = NULL: silent receiver, unknown generation). The frames written are discarded.
static void configureReceiver(const char *hw)
{
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_ON;
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    testMillis = 0;
    gpsData.state = 3;                        // GPS_CONFIGURE
    gpsData.state_position = 0;
    gpsData.messageState = GPS_MESSAGE_STATE_IDLE;
    gpsData.platformVersion = UBX_VERSION_UNDEF;
    for (int i = 0; i < 4000 && gpsData.state == 3; i++) {
        gpsInitUblox();
        testMillis += 300;
        if (hw && gpsData.messageState == GPS_MESSAGE_STATE_VERSION && gpsData.platformVersion == UBX_VERSION_UNDEF) {
            feed(ubxFrame(0x0A, 0x04, monVerPayload(hw)));
        }
    }
}

// UBX-CFG-VALSET for the SBAS mode: 4-byte header plus six one-byte keys of 5 bytes each plus the 12-byte scan mask item.
// Written out here, not read from gps.c, so a change of the builder shows in the tests.
static const size_t kSbasValsetPayloadLength = 4 + 6 * 5 + 12;

class GpsUbloxTest : public ::testing::Test {
protected:
    void SetUp() override {
        gpsConfigMutable()->provider = GPS_UBLOX;
        gpsConfigMutable()->sbasMode = SBAS_AUTO;   // the production default: no mode from an earlier test
        gpsInit();                       // forgets the generation of an earlier test
        configureReceiver(NULL);
        // NAV-STATUS without a fix resets the parser's static next_fix through the real path
        feed(ubxFrame(0x01, 0x03, std::vector<uint8_t>(16, 0)));
        memset(&gpsSol, 0, sizeof(gpsSol));
        GPS_numCh = 0;
        memset(GPS_svinfo_chn, 0, sizeof(GPS_svinfo_chn));
        memset(GPS_svinfo_svid, 0, sizeof(GPS_svinfo_svid));
        memset(GPS_svinfo_quality, 0, sizeof(GPS_svinfo_quality));
        memset(GPS_svinfo_cno, 0, sizeof(GPS_svinfo_cno));
        gpsData.errors = 0;
        GPS_packetCount = 0;
        GPS_svInfoReceivedCount = 0;
        memset(gpsPacketLog, 0, sizeof(gpsPacketLog));
        stateFlags = 0;
        armingFlags = 0;
        testMillis = 0;
        rtcClearForTest();   // the clock has no time
    }
};

TEST_F(GpsUbloxTest, NavPvtSetsSatelliteCountAndPositionDop)
{
    gpsSol.hdop = 99;         // u-blox carries the position DOP only: the horizontal DOP stays as it was
    feed(ubxFrame(0x01, 0x07, navPvtPayload(14, 123)));
    EXPECT_EQ(14, gpsSol.numSat);
    EXPECT_EQ(99, gpsSol.hdop);
    EXPECT_EQ(123, gpsSol.pdop);
}

TEST_F(GpsUbloxTest, NavPvtZeroSatellitesOverwritesPreviousCount)
{
    gpsSol.numSat = 9;
    feed(ubxFrame(0x01, 0x07, navPvtPayload(0, 0)));
    EXPECT_EQ(0, gpsSol.numSat);
}

TEST_F(GpsUbloxTest, NavPvtMaxSatelliteCountIsNotTruncated)
{
    feed(ubxFrame(0x01, 0x07, navPvtPayload(255, 0)));
    EXPECT_EQ(255, gpsSol.numSat);
}

TEST_F(GpsUbloxTest, NavPvtBadChecksumIsRejected)
{
    std::vector<uint8_t> f = ubxFrame(0x01, 0x07, navPvtPayload(14, 0));
    f.back() ^= 0xFF;
    gpsSol.numSat = 3;
    feed(f);
    EXPECT_EQ(3, gpsSol.numSat);
    // Parser must resync on the next good frame.
    feed(ubxFrame(0x01, 0x07, navPvtPayload(11, 0)));
    EXPECT_EQ(11, gpsSol.numSat);
}

TEST_F(GpsUbloxTest, NavPvtShortPayloadIsRejected)
{
    std::vector<uint8_t> p = navPvtPayload(14, 0);
    p.resize(24);             // numSV present but frame is shorter than the 92-byte spec length
    gpsSol.numSat = 3;
    feed(ubxFrame(0x01, 0x07, p));
    EXPECT_EQ(3, gpsSol.numSat);
}

TEST_F(GpsUbloxTest, NavPvt84ByteU7VariantIsAccepted)
{
    std::vector<uint8_t> p = navPvtPayload(9, 77);
    p.resize(84);             // u-blox 7 NAV-PVT length per its protocol spec
    feed(ubxFrame(0x01, 0x07, p));
    EXPECT_EQ(9, gpsSol.numSat);
    EXPECT_EQ(77, gpsSol.pdop);
}

TEST_F(GpsUbloxTest, NavPvtOneByteTooShortForPdopIsRejected)
{
    std::vector<uint8_t> p = navPvtPayload(9, 77);
    p.resize(77);             // pDOP occupies bytes 76-77 of the payload; 77 bytes cuts it
    gpsSol.numSat = 3;
    feed(ubxFrame(0x01, 0x07, p));
    EXPECT_EQ(3, gpsSol.numSat);
}

TEST_F(GpsUbloxTest, MessageId7InOtherClassIsIgnored)
{
    gpsSol.numSat = 3;
    gpsSol.hdop = 77;
    feed(ubxFrame(0x02, 0x07, navPvtPayload(14, 0)));   // class RXM, id 0x07
    EXPECT_EQ(3, gpsSol.numSat);
    EXPECT_EQ(77, gpsSol.hdop);
}

TEST_F(GpsUbloxTest, NavSolStillSetsSatelliteCount)
{
    gpsSol.hdop = 99;
    feed(ubxFrame(0x01, 0x06, navSolPayload(8, 150)));
    EXPECT_EQ(8, gpsSol.numSat);
    EXPECT_EQ(99, gpsSol.hdop);
    EXPECT_EQ(150, gpsSol.pdop);
}

TEST_F(GpsUbloxTest, NavSolOneByteShortIsRejected)
{
    std::vector<uint8_t> p = navSolPayload(8, 150);
    p.resize(51);             // the NAV-SOL payload is 52 bytes: a shorter frame would leave stale bytes in numSV and pDOP
    gpsSol.numSat = 3;
    gpsSol.pdop = 7;
    feed(ubxFrame(0x01, 0x06, p));
    EXPECT_EQ(3, gpsSol.numSat);
    EXPECT_EQ(7, gpsSol.pdop);
}

// Stubs
extern "C" {
    uint8_t stateFlags;
    uint8_t armingFlags;
    const uint32_t baudRates[] = {0, 9600, 19200, 38400, 57600, 115200, 230400, 250000, 400000};

    uint32_t testMillis = 0;
    uint32_t millis(void) { return testMillis; }
    uint32_t micros(void) { return 0; }
    bool feature(uint32_t) { return false; }
    bool sensors(uint32_t) { return false; }
    void sensorsSet(uint32_t) {}
    void sensorsClear(uint32_t) {}
    void dashboardUpdate(timeUs_t) {}
    void dashboardShowFixedPage(pageId_e) {}
    serialPortConfig_t *findSerialPortConfig(serialPortFunction_e) { return NULL; }
    serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) { return NULL; }
    void waitForSerialPortToFinishTransmitting(serialPort_t *) {}
    baudRate_e lookupBaudRateIndex(uint32_t) { return BAUD_AUTO; }
    void serialPassthrough(serialPort_t *, serialPort_t *, serialConsumer *, serialConsumer *) {}
    std::vector<uint8_t> *testTx = NULL;
    std::string testPrinted;   // text written with serialPrint
    void serialWrite(serialPort_t *, uint8_t c) { if (testTx) testTx->push_back(c); }
    uint32_t serialRxBytesWaiting(const serialPort_t *) { return 0; }
    uint8_t serialRead(serialPort_t *) { return 0; }
    void serialSetBaudRate(serialPort_t *, uint32_t) {}
    void serialSetMode(serialPort_t *, portMode_e) {}
    // time.c formats dates with tfp_sprintf; no test here formats one
    int tfp_sprintf(char *, const char *, ...) { return 0; }
    bool testTxBusy = false;
    bool isSerialTransmitBufferEmpty(const serialPort_t *) { return !testTxBusy; }
    void serialPrint(serialPort_t *, const char *text) { testPrinted += text; }
    uint32_t serialGetBaudRate(serialPort_t *) { return 0; }
}

TEST_F(GpsUbloxTest, NavSatFillsSignalTable)
{
    feed(ubxFrame(0x01, 0x35, navSatPayload(3, 3, 5, 6)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);   // more than 16 entries: chn is the gnssId
    for (int i = 0; i < 3; i++) {
        EXPECT_EQ(6, GPS_svinfo_chn[i]);   // gnssId 6 = GLONASS
        EXPECT_EQ(5 + i, GPS_svinfo_svid[i]);
        EXPECT_EQ(20 + i, GPS_svinfo_cno[i]);
        EXPECT_EQ(0x0D, GPS_svinfo_quality[i]);   // the low flags byte: qualityInd 5 and svUsed (bit 3), unmasked
    }
    for (int i = 3; i < GPS_SV_MAXSATS_M8N; i++) {   // unused entries: chn 255, the rest 0
        EXPECT_EQ(255, GPS_svinfo_chn[i]);
        EXPECT_EQ(0, GPS_svinfo_svid[i]);
        EXPECT_EQ(0, GPS_svinfo_quality[i]);
        EXPECT_EQ(0, GPS_svinfo_cno[i]);
    }
}

TEST_F(GpsUbloxTest, NavSatWithNoSatellitesPadsAllEntries)
{
    feed(ubxFrame(0x01, 0x35, navSatPayload(0, 0, 1)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    for (int i = 0; i < GPS_SV_MAXSATS_M8N; i++) {
        EXPECT_EQ(255, GPS_svinfo_chn[i]);
        EXPECT_EQ(0, GPS_svinfo_svid[i]);
    }
}

TEST_F(GpsUbloxTest, NavSatWithFiveSatellites)
{
    feed(ubxFrame(0x01, 0x35, navSatPayload(5, 5, 1, 2)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(2, GPS_svinfo_chn[4]);
    EXPECT_EQ(5, GPS_svinfo_svid[4]);
    EXPECT_EQ(255, GPS_svinfo_chn[5]);
}

TEST_F(GpsUbloxTest, NavSatWithExactly32SatellitesFillsTheTable)
{
    // 32 satellites = 392-byte payload, exactly the receive buffer
    feed(ubxFrame(0x01, 0x35, navSatPayload(32, 32, 1, 3)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(3, GPS_svinfo_chn[31]);
    EXPECT_EQ(32, GPS_svinfo_svid[31]);
    EXPECT_EQ(20 + 31, GPS_svinfo_cno[31]);
}

TEST_F(GpsUbloxTest, NavSatLongerThanReceiveBufferKeepsFirst32)
{
    // 40 satellites = 488-byte payload, above the 392-byte receive buffer
    feed(ubxFrame(0x01, 0x35, navSatPayload(40, 40, 1)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(1, GPS_svinfo_svid[0]);
    EXPECT_EQ(32, GPS_svinfo_svid[31]);
    EXPECT_EQ(51, GPS_svinfo_cno[31]);
}

TEST_F(GpsUbloxTest, NavSatCountFieldLargerThanPayloadIsClamped)
{
    // header claims 10 satellites, payload holds 2
    feed(ubxFrame(0x01, 0x35, navSatPayload(10, 2, 7)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(8, GPS_svinfo_svid[1]);
    EXPECT_EQ(255, GPS_svinfo_chn[2]);   // entries the payload does not carry are padding
}

TEST_F(GpsUbloxTest, NavSatBadChecksumOnLongFrameIsRejected)
{
    std::vector<uint8_t> f = ubxFrame(0x01, 0x35, navSatPayload(40, 40, 1));
    f.back() ^= 0xFF;
    GPS_numCh = 4;
    feed(f);
    EXPECT_EQ(4, GPS_numCh);
    // Parser must resync on the next good frame.
    feed(ubxFrame(0x01, 0x35, navSatPayload(2, 2, 9)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(9, GPS_svinfo_svid[0]);
}

TEST_F(GpsUbloxTest, NavSatShorterThanHeaderIsIgnored)
{
    GPS_numCh = 4;
    feed(ubxFrame(0x01, 0x35, std::vector<uint8_t>(5, 0)));
    EXPECT_EQ(4, GPS_numCh);
}

TEST_F(GpsUbloxTest, MessageId35InOtherClassIsIgnored)
{
    GPS_numCh = 4;
    feed(ubxFrame(0x02, 0x35, navSatPayload(3, 3, 5)));
    EXPECT_EQ(4, GPS_numCh);
}

TEST_F(GpsUbloxTest, OversizedNonSatMessageIsStillSkipped)
{
    // only NAV-SAT may exceed the buffer; a 400-byte NAV-PVT frame must not be parsed
    std::vector<uint8_t> p = navPvtPayload(14, 0);
    p.resize(400, 0);
    gpsSol.numSat = 3;
    feed(ubxFrame(0x01, 0x07, p));
    EXPECT_EQ(3, gpsSol.numSat);
}

TEST_F(GpsUbloxTest, NavSatShorterMessageClearsEntriesOfEarlierOne)
{
    feed(ubxFrame(0x01, 0x35, navSatPayload(16, 16, 1, 6)));   // full table, nonzero gnssId: a tail entry that is not cleared stays visibly nonzero
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(6, GPS_svinfo_chn[3]);
    EXPECT_EQ(6, GPS_svinfo_chn[15]);
    EXPECT_EQ(255, GPS_svinfo_chn[16]);
    feed(ubxFrame(0x01, 0x35, navSatPayload(3, 3, 50)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    for (int i = 3; i < GPS_SV_MAXSATS_M8N; i++) {
        EXPECT_EQ(0, GPS_svinfo_svid[i]);
        EXPECT_EQ(0, GPS_svinfo_cno[i]);
        EXPECT_EQ(0, GPS_svinfo_quality[i]);
        EXPECT_EQ(255, GPS_svinfo_chn[i]);
    }
}

// NAV-SVINFO per the u-blox 6 spec: 8-byte header (iTOW, numCh, globalFlags, reserved), then 12 bytes per channel:
// chn, svid, flags, quality, cno, elev, azim (I2), prRes (I4).
static std::vector<uint8_t> navSvinfoPayload(uint8_t numChField, uint8_t countInPayload, uint8_t firstSvId, uint8_t chn = 1)
{
    std::vector<uint8_t> p(8 + 12 * countInPayload, 0);
    p[4] = numChField;
    for (uint8_t i = 0; i < countInPayload; i++) {
        uint8_t *ch = &p[8 + 12 * i];
        ch[0] = chn;
        ch[1] = firstSvId + i;
        ch[3] = 4;                // quality
        ch[4] = 30 + i;           // cno
    }
    return p;
}

TEST_F(GpsUbloxTest, NavSvinfoFillsSignalTable)
{
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(3, 3, 7)));
    EXPECT_EQ(3, GPS_numCh);
    for (int i = 0; i < 3; i++) {
        EXPECT_EQ(1, GPS_svinfo_chn[i]);
        EXPECT_EQ(7 + i, GPS_svinfo_svid[i]);
        EXPECT_EQ(4, GPS_svinfo_quality[i]);
        EXPECT_EQ(30 + i, GPS_svinfo_cno[i]);
    }
    EXPECT_EQ(1, GPS_svInfoReceivedCount);
}

TEST_F(GpsUbloxTest, NavSvinfoShorterMessageClearsEntriesOfEarlierOne)
{
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(16, 16, 1, 9)));
    EXPECT_EQ(16, GPS_numCh);
    EXPECT_EQ(9, GPS_svinfo_chn[15]);
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(3, 3, 50)));
    EXPECT_EQ(3, GPS_numCh);
    for (int i = 3; i < 16; i++) {
        EXPECT_EQ(0, GPS_svinfo_chn[i]);
        EXPECT_EQ(0, GPS_svinfo_svid[i]);
        EXPECT_EQ(0, GPS_svinfo_quality[i]);
        EXPECT_EQ(0, GPS_svinfo_cno[i]);
    }
}

TEST_F(GpsUbloxTest, NavSvinfoCountFieldLargerThanPayloadIsClamped)
{
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(16, 16, 1, 9)));       // leaves channel data in the receive buffer
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(12, 2, 50)));          // claims 12 channels, carries 2
    EXPECT_EQ(2, GPS_numCh);
    EXPECT_EQ(50, GPS_svinfo_svid[0]);
    EXPECT_EQ(51, GPS_svinfo_svid[1]);
    for (int i = 2; i < 16; i++) {
        EXPECT_EQ(0, GPS_svinfo_svid[i]);
    }
}

TEST_F(GpsUbloxTest, NavSvinfoShorterThanHeaderIsIgnored)
{
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(3, 3, 7)));
    const uint8_t received = GPS_svInfoReceivedCount;
    feed(ubxFrame(0x01, 0x30, std::vector<uint8_t>(7, 0x20)));
    EXPECT_EQ(3, GPS_numCh);
    EXPECT_EQ(7, GPS_svinfo_svid[0]);
    EXPECT_EQ(received, GPS_svInfoReceivedCount);
}

TEST_F(GpsUbloxTest, MessageId30InOtherClassIsIgnored)
{
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(3, 3, 7)));
    const uint8_t received = GPS_svInfoReceivedCount;
    feed(ubxFrame(0x0B, 0x30, navSvinfoPayload(16, 16, 90)));
    EXPECT_EQ(3, GPS_numCh);
    EXPECT_EQ(7, GPS_svinfo_svid[0]);
    EXPECT_EQ(received, GPS_svInfoReceivedCount);
}

TEST_F(GpsUbloxTest, NavSvinfoCountAboveTableSizeIsCappedAtSixteen)
{
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(28, 28, 1)));
    EXPECT_EQ(16, GPS_numCh);
    EXPECT_EQ(16, GPS_svinfo_svid[15]);
}

TEST_F(GpsUbloxTest, NavSatThirtyTwoAndThirtyThreeEntriesAreCappedAtThirtyTwo)
{
    feed(ubxFrame(0x01, 0x35, navSatPayload(32, 32, 1)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(32, GPS_svinfo_svid[31]);
    // distinct svIds: the table must come from this frame, not the previous one
    feed(ubxFrame(0x01, 0x35, navSatPayload(33, 33, 101)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(101, GPS_svinfo_svid[0]);
    EXPECT_EQ(132, GPS_svinfo_svid[31]);
}

TEST_F(GpsUbloxTest, NavSatPayloadsOfExactlyAndJustOverBufferSize)
{
    feed(ubxFrame(0x01, 0x35, navSatPayload(32, 32, 1)));   // 8 + 32*12 = 392 bytes
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(1, GPS_svinfo_svid[0]);
    feed(ubxFrame(0x01, 0x35, navSatPayload(33, 33, 101)));   // 404 bytes, distinct svIds
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(101, GPS_svinfo_svid[0]);
    EXPECT_EQ(132, GPS_svinfo_svid[31]);
    // a valid frame right after the long one must still parse
    feed(ubxFrame(0x01, 0x35, navSatPayload(2, 2, 9)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(9, GPS_svinfo_svid[0]);
    EXPECT_EQ(255, GPS_svinfo_chn[2]);
}

TEST_F(GpsUbloxTest, NavSatZeroEntriesAndPartialLastEntry)
{
    feed(ubxFrame(0x01, 0x35, navSatPayload(5, 5, 1)));
    feed(ubxFrame(0x01, 0x35, navSatPayload(0, 0, 1)));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(255, GPS_svinfo_chn[0]);
    std::vector<uint8_t> p = navSatPayload(3, 2, 20);
    p.insert(p.end(), 5, 0);                                // 5 bytes of a third entry
    feed(ubxFrame(0x01, 0x35, p));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(21, GPS_svinfo_svid[1]);
    EXPECT_EQ(255, GPS_svinfo_chn[2]);                      // the partial third entry is not stored
}

// Mixed constellations: svId repeats per constellation, so the pair (gnssId, svId) is what tells satellites apart.
TEST_F(GpsUbloxTest, NavSatKeepsGnssIdPerEntry)
{
    std::vector<uint8_t> p = navSatPayload(2, 2, 4);
    p[8 + 0] = 0;  p[8 + 1] = 4;    // GPS 4
    p[8 + 12] = 6; p[8 + 13] = 4;   // GLONASS 4
    feed(ubxFrame(0x01, 0x35, p));
    EXPECT_EQ(GPS_SV_MAXSATS_M8N, GPS_numCh);
    EXPECT_EQ(0, GPS_svinfo_chn[0]);
    EXPECT_EQ(6, GPS_svinfo_chn[1]);
    EXPECT_EQ(4, GPS_svinfo_svid[0]);
    EXPECT_EQ(4, GPS_svinfo_svid[1]);
}

// UBX-MON-VER: swVersion[30], hwVersion[10], extension strings (30 bytes each).
static void expectMonVer(const char *hw, ubloxVersion_e expected)
{
    gpsData.platformVersion = UBX_VERSION_UNDEF;
    feed(ubxFrame(0x0A, 0x04, monVerPayload(hw)));
    EXPECT_EQ(expected, gpsData.platformVersion) << hw;
}

TEST_F(GpsUbloxTest, MonVerMapsHardwareVersionToGeneration)
{
    expectMonVer("00040005", UBX_VERSION_M5);
    expectMonVer("00040007", UBX_VERSION_M6);
    expectMonVer("00070000", UBX_VERSION_M7);
    expectMonVer("00080000", UBX_VERSION_M8);
    expectMonVer("00190000", UBX_VERSION_M9);
    expectMonVer("000A0000", UBX_VERSION_M10);
}

TEST_F(GpsUbloxTest, MonVerUnknownHardwareStaysUndefined)
{
    expectMonVer("00ABCDEF", UBX_VERSION_UNDEF);
    expectMonVer("ZZZZZZZZ", UBX_VERSION_UNDEF);
}

TEST_F(GpsUbloxTest, MonVerValidPrefixFollowedByOtherCharactersIsIgnored)
{
    expectMonVer("000A0000Z", UBX_VERSION_UNDEF);
    expectMonVer("000A0000 ", UBX_VERSION_UNDEF);
    expectMonVer("", UBX_VERSION_UNDEF);
    expectMonVer("A0000", UBX_VERSION_UNDEF);        // same value as 000A0000, but not eight digits
    expectMonVer("0A0000", UBX_VERSION_UNDEF);
    expectMonVer("+000A0000", UBX_VERSION_UNDEF);
    expectMonVer(" 000A0000", UBX_VERSION_UNDEF);
    expectMonVer("0x0A0000", UBX_VERSION_UNDEF);
    expectMonVer("01000A0000", UBX_VERSION_UNDEF);   // ten digits: would narrow to the M10 value in 32 bits
    expectMonVer("000a0000", UBX_VERSION_M10);       // lower-case digits are still hexadecimal
}

TEST_F(GpsUbloxTest, MonVerShorterThanFixedPartIsIgnored)
{
    gpsData.platformVersion = UBX_VERSION_UNDEF;
    std::vector<uint8_t> p = monVerPayload("000A0000");
    p.resize(39);
    feed(ubxFrame(0x0A, 0x04, p));
    EXPECT_EQ(UBX_VERSION_UNDEF, gpsData.platformVersion);
}

TEST_F(GpsUbloxTest, MonVerHardwareFieldWithoutNulTerminatorIsParsed)
{
    // all ten bytes used, no NUL: "000A000012" would be read as a different number if the copy were unbounded
    gpsData.platformVersion = UBX_VERSION_UNDEF;
    std::vector<uint8_t> p = monVerPayload("000A0000");
    p[38] = '1'; p[39] = '2';
    feed(ubxFrame(0x0A, 0x04, p));
    EXPECT_EQ(UBX_VERSION_UNDEF, gpsData.platformVersion);   // 0x000A000012 is not a known hardware value
}

TEST_F(GpsUbloxTest, MonVerLongerThanReceiveBufferIsStillParsed)
{
    // many extension strings, as a receiver with several modules reports
    gpsData.platformVersion = UBX_VERSION_UNDEF;
    feed(ubxFrame(0x0A, 0x04, monVerPayload("00080000", 20)));
    EXPECT_EQ(UBX_VERSION_M8, gpsData.platformVersion);
}

TEST_F(GpsUbloxTest, MonVerOfAnotherClassIsIgnored)
{
    gpsData.platformVersion = UBX_VERSION_UNDEF;
    feed(ubxFrame(0x01, 0x04, monVerPayload("000A0000")));
    EXPECT_EQ(UBX_VERSION_UNDEF, gpsData.platformVersion);
}

// Drive the configure state machine and capture what it writes.
class GpsUbloxConfigTest : public GpsUbloxTest {
protected:
    std::vector<uint8_t> tx;
    void SetUp() override {
        GpsUbloxTest::SetUp();
        tx.clear();
        testPrinted.clear();
        testTx = &tx;
        testMillis = 0;
        gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_ON;
        gpsConfigMutable()->gps_ublox_use_galileo = false;
        gpsData.state = 3;                        // GPS_CONFIGURE
        gpsData.state_position = 0;
        gpsData.messageState = GPS_MESSAGE_STATE_IDLE;
        gpsData.platformVersion = UBX_VERSION_UNDEF;
    }
    void TearDown() override { testTx = NULL; testTxBusy = false; }
    // run until the configure state is left; `answer` is delivered when the version poll has been sent
    uint32_t lastCallClock = 0;   // clock of the most recent gpsInitUblox call made by run()
    void run(const char *hw) {
        for (int i = 0; i < 4000 && gpsData.state == 3; i++) {
            lastCallClock = testMillis;
            gpsInitUblox();
            testMillis += 300;
            if (hw && !tx.empty() && gpsData.messageState == GPS_MESSAGE_STATE_VERSION && gpsData.platformVersion == UBX_VERSION_UNDEF) {
                feed(ubxFrame(0x0A, 0x04, monVerPayload(hw)));
            }
        }
    }
    // rate for a NAV message in the CFG-MSG frames found in tx, or -1 when none was sent
    int rateOf(uint8_t msgId) const {
        for (size_t i = 0; i + 11 <= tx.size(); i++) {
            if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x01 &&
                tx[i + 4] == 0x03 && tx[i + 5] == 0x00 && tx[i + 6] == 0x01 && tx[i + 7] == msgId) {
                // checksum over class..payload
                uint8_t a = 0, b = 0;
                for (size_t k = 2; k < 9; k++) { a += tx[i + k]; b += a; }
                EXPECT_EQ(a, tx[i + 9]);
                EXPECT_EQ(b, tx[i + 10]);
                return tx[i + 8];
            }
        }
        return -1;
    }
    // rate for a CFG-VALSET frame (RAM layer, one key) with the given key, or -1 when none was sent
    int valsetRateOf(uint32_t key) const {
        for (size_t i = 0; i + 17 <= tx.size(); i++) {
            if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x8A &&
                tx[i + 4] == 0x09 && tx[i + 5] == 0x00 && tx[i + 6] == 0x00 && tx[i + 7] == 0x01) {
                const uint32_t k = tx[i + 10] | (tx[i + 11] << 8) | (tx[i + 12] << 16) | ((uint32_t)tx[i + 13] << 24);
                if (k != key) continue;
                uint8_t a = 0, b = 0;
                for (size_t n = 2; n < 15; n++) { a += tx[i + n]; b += a; }
                EXPECT_EQ(a, tx[i + 15]);
                EXPECT_EQ(b, tx[i + 16]);
                return tx[i + 14];
            }
        }
        return -1;
    }
    // rate of a legacy CFG-MSG frame for an NMEA sentence (class 0xF0, message id), or -1 when none was sent
    int nmeaLegacyRateOf(uint8_t msgId) const {
        for (size_t i = 0; i + 11 <= tx.size(); i++) {
            if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x01 &&
                tx[i + 4] == 0x03 && tx[i + 5] == 0x00 && tx[i + 6] == 0xF0 && tx[i + 7] == msgId) {
                uint8_t a = 0, b = 0;
                for (size_t k = 2; k < 9; k++) { a += tx[i + k]; b += a; }
                EXPECT_EQ(a, tx[i + 9]);
                EXPECT_EQ(b, tx[i + 10]);
                return tx[i + 8];
            }
        }
        return -1;
    }
    // drive the NMEA init from the baud change state, as after the first two steps, until it receives data
    void runNmeaInit() {
        gpsData.state = 2;                        // GPS_CHANGE_BAUD
        gpsData.state_position = 2;
        for (int i = 0; i < 100 && gpsData.state == 2; i++) {
            gpsInitNmea();
            testMillis += 300;
        }
    }
    // number of CFG-VALSET frames (RAM layer, one key) for the key
    int valsetFrameCount(uint32_t key) const {
        int n = 0;
        for (size_t i = 0; i + 17 <= tx.size(); i++) {
            if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x8A &&
                tx[i + 4] == 0x09 && tx[i + 5] == 0x00 && tx[i + 6] == 0x00 && tx[i + 7] == 0x01) {
                const uint32_t k = tx[i + 10] | (tx[i + 11] << 8) | (tx[i + 12] << 16) | ((uint32_t)tx[i + 13] << 24);
                if (k == key) n++;
            }
        }
        return n;
    }
    // number of UBX-CFG-PMS frames with a valid checksum, 8 byte payload and powerSetupValue 0 (full power)
    int pmsFrames() const {
        int n = 0;
        for (size_t i = 0; i + 16 <= tx.size(); i++) {
            if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x86 && tx[i + 4] == 0x08 && tx[i + 5] == 0x00) {
                uint8_t a = 0, b = 0;
                for (size_t k = 2; k < 14; k++) { a += tx[i + k]; b += a; }
                EXPECT_EQ(a, tx[i + 14]);
                EXPECT_EQ(b, tx[i + 15]);
                EXPECT_EQ(0, tx[i + 6]);   // version
                EXPECT_EQ(0, tx[i + 7]);   // powerSetupValue: full power
                n++;
            }
        }
        return n;
    }
    int pollCount() const {
        static const uint8_t poll[] = {0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34};
        int n = 0;
        for (size_t i = 0; i + sizeof(poll) <= tx.size(); i++) {
            if (std::equal(poll, poll + sizeof(poll), tx.begin() + i)) n++;
        }
        return n;
    }
    bool polled() const {
        static const uint8_t poll[] = {0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34};
        return std::search(tx.begin(), tx.end(), poll, poll + sizeof(poll)) != tx.end();
    }
};

TEST_F(GpsUbloxConfigTest, M10UsesValsetForPvtSatAndSwitchesTheLegacyPositionMessagesOff)
{
    run("000A0000");
    EXPECT_TRUE(polled());
    EXPECT_EQ(1, valsetRateOf(0x20910007));   // PVT
    EXPECT_EQ(5, valsetRateOf(0x20910016));   // SAT
    EXPECT_EQ(0, valsetRateOf(0x2091002a));   // POSLLH: NAV-PVT carries position
    EXPECT_EQ(0, valsetRateOf(0x2091001b));   // STATUS: NAV-PVT carries the fix
    EXPECT_EQ(0, valsetRateOf(0x20910043));   // VELNED: NAV-PVT carries the velocity
    for (uint8_t id : {0x02, 0x03, 0x12, 0x06, 0x07, 0x30, 0x35}) {
        EXPECT_EQ(-1, rateOf(id)) << "legacy CFG-MSG for NAV id " << (int)id;
    }
    EXPECT_EQ(UBX_VERSION_M10, gpsData.platformVersion);
}

TEST_F(GpsUbloxConfigTest, M9UsesValsetLikeM10)
{
    run("00190000");
    EXPECT_EQ(1, valsetRateOf(0x20910007));
    EXPECT_EQ(5, valsetRateOf(0x20910016));
    EXPECT_EQ(0, valsetRateOf(0x2091002a));
    EXPECT_EQ(0, valsetRateOf(0x2091001b));
    EXPECT_EQ(0, valsetRateOf(0x20910043));
    EXPECT_EQ(-1, rateOf(0x07));
}

TEST_F(GpsUbloxConfigTest, ValsetFramesHaveVersionZeroRamLayerAndZeroReservedBytes)
{
    run("000A0000");
    int frames = 0;
    for (size_t i = 0; i + 17 <= tx.size(); i++) {
        // the multi-key SBAS frame (its payload is kSbasValsetPayloadLength bytes) has its own test (GpsUbloxSbasTest)
        if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x8A && tx[i + 4] != kSbasValsetPayloadLength) {
            frames++;
            EXPECT_EQ(0x09, tx[i + 4]);
            EXPECT_EQ(0x00, tx[i + 5]);   // length high byte
            EXPECT_EQ(0x00, tx[i + 6]);   // version
            EXPECT_EQ(0x01, tx[i + 7]);   // layers: RAM
            EXPECT_EQ(0x00, tx[i + 8]);   // reserved
            EXPECT_EQ(0x00, tx[i + 9]);   // reserved
        }
    }
    EXPECT_EQ(5 + 6 + 1, frames);   // five NAV rates, six NMEA sentences and the power mode
}

// NMEA sentences off on M9 and later: CFG-VALSET, RAM layer, value 0; keys per the u-blox interface description
// (CFG-MSGOUT-NMEA_ID_<sentence>_UART1), cross-checked against the gpsd key table and Betaflight.
TEST_F(GpsUbloxConfigTest, M10SwitchesNmeaSentencesOffWithValset)
{
    run("000A0000");
    EXPECT_EQ(0, valsetRateOf(0x209100bb));   // GGA
    EXPECT_EQ(0, valsetRateOf(0x209100ca));   // GLL
    EXPECT_EQ(0, valsetRateOf(0x209100c0));   // GSA
    EXPECT_EQ(0, valsetRateOf(0x209100c5));   // GSV
    EXPECT_EQ(0, valsetRateOf(0x209100ac));   // RMC
    EXPECT_EQ(0, valsetRateOf(0x209100b1));   // VTG
}

TEST_F(GpsUbloxConfigTest, M9SwitchesNmeaSentencesOffWithValset)
{
    run("00190000");
    for (uint32_t key : {0x209100bb, 0x209100ca, 0x209100c0, 0x209100c5, 0x209100ac, 0x209100b1}) {
        EXPECT_EQ(0, valsetRateOf(key)) << std::hex << key;
    }
}

TEST_F(GpsUbloxConfigTest, M8AndEarlierSendNoNmeaValset)
{
    for (const char *hw : {"00080000", "00070000", "00040007", "00040005", (const char *)NULL}) {
        tx.clear();
        gpsInit();                                // forgets the generation of the previous receiver
        gpsData.state = 3;
        gpsData.state_position = 0;
        gpsData.messageState = GPS_MESSAGE_STATE_IDLE;
        gpsData.platformVersion = UBX_VERSION_UNDEF;
        run(hw);
        for (uint32_t key : {0x209100bb, 0x209100ca, 0x209100c0, 0x209100c5, 0x209100ac, 0x209100b1}) {
            EXPECT_EQ(-1, valsetRateOf(key)) << (hw ? hw : "silent") << " " << std::hex << key;
        }
    }
}

// A receiver that ran in UBX mode keeps its NMEA sentences off in the RAM layer until it loses power. NMEA mode turns the
// four sentences the parser reads back on (rate 1, the receiver default): CFG-VALSET for M9 and later, CFG-MSG for M8 and earlier.
TEST_F(GpsUbloxConfigTest, NmeaModeTurnsTheParsedSentencesBackOn)
{
    runNmeaInit();
    EXPECT_EQ(4, gpsData.state);                  // GPS_RECEIVING_DATA
    // the UART output protocol was left at UBX only by the UBX mode string: outProto 0003 puts NMEA back (checksum 1C)
    EXPECT_EQ("$PUBX,41,1,0003,0003,115200,0*1C\r\n", testPrinted);
    for (uint32_t key : {0x209100bb, 0x209100c0, 0x209100c5, 0x209100ac}) {   // GGA, GSA, GSV, RMC
        EXPECT_EQ(1, valsetRateOf(key)) << std::hex << key;
    }
    for (uint32_t key : {0x209100ca, 0x209100b1}) {                           // GLL and VTG stay off
        EXPECT_EQ(-1, valsetRateOf(key)) << std::hex << key;
    }
    for (uint8_t id : {0x00, 0x02, 0x03, 0x04}) {                             // GGA, GSA, GSV, RMC
        EXPECT_EQ(1, nmeaLegacyRateOf(id)) << (int)id;
    }
    for (uint8_t id : {0x01, 0x05}) {                                         // GLL and VTG
        EXPECT_EQ(-1, nmeaLegacyRateOf(id)) << (int)id;
    }
    // navigation rate back to 1 Hz: UBX-CFG-RATE measRate 1000 ms (0x03E8), navRate 1, timeRef 1
    const uint8_t rate[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0xE8, 0x03, 0x01, 0x00, 0x01, 0x00, 0x00, 0x37};
    uint8_t a = 0, b = 0;
    for (size_t k = 2; k < 12; k++) { a += rate[k]; b += a; }
    EXPECT_NE(tx.end(), std::search(tx.begin(), tx.end(), rate, rate + 12)) << "no CFG-RATE 1 Hz frame";
    // M10 SPG 5.10 has no UBX-CFG-RATE: the same rate by VALSET, CFG-RATE-MEAS 1000 ms and CFG-RATE-NAV 1 (RAM layer)
    const uint8_t rateMeas[] = {0xB5, 0x62, 0x06, 0x8A, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30, 0xE8, 0x03, 0xD8, 0xC4};
    const uint8_t rateNav[] = {0xB5, 0x62, 0x06, 0x8A, 0x0A, 0x00, 0x00, 0x01, 0x00, 0x00, 0x02, 0x00, 0x21, 0x30, 0x01, 0x00, 0xEF, 0xF9};
    EXPECT_NE(tx.end(), std::search(tx.begin(), tx.end(), rateMeas, rateMeas + sizeof(rateMeas))) << "no CFG-RATE-MEAS frame";
    EXPECT_NE(tx.end(), std::search(tx.begin(), tx.end(), rateNav, rateNav + sizeof(rateNav))) << "no CFG-RATE-NAV frame";
    const auto it = std::search(tx.begin(), tx.end(), rate, rate + 12);
    ASSERT_NE(tx.end(), it);
    EXPECT_EQ(a, *(it + 12));
    EXPECT_EQ(b, *(it + 13));
}

TEST_F(GpsUbloxConfigTest, NmeaModeSendsNothingWithAutoConfigOff)
{
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_OFF;
    runNmeaInit();
    EXPECT_EQ(4, gpsData.state);
    EXPECT_TRUE(tx.empty());
    EXPECT_TRUE(testPrinted.empty());
}

TEST_F(GpsUbloxConfigTest, NmeaModeWaitsForTheTransmitBuffer)
{
    testTxBusy = true;
    gpsData.state = 2;
    gpsData.state_position = 2;
    for (int i = 0; i < 20; i++) { gpsInitNmea(); testMillis += 300; }
    EXPECT_TRUE(tx.empty());
    EXPECT_TRUE(testPrinted.empty());
    EXPECT_EQ(2, gpsData.state);
    testTxBusy = false;
    runNmeaInit();
    EXPECT_EQ(1, valsetRateOf(0x209100bb));
}

// Full power after configuration: CFG-VALSET CFG-PM-OPERATEMODE (key 0x20d00001, E1, 0 = full) on M9 and later,
// UBX-CFG-PMS (powerSetupValue 0 = full) on M8, nothing on M7 and earlier or an unidentified receiver.
TEST_F(GpsUbloxConfigTest, M10AndM9SendFullPowerWithValset)
{
    for (const char *hw : {"000A0000", "00190000"}) {
        tx.clear();
        gpsInit();
        gpsData.state = 3;
        gpsData.state_position = 0;
        gpsData.messageState = GPS_MESSAGE_STATE_IDLE;
        gpsData.platformVersion = UBX_VERSION_UNDEF;
        run(hw);
        EXPECT_EQ(0, valsetRateOf(0x20d00001)) << hw;
        EXPECT_EQ(1, valsetFrameCount(0x20d00001)) << hw;   // once per configure pass
        EXPECT_EQ(0, pmsFrames()) << hw;
    }
}

TEST_F(GpsUbloxConfigTest, M8SendsFullPowerWithCfgPms)
{
    run("00080000");
    EXPECT_EQ(1, pmsFrames());
    EXPECT_EQ(-1, valsetRateOf(0x20d00001));
}

TEST_F(GpsUbloxConfigTest, M7AndEarlierAndUnidentifiedReceiversGetNoPowerMode)
{
    for (const char *hw : {"00070000", "00040007", "00040005", (const char *)NULL}) {
        tx.clear();
        gpsInit();
        gpsData.state = 3;
        gpsData.state_position = 0;
        gpsData.messageState = GPS_MESSAGE_STATE_IDLE;
        gpsData.platformVersion = UBX_VERSION_UNDEF;
        run(hw);
        EXPECT_EQ(-1, valsetRateOf(0x20d00001)) << (hw ? hw : "silent");
        EXPECT_EQ(0, pmsFrames()) << (hw ? hw : "silent");
    }
}

TEST_F(GpsUbloxConfigTest, LegacyNmeaOffFramesRemainForOlderReceivers)
{
    run("00080000");
    int frames = 0;
    for (size_t i = 0; i + 11 <= tx.size(); i++) {
        if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x01 &&
            tx[i + 4] == 0x03 && tx[i + 6] == 0xF0 && tx[i + 8] == 0x00) {
            frames++;
        }
    }
    EXPECT_EQ(6, frames);   // GGA, GLL, GSA, GSV, RMC, VTG
}

TEST_F(GpsUbloxConfigTest, SecondPollWaitsForTheFullInterval)
{
    // the first poll goes out in the call that enters the version state, at clock 0
    for (int i = 0; i < 1000 && gpsData.messageState < GPS_MESSAGE_STATE_VERSION; i++) {
        gpsInitUblox();
    }
    ASSERT_EQ(GPS_MESSAGE_STATE_VERSION, gpsData.messageState);
    ASSERT_EQ(1, pollCount());
    testMillis = 249;
    gpsInitUblox();
    EXPECT_EQ(1, pollCount());
    testMillis = 250;
    gpsInitUblox();
    EXPECT_EQ(2, pollCount());
}

TEST_F(GpsUbloxConfigTest, M5UsesSolAndSvinfoOnly)
{
    run("00040005");
    EXPECT_EQ(1, rateOf(0x02));
    EXPECT_EQ(1, rateOf(0x03));
    EXPECT_EQ(1, rateOf(0x12));
    EXPECT_EQ(1, rateOf(0x06));
    EXPECT_EQ(5, rateOf(0x30));
    EXPECT_EQ(0, rateOf(0x07));
    EXPECT_EQ(0, rateOf(0x35));
    EXPECT_EQ(-1, valsetRateOf(0x20910007));
}

TEST_F(GpsUbloxConfigTest, SilentReceiverIsPolledFourTimes)
{
    run(NULL);
    EXPECT_EQ(4, pollCount());
}

TEST_F(GpsUbloxConfigTest, AnsweringReceiverIsPolledOnce)
{
    run("00080000");
    EXPECT_EQ(1, pollCount());
}

TEST_F(GpsUbloxConfigTest, LateVersionReplyDoesNotChangeTheSetBeingSent)
{
    // receiver stays silent through the polls, so the unknown-receiver set is chosen ...
    for (int i = 0; i < 1000 && gpsData.messageState != GPS_MESSAGE_STATE_MESSAGES; i++) {
        gpsInitUblox();
        testMillis += 300;
    }
    ASSERT_EQ(GPS_MESSAGE_STATE_MESSAGES, gpsData.messageState);
    // ... then an M10 answer arrives while the set is sent
    feed(ubxFrame(0x0A, 0x04, monVerPayload("000A0000")));
    for (int i = 0; i < 4000 && gpsData.state == 3; i++) {
        gpsInitUblox();
        testMillis += 300;
    }
    EXPECT_EQ(1, rateOf(0x06));
    EXPECT_EQ(5, rateOf(0x30));
    EXPECT_EQ(-1, valsetRateOf(0x20910007));
}

TEST_F(GpsUbloxConfigTest, ReceiveTimeoutStartsWhenConfigurationEnds)
{
    gpsData.lastMessage = 0;   // no frame since the start, as while configuring
    run("000A0000");
    ASSERT_NE(3, gpsData.state);   // configure state left
    // the stamp is the clock of the call that left the configure state, not the start value
    EXPECT_GT(lastCallClock, 1000u);
    EXPECT_EQ(lastCallClock, gpsData.lastMessage);
}

TEST_F(GpsUbloxConfigTest, NothingIsSentWhileTheTransmitBufferIsBusy)
{
    testTxBusy = true;
    for (int i = 0; i < 100; i++) {
        gpsInitUblox();
        testMillis += 300;
    }
    EXPECT_TRUE(tx.empty());
    EXPECT_EQ(GPS_MESSAGE_STATE_IDLE, gpsData.messageState);
}

TEST_F(GpsUbloxConfigTest, MessageSetStartsOnlyAfterTheLastPollHadItsInterval)
{
    for (int i = 0; i < 1000 && gpsData.messageState < GPS_MESSAGE_STATE_VERSION; i++) {
        gpsInitUblox();
    }
    // polls at clock 0, 250, 500, 750; the version state ends once 250 ms have passed after the fourth poll
    for (uint32_t t : {250u, 500u, 750u}) {
        testMillis = t;
        gpsInitUblox();
        EXPECT_EQ(GPS_MESSAGE_STATE_VERSION, gpsData.messageState) << "clock " << t;
    }
    EXPECT_EQ(4, pollCount());
    const size_t txBefore = tx.size();   // taken before the first call at 999 ms
    testMillis = 999;
    gpsInitUblox();
    EXPECT_EQ(GPS_MESSAGE_STATE_VERSION, gpsData.messageState);
    EXPECT_EQ(txBefore, tx.size()) << "no NAV frame before the last interval is over";
    testMillis = 1000;
    gpsInitUblox();   // the last interval is over: the wait is closed
    gpsInitUblox();   // the next call leaves the version state
    EXPECT_EQ(GPS_MESSAGE_STATE_MESSAGES, gpsData.messageState);
    EXPECT_EQ(4, pollCount());
}

TEST_F(GpsUbloxConfigTest, LateVersionReplyLeavesTheCompleteFallbackSetUnchanged)
{
    for (int i = 0; i < 1000 && gpsData.messageState != GPS_MESSAGE_STATE_MESSAGES; i++) {
        gpsInitUblox();
        testMillis += 300;
    }
    feed(ubxFrame(0x0A, 0x04, monVerPayload("000A0000")));
    for (int i = 0; i < 4000 && gpsData.state == 3; i++) {
        gpsInitUblox();
        testMillis += 300;
    }
    EXPECT_EQ(1, rateOf(0x02));
    EXPECT_EQ(1, rateOf(0x03));
    EXPECT_EQ(1, rateOf(0x12));
    EXPECT_EQ(1, rateOf(0x06));
    EXPECT_EQ(1, rateOf(0x07));
    EXPECT_EQ(5, rateOf(0x30));
    EXPECT_EQ(5, rateOf(0x35));
    for (uint32_t key : {0x2091002au, 0x2091001bu, 0x20910043u, 0x20910007u, 0x20910016u}) {
        EXPECT_EQ(-1, valsetRateOf(key));
    }
}

TEST_F(GpsUbloxConfigTest, M8UsesSolAndSatWithoutPvt)
{
    // POSLLH + STATUS + VELNED + PVT is 1020 bytes/s at 5 Hz and does not fit 9600 baud (960 bytes/s)
    run("00080000");
    EXPECT_EQ(1, rateOf(0x06));
    EXPECT_EQ(0, rateOf(0x07));
    EXPECT_EQ(5, rateOf(0x35));
    EXPECT_EQ(0, rateOf(0x30));
    EXPECT_EQ(1, rateOf(0x02));   // legacy position messages stay on before M9
    EXPECT_EQ(1, rateOf(0x03));
    EXPECT_EQ(1, rateOf(0x12));
}

TEST_F(GpsUbloxConfigTest, M7UsesSolAndSvinfoWithoutPvt)
{
    run("00070000");
    EXPECT_EQ(1, rateOf(0x06));
    EXPECT_EQ(0, rateOf(0x07));
    EXPECT_EQ(5, rateOf(0x30));
    EXPECT_EQ(0, rateOf(0x35));
}

TEST_F(GpsUbloxConfigTest, M6UsesSolAndSvinfoOnly)
{
    run("00040007");
    EXPECT_EQ(1, rateOf(0x06));
    EXPECT_EQ(5, rateOf(0x30));
    EXPECT_EQ(0, rateOf(0x07));
    EXPECT_EQ(0, rateOf(0x35));
}

TEST_F(GpsUbloxConfigTest, SilentReceiverGetsEveryMessageAfterBoundedPolling)
{
    run(NULL);
    EXPECT_EQ(UBX_VERSION_UNDEF, gpsData.platformVersion);
    EXPECT_EQ(1, rateOf(0x06));
    EXPECT_EQ(1, rateOf(0x07));
    EXPECT_EQ(5, rateOf(0x30));
    EXPECT_EQ(5, rateOf(0x35));
    EXPECT_NE(3, gpsData.state);   // the state machine left GPS_CONFIGURE
}

TEST_F(GpsUbloxConfigTest, AutoConfigOffSendsNothing)
{
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_OFF;
    run("000A0000");
    EXPECT_TRUE(tx.empty());
}

// NAV-PVT carries UTC time at offsets 4..11 (year U2, month, day, hour, min, sec, valid) and nano (I4) at 16.
static std::vector<uint8_t> navPvtTimePayload(uint8_t valid, int32_t nano, uint16_t year = 2026, uint8_t month = 11,
                                              uint8_t day = 24, uint8_t hour = 17, uint8_t min = 36, uint8_t sec = 5)
{
    std::vector<uint8_t> p = navPvtPayload(9, 100);
    p[4] = year & 0xFF; p[5] = year >> 8;
    p[6] = month; p[7] = day; p[8] = hour; p[9] = min; p[10] = sec;
    p[11] = valid;
    for (int i = 0; i < 4; i++) p[16 + i] = (uint32_t)nano >> (8 * i);
    return p;
}

static void expectClock(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t min, uint8_t sec, uint16_t millis)
{
    dateTime_t dt;
    ASSERT_TRUE(rtcGetDateTime(&dt));
    EXPECT_EQ(year, dt.year);
    EXPECT_EQ(month, dt.month);
    EXPECT_EQ(day, dt.day);
    EXPECT_EQ(hour, dt.hours);
    EXPECT_EQ(min, dt.minutes);
    EXPECT_EQ(sec, dt.seconds);
    EXPECT_EQ(millis, dt.millis);
}

TEST_F(GpsUbloxTest, NavPvtSetsClockFromFullyResolvedTime)
{
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 250000000)));
    expectClock(2026, 11, 24, 17, 36, 5, 250);
}

TEST_F(GpsUbloxTest, NavPvtDoesNotSetClockUnlessDateTimeAndResolvedAreValid)
{
    for (uint8_t valid : {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06}) {
        feed(ubxFrame(0x01, 0x07, navPvtTimePayload(valid, 0)));
    }
    EXPECT_FALSE(rtcHasTime());
}

TEST_F(GpsUbloxTest, NavPvtDoesNotSetClockWhenItAlreadyHasTime)
{
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2025, 1, 2, 3, 4, 5)));
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0)));
    expectClock(2025, 1, 2, 3, 4, 5, 0);
}

TEST_F(GpsUbloxTest, NavPvtNegativeNanosecondsCorrectTheCalendarFieldsBackwards)
{
    // 17:36:05 with nano = -4 ms is 17:36:04.996
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, -4000000)));
    expectClock(2026, 11, 24, 17, 36, 4, 996);
}

TEST_F(GpsUbloxTest, NavPvtNegativeNanosecondsRollTheDateBack)
{
    // 2027-01-01 00:00:00 with nano = -4 ms is 2026-12-31 23:59:59.996
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, -4000000, 2027, 1, 1, 0, 0, 0)));
    expectClock(2026, 12, 31, 23, 59, 59, 996);
}

TEST_F(GpsUbloxTest, NavPvtNegativeNanosecondsRoundDownToTheMillisecond)
{
    // -4.5 ms is 4.5 ms before the second: 995.5 ms, stored as 995
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, -4500000)));
    expectClock(2026, 11, 24, 17, 36, 4, 995);
}

TEST_F(GpsUbloxTest, NavPvtWithOutOfRangeCalendarFieldsDoesNotSetClock)
{
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2026, 0, 24)));    // month 0
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2026, 13, 24)));   // month 13
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2026, 11, 0)));    // day 0
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2026, 11, 32)));   // day 32
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 1999, 11, 24)));   // year before the table base
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2100, 11, 24)));   // year after the table range
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2026, 11, 24, 24, 0, 0)));   // hour 24
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2026, 11, 24, 17, 60, 0)));   // minute 60
    EXPECT_FALSE(rtcHasTime());
}

TEST_F(GpsUbloxTest, NavPvtLeapSecondIsSkippedAndTheNextFixSetsTheClock)
{
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2016, 12, 31, 23, 59, 60)));
    EXPECT_FALSE(rtcHasTime());
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2017, 1, 1, 0, 0, 1)));
    expectClock(2017, 1, 1, 0, 0, 1, 0);
}

TEST_F(GpsUbloxTest, NavPvtCalendarBoundsAreAccepted)
{
    feed(ubxFrame(0x01, 0x07, navPvtTimePayload(0x07, 0, 2000, 1, 1, 0, 0, 0)));
    expectClock(2000, 1, 1, 0, 0, 0, 0);
}

// NAV-PVT position fields from the u-blox protocol spec: fixType @20, flags @21, lon @24, lat @28, hMSL @36 (mm),
// gSpeed @60 (mm/s), headMot @64 (1e-5 deg).
static std::vector<uint8_t> navPvtNavPayload(int32_t lon, int32_t lat, int32_t hMslMm, int32_t gSpeedMmS, int32_t headMot,
                                             uint8_t fixType = 3, uint8_t flags = 0x01)
{
    std::vector<uint8_t> p = navPvtPayload(12, 150);
    auto put32 = [&p](size_t off, int32_t v) {
        for (int i = 0; i < 4; i++) p[off + i] = ((uint32_t)v >> (8 * i)) & 0xFF;
    };
    p[20] = fixType;
    p[21] = flags;
    put32(24, lon);
    put32(28, lat);
    put32(36, hMslMm);
    put32(60, gSpeedMmS);
    put32(64, headMot);
    return p;
}

// Legacy frames carrying the same values: POSLLH lon @4, lat @8, hMSL @16 (mm); STATUS fixType @4, flags @5;
// VELNED gSpeed @20 (cm/s), heading @24 (1e-5 deg).
static void put32le(std::vector<uint8_t> &p, size_t off, int32_t v)
{
    for (int i = 0; i < 4; i++) p[off + i] = ((uint32_t)v >> (8 * i)) & 0xFF;
}

static void feedLegacyPositionSet(int32_t lon, int32_t lat, int32_t hMslMm, int32_t gSpeedCmS, int32_t headMot)
{
    std::vector<uint8_t> status(16, 0);
    status[4] = 3;
    status[5] = 0x01;
    feed(ubxFrame(0x01, 0x03, status));
    std::vector<uint8_t> posllh(28, 0);
    put32le(posllh, 4, lon);
    put32le(posllh, 8, lat);
    put32le(posllh, 16, hMslMm);
    feed(ubxFrame(0x01, 0x02, posllh));
    std::vector<uint8_t> velned(36, 0);
    put32le(velned, 20, gSpeedCmS);
    put32le(velned, 24, headMot);
    feed(ubxFrame(0x01, 0x12, velned));
}

class GpsUbloxPvtPositionTest : public GpsUbloxTest {
protected:
    void SetUp() override {
        GpsUbloxTest::SetUp();
        configureReceiver("000A0000");   // M10: the message set has no POSLLH, STATUS or VELNED
        memset(&gpsSol, 0, sizeof(gpsSol));
        stateFlags = 0;
    }
};

TEST_F(GpsUbloxPvtPositionTest, NavPvtSetsPositionVelocityAndFix)
{
    // lon -0.1234567 deg, lat 52.1234567 deg, 123456 mm MSL, 5678 mm/s, heading 123.45678 deg
    bool parsed = false;
    for (uint8_t c : ubxFrame(0x01, 0x07, navPvtNavPayload(-1234567, 521234567, 123456, 5678, 12345678))) {
        parsed = gpsNewFrame(c);
    }
    EXPECT_TRUE(parsed);   // position and speed are both new: the frame callback fires
    EXPECT_EQ(-1234567, gpsSol.llh.lon);
    EXPECT_EQ(521234567, gpsSol.llh.lat);
    EXPECT_EQ(12345, gpsSol.llh.alt);          // mm to cm
    EXPECT_EQ(567, gpsSol.groundSpeed);        // mm/s to cm/s
    EXPECT_EQ(1234, gpsSol.groundCourse);      // 123.45678 deg to deg * 10
    EXPECT_EQ(12, gpsSol.numSat);
    EXPECT_EQ(150, gpsSol.pdop);
    EXPECT_TRUE(stateFlags & GPS_FIX);
}

TEST_F(GpsUbloxPvtPositionTest, NavPvtGivesTheSameFieldsAsPosllhStatusVelned)
{
    const int32_t lon = 87654321, lat = -337654321, hMslMm = -4250, gSpeedMmS = 12340, headMot = 35999999;
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(lon, lat, hMslMm, gSpeedMmS, headMot)));
    const gpsSolutionData_t fromPvt = gpsSol;
    const bool fixFromPvt = stateFlags & GPS_FIX;
    // the legacy trio on the same numbers (VELNED speed is in cm/s), unknown generation
    gpsInit();
    configureReceiver(NULL);
    memset(&gpsSol, 0, sizeof(gpsSol));
    stateFlags = 0;
    feedLegacyPositionSet(lon, lat, hMslMm, gSpeedMmS / 10, headMot);
    EXPECT_EQ(gpsSol.llh.lon, fromPvt.llh.lon);
    EXPECT_EQ(gpsSol.llh.lat, fromPvt.llh.lat);
    EXPECT_EQ(gpsSol.llh.alt, fromPvt.llh.alt);
    EXPECT_EQ(gpsSol.groundSpeed, fromPvt.groundSpeed);
    EXPECT_EQ(gpsSol.groundCourse, fromPvt.groundCourse);
    EXPECT_EQ(3599, fromPvt.groundCourse);
    EXPECT_EQ(-425, fromPvt.llh.alt);
    EXPECT_EQ(fixFromPvt, (bool)(stateFlags & GPS_FIX));
    EXPECT_TRUE(fixFromPvt);
}

TEST_F(GpsUbloxPvtPositionTest, FixNeedsA3dFixAndTheFixOkFlag)
{
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 2, 3, 4, 5)));
    ASSERT_TRUE(stateFlags & GPS_FIX);
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 2, 3, 4, 5, 2, 0x01)));   // 2D fix
    EXPECT_FALSE(stateFlags & GPS_FIX);
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 2, 3, 4, 5)));
    ASSERT_TRUE(stateFlags & GPS_FIX);
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 2, 3, 4, 5, 3, 0x00)));   // 3D, gnssFixOK clear
    EXPECT_FALSE(stateFlags & GPS_FIX);
}

TEST_F(GpsUbloxPvtPositionTest, NavPvtPositionIsRejectedOnBadChecksumAndShortPayload)
{
    gpsSol.llh.lat = 77;
    std::vector<uint8_t> f = ubxFrame(0x01, 0x07, navPvtNavPayload(1, 521234567, 3, 4, 5));
    f.back() ^= 0xFF;
    feed(f);
    EXPECT_EQ(77, gpsSol.llh.lat);
    std::vector<uint8_t> shortPayload = navPvtNavPayload(1, 521234567, 3, 4, 5);
    shortPayload.resize(77);   // cuts pDOP
    feed(ubxFrame(0x01, 0x07, shortPayload));
    EXPECT_EQ(77, gpsSol.llh.lat);
    EXPECT_FALSE(stateFlags & GPS_FIX);
}

TEST_F(GpsUbloxTest, NavPvtPositionIsIgnoredWhenTheLegacyMessagesAreOn)
{
    // unknown receiver: every message is on, POSLLH/STATUS/VELNED are the position source, PVT only counts and time
    ASSERT_EQ(UBX_VERSION_UNDEF, gpsData.platformVersion);
    gpsSol.llh.lat = 77;
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 521234567, 3, 4, 5)));
    EXPECT_EQ(77, gpsSol.llh.lat);
    EXPECT_FALSE(stateFlags & GPS_FIX);
    EXPECT_EQ(12, gpsSol.numSat);
}

TEST_F(GpsUbloxTest, M8KeepsThePositionFromTheLegacyMessages)
{
    configureReceiver("00080000");
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 521234567, 3, 4, 5)));
    EXPECT_EQ(0, gpsSol.llh.lat);
    feedLegacyPositionSet(10, 20, 30000, 40, 5000000);
    EXPECT_EQ(20, gpsSol.llh.lat);
    EXPECT_EQ(3000, gpsSol.llh.alt);
}

// Arming switches the satellite info messages off, one CFG frame per gpsUpdate call.
class GpsUbloxArmTest : public GpsUbloxConfigTest {
protected:
    void SetUp() override {
        GpsUbloxConfigTest::SetUp();
    }
    // configure as `hw`, then be in the receiving state with an empty capture
    void receiving(const char *hw) {
        run(hw);
        ASSERT_EQ(4, gpsData.state);   // GPS_RECEIVING_DATA
        tx.clear();
    }
    void update() {
        gpsData.lastMessage = testMillis;   // no receive timeout
        gpsUpdate(0);
    }
};

TEST_F(GpsUbloxArmTest, NothingIsSentWhileDisarmed)
{
    receiving("000A0000");
    for (int i = 0; i < 5; i++) update();
    EXPECT_TRUE(tx.empty());
}

TEST_F(GpsUbloxArmTest, M10ArmingSendsOneValsetSatelliteOffAndNothingMore)
{
    receiving("000A0000");
    armingFlags |= 1;   // ARMED
    update();
    EXPECT_EQ(17u, tx.size());
    EXPECT_EQ(0, valsetRateOf(0x20910016));   // SAT off
    EXPECT_EQ(-1, valsetRateOf(0x20910007));  // PVT untouched
    for (int i = 0; i < 5; i++) update();
    EXPECT_EQ(17u, tx.size());                // never re-sent
}

TEST_F(GpsUbloxArmTest, DisarmingSendsNothingAndArmingAgainDoesNotResend)
{
    receiving("000A0000");
    armingFlags |= 1;
    update();
    tx.clear();
    armingFlags &= ~1;
    update();
    armingFlags |= 1;
    update();
    EXPECT_TRUE(tx.empty());
}

TEST_F(GpsUbloxArmTest, M8UsesLegacyCfgMsgForNavSat)
{
    receiving("00080000");
    armingFlags |= 1;
    update();
    EXPECT_EQ(11u, tx.size());
    EXPECT_EQ(0, rateOf(0x35));
    update();
    EXPECT_EQ(11u, tx.size());   // SVINFO is already off on M8
}

TEST_F(GpsUbloxArmTest, M6UsesLegacyCfgMsgForSvinfo)
{
    receiving("00040007");
    armingFlags |= 1;
    update();
    update();
    EXPECT_EQ(11u, tx.size());
    EXPECT_EQ(0, rateOf(0x30));
}

TEST_F(GpsUbloxArmTest, UnknownReceiverGetsBothMessagesOffOneFramePerCall)
{
    receiving(NULL);
    armingFlags |= 1;
    update();
    EXPECT_EQ(11u, tx.size());
    update();
    EXPECT_EQ(22u, tx.size());
    update();
    EXPECT_EQ(22u, tx.size());
    EXPECT_EQ(0, rateOf(0x30));
    EXPECT_EQ(0, rateOf(0x35));
}

TEST_F(GpsUbloxArmTest, NothingIsWrittenWhileTheTransmitBufferIsBusy)
{
    receiving("000A0000");
    armingFlags |= 1;
    testTxBusy = true;
    update();
    update();
    EXPECT_TRUE(tx.empty());
    testTxBusy = false;
    update();
    EXPECT_EQ(17u, tx.size());
}

TEST_F(GpsUbloxArmTest, AutoConfigOffSendsNothing)
{
    receiving("000A0000");
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_OFF;
    armingFlags |= 1;
    update();
    EXPECT_TRUE(tx.empty());
}

TEST_F(GpsUbloxArmTest, ReconfigurationWhileArmedSwitchesTheMessagesOffAgain)
{
    receiving("000A0000");
    armingFlags |= 1;
    update();
    ASSERT_EQ(17u, tx.size());
    // the link is lost and configured again: the config turns SAT on, the armed aircraft turns it off again
    gpsData.state = 3;
    gpsData.state_position = 0;
    gpsData.messageState = GPS_MESSAGE_STATE_IDLE;
    gpsData.platformVersion = UBX_VERSION_UNDEF;
    tx.clear();
    run("000A0000");
    ASSERT_EQ(4, gpsData.state);
    EXPECT_EQ(5, valsetRateOf(0x20910016));
    tx.clear();
    update();
    EXPECT_EQ(0, valsetRateOf(0x20910016));
}

TEST_F(GpsUbloxPvtPositionTest, SilentReceiverAfterALinkInterruptionKeepsTheKnownGeneration)
{
    // M10 was identified, then the link is lost and MON-VER is not answered during the next configuration
    std::vector<uint8_t> tx;
    testTx = &tx;
    configureReceiver(NULL);
    testTx = NULL;
    // still the M10 message set: VALSET frames, no legacy CFG-MSG for NAV
    bool valset = false, cfgMsg = false;
    for (size_t i = 0; i + 7 <= tx.size(); i++) {
        if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x8A) valset = true;
        if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x01 && tx[i + 6] == 0x01) cfgMsg = true;
    }
    EXPECT_TRUE(valset);
    EXPECT_FALSE(cfgMsg);
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 521234567, 3, 4, 5)));
    EXPECT_EQ(521234567, gpsSol.llh.lat);
}

static bool feedReportsFrame(const std::vector<uint8_t> &f)
{
    bool any = false;
    for (uint8_t c : f) {
        any = gpsNewFrame(c) || any;
    }
    return any;
}

TEST_F(GpsUbloxPvtPositionTest, LegacyPositionMessagesAreIgnoredOnM10)
{
    // a receiver that keeps sending them must not produce a second position source or a second frame
    // an active PVT fix and speed must survive legacy frames that report no fix
    feed(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 77, 3, 4, 5)));
    ASSERT_TRUE(stateFlags & GPS_FIX);
    std::vector<uint8_t> status(16, 0);
    std::vector<uint8_t> posllh(28, 0);
    put32le(posllh, 8, 521234567);
    std::vector<uint8_t> velned(36, 0);
    put32le(velned, 20, 999);
    EXPECT_FALSE(feedReportsFrame(ubxFrame(0x01, 0x03, status)));
    EXPECT_FALSE(feedReportsFrame(ubxFrame(0x01, 0x02, posllh)));
    EXPECT_FALSE(feedReportsFrame(ubxFrame(0x01, 0x12, velned)));
    EXPECT_EQ(77, gpsSol.llh.lat);
    EXPECT_EQ(0, gpsSol.groundSpeed);
    EXPECT_TRUE(stateFlags & GPS_FIX);
    EXPECT_TRUE(feedReportsFrame(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 521234567, 3, 4, 5))));
}

TEST_F(GpsUbloxTest, UnknownReceiverGivesOneFramePerLegacyPairAndNoneFromPvt)
{
    EXPECT_FALSE(feedReportsFrame(ubxFrame(0x01, 0x07, navPvtNavPayload(1, 521234567, 3, 4, 5))));
    std::vector<uint8_t> posllh(28, 0);
    put32le(posllh, 8, 20);
    std::vector<uint8_t> velned(36, 0);
    EXPECT_FALSE(feedReportsFrame(ubxFrame(0x01, 0x02, posllh)));
    EXPECT_TRUE(feedReportsFrame(ubxFrame(0x01, 0x12, velned)));
    EXPECT_EQ(20, gpsSol.llh.lat);
}

// UBX-ACK (UBX interface description, class 0x05): ACK-ACK id 0x01, ACK-NACK id 0x00, payload = class and id of the frame.
// The configure phase sends one CFG frame, then waits for the answer or 150 ms before it sends the next one.
// Galileo setting OFF: the receiver's CFG-GNSS block is polled and written back with the Galileo enable flag cleared.
class GpsUbloxGalileoTest : public GpsUbloxConfigTest {
protected:
    static std::vector<uint8_t> gnssPayload(const std::vector<std::pair<uint8_t, uint8_t>> &blocks) {   // (gnssId, flags byte 0)
        std::vector<uint8_t> p = {0x00, 32, 32, (uint8_t)blocks.size()};
        for (const auto &b : blocks) {
            const uint8_t blk[8] = {b.first, 4, 16, 0, b.second, 0, 0x01, 0x01};   // flags U32 little endian
            p.insert(p.end(), blk, blk + 8);
        }
        return p;
    }
    // frames of class 06 id 3E in tx: (start index, payload length)
    std::vector<std::pair<size_t, size_t>> gnssFrames() const {
        std::vector<std::pair<size_t, size_t>> r;
        for (size_t i = 0; i + 8 <= tx.size(); i++) {
            if (tx[i] == 0xB5 && tx[i + 1] == 0x62 && tx[i + 2] == 0x06 && tx[i + 3] == 0x3E && tx[i + 5] == 0x00) {
                r.push_back({i, tx[i + 4]});
            }
        }
        return r;
    }
    // run the configure state machine; the reply (if any) arrives right after the poll was written
    void runWithReply(const std::vector<uint8_t> *reply) {
        bool replied = false;
        for (int i = 0; i < 4000 && gpsData.state == 3; i++) {
            gpsInitUblox();
            if (reply && !replied) {
                for (const auto &f : gnssFrames()) {
                    if (f.second == 0) {
                        feed(ubxFrame(0x06, 0x3E, *reply));
                        replied = true;
                        break;
                    }
                }
            }
            testMillis += 300;
        }
    }
    static void expectChecksum(const std::vector<uint8_t> &tx, size_t start, size_t payloadLength) {
        uint8_t a = 0, b = 0;
        for (size_t k = 2; k < 6 + payloadLength; k++) { a += tx[start + k]; b += a; }
        EXPECT_EQ(a, tx[start + 6 + payloadLength]);
        EXPECT_EQ(b, tx[start + 7 + payloadLength]);
    }
};

TEST_F(GpsUbloxGalileoTest, OffPollsTheGnssConfigurationAndLeavesTheConfigureState)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    runWithReply(NULL);   // silent receiver: the wait times out, the configuration still ends
    EXPECT_NE(3, gpsData.state);
    const auto frames = gnssFrames();
    ASSERT_EQ(1u, frames.size());
    EXPECT_EQ(0u, frames[0].second);
    EXPECT_EQ(0x44, tx[frames[0].first + 6]);   // Fletcher-8 of 06 3E 00 00
    EXPECT_EQ(0xD2, tx[frames[0].first + 7]);
}

TEST_F(GpsUbloxGalileoTest, OnSendsTheFixedBlockAndNoPoll)
{
    gpsConfigMutable()->gps_ublox_use_galileo = true;
    runWithReply(NULL);
    const auto frames = gnssFrames();
    ASSERT_EQ(1u, frames.size());
    EXPECT_EQ(0x3Cu, frames[0].second);   // the fixed 60-byte block, not a poll
}

TEST_F(GpsUbloxGalileoTest, ReplyWithGalileoOnIsWrittenBackWithOnlyThatFlagCleared)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    // GPS on (flags 0x01), Galileo on (0x01), GLONASS on, BeiDou off (0x00)
    const std::vector<uint8_t> reply = gnssPayload({{0, 0x01}, {2, 0x01}, {6, 0x01}, {3, 0x00}});
    runWithReply(&reply);
    const auto frames = gnssFrames();
    ASSERT_EQ(2u, frames.size());   // poll, then the write-back
    ASSERT_EQ(reply.size(), frames[1].second);
    std::vector<uint8_t> expected = reply;
    expected[4 + 8 * 1 + 4] = 0x00;   // Galileo block flags byte 0
    for (size_t k = 0; k < reply.size(); k++) {
        EXPECT_EQ(expected[k], tx[frames[1].first + 6 + k]) << "payload byte " << k;
    }
    expectChecksum(tx, frames[1].first, reply.size());
}

TEST_F(GpsUbloxGalileoTest, ReplyWithGalileoAlreadyOffWritesNothingBack)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    const std::vector<uint8_t> reply = gnssPayload({{0, 0x01}, {2, 0x00}});
    runWithReply(&reply);
    EXPECT_EQ(1u, gnssFrames().size());
}

TEST_F(GpsUbloxGalileoTest, ReplyWithoutAGalileoBlockWritesNothingBack)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    const std::vector<uint8_t> reply = gnssPayload({{0, 0x01}, {6, 0x01}});
    runWithReply(&reply);
    EXPECT_EQ(1u, gnssFrames().size());
}

TEST_F(GpsUbloxGalileoTest, BlockCountThatDisagreesWithThePayloadLengthWritesNothingBack)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    std::vector<uint8_t> reply = gnssPayload({{0, 0x01}, {2, 0x01}});
    reply[3] = 5;   // claims 5 blocks, carries 2
    runWithReply(&reply);
    EXPECT_EQ(1u, gnssFrames().size());
}

TEST_F(GpsUbloxGalileoTest, PayloadThatIsNotWholeBlocksWritesNothingBack)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    std::vector<uint8_t> reply = gnssPayload({{2, 0x01}});
    reply.push_back(0x00);   // one stray byte
    runWithReply(&reply);
    EXPECT_EQ(1u, gnssFrames().size());
}

TEST_F(GpsUbloxGalileoTest, UnsolicitedReplyIsIgnored)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    tx.clear();
    feed(ubxFrame(0x06, 0x3E, gnssPayload({{2, 0x01}})));   // no poll is outstanding
    EXPECT_TRUE(tx.empty());
}

// A state change while the poll is outstanding (auto-config switched off, receiver restart) cancels it: a late reply writes nothing.
TEST_F(GpsUbloxGalileoTest, StateChangeDuringThePollCancelsTheWriteBack)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    for (int i = 0; i < 4000 && gpsData.state == 3; i++) {
        gpsInitUblox();
        bool polled = false;
        for (const auto &f : gnssFrames()) {
            polled = polled || f.second == 0;
        }
        if (polled) {
            break;
        }
        testMillis += 300;
    }
    ASSERT_EQ(1u, gnssFrames().size());
    gpsInit();   // every state change goes through gpsSetState()
    tx.clear();
    feed(ubxFrame(0x06, 0x3E, gnssPayload({{2, 0x01}})));
    EXPECT_TRUE(tx.empty());
}

// The setting is switched to ON while the OFF path waits for the poll answer: the fixed frame must start at its first byte.
TEST_F(GpsUbloxGalileoTest, SwitchToOnDuringThePollStartsTheFixedFrameAtByteZero)
{
    gpsConfigMutable()->gps_ublox_use_galileo = false;
    for (int i = 0; i < 4000 && gpsData.state == 3; i++) {
        gpsInitUblox();
        bool polled = false;
        for (const auto &f : gnssFrames()) {
            polled = polled || f.second == 0;
        }
        if (polled) {
            break;
        }
        testMillis += 300;
    }
    ASSERT_EQ(1u, gnssFrames().size());
    gpsConfigMutable()->gps_ublox_use_galileo = true;
    const size_t before = tx.size();
    for (int i = 0; i < 4000 && gpsData.state == 3; i++) {
        gpsInitUblox();
        testMillis += 300;
    }
    const auto frames = gnssFrames();
    ASSERT_EQ(2u, frames.size());
    EXPECT_GE(frames[1].first, before);
    EXPECT_EQ(0x3Cu, frames[1].second);   // a full fixed 60-byte block that starts with its sync bytes
}

class GpsUbloxAckTest : public GpsUbloxConfigTest {
protected:
    // run until the call that enters the message phase; that call sends the first frame, the clock stays at its time
    void toFirstMessageFrame(const char *hw, size_t firstFrameLength, uint8_t firstFrameId) {
        for (int i = 0; i < 4000; i++) {
            gpsInitUblox();
            if (gpsData.messageState == GPS_MESSAGE_STATE_MESSAGES) {
                break;
            }
            testMillis += 300;
            if (!tx.empty() && gpsData.messageState == GPS_MESSAGE_STATE_VERSION && gpsData.platformVersion == UBX_VERSION_UNDEF) {
                feed(ubxFrame(0x0A, 0x04, monVerPayload(hw)));
            }
        }
        ASSERT_EQ(GPS_MESSAGE_STATE_MESSAGES, gpsData.messageState);
        ASSERT_GE(tx.size(), firstFrameLength);
        const size_t at = tx.size() - firstFrameLength;
        EXPECT_EQ(0xB5, tx[at]);
        EXPECT_EQ(0x06, tx[at + 2]);              // CFG
        EXPECT_EQ(firstFrameId, tx[at + 3]);
    }
    size_t grow(uint32_t advanceMs) {
        const size_t before = tx.size();
        testMillis += advanceMs;
        gpsInitUblox();
        return tx.size() - before;
    }
};

TEST_F(GpsUbloxAckTest, NextFrameWaitsForTheAnswerToTheLast)
{
    toFirstMessageFrame("00080000", 11, 0x01);   // M8: CFG-MSG, class 0x06 id 0x01
    EXPECT_EQ(0u, grow(10));
    EXPECT_EQ(0u, grow(100));          // 110 ms after the frame, below the 150 ms limit
}

TEST_F(GpsUbloxAckTest, AckReleasesTheNextFrame)
{
    toFirstMessageFrame("00080000", 11, 0x01);
    feed(ubxFrame(0x05, 0x01, {0x06, 0x01}));
    EXPECT_EQ(11u, grow(1));           // one CFG-MSG frame: 6 + 3 + 2 bytes
}

TEST_F(GpsUbloxAckTest, NackAlsoReleasesTheNextFrame)
{
    toFirstMessageFrame("00080000", 11, 0x01);
    feed(ubxFrame(0x05, 0x00, {0x06, 0x01}));
    EXPECT_EQ(11u, grow(1));
}

TEST_F(GpsUbloxAckTest, SilentReceiverReleasesTheNextFrameAfterTheLimit)
{
    toFirstMessageFrame("00080000", 11, 0x01);
    EXPECT_EQ(0u, grow(149));
    EXPECT_EQ(11u, grow(1));           // 150 ms after the frame
}

TEST_F(GpsUbloxAckTest, M10ValsetFrameIsAnsweredByItsOwnClassAndId)
{
    toFirstMessageFrame("000A0000", 17, 0x8A);   // M10: CFG-VALSET, class 0x06 id 0x8A
    feed(ubxFrame(0x05, 0x01, {0x06, 0x8A}));
    EXPECT_EQ(17u, grow(1));           // 6 + 9 + 2 bytes
}

TEST_F(GpsUbloxAckTest, AnswerForAnotherFrameOrMalformedAnswerDoesNotRelease)
{
    toFirstMessageFrame("00080000", 11, 0x01);
    feed(ubxFrame(0x05, 0x01, {0x06, 0x8A}));         // other id
    feed(ubxFrame(0x05, 0x01, {0x01, 0x01}));         // right id, other class
    feed(ubxFrame(0x05, 0x01, {0x06}));               // payload too short
    feed(ubxFrame(0x05, 0x01, {0x06, 0x01, 0x00}));   // payload too long
    feed(ubxFrame(0x05, 0x02, {0x06, 0x01}));         // not ACK or NACK
    feed(ubxFrame(0x0A, 0x01, {0x06, 0x01}));         // right bytes, other class
    EXPECT_EQ(0u, grow(10));
    std::vector<uint8_t> bad = ubxFrame(0x05, 0x01, {0x06, 0x01});
    bad[bad.size() - 1] ^= 0xFF;                      // bad checksum
    feed(bad);
    EXPECT_EQ(0u, grow(10));
}

TEST_F(GpsUbloxAckTest, ChangeOfGpsStateEndsTheWait)
{
    toFirstMessageFrame("00080000", 11, 0x01);
    EXPECT_EQ(0u, grow(10));                  // still waiting
    gpsInit();                                // gpsSetState: a new connection starts with no frame in flight
    gpsData.state = 3;                        // GPS_CONFIGURE
    gpsData.state_position = 0;
    gpsData.messageState = GPS_MESSAGE_STATE_MESSAGES;
    EXPECT_EQ(11u, grow(1));                  // 11 ms after the old frame, well below the 150 ms limit
}

TEST_F(GpsUbloxTest, NavSvinfoAfterNavSatDropsBackToLegacyTable)
{
    feed(ubxFrame(0x01, 0x35, navSatPayload(32, 32, 1, 3)));
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(3, 3, 7)));
    EXPECT_EQ(3, GPS_numCh);
    for (int i = 3; i < GPS_SV_MAXSATS_M8N; i++) {   // entries of the longer NAV-SAT table are cleared, no stale 255
        EXPECT_EQ(0, GPS_svinfo_chn[i]);
        EXPECT_EQ(0, GPS_svinfo_svid[i]);
        EXPECT_EQ(0, GPS_svinfo_cno[i]);
    }
    feed(ubxFrame(0x01, 0x30, navSvinfoPayload(24, 24, 1)));   // NAV-SVINFO never reports more than 16
    EXPECT_EQ(GPS_SV_MAXSATS_LEGACY, GPS_numCh);
}

// SBAS configuration: CFG-VALSET from M9, UBX-CFG-SBAS before (Betaflight 4.5 and master send the same frames).
class GpsUbloxSbasTest : public GpsUbloxConfigTest {
protected:
    // payload of the first tx frame with this class and id whose first payload bytes start with `lead` (offset 0 = payload start)
    std::vector<uint8_t> findFrame(uint8_t cls, uint8_t id, const std::vector<uint8_t> &lead, size_t leadOffset) const {
        for (size_t i = 0; i + 8 <= tx.size(); i++) {
            if (tx[i] != 0xB5 || tx[i + 1] != 0x62 || tx[i + 2] != cls || tx[i + 3] != id) {
                continue;
            }
            const size_t len = (size_t)tx[i + 4] | ((size_t)tx[i + 5] << 8);
            if (i + 8 + len > tx.size() || len < leadOffset + lead.size()) {
                continue;
            }
            std::vector<uint8_t> p(tx.begin() + i + 6, tx.begin() + i + 6 + len);
            if (std::equal(lead.begin(), lead.end(), p.begin() + leadOffset)) {
                return p;
            }
        }
        return {};
    }
    std::vector<uint8_t> valsetWithTestMode() const { return findFrame(0x06, 0x8A, {0x02, 0x00, 0x36, 0x10}, 4); }
    std::vector<uint8_t> legacySbas() const { return findFrame(0x06, 0x16, {}, 0); }
};

TEST_F(GpsUbloxSbasTest, M10WaasSendsTheFlagsAndTheScanMaskInOneValset)
{
    gpsConfigMutable()->sbasMode = SBAS_WAAS;
    run("000A0000");
    const std::vector<uint8_t> expected = {
        0x00, 0x01, 0x00, 0x00,                     // version 0, layer RAM
        0x02, 0x00, 0x36, 0x10, 0x01,               // CFG-SBAS-USE_TESTMODE = 1
        0x03, 0x00, 0x36, 0x10, 0x01,               // USE_RANGING
        0x04, 0x00, 0x36, 0x10, 0x01,               // USE_DIFFCORR
        0x05, 0x00, 0x36, 0x10, 0x00,               // USE_INTEGRITY = 0, the receiver default
        0x20, 0x00, 0x31, 0x10, 0x01,               // CFG-SIGNAL-SBAS_ENA
        0x05, 0x00, 0x31, 0x10, 0x01,               // CFG-SIGNAL-SBAS_L1CA_ENA
        0x06, 0x00, 0x36, 0x50,                     // PRNSCANMASK (X8): PRN 131, 133, 135, 138 = 0x4A800
        0x00, 0xA8, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    EXPECT_EQ(expected, valsetWithTestMode());
    EXPECT_TRUE(legacySbas().empty());
}

TEST_F(GpsUbloxSbasTest, M10NoneClearsTheTestModeFlagAndTheScanMask)
{
    gpsConfigMutable()->sbasMode = SBAS_NONE;
    run("000A0000");
    const std::vector<uint8_t> p = valsetWithTestMode();
    ASSERT_EQ(kSbasValsetPayloadLength, p.size());
    EXPECT_EQ(0x00, p[8]);                                           // USE_TESTMODE = 0
    EXPECT_EQ(0x00, p[28]);                                          // CFG-SIGNAL-SBAS_ENA = 0: the SBAS signal is off
    EXPECT_EQ(0x00, p[33]);                                          // CFG-SIGNAL-SBAS_L1CA_ENA = 0
    EXPECT_EQ(std::vector<uint8_t>(8, 0), std::vector<uint8_t>(p.end() - 8, p.end()));
}

TEST_F(GpsUbloxSbasTest, M8AutoSendsTheLegacyFrameWithAnEmptyScanMask)
{
    gpsConfigMutable()->sbasMode = SBAS_AUTO;
    run("00080000");
    EXPECT_EQ((std::vector<uint8_t>{0x03, 0x07, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00}), legacySbas());
    EXPECT_TRUE(valsetWithTestMode().empty());
}

TEST_F(GpsUbloxSbasTest, M8EgnosSendsPrn123And126And136)
{
    gpsConfigMutable()->sbasMode = SBAS_EGNOS;
    run("00080000");
    EXPECT_EQ((std::vector<uint8_t>{0x03, 0x07, 0x03, 0x00, 0x48, 0x00, 0x01, 0x00}), legacySbas());
}

TEST_F(GpsUbloxSbasTest, M8NoneKeepsTestModeButClearsTheEnableBit)
{
    gpsConfigMutable()->sbasMode = SBAS_NONE;
    run("00080000");
    EXPECT_EQ((std::vector<uint8_t>{0x02, 0x07, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00}), legacySbas());
}

// NMEA mode with auto config sends the SBAS mode too: the VALSET frame for M9 and later, then the legacy frame for M8 and
// older. A receiver of either generation ignores the frame of the other (the version is not known in NMEA mode).
TEST_F(GpsUbloxSbasTest, NmeaModeSendsTheSbasModeByValsetAndByTheLegacyFrame)
{
    gpsConfigMutable()->sbasMode = SBAS_EGNOS;
    runNmeaInit();
    EXPECT_EQ(4, gpsData.state);                                     // GPS_RECEIVING_DATA
    const std::vector<uint8_t> v = valsetWithTestMode();
    ASSERT_EQ(kSbasValsetPayloadLength, v.size());
    EXPECT_EQ(0x01, v[8]);                                           // USE_TESTMODE = 1
    EXPECT_EQ((std::vector<uint8_t>{0x48, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00}), std::vector<uint8_t>(v.end() - 8, v.end()));  // PRN 123, 126, 136
    EXPECT_EQ((std::vector<uint8_t>{0x03, 0x07, 0x03, 0x00, 0x48, 0x00, 0x01, 0x00}), legacySbas());
}

TEST_F(GpsUbloxSbasTest, NmeaModeSendsNoSbasFrameWithAutoConfigOff)
{
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_OFF;
    gpsConfigMutable()->sbasMode = SBAS_WAAS;
    runNmeaInit();
    EXPECT_TRUE(valsetWithTestMode().empty());
    EXPECT_TRUE(legacySbas().empty());
}

// The SBAS signal keys change the receiver's GNSS configuration: nothing may follow them, and a CFG-GNSS frame (Galileo ON)
// before them cannot switch SBAS back on after NONE.
TEST_F(GpsUbloxSbasTest, M10NoneComesAfterTheGalileoFrame)
{
    gpsConfigMutable()->sbasMode = SBAS_NONE;
    gpsConfigMutable()->gps_ublox_use_galileo = true;
    run("000A0000");
    size_t gnss = tx.size(), sbas = tx.size();
    for (size_t i = 0; i + 8 <= tx.size(); i++) {
        if (tx[i] != 0xB5 || tx[i + 1] != 0x62) continue;
        if (tx[i + 2] == 0x06 && tx[i + 3] == 0x3E && gnss == tx.size()) gnss = i;
        if (tx[i + 2] == 0x06 && tx[i + 3] == 0x8A && i + 10 < tx.size() && tx[i + 6] == 0x00 && tx[i + 7] == 0x01 &&
            tx[i + 10] == 0x02 && tx[i + 11] == 0x00 && tx[i + 12] == 0x36 && tx[i + 13] == 0x10) sbas = i;
    }
    ASSERT_NE(tx.size(), gnss);
    ASSERT_NE(tx.size(), sbas);
    EXPECT_LT(gnss, sbas);
    EXPECT_EQ(sbas + 6 + kSbasValsetPayloadLength + 2, tx.size());      // the SBAS VALSET frame is the last frame sent
}

TEST_F(GpsUbloxSbasTest, NmeaModeSendsTheVersionedVALSETFrameLast)
{
    gpsConfigMutable()->sbasMode = SBAS_WAAS;
    runNmeaInit();
    ASSERT_EQ(4, gpsData.state);
    const std::vector<uint8_t> v = valsetWithTestMode();
    ASSERT_EQ(kSbasValsetPayloadLength, v.size());
    EXPECT_EQ(std::vector<uint8_t>(tx.end() - 2 - kSbasValsetPayloadLength, tx.end() - 2), v);   // the last frame sent, before its checksum
}

// The SBAS signal keys (and the CFG-GNSS frame of Galileo ON) reset the receiver's GNSS subsystem: the next frame waits for the
// ACK and then 0.5 s (M9 and M10 interface descriptions, CFG-SIGNAL group).
// Waits after a frame that changes the GNSS signals (CFG-SIGNAL rule of the M9 and M10 manuals): 0.5 s after the ACK, or
// 0.5 s after the 150 ms ACK timeout when no ACK comes. The slack covers one 10 ms test step, with margin.
static const uint32_t kWaitAfterAckMs = 500;
static const uint32_t kWaitWithoutAckMs = 150 + 500;
static const uint32_t kWaitAfterAckSlackMs = 30;

class GpsUbloxSignalWaitTest : public GpsUbloxSbasTest {
protected:
    // Clock values at which the driver acted: gpsInitUblox() runs at `now`, the clock then advances 10 ms.
    uint32_t galileoDoneAt, sbasSentAt, leftAt, galileoAckAt, sbasAckAt;
    // The version poll is answered as an M10. A delay > 0 makes the receiver ACK that frame that many ms after its last byte.
    void runFine(uint32_t sbasAckDelay = 0, uint32_t galileoAckDelay = 0) {
        galileoDoneAt = sbasSentAt = leftAt = galileoAckAt = sbasAckAt = 0;
        for (int i = 0; i < 2000 && gpsData.state == 3; i++) {
            const uint32_t now = testMillis;
            gpsInitUblox();
            if (gpsData.state != 3) {
                leftAt = now;
            }
            for (size_t k = 0; k + 8 <= tx.size(); k++) {
                if (tx[k] != 0xB5 || tx[k + 1] != 0x62 || tx[k + 2] != 0x06) continue;
                if (!galileoDoneAt && tx[k + 3] == 0x3E && tx[k + 4] == 0x3C && k + 8 + 60 <= tx.size()) galileoDoneAt = now;
                if (!sbasSentAt && tx[k + 3] == 0x8A && tx[k + 4] == kSbasValsetPayloadLength && k + 8 + kSbasValsetPayloadLength <= tx.size()) sbasSentAt = now;
            }
            testMillis += 10;
            if (!tx.empty() && gpsData.messageState == GPS_MESSAGE_STATE_VERSION && gpsData.platformVersion == UBX_VERSION_UNDEF) {
                feed(ubxFrame(0x0A, 0x04, monVerPayload("000A0000")));
            }
            if (galileoAckDelay && galileoDoneAt && !galileoAckAt && testMillis >= galileoDoneAt + galileoAckDelay) {
                feed(ubxFrame(0x05, 0x01, {0x06, 0x3E}));
                galileoAckAt = testMillis;
            }
            if (sbasAckDelay && sbasSentAt && !sbasAckAt && testMillis >= sbasSentAt + sbasAckDelay) {
                feed(ubxFrame(0x05, 0x01, {0x06, 0x8A}));
                sbasAckAt = testMillis;
            }
        }
    }
};

TEST_F(GpsUbloxSignalWaitTest, InitEndsHalfASecondAfterTheSbasSignalKeysWithoutAnAck)
{
    gpsConfigMutable()->sbasMode = SBAS_WAAS;
    runFine();
    ASSERT_NE(3, gpsData.state);                 // init ended
    ASSERT_NE(0u, sbasSentAt);
    EXPECT_GE(leftAt - sbasSentAt, kWaitWithoutAckMs);        // ACK timeout 150 ms + 500 ms
}

TEST_F(GpsUbloxSignalWaitTest, InitEndsHalfASecondAfterTheAck)
{
    gpsConfigMutable()->sbasMode = SBAS_WAAS;
    runFine(100);                                // the ACK arrives 100 ms after the frame, inside the ACK timeout
    ASSERT_NE(3, gpsData.state);
    ASSERT_NE(0u, sbasAckAt);
    EXPECT_GE(leftAt - sbasAckAt, kWaitAfterAckMs);
    EXPECT_LE(leftAt - sbasAckAt, kWaitAfterAckMs + kWaitAfterAckSlackMs);         // measured from the ACK, not from the send time
}

TEST_F(GpsUbloxSignalWaitTest, SbasWaitsHalfASecondAfterTheGalileoFrameWithoutAnAck)
{
    gpsConfigMutable()->sbasMode = SBAS_NONE;
    gpsConfigMutable()->gps_ublox_use_galileo = true;
    runFine();
    ASSERT_NE(3, gpsData.state);
    ASSERT_NE(0u, galileoDoneAt);
    ASSERT_NE(0u, sbasSentAt);
    EXPECT_GE(sbasSentAt - galileoDoneAt, kWaitWithoutAckMs);
}

TEST_F(GpsUbloxSignalWaitTest, SbasWaitsHalfASecondAfterTheGalileoAck)
{
    gpsConfigMutable()->sbasMode = SBAS_NONE;
    gpsConfigMutable()->gps_ublox_use_galileo = true;
    runFine(0, 100);                             // the Galileo frame is ACKed 100 ms after its last byte
    ASSERT_NE(3, gpsData.state);
    ASSERT_NE(0u, galileoAckAt);
    ASSERT_NE(0u, sbasSentAt);
    EXPECT_GE(sbasSentAt - galileoAckAt, kWaitAfterAckMs);
    EXPECT_LE(sbasSentAt - galileoAckAt, kWaitAfterAckMs + kWaitAfterAckSlackMs);
}

TEST_F(GpsUbloxSignalWaitTest, SbasWaitsHalfASecondAfterAGalileoAckThatArrivesBeforeTheNextCall)
{
    gpsConfigMutable()->sbasMode = SBAS_NONE;
    gpsConfigMutable()->gps_ublox_use_galileo = true;
    runFine(0, 10);                              // the ACK is read right after the call that wrote the last byte
    ASSERT_NE(3, gpsData.state);
    ASSERT_NE(0u, galileoAckAt);
    ASSERT_NE(0u, sbasSentAt);
    EXPECT_GE(sbasSentAt - galileoAckAt, kWaitAfterAckMs);
    EXPECT_LE(sbasSentAt - galileoAckAt, kWaitAfterAckMs + kWaitAfterAckSlackMs);  // an ignored ACK would leave 650 ms or more
}
