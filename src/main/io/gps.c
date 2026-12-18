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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#ifdef USE_GPS

#include "build/build_config.h"
#include "build/debug.h"

#include "common/axis.h"
#include "common/gps_conversion.h"
#include "common/maths.h"
#include "common/utils.h"

#include "config/feature.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "drivers/light_led.h"
#include "drivers/time.h"

#include "io/dashboard.h"
#include "io/gps.h"
#include "io/serial.h"

#include "fc/config.h"
#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/pid.h"
#include "flight/gps_rescue.h"

#include "sensors/sensors.h"

#define LOG_ERROR        '?'
#define LOG_IGNORED      '!'
#define LOG_SKIPPED      '>'
#define LOG_NMEA_GGA     'g'
#define LOG_NMEA_RMC     'r'
#define LOG_UBLOX_SOL    'O'
#define LOG_UBLOX_STATUS 'S'
#define LOG_UBLOX_SVINFO 'I'
#define LOG_UBLOX_SAT 'A'
#define LOG_UBLOX_POSLLH 'P'
#define LOG_UBLOX_VELNED 'V'
#define LOG_UBLOX_MONVER 'M'

char gpsPacketLog[GPS_PACKET_LOG_ENTRY_COUNT];
static char *gpsPacketLogChar = gpsPacketLog;
// **********************
// GPS
// **********************
int32_t GPS_home[2];
uint16_t GPS_distanceToHome;        // distance to home point in meters
int16_t GPS_directionToHome;        // direction to home or hol point in degrees
float dTnav;             // Delta Time in milliseconds for navigation computations, updated with every good GPS read
int16_t actual_speed[2] = { 0, 0 };
int16_t nav_takeoff_bearing;
navigationMode_e nav_mode = NAV_MODE_NONE;    // Navigation mode

// moving average filter variables
#define GPS_FILTERING              1    // add a 5 element moving average filter to GPS coordinates, helps eliminate gps noise but adds latency
#ifdef GPS_FILTERING
#define GPS_FILTER_VECTOR_LENGTH 5
static uint8_t GPS_filter_index = 0;
static int32_t GPS_filter[2][GPS_FILTER_VECTOR_LENGTH];
static int32_t GPS_filter_sum[2];
static int32_t GPS_read[2];
static int32_t GPS_filtered[2];
static int32_t GPS_degree[2];   //the lat lon degree without any decimals (lat/10 000 000)
static uint16_t fraction3[2];
#endif

gpsSolutionData_t gpsSol;
uint32_t GPS_packetCount = 0;
uint32_t GPS_svInfoReceivedCount = 0; // SV = Space Vehicle, counter increments each time SV info is received.
uint8_t GPS_update = 0;             // it's a binary toggle to distinct a GPS position update

uint8_t GPS_numCh;                          // Number of channels
uint8_t GPS_svinfo_chn[GPS_SV_MAXSATS_M8N];     // NAV-SAT: gnssId; NAV-SVINFO: channel; NMEA: satellite index
uint8_t GPS_svinfo_svid[GPS_SV_MAXSATS_M8N];    // Satellite ID
uint8_t GPS_svinfo_quality[GPS_SV_MAXSATS_M8N]; // Bitfield Qualtity
uint8_t GPS_svinfo_cno[GPS_SV_MAXSATS_M8N];     // Carrier to Noise Ratio (Signal Strength)

// GPS timeout for wrong baud rate/disconnection/etc in milliseconds (default 2.5second)
#define GPS_TIMEOUT (2500)
// How many entries in gpsInitData array below
#define GPS_INIT_ENTRIES (GPS_BAUDRATE_MAX + 1)
#define GPS_BAUDRATE_CHANGE_DELAY (200)

static serialPort_t *gpsPort;

typedef struct gpsInitData_s {
    uint8_t index;
    uint8_t baudrateIndex; // see baudRate_e
    const char *ubx;
    const char *mtk;
    const char *ubxNmea; // PUBX,41 with the UBX and NMEA output protocols both on, for NMEA mode
} gpsInitData_t;

// NMEA will cycle through these until valid data is received
static const gpsInitData_t gpsInitData[] = {
    { GPS_BAUDRATE_115200,  BAUD_115200, "$PUBX,41,1,0003,0001,115200,0*1E\r\n", "$PMTK251,115200*1F\r\n" , "$PUBX,41,1,0003,0003,115200,0*1C\r\n" },
    { GPS_BAUDRATE_57600,    BAUD_57600, "$PUBX,41,1,0003,0001,57600,0*2D\r\n", "$PMTK251,57600*2C\r\n" , "$PUBX,41,1,0003,0003,57600,0*2F\r\n" },
    { GPS_BAUDRATE_38400,    BAUD_38400, "$PUBX,41,1,0003,0001,38400,0*26\r\n", "$PMTK251,38400*27\r\n" , "$PUBX,41,1,0003,0003,38400,0*24\r\n" },
    { GPS_BAUDRATE_19200,    BAUD_19200, "$PUBX,41,1,0003,0001,19200,0*23\r\n", "$PMTK251,19200*22\r\n" , "$PUBX,41,1,0003,0003,19200,0*21\r\n" },
    // 9600 is not enough for 5Hz updates - leave for compatibility to dumb NMEA that only runs at this speed
    { GPS_BAUDRATE_9600,      BAUD_9600, "$PUBX,41,1,0003,0001,9600,0*16\r\n", "", "$PUBX,41,1,0003,0003,9600,0*14\r\n" }
};

#define GPS_INIT_DATA_ENTRY_COUNT (sizeof(gpsInitData) / sizeof(gpsInitData[0]))

#define DEFAULT_BAUD_RATE_INDEX 0

#ifdef USE_GPS_UBLOX
static const uint8_t ubloxInit[] = {
    //Preprocessor Pedestrian Dynamic Platform Model Option
#if defined(GPS_UBLOX_MODE_PEDESTRIAN)
    0xB5, 0x62, 0x06, 0x24, 0x24, 0x00, 0xFF, 0xFF, 0x03, 0x03, 0x00,           // CFG-NAV5 - Set engine settings
    0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00, 0x05, 0x00, 0xFA, 0x00,           // Collected by resetting a GPS unit to defaults. Changing mode to Pedistrian and
    0xFA, 0x00, 0x64, 0x00, 0x2C, 0x01, 0x00, 0x3C, 0x00, 0x00, 0x00,           // capturing the data from the U-Center binary console.
    0x00, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x17, 0xC2,

    //Preprocessor Airborne_1g Dynamic Platform Model Option
#elif defined(GPS_UBLOX_MODE_AIRBORNE_1G)
    0xB5, 0x62, 0x06, 0x24, 0x24, 0x00, 0xFF, 0xFF, 0x06, 0x03, 0x00,           // CFG-NAV5 - Set engine settings
    0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00, 0x05, 0x00, 0xFA, 0x00,           // Collected by resetting a GPS unit to defaults. Changing mode to Airborne with
    0xFA, 0x00, 0x64, 0x00, 0x2C, 0x01, 0x00, 0x3C, 0x00, 0x00, 0x00,           // <1g acceleration and capturing the data from the U-Center binary console.
    0x00, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1A, 0x28,

    //Default Airborne_4g Dynamic Platform Model
#else
    0xB5, 0x62, 0x06, 0x24, 0x24, 0x00, 0xFF, 0xFF, 0x08, 0x03, 0x00,           // CFG-NAV5 - Set engine settings
    0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00, 0x05, 0x00, 0xFA, 0x00,           // Collected by resetting a GPS unit to defaults. Changing mode to Airborne with
    0xFA, 0x00, 0x64, 0x00, 0x2C, 0x01, 0x00, 0x3C, 0x00, 0x00, 0x00,           // <4g acceleration and capturing the data from the U-Center binary console.
    0x00, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1C, 0x6C,
#endif

    // DISABLE NMEA messages
    0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x05, 0x00, 0xFF, 0x19,           // VGS: Course over ground and Ground speed
    0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x03, 0x00, 0xFD, 0x15,           // GSV: GNSS Satellites in View
    0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x01, 0x00, 0xFB, 0x11,           // GLL: Latitude and longitude, with time of position fix and status
    0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x00, 0x00, 0xFA, 0x0F,           // GGA: Global positioning system fix data
    0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x02, 0x00, 0xFC, 0x13,           // GSA: GNSS DOP and Active Satellites
    0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x04, 0x00, 0xFE, 0x17,           // RMC: Recommended Minimum data

    0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00, 0xDE, 0x6A,             // set rate to 5Hz (measurement period: 200ms, navigation rate: 1 cycle)
};

// UBlox 6 Protocol documentation - GPS.G6-SW-10018-F
// SBAS: M9 and later take CFG-VALSET keys, older receivers the legacy UBX-CFG-SBAS (Betaflight 4.5 and master do the same).
// Keys are CFG-SBAS-* from the u-blox M10 SPG 5.10 interface description (section 4.9.17).
#define UBLOX_CFG_SBAS_USE_TESTMODE_KEY 0x10360002
#define UBLOX_CFG_SBAS_USE_RANGING_KEY  0x10360003
#define UBLOX_CFG_SBAS_USE_DIFFCORR_KEY 0x10360004
#define UBLOX_CFG_SBAS_USE_INTEGRITY_KEY 0x10360005
#define UBLOX_CFG_SBAS_PRNSCANMASK_KEY  0x50360006
#define UBLOX_CFG_SIGNAL_SBAS_ENA_KEY   0x10310020 // M9 and later: the SBAS constellation
#define UBLOX_CFG_SIGNAL_SBAS_L1CA_ENA_KEY 0x10310005
#define UBLOX_SBAS_PRN(prn) (1ULL << ((prn) - 120)) // scan mask bit n is PRN 120 + n
#define UBLOX_SBAS_VALSET_PAYLOAD_LENGTH (4 + 6 * 5 + 12) // header, six one-byte keys, the 8-byte scan mask key
#define UBLOX_SBAS_LEGACY_PAYLOAD_LENGTH 8
#define UBLOX_SBAS_MODE_ENABLED 0x01
#define UBLOX_SBAS_MODE_TEST    0x02
#define UBLOX_SBAS_USAGE_RANGE_DIFFCORR_INTEGRITY 0x07

static uint64_t ubloxSbasScanMask(sbasMode_e mode) {
    switch (mode) {
    case SBAS_EGNOS: return UBLOX_SBAS_PRN(123) | UBLOX_SBAS_PRN(126) | UBLOX_SBAS_PRN(136);
    case SBAS_WAAS:  return UBLOX_SBAS_PRN(131) | UBLOX_SBAS_PRN(133) | UBLOX_SBAS_PRN(135) | UBLOX_SBAS_PRN(138);
    case SBAS_MSAS:  return UBLOX_SBAS_PRN(129) | UBLOX_SBAS_PRN(137);
    case SBAS_GAGAN: return UBLOX_SBAS_PRN(127) | UBLOX_SBAS_PRN(128) | UBLOX_SBAS_PRN(132);
    default:         return 0; // AUTO and NONE: no restriction
    }
}

static uint8_t ubloxPutKey(uint8_t *dst, uint32_t key) {
    for (uint8_t i = 0; i < 4; i++) {
        dst[i] = (uint8_t)(key >> (8 * i));
    }
    return 4;
}

// Fills the SBAS configuration frame for the receiver generation and returns the payload length; the frame id goes in *id.
static uint8_t ubloxBuildSbas(ubloxVersion_e version, sbasMode_e mode, uint8_t *payload, uint8_t *id) {
    const bool on = mode != SBAS_NONE;
    uint8_t n = 0;
    if (version >= UBX_VERSION_M9) {
        *id = 0x8A; // UBX-CFG-VALSET
        payload[n++] = 0x00; // version
        payload[n++] = 0x01; // layer RAM
        payload[n++] = 0x00;
        payload[n++] = 0x00;
        const struct { uint32_t key; uint8_t value; } flags[] = {
            { UBLOX_CFG_SBAS_USE_TESTMODE_KEY, on }, { UBLOX_CFG_SBAS_USE_RANGING_KEY, 1 },
            { UBLOX_CFG_SBAS_USE_DIFFCORR_KEY, 1 }, { UBLOX_CFG_SBAS_USE_INTEGRITY_KEY, 0 }, // integrity stays off: the receiver default
            { UBLOX_CFG_SIGNAL_SBAS_ENA_KEY, on }, { UBLOX_CFG_SIGNAL_SBAS_L1CA_ENA_KEY, on } // NONE turns the SBAS signal off
        };
        for (uint8_t i = 0; i < ARRAYLEN(flags); i++) {
            n += ubloxPutKey(&payload[n], flags[i].key);
            payload[n++] = flags[i].value;
        }
        n += ubloxPutKey(&payload[n], UBLOX_CFG_SBAS_PRNSCANMASK_KEY);
        const uint64_t mask = ubloxSbasScanMask(mode);
        for (uint8_t i = 0; i < 8; i++) {
            payload[n++] = (uint8_t)(mask >> (8 * i));
        }
    } else {
        *id = 0x16; // UBX-CFG-SBAS
        const uint32_t scan = (uint32_t)ubloxSbasScanMask(mode);
        payload[n++] = UBLOX_SBAS_MODE_TEST | (on ? UBLOX_SBAS_MODE_ENABLED : 0);
        payload[n++] = UBLOX_SBAS_USAGE_RANGE_DIFFCORR_INTEGRITY;
        payload[n++] = 3; // maxSBAS
        payload[n++] = 0; // scanmode2
        for (uint8_t i = 0; i < 4; i++) {
            payload[n++] = (uint8_t)(scan >> (8 * i));
        }
    }
    return n;
}

// Remove QZSS and add Galileo (only 3 GNSS systems supported simultaneously)
// Frame captured from uCenter
static const uint8_t ubloxGalileoInit[] = {
    0xB5, 0x62, 0x06, 0x3E, 0x3C,                       // UBX-CGF-GNSS
    0x00, 0x00, 0x20, 0x20, 0x07,                       // GNSS
    0x00, 0x08, 0x10, 0x00, 0x01, 0x00, 0x01, 0x01,     // GPS
    0x01, 0x01, 0x03, 0x00, 0x01, 0x00, 0x01, 0x01,     // SBAS
    0x02, 0x04, 0x08, 0x00, 0x01, 0x00, 0x01, 0x01,     // Galileo
    0x03, 0x08, 0x10, 0x00, 0x00, 0x00, 0x01, 0x01,     // BeiDou
    0x04, 0x00, 0x08, 0x00, 0x00, 0x00, 0x01, 0x03,     // IMES
    0x05, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01, 0x05,     // QZSS
    0x06, 0x08, 0x0E, 0x00, 0x01, 0x00, 0x01, 0x01,     // GLONASS
    0x55, 0x47
};

// hwVersion strings reported by UBX-MON-VER, mapped to a receiver generation.
static const uint32_t ubloxVersionHw[UBX_VERSION_COUNT] = {
    [UBX_VERSION_UNDEF] = ~0,
    [UBX_VERSION_M5] = 0x00040005,
    [UBX_VERSION_M6] = 0x00040007,
    [UBX_VERSION_M7] = 0x00070000,
    [UBX_VERSION_M8] = 0x00080000,
    [UBX_VERSION_M9] = 0x00190000,
    [UBX_VERSION_M10] = 0x000A0000,
};

ubloxVersion_e ubloxParseVersion(const uint32_t version) {
    for (size_t i = 0; i < ARRAYLEN(ubloxVersionHw); ++i) {
        if (version == ubloxVersionHw[i]) {
            return (ubloxVersion_e) i;
        }
    }
    return UBX_VERSION_UNDEF;
}

// hwVersion is eight hexadecimal digits ("000A0000"). Anything else (sign, whitespace, "0x", other characters,
// fewer or more than eight digits, empty) is not a version.
static ubloxVersion_e ubloxParseHwVersion(const char *hwVersion) {
    uint32_t value = 0;
    size_t digits = 0;
    for (; hwVersion[digits] != '\0'; digits++) {
        const char c = hwVersion[digits];
        uint32_t nibble;
        if (c >= '0' && c <= '9') {
            nibble = c - '0';
        } else if (c >= 'A' && c <= 'F') {
            nibble = c - 'A' + 10;
        } else if (c >= 'a' && c <= 'f') {
            nibble = c - 'a' + 10;
        } else {
            return UBX_VERSION_UNDEF;
        }
        if (digits >= 8) {
            return UBX_VERSION_UNDEF;
        }
        value = (value << 4) | nibble;
    }
    return digits == 8 ? ubloxParseVersion(value) : UBX_VERSION_UNDEF;
}

#define UBLOX_RATE_SKIP 0xFF

// NAV message ids sent in this order after the version is known.
static const uint8_t ubloxNavMessages[] = { 0x02, 0x03, 0x12, 0x06, 0x07, 0x30, 0x35 };

// NAV-SOL and NAV-SVINFO exist up to M8, NAV-PVT from M7, NAV-SAT from M8. An unknown receiver gets every message.
// From M9 on NAV-PVT carries position, velocity, fix, DOP, time and satellite count, so POSLLH, STATUS and VELNED are
// off there: PVT (100 bytes per epoch, 500 bytes/s at 5 Hz) plus NAV-SAT every 5 epochs (16 + 12n bytes per second)
// is 516 + 12n bytes/s, within the 960 bytes/s of 9600 baud up to n = 37 satellites (with the legacy trio it was 1036 + 12n).
// M8 keeps SOL with the legacy trio (164 bytes per epoch) and NAV-SAT every 5 epochs: 896 bytes/s with five satellites.
static uint8_t ubloxMessageRate(ubloxVersion_e version, uint8_t msgId) {
    switch (msgId) {
    case 0x06: // NAV-SOL
        return (version != UBX_VERSION_UNDEF && version >= UBX_VERSION_M9) ? UBLOX_RATE_SKIP : 1;
    case 0x07: // NAV-PVT
        return (version == UBX_VERSION_UNDEF || version >= UBX_VERSION_M9) ? 1 : 0;
    case 0x30: // NAV-SVINFO, every 5 epochs
        if (version == UBX_VERSION_UNDEF || version < UBX_VERSION_M8) return 5;
        return version >= UBX_VERSION_M9 ? UBLOX_RATE_SKIP : 0;
    case 0x35: // NAV-SAT, every 5 epochs
        return (version == UBX_VERSION_UNDEF || version >= UBX_VERSION_M8) ? 5 : 0;
    default:   // POSLLH, STATUS, VELNED: NAV-PVT replaces them from M9
        return (version != UBX_VERSION_UNDEF && version >= UBX_VERSION_M9) ? 0 : 1;
    }
}

// M9 and later take message output rates through UBX-CFG-VALSET (the legacy UBX-CFG-MSG is not documented for SPG 5.10).
// Keys are CFG-MSGOUT-UBX_NAV_<msg>_UART1 from the u-blox M10 SPG 5.10 interface description (section 4.9.11).
static uint32_t ubloxValsetKey(uint8_t msgId) {
    switch (msgId) {
    case 0x02: return 0x2091002a; // POSLLH
    case 0x03: return 0x2091001b; // STATUS
    case 0x12: return 0x20910043; // VELNED
    case 0x07: return 0x20910007; // PVT
    case 0x35: return 0x20910016; // SAT
    default:   return 0;
    }
}

// CFG-MSGOUT-NMEA_ID_<sentence>_UART1 keys, sent with value 0 on M9 and later; M5-M8 take the CFG-MSG frames in ubloxInit.
static const uint32_t ubloxNmeaOffKeys[] = {
    0x209100bb, // GGA
    0x209100ca, // GLL
    0x209100c0, // GSA
    0x209100c5, // GSV
    0x209100ac, // RMC
    0x209100b1, // VTG
};

// Power mode, sent last in the message set so a receiver left in a power-save mode by another tool returns to full power.
// M9 and later: CFG-VALSET key CFG-PM-OPERATEMODE (E1, 0 = full power). M8: UBX-CFG-PMS with powerSetupValue 0 (full power).
// M7 and earlier have neither and stay as they are.
#define UBLOX_CFG_PM_OPERATEMODE_KEY 0x20d00001
#define UBLOX_POWER_MODE_FULL 0
#define UBLOX_CFG_PMS_PAYLOAD_LENGTH 8 // version, powerSetupValue, period (U2), onTime (U2), 2 reserved

// A receiver that ran in UBX mode has two things changed in its RAM layer: the UART output protocol is UBX only (the
// PUBX,41 string of gpsInitData, outProto 0001) and the sentences above are switched off. The RAM layer is lost only on a
// power cycle, a hardware reset or a complete controlled software reset (u-blox M10 SPG 5.10 interface description,
// "Configuration"), so NMEA mode first sends PUBX,41 with outProto 0003 (UBX and NMEA; documented for M8 and M10), then turns
// the sentences the parser reads back on: CFG-VALSET for M9 and later (rate 1, the default) and the legacy CFG-MSG for M8
// and earlier. A receiver ignores the string or frame it does not know.
static const uint32_t ubloxNmeaOnKeys[] = {
    0x209100bb, // GGA
    0x209100c0, // GSA
    0x209100c5, // GSV
    0x209100ac, // RMC
};
static const uint8_t ubloxNmeaOnMsgIds[] = { 0x00, 0x02, 0x03, 0x04 }; // NMEA message ids of the same sentences, class 0xF0
// The navigation rate set in UBX mode (5 Hz) also stays in the RAM layer; four sentences per epoch do not fit a 9600 or 19200
// baud link at 5 Hz, so NMEA mode returns the rate to the receiver default of 1 Hz (legacy UBX-CFG-RATE, which M10 maps to
// CFG-RATE-MEAS; the same frame family that ubloxInit uses for 5 Hz).
static const uint8_t ubloxNmeaRatePayload[] = { 0xE8, 0x03, 0x01, 0x00, 0x01, 0x00 }; // measRate 1000 ms, navRate 1, timeRef GPS
// M10 SPG 5.10 has no UBX-CFG-RATE (its legacy-field table maps measRate and navRate to these two keys), so the rate also goes by VALSET.
#define UBLOX_CFG_RATE_MEAS_KEY 0x30210001
#define UBLOX_CFG_RATE_NAV_KEY 0x30210002
#define UBLOX_CFG_VALSET_U2_PAYLOAD_LENGTH 10 // version, layers, 2 reserved, key (U4), value (U2)
#define UBLOX_NMEA_ON_STEP_COUNT (1 + ARRAYLEN(ubloxNmeaOnKeys) + ARRAYLEN(ubloxNmeaOnMsgIds) + 5) // PUBX,41 string, sentence frames, legacy rate, two rate keys, SBAS by VALSET and by the legacy frame

#define UBLOX_CLASS_NAV 0x01
#define UBLOX_CLASS_MON 0x0A
#define UBLOX_MSG_MON_VER 0x04
#define UBLOX_CFG_MSG_PAYLOAD_LENGTH 3
#define UBLOX_CFG_VALSET_PAYLOAD_LENGTH 9 // version, layers, 2 reserved, 4-byte key, 1-byte value
// MON-VER is polled with an empty payload; a receiver answers within about 100 ms.
#define UBLOX_VERSION_POLL_INTERVAL_MS 250
#define UBLOX_VERSION_POLL_COUNT 4

static void ubloxWriteFrame(uint8_t cls, uint8_t id, const uint8_t *payload, uint8_t length);

// Each CFG frame is answered by UBX-ACK-ACK or UBX-ACK-NACK naming its class and id. The configure phase sends the next
// frame after the answer or after UBLOX_ACK_TIMEOUT_MS, so one frame is in flight at a time (as BF does). A NACK or a
// timeout does not stop the configuration: the receiver may lack the message, and BF also goes on.
#define UBLOX_ACK_TIMEOUT_MS 150
static bool ubloxAckWaiting;
static uint8_t ubloxAckClass;
static uint8_t ubloxAckId;
static uint32_t ubloxAckSentMs;
// A frame that changes the GNSS signals resets the receiver's GNSS subsystem: wait for its ACK, then 0.5 s, before the next frame (M9 and M10 interface descriptions, CFG-SIGNAL group)
#define UBLOX_SIGNAL_RESET_MS (UBLOX_ACK_TIMEOUT_MS + 500)
static bool ubloxSignalChangePending;
static uint32_t ubloxSignalChangeMs; // when the frame was sent
static bool ubloxSignalAcked;
static uint32_t ubloxSignalAckMs;    // when its ACK arrived
// True while the next frame must wait: 0.5 s after the ACK, or after the ACK timeout when none came.
static bool ubloxSignalResetWait(void) {
    if (!ubloxSignalChangePending) {
        return false;
    }
    const uint32_t now = millis();
    const bool done = ubloxSignalAcked ? now - ubloxSignalAckMs >= 500 : now - ubloxSignalChangeMs >= UBLOX_SIGNAL_RESET_MS;
    if (done) {
        ubloxSignalChangePending = false;
    }
    return !done;
}
static void ubloxSignalChanged(void) {
    ubloxSignalChangePending = true;
    ubloxSignalAcked = false;
    ubloxSignalChangeMs = millis();
}

// With gps_ublox_use_galileo OFF the receiver's GNSS configuration is read (CFG-GNSS poll) and written back with the
// Galileo enable flag cleared, as BF 4.5 and master do. The reply is acted on only while this poll is outstanding.
#define UBLOX_GNSS_ID_GALILEO 2
#define UBLOX_CFG_GNSS_HEADER_LENGTH 4
#define UBLOX_CFG_GNSS_BLOCK_LENGTH 8
static bool ubloxGnssPollPending;
static bool ubloxGnssPollActive; // the OFF path owns state_position from the poll until the state is left

// Receiver generation the message set was chosen for; a late MON-VER reply does not change it.
static ubloxVersion_e ubloxConfigVersion = UBX_VERSION_UNDEF;

// From M9 NAV-PVT is the only position source; POSLLH, STATUS and VELNED are ignored so one epoch gives one frame.
static bool ubloxPositionFromPvt(void) {
    return ubloxConfigVersion >= UBX_VERSION_M9;
}

// One frame: CFG-VALSET (RAM layer) from M9, CFG-MSG before.
static void ubloxSendMessageRate(ubloxVersion_e version, uint8_t msgId, uint8_t rate) {
    if (version >= UBX_VERSION_M9) {
        const uint32_t key = ubloxValsetKey(msgId);
        const uint8_t payload[UBLOX_CFG_VALSET_PAYLOAD_LENGTH] = {
            0x00, 0x01, 0x00, 0x00, // version 0, layer RAM
            (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16), (uint8_t)(key >> 24), rate
        };
        ubloxWriteFrame(0x06, 0x8A, payload, sizeof(payload));
    } else {
        const uint8_t payload[UBLOX_CFG_MSG_PAYLOAD_LENGTH] = { UBLOX_CLASS_NAV, msgId, rate };
        ubloxWriteFrame(0x06, 0x01, payload, sizeof(payload));
    }
}

// Satellite info is switched off on arming to keep the flight stream small (BF does the same).
static const uint8_t ubloxSatInfoMessages[] = { 0x30, 0x35 };
static uint8_t ubloxSatInfoOffCount;

// One frame per call, only while armed and the transmit buffer is empty; gpsSetState restarts the count.
static void ubloxSatInfoOffWhenArmed(void) {
    if (!ARMING_FLAG(ARMED) || gpsConfig()->autoConfig == GPS_AUTOCONFIG_OFF || !isSerialTransmitBufferEmpty(gpsPort)) {
        return;
    }
    while (ubloxSatInfoOffCount < ARRAYLEN(ubloxSatInfoMessages)) {
        const uint8_t msgId = ubloxSatInfoMessages[ubloxSatInfoOffCount++];
        const uint8_t rate = ubloxMessageRate(ubloxConfigVersion, msgId);
        if (rate != UBLOX_RATE_SKIP && rate != 0) {
            ubloxSendMessageRate(ubloxConfigVersion, msgId, 0);
            return;
        }
    }
}
#endif // USE_GPS_UBLOX

typedef enum {
    GPS_UNKNOWN,
    GPS_INITIALIZING,
    GPS_CHANGE_BAUD,
    GPS_CONFIGURE,
    GPS_RECEIVING_DATA,
    GPS_LOST_COMMUNICATION
} gpsState_e;

gpsData_t gpsData;


PG_REGISTER_WITH_RESET_TEMPLATE(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);

PG_RESET_TEMPLATE(gpsConfig_t, gpsConfig,
                  .provider = GPS_NMEA,
                  .sbasMode = SBAS_AUTO,
                  .autoConfig = GPS_AUTOCONFIG_ON,
                  .autoBaud = GPS_AUTOBAUD_OFF,
                  .gps_ublox_use_galileo = false,
                  .gps_set_home_point_once = true
                 );

static void shiftPacketLog(void) {
    uint32_t i;
    for (i = ARRAYLEN(gpsPacketLog) - 1; i > 0 ; i--) {
        gpsPacketLog[i] = gpsPacketLog[i - 1];
    }
}

static void gpsNewData(uint16_t c);
#ifdef USE_GPS_NMEA
static bool gpsNewFrameNMEA(char c);
#endif
#ifdef USE_GPS_UBLOX
static bool gpsNewFrameUBLOX(uint8_t data);
#endif

// The DOP values and the satellite table belong to the provider that filled them: clear them when the connection is
// (re)initialised and when the provider changes at run time (MSP or CLI), so they do not show under the other provider.
void gpsClearProviderData(void) {
    gpsSol.hdop = 0;
    gpsSol.pdop = 0;
    GPS_numCh = 0;
    memset(GPS_svinfo_chn, 0, sizeof(GPS_svinfo_chn));
    memset(GPS_svinfo_svid, 0, sizeof(GPS_svinfo_svid));
    memset(GPS_svinfo_quality, 0, sizeof(GPS_svinfo_quality));
    memset(GPS_svinfo_cno, 0, sizeof(GPS_svinfo_cno));
}

static void gpsSetState(gpsState_e state) {
    // every state gets a full receive timeout of its own, as in BF (gpsSetState); the configure phase can take longer than GPS_TIMEOUT
    gpsData.lastMessage = millis();
    gpsData.state = state;
    gpsData.state_position = 0;
    gpsData.state_ts = millis();
    gpsData.messageState = GPS_MESSAGE_STATE_IDLE;
    if (state == GPS_INITIALIZING) {
        gpsClearProviderData();
    }
#ifdef USE_GPS_UBLOX
    ubloxSatInfoOffCount = 0;
    ubloxAckWaiting = false;
    ubloxSignalChangePending = false;
    ubloxGnssPollPending = false;
    ubloxGnssPollActive = false;
#endif
}

void gpsInit(void) {
    gpsData.baudrateIndex = 0;
    gpsData.errors = 0;
    gpsData.timeouts = 0;
#ifdef USE_GPS_UBLOX
    gpsData.platformVersion = UBX_VERSION_UNDEF;
    ubloxConfigVersion = UBX_VERSION_UNDEF;
#endif
    memset(gpsPacketLog, 0x00, sizeof(gpsPacketLog));
    // init gpsData structure. if we're not actually enabled, don't bother doing anything else
    gpsSetState(GPS_UNKNOWN);
    gpsData.lastMessage = millis();
    serialPortConfig_t *gpsPortConfig = findSerialPortConfig(FUNCTION_GPS);
    if (!gpsPortConfig) {
        return;
    }
    while (gpsInitData[gpsData.baudrateIndex].baudrateIndex != gpsPortConfig->gps_baudrateIndex) {
        gpsData.baudrateIndex++;
        if (gpsData.baudrateIndex >= GPS_INIT_DATA_ENTRY_COUNT) {
            gpsData.baudrateIndex = DEFAULT_BAUD_RATE_INDEX;
            break;
        }
    }
    portMode_e mode = MODE_RXTX;
#if defined(GPS_NMEA_TX_ONLY)
    if (gpsConfig()->provider == GPS_NMEA) {
        mode &= ~MODE_TX;
    }
#endif
    // no callback - buffer will be consumed in gpsUpdate()
    gpsPort = openSerialPort(gpsPortConfig->identifier, FUNCTION_GPS, NULL, NULL, baudRates[gpsInitData[gpsData.baudrateIndex].baudrateIndex], mode, SERIAL_NOT_INVERTED);
    if (!gpsPort) {
        return;
    }
    // signal GPS "thread" to initialize when it gets to it
    gpsSetState(GPS_INITIALIZING);
}

#ifdef USE_GPS_NMEA
void gpsInitNmea(void) {
#if !defined(GPS_NMEA_TX_ONLY)
    uint32_t now;
#endif
    switch (gpsData.state) {
    case GPS_INITIALIZING:
#if !defined(GPS_NMEA_TX_ONLY)
        now = millis();
        if (now - gpsData.state_ts < 1000) {
            return;
        }
        gpsData.state_ts = now;
        if (gpsData.state_position < 1) {
            serialSetBaudRate(gpsPort, 4800);
            gpsData.state_position++;
        } else if (gpsData.state_position < 2) {
            // print our FIXED init string for the baudrate we want to be at
            serialPrint(gpsPort, "$PSRF100,1,115200,8,1,0*05\r\n");
            gpsData.state_position++;
        } else {
            // we're now (hopefully) at the correct rate, next state will switch to it
            gpsSetState(GPS_CHANGE_BAUD);
        }
        break;
#endif
    case GPS_CHANGE_BAUD:
#if !defined(GPS_NMEA_TX_ONLY)
#ifdef USE_GPS_UBLOX
        // turn NMEA output back on for a u-blox receiver that ran in UBX mode: one step per call, no delay
        if (gpsData.state_position >= 2 && gpsData.state_position < 2 + UBLOX_NMEA_ON_STEP_COUNT) {
            if (gpsConfig()->autoConfig != GPS_AUTOCONFIG_ON) {
                gpsData.state_position = 2 + UBLOX_NMEA_ON_STEP_COUNT;
            } else if (isSerialTransmitBufferEmpty(gpsPort)) {
                const size_t step = gpsData.state_position - 2;
                const size_t frame = step ? step - 1 : 0;
                if (step == 0) {
                    serialPrint(gpsPort, gpsInitData[gpsData.baudrateIndex].ubxNmea); // outProto 0003: UBX and NMEA on UART1
                } else if (frame < ARRAYLEN(ubloxNmeaOnKeys)) {
                    const uint32_t key = ubloxNmeaOnKeys[frame];
                    const uint8_t payload[UBLOX_CFG_VALSET_PAYLOAD_LENGTH] = {
                        0x00, 0x01, 0x00, 0x00, // version 0, layer RAM
                        (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16), (uint8_t)(key >> 24), 1 // 1 = sentence on
                    };
                    ubloxWriteFrame(0x06, 0x8A, payload, sizeof(payload)); // UBX-CFG-VALSET
                } else if (frame == ARRAYLEN(ubloxNmeaOnKeys) + ARRAYLEN(ubloxNmeaOnMsgIds)) {
                    ubloxWriteFrame(0x06, 0x08, ubloxNmeaRatePayload, sizeof(ubloxNmeaRatePayload)); // UBX-CFG-RATE
                } else if (frame > ARRAYLEN(ubloxNmeaOnKeys) + ARRAYLEN(ubloxNmeaOnMsgIds) + 2) {
                    // SBAS mode: the legacy frame for older receivers, then the VALSET frame for M9 and later (last: the signal keys need a pause before any next frame); each ignores the other
                    uint8_t payload[UBLOX_SBAS_VALSET_PAYLOAD_LENGTH];
                    uint8_t id;
                    const bool valset = frame == ARRAYLEN(ubloxNmeaOnKeys) + ARRAYLEN(ubloxNmeaOnMsgIds) + 4;
                    const uint8_t length = ubloxBuildSbas(valset ? UBX_VERSION_M9 : UBX_VERSION_M8, gpsConfig()->sbasMode, payload, &id);
                    ubloxWriteFrame(0x06, id, payload, length);
                } else if (frame > ARRAYLEN(ubloxNmeaOnKeys) + ARRAYLEN(ubloxNmeaOnMsgIds)) {
                    const bool nav = frame == ARRAYLEN(ubloxNmeaOnKeys) + ARRAYLEN(ubloxNmeaOnMsgIds) + 2;
                    const uint32_t key = nav ? UBLOX_CFG_RATE_NAV_KEY : UBLOX_CFG_RATE_MEAS_KEY;
                    const uint8_t payload[UBLOX_CFG_VALSET_U2_PAYLOAD_LENGTH] = {
                        0x00, 0x01, 0x00, 0x00, // version 0, layer RAM
                        (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16), (uint8_t)(key >> 24),
                        nav ? 1 : 0xE8, nav ? 0 : 0x03 // navRate 1, measRate 1000 ms
                    };
                    ubloxWriteFrame(0x06, 0x8A, payload, sizeof(payload)); // UBX-CFG-VALSET
                } else {
                    const uint8_t payload[UBLOX_CFG_MSG_PAYLOAD_LENGTH] = { 0xF0, ubloxNmeaOnMsgIds[frame - ARRAYLEN(ubloxNmeaOnKeys)], 1 };
                    ubloxWriteFrame(0x06, 0x01, payload, sizeof(payload)); // UBX-CFG-MSG
                }
                ubloxAckWaiting = false; // NMEA mode does not read the acknowledgements
                gpsData.state_position++;
            }
            break;
        }
#endif
        now = millis();
        if (now - gpsData.state_ts < 1000) {
            return;
        }
        gpsData.state_ts = now;
        if (gpsData.state_position < 1) {
            serialSetBaudRate(gpsPort, baudRates[gpsInitData[gpsData.baudrateIndex].baudrateIndex]);
            gpsData.state_position++;
        } else if (gpsData.state_position < 2) {
            serialPrint(gpsPort, "$PSRF103,00,6,00,0*23\r\n");
            gpsData.state_position++;
        } else
#else
        {
            serialSetBaudRate(gpsPort, baudRates[gpsInitData[gpsData.baudrateIndex].baudrateIndex]);
        }
#endif
            gpsSetState(GPS_RECEIVING_DATA);
        break;
    }
}
#endif // USE_GPS_NMEA

#ifdef USE_GPS_UBLOX
void gpsInitUblox(void) {
    uint32_t now;
    // UBX will run at the serial port's baudrate, it shouldn't be "autodetected". So here we force it to that rate
    // Wait until GPS transmit buffer is empty
    if (!isSerialTransmitBufferEmpty(gpsPort))
        return;
    switch (gpsData.state) {
    case GPS_INITIALIZING:
        now = millis();
        if (now - gpsData.state_ts < GPS_BAUDRATE_CHANGE_DELAY)
            return;
        if (gpsData.state_position < GPS_INIT_ENTRIES) {
            // try different speed to INIT
            baudRate_e newBaudRateIndex = gpsInitData[gpsData.state_position].baudrateIndex;
            gpsData.state_ts = now;
            if (lookupBaudRateIndex(serialGetBaudRate(gpsPort)) != newBaudRateIndex) {
                // change the rate if needed and wait a little
                serialSetBaudRate(gpsPort, baudRates[newBaudRateIndex]);
                return;
            }
            // print our FIXED init string for the baudrate we want to be at
            serialPrint(gpsPort, gpsInitData[gpsData.baudrateIndex].ubx);
            gpsData.state_position++;
        } else {
            // we're now (hopefully) at the correct rate, next state will switch to it
            gpsSetState(GPS_CHANGE_BAUD);
        }
        break;
    case GPS_CHANGE_BAUD:
        serialSetBaudRate(gpsPort, baudRates[gpsInitData[gpsData.baudrateIndex].baudrateIndex]);
        gpsSetState(GPS_CONFIGURE);
        break;
    case GPS_CONFIGURE:
        // Either use specific config file for GPS or let dynamically upload config
        if ( gpsConfig()->autoConfig == GPS_AUTOCONFIG_OFF ) {
            gpsSetState(GPS_RECEIVING_DATA);
            break;
        }
        if (gpsData.messageState == GPS_MESSAGE_STATE_IDLE) {
            gpsData.messageState++;
        }
        if (gpsData.messageState == GPS_MESSAGE_STATE_INIT) {
            if (gpsData.state_position < sizeof(ubloxInit)) {
                serialWrite(gpsPort, ubloxInit[gpsData.state_position]);
                gpsData.state_position++;
            } else {
                gpsData.state_position = 0;
                gpsData.messageState++;
            }
        }
        if (gpsData.messageState == GPS_MESSAGE_STATE_VERSION) {
            if (gpsData.state_position == 0) {
                gpsData.platformVersion = UBX_VERSION_UNDEF;
            }
            // leave once the receiver answered, or after the last poll had its time to be answered
            if (gpsData.platformVersion != UBX_VERSION_UNDEF || gpsData.state_position > UBLOX_VERSION_POLL_COUNT) {
                // a reply that arrives later must not change the set that is being sent; a silent receiver keeps the
                // generation identified earlier since power-up, so a link interruption does not turn an M10 into "unknown"
                if (gpsData.platformVersion != UBX_VERSION_UNDEF) {
                    ubloxConfigVersion = gpsData.platformVersion;
                }
                gpsData.state_position = 0;
                gpsData.messageState++;
            } else if (gpsData.state_position == 0 || millis() - gpsData.state_ts >= UBLOX_VERSION_POLL_INTERVAL_MS) {
                if (gpsData.state_position < UBLOX_VERSION_POLL_COUNT) {
                    ubloxWriteFrame(UBLOX_CLASS_MON, UBLOX_MSG_MON_VER, NULL, 0);
                }
                gpsData.state_ts = millis();
                gpsData.state_position++;
            }
        }
        if (gpsData.messageState == GPS_MESSAGE_STATE_MESSAGES) {
            if (ubloxAckWaiting) {
                if (millis() - ubloxAckSentMs < UBLOX_ACK_TIMEOUT_MS) {
                    break; // the receiver has not answered the last frame yet
                }
                ubloxAckWaiting = false;
            }
            // one frame per call; a message this receiver generation lacks is skipped
            while (gpsData.state_position < ARRAYLEN(ubloxNavMessages) &&
                   ubloxMessageRate(ubloxConfigVersion, ubloxNavMessages[gpsData.state_position]) == UBLOX_RATE_SKIP) {
                gpsData.state_position++;
            }
            if (gpsData.state_position < ARRAYLEN(ubloxNavMessages)) {
                const uint8_t msgId = ubloxNavMessages[gpsData.state_position];
                const uint8_t rate = ubloxMessageRate(ubloxConfigVersion, msgId);
                ubloxSendMessageRate(ubloxConfigVersion, msgId, rate);
                gpsData.state_position++;
            } else if (ubloxConfigVersion >= UBX_VERSION_M9 &&
                       gpsData.state_position - ARRAYLEN(ubloxNavMessages) < ARRAYLEN(ubloxNmeaOffKeys)) {
                const uint32_t key = ubloxNmeaOffKeys[gpsData.state_position - ARRAYLEN(ubloxNavMessages)];
                const uint8_t payload[UBLOX_CFG_VALSET_PAYLOAD_LENGTH] = {
                    0x00, 0x01, 0x00, 0x00, // version 0, layer RAM
                    (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16), (uint8_t)(key >> 24), 0 // 0 = sentence off
                };
                ubloxWriteFrame(0x06, 0x8A, payload, sizeof(payload));
                gpsData.state_position++;
            } else if (ubloxConfigVersion >= UBX_VERSION_M8 &&
                       gpsData.state_position == ARRAYLEN(ubloxNavMessages) + (ubloxConfigVersion >= UBX_VERSION_M9 ? ARRAYLEN(ubloxNmeaOffKeys) : 0)) {
                if (ubloxConfigVersion >= UBX_VERSION_M9) {
                    const uint32_t key = UBLOX_CFG_PM_OPERATEMODE_KEY;
                    const uint8_t payload[UBLOX_CFG_VALSET_PAYLOAD_LENGTH] = {
                        0x00, 0x01, 0x00, 0x00, // version 0, layer RAM
                        (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16), (uint8_t)(key >> 24), UBLOX_POWER_MODE_FULL
                    };
                    ubloxWriteFrame(0x06, 0x8A, payload, sizeof(payload));
                } else {
                    const uint8_t payload[UBLOX_CFG_PMS_PAYLOAD_LENGTH] = { 0x00, UBLOX_POWER_MODE_FULL, 0, 0, 0, 0, 0, 0 };
                    ubloxWriteFrame(0x06, 0x86, payload, sizeof(payload));
                }
                gpsData.state_position++;
            } else {
                gpsData.state_position = 0;
                gpsData.messageState++;
            }
        }
        if (gpsData.messageState == GPS_MESSAGE_STATE_GALILEO) {
            if (gpsConfig()->gps_ublox_use_galileo) {
                if (ubloxGnssPollActive) {
                    // the setting was switched to ON while the OFF path owned state_position: drop the poll and start the frame at byte 0
                    ubloxGnssPollActive = false;
                    ubloxGnssPollPending = false;
                    ubloxAckWaiting = false;
                    gpsData.state_position = 0;
                }
                serialWrite(gpsPort, ubloxGalileoInit[gpsData.state_position]);
                gpsData.state_position++;
                if (gpsData.state_position == sizeof(ubloxGalileoInit)) {
                    // the raw frame was written byte by byte: register its ACK with the last byte, before the next
                    // gpsUpdate() reads the receiver's answer
                    ubloxAckWaiting = true;
                    ubloxAckClass = 0x06; // UBX-CFG
                    ubloxAckId = 0x3E;    // CFG-GNSS
                    ubloxAckSentMs = millis();
                    ubloxSignalChanged();
                    gpsData.state_position = 0;
                    gpsData.messageState++;
                }
            } else if (gpsData.state_position == 0) {
                ubloxGnssPollActive = true;
                ubloxGnssPollPending = true;
                ubloxWriteFrame(0x06, 0x3E, NULL, 0); // CFG-GNSS poll
                gpsData.state_position = 1;
            } else if (ubloxAckWaiting && millis() - ubloxAckSentMs < UBLOX_ACK_TIMEOUT_MS) {
                break; // the receiver has not answered the poll, or the write-back, yet
            } else {
                ubloxGnssPollActive = false;
                ubloxGnssPollPending = false;
                ubloxAckWaiting = false;
                ubloxSignalChanged(); // the write-back changes the signals; its ACK or timeout has passed
                ubloxSignalAcked = true;
                ubloxSignalAckMs = millis();
                gpsData.state_position = 0;
                gpsData.messageState++;
            }
        }
        if (gpsData.messageState == GPS_MESSAGE_STATE_SBAS) {
            if (ubloxSignalResetWait()) {
                break; // the receiver resets its GNSS subsystem after a signal change
            }
            if (ubloxAckWaiting) {
                if (millis() - ubloxAckSentMs < UBLOX_ACK_TIMEOUT_MS) {
                    break; // the receiver has not answered the last frame yet
                }
                ubloxAckWaiting = false;
            }
            if (gpsData.state_position == 0) {
                uint8_t payload[UBLOX_SBAS_VALSET_PAYLOAD_LENGTH];
                uint8_t id;
                const uint8_t length = ubloxBuildSbas(ubloxConfigVersion, gpsConfig()->sbasMode, payload, &id);
                ubloxWriteFrame(0x06, id, payload, length);
                if (id == 0x8A) {
                    ubloxSignalChanged(); // the signal keys reset the GNSS subsystem
                }
                gpsData.state_position = 1;
            } else {
                gpsData.state_position = 0;
                gpsData.messageState++;
            }
        }
        if (gpsData.messageState >= GPS_MESSAGE_STATE_ENTRY_COUNT) {
            // ublox should be initialised, try receiving
            gpsSetState(GPS_RECEIVING_DATA);
        }
        break;
    }
}
#endif // USE_GPS_UBLOX

void gpsInitHardware(void) {
    switch (gpsConfig()->provider) {
    case GPS_NMEA:
#ifdef USE_GPS_NMEA
        gpsInitNmea();
#endif
        break;
    case GPS_UBLOX:
#ifdef USE_GPS_UBLOX
        gpsInitUblox();
#endif
        break;
    }
}

// Satellites needed for a usable solution: the rescue setting, or the fixed floor in builds without rescue.
uint8_t gnssGetMinSats(void) {
#ifdef USE_GPS_RESCUE
    return gpsRescueConfig()->minSats;
#else
    return GPS_MIN_SAT_COUNT;
#endif
}

// The GPS arming requirement when a rescue is configured: no minimum, a fix with enough satellites, a first arm already done, or the crash-flip switch
bool gpsRescueArmingAllowed(bool crashFlipActive) {
#ifdef USE_GPS_RESCUE
    return !gpsRescueConfig()->minSats || (STATE(GPS_FIX) && gpsSol.numSat >= gnssGetMinSats()) || ARMING_FLAG(WAS_EVER_ARMED) || crashFlipActive;
#else
    UNUSED(crashFlipActive);
    return true;
#endif
}

static void updateGpsIndicator(timeUs_t currentTimeUs) {
    static uint32_t GPSLEDTime;
    if ((int32_t)(currentTimeUs - GPSLEDTime) >= 0 && STATE(GPS_FIX) && (gpsSol.numSat >= gnssGetMinSats())) {
        GPSLEDTime = currentTimeUs + 150000;
        LED1_TOGGLE;
    }
}

// With gps_set_home_point_once off the home point is dropped between arms, with or without a fix.
void GPS_drop_home_while_disarmed(void) {
    if (!ARMING_FLAG(ARMED) && !gpsConfig()->gps_set_home_point_once) {
        DISABLE_STATE(GPS_FIX_HOME);
    }
}

void gpsUpdate(timeUs_t currentTimeUs) {
    static bool providerKnown = false;
    static gpsProvider_e providerInUse;
    if (providerKnown && providerInUse != gpsConfig()->provider) {
        gpsClearProviderData(); // changed at run time by MSP or the CLI
    }
    providerInUse = gpsConfig()->provider;
    providerKnown = true;
    // read out available GPS bytes
    if (gpsPort) {
        while (serialRxBytesWaiting(gpsPort))
            gpsNewData(serialRead(gpsPort));
    }
    switch (gpsData.state) {
    case GPS_UNKNOWN:
        break;
    case GPS_INITIALIZING:
    case GPS_CHANGE_BAUD:
    case GPS_CONFIGURE:
        gpsInitHardware();
        break;
    case GPS_LOST_COMMUNICATION:
        gpsData.timeouts++;
        if (gpsConfig()->autoBaud) {
            // try another rate
            gpsData.baudrateIndex++;
            gpsData.baudrateIndex %= GPS_INIT_ENTRIES;
        }
        gpsData.lastMessage = millis();
        gpsSol.numSat = 0;
        DISABLE_STATE(GPS_FIX);
        gpsSetState(GPS_INITIALIZING);
        break;
    case GPS_RECEIVING_DATA:
        // check for no data/gps timeout/cable disconnection etc
        if (millis() - gpsData.lastMessage > GPS_TIMEOUT) {
            // remove GPS from capability
            sensorsClear(SENSOR_GPS);
            gpsSetState(GPS_LOST_COMMUNICATION);
        }
#ifdef USE_GPS_UBLOX
        else if (gpsConfig()->provider == GPS_UBLOX) {
            ubloxSatInfoOffWhenArmed();
        }
#endif
        break;
    }
    if (sensors(SENSOR_GPS)) {
        updateGpsIndicator(currentTimeUs);
    }
    GPS_drop_home_while_disarmed();
#if defined(USE_GPS_RESCUE)
    if (gpsRescueIsConfigured()) {
        updateGPSRescueState();
    }
#endif
}

static void gpsNewData(uint16_t c) {
    if (!gpsNewFrame(c)) {
        return;
    }
    // new data received and parsed, we're in business
    gpsData.lastLastMessage = gpsData.lastMessage;
    gpsData.lastMessage = millis();
    sensorsSet(SENSOR_GPS);
    if (GPS_update == 1)
        GPS_update = 0;
    else
        GPS_update = 1;
#if 0
    debug[3] = GPS_update;
#endif
    onGpsNewData();
}

bool gpsNewFrame(uint8_t c) {
    switch (gpsConfig()->provider) {
    case GPS_NMEA:          // NMEA
#ifdef USE_GPS_NMEA
        return gpsNewFrameNMEA(c);
#endif
        break;
    case GPS_UBLOX:         // UBX binary
#ifdef USE_GPS_UBLOX
        return gpsNewFrameUBLOX(c);
#endif
        break;
    }
    return false;
}


/* This is a light implementation of a GPS frame decoding
   This should work with most of modern GPS devices configured to output 5 frames.
   It assumes there are some NMEA GGA frames to decode on the serial bus
   Now verifies checksum correctly before applying data

   Here we use only the following data :
     - latitude
     - longitude
     - GPS fix is/is not ok
     - GPS num sat (4 is enough to be +/- reliable)
     // added by Mis
     - GPS altitude (for OSD displaying)
     - GPS speed (for OSD displaying)
*/

#define NO_FRAME   0
#define FRAME_GGA  1
#define FRAME_RMC  2
#define FRAME_GSV  3
#define FRAME_GSA  4

// GGA fix quality alone also reports a 2D fix. GSA field 2 tells 2D from 3D; a receiver that sends no GSA
// for this long is judged by the GGA quality alone.
#define NMEA_FIX_MODE_TIMEOUT_MS 2000
#define NMEA_GSV_SPLIT_SET_TIMEOUT_MS 2000 // a signal ID 0 set is skipped for this long after a non-zero signal ID set
enum {
    NMEA_FIX_MODE_UNKNOWN = 0,
    NMEA_FIX_MODE_NONE,
    NMEA_FIX_MODE_2D,
    NMEA_FIX_MODE_3D
};
static uint8_t nmeaFixMode = NMEA_FIX_MODE_UNKNOWN;
static uint32_t nmeaFixModeTimeMs;


// This code is used for parsing NMEA data

/* Alex optimization
  The latitude or longitude is coded this way in NMEA frames
  dm.f   coded as degrees + minutes + minute decimal
  Where:
    - d can be 1 or more char long. generally: 2 char long for latitude, 3 char long for longitude
    - m is always 2 char long
    - f can be 1 or more char long
  This function converts this format in a unique unsigned long where 1 degree = 10 000 000

  EOS increased the precision here, even if we think that the gps is not precise enough, with 10e5 precision it has 76cm resolution
  with 10e7 it's around 1 cm now. Increasing it further is irrelevant, since even 1cm resolution is unrealistic, however increased
  resolution also increased precision of nav calculations
static uint32_t GPS_coord_to_degrees(char *coordinateString)
{
    char *p = s, *d = s;
    uint8_t min, deg = 0;
    uint16_t frac = 0, mult = 10000;

    while (*p) {                // parse the string until its end
        if (d != s) {
            frac += (*p - '0') * mult;  // calculate only fractional part on up to 5 digits  (d != s condition is true when the . is located)
            mult /= 10;
        }
        if (*p == '.')
            d = p;              // locate '.' char in the string
        p++;
    }
    if (p == s)
        return 0;
    while (s < d - 2) {
        deg *= 10;              // convert degrees : all chars before minutes ; for the first iteration, deg = 0
        deg += *(s++) - '0';
    }
    min = *(d - 1) - '0' + (*(d - 2) - '0') * 10;       // convert minutes : 2 previous char before '.'
    return deg * 10000000UL + (min * 100000UL + frac) * 10UL / 6;
}
*/

// helper functions
#ifdef USE_GPS_NMEA
static uint32_t grab_fields(const char *src, uint8_t mult) {
    // convert string to uint32; keep at most `mult` fractional digits, drop the rest
    uint32_t i;
    uint32_t tmp = 0;
    int isneg = 0;
    bool inFraction = false;
    uint8_t fractionDigits = 0;
    for (i = 0; src[i] != 0; i++) {
        if ((i == 0) && (src[0] == '-')) { // detect negative sign
            isneg = 1;
            continue; // jump to next character if the first one was a negative sign
        }
        if (src[i] == '.') {
            if (mult == 0) {
                break;
            }
            inFraction = true;
            continue;
        }
        if (inFraction) {
            if (fractionDigits >= mult) {
                break;
            }
            fractionDigits++;
        }
        tmp *= 10;
        if (src[i] >= '0' && src[i] <= '9') {
            tmp += src[i] - '0';
        }
    }
    // an omitted fraction digit is zero, so the result keeps the requested scale
    while (fractionDigits++ < mult) {
        tmp *= 10;
    }
    return isneg ? -tmp : tmp;    // handle negative altitudes
}

// NMEA 0183 UTC time hhmmss[.f...] to hhmmssmmm: any count of fraction digits, ".5" is 500 ms.
static uint32_t grab_time(const char *src) {
    uint32_t whole = 0;
    uint32_t millis = 0;
    uint32_t scale = 100;
    const char *p = src;
    for (; *p >= '0' && *p <= '9'; p++) {
        if (p - src >= 6) {
            return 0; // more than hhmmss digits: not a time
        }
        whole = whole * 10 + (*p - '0');
    }
    if (*p == '.') {
        for (p++; *p >= '0' && *p <= '9'; p++) {
            if (scale > 0) {
                millis += (*p - '0') * scale;
                scale /= 10;
            }
        }
    }
    if (*p != 0) {
        return 0; // a character other than a digit or the decimal point: not a time
    }
    return whole * 1000 + millis;
}

#define GGA_FIELD_LAT  (1 << 0)
#define GGA_FIELD_LON  (1 << 1)
#define GGA_FIELD_SATS (1 << 2)
#define GGA_FIELD_HDOP (1 << 3)
#define GGA_FIELD_ALT  (1 << 4)

typedef struct gpsDataNmea_s {
    int32_t latitude;
    int32_t longitude;
    uint8_t numSat;
    bool fixReported;
    uint8_t fixMode;
    int32_t altitude;
    uint16_t speed;
    uint16_t hdop;
    uint16_t pdop;
    uint8_t ggaFields; // GGA fields received in the current sentence (GGA_FIELD_*): only these are published
    uint16_t ground_course;
    uint32_t time;
    uint32_t date;
} gpsDataNmea_t;

// u-blox sends a second set of GSV sentences with signal ID 0 for satellites in view that are not tracked (empty
// strength). Both sets count messages from 1, so storing the second set overwrote the tracked satellites.
// Older receivers use signal ID 0 for all signals: skip it only while a non-zero signal ID set is arriving,
// and only when no satellite in it has a strength (a signal ID 0 sentence with strength is tracked data).
static bool nmeaGsvSkipUntrackedSet(uint8_t param, int satsInMessage, uint32_t lastField, const uint8_t *stageCno, uint32_t *splitSetMs, bool *splitSetSeen)
{
    if (param <= 4 || ((param - 4) % 4) != 1) {
        return false; // no signal ID field in this sentence
    }
    if (lastField != 0) {
        *splitSetMs = millis();
        *splitSetSeen = true;
        return false;
    }
    if (!*splitSetSeen) {
        return false;
    }
    if ((uint32_t)(millis() - *splitSetMs) > NMEA_GSV_SPLIT_SET_TIMEOUT_MS) {
        *splitSetSeen = false; // expired; the unsigned difference stays valid across a millis() wrap
        return false;
    }
    for (int i = 0; i < satsInMessage; i++) {
        if (stageCno[i] != 0) {
            return false;
        }
    }
    return true;
}

static bool gpsNewFrameNMEA(char c) {
    static gpsDataNmea_t gps_Msg;
    uint8_t frameOK = 0;
    static uint8_t param = 0, offset = 0, parity = 0;
    static char string[16];
    static uint8_t checksum_param, gps_frame = NO_FRAME;
    static bool inSentence = false; // set by '$', cleared at a line end: bytes outside a sentence are ignored
    static uint8_t svMessageNum = 0, svStageNumCh = 0;
    static uint32_t svLastField = 0, svSplitSetMs = 0;
    static bool svSplitSetSeen = false;
    static uint8_t svStageSvid[4], svStageCno[4];
    uint8_t svPacketIdx = 0, svSatParam = 0;
    if (!inSentence && c != '$') {
        return false;
    }
    switch (c) {
    case '$':
        inSentence = true;
        param = 0;
        offset = 0;
        parity = 0;
        checksum_param = 0; // a sentence cut after '*' must not carry its checksum phase or frame type into the next one
        gps_frame = NO_FRAME;
        break;
    case ',':
    case '*':
        if (checksum_param) {
            // a delimiter after the checksum star: the sentence is malformed, drop its frame type
            gps_frame = NO_FRAME;
            offset = 0;
            break;
        }
        string[offset] = 0;
        if (param == 0) {       //frame identification
            gps_frame = NO_FRAME;
            // Sentence ID is a two-letter talker (GP, GN, GL, GA, BD ...) plus a three-letter type.
            // A leading 'P' marks a proprietary sentence (for example PGRMC), not a talker.
            if (offset == 5 && string[0] >= 'A' && string[0] <= 'Z' && string[0] != 'P' && string[1] >= 'A' && string[1] <= 'Z') {
                if (strcmp(&string[2], "GGA") == 0) {
                    gps_frame = FRAME_GGA;
                    // a sentence that ends before a field publishes only the fields it carried: not the value an earlier,
                    // cut sentence staged, and not a 0 for a field it did not send
                    gps_Msg.ggaFields = 0;
                } else if (strcmp(&string[2], "RMC") == 0)
                    gps_frame = FRAME_RMC;
                else if (strcmp(&string[2], "GSA") == 0) {
                    gps_frame = FRAME_GSA;
                    gps_Msg.pdop = 0; // a sentence without the PDOP field must not publish the value of an earlier one
                }
                // GSV stays GP only: the satellite arrays hold one constellation.
                else if (strcmp(&string[2], "GSV") == 0 && string[0] == 'G' && string[1] == 'P')
                    gps_frame = FRAME_GSV;
            }
            // A sentence that ends before its fix field must not reuse the last sentence's value.
            gps_Msg.fixReported = false;
            gps_Msg.fixMode = NMEA_FIX_MODE_UNKNOWN;
            svMessageNum = 0;
            svStageNumCh = 0;
            svLastField = 0;
            memset(svStageSvid, 0, sizeof(svStageSvid));
            memset(svStageCno, 0, sizeof(svStageCno));
        }
        switch (gps_frame) {
        case FRAME_GGA:        //************* GPGGA FRAME parsing
            switch (param) {
            //          case 1:             // Time information
            //              break;
            case 2:
                gps_Msg.latitude = GPS_coord_to_degrees(string);
                gps_Msg.ggaFields |= GGA_FIELD_LAT;
                break;
            case 3:
                if (string[0] == 'S')
                    gps_Msg.latitude *= -1;
                break;
            case 4:
                gps_Msg.longitude = GPS_coord_to_degrees(string);
                gps_Msg.ggaFields |= GGA_FIELD_LON;
                break;
            case 5:
                if (string[0] == 'W')
                    gps_Msg.longitude *= -1;
                break;
            case 6:
                gps_Msg.fixReported = offset == 1 && string[0] > '0' && string[0] <= '9'; // one digit 1-9 only; applied after the checksum passes
                break;
            case 7:
                gps_Msg.numSat = grab_fields(string, 0);
                gps_Msg.ggaFields |= GGA_FIELD_SATS;
                break;
            case 8:
                gps_Msg.hdop = grab_fields(string, 2);          // hdop in hundredths
                gps_Msg.ggaFields |= GGA_FIELD_HDOP;
                break;
            case 9:
                gps_Msg.altitude = grab_fields(string, 1) * 10;     // altitude in centimeters. Note: NMEA delivers altitude with 1 or 3 decimals. It's safer to cut at 0.1m and multiply by 10
                gps_Msg.ggaFields |= GGA_FIELD_ALT;
                break;
            }
            break;
        case FRAME_RMC:        //************* GPRMC FRAME parsing
            switch (param) {
            case 1:
                gps_Msg.time = grab_time(string); // UTC time hhmmss.sss in milliseconds
                break;
            case 7:
                gps_Msg.speed = ((grab_fields(string, 1) * 5144L) / 1000L);    // speed in cm/s added by Mis
                break;
            case 8:
                gps_Msg.ground_course = (grab_fields(string, 1));      // ground course deg * 10
                break;
            case 9:
                gps_Msg.date = grab_fields(string, 0); // date dd/mm/yy
                break;
            }
            break;
        case FRAME_GSA:
            if (param == 2) {
                // One digit 1 to 3; anything else leaves the mode unknown.
                bool valid = string[0] >= '1' && string[0] <= '3' && string[1] == 0;
                gps_Msg.fixMode = valid ? string[0] - '0' : NMEA_FIX_MODE_UNKNOWN;
            } else if (param == 15) {
                gps_Msg.pdop = grab_fields(string, 2); // PDOP in hundredths
            }
            break;
        case FRAME_GSV:
            // Values are staged and stored only after the checksum passes (see the checksum switch below).
            switch (param) {
            /*case 1:
                  // Total number of messages of this type in this cycle
                  break; */
            case 2:
                // Message number
                svMessageNum = grab_fields(string, 0);
                break;
            case 3:
                // Total number of SVs visible
                svStageNumCh = MIN(grab_fields(string, 0), (uint32_t)GPS_SV_MAXSATS_LEGACY); // MSP_GPSSVINFO reads GPS_numCh array entries
                break;
            }
            if (param < 4)
                break;
            svLastField = grab_fields(string, 0); // the last field of the sentence may be the NMEA 4.10 signal ID
            svPacketIdx = (param - 4) / 4 + 1; // satellite number in packet, 1-4
            if (svPacketIdx > 4)
                break; // NMEA 4.10 and later: signal ID after the satellites, not a satellite field
            svSatParam  = param - 3 - (4 * (svPacketIdx - 1)); // parameter number for satellite
            switch (svSatParam) {
            case 1:
                // SV PRN number
                svStageSvid[svPacketIdx - 1] = grab_fields(string, 0);
                break;
            /*case 2:
                  // Elevation, in degrees, 90 maximum
                  break;
              case 3:
                  // Azimuth, degrees from True North, 000 through 359
                  break; */
            case 4:
                // SNR, 00 through 99 dB (null when not tracking)
                svStageCno[svPacketIdx - 1] = grab_fields(string, 0);
                break;
            }
            break;
        }
        param++;
        offset = 0;
        if (c == '*')
            checksum_param = 1;
        else
            parity ^= c;
        break;
    case '\r':
    case '\n':
        if (checksum_param) {   //parity checksum
            shiftPacketLog();
            // exactly two hex digits must follow the '*': a sentence cut after it would otherwise read the last field as the checksum
            uint8_t checksum = 0;
            bool checksumDigits = offset == 2;
            for (uint8_t digit = 0; digit < 2; digit++) {
                const char d = string[digit];
                checksum <<= 4;
                if (d >= '0' && d <= '9') {
                    checksum |= d - '0';
                } else if (d >= 'A' && d <= 'F') {
                    checksum |= d - 'A' + 10;
                } else {
                    checksumDigits = false;
                }
            }
            if (checksumDigits && checksum == parity) {
                *gpsPacketLogChar = LOG_IGNORED;
                GPS_packetCount++;
                switch (gps_frame) {
                case FRAME_GGA:
                    *gpsPacketLogChar = LOG_NMEA_GGA;
                    frameOK = 1;
                    if (cmp32(millis(), nmeaFixModeTimeMs) > NMEA_FIX_MODE_TIMEOUT_MS) {
                        nmeaFixMode = NMEA_FIX_MODE_UNKNOWN;
                        gpsSol.pdop = 0; // GSA data is stale: stop reporting its PDOP
                    }
                    if (gps_Msg.fixReported && (nmeaFixMode == NMEA_FIX_MODE_UNKNOWN || nmeaFixMode == NMEA_FIX_MODE_3D)) {
                        ENABLE_STATE(GPS_FIX);
                    } else {
                        DISABLE_STATE(GPS_FIX);
                    }
                    if (STATE(GPS_FIX)) {
                        if (gps_Msg.ggaFields & GGA_FIELD_LAT) gpsSol.llh.lat = gps_Msg.latitude;
                        if (gps_Msg.ggaFields & GGA_FIELD_LON) gpsSol.llh.lon = gps_Msg.longitude;
                        if (gps_Msg.ggaFields & GGA_FIELD_SATS) gpsSol.numSat = gps_Msg.numSat;
                        if (gps_Msg.ggaFields & GGA_FIELD_ALT) gpsSol.llh.alt = gps_Msg.altitude;
                        if (gps_Msg.ggaFields & GGA_FIELD_HDOP) gpsSol.hdop = gps_Msg.hdop;
                    }
                    break;
                case FRAME_GSV: {
                    // param is one past the last field. Fields 4 to 3+4n hold n satellites; a field after them is the signal ID.
                    int satsInMessage = (param > 4) ? MIN((param - 4) / 4, 4) : 0;
                    if (nmeaGsvSkipUntrackedSet(param, satsInMessage, svLastField, svStageCno, &svSplitSetMs, &svSplitSetSeen)) {
                        break;
                    }
                    for (int i = 0; i < satsInMessage; i++) {
                        int slot = 4 * ((int)svMessageNum - 1) + i;
                        if (svMessageNum < 1 || slot >= GPS_SV_MAXSATS_LEGACY)
                            break;
                        GPS_svinfo_chn[slot] = slot + 1;
                        GPS_svinfo_svid[slot] = svStageSvid[i];
                        GPS_svinfo_cno[slot] = svStageCno[i];
                        GPS_svinfo_quality[slot] = 0; // only used by ublox
                    }
                    GPS_numCh = svStageNumCh;
                    // entries beyond the satellite count are stale: consumers read the arrays directly
                    for (int slot = GPS_numCh; slot < GPS_SV_MAXSATS_M8N; slot++) {
                        GPS_svinfo_chn[slot] = 0;
                        GPS_svinfo_svid[slot] = 0;
                        GPS_svinfo_quality[slot] = 0;
                        GPS_svinfo_cno[slot] = 0;
                    }
                    GPS_svInfoReceivedCount++;
                    break;
                }
                case FRAME_GSA:
                    nmeaFixMode = gps_Msg.fixMode;
                    nmeaFixModeTimeMs = millis();
                    gpsSol.pdop = gps_Msg.pdop;
                    break;
                case FRAME_RMC:
                    *gpsPacketLogChar = LOG_NMEA_RMC;
                    gpsSol.groundSpeed = gps_Msg.speed;
                    gpsSol.groundCourse = gps_Msg.ground_course;
#ifdef USE_RTC_TIME
                    // This check will miss 00:00:00.00, but we shouldn't care - next report will be valid
                    if(!rtcHasTime() && gps_Msg.date != 0 && gps_Msg.time != 0) {
                        dateTime_t temp_time;
                        temp_time.year = (gps_Msg.date % 100) + 2000;
                        temp_time.month = (gps_Msg.date / 100) % 100;
                        temp_time.day = (gps_Msg.date / 10000) % 100;
                        temp_time.hours = (gps_Msg.time / 10000000) % 100;
                        temp_time.minutes = (gps_Msg.time / 100000) % 100;
                        temp_time.seconds = (gps_Msg.time / 1000) % 100;
                        temp_time.millis = gps_Msg.time % 1000;
                        rtcSetDateTime(&temp_time);
                    }
#endif
                    break;
                } // end switch
            } else {
                *gpsPacketLogChar = LOG_ERROR;
            }
        }
        checksum_param = 0;
        gps_frame = NO_FRAME; // a line end finishes the sentence: nothing after it may complete it
        inSentence = false;
        break;
    default:
        if (offset < 15)
            string[offset++] = c;
        if (!checksum_param)
            parity ^= c;
    }
    return frameOK;
}
#endif // USE_GPS_NMEA

#ifdef USE_GPS_UBLOX
// UBX support
typedef struct {
    uint8_t preamble1;
    uint8_t preamble2;
    uint8_t msg_class;
    uint8_t msg_id;
    uint16_t length;
} ubx_header;

typedef struct {
    uint32_t time;              // GPS msToW
    int32_t longitude;
    int32_t latitude;
    int32_t altitude_ellipsoid;
    int32_t altitude_msl;
    uint32_t horizontal_accuracy;
    uint32_t vertical_accuracy;
} ubx_nav_posllh;

typedef struct {
    uint32_t time;              // GPS msToW
    uint8_t fix_type;
    uint8_t fix_status;
    uint8_t differential_status;
    uint8_t res;
    uint32_t time_to_first_fix;
    uint32_t uptime;            // milliseconds
} ubx_nav_status;

typedef struct {
    uint32_t time;
    int32_t time_nsec;
    int16_t week;
    uint8_t fix_type;
    uint8_t fix_status;
    int32_t ecef_x;
    int32_t ecef_y;
    int32_t ecef_z;
    uint32_t position_accuracy_3d;
    int32_t ecef_x_velocity;
    int32_t ecef_y_velocity;
    int32_t ecef_z_velocity;
    uint32_t speed_accuracy;
    uint16_t position_DOP;
    uint8_t res;
    uint8_t satellites;
    uint32_t res2;
} ubx_nav_solution;

typedef struct {
    uint32_t time;              // GPS msToW
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t min;
    uint8_t sec;
    uint8_t valid;
    uint32_t time_accuracy;
    int32_t nano;
    uint8_t fix_type;
    uint8_t flags;
    uint8_t flags2;
    uint8_t satellites;
    int32_t longitude;
    int32_t latitude;
    int32_t altitude_ellipsoid;
    int32_t altitude_msl;
    uint32_t horizontal_accuracy;
    uint32_t vertical_accuracy;
    int32_t ned_north;
    int32_t ned_east;
    int32_t ned_down;
    int32_t ground_speed;
    int32_t heading_motion;
    uint32_t speed_accuracy;
    uint32_t heading_accuracy;
    uint16_t position_DOP;
    uint8_t res[6];
    int32_t heading_vehicle;
    int16_t magnetic_declination;
    uint16_t magnetic_accuracy;
} ubx_nav_pvt;

STATIC_ASSERT(sizeof(ubx_nav_pvt) == 92, ubx_nav_pvt_size_must_match_payload);
STATIC_ASSERT(offsetof(ubx_nav_pvt, satellites) == 23, ubx_nav_pvt_numSV_offset);
STATIC_ASSERT(offsetof(ubx_nav_pvt, position_DOP) == 76, ubx_nav_pvt_pDOP_offset);

// u-blox 7 sends an 84-byte NAV-PVT, M8 and later 92; both carry numSV and pDOP at the same offsets.
#define UBX_NAV_PVT_MIN_LENGTH (offsetof(ubx_nav_pvt, position_DOP) + sizeof(uint16_t))

typedef struct {
    uint32_t time;              // GPS msToW
    int32_t ned_north;
    int32_t ned_east;
    int32_t ned_down;
    uint32_t speed_3d;
    uint32_t speed_2d;
    int32_t heading_2d;
    uint32_t speed_accuracy;
    uint32_t heading_accuracy;
} ubx_nav_velned;

// The NAV messages below are fixed size. A checksum-valid shorter frame would leave the rest of the buffer from an earlier message.
STATIC_ASSERT(sizeof(ubx_nav_posllh) == 28, ubx_nav_posllh_size_must_match_payload);
STATIC_ASSERT(sizeof(ubx_nav_status) == 16, ubx_nav_status_size_must_match_payload);
STATIC_ASSERT(sizeof(ubx_nav_solution) == 52, ubx_nav_solution_size_must_match_payload);
STATIC_ASSERT(sizeof(ubx_nav_velned) == 36, ubx_nav_velned_size_must_match_payload);

typedef struct {
    uint8_t chn;                // Channel number, 255 for SVx not assigned to channel
    uint8_t svid;               // Satellite ID
    uint8_t flags;              // Bitmask
    uint8_t quality;            // Bitfield
    uint8_t cno;                // Carrier to Noise Ratio (Signal Strength) // dbHz, 0-55.
    uint8_t elev;               // Elevation in integer degrees
    int16_t azim;               // Azimuth in integer degrees
    int32_t prRes;              // Pseudo range residual in centimetres
} ubx_nav_svinfo_channel;

typedef struct {
    uint32_t time;              // GPS Millisecond time of week
    uint8_t numCh;              // Number of channels
    uint8_t globalFlags;        // Bitmask, Chip hardware generation 0:Antaris, 1:u-blox 5, 2:u-blox 6
    uint16_t reserved2;         // Reserved
    ubx_nav_svinfo_channel channel[16];         // 16 satellites * 12 byte
} ubx_nav_svinfo;

#define UBX_NAV_SVINFO_HEADER_SIZE 8
#define UBX_NAV_SVINFO_CHANNEL_SIZE 12

STATIC_ASSERT(sizeof(ubx_nav_svinfo_channel) == UBX_NAV_SVINFO_CHANNEL_SIZE, ubx_nav_svinfo_channel_size_must_match_spec);
STATIC_ASSERT(offsetof(ubx_nav_svinfo, channel) == UBX_NAV_SVINFO_HEADER_SIZE, ubx_nav_svinfo_header_size);

typedef struct {
    uint8_t gnssId;
    uint8_t svId;
    uint8_t cno;                // Carrier to Noise Ratio (Signal Strength) // dbHz, 0-55.
    int8_t elev;                // Elevation in integer degrees
    int16_t azim;               // Azimuth in integer degrees
    int16_t prRes;              // Pseudo range residual in 0.1 metres
    uint32_t flags;             // bits 0-2 quality indicator, bit 3 svUsed, bits 4-5 health
} ubx_nav_sat_sv;

typedef struct {
    uint32_t time;              // GPS Millisecond time of week
    uint8_t version;
    uint8_t numSvs;             // Number of satellites in the message
    uint16_t reserved;
    ubx_nav_sat_sv sv[GPS_SV_MAXSATS_M8N]; // the message may carry more; only the first GPS_SV_MAXSATS_M8N are kept
} ubx_nav_sat;

#define UBX_NAV_SAT_HEADER_SIZE 8
#define UBX_NAV_SAT_SV_SIZE 12

STATIC_ASSERT(sizeof(ubx_nav_sat_sv) == UBX_NAV_SAT_SV_SIZE, ubx_nav_sat_sv_size_must_match_spec);
STATIC_ASSERT(offsetof(ubx_nav_sat_sv, cno) == 2, ubx_nav_sat_sv_cno_offset);
STATIC_ASSERT(offsetof(ubx_nav_sat_sv, flags) == 8, ubx_nav_sat_sv_flags_offset);
STATIC_ASSERT(offsetof(ubx_nav_sat, numSvs) == 5, ubx_nav_sat_numSvs_offset);
STATIC_ASSERT(offsetof(ubx_nav_sat, sv) == UBX_NAV_SAT_HEADER_SIZE, ubx_nav_sat_header_size);

// UBX-MON-VER: swVersion[30], hwVersion[10], then 30-byte extension strings.
typedef struct {
    char swVersion[30];
    char hwVersion[10];
} ubx_mon_ver;

#define UBX_MON_VER_MIN_LENGTH sizeof(ubx_mon_ver)

STATIC_ASSERT(offsetof(ubx_mon_ver, hwVersion) == 30, ubx_mon_ver_hwVersion_offset);

enum {
    PREAMBLE1 = 0xb5,
    PREAMBLE2 = 0x62,
    CLASS_NAV = 0x01,
    CLASS_ACK = 0x05,
    CLASS_CFG = 0x06,
    MSG_ACK_NACK = 0x00,
    MSG_ACK_ACK = 0x01,
    MSG_POSLLH = 0x2,
    MSG_STATUS = 0x3,
    MSG_SOL = 0x6,
    MSG_PVT = 0x7,
    MSG_VELNED = 0x12,
    MSG_SVINFO = 0x30,
    MSG_SAT = 0x35,
    MSG_CFG_PRT = 0x00,
    MSG_CFG_GNSS = 0x3E,
    MSG_CFG_RATE = 0x08,
    MSG_CFG_SET_RATE = 0x01,
    MSG_CFG_NAV_SETTINGS = 0x24
} ubx_protocol_bytes;

enum {
    FIX_NONE = 0,
    FIX_DEAD_RECKONING = 1,
    FIX_2D = 2,
    FIX_3D = 3,
    FIX_GPS_DEAD_RECKONING = 4,
    FIX_TIME = 5
} ubs_nav_fix_type;

enum {
    NAV_STATUS_FIX_VALID = 1,
    NAV_STATUS_TIME_WEEK_VALID = 4,
    NAV_STATUS_TIME_SECOND_VALID = 8
} ubx_nav_status_bits;

// Packet checksum accumulators
static uint8_t _ck_a;
static uint8_t _ck_b;

// State machine state
static bool _skip_packet;
static uint8_t _step;
static uint8_t _msg_id;
static uint16_t _payload_length;
static uint16_t _payload_counter;

static bool next_fix;
static uint8_t _class;

// do we have new position information?
static bool _new_position;

// do we have new speed information?
static bool _new_speed;

// Example packet sizes from UBlox u-center from a Glonass capable GPS receiver.
//15:17:55  R -> UBX NAV-STATUS,  Size  24,  'Navigation Status'
//15:17:55  R -> UBX NAV-POSLLH,  Size  36,  'Geodetic Position'
//15:17:55  R -> UBX NAV-VELNED,  Size  44,  'Velocity in WGS 84'
//15:17:55  R -> UBX NAV-CLOCK,  Size  28,  'Clock Status'
//15:17:55  R -> UBX NAV-AOPSTATUS,  Size  24,  'AOP Status'
//15:17:55  R -> UBX 03-09,  Size 208,  'Unknown'
//15:17:55  R -> UBX 03-10,  Size 336,  'Unknown'
//15:17:55  R -> UBX NAV-SOL,  Size  60,  'Navigation Solution'
//15:17:55  R -> UBX NAV,  Size 100,  'Navigation'
//15:17:55  R -> UBX NAV-SVINFO,  Size 328,  'Satellite Status and Information'

// the largest payload we keep is NAV-SAT with GPS_SV_MAXSATS_M8N entries: 8 + 12 * 32 (NAV-SVINFO is 8 + 12 * numCh)
#define UBLOX_PAYLOAD_SIZE (8 + 12 * GPS_SV_MAXSATS_M8N)


// Receive buffer
static union {
    ubx_nav_posllh posllh;
    ubx_nav_status status;
    ubx_nav_solution solution;
    ubx_nav_pvt pvt;
    ubx_nav_velned velned;
    ubx_nav_svinfo svinfo;
    ubx_nav_sat sat;
    ubx_mon_ver monver;
    uint8_t bytes[UBLOX_PAYLOAD_SIZE];
} _buffer;

void _update_checksum(uint8_t *data, uint8_t len, uint8_t *ck_a, uint8_t *ck_b) {
    while (len--) {
        *ck_a += *data;
        *ck_b += *ck_a;
        data++;
    }
}

// Writes one UBX frame: sync chars, class, id, length, payload, Fletcher-8 checksum.
static void ubloxWriteFrame(uint8_t cls, uint8_t id, const uint8_t *payload, uint8_t length) {
    const uint8_t header[4] = { cls, id, length, 0 };
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    _update_checksum((uint8_t *)header, sizeof(header), &ck_a, &ck_b);
    if (length) {
        _update_checksum((uint8_t *)payload, length, &ck_a, &ck_b);
    }
    serialWrite(gpsPort, PREAMBLE1);
    serialWrite(gpsPort, PREAMBLE2);
    for (uint8_t i = 0; i < sizeof(header); i++) {
        serialWrite(gpsPort, header[i]);
    }
    for (uint8_t i = 0; i < length; i++) {
        serialWrite(gpsPort, payload[i]);
    }
    serialWrite(gpsPort, ck_a);
    serialWrite(gpsPort, ck_b);
    if (cls == CLASS_CFG) {
        ubloxAckWaiting = true;
        ubloxAckClass = cls;
        ubloxAckId = id;
        ubloxAckSentMs = millis();
    }
}


// Answer to the CFG-GNSS poll: clear the Galileo enable flag and send the block back. Every other byte is returned
// unchanged. Nothing is sent when the layout is not as documented or when Galileo is already off.
static void ubloxClearGalileoInReply(void) {
    if (!ubloxGnssPollPending) {
        return;
    }
    ubloxGnssPollPending = false;
    ubloxAckWaiting = false; // the poll is answered; the write-back sets the wait again
    const uint16_t length = _payload_length;
    if (length < UBLOX_CFG_GNSS_HEADER_LENGTH || length > UBLOX_PAYLOAD_SIZE ||
        (length - UBLOX_CFG_GNSS_HEADER_LENGTH) % UBLOX_CFG_GNSS_BLOCK_LENGTH != 0 ||
        _buffer.bytes[3] != (length - UBLOX_CFG_GNSS_HEADER_LENGTH) / UBLOX_CFG_GNSS_BLOCK_LENGTH) {
        return;
    }
    bool changed = false;
    for (uint16_t offset = UBLOX_CFG_GNSS_HEADER_LENGTH; offset < length; offset += UBLOX_CFG_GNSS_BLOCK_LENGTH) {
        // block: gnssId, resTrkCh, maxTrkCh, reserved, flags (U32 little endian; bit 0 = enable)
        if (_buffer.bytes[offset] == UBLOX_GNSS_ID_GALILEO && (_buffer.bytes[offset + 4] & 0x01)) {
            _buffer.bytes[offset + 4] &= ~0x01;
            changed = true;
        }
    }
    if (changed && length <= UINT8_MAX) {
        ubloxWriteFrame(CLASS_CFG, MSG_CFG_GNSS, _buffer.bytes, (uint8_t)length);
    }
}

static bool UBLOX_parse_gps(void) {
    uint32_t i;
    *gpsPacketLogChar = LOG_IGNORED;
    if (_class == UBLOX_CLASS_MON) {
        if (_msg_id == UBLOX_MSG_MON_VER && _payload_length >= UBX_MON_VER_MIN_LENGTH) {
            *gpsPacketLogChar = LOG_UBLOX_MONVER;
            // hwVersion is not guaranteed to end with a NUL inside its field
            char hwVersion[sizeof(_buffer.monver.hwVersion) + 1];
            memcpy(hwVersion, _buffer.monver.hwVersion, sizeof(_buffer.monver.hwVersion));
            hwVersion[sizeof(_buffer.monver.hwVersion)] = '\0';
            gpsData.platformVersion = ubloxParseHwVersion(hwVersion);
        }
        return false;
    }
    if (_class == CLASS_ACK) {
        // payload: class and id of the acknowledged frame
        if (_payload_length == 2 && ubloxAckWaiting && _buffer.bytes[0] == ubloxAckClass && _buffer.bytes[1] == ubloxAckId &&
            (_msg_id == MSG_ACK_ACK || _msg_id == MSG_ACK_NACK)) {
            ubloxAckWaiting = false;
            if (ubloxSignalChangePending && !ubloxSignalAcked) {
                ubloxSignalAcked = true;
                ubloxSignalAckMs = millis();
            }
        }
        return false;
    }
    if (_class == CLASS_CFG) {
        if (_msg_id == MSG_CFG_GNSS) {
            ubloxClearGalileoInReply();
        }
        return false;
    }
    switch (_msg_id) {
    case MSG_POSLLH:
        if (ubloxPositionFromPvt() || _payload_length < sizeof(ubx_nav_posllh)) {
            break;
        }
        *gpsPacketLogChar = LOG_UBLOX_POSLLH;
        //i2c_dataset.time                = _buffer.posllh.time;
        gpsSol.llh.lon = _buffer.posllh.longitude;
        gpsSol.llh.lat = _buffer.posllh.latitude;
        gpsSol.llh.alt = _buffer.posllh.altitude_msl / 10;  //alt in cm
        if (next_fix) {
            ENABLE_STATE(GPS_FIX);
        } else {
            DISABLE_STATE(GPS_FIX);
        }
        _new_position = true;
        break;
    case MSG_STATUS:
        if (ubloxPositionFromPvt() || _payload_length < sizeof(ubx_nav_status)) {
            break;
        }
        *gpsPacketLogChar = LOG_UBLOX_STATUS;
        next_fix = (_buffer.status.fix_status & NAV_STATUS_FIX_VALID) && (_buffer.status.fix_type == FIX_3D);
        if (!next_fix)
            DISABLE_STATE(GPS_FIX);
        break;
    case MSG_SOL:
        if (_payload_length < sizeof(ubx_nav_solution)) {
            break;
        }
        *gpsPacketLogChar = LOG_UBLOX_SOL;
        next_fix = (_buffer.solution.fix_status & NAV_STATUS_FIX_VALID) && (_buffer.solution.fix_type == FIX_3D);
        if (!next_fix)
            DISABLE_STATE(GPS_FIX);
        gpsSol.numSat = _buffer.solution.satellites;
        gpsSol.pdop = _buffer.solution.position_DOP;
#ifdef USE_RTC_TIME
        //set clock, when gps time is available
        if(!rtcHasTime() && (_buffer.solution.fix_status & NAV_STATUS_TIME_SECOND_VALID) && (_buffer.solution.fix_status & NAV_STATUS_TIME_WEEK_VALID)) {
            //calculate rtctime: week number * ms in a week + ms of week + fractions of second + offset to UNIX reference year - 18 leap seconds
            rtcTime_t temp_time = (((int64_t) _buffer.solution.week) * 7 * 24 * 60 * 60 * 1000) + _buffer.solution.time + (_buffer.solution.time_nsec / 1000000) + 315964800000LL - 18000;
            rtcSet(&temp_time);
        }
#endif
        break;
    case MSG_PVT:
        // NAV-SOL is removed on M10; PVT supplies the satellite count there.
        if (_class != CLASS_NAV || _payload_length < UBX_NAV_PVT_MIN_LENGTH) {
            break;
        }
        *gpsPacketLogChar = LOG_UBLOX_SOL;
        gpsSol.numSat = _buffer.pvt.satellites;
        gpsSol.pdop = _buffer.pvt.position_DOP;
#ifdef USE_RTC_TIME
        // NAV-SOL (which sets the clock) is off on M9 and later; set it from the fully resolved UTC time here.
        // valid: bit 0 validDate, bit 1 validTime, bit 2 fullyResolved
        // The calendar fields must be in range (time.c indexes tables with them), and a leap second (sec 60) is
        // skipped: the next fix sets the clock, and 23:59:60 would otherwise become the next day.
        if (!rtcHasTime() && (_buffer.pvt.valid & 0x07) == 0x07 &&
            _buffer.pvt.year >= 2000 && _buffer.pvt.year <= 2099 &&
            _buffer.pvt.month >= 1 && _buffer.pvt.month <= 12 &&
            _buffer.pvt.day >= 1 && _buffer.pvt.day <= 31 &&
            _buffer.pvt.hour <= 23 && _buffer.pvt.min <= 59 && _buffer.pvt.sec <= 59) {
            dateTime_t temp_time;
            temp_time.year = _buffer.pvt.year;
            temp_time.month = _buffer.pvt.month;
            temp_time.day = _buffer.pvt.day;
            temp_time.hours = _buffer.pvt.hour;
            temp_time.minutes = _buffer.pvt.min;
            temp_time.seconds = _buffer.pvt.sec;
            temp_time.millis = 0;
            rtcSetDateTime(&temp_time);
            // nano is a small signed correction (milliseconds) to the calendar fields, so 17:36:05 with -4 ms is 17:36:04.996
            const int32_t nano = _buffer.pvt.nano;
            const int32_t correctionMs = nano / 1000000 - ((nano % 1000000) < 0 ? 1 : 0);
            rtcTime_t t;
            if (correctionMs != 0 && rtcGet(&t)) {
                t += correctionMs;
                rtcSet(&t);
            }
        }
#endif
        // From M9 POSLLH, STATUS and VELNED are off and PVT carries what they carry; earlier receivers send both.
        if (ubloxPositionFromPvt()) {
            // same units as the POSLLH and VELNED cases: lon/lat 1e-7 deg, altitude MSL mm to cm, ground speed mm/s to cm/s, heading 1e-5 deg to deg * 10
            next_fix = (_buffer.pvt.flags & NAV_STATUS_FIX_VALID) && (_buffer.pvt.fix_type == FIX_3D);
            gpsSol.llh.lon = _buffer.pvt.longitude;
            gpsSol.llh.lat = _buffer.pvt.latitude;
            gpsSol.llh.alt = _buffer.pvt.altitude_msl / 10;
            gpsSol.groundSpeed = _buffer.pvt.ground_speed / 10;
            gpsSol.groundCourse = (uint16_t) (_buffer.pvt.heading_motion / 10000);
            if (next_fix) {
                ENABLE_STATE(GPS_FIX);
            } else {
                DISABLE_STATE(GPS_FIX);
            }
            _new_position = true;
            _new_speed = true;
        }
        break;
    case MSG_VELNED:
        if (ubloxPositionFromPvt() || _payload_length < sizeof(ubx_nav_velned)) {
            break;
        }
        *gpsPacketLogChar = LOG_UBLOX_VELNED;
        // speed_3d                        = _buffer.velned.speed_3d;  // cm/s
        gpsSol.groundSpeed = _buffer.velned.speed_2d;    // cm/s
        gpsSol.groundCourse = (uint16_t) (_buffer.velned.heading_2d / 10000);     // Heading 2D deg * 100000 rescaled to deg * 10
        _new_speed = true;
        break;
    case MSG_SVINFO: {
        if (_class != CLASS_NAV || _payload_length < UBX_NAV_SVINFO_HEADER_SIZE) {
            break;
        }
        *gpsPacketLogChar = LOG_UBLOX_SVINFO;
        const uint16_t stored = MIN(_payload_length, UBLOX_PAYLOAD_SIZE);
        uint8_t count = MIN(_buffer.svinfo.numCh, (stored - UBX_NAV_SVINFO_HEADER_SIZE) / UBX_NAV_SVINFO_CHANNEL_SIZE);
        count = MIN(count, GPS_SV_MAXSATS_LEGACY);
        GPS_numCh = count;
        for (i = 0; i < count; i++) {
            GPS_svinfo_chn[i] = _buffer.svinfo.channel[i].chn;
            GPS_svinfo_svid[i] = _buffer.svinfo.channel[i].svid;
            GPS_svinfo_quality[i] = _buffer.svinfo.channel[i].quality;
            GPS_svinfo_cno[i] = _buffer.svinfo.channel[i].cno;
        }
        // clear the entries left over from an earlier, longer message: consumers read the whole array
        for (; i < GPS_SV_MAXSATS_M8N; i++) {
            GPS_svinfo_chn[i] = 0;
            GPS_svinfo_svid[i] = 0;
            GPS_svinfo_quality[i] = 0;
            GPS_svinfo_cno[i] = 0;
        }
        GPS_svInfoReceivedCount++;
        break;
    }
    case MSG_SAT: {
        if (_class != CLASS_NAV || _payload_length < UBX_NAV_SAT_HEADER_SIZE) {
            break;
        }
        *gpsPacketLogChar = LOG_UBLOX_SAT;
        // the buffer holds only the first UBLOX_PAYLOAD_SIZE bytes of a longer message
        const uint16_t stored = MIN(_payload_length, UBLOX_PAYLOAD_SIZE);
        uint8_t count = MIN(_buffer.sat.numSvs, (stored - UBX_NAV_SAT_HEADER_SIZE) / UBX_NAV_SAT_SV_SIZE);
        count = MIN(count, GPS_SV_MAXSATS_M8N);
        // always report GPS_SV_MAXSATS_M8N entries (more than the legacy 16 tells the reader that chn is the gnssId); unused entries have chn 255
        GPS_numCh = GPS_SV_MAXSATS_M8N;
        for (i = 0; i < count; i++) {
            GPS_svinfo_chn[i] = _buffer.sat.sv[i].gnssId;
            GPS_svinfo_svid[i] = _buffer.sat.sv[i].svId;
            GPS_svinfo_quality[i] = (uint8_t)_buffer.sat.sv[i].flags; // low flags byte: qualityInd bits 0-2, svUsed bit 3, health bits 4-5, as Betaflight
            GPS_svinfo_cno[i] = _buffer.sat.sv[i].cno;
        }
        for (; i < GPS_SV_MAXSATS_M8N; i++) {
            GPS_svinfo_chn[i] = 255;
            GPS_svinfo_svid[i] = 0;
            GPS_svinfo_quality[i] = 0;
            GPS_svinfo_cno[i] = 0;
        }
        GPS_svInfoReceivedCount++;
        break;
    }
    default:
        return false;
    }
    // we only return true when we get new position and speed data
    // this ensures we don't use stale data
    if (_new_position && _new_speed) {
        _new_speed = _new_position = false;
        return true;
    }
    return false;
}

static bool gpsNewFrameUBLOX(uint8_t data) {
    bool parsed = false;
    switch (_step) {
    case 0: // Sync char 1 (0xB5)
        if (PREAMBLE1 == data) {
            _skip_packet = false;
            _step++;
        }
        break;
    case 1: // Sync char 2 (0x62)
        if (PREAMBLE2 != data) {
            _step = 0;
            break;
        }
        _step++;
        break;
    case 2: // Class
        _step++;
        _class = data;
        _ck_b = _ck_a = data;   // reset the checksum accumulators
        break;
    case 3: // Id
        _step++;
        _ck_b += (_ck_a += data);       // checksum byte
        _msg_id = data;
        break;
    case 4: // Payload length (part 1)
        _step++;
        _ck_b += (_ck_a += data);       // checksum byte
        _payload_length = data; // payload length low byte
        break;
    case 5: // Payload length (part 2)
        _step++;
        _ck_b += (_ck_a += data);       // checksum byte
        _payload_length += (uint16_t)(data << 8);
        // NAV-SAT lists every tracked satellite and can exceed the buffer; the parser keeps the first GPS_SV_MAXSATS_M8N
        // NAV-SAT and MON-VER may be longer than the buffer: only their first bytes are read, the checksum covers all
        if (_payload_length > UBLOX_PAYLOAD_SIZE && !(_class == CLASS_NAV && _msg_id == MSG_SAT) &&
            !(_class == UBLOX_CLASS_MON && _msg_id == UBLOX_MSG_MON_VER)) {
            _skip_packet = true;
        }
        _payload_counter = 0;   // prepare to receive payload
        if (_payload_length == 0) {
            _step = 7;
        }
        break;
    case 6:
        _ck_b += (_ck_a += data);       // checksum byte
        if (_payload_counter < UBLOX_PAYLOAD_SIZE) {
            _buffer.bytes[_payload_counter] = data;
        }
        if (++_payload_counter >= _payload_length) {
            _step++;
        }
        break;
    case 7:
        _step++;
        if (_ck_a != data) {
            _skip_packet = true;          // bad checksum
            gpsData.errors++;
        }
        break;
    case 8:
        _step = 0;
        shiftPacketLog();
        if (_ck_b != data) {
            *gpsPacketLogChar = LOG_ERROR;
            gpsData.errors++;
            break;              // bad checksum
        }
        GPS_packetCount++;
        if (_skip_packet) {
            *gpsPacketLogChar = LOG_SKIPPED;
            break;
        }
        if (UBLOX_parse_gps()) {
            parsed = true;
        }
    }
    return parsed;
}
#endif // USE_GPS_UBLOX

static void gpsHandlePassthrough(uint8_t data) {
    gpsNewData(data);
#ifdef USE_DASHBOARD
    if (feature(FEATURE_DASHBOARD)) {
        dashboardUpdate(micros());
    }
#endif
}

void gpsEnablePassthrough(serialPort_t *gpsPassthroughPort) {
    waitForSerialPortToFinishTransmitting(gpsPort);
    waitForSerialPortToFinishTransmitting(gpsPassthroughPort);
    if (!(gpsPort->mode & MODE_TX))
        serialSetMode(gpsPort, gpsPort->mode | MODE_TX);
#ifdef USE_DASHBOARD
    if (feature(FEATURE_DASHBOARD)) {
        dashboardShowFixedPage(PAGE_GPS);
    }
#endif
    serialPassthrough(gpsPort, gpsPassthroughPort, &gpsHandlePassthrough, NULL);
}

float GPS_scaleLonDown = 1.0f;  // this is used to offset the shrinking longitude as we go towards the poles

void GPS_calc_longitude_scaling(int32_t lat) {
    float rads = (ABS((float)lat) / 10000000.0f) * 0.0174532925f;
    GPS_scaleLonDown = cos_approx(rads);
}


void GPS_reset_home_position(void) {
    // with gps_set_home_point_once the first home point stays until power off (Betaflight 4.5 gps.c:2543)
    if (STATE(GPS_FIX_HOME) && gpsConfig()->gps_set_home_point_once) {
        return;
    }
    if (STATE(GPS_FIX) && gpsSol.numSat >= gnssGetMinSats()) {
        GPS_home[LAT] = gpsSol.llh.lat;
        GPS_home[LON] = gpsSol.llh.lon;
        GPS_calc_longitude_scaling(gpsSol.llh.lat); // need an initial value for distance and bearing calc
        // Set ground altitude
        ENABLE_STATE(GPS_FIX_HOME);
    }
}

////////////////////////////////////////////////////////////////////////////////////
#define DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR_IN_HUNDREDS_OF_KILOMETERS 1.113195f
#define TAN_89_99_DEGREES 5729.57795f
// Get distance between two points in cm
// Get bearing from pos1 to pos2, returns an 1deg = 100 precision
void GPS_distance_cm_bearing(int32_t *currentLat1, int32_t *currentLon1, int32_t *destinationLat2, int32_t *destinationLon2, uint32_t *dist, int32_t *bearing) {
    float dLat = *destinationLat2 - *currentLat1; // difference of latitude in 1/10 000 000 degrees
    float dLon = (float)(*destinationLon2 - *currentLon1) * GPS_scaleLonDown;
    *dist = fast_fsqrtf(sq(dLat) + sq(dLon)) * DISTANCE_BETWEEN_TWO_LONGITUDE_POINTS_AT_EQUATOR_IN_HUNDREDS_OF_KILOMETERS;
    *bearing = 9000.0f + atan2_approx(-dLat, dLon) * TAN_89_99_DEGREES;      // Convert the output radians to 100xdeg
    if (*bearing < 0)
        *bearing += 36000;
}

void GPS_calculateDistanceAndDirectionToHome(void) {
    if (STATE(GPS_FIX_HOME)) {      // If we don't have home set, do not display anything
        uint32_t dist;
        int32_t dir;
        GPS_distance_cm_bearing(&gpsSol.llh.lat, &gpsSol.llh.lon, &GPS_home[LAT], &GPS_home[LON], &dist, &dir);
        GPS_distanceToHome = dist / 100;
        GPS_directionToHome = dir / 100;
    } else {
        GPS_distanceToHome = 0;
        GPS_directionToHome = 0;
    }
}

////////////////////////////////////////////////////////////////////////////////////
// Calculate our current speed vector from gps position data
//
static void GPS_calc_velocity(void) {
    static int16_t speed_old[2] = { 0, 0 };
    static int32_t last_coord[2] = { 0, 0 };
    static uint8_t init = 0;
    // two position frames handled in one millisecond give dTnav 0
    if (init && dTnav > 0.0f) {
        float tmp = 1.0f / dTnav;
        actual_speed[GPS_X] = (float)(gpsSol.llh.lon - last_coord[LON]) * GPS_scaleLonDown * tmp;
        actual_speed[GPS_Y] = (float)(gpsSol.llh.lat - last_coord[LAT]) * tmp;
        actual_speed[GPS_X] = (actual_speed[GPS_X] + speed_old[GPS_X]) / 2;
        actual_speed[GPS_Y] = (actual_speed[GPS_Y] + speed_old[GPS_Y]) / 2;
        speed_old[GPS_X] = actual_speed[GPS_X];
        speed_old[GPS_Y] = actual_speed[GPS_Y];
    }
    init = 1;
    last_coord[LON] = gpsSol.llh.lon;
    last_coord[LAT] = gpsSol.llh.lat;
}

void onGpsNewData(void) {
    if (!STATE(GPS_FIX)) {
        return;
    }
    // Apply moving average filter to GPS data
#if defined(GPS_FILTERING)
    GPS_filter_index = (GPS_filter_index + 1) % GPS_FILTER_VECTOR_LENGTH;
    for (int axis = 0; axis < 2; axis++) {
        GPS_read[axis] = axis == LAT ? gpsSol.llh.lat : gpsSol.llh.lon; // latest unfiltered data is in GPS_latitude and GPS_longitude
        GPS_degree[axis] = GPS_read[axis] / 10000000;   // get the degree to assure the sum fits to the int32_t
        // How close we are to a degree line ? its the first three digits from the fractions of degree
        // later we use it to Check if we are close to a degree line, if yes, disable averaging,
        fraction3[axis] = (GPS_read[axis] - GPS_degree[axis] * 10000000) / 10000;
        GPS_filter_sum[axis] -= GPS_filter[axis][GPS_filter_index];
        GPS_filter[axis][GPS_filter_index] = GPS_read[axis] - (GPS_degree[axis] * 10000000);
        GPS_filter_sum[axis] += GPS_filter[axis][GPS_filter_index];
        GPS_filtered[axis] = GPS_filter_sum[axis] / GPS_FILTER_VECTOR_LENGTH + (GPS_degree[axis] * 10000000);
        if (nav_mode == NAV_MODE_POSHOLD) {             // we use gps averaging only in poshold mode...
            if (fraction3[axis] > 1 && fraction3[axis] < 999) {
                if (axis == LAT) {
                    gpsSol.llh.lat = GPS_filtered[LAT];
                } else {
                    gpsSol.llh.lon = GPS_filtered[LON];
                }
            }
        }
    }
#endif
    //
    // Calculate time delta for navigation loop, range 0-1.0f, in seconds
    //
    // Time for calculating x,y speed and navigation pids
    static uint32_t nav_loopTimer;
    dTnav = (float)(millis() - nav_loopTimer) / 1000.0f;
    nav_loopTimer = millis();
    // prevent runup from bad GPS
    dTnav = MIN(dTnav, 1.0f);
    GPS_calculateDistanceAndDirectionToHome();
    // calculate the current velocity based on gps coordinates continously to get a valid speed at the moment when we start navigating
    GPS_calc_velocity();
#ifdef USE_GPS_RESCUE
    rescueNewGpsData();
#endif
}




#endif
