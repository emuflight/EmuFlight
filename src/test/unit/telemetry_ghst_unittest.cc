/*
 * This file is part of EmuFlight. It is derived from Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <limits.h>

extern "C" {
    #include <platform.h>

    #include "build/debug.h"

    #include "common/axis.h"
    #include "common/crc.h"
    #include "common/filter.h"
    #include "common/gps_conversion.h"
    #include "common/maths.h"
    #include "common/printf.h"
    #include "common/streambuf.h"
    #include "common/typeconversion.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"

    #include "drivers/serial.h"
    #include "drivers/system.h"

    #include "config/feature.h"
    #include "fc/config.h"
    #include "fc/runtime_config.h"

    #include "flight/pid.h"
    #include "flight/imu.h"

    #include "io/gps.h"
    #include "io/serial.h"

    #include "rx/rx.h"
    #include "rx/ghst.h"
    #include "rx/ghst_protocol.h"

    #include "sensors/battery.h"
    #include "sensors/sensors.h"
    #include "sensors/acceleration.h"

    #include "telemetry/ghst.h"
    #include "telemetry/telemetry.h"
    /* #include "telemetry/msp_shared.h" */


    uint8_t ghstScheduleCount;
    void ghstInitializeFrame(sbuf_t *dst);
    void processGhst(void);

    bool airMode;

    uint16_t testBatteryVoltage = 0;
    uint16_t testBatteryCellVoltage = 0;
    uint8_t testBatteryCellCount = 0;
    int32_t testAmperage = 0;
    int32_t testmAhDrawn = 0;
    int32_t getEstimatedAltitude(void) { return 0; }

    serialPort_t *telemetrySharedPort;
    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
    PG_REGISTER(telemetryConfig_t, telemetryConfig, PG_TELEMETRY_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 0);
    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
}

// Unit test accessor functions to read firmware's internal telemetry buffer
// The firmware flow: processGhst() → ghstFinalize() → ghstRxWriteTelemetryData() → copies to telemetryBuf
// These accessor functions are defined in src/main/rx/ghst.c wrapped in #ifdef UNITTEST
extern "C" {
    uint8_t *ghstGetTelemetryBuf(void);     // Returns pointer to telemetryBuf
    uint8_t ghstGetTelemetryBufLen(void);   // Returns telemetryBufLen
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Fake time for scheduler-driven telemetry
static uint32_t fakeMicros = 0;
void resetFakeMicros(void) { fakeMicros = 0; }  // Reset to ensure test isolation
void testAdvanceMicros(uint32_t delta) { fakeMicros += delta; }

// Helper to drive GHST scheduler until telemetry TX occurs
static bool driveGhstUntilTx(int maxTries) {
    for (int i = 0; i < maxTries; ++i) {
        testAdvanceMicros(50000); // Advance time between frames
        processGhst();
        if (ghstGetTelemetryBufLen() > 0) return true;
    }
    return false;
}

uint8_t crfsCrc(uint8_t *frame, int frameLen)
{
    uint8_t crc = 0;
    for (int ii = 2; ii < frameLen - 1; ++ii) {
        crc = crc8_dvb_s2(crc, frame[ii]);
    }
    return crc;
}

/*
int16_t     Voltage
int16_t     Current
uint16_t    mAh Drawn
*/
#define FRAME_HEADER_FOOTER_LEN 4

// Shared test constants for battery telemetry conversion
constexpr int kVoltScale = 10;  // 0.1V → 0.01V
constexpr int kMahScale = 10;   // 0.1mAh → 1mAh


// Tests GHST battery telemetry frame generation and transmission.
// The firmware flow: processGhst() → writes to ghstFrame → ghstFinalize() → ghstRxWriteTelemetryData() → telemetryBuf
// We access the firmware's telemetryBuf via accessor functions to validate the transmitted frame content.
//
// NOTE: Currently disabled pending scheduler rotation details.
// Infrastructure is ready. To re-enable, drive several GHST windows and break on first nonzero TX.
// Optionally stub feature(FEATURE_GPS)=false to keep the schedule minimal (PACK_STAT only).
// TODO(#GHSTBattery-EF-2026): Re-enable battery telemetry tests after scheduler investigation
TEST(TelemetryGhstTest, DISABLED_TestBattery)
{
    resetFakeMicros();  // Ensure test isolation by resetting fake time
    uint16_t voltage;
    uint16_t current;
    uint32_t usedMah;

    // Initialize GHST RX (sets up serialPort so ghstRxIsActive() returns true)
    rxRuntimeConfig_t rxRuntimeState;
    ASSERT_TRUE(ghstRxInit(rxConfig(), &rxRuntimeState));

    // Initialize with battery config enabled
    testBatteryVoltage = 0; // 0.1V units
    testAmperage = 0;
    testmAhDrawn = 0;
    
    initGhstTelemetry();
    ASSERT_TRUE(driveGhstUntilTx(8));

    // Get telemetry buffer via accessor
    uint8_t *telemetryBuf = ghstGetTelemetryBuf();
    uint8_t telemetryBufLen = ghstGetTelemetryBufLen();

    // Validate frame was written to telemetry buffer
    EXPECT_GT(telemetryBufLen, 0);                  // Frame was transmitted
    EXPECT_EQ(GHST_ADDR_RX, telemetryBuf[0]);       // address
    EXPECT_EQ(12, telemetryBuf[1]);                 // length (type + payload + crc)
    EXPECT_EQ(GHST_DL_PACK_STAT, telemetryBuf[2]);  // type
    
    // Validate battery data (all zeros initially)
    voltage = ((uint16_t)telemetryBuf[4] << 8) | (uint16_t)telemetryBuf[3]; // volts * 100 (little-endian: LSB [3], MSB [4])
    EXPECT_EQ(0, voltage);
    current = ((uint16_t)telemetryBuf[6] << 8) | (uint16_t)telemetryBuf[5]; // amps * 100 (little-endian)
    EXPECT_EQ(0, current);
    usedMah = ((uint32_t)telemetryBuf[9] << 16) | ((uint32_t)telemetryBuf[8] << 8) | (uint32_t)telemetryBuf[7]; // mAh (LE: [7]=LSB, [8]=mid, [9]=MSB)
    EXPECT_EQ(0, usedMah);

    // Update battery values and test again
    testBatteryVoltage = 124; // 12.4V (units are 0.1V)
    testAmperage = 2960; // 29.60A (units are 0.01A)
    testmAhDrawn = 1234;

    ASSERT_TRUE(driveGhstUntilTx(8));
    
    // Get updated buffer (must call accessor again after processGhst)
    telemetryBuf = ghstGetTelemetryBuf();
    telemetryBufLen = ghstGetTelemetryBufLen();
    ASSERT_GT(telemetryBufLen, 0);

    // Validate updated values with explicit unit conversion
    voltage = (uint16_t)telemetryBuf[4] << 8 | telemetryBuf[3]; // volts * 100 (little-endian)
    EXPECT_EQ(testBatteryVoltage * kVoltScale, voltage);
    current = (uint16_t)telemetryBuf[6] << 8 | telemetryBuf[5]; // amps * 100 (little-endian)
    EXPECT_EQ(testAmperage, current);
    usedMah = ((uint32_t)telemetryBuf[9] << 16) | ((uint32_t)telemetryBuf[8] << 8) | (uint32_t)telemetryBuf[7]; // mAh (LE)
    EXPECT_EQ(testmAhDrawn / kMahScale, usedMah);

}


// Tests GHST battery telemetry with cell voltage reporting enabled.
// Validates that firmware correctly sends per-cell voltage instead of pack voltage
// when telemetryConfig()->report_cell_voltage is enabled.
//
// NOTE: DISABLED - Same as TestBattery. Requires further scheduler investigation.
// TODO(#GHSTBattery-EF-2026): Re-enable cell voltage test after scheduler investigation
TEST(TelemetryGhstTest, DISABLED_TestBatteryCellVoltage)
{
    resetFakeMicros();  // Ensure test isolation by resetting fake time
    uint16_t voltage;
    uint16_t current;
    uint32_t usedMah;

    // Initialize GHST RX
    rxRuntimeConfig_t rxRuntimeState;
    ASSERT_TRUE(ghstRxInit(rxConfig(), &rxRuntimeState));

    testBatteryVoltage = 124; // 12.4V (units are 0.1V)
    testBatteryCellVoltage = 413; // 4.13V (units are 0.01V)
    testBatteryCellCount = 3;
    testAmperage = 2960; // 29.60A (units are 0.01A)
    testmAhDrawn = 1234;

    // Enable cell voltage reporting mode
    telemetryConfigMutable()->report_cell_voltage = true;
    
    initGhstTelemetry();
    ASSERT_TRUE(driveGhstUntilTx(8));

    // Get telemetry buffer via accessor
    uint8_t *telemetryBuf = ghstGetTelemetryBuf();
    uint8_t telemetryBufLen = ghstGetTelemetryBufLen();

    // Validate frame was transmitted
    EXPECT_GT(telemetryBufLen, 0);
    
    // Validate cell voltage (not pack voltage) is reported
    voltage = (uint16_t)telemetryBuf[4] << 8 | telemetryBuf[3]; // volts * 100 (little-endian)
    EXPECT_EQ(testBatteryCellVoltage, voltage); // Should be cell voltage, not pack
    
    current = (uint16_t)telemetryBuf[6] << 8 | telemetryBuf[5]; // amps * 100 (little-endian)
    EXPECT_EQ(testAmperage, current);
    
    usedMah = ((uint32_t)telemetryBuf[9] << 16) | ((uint32_t)telemetryBuf[8] << 8) | (uint32_t)telemetryBuf[7]; // mAh (LE)
    EXPECT_EQ(testmAhDrawn / kMahScale, usedMah);
}

// STUBS

extern "C" {

int16_t debug[DEBUG16_VALUE_COUNT];

const uint32_t baudRates[] = {0, 9600, 19200, 38400, 57600, 115200, 230400, 250000, 400000}; // see baudRate_e

uint16_t batteryWarningVoltage;
uint8_t useHottAlarmSoundPeriod (void) { return 0; }

attitudeEulerAngles_t attitude = { { 0, 0, 0 } };     // absolute angle inclination in multiple of 0.1 degree    180 deg = 1800

uint16_t GPS_distanceToHome;        // distance to home point in meters
gpsSolutionData_t gpsSol;

void beeperConfirmationBeeps(uint8_t beepCount) {UNUSED(beepCount);}

uint32_t micros(void) { return fakeMicros; }
uint32_t microsISR(void) { return fakeMicros; }

// Disable GPS to reduce schedule rotation complexity
bool feature(uint32_t f) { return (f == FEATURE_GPS) ? false : true; }

uint32_t serialRxBytesWaiting(const serialPort_t *) {return 0;}
// Provide space so ghstRxWriteTelemetryData() can "send"
uint32_t serialTxBytesFree(const serialPort_t *) { return 64; }
uint8_t serialRead(serialPort_t *) {return 0;}
void serialWrite(serialPort_t *, uint8_t) {}
void serialWriteBuf(serialPort_t *, const uint8_t *, int) {}
void serialSetMode(serialPort_t *, portMode_e) {}

// Return a fake serial port so ghstRxIsActive() returns true
static serialPort_t fakeSerialPort;
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) {
    return &fakeSerialPort;
}

void closeSerialPort(serialPort_t *) {}
bool isSerialTransmitBufferEmpty(const serialPort_t *) { return true; }

// Return a fake serial port config so ghstRxInit() can proceed
static serialPortConfig_t fakeSerialPortConfig;
serialPortConfig_t *findSerialPortConfig(serialPortFunction_e) {
    return &fakeSerialPortConfig;
}

bool telemetryDetermineEnabledState(portSharing_e) {return true;}
bool telemetryCheckRxPortShared(const serialPortConfig_t *) {return true;}

portSharing_e determinePortSharing(const serialPortConfig_t *, serialPortFunction_e) {return PORTSHARING_NOT_SHARED;}

bool isAirmodeActive(void) {return airMode;}

int32_t getAmperage(void) {
    return testAmperage;
}

uint16_t getBatteryVoltage(void) {
    return testBatteryVoltage;
}

uint16_t getBatteryAverageCellVoltage(void) {
    return testBatteryCellVoltage;
}

uint8_t getBatteryCellCount(void) {
    return testBatteryCellCount;
}

batteryState_e getBatteryState(void) {
    return BATTERY_OK;
}

uint8_t calculateBatteryPercentageRemaining(void) {
    return 67;
}

int32_t getMAhDrawn(void){
  return testmAhDrawn;
}

bool isBatteryVoltageConfigured(void) { return true; }
bool isAmperageConfigured(void) { return true; }

void setRssi(uint16_t, rssiSource_e){}
rssiSource_e rssiSource;

bool checkGhstTelemetryState(void) {
    return true;
}

int16_t GPS_directionToHome = 0;

}
