/*
 * This file is part of EmuFlight.
 *
 * EmuFlight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * EmuFlight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with EmuFlight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>

extern "C" {
#include "platform.h"

#include "build/debug.h"
#include "common/filter.h"
#include "common/time.h"
#include "config/feature.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"
#include "io/beeper.h"
#include "sensors/battery.h"

extern const batteryConfig_t pgResetTemplate_batteryConfig;

uint8_t debugMode;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t armingFlags;
float rcCommand[4];
controlRateConfig_t *currentControlRateProfile;

static uint16_t rawCentiVolt;
static bool bypassFilter;
static biquadFilter_t vbatFilter;
static uint32_t simulatedMillis;
static unsigned profileCallCount;
static uint8_t lastProfileCellCount;

uint32_t millis(void) { return simulatedMillis; }
bool feature(uint32_t) { return false; }
void beeper(beeperMode_e) {}
throttleStatus_e calculateThrottleStatus(void) { return THROTTLE_LOW; }
void changePidProfileFromCellCount(uint8_t cellCount) { profileCallCount++; lastProfileCellCount = cellCount; }

void voltageMeterReset(voltageMeter_t *meter) { meter->filtered = 0; meter->unfiltered = 0; }
void voltageMeterADCInit(void) { biquadFilterInitLPF(&vbatFilter, GET_BATTERY_LPF_FREQUENCY(35), 20000); }
void voltageMeterADCRefresh(void) {}
void voltageMeterADCRead(voltageSensorADC_e, voltageMeter_t *meter)
{
    meter->unfiltered = rawCentiVolt;
    const uint16_t filtered = (uint16_t)biquadFilterApply(&vbatFilter, rawCentiVolt);
    meter->filtered = bypassFilter ? rawCentiVolt : filtered;
}
void currentMeterReset(currentMeter_t *) {}
void currentMeterADCInit(void) {}
void currentMeterADCRefresh(int32_t) {}
void currentMeterADCRead(currentMeter_t *) {}
}

#include "gtest/gtest.h"

enum { VOLTAGE_TICK_US = 20000, ALERT_TICK_EVERY = 10 }; // 50 Hz voltage, 5 Hz presence/states

static timeUs_t nowUs;
static unsigned tickCount;

static void tick(uint16_t centiVolt)
{
    rawCentiVolt = centiVolt;
    nowUs += VOLTAGE_TICK_US;
    simulatedMillis = nowUs / 1000;
    batteryUpdateVoltage(nowUs);
    if (++tickCount % ALERT_TICK_EVERY == 0) {
        if (!(armingFlags & ARMED)) { // same guard as taskBatteryAlerts() in fc_tasks.c
            batteryUpdatePresence();
        }
        batteryUpdateStates(nowUs);
    }
}

static void run(unsigned ms, uint16_t centiVolt)
{
    for (unsigned i = 0; i < ms / (VOLTAGE_TICK_US / 1000); i++) {
        tick(centiVolt);
    }
}

class BatteryPresenceTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        batteryConfigMutable()->vbatmaxcellvoltage = 430;
        batteryConfigMutable()->vbatmincellvoltage = 330;
        batteryConfigMutable()->vbatwarningcellvoltage = 350;
        batteryConfigMutable()->vbatnotpresentcellvoltage = 300;
        batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_ADC;
        batteryConfigMutable()->currentMeterSource = CURRENT_METER_NONE;
        batteryConfigMutable()->forceBatteryCellCount = 0;
        batteryConfigMutable()->vbatLpfPeriod = 35;
        batteryConfigMutable()->vbathysteresis = 10;
        batteryConfigMutable()->lvcPercentage = 100;
        armingFlags = 0;
        nowUs = 0;
        simulatedMillis = 0;
        tickCount = 0;
        rawCentiVolt = 0;
        bypassFilter = false;
        profileCallCount = 0;
        lastProfileCellCount = 0;
        batteryInit();
    }
};

// 22.8V is 3.8V per cell: counted from the lagging filter, a 2V stable window read 5 cells.
TEST_F(BatteryPresenceTest, PartlyUsedSixCellPackIsNotCountedAsFive)
{
    run(2000, 0);
    run(5000, 2280);
    EXPECT_EQ(6, getBatteryCellCount());
    EXPECT_EQ(6, lastProfileCellCount);
}

TEST_F(BatteryPresenceTest, FourCellPackDetected)
{
    run(2000, 0);
    run(5000, 1680);
    EXPECT_EQ(4, getBatteryCellCount());
    EXPECT_EQ(4, lastProfileCellCount);
}

// Spec: BF 4.3 accepts |filtered - unfiltered| <= 0.2V (20 at 0.01V).
// A linear ramp makes the 0.29 Hz filter lag the raw reading by about 0.78 s times the slope.
static void rampFromUsbVoltage(double centiVoltPerSecond)
{
    const unsigned ticks = (unsigned)((2530.0 - 500.0) / (centiVoltPerSecond * VOLTAGE_TICK_US / 1e6));
    for (unsigned i = 1; i <= ticks; i++) {
        tick((uint16_t)(500.0 + centiVoltPerSecond * VOLTAGE_TICK_US / 1e6 * i));
    }
}

// 36 units/s (0.36V/s) is a lag of about 0.28V, outside the window: no count from a lagging reading.
TEST_F(BatteryPresenceTest, FilterLagOutsideWindowWaitsForStableReading)
{
    run(4000, 500);
    rampFromUsbVoltage(36.0);
    EXPECT_EQ(0, getBatteryCellCount());
    EXPECT_EQ(0u, profileCallCount);
    run(5000, 2530);
    EXPECT_EQ(6, getBatteryCellCount());
}

TEST_F(BatteryPresenceTest, UsbPowerOnlyIsNotABattery)
{
    run(5000, 500);           // USB voltage window
    EXPECT_EQ(0, getBatteryCellCount());
    EXPECT_EQ(0u, profileCallCount);
}

TEST_F(BatteryPresenceTest, DefaultsAreInHundredthsOfAVolt)
{
    const batteryConfig_t &defaults = pgResetTemplate_batteryConfig;
    EXPECT_EQ(430, defaults.vbatmaxcellvoltage);
    EXPECT_EQ(330, defaults.vbatmincellvoltage);
    EXPECT_EQ(350, defaults.vbatwarningcellvoltage);
    EXPECT_EQ(300, defaults.vbatnotpresentcellvoltage);
    EXPECT_EQ(410, defaults.vbatfullcellvoltage);
    EXPECT_EQ(10, defaults.vbathysteresis); // 0.1V, as before the unit change
}

// No cell count (pack absent): the average is 0, not a division by zero.
TEST_F(BatteryPresenceTest, AverageCellVoltageIsZeroWithoutCells)
{
    bypassFilter = true;
    run(2000, 0);
    ASSERT_EQ(0, getBatteryCellCount());
    EXPECT_EQ(0, getBatteryAverageCellVoltage());
    run(1000, 500);
    ASSERT_EQ(0, getBatteryCellCount());
    EXPECT_EQ(0, getBatteryAverageCellVoltage());
}

static_assert(VBAT_DETECT_CELL_VOLTAGE_MIN == 0 && VBAT_DETECT_CELL_VOLTAGE_MAX == 2000, "detect range");
static_assert(BATTERY_CAPACITY_MIN == 0 && BATTERY_CAPACITY_MAX == 20000, "capacity range");

// With no capacity set, the percentage comes from the pack voltage: 4 * 3.30V is 0%, 4 * 4.30V is 100%.
TEST_F(BatteryPresenceTest, VoltagePercentageStaysInRangeBelowMinimum)
{
    batteryConfigMutable()->batteryCapacity = 0;
    bypassFilter = true;
    run(2000, 0);
    run(3000, 1680);
    ASSERT_EQ(4, getBatteryCellCount());
    const struct { uint16_t centiVolt; uint8_t percent; } cases[] = {
        { 1319, 0 }, { 1320, 0 }, { 1321, 0 }, { 1520, 50 }, { 1719, 99 }, { 1720, 100 }, { 1800, 100 },
    };
    for (const auto &c : cases) {
        run(1000, c.centiVolt);
        EXPECT_EQ(c.percent, calculateBatteryPercentageRemaining()) << c.centiVolt;
    }
}

// Equal limits must not divide by zero: at or below the limit is 0%, above it is 100%.
TEST_F(BatteryPresenceTest, VoltagePercentageWithEqualLimitsDoesNotDivideByZero)
{
    batteryConfigMutable()->batteryCapacity = 0;
    bypassFilter = true;
    run(2000, 0);
    run(3000, 1680);
    ASSERT_EQ(4, getBatteryCellCount());
    batteryConfigMutable()->vbatmaxcellvoltage = batteryConfig()->vbatmincellvoltage;
    run(1000, 1321);
    EXPECT_EQ(100, calculateBatteryPercentageRemaining());
    run(1000, 1320);
    EXPECT_EQ(0, calculateBatteryPercentageRemaining());
}

// Boundaries: x.x4 rounds down, x.x5 rounds up.
TEST_F(BatteryPresenceTest, LegacyVoltageRoundsToTenthsOfAVolt)
{
    bypassFilter = true;
    const struct { uint16_t centiVolt; uint16_t deciVolt; } cases[] = {
        { 0, 0 }, { 4, 0 }, { 5, 1 }, { 1204, 120 }, { 1205, 121 }, { 1234, 123 }, { 1235, 124 }, { 1680, 168 },
    };
    for (const auto &c : cases) {
        run(100, c.centiVolt);
        EXPECT_EQ(c.centiVolt, getBatteryVoltage());
        EXPECT_EQ(c.deciVolt, getLegacyBatteryVoltage()) << c.centiVolt;
    }
}

// 4S warning threshold is 4 * 3.50V = 14.00V, hysteresis 0.10V: the state flips at 13.90V.
TEST_F(BatteryPresenceTest, WarningStateUsesHysteresisInHundredths)
{
    bypassFilter = true;
    run(2000, 0);
    run(3000, 1680);
    ASSERT_EQ(4, getBatteryCellCount());
    run(1000, 1391);
    EXPECT_EQ(BATTERY_OK, getBatteryState());
    run(1000, 1390);
    EXPECT_EQ(BATTERY_WARNING, getBatteryState());
}
