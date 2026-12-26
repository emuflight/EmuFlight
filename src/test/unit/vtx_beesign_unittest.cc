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
 * but WITHOUT ANY WARRANTY; without even the implied warranty
 * of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "drivers/beesign.h"
    #include "drivers/vtx_common.h"

    #include "io/vtx.h"
    #include "io/vtx_beesign.h"
    #include "io/vtx_string.h"

    beeSignDevice_t bsDevice = {};

    static vtxDevice_t *captured = nullptr;
    static int bandChannelSends = 0;
    static int modeSends = 0;

    vtxSettingsConfig_t vtxSettingsConfig_System = {};
    static bool pitOverrideActive = false;
    static uint16_t pitOverrideFreq = 0;
    // The pilot setting, or the pit-mode frequency the shared loop requests instead.
    vtxSettingsConfig_t vtxGetEffectiveSettings(void) {
        vtxSettingsConfig_t settings = vtxSettingsConfig_System;
        if (pitOverrideActive) {
            settings.band = 0;
            settings.freq = pitOverrideFreq;
        }
        return settings;
    }
    void vtxCommonSetDevice(vtxDevice_t *vtxDevice) { captured = vtxDevice; }
    bool checkBeesignSerialPort(void) { return true; }
    bool bsValidateBandAndChannel(uint8_t band, uint8_t channel) {
        return band >= BEESIGN_MIN_BAND && band <= BEESIGN_MAX_BAND &&
               channel >= BEESIGN_MIN_CHANNEL && channel <= BEESIGN_MAX_CHANNEL;
    }
    void bsSetBandAndChannel(uint8_t, uint8_t) { bandChannelSends++; }
    void bsSetVtxMode(uint8_t) { modeSends++; }
    void bsSetPower(uint8_t) {}
    static int statusRequests = 0;
    void bsGetVtxState(void) { statusRequests++; }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static_assert(BEESIGN_RESEND_MAX == 6, "resend limit changed: update the tests");

namespace {

constexpr uint8_t R8_DEVICE_CHANNEL = 39;
constexpr uint16_t R8_FREQ = 5917;
constexpr uint8_t R8_BAND = 5;
constexpr uint8_t A_BAND = 1;
constexpr uint8_t CHANNEL_7 = 7;
constexpr uint8_t CHANNEL_8 = 8;
constexpr uint8_t R7_DEVICE_CHANNEL = 38;
constexpr uint16_t NO_FREQUENCY = 0xFFFF;
constexpr uint16_t R7_FREQ = 5880;
constexpr uint16_t NON_TABLE_FREQ = 5000;
constexpr int EXTRA_CALLS = 5;
constexpr uint8_t INVALID_BAND_LOW = BEESIGN_MIN_BAND - 1;
constexpr uint8_t INVALID_BAND_HIGH = BEESIGN_MAX_BAND + 1;
constexpr uint8_t INVALID_CHANNEL_LOW = BEESIGN_MIN_CHANNEL - 1;
constexpr uint8_t INVALID_CHANNEL_HIGH = BEESIGN_MAX_CHANNEL + 1;

void deviceReports(uint8_t mode, uint8_t channel, uint16_t freq)
{
    bsDevice.version = 1;
    bsDevice.mode = mode;
    bsDevice.channel = channel;
    bsDevice.freq = freq;
}

bool getBand(uint8_t *band, uint8_t *channel)
{
    return captured->vTable->getBandAndChannel(captured, band, channel);
}

bool getFreq(uint16_t *freq)
{
    return captured->vTable->getFrequency(captured, freq);
}

void setBand(uint8_t band, uint8_t channel)
{
    // The shared loop calls the setter only with the pilot's own setting.
    vtxSettingsConfig_System.band = band;
    vtxSettingsConfig_System.channel = channel;
    captured->vTable->setBandAndChannel(captured, band, channel);
}

class BeesignTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(&bsDevice, 0, sizeof(bsDevice));
        memset(&vtxSettingsConfig_System, 0, sizeof(vtxSettingsConfig_System));
        pitOverrideActive = false;
        captured = nullptr;
        beesignVtxInit();
        ASSERT_NE(captured, nullptr);
        // Make R8 the resend target, then a tuned R8 report clears both counters.
        deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, R8_FREQ);
        setBand(R8_BAND, CHANNEL_8);
        uint8_t band = 0;
        uint8_t channel = 0;
        getBand(&band, &channel);
        bandChannelSends = 0;
        modeSends = 0;
        statusRequests = 0;
    }
};

} // namespace

TEST_F(BeesignTest, ReportsBandWhenFrequencyMatchesTable)
{
    uint8_t band = 0;
    uint8_t channel = 0;
    ASSERT_TRUE(getBand(&band, &channel));
    EXPECT_EQ(R8_BAND, band);
    EXPECT_EQ(CHANNEL_8, channel);
}

TEST_F(BeesignTest, ReportsNoBandWhenChannelIndexHasInvalidFrequency)
{
    // Hardware status seen with no video: channel 39, frequency 0xFFFF.
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    uint8_t band = 9;
    uint8_t channel = 0;
    ASSERT_TRUE(getBand(&band, &channel));
    EXPECT_EQ(0, band);
}

TEST_F(BeesignTest, ReportsNoBandWhenFrequencyIsAnotherChannel)
{
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, R7_FREQ);
    uint8_t band = 9;
    uint8_t channel = 0;
    ASSERT_TRUE(getBand(&band, &channel));
    EXPECT_EQ(0, band);
}

TEST_F(BeesignTest, ReportsNoBandOutsideRaceMode)
{
    deviceReports(BEESIGN_VTX_MODE_MANU, R8_DEVICE_CHANNEL, R8_FREQ);
    uint8_t band = 9;
    uint8_t channel = 0;
    ASSERT_TRUE(getBand(&band, &channel));
    EXPECT_EQ(0, band);
}

TEST_F(BeesignTest, ResendsTheUserChannelUpToTheLimitThenStops)
{
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
}

TEST_F(BeesignTest, TunedReportResetsTheResendCount)
{
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, R8_FREQ);
    uint8_t band = 0;
    uint8_t channel = 0;
    getBand(&band, &channel);
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    bandChannelSends = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, bandChannelSends);
}

TEST_F(BeesignTest, TunedReportForAnotherChannelKeepsTheLimit)
{
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, R8_FREQ);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        uint8_t band = 0;
        uint8_t channel = 0;
        getBand(&band, &channel);
        setBand(A_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
}

TEST_F(BeesignTest, StatusIsRequestedAfterTheLimit)
{
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    for (int i = 0; i < BEESIGN_RESEND_MAX; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    statusRequests = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, statusRequests);
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
}

TEST_F(BeesignTest, ChangedChannelResetsTheResendCount)
{
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    bandChannelSends = 0;
    setBand(A_BAND, CHANNEL_8);
    EXPECT_EQ(1, bandChannelSends);
}

TEST_F(BeesignTest, SendsRaceModeBeforeChannelOutsideRaceMode)
{
    deviceReports(BEESIGN_VTX_MODE_MANU, 7, 5725);
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, modeSends);
    EXPECT_EQ(0, bandChannelSends);
}

TEST_F(BeesignTest, ModeSendsDoNotUseTheChannelBudget)
{
    deviceReports(BEESIGN_VTX_MODE_MANU, 7, 5725);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, modeSends);
    deviceReports(BEESIGN_VTX_MODE_RACE, 7, 5725);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
}

TEST_F(BeesignTest, RaceModeReportResetsTheModeSendCount)
{
    deviceReports(BEESIGN_VTX_MODE_MANU, 7, 5725);
    for (int i = 0; i < BEESIGN_RESEND_MAX; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    statusRequests = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, statusRequests);
    EXPECT_EQ(BEESIGN_RESEND_MAX, modeSends);
    // The VTX reaches race mode, then falls back to manual mode.
    deviceReports(BEESIGN_VTX_MODE_RACE, 7, 5725);
    uint8_t band = 0;
    uint8_t channel = 0;
    getBand(&band, &channel);
    deviceReports(BEESIGN_VTX_MODE_MANU, 7, 5725);
    modeSends = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, modeSends);
}

TEST_F(BeesignTest, PilotSettingChangeWithoutSetterResetsTheCount)
{
    // R8 never takes: the VTX stays tuned to R7.
    deviceReports(BEESIGN_VTX_MODE_RACE, R7_DEVICE_CHANNEL, R7_FREQ);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
    // The pilot picks R7, which already matches, so the loop calls no setter.
    vtxSettingsConfig_System.band = R8_BAND;
    vtxSettingsConfig_System.channel = CHANNEL_7;
    uint8_t band = 0;
    uint8_t channel = 0;
    getBand(&band, &channel);
    // The pilot picks R8 again.
    vtxSettingsConfig_System.channel = CHANNEL_8;
    getBand(&band, &channel);
    bandChannelSends = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, bandChannelSends);
}

TEST_F(BeesignTest, FrequencyReaderResetsTheCount)
{
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
    // The frequency control path reads the status, never the band and channel.
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, R8_FREQ);
    uint16_t freq = 0;
    getFreq(&freq);
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    bandChannelSends = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, bandChannelSends);
}

TEST_F(BeesignTest, FrequencyModeSettingChangeResetsTheCount)
{
    // R8 never takes: the VTX stays tuned to R7.
    deviceReports(BEESIGN_VTX_MODE_RACE, R7_DEVICE_CHANNEL, R7_FREQ);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
    // Frequency mode: the pilot sets the R7 frequency, which already matches the VTX.
    vtxSettingsConfig_System.band = 0;
    vtxSettingsConfig_System.freq = R7_FREQ;
    uint16_t freq = 0;
    getFreq(&freq);
    // The pilot sets the R8 frequency.
    vtxSettingsConfig_System.freq = R8_FREQ;
    getFreq(&freq);
    bandChannelSends = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, bandChannelSends);
}

TEST_F(BeesignTest, PitFrequencyOverrideKeepsTheLimit)
{
    // Configured R8; the pit-mode override requests the R7 frequency. The VTX never tunes.
    vtxSettingsConfig_System.band = R8_BAND;
    vtxSettingsConfig_System.channel = CHANNEL_8;
    pitOverrideActive = true;
    pitOverrideFreq = R7_FREQ;
    deviceReports(BEESIGN_VTX_MODE_RACE, R7_DEVICE_CHANNEL, NO_FREQUENCY);
    bandChannelSends = 0;
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        uint16_t freq = 0;
        getFreq(&freq);
        captured->vTable->setFrequency(captured, R7_FREQ);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
}

TEST_F(BeesignTest, ReturnFromFrequencyModeResetsTheCount)
{
    // R8 never takes: the VTX stays tuned to R7.
    deviceReports(BEESIGN_VTX_MODE_RACE, R7_DEVICE_CHANNEL, R7_FREQ);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
    // The pilot switches to the R7 frequency, which already matches, then back to R8.
    vtxSettingsConfig_System.band = 0;
    vtxSettingsConfig_System.freq = R7_FREQ;
    uint16_t freq = 0;
    getFreq(&freq);
    vtxSettingsConfig_System.band = R8_BAND;
    vtxSettingsConfig_System.channel = CHANNEL_8;
    uint8_t band = 0;
    uint8_t channel = 0;
    getBand(&band, &channel);
    bandChannelSends = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, bandChannelSends);
}

TEST_F(BeesignTest, ReturnFromNonTablePitFrequencyResetsTheCount)
{
    // R8 never takes: the VTX stays silent on R8.
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    for (int i = 0; i < BEESIGN_RESEND_MAX + EXTRA_CALLS; i++) {
        setBand(R8_BAND, CHANNEL_8);
    }
    EXPECT_EQ(BEESIGN_RESEND_MAX, bandChannelSends);
    // The pit override requests a frequency outside the table: the setter ignores it.
    pitOverrideActive = true;
    pitOverrideFreq = NON_TABLE_FREQ;
    uint16_t freq = 0;
    getFreq(&freq);
    // The pilot returns to R8.
    pitOverrideActive = false;
    getFreq(&freq);
    bandChannelSends = 0;
    setBand(R8_BAND, CHANNEL_8);
    EXPECT_EQ(1, bandChannelSends);
}

TEST_F(BeesignTest, InvalidBandAndChannelSendNothing)
{
    deviceReports(BEESIGN_VTX_MODE_RACE, R8_DEVICE_CHANNEL, NO_FREQUENCY);
    setBand(INVALID_BAND_LOW, CHANNEL_8);
    setBand(INVALID_BAND_HIGH, CHANNEL_8);
    setBand(R8_BAND, INVALID_CHANNEL_LOW);
    setBand(R8_BAND, INVALID_CHANNEL_HIGH);
    EXPECT_EQ(0, bandChannelSends);
    EXPECT_EQ(0, modeSends);
}
