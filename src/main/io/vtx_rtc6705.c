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

/* Created by jflyper */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#if defined(USE_VTX_RTC6705) && defined(USE_VTX_CONTROL)

#include "common/maths.h"
#include "common/utils.h"

#include "config/feature.h"

#include "drivers/max7456.h"
#include "drivers/time.h"
#include "drivers/vtx_rtc6705.h"

#include "fc/runtime_config.h"

#include "io/vtx.h"
#include "io/vtx_rtc6705.h"
#include "io/vtx_string.h"


#if defined(USE_CMS) || defined(USE_VTX_COMMON)
const char * const rtc6705PowerNames[] = {
#if ENABLE_RTC6705_DYNAMIC_POWER_CTRL
    "L0", "L1", "L2"
#else
    "OFF", "MIN", "MAX"
#endif
};
#endif

#ifdef USE_VTX_COMMON
static vtxVTable_t rtc6705VTable;    // Forward
static vtxDevice_t vtxRTC6705 = {
    .vTable = &rtc6705VTable,
    .capability.bandCount = VTX_SETTINGS_BAND_COUNT,
    .capability.channelCount = VTX_SETTINGS_CHANNEL_COUNT,
    .capability.powerCount = VTX_RTC6705_POWER_COUNT,
    .bandNames = (char **)vtx58BandNames,
    .channelNames = (char **)vtx58ChannelNames,
    .powerNames = (char **)rtc6705PowerNames,
};
#endif

#ifdef RTC6705_POWER_PIN
// Pit mode powers the chip off through the power pin; the chip keeps no state while off.
static bool rtc6705PitModeActive;
#endif

static void vtxRTC6705SetBandAndChannel(vtxDevice_t *vtxDevice, uint8_t band, uint8_t channel);
static void vtxRTC6705SetFrequency(vtxDevice_t *vtxDevice, uint16_t frequency);

bool vtxRTC6705Init(void) {
    vtxCommonSetDevice(&vtxRTC6705);
    return true;
}

bool vtxRTC6705CanUpdate(void) {
#if defined(MAX7456_SPI_INSTANCE) && defined(RTC6705_SPI_INSTANCE) && defined(SPI_SHARED_MAX7456_AND_RTC6705)
    if (feature(FEATURE_OSD)) {
        return !max7456DmaInProgress();
    }
#endif
    return true;
}

#ifdef RTC6705_POWER_PIN
static void vtxRTC6705Configure(vtxDevice_t *vtxDevice) {
    rtc6705SetRFPower(vtxDevice->powerIndex);
    // The last frequency written covers a band and channel and a direct frequency request.
    vtxRTC6705SetFrequency(vtxDevice, vtxDevice->frequency);
}

static void vtxRTC6705EnableAndConfigure(vtxDevice_t *vtxDevice) {
    while (!vtxRTC6705CanUpdate());
    rtc6705Enable();
    delay(VTX_RTC6705_BOOT_DELAY);
    vtxRTC6705Configure(vtxDevice);
}
#endif

#ifdef USE_VTX_RTC6705_SOFTSPI
// The flight power the shared loop writes once after arming. A request for another level in flight is an aux change.
static uint8_t armingPower = VTX_SETTINGS_DEFAULT_POWER;
#endif

static void vtxRTC6705Process(vtxDevice_t *vtxDevice, timeUs_t now) {
    UNUSED(now);
#ifdef USE_VTX_RTC6705_SOFTSPI
    // The shared loop runs this hook on every pass while disarmed: the latch holds the pilot power when arming starts.
    if (!ARMING_FLAG(ARMED)) {
        armingPower = MIN(vtxSettingsConfig()->power, VTX_RTC6705_POWER_COUNT - 1);
    }
#endif
#if ENABLE_RTC6705_DYNAMIC_POWER_CTRL
    // Level 0 is a valid level, so the requested power cannot tell whether the chip was written.
    // Write the current level once, whatever is requested.
    static bool initialPowerWritten = false;
    if (!initialPowerWritten && vtxRTC6705CanUpdate()) {
        rtc6705SetRFPower(vtxDevice->powerIndex);
        initialPowerWritten = true;
    }
#else
    UNUSED(vtxDevice);
#endif
}

#ifdef USE_VTX_COMMON
// Interface to common VTX API

static vtxDevType_e vtxRTC6705GetDeviceType(const vtxDevice_t *vtxDevice) {
    UNUSED(vtxDevice);
    return VTXDEV_RTC6705;
}

static bool vtxRTC6705IsReady(const vtxDevice_t *vtxDevice) {
    return vtxDevice != NULL;
}

static void vtxRTC6705SetBandAndChannel(vtxDevice_t *vtxDevice, uint8_t band, uint8_t channel) {
    while (!vtxRTC6705CanUpdate());
    if (band >= 1 && band <= VTX_SETTINGS_BAND_COUNT && channel >= 1 && channel <= VTX_SETTINGS_CHANNEL_COUNT) {
        // Dynamic power control has no off state, so level 0 still takes a frequency.
        if (ENABLE_RTC6705_DYNAMIC_POWER_CTRL || vtxDevice->powerIndex > 0) {
            vtxDevice->band = band;
            vtxDevice->channel = channel;
            vtxRTC6705SetFrequency(vtxDevice, vtx58frequencyTable[band - 1][channel - 1]);
        }
    }
}

static void vtxRTC6705SetPowerByIndex(vtxDevice_t *vtxDevice, uint8_t index) {
    // The common setter accepts an index equal to the power count and a stored setting can hold a higher one: the highest level applies.
    index = MIN(index, VTX_RTC6705_POWER_COUNT - 1);
    // Index 0 is the lowest level where it cannot switch the chip off. A request for the level in use changes nothing and writes no register.
    if (MAX(index, VTX_RTC6705_MIN_POWER) == vtxDevice->powerIndex) {
        return;
    }
#ifdef RTC6705_POWER_PIN
    // Powering the chip on waits VTX_RTC6705_BOOT_DELAY, which stalls the gyro and PID task: not allowed in flight.
    // Power off is an explicit request and takes no time, so it stays allowed.
    if (ARMING_FLAG(ARMED) && index != 0 && vtxDevice->powerIndex == 0) {
        return;
    }
#endif
#ifdef USE_VTX_RTC6705_SOFTSPI
    // A soft-SPI register write busy-waits about 51 ms, which stalls the gyro and PID task in flight.
    // With low power on disarm the loop writes the flight power from the ground power once after arming: only that write passes.
    // When the flight power equals the ground power, no arming write exists and every armed request is an aux change.
    // Only a power off through the power pin writes no register while armed, so only that request is not held back.
    // Without the pin, index 0 is the lowest level and writes the register.
#ifdef RTC6705_POWER_PIN
    const bool writesNoRegister = index == 0;
#else
    const bool writesNoRegister = false;
#endif
    if (ARMING_FLAG(ARMED) && !writesNoRegister && (!vtxSettingsConfig()->lowPowerDisarm || vtxDevice->powerIndex != VTX_SETTINGS_DEFAULT_POWER || index != armingPower)) {
        return;
    }
#endif
    while (!vtxRTC6705CanUpdate());
#ifdef RTC6705_POWER_PIN
    if (index == 0) {
        // power device off
        if (vtxDevice->powerIndex > 0) {
            // on, power it off
            vtxDevice->powerIndex = index;
            rtc6705Disable();
            if (!ARMING_FLAG(ARMED)) {
                rtc6705SetRFPower(2);  // set 6705 rf power to high
            }
            return;
        } else {
            // already off
        }
    } else {
        // change rf power and maybe turn the device on first
        if (vtxDevice->powerIndex == 0) {
            // if it's powered down, power it up, wait and configure channel, band and power.
            // Pit mode keeps the chip off: the saved power applies when pit mode ends.
            vtxDevice->powerIndex = index;
            if (!rtc6705PitModeActive) {
                vtxRTC6705EnableAndConfigure(vtxDevice);
            }
            return;
        } else {
            // if it's powered up, just set the rf power
            vtxDevice->powerIndex = index;
            if (!rtc6705PitModeActive) {
                rtc6705SetRFPower(index);
            }
        }
    }
#else
    vtxDevice->powerIndex = MAX(index, VTX_RTC6705_MIN_POWER);
    rtc6705SetRFPower(index);
#endif
}

static void vtxRTC6705SetPitMode(vtxDevice_t *vtxDevice, uint8_t onoff) {
#ifdef RTC6705_POWER_PIN
    // Powering the chip on waits VTX_RTC6705_BOOT_DELAY and a pit change cuts the video: neither is allowed in flight.
    if (ARMING_FLAG(ARMED)) {
        return;
    }
    while (!vtxRTC6705CanUpdate());
    if (onoff) {
        if (!rtc6705PitModeActive) {
            rtc6705PitModeActive = true;
            rtc6705Disable();
        }
    } else if (rtc6705PitModeActive) {
        // A caller may have stored a new power with the pit request: take it while the chip is still off, so a combined power off and pit off never starts the chip.
        vtxCommonSetPowerByIndex(vtxDevice, vtxGetEffectiveSettings().power);
        rtc6705PitModeActive = false;
        // Power index 0 is the user's off setting: the chip stays off.
        if (vtxDevice->powerIndex > 0) {
            vtxRTC6705EnableAndConfigure(vtxDevice);
        }
    }
#else
    // Without a power pin the chip cannot be switched off: no pit mode.
    UNUSED(vtxDevice);
    UNUSED(onoff);
#endif
}

static void vtxRTC6705SetFrequency(vtxDevice_t *vtxDevice, uint16_t frequency) {
    if (frequency >= VTX_RTC6705_FREQ_MIN &&  frequency <= VTX_RTC6705_FREQ_MAX) {
        frequency = constrain(frequency, VTX_RTC6705_FREQ_MIN, VTX_RTC6705_FREQ_MAX);
        vtxDevice->frequency = frequency;
        rtc6705SetFrequency(frequency);
    }
}

static bool vtxRTC6705GetBandAndChannel(const vtxDevice_t *vtxDevice, uint8_t *pBand, uint8_t *pChannel) {
    *pBand = vtxDevice->band;
    *pChannel = vtxDevice->channel;
    return true;
}

static bool vtxRTC6705GetPowerIndex(const vtxDevice_t *vtxDevice, uint8_t *pIndex) {
    *pIndex = vtxDevice->powerIndex;
    return true;
}

static bool vtxRTC6705GetPitMode(const vtxDevice_t *vtxDevice, uint8_t *pOnOff) {
    UNUSED(vtxDevice);
#ifdef RTC6705_POWER_PIN
    *pOnOff = rtc6705PitModeActive;
#else
    *pOnOff = 0;
#endif
    return true;
}

static bool vtxRTC6705GetFreq(const vtxDevice_t *vtxDevice, uint16_t *pFrequency) {
    *pFrequency = vtxDevice->frequency;
    return true;
}

static vtxVTable_t rtc6705VTable = {
    .process = vtxRTC6705Process,
    .getDeviceType = vtxRTC6705GetDeviceType,
    .isReady = vtxRTC6705IsReady,
    .setBandAndChannel = vtxRTC6705SetBandAndChannel,
    .setPowerByIndex = vtxRTC6705SetPowerByIndex,
    .setPitMode = vtxRTC6705SetPitMode,
    .setFrequency = vtxRTC6705SetFrequency,
    .getBandAndChannel = vtxRTC6705GetBandAndChannel,
    .getPowerIndex = vtxRTC6705GetPowerIndex,
    .getPitMode = vtxRTC6705GetPitMode,
    .getFrequency = vtxRTC6705GetFreq,
};
#endif // VTX_COMMON

#endif // VTX_RTC6705
