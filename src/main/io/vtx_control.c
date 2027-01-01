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
#include <stdint.h>

#include "platform.h"

#if defined(USE_VTX_CONTROL) && defined(USE_VTX_COMMON)

#include "build/build_config.h"

#include "common/maths.h"

#include "config/config_eeprom.h"

#include "drivers/buttons.h"
#include "drivers/light_led.h"
#include "drivers/time.h"
#include "drivers/vtx_common.h"
#ifdef USE_VTX_RTC6705
#include "drivers/vtx_rtc6705.h"
#endif

#include "fc/config.h"
#include "fc/runtime_config.h"

#include "io/osd.h"
#include "io/spektrum_vtx_control.h"
#include "io/vtx.h"
#include "io/vtx_control.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"


PG_REGISTER_WITH_RESET_TEMPLATE(vtxConfig_t, vtxConfig, PG_VTX_CONFIG, 1);

PG_RESET_TEMPLATE(vtxConfig_t, vtxConfig,
//    .vtxChannelActivationConditions = { 0 },
                  .halfDuplex = true
                 );

// Latched on first arm and never cleared in a session; STATIC_UNIT_TESTED lets host tests reset it.
STATIC_UNIT_TESTED uint8_t locked = 0;


// The power the shared loop requests once arming starts, captured on the loop that sees the ARMED flag first.
static uint8_t armingPower = VTX_SETTINGS_DEFAULT_POWER;
// True from arming until the shared loop has requested the power once: the arming write is still pending.
static bool armingWindowOpen = false;

// The shared loop has requested the power once while armed: the arming write passed, was not needed or was refused.
// No later request is the arming write.
void vtxCloseArmingWindow(void) {
    armingWindowOpen = false;
    armingPower = VTX_SETTINGS_DEFAULT_POWER;
}

uint8_t vtxGetArmingPower(void) {
    return armingPower;
}

void vtxControlInit(void) {
    // NOTHING TO DO
}

void vtxControlInputPoll(void) {
    // Check variuos input sources for VTX config updates
#if defined(USE_SPEKTRUM_VTX_CONTROL)
    // Get VTX updates
    spektrumVtxControl();
#endif
}

static void vtxUpdateBandAndChannel(uint8_t bandStep, uint8_t channelStep) {
    if (ARMING_FLAG(ARMED)) {
        locked = 1;
    }
    if (!locked && vtxCommonDevice()) {
        vtxSettingsConfigMutable()->band += bandStep;
        vtxSettingsConfigMutable()->channel += channelStep;
    }
}

void vtxIncrementBand(void) {
    vtxUpdateBandAndChannel(+1, 0);
}

void vtxDecrementBand(void) {
    vtxUpdateBandAndChannel(-1, 0);
}

void vtxIncrementChannel(void) {
    vtxUpdateBandAndChannel(0, +1);
}

void vtxDecrementChannel(void) {
    vtxUpdateBandAndChannel(0, -1);
}

void vtxUpdateActivatedChannel(void) {
    if (ARMING_FLAG(ARMED)) {
        locked = 1;
    }
    if (vtxCommonDevice()) {
        // Apply every active condition, as updateActivatedModes() does for mode ranges: stopping at the first
        // match starves later conditions and alternates between two overlapping ones. When two active conditions
        // set the same field, the highest index wins.
        for (uint8_t index = 0; index < MAX_CHANNEL_ACTIVATION_CONDITION_COUNT; index++) {
            const vtxChannelActivationCondition_t *vtxChannelActivationCondition = &vtxConfig()->vtxChannelActivationConditions[index];
            if (isRangeActive(vtxChannelActivationCondition->auxChannelIndex, &vtxChannelActivationCondition->range)) {
                if (!locked) { // once armed, do not change band or channel
                    // a band beyond the device band count is not applied
                    if (vtxChannelActivationCondition->band > 0 && vtxChannelActivationCondition->band <= vtxCommonDevice()->capability.bandCount) {
                        vtxSettingsConfigMutable()->band = vtxChannelActivationCondition->band;
                    }
                    if (vtxChannelActivationCondition->channel > 0) {
                        vtxSettingsConfigMutable()->channel = vtxChannelActivationCondition->channel;
                    }
                }
                // vtx power can be changed in flight
                if (vtxChannelActivationCondition->power > 0) {
                    vtxSettingsConfigMutable()->power = vtxChannelActivationCondition->power;
                }
            }
        }
    }
    static bool wasArmed = false;
    const bool armed = ARMING_FLAG(ARMED);
    if (armed && (!wasArmed || armingWindowOpen)) {
        // Arming, or a change of the effective power (a power switch, the pit-frequency override) before the shared loop
        // requested the arming power: the arming request is the effective power now.
        armingPower = vtxGetEffectiveSettings().power;
        armingWindowOpen = true;
    }
    wasArmed = armed;
}

void vtxCycleBandOrChannel(const uint8_t bandStep, const uint8_t channelStep) {
    const vtxDevice_t *vtxDevice = vtxCommonDevice();
    if (vtxDevice) {
        uint8_t band = 0, channel = 0;
        vtxDeviceCapability_t capability;
        const bool haveAllNeededInfo = vtxCommonGetBandAndChannel(vtxDevice, &band, &channel) && vtxCommonGetDeviceCapability(vtxDevice, &capability);
        if (!haveAllNeededInfo) {
            return;
        }
        int newChannel = channel + channelStep;
        if (newChannel > capability.channelCount) {
            newChannel = 1;
        } else if (newChannel < 1) {
            newChannel = capability.channelCount;
        }
        int newBand = band + bandStep;
        if (newBand > capability.bandCount) {
            newBand = 1;
        } else if (newBand < 1) {
            newBand = capability.bandCount;
        }
        vtxSettingsConfigMutable()->band = newBand;
        vtxSettingsConfigMutable()->channel = newChannel;
    }
}

// Lowest and highest power index the device accepts.
// RTC6705 indexes are zero-origin (VTX_RTC6705_MIN_POWER to count - 1); the minimum is 1 on a build where index 0 cannot switch the chip off.
// SmartAudio, Tramp and Beesign are one-origin (1 to count) and ignore index 0.
static bool vtxGetPowerRange(const vtxDevice_t *vtxDevice, int *minPower, int *maxPower) {
    vtxDeviceCapability_t capability;
    if (!vtxCommonGetDeviceCapability(vtxDevice, &capability)) {
        return false;
    }
    if (vtxCommonGetDeviceType(vtxDevice) == VTXDEV_RTC6705) {
#ifdef USE_VTX_RTC6705
        *minPower = VTX_RTC6705_MIN_POWER;
#else
        *minPower = 0;
#endif
        *maxPower = capability.powerCount - 1;
    } else {
        *minPower = 1;
        *maxPower = capability.powerCount;
    }
    return true;
}

bool vtxIsPowerIndexValid(const vtxDevice_t *vtxDevice, uint8_t power) {
    int minPower, maxPower;
    return vtxGetPowerRange(vtxDevice, &minPower, &maxPower) && power >= minPower && power <= maxPower;
}

void vtxCyclePower(const uint8_t powerStep) {
    const vtxDevice_t *vtxDevice = vtxCommonDevice();
    if (vtxDevice) {
        uint8_t power = 0;
        int minPower, maxPower;
        const bool haveAllNeededInfo = vtxCommonGetPowerIndex(vtxDevice, &power) && vtxGetPowerRange(vtxDevice, &minPower, &maxPower);
        if (!haveAllNeededInfo) {
            return;
        }
        int newPower = power + powerStep;
        if (newPower > maxPower) {
            newPower = minPower;
        }
        vtxSettingsConfigMutable()->power = newPower;
    }
}

/**
 * Allow VTX channel/band/rf power/on-off and save via a single button.
 *
 * The LED1 flashes a set number of times, followed by a short pause, one per second.  The amount of flashes decreases over time while
 * the button is held to indicate the action that will be performed upon release.
 * The actions are ordered by most-frequently used action.  i.e. you change channel more frequently than band.
 *
 * The vtx settings can be changed while the VTX is OFF.
 * If the VTX is OFF when the settings are saved the VTX will be OFF on the next boot, likewise
 * If the VTX is ON when the settings are saved the VTX will be ON on the next boot.
 *
 * Future: It would be nice to re-use the code in statusindicator.c and blink-codes but target a different LED instead of the simple timed
 * behaviour of the LED1 here.
 *
 * Future: Blink out the state after changing it.
 */
void handleVTXControlButton(void) {
#if defined(USE_VTX_RTC6705) && defined(BUTTON_A_PIN)
    bool buttonWasPressed = false;
    const timeMs_t start = millis();
    timeMs_t ledToggleAt = start;
    bool ledEnabled = false;
    uint8_t flashesDone = 0;
    uint8_t actionCounter = 0;
    bool buttonHeld;
    while ((buttonHeld = buttonAPressed())) {
        const timeMs_t end = millis();
        int32_t diff = cmp32(end, start);
        if (diff > 25 && diff <= 1000) {
            actionCounter = 4;
        } else if (diff > 1000 && diff <= 3000) {
            actionCounter = 3;
        } else if (diff > 3000 && diff <= 5000) {
            actionCounter = 2;
        } else if (diff > 5000) {
            actionCounter = 1;
        }
        if (actionCounter) {
            diff = cmp32(ledToggleAt, end);
            if (diff < 0) {
                ledEnabled = !ledEnabled;
                const uint8_t updateDuration = 60;
                ledToggleAt = end + updateDuration;
                if (ledEnabled) {
                    LED1_ON;
                } else {
                    LED1_OFF;
                    flashesDone++;
                }
                if (flashesDone == actionCounter) {
                    ledToggleAt += (1000 - ((flashesDone * updateDuration) * 2));
                    flashesDone = 0;
                }
            }
            buttonWasPressed = true;
        }
    }
    if (!buttonWasPressed) {
        return;
    }
    LED1_OFF;
    switch (actionCounter) {
    case 4:
        vtxCycleBandOrChannel(0, +1);
        break;
    case 3:
        vtxCycleBandOrChannel(+1, 0);
        break;
    case 2:
        vtxCyclePower(+1);
        break;
    case 1:
        saveConfigAndNotify();
        break;
    }
#endif
}

#endif
