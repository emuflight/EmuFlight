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

/* Created by jflyper */

#include <stdbool.h>
#include <stdint.h>
#include <ctype.h>
#include <string.h>

#include "platform.h"

#if defined(USE_VTX_BEESIGN) && defined(USE_VTX_CONTROL)

#include "build/debug.h"

#include "common/maths.h"
#include "common/utils.h"

#include "cms/cms_menu_vtx_tramp.h"

#include "drivers/beesign.h"
#include "drivers/vtx_common.h"

#include "io/serial.h"
#include "io/vtx_tramp.h"
#include "io/vtx_control.h"
#include "io/vtx.h"
#include "io/vtx_string.h"
#include "io/vtx_beesign.h"

#if defined(USE_CMS) || defined(USE_VTX_COMMON)

const uint16_t bsPowerTable[] = {
    25, 100, 200, 400, 600
};

const char * const bsPowerNames[] = {
    "OFF",  "LV1", "LV2", "LV3", "LV4", "LV5", "PIT MODE"
};

const char * const bsModeNames[] = {
    "RACE", "MANUAL", "POR"
};
#endif

#ifdef USE_VTX_COMMON
static const vtxVTable_t bsVTable;    // Forward
static vtxDevice_t vtxBeesign = {
    .vTable = &bsVTable,
    .capability.bandCount = BEESIGN_BAND_COUNT,
    .capability.channelCount = BEESIGN_CHANNEL_COUNT,
    .capability.powerCount = BEESIGN_POWER_COUNT,
    .bandNames = (char **)vtx58BandNames,
    .channelNames = (char **)vtx58ChannelNames,
    .powerNames = (char **)bsPowerNames,
};
#endif

void vtxBSProcess(vtxDevice_t *vtxDevice, timeUs_t currentTimeUs) {
    UNUSED(vtxDevice);
    UNUSED(currentTimeUs);
    // while (serialRxBytesWaiting(beesignSerialPort) > 0) {
    //     const uint8_t ch = serialRead(beesignSerialPort);
    //     bsReceiveFramer(ch);
    // }
}

#ifdef USE_VTX_COMMON
// Interface to common VTX API

vtxDevType_e vtxBSGetDeviceType(const vtxDevice_t *vtxDevice) {
    UNUSED(vtxDevice);
    return VTXDEV_BEESIGN;
}

static bool vtxBSIsReady(const vtxDevice_t *vtxDevice) {
    return vtxDevice != NULL && !(bsDevice.version == 0);
}

static uint8_t bsResendCount;
static uint8_t bsModeResendCount;
static uint8_t bsResendBand;
static uint8_t bsResendChannel;

static void vtxBSSetBandAndChannel(vtxDevice_t *vtxDevice, uint8_t band, uint8_t channel) {
    UNUSED(vtxDevice);
    if (!bsValidateBandAndChannel(band, channel)) {
        return;
    }
    if (band != bsResendBand || channel != bsResendChannel) {
        bsResendBand = band;
        bsResendChannel = channel;
        bsResendCount = 0;
        bsModeResendCount = 0;
    }
    // The VTX ignores band/channel outside race mode; the channel follows on a later update.
    // Mode and channel sends have separate limits: a VTX the loop cannot tune must not cause
    // a send and a VTX save every loop pass.
    if (bsDevice.mode != BEESIGN_VTX_MODE_RACE) {
        if (bsModeResendCount < BEESIGN_RESEND_MAX) {
            bsModeResendCount++;
            bsSetVtxMode(BEESIGN_VTX_MODE_RACE);
        } else {
            bsGetVtxState();   // keep reading the status so a late success is seen
        }
        return;
    }
    if (bsResendCount >= BEESIGN_RESEND_MAX) {
        bsGetVtxState();
        return;
    }
    bsResendCount++;
    bsSetBandAndChannel(band - 1, channel - 1);
}

static void vtxBSSetPitMode(vtxDevice_t *vtxDevice, uint8_t onoff) {
    UNUSED(vtxDevice);
    if (onoff) {
        bsDevice.lastPower = bsDevice.power;
        vtxSettingsConfigMutable()->power = VTX_PWR_PIT + BEESIGN_MIN_POWER;  // pit mode
    } else {
        vtxSettingsConfigMutable()->power = bsDevice.lastPower;
    }
}


static void vtxBSSetPowerIndex(vtxDevice_t *vtxDevice, uint8_t index) {
    UNUSED(vtxDevice);
    if (index == 0) {
        // beesign doesn't support power off.
        return;
    }
    bsSetPower(index);
}

static void vtxBSSetFreq(vtxDevice_t *vtxDevice, uint16_t freq) {
    // No frequency mode: a table frequency is sent as band/channel, any other is ignored.
    uint8_t band, channel;
    if (vtx58_Freq2Bandchan(freq, &band, &channel)) {
        vtxBSSetBandAndChannel(vtxDevice, band, channel);
    }
}

// True when the VTX is in race mode and reports the table frequency of its channel.
static bool bsDeviceTuned(uint8_t *pBand, uint8_t *pChannel) {
    *pBand = BS_DEVICE_CHVAL_TO_BAND(bsDevice.channel) + 1;
    *pChannel = BS_DEVICE_CHVAL_TO_CHANNEL(bsDevice.channel) + 1;
    return bsDevice.mode == BEESIGN_VTX_MODE_RACE &&
           bsDevice.freq == vtx58_Bandchan2Freq(*pBand, *pChannel);
}

// Reset the resend counts from state the setter never sees: a pilot setting that already
// matches the VTX, and a status that shows the VTX tuned. Every getter calls this.
static void bsResetResendCounts(void) {
    const vtxSettingsConfig_t settings = vtxGetEffectiveSettings();
    // Band 0 is the frequency mode: the setter gets the band and channel of the table frequency.
    uint8_t wantBand = settings.band;
    uint8_t wantChannel = settings.channel;
    const bool wanted = wantBand != 0 || vtx58_Freq2Bandchan(settings.freq, &wantBand, &wantChannel);
    if (wanted && (wantBand != bsResendBand || wantChannel != bsResendChannel)) {
        bsResendBand = wantBand;
        bsResendChannel = wantChannel;
        bsResendCount = 0;
        bsModeResendCount = 0;
    }
    uint8_t band, channel;
    if (bsDeviceTuned(&band, &channel) && band == bsResendBand && channel == bsResendChannel) {
        bsResendCount = 0;
    }
    if (bsDevice.mode == BEESIGN_VTX_MODE_RACE) {
        bsModeResendCount = 0;
    }
}

static bool vtxBSGetBandAndChannel(const vtxDevice_t *vtxDevice, uint8_t *pBand, uint8_t *pChannel) {
    if (!vtxBSIsReady(vtxDevice)) {
        return false;
    }
    bsResetResendCounts();
    // The VTX can report a channel index while it transmits nothing (frequency 0xFFFF).
    // Report band 0 unless the reported frequency is the table frequency of that channel.
    uint8_t band, channel;
    const bool tuned = bsDeviceTuned(&band, &channel);
    *pBand = tuned ? band : 0;
    *pChannel = channel;
    return true;
}

static bool vtxBSGetPowerIndex(const vtxDevice_t *vtxDevice, uint8_t *pIndex) {
    if (!vtxBSIsReady(vtxDevice)) {
        return false;
    }
    *pIndex = bsDevice.power;
    return true;
}

static bool vtxBSGetPitMode(const vtxDevice_t *vtxDevice, uint8_t *pOnOff) {
    if (!vtxBSIsReady(vtxDevice)) {
        return false;
    }
    if (bsDevice.power == VTX_PWR_PIT + BEESIGN_MIN_POWER) {
        *pOnOff = 1;
    } else {
        *pOnOff = 0;
    }
    return true;
}

static bool vtxBSGetFreq(const vtxDevice_t *vtxDevice, uint16_t *pFreq) {
    if (!vtxBSIsReady(vtxDevice)) {
        return false;
    }
    bsResetResendCounts();
    // // if not in user-freq mode then convert band/chan to frequency
    *pFreq = bsDevice.freq;
    return true;
}

bool beesignVtxInit(void) {
    if(!checkBeesignSerialPort()) {
        return false;
    }
    vtxCommonSetDevice(&vtxBeesign);
    // No frequency mode: band 0 becomes the matching band/channel, or the default.
    if (vtxSettingsConfig()->band == 0) {
        uint8_t band, channel;
        if (vtx58_Freq2Bandchan(vtxSettingsConfig()->freq, &band, &channel)) {
            vtxSettingsConfigMutable()->band = band;
            vtxSettingsConfigMutable()->channel = channel;
        } else {
            vtxSettingsConfigMutable()->band = VTX_SETTINGS_DEFAULT_BAND;
            vtxSettingsConfigMutable()->channel = VTX_SETTINGS_DEFAULT_CHANNEL;
            vtxSettingsConfigMutable()->freq = VTX_SETTINGS_DEFAULT_FREQ;
        }
    }
    return true;
}

static const vtxVTable_t bsVTable = {
    .process = vtxBSProcess,
    .getDeviceType = vtxBSGetDeviceType,
    .isReady = vtxBSIsReady,
    .setBandAndChannel = vtxBSSetBandAndChannel,
    .setPowerByIndex = vtxBSSetPowerIndex,
    .setPitMode = vtxBSSetPitMode,
    .setFrequency = vtxBSSetFreq,
    .getBandAndChannel = vtxBSGetBandAndChannel,
    .getPowerIndex = vtxBSGetPowerIndex,
    .getPitMode = vtxBSGetPitMode,
    .getFrequency = vtxBSGetFreq,
};
#endif // VTX_COMMON

#endif // USE_VTX_BEESIGN
