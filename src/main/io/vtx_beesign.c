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

static void vtxBSSetBandAndChannel(vtxDevice_t *vtxDevice, uint8_t band, uint8_t channel) {
    UNUSED(vtxDevice);
    if (!bsValidateBandAndChannel(band, channel)) {
        return;
    }
    // The VTX ignores band/channel outside race mode; the channel follows on a later update.
    if (bsDevice.mode != BEESIGN_VTX_MODE_RACE) {
        bsSetVtxMode(BEESIGN_VTX_MODE_RACE);
        return;
    }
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
    if (vtx58_Freq2BandchanMax(freq, BEESIGN_BAND_COUNT, &band, &channel)) {
        vtxBSSetBandAndChannel(vtxDevice, band, channel);
    }
}

static bool vtxBSGetBandAndChannel(const vtxDevice_t *vtxDevice, uint8_t *pBand, uint8_t *pChannel) {
    if (!vtxBSIsReady(vtxDevice)) {
        return false;
    }
    // if in user-freq mode then report band as zero
    *pBand = (bsDevice.mode == BEESIGN_VTX_MODE_RACE) ?
             (BS_DEVICE_CHVAL_TO_BAND(bsDevice.channel) + 1) : 0;
    *pChannel = BS_DEVICE_CHVAL_TO_CHANNEL(bsDevice.channel) + 1;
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
        if (vtx58_Freq2BandchanMax(vtxSettingsConfig()->freq, BEESIGN_BAND_COUNT, &band, &channel)) {
            vtxSettingsConfigMutable()->band = band;
            vtxSettingsConfigMutable()->channel = channel;
        } else {
            vtxSettingsConfigMutable()->band = VTX_SETTINGS_DEFAULT_BAND;
            vtxSettingsConfigMutable()->channel = VTX_SETTINGS_DEFAULT_CHANNEL;
            vtxSettingsConfigMutable()->freq = VTX_SETTINGS_DEFAULT_FREQ;
        }
    }
    // bsSetVTxUnlock();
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
