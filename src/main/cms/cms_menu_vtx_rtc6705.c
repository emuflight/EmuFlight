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
#include <ctype.h>

#include "platform.h"

#if defined(USE_CMS) && defined(USE_VTX_RTC6705)

#include "common/maths.h"
#include "common/printf.h"
#include "common/utils.h"

#include "cms/cms.h"
#include "cms/cms_types.h"

#include "drivers/vtx_common.h"

#include "fc/config.h"

#include "io/vtx_string.h"
#include "io/vtx_rtc6705.h"
#include "io/vtx.h"

static uint8_t cmsx_vtxBand;
static uint8_t cmsx_vtxChannel;
static uint8_t cmsx_vtxPower;

static OSD_TAB_t entryVtxBand =         {&cmsx_vtxBand, VTX_RTC6705_BAND_COUNT - 1, &vtx58BandNames[1]};
static OSD_UINT8_t entryVtxChannel =    {&cmsx_vtxChannel, 1, VTX_SETTINGS_CHANNEL_COUNT, 1};
#ifdef RTC6705_POWER_PIN
static uint8_t cmsx_vtxPit;
static const char * const cmsxVtxPitNames[] = {"OFF", "ON "};
static OSD_TAB_t entryVtxPit = {&cmsx_vtxPit, 1, cmsxVtxPitNames};
#endif
static OSD_TAB_t entryVtxPower =        {&cmsx_vtxPower, VTX_RTC6705_POWER_COUNT - 1 - VTX_RTC6705_MIN_POWER, &rtc6705PowerNames[VTX_RTC6705_MIN_POWER]};

static void cmsx_Vtx_ConfigRead(void) {
    uint8_t band = vtxSettingsConfig()->band;
    uint8_t channel = vtxSettingsConfig()->channel;
    // Band 0 is custom-frequency mode, which this device does not offer: show the band and channel of the stored frequency.
    if (band == 0 && !vtx58_Freq2BandchanMax(vtxSettingsConfig()->freq, VTX_RTC6705_BAND_COUNT, &band, &channel)) {
        band = VTX_SETTINGS_DEFAULT_BAND;
        channel = VTX_SETTINGS_DEFAULT_CHANNEL;
    }
    cmsx_vtxBand = band - 1;
    cmsx_vtxChannel = channel;
    // MSP or an aux condition can store a power this device does not offer: keep the table index in range.
    cmsx_vtxPower = constrain(vtxSettingsConfig()->power, VTX_RTC6705_MIN_POWER, VTX_RTC6705_POWER_COUNT - 1) - VTX_RTC6705_MIN_POWER;
#ifdef RTC6705_POWER_PIN
    cmsx_vtxPit = 0;
    const vtxDevice_t *vtxDevice = vtxCommonDevice();
    // A target can register another VTX type; this menu drives the RTC6705 only.
    if (vtxDevice && vtxCommonGetDeviceType(vtxDevice) == VTXDEV_RTC6705) {
        vtxCommonGetPitMode(vtxDevice, &cmsx_vtxPit);
    }
#endif
}

static void cmsx_Vtx_ConfigWriteback(void) {
    // update vtx_ settings
    vtxSettingsConfigMutable()->band = cmsx_vtxBand + 1;
    vtxSettingsConfigMutable()->channel = cmsx_vtxChannel;
    vtxSettingsConfigMutable()->power = cmsx_vtxPower + VTX_RTC6705_MIN_POWER;
    vtxSettingsConfigMutable()->freq = vtx58_Bandchan2Freq(cmsx_vtxBand + 1, cmsx_vtxChannel);
    saveConfigAndNotify();
}

static long cmsx_Vtx_onEnter(void) {
    cmsx_Vtx_ConfigRead();
    return 0;
}

static long cmsx_Vtx_onExit(const OSD_Entry *self) {
    UNUSED(self);
    vtxDevice_t *vtxDevice = vtxCommonDevice();
    // A target can register SmartAudio or Tramp instead; their power range differs, so this menu leaves their settings alone.
    if (vtxDevice && vtxCommonGetDeviceType(vtxDevice) != VTXDEV_RTC6705) {
        return 0;
    }
    cmsx_Vtx_ConfigWriteback();
#ifdef RTC6705_POWER_PIN
    if (vtxDevice) {
        // The power the shared loop requests, so low power on disarm is kept.
        const uint8_t power = vtxGetEffectiveSettings().power;
        // The chip must not power on for a moment between the two changes: power first when pit mode ends, pit first when it starts.
        if (cmsx_vtxPit) {
            vtxCommonSetPitMode(vtxDevice, 1);
            vtxCommonSetPowerByIndex(vtxDevice, power);
        } else {
            vtxCommonSetPowerByIndex(vtxDevice, power);
            vtxCommonSetPitMode(vtxDevice, 0);
        }
    }
#endif
    return 0;
}


static const OSD_Entry cmsx_menuVtxEntries[] = {
    {"--- VTX ---", OME_Label, NULL, NULL, 0},
    {"BAND", OME_TAB, NULL, &entryVtxBand, 0},
    {"CHANNEL", OME_UINT8, NULL, &entryVtxChannel, 0},
    {"POWER", OME_TAB, NULL, &entryVtxPower, 0},
#ifdef RTC6705_POWER_PIN
    {"PIT", OME_TAB, NULL, &entryVtxPit, 0},
#endif
    {"BACK", OME_Back, NULL, NULL, 0},
    {NULL, OME_END, NULL, NULL, 0}
};

const CMS_Menu cmsx_menuVtxRTC6705 = {
#ifdef CMS_MENU_DEBUG
    .GUARD_text = "MENUVTX",
    .GUARD_type = OME_MENU,
#endif
    .onEnter = cmsx_Vtx_onEnter,
    .onExit = cmsx_Vtx_onExit,
    .entries = cmsx_menuVtxEntries
};

#endif // CMS
