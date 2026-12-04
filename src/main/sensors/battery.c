/*
 * This file is part of Cleanflight and Betaflight.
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

#include "stdbool.h"
#include "stdint.h"

#include "platform.h"

#include "build/debug.h"

#include "common/filter.h"
#include "common/maths.h"
#include "common/utils.h"

#include "config/feature.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "drivers/adc.h"

#include "fc/runtime_config.h"
#include "fc/config.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_controls.h"

#include "io/beeper.h"

#include "sensors/battery.h"

/**
 * terminology: meter vs sensors
 *
 * voltage and current sensors are used to collect data.
 * - e.g. voltage at an MCU ADC input pin, value from an ESC sensor.
 *   sensors require very specific configuration, such as resistor values.
 * voltage and current meters are used to process and expose data collected from sensors to the rest of the system.
 * - e.g. a meter exposes normalized, and often filtered, values from a sensor.
 *   meters require different or little configuration.
 *   meters also have different precision concerns, and may use different units to the sensors.
 *
 */

#define VBAT_STABLE_MAX_DELTA 2 // 0.2V in 0.1V steps
#define BATTERY_SWAP_HOLDOFF_US 5000000 // IR sag recovery after disarm must not look like a new pack
#define LVC_AFFECT_TIME 10000000 //10 secs for the LVC to slowly kick in

// Battery monitoring stuff
uint8_t batteryCellCount; // Note: this can be 0 when no battery is detected or when the battery voltage sensor is missing or disabled.
uint16_t batteryWarningVoltage;
uint16_t batteryCriticalVoltage;
static lowVoltageCutoff_t lowVoltageCutoff;
//
static currentMeter_t currentMeter;
static voltageMeter_t voltageMeter;

static batteryState_e batteryState;
static batteryState_e voltageState;
static batteryState_e consumptionState;
static uint16_t batteryRefVoltage; // filtered voltage of the pack when last tracked, frozen while disarmed
static int32_t batteryRefHoldRemainingUs;
static timeUs_t batteryLastStatesUs;
static bool batteryRefTracking;
static bool batteryUnstableSeen; // a swap is a step, a slow discharge stays stable

#ifndef DEFAULT_CURRENT_METER_SOURCE
#ifdef USE_VIRTUAL_CURRENT_METER
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_VIRTUAL
#else
#ifdef USE_MSP_CURRENT_METER
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_MSP
#else
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_NONE
#endif
#endif
#endif

#ifndef DEFAULT_VOLTAGE_METER_SOURCE
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_NONE
#endif

PG_REGISTER_WITH_RESET_TEMPLATE(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 3);

PG_RESET_TEMPLATE(batteryConfig_t, batteryConfig,
                  // voltage
                  .vbatmaxcellvoltage = 43,
                  .vbatmincellvoltage = 33,
                  .vbatwarningcellvoltage = 35,
                  .vbatnotpresentcellvoltage = 30, //A cell below 3 will be ignored
                  .voltageMeterSource = DEFAULT_VOLTAGE_METER_SOURCE,
                  .lvcPercentage = 100, //Off by default at 100%

                  // current
                  .batteryCapacity = 0,
                  .currentMeterSource = DEFAULT_CURRENT_METER_SOURCE,

                  // cells
                  .forceBatteryCellCount = 0, //0 will be ignored

                  // warnings / alerts
                  .useVBatAlerts = true,
                  .useConsumptionAlerts = false,
                  .consumptionWarningPercentage = 10,
                  .vbathysteresis = 1,

                  .vbatfullcellvoltage = 41,

                  .vbatLpfPeriod = 35,
                  .ibatLpfPeriod = 10,
                  .vbatDurationForWarning = 0,
                  .vbatDurationForCritical = 0,
                 );

void batteryUpdateVoltage(timeUs_t currentTimeUs) {
    UNUSED(currentTimeUs);
    switch (batteryConfig()->voltageMeterSource) {
#ifdef USE_ESC_SENSOR
    case VOLTAGE_METER_ESC:
        if (feature(FEATURE_ESC_SENSOR)) {
            voltageMeterESCRefresh();
            voltageMeterESCReadCombined(&voltageMeter);
        }
        break;
#endif
    case VOLTAGE_METER_ADC:
        voltageMeterADCRefresh();
        voltageMeterADCRead(VOLTAGE_SENSOR_ADC_VBAT, &voltageMeter);
        break;
    default:
    case VOLTAGE_METER_NONE:
        voltageMeterReset(&voltageMeter);
        break;
    }
    if (debugMode == DEBUG_BATTERY) {
        debug[0] = voltageMeter.unfiltered;
        debug[1] = voltageMeter.filtered;
    }
}

static void updateBatteryBeeperAlert(void) {
    switch (getBatteryState()) {
    case BATTERY_WARNING:
        beeper(BEEPER_BAT_LOW);
        break;
    case BATTERY_CRITICAL:
        beeper(BEEPER_BAT_CRIT_LOW);
        break;
    case BATTERY_OK:
    case BATTERY_NOT_PRESENT:
    case BATTERY_INIT:
        break;
    }
}

static bool isVoltageStable(void) {
    return ABS(voltageMeter.filtered - voltageMeter.unfiltered) <= VBAT_STABLE_MAX_DELTA;
}

static bool isVoltageFromBat(void) {
    // We want to disable battery getting detected around USB voltage or 0V
    return (voltageMeter.filtered >= batteryConfig()->vbatnotpresentcellvoltage  // Above ~0V
            && voltageMeter.filtered <= batteryConfig()->vbatmaxcellvoltage)  // 1s max cell voltage check
           || voltageMeter.filtered > batteryConfig()->vbatnotpresentcellvoltage * 2; // USB voltage - 2s or more check
}

static bool isBatterySwapped(void) {
    // A pack swap bridged by the filter capacitor never shows the not-present voltage window
    return voltageState < BATTERY_NOT_PRESENT && !batteryRefTracking && batteryUnstableSeen
           && ABS((int)voltageMeter.filtered - (int)batteryRefVoltage) >= batteryConfig()->vbatmincellvoltage;
}

void batteryUpdatePresence(void) {
    if (
        (voltageState == BATTERY_NOT_PRESENT || voltageState == BATTERY_INIT || isBatterySwapped()) && isVoltageFromBat() && isVoltageStable()
    ) {
        // Battery has just been connected - calculate cells, warning voltages and reset state
        consumptionState = voltageState = BATTERY_OK;
        if (batteryConfig()->forceBatteryCellCount != 0) {
            batteryCellCount = batteryConfig()->forceBatteryCellCount;
        } else {
            uint8_t cells = (voltageMeter.filtered / batteryConfig()->vbatmaxcellvoltage) + 1;
            if (cells > MAX_AUTO_DETECT_CELL_COUNT) {
                // something is wrong, we expect MAX_CELL_COUNT cells maximum (and autodetection will be problematic at 6+ cells)
                cells = MAX_AUTO_DETECT_CELL_COUNT;
            }
            batteryCellCount = cells;
            if (!ARMING_FLAG(ARMED)) {
                changePidProfileFromCellCount(batteryCellCount);
            }
        }
        batteryWarningVoltage = batteryCellCount * batteryConfig()->vbatwarningcellvoltage;
        batteryCriticalVoltage = batteryCellCount * batteryConfig()->vbatmincellvoltage;
        lowVoltageCutoff.percentage = 100;
        lowVoltageCutoff.startTime = 0;
        batteryRefVoltage = voltageMeter.filtered;
        batteryUnstableSeen = false;
        lowVoltageCutoff.enabled = false;
    } else if (
        voltageState != BATTERY_NOT_PRESENT && isVoltageStable() && !isVoltageFromBat()
    ) {
        /* battery has been disconnected - can take a while for filter cap to disharge so we use a threshold of batteryConfig()->vbatnotpresentcellvoltage */
        consumptionState = voltageState = BATTERY_NOT_PRESENT;
        batteryCellCount = 0;
        batteryWarningVoltage = 0;
        batteryCriticalVoltage = 0;
    }
    if (debugMode == DEBUG_BATTERY) {
        debug[2] = batteryCellCount;
        debug[3] = isVoltageStable();
    }
}

static void batteryUpdateVoltageState(void) {
    // alerts are currently used by beeper, osd and other subsystems
    static uint32_t lastVoltageChangeMs;
    switch (voltageState) {
    case BATTERY_OK:
        if (voltageMeter.filtered <= (batteryWarningVoltage - batteryConfig()->vbathysteresis)) {
            if (cmp32(millis(), lastVoltageChangeMs) >= batteryConfig()->vbatDurationForWarning * 100) {
                voltageState = BATTERY_WARNING;
            }
        } else {
            lastVoltageChangeMs = millis();
        }
        break;
    case BATTERY_WARNING:
        if (voltageMeter.filtered <= (batteryCriticalVoltage - batteryConfig()->vbathysteresis)) {
            if (cmp32(millis(), lastVoltageChangeMs) >= batteryConfig()->vbatDurationForCritical * 100) {
                voltageState = BATTERY_CRITICAL;
            }
        } else {
            if (voltageMeter.filtered > batteryWarningVoltage) {
                voltageState = BATTERY_OK;
            }
            lastVoltageChangeMs = millis();
        }
        break;
    case BATTERY_CRITICAL:
        if (voltageMeter.filtered > batteryCriticalVoltage) {
            voltageState = BATTERY_WARNING;
            lastVoltageChangeMs = millis();
        }
        break;
    default:
        break;
    }
}

static void batteryUpdateLVC(timeUs_t currentTimeUs) {
    if (batteryConfig()->lvcPercentage < 100) {
        if (voltageState == BATTERY_CRITICAL && !lowVoltageCutoff.enabled) {
            lowVoltageCutoff.enabled = true;
            lowVoltageCutoff.startTime = currentTimeUs;
            lowVoltageCutoff.percentage = 100;
        }
        if (lowVoltageCutoff.enabled) {
            if (cmp32(currentTimeUs, lowVoltageCutoff.startTime) < LVC_AFFECT_TIME) {
                lowVoltageCutoff.percentage = 100 - (cmp32(currentTimeUs, lowVoltageCutoff.startTime) * (100 - batteryConfig()->lvcPercentage) / LVC_AFFECT_TIME);
            } else {
                lowVoltageCutoff.percentage = batteryConfig()->lvcPercentage;
            }
        }
    }
}

static void batteryUpdateConsumptionState(void) {
    if (batteryConfig()->useConsumptionAlerts && batteryConfig()->batteryCapacity > 0 && batteryCellCount > 0) {
        uint8_t batteryPercentageRemaining = calculateBatteryPercentageRemaining();
        if (batteryPercentageRemaining == 0) {
            consumptionState = BATTERY_CRITICAL;
        } else if (batteryPercentageRemaining <= batteryConfig()->consumptionWarningPercentage) {
            consumptionState = BATTERY_WARNING;
        } else {
            consumptionState = BATTERY_OK;
        }
    }
}

static void batteryUpdateSwapReference(timeUs_t currentTimeUs) {
    const int32_t elapsedUs = cmp32(currentTimeUs, batteryLastStatesUs);
    batteryLastStatesUs = currentTimeUs;
    if (ARMING_FLAG(ARMED)) {
        batteryRefHoldRemainingUs = BATTERY_SWAP_HOLDOFF_US;
    } else {
        batteryRefHoldRemainingUs = MAX(batteryRefHoldRemainingUs - elapsedUs, 0);
    }
    batteryRefTracking = batteryRefHoldRemainingUs > 0;
    if (batteryRefTracking) {
        batteryUnstableSeen = false;
        if (voltageState < BATTERY_NOT_PRESENT) {
            batteryRefVoltage = voltageMeter.filtered;
        }
    } else if (!isVoltageStable()) {
        batteryUnstableSeen = true;
    } else if (!batteryUnstableSeen) {
        if (voltageState < BATTERY_NOT_PRESENT) {
            batteryRefVoltage = voltageMeter.filtered; // slow drift without a step is not a swap
        }
    } else if (ABS((int)voltageMeter.filtered - (int)batteryRefVoltage) < batteryConfig()->vbatmincellvoltage) {
        batteryUnstableSeen = false; // a blip that settled back near the reference is not a swap
    }
}

void batteryUpdateStates(timeUs_t currentTimeUs) {
    batteryUpdateSwapReference(currentTimeUs);
    batteryUpdateVoltageState();
    batteryUpdateConsumptionState();
    batteryUpdateLVC(currentTimeUs);
    batteryState = MAX(voltageState, consumptionState);
}

const lowVoltageCutoff_t *getLowVoltageCutoff(void) {
    return &lowVoltageCutoff;
}

batteryState_e getBatteryState(void) {
    return batteryState;
}

batteryState_e getVoltageState(void) {
    return voltageState;
}

batteryState_e getConsumptionState(void) {
    return consumptionState;
}

const char * const batteryStateStrings[] = {"OK", "WARNING", "CRITICAL", "NOT PRESENT", "INIT"};

const char * getBatteryStateString(void) {
    return batteryStateStrings[getBatteryState()];
}

void batteryInit(void) {
    //
    // presence
    //
    batteryState = BATTERY_INIT;
    batteryCellCount = 0;
    batteryRefVoltage = 0;
    batteryRefHoldRemainingUs = 0;
    batteryLastStatesUs = 0;
    batteryRefTracking = false;
    batteryUnstableSeen = false;
    //
    // voltage
    //
    voltageState = BATTERY_INIT;
    batteryWarningVoltage = 0;
    batteryCriticalVoltage = 0;
    lowVoltageCutoff.enabled = false;
    lowVoltageCutoff.percentage = 100;
    lowVoltageCutoff.startTime = 0;
    voltageMeterReset(&voltageMeter);
    switch (batteryConfig()->voltageMeterSource) {
    case VOLTAGE_METER_ESC:
#ifdef USE_ESC_SENSOR
        voltageMeterESCInit();
#endif
        break;
    case VOLTAGE_METER_ADC:
        voltageMeterADCInit();
        break;
    default:
        break;
    }
    //
    // current
    //
    consumptionState = BATTERY_OK;
    currentMeterReset(&currentMeter);
    switch (batteryConfig()->currentMeterSource) {
    case CURRENT_METER_ADC:
        currentMeterADCInit();
        break;
    case CURRENT_METER_VIRTUAL:
#ifdef USE_VIRTUAL_CURRENT_METER
        currentMeterVirtualInit();
#endif
        break;
    case CURRENT_METER_ESC:
#ifdef USE_ESC_SENSOR
        currentMeterESCInit();
#endif
        break;
    case CURRENT_METER_MSP:
#ifdef USE_MSP_CURRENT_METER
        currentMeterMSPInit();
#endif
        break;
    default:
        break;
    }
}

void batteryUpdateCurrentMeter(timeUs_t currentTimeUs) {
    UNUSED(currentTimeUs);
    if (batteryCellCount == 0) {
        currentMeterReset(&currentMeter);
        return;
    }
    static uint32_t ibatLastServiced = 0;
    const int32_t lastUpdateAt = cmp32(currentTimeUs, ibatLastServiced);
    ibatLastServiced = currentTimeUs;
    switch (batteryConfig()->currentMeterSource) {
    case CURRENT_METER_ADC:
        currentMeterADCRefresh(lastUpdateAt);
        currentMeterADCRead(&currentMeter);
        break;
    case CURRENT_METER_VIRTUAL: {
#ifdef USE_VIRTUAL_CURRENT_METER
        throttleStatus_e throttleStatus = calculateThrottleStatus();
        bool throttleLowAndMotorStop = (throttleStatus == THROTTLE_LOW && feature(FEATURE_MOTOR_STOP));
        int32_t throttleOffset = (int32_t)rcCommand[THROTTLE] - 1000;
        currentMeterVirtualRefresh(lastUpdateAt, ARMING_FLAG(ARMED), throttleLowAndMotorStop, throttleOffset);
        currentMeterVirtualRead(&currentMeter);
#endif
        break;
    }
    case CURRENT_METER_ESC:
#ifdef USE_ESC_SENSOR
        if (feature(FEATURE_ESC_SENSOR)) {
            currentMeterESCRefresh(lastUpdateAt);
            currentMeterESCReadCombined(&currentMeter);
        }
#endif
        break;
    case CURRENT_METER_MSP:
#ifdef USE_MSP_CURRENT_METER
        currentMeterMSPRefresh(currentTimeUs);
        currentMeterMSPRead(&currentMeter);
#endif
        break;
    default:
    case CURRENT_METER_NONE:
        currentMeterReset(&currentMeter);
        break;
    }
}

float calculateBatteryCompensationFactor()
{
    if (currentControlRateProfile->vbat_comp_type == VBAT_COMP_TYPE_OFF
        || batteryConfig()->voltageMeterSource == VOLTAGE_METER_NONE
        || batteryCellCount == 0) {
        return 1.0f;
    }

    float vbat = (float) voltageMeter.filtered / batteryCellCount;
    vbat = constrainf(vbat, batteryConfig()->vbatmincellvoltage, batteryConfig()->vbatmaxcellvoltage);

    float factor = currentControlRateProfile->vbat_comp_ref / vbat;

    switch (currentControlRateProfile->vbat_comp_type) {
        case VBAT_COMP_TYPE_BOOST:
            return MAX(factor, 1.0f);
        case VBAT_COMP_TYPE_LIMIT:
            return MIN(factor, 1.0f);
        case VBAT_COMP_TYPE_BOTH: // or it would be unused
        default:
            return factor;
    }
}

uint8_t calculateBatteryPercentageRemaining(void) {
    uint8_t batteryPercentage = 0;
    if (batteryCellCount > 0) {
        uint16_t batteryCapacity = batteryConfig()->batteryCapacity;
        if (batteryCapacity > 0) {
            batteryPercentage = constrain(((float)batteryCapacity - currentMeter.mAhDrawn) * 100 / batteryCapacity, 0, 100);
        } else {
            batteryPercentage = constrain((((uint32_t)voltageMeter.filtered - (batteryConfig()->vbatmincellvoltage * batteryCellCount)) * 100) / ((batteryConfig()->vbatmaxcellvoltage - batteryConfig()->vbatmincellvoltage) * batteryCellCount), 0, 100);
        }
    }
    return batteryPercentage;
}

void batteryUpdateAlarms(void) {
    // use the state to trigger beeper alerts
    if (batteryConfig()->useVBatAlerts) {
        updateBatteryBeeperAlert();
    }
}

bool isBatteryVoltageConfigured(void) {
    return batteryConfig()->voltageMeterSource != VOLTAGE_METER_NONE;
}

uint16_t getBatteryVoltage(void) {
    return voltageMeter.filtered;
}

uint16_t getBatteryVoltageLatest(void) {
    return voltageMeter.unfiltered;
}

uint8_t getBatteryCellCount(void) {
    return batteryCellCount;
}

uint16_t getBatteryAverageCellVoltage(void) {
    return voltageMeter.filtered / batteryCellCount;
}

bool isAmperageConfigured(void) {
    return batteryConfig()->currentMeterSource != CURRENT_METER_NONE;
}

int32_t getAmperage(void) {
    return currentMeter.amperage;
}

int32_t getAmperageLatest(void) {
    return currentMeter.amperageLatest;
}

int32_t getMAhDrawn(void) {
    return currentMeter.mAhDrawn;
}
