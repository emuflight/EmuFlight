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
#include <string.h>
#include <math.h>
#include <stdlib.h>

#include "platform.h"

#include "blackbox/blackbox.h"

#include "build/build_config.h"
#include "build/debug.h"
#include "build/version.h"

#include "common/axis.h"
#include "common/bitarray.h"
#include "common/color.h"
#include "common/maths.h"
#include "common/streambuf.h"
#include "common/huffman.h"

#include "config/config_eeprom.h"
#include "config/feature.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/bus_i2c.h"
#include "drivers/camera_control.h"
#include "drivers/compass/compass.h"
#include "drivers/flash.h"
#include "drivers/io.h"
#include "drivers/max7456.h"
#include "drivers/pwm_output.h"
#include "drivers/sdcard.h"
#include "drivers/serial.h"
#include "drivers/serial_escserial.h"
#include "drivers/system.h"
#include "drivers/transponder_ir.h"
#include "drivers/usb_msc.h"
#include "drivers/vtx_common.h"

#include "fc/board_info.h"
#include "fc/config.h"
#include "fc/controlrate_profile.h"
#include "fc/fc_core.h"
#include "fc/fc_rc.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/position.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/servos.h"
#include "flight/gps_rescue.h"

#include "interface/msp.h"
#include "interface/msp_box.h"
#include "interface/msp_protocol.h"
#include "interface/msp_compass.h"
#include "interface/msp_gps.h"
#include "interface/msp_reboot.h"

#include "io/asyncfatfs/asyncfatfs.h"
#include "io/beeper.h"
#include "io/flashfs.h"
#include "io/gimbal.h"
#include "io/gps.h"
#include "io/ledstrip.h"
#include "io/motors.h"
#include "io/osd.h"
#include "io/serial.h"
#include "io/serial_4way.h"
#include "io/servos.h"
#include "io/transponder_ir.h"
#include "io/usb_msc.h"
#include "io/vtx_control.h"
#include "io/vtx.h"
#include "io/vtx_string.h"

#include "msp/msp_serial.h"

#include "pg/beeper.h"
#include "pg/board.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/rx.h"
#include "pg/rx_spi.h"
#include "pg/rx_spi_expresslrs.h"
#include "pg/usb.h"
#include "pg/vcd.h"

#include "rx/rx.h"
#include "rx/msp.h"

#include "scheduler/scheduler.h"

#include "sensors/battery.h"

#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/boardalignment.h"
#include "sensors/esc_sensor.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"
#include "sensors/rangefinder.h"
#include "sensors/sensors.h"

#include "telemetry/telemetry.h"

#ifdef USE_HARDWARE_REVISION_DETECTION
#include "hardware_revision.h"
#endif

#ifdef USE_GYRO_IMUF9001
#include "drivers/accgyro/accgyro_imuf9001.h"
#endif //USE_GYRO_IMUF9001

static const char * const flightControllerIdentifier = BUTTERFLIGHT_IDENTIFIER; // 4 UPPER CASE alpha numeric characters that identify the flight controller.

enum {
    MSP_REBOOT_FIRMWARE = 0,
    MSP_REBOOT_BOOTLOADER,
    MSP_REBOOT_MSC,
    MSP_REBOOT_MSC_UTC,
    MSP_REBOOT_BOOTLOADER_FLASH,
    MSP_REBOOT_COUNT,
};

static uint8_t rebootMode;

static int mspDescriptorCounter = 0;

mspDescriptor_t mspDescriptorAlloc(void)
{
    if (mspDescriptorCounter >= (int)(sizeof(uint32_t) * 8)) {
        return MSP_DESCRIPTOR_INVALID;
    }
    return (mspDescriptor_t)mspDescriptorCounter++;
}

static uint32_t mspArmingDisableFlags = 0;

static void mspArmingDisableByDescriptor(mspDescriptor_t desc)
{
    if (desc < 0 || desc >= (int)(sizeof(uint32_t) * 8)) {
        return;
    }
    mspArmingDisableFlags |= ((uint32_t)1 << desc);
}

static void mspArmingEnableByDescriptor(mspDescriptor_t desc)
{
    if (desc < 0 || desc >= (int)(sizeof(uint32_t) * 8)) {
        return;
    }
    mspArmingDisableFlags &= ~((uint32_t)1 << desc);
}

static bool mspIsMspArmingEnabled(void)
{
    return mspArmingDisableFlags == 0;
}

typedef enum {
    MSP_SDCARD_STATE_NOT_PRESENT = 0,
    MSP_SDCARD_STATE_FATAL       = 1,
    MSP_SDCARD_STATE_CARD_INIT   = 2,
    MSP_SDCARD_STATE_FS_INIT     = 3,
    MSP_SDCARD_STATE_READY       = 4
} mspSDCardState_e;

typedef enum {
    MSP_SDCARD_FLAG_SUPPORTTED   = 1
} mspSDCardFlags_e;

typedef enum {
    MSP_FLASHFS_FLAG_READY       = 1,
    MSP_FLASHFS_FLAG_SUPPORTED  = 2
} mspFlashFsFlags_e;

#define RATEPROFILE_MASK (1 << 7)

#define RTC_NOT_SUPPORTED 0xff

#ifdef USE_SERIAL_4WAY_BLHELI_INTERFACE
#define ESC_4WAY 0xff

uint8_t escMode;
uint8_t escPortIndex;

#ifdef USE_ESCSERIAL
static void mspEscPassthroughFn(serialPort_t *serialPort) {
    escEnablePassthrough(serialPort, &motorConfig()->dev, escPortIndex, escMode);
}
#endif

static void mspFc4waySerialCommand(sbuf_t *dst, sbuf_t *src, mspPostProcessFnPtr *mspPostProcessFn) {
    const unsigned int dataSize = sbufBytesRemaining(src);
    if (dataSize == 0) {
        // Legacy format
        escMode = ESC_4WAY;
    } else {
        escMode = sbufReadU8(src);
        escPortIndex = sbufReadU8(src);
    }
    switch (escMode) {
    case ESC_4WAY:
        // get channel number
        // switch all motor lines HI
        // reply with the count of ESC found
        sbufWriteU8(dst, esc4wayInit());
        if (mspPostProcessFn) {
            *mspPostProcessFn = esc4wayProcess;
        }
        break;
#ifdef USE_ESCSERIAL
    case PROTOCOL_SIMONK:
    case PROTOCOL_BLHELI:
    case PROTOCOL_KISS:
    case PROTOCOL_KISSALL:
    case PROTOCOL_CASTLE:
        if (escPortIndex < getMotorCount() || (escMode == PROTOCOL_KISS && escPortIndex == ALL_MOTORS)) {
            sbufWriteU8(dst, 1);
            if (mspPostProcessFn) {
                *mspPostProcessFn = mspEscPassthroughFn;
            }
            break;
        }
        FALLTHROUGH;
#endif
    default:
        sbufWriteU8(dst, 0);
    }
}
#endif //USE_SERIAL_4WAY_BLHELI_INTERFACE

static void mspRebootFn(serialPort_t *serialPort) {
    UNUSED(serialPort);
    if (!mspRebootIsAllowed()) {
        return;
    }
    stopPwmAllMotors();
    switch (rebootMode) {
    case MSP_REBOOT_FIRMWARE:
        systemReset();
        break;
    case MSP_REBOOT_BOOTLOADER:
        systemResetToBootloader(BOOTLOADER_REQUEST_ROM);
        break;
#if defined(USE_FLASH_BOOT_LOADER)
    case MSP_REBOOT_BOOTLOADER_FLASH:
        systemResetToBootloader(BOOTLOADER_REQUEST_FLASH);
        break;
#endif
#if defined(USE_USB_MSC)
    case MSP_REBOOT_MSC:
    case MSP_REBOOT_MSC_UTC:
        systemResetToMsc(0);
        break;
#endif
    default:
        break;
    }
    // control should never return here.
    while (true) ;
}

static void serializeSDCardSummaryReply(sbuf_t *dst) {
#ifdef USE_SDCARD
    uint8_t flags = MSP_SDCARD_FLAG_SUPPORTTED;
    uint8_t state = 0;
    sbufWriteU8(dst, flags);
    // Merge the card and filesystem states together
    if (!sdcard_isInserted()) {
        state = MSP_SDCARD_STATE_NOT_PRESENT;
    } else if (!sdcard_isFunctional()) {
        state = MSP_SDCARD_STATE_FATAL;
    } else {
        switch (afatfs_getFilesystemState()) {
        case AFATFS_FILESYSTEM_STATE_READY:
            state = MSP_SDCARD_STATE_READY;
            break;
        case AFATFS_FILESYSTEM_STATE_INITIALIZATION:
            if (sdcard_isInitialized()) {
                state = MSP_SDCARD_STATE_FS_INIT;
            } else {
                state = MSP_SDCARD_STATE_CARD_INIT;
            }
            break;
        case AFATFS_FILESYSTEM_STATE_FATAL:
        case AFATFS_FILESYSTEM_STATE_UNKNOWN:
        default:
            state = MSP_SDCARD_STATE_FATAL;
            break;
        }
    }
    sbufWriteU8(dst, state);
    sbufWriteU8(dst, afatfs_getLastError());
    // Write free space and total space in kilobytes
    if (state == MSP_SDCARD_STATE_READY) {
        sbufWriteU32(dst, afatfs_getContiguousFreeSpace() / 1024);
        sbufWriteU32(dst, sdcard_getMetadata()->numBlocks / 2); // Block size is half a kilobyte
    } else {
        sbufWriteU32(dst, 0);
        sbufWriteU32(dst, 0);
    }
#else
    sbufWriteU8(dst, 0);
    sbufWriteU8(dst, 0);
    sbufWriteU8(dst, 0);
    sbufWriteU32(dst, 0);
    sbufWriteU32(dst, 0);
#endif
}

static void serializeDataflashSummaryReply(sbuf_t *dst) {
#ifdef USE_FLASHFS
    if (flashfsIsSupported()) {
        uint8_t flags = MSP_FLASHFS_FLAG_SUPPORTED;
        flags |= (flashfsIsReady() ? MSP_FLASHFS_FLAG_READY : 0);
        const flashGeometry_t *geometry = flashfsGetGeometry();
        sbufWriteU8(dst, flags);
        sbufWriteU32(dst, geometry->sectors);
        sbufWriteU32(dst, geometry->totalSize);
        sbufWriteU32(dst, flashfsGetOffset()); // Effectively the current number of bytes stored on the volume
    } else
#endif
        // FlashFS is not configured or valid device is not detected
    {
        sbufWriteU8(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU32(dst, 0);
    }
}

#ifdef USE_FLASHFS
enum compressionType_e {
    NO_COMPRESSION,
    HUFFMAN
};

static void serializeDataflashReadReply(sbuf_t *dst, uint32_t address, const uint16_t size, bool useLegacyFormat, bool allowCompression) {
    BUILD_BUG_ON(MSP_PORT_DATAFLASH_INFO_SIZE < 16);
    uint16_t readLen = size;
    const int bytesRemainingInBuf = sbufBytesRemaining(dst) - MSP_PORT_DATAFLASH_INFO_SIZE;
    if (readLen > bytesRemainingInBuf) {
        readLen = bytesRemainingInBuf;
    }
    // size will be lower than that requested if we reach end of volume
    const uint32_t flashfsSize = flashfsGetSize();
    readLen = flashfsReadLength(flashfsSize, address, readLen);
    sbufWriteU32(dst, address);
    // legacy format does not support compression
#ifdef USE_HUFFMAN
    const uint8_t compressionMethod = (!allowCompression || useLegacyFormat) ? NO_COMPRESSION : HUFFMAN;
#else
    const uint8_t compressionMethod = NO_COMPRESSION;
    UNUSED(allowCompression);
#endif
    if (compressionMethod == NO_COMPRESSION) {
        if (useLegacyFormat) {
            const int bytesRead = flashfsReadAbs(address, sbufPtr(dst), readLen);
            sbufAdvance(dst, bytesRead);
            // pad the buffer with zeros
            for (int i = bytesRead; i < size; i++) {
                sbufWriteU8(dst, 0);
            }
        } else {
            // new format supports variable read lengths; the header carries the length actually read
            const int bytesRead = flashfsReadAbs(address, sbufPtr(dst) + sizeof(uint16_t) + sizeof(uint8_t), readLen);
            sbufWriteU16(dst, (uint16_t)bytesRead);
            sbufWriteU8(dst, NO_COMPRESSION);
            sbufAdvance(dst, bytesRead);
        }
    } else {
#ifdef USE_HUFFMAN
        // compress in 256-byte chunks
        const uint16_t READ_BUFFER_SIZE = 256;
        uint8_t readBuffer[READ_BUFFER_SIZE];
        huffmanState_t state = {
            .bytesWritten = 0,
            .outByte = sbufPtr(dst) + sizeof(uint16_t) + sizeof(uint8_t) + HUFFMAN_INFO_SIZE,
            .outBufLen = readLen,
            .outBit = 0x80,
        };
        *state.outByte = 0;
        uint16_t bytesReadTotal = 0;
        // read until output buffer overflows or flash is exhausted
        while (state.bytesWritten < state.outBufLen && address + bytesReadTotal < flashfsSize) {
            const int bytesRead = flashfsReadAbs(address + bytesReadTotal, readBuffer,
                                                 MIN(sizeof(readBuffer), flashfsSize - address - bytesReadTotal));
            if (bytesRead <= 0) {
                break;
            }
            const int status = huffmanEncodeBufStreaming(&state, readBuffer, bytesRead, huffmanTable);
            if (status == -1) {
                // overflow
                break;
            }
            bytesReadTotal += bytesRead;
        }
        if (state.outBit != 0x80) {
            ++state.bytesWritten;
        }
        // header
        sbufWriteU16(dst, HUFFMAN_INFO_SIZE + state.bytesWritten);
        sbufWriteU8(dst, compressionMethod);
        // payload
        sbufWriteU16(dst, bytesReadTotal);
        sbufAdvance(dst, state.bytesWritten);
#endif
    }
}
#endif // USE_FLASHFS

/*
 * Returns true if the command was processd, false otherwise.
 * May set mspPostProcessFunc to a function to be called once the command has been processed
 */
bool mspCommonProcessOutCommand(uint8_t cmdMSP, sbuf_t *dst, mspPostProcessFnPtr *mspPostProcessFn) {
    UNUSED(mspPostProcessFn);
    switch (cmdMSP) {
    case MSP_API_VERSION:
        sbufWriteU8(dst, MSP_PROTOCOL_VERSION);
        sbufWriteU8(dst, API_VERSION_MAJOR);
        sbufWriteU8(dst, API_VERSION_MINOR);
        sbufWriteU8(dst, API_VERSION_PATCH);
        break;
    case MSP_FC_VARIANT:
        sbufWriteData(dst, flightControllerIdentifier, FLIGHT_CONTROLLER_IDENTIFIER_LENGTH);
        break;
    case MSP_FC_VERSION:
        sbufWriteU8(dst, FC_VERSION_MAJOR);
        sbufWriteU8(dst, FC_VERSION_MINOR);
        sbufWriteU8(dst, FC_VERSION_PATCH_LEVEL);
        break;
    case MSP_BOARD_INFO: {
        sbufWriteData(dst, systemConfig()->boardIdentifier, BOARD_IDENTIFIER_LENGTH);
#ifdef USE_HARDWARE_REVISION_DETECTION
        sbufWriteU16(dst, hardwareRevision);
#else
        sbufWriteU16(dst, 0); // No other build targets currently have hardware revision detection.
#endif
#if defined(USE_OSD) && defined(USE_MAX7456)
        sbufWriteU8(dst, 2);  // 2 == FC with OSD
#else
        sbufWriteU8(dst, 0);  // 0 == FC
#endif
        // Board communication capabilities (uint8)
        // Bit 0: 1 iff the board has VCP
        // Bit 1: 1 iff the board supports software serial
        // Bit 3: 1 iff the board has a flash-resident bootloader (external-flash/EXST targets)
        uint8_t commCapabilities = 0;
#ifdef USE_VCP
        commCapabilities |= 1 << 0;
#endif
#if defined(USE_SOFTSERIAL1) || defined(USE_SOFTSERIAL2)
        commCapabilities |= 1 << 1;
#endif
#if defined(USE_FLASH_BOOT_LOADER)
        commCapabilities |= 1 << 3;
#endif
        sbufWriteU8(dst, commCapabilities);
        // Target name with explicit length
        sbufWriteU8(dst, strlen(targetName));
        sbufWriteData(dst, targetName, strlen(targetName));
#if defined(USE_BOARD_INFO)
        // Board name with explicit length
        char *value = getBoardName();
        sbufWriteU8(dst, strlen(value));
        sbufWriteString(dst, value);
        // Manufacturer id with explicit length
        value = getManufacturerId();
        sbufWriteU8(dst, strlen(value));
        sbufWriteString(dst, value);
#if defined(USE_SIGNATURE)
        // Signature
        sbufWriteData(dst, getSignature(), SIGNATURE_LENGTH);
#endif
        //MSP 1.54
        sbufWriteU16(dst, gyroConfig()->gyroSampleRateHz); //For Configurator PID/Gyro loop selection.
        //End MSP 1.54
#endif // USE_BOARD_INFO
        break;
    }
    case MSP_BUILD_INFO:
        sbufWriteData(dst, buildDate, BUILD_DATE_LENGTH);
        sbufWriteData(dst, buildTime, BUILD_TIME_LENGTH);
        sbufWriteData(dst, shortGitRevision, GIT_SHORT_REVISION_LENGTH);
        break;
    case MSP_ANALOG:
        sbufWriteU8(dst, (uint8_t)constrain(getLegacyBatteryVoltage(), 0, 255)); // in 0.1V steps
        sbufWriteU16(dst, (uint16_t)constrain(getMAhDrawn(), 0, 0xFFFF)); // milliamp hours drawn from battery
        sbufWriteU16(dst, getRssi());
        sbufWriteU16(dst, (int16_t)constrain(getAmperage(), -0x8000, 0x7FFF)); // send current in 0.01 A steps, range is -320A to 320A
        sbufWriteU16(dst, getBatteryVoltage()); // in 0.01V steps
        break;
    case MSP_DEBUG:
        for (int i = 0; i < DEBUG16_VALUE_COUNT; i++) {
            sbufWriteU16(dst, debug[i]);      // 4 variables are here for general monitoring purpose
        }
        break;
    case MSP_UID:
        sbufWriteU32(dst, U_ID_0);
        sbufWriteU32(dst, U_ID_1);
        sbufWriteU32(dst, U_ID_2);
        break;
    case MSP_FEATURE_CONFIG:
        sbufWriteU32(dst, featureMask());
        break;
#ifdef USE_BEEPER
    case MSP_BEEPER_CONFIG:
        sbufWriteU32(dst, beeperConfig()->beeper_off_flags);
        sbufWriteU8(dst, beeperConfig()->dshotBeaconTone);
        sbufWriteU32(dst, beeperConfig()->dshotBeaconOffFlags);
        break;
#endif
    case MSP_BATTERY_STATE: {
        // battery characteristics
        sbufWriteU8(dst, (uint8_t)constrain(getBatteryCellCount(), 0, 255)); // 0 indicates battery not detected.
        sbufWriteU16(dst, batteryConfig()->batteryCapacity); // in mAh
        // battery state
        sbufWriteU8(dst, (uint8_t)constrain(getLegacyBatteryVoltage(), 0, 255)); // in 0.1V steps
        sbufWriteU16(dst, (uint16_t)constrain(getMAhDrawn(), 0, 0xFFFF)); // milliamp hours drawn from battery
        sbufWriteU16(dst, (int16_t)constrain(getAmperage(), -0x8000, 0x7FFF)); // send current in 0.01 A steps, range is -320A to 320A
        // battery alerts
        sbufWriteU8(dst, (uint8_t)getBatteryState());
        // Additional battery voltage field (DJI osd etc) (in 0.01V steps)
        sbufWriteU16(dst, getBatteryVoltage());
        break;
    }
    case MSP_VOLTAGE_METERS: {
        // write out id and voltage meter values, once for each meter we support
        uint8_t count = supportedVoltageMeterCount;
#ifdef USE_ESC_SENSOR
        count -= VOLTAGE_METER_ID_ESC_COUNT - getMotorCount();
#endif
        for (int i = 0; i < count; i++) {
            voltageMeter_t meter;
            uint8_t id = (uint8_t)voltageMeterIds[i];
            voltageMeterRead(id, &meter);
            sbufWriteU8(dst, id);
            sbufWriteU8(dst, (uint8_t)constrain((meter.filtered + 5) / 10, 0, 255)); // in 0.1V steps
        }
        break;
    }
    case MSP_CURRENT_METERS: {
        // write out id and current meter values, once for each meter we support
        uint8_t count = supportedCurrentMeterCount;
#ifdef USE_ESC_SENSOR
        count -= VOLTAGE_METER_ID_ESC_COUNT - getMotorCount();
#endif
        for (int i = 0; i < count; i++) {
            currentMeter_t meter;
            uint8_t id = (uint8_t)currentMeterIds[i];
            currentMeterRead(id, &meter);
            sbufWriteU8(dst, id);
            sbufWriteU16(dst, (uint16_t)constrain(meter.mAhDrawn, 0, 0xFFFF)); // milliamp hours drawn from battery
            sbufWriteU16(dst, (uint16_t)constrain(meter.amperage * 10, 0, 0xFFFF)); // send amperage in 0.001 A steps (mA). Negative range is truncated to zero
        }
        break;
    }
    case MSP_VOLTAGE_METER_CONFIG:
        // by using a sensor type and a sub-frame length it's possible to configure any type of voltage meter,
        // e.g. an i2c/spi/can sensor or any sensor not built directly into the FC such as ESC/RX/SPort/SBus that has
        // different configuration requirements.
        BUILD_BUG_ON(VOLTAGE_SENSOR_ADC_VBAT != 0); // VOLTAGE_SENSOR_ADC_VBAT should be the first index,
        sbufWriteU8(dst, MAX_VOLTAGE_SENSOR_ADC); // voltage meters in payload
        for (int i = VOLTAGE_SENSOR_ADC_VBAT; i < MAX_VOLTAGE_SENSOR_ADC; i++) {
            const uint8_t adcSensorSubframeLength = 1 + 1 + 1 + 1 + 1; // length of id, type, vbatscale, vbatresdivval, vbatresdivmultipler, in bytes
            sbufWriteU8(dst, adcSensorSubframeLength); // ADC sensor sub-frame length
            sbufWriteU8(dst, voltageMeterADCtoIDMap[i]); // id of the sensor
            sbufWriteU8(dst, VOLTAGE_SENSOR_TYPE_ADC_RESISTOR_DIVIDER); // indicate the type of sensor that the next part of the payload is for
            sbufWriteU8(dst, voltageSensorADCConfig(i)->vbatscale);
            sbufWriteU8(dst, voltageSensorADCConfig(i)->vbatresdivval);
            sbufWriteU8(dst, voltageSensorADCConfig(i)->vbatresdivmultiplier);
        }
        // if we had any other voltage sensors, this is where we would output any needed configuration
        break;
    case MSP_CURRENT_METER_CONFIG: {
        // the ADC and VIRTUAL sensors have the same configuration requirements, however this API reflects
        // that this situation may change and allows us to support configuration of any current sensor with
        // specialist configuration requirements.
        int currentMeterCount = 1;
#ifdef USE_VIRTUAL_CURRENT_METER
        currentMeterCount++;
#endif
        sbufWriteU8(dst, currentMeterCount);
        const uint8_t adcSensorSubframeLength = 1 + 1 + 2 + 2; // length of id, type, scale, offset, in bytes
        sbufWriteU8(dst, adcSensorSubframeLength);
        sbufWriteU8(dst, CURRENT_METER_ID_BATTERY_1); // the id of the meter
        sbufWriteU8(dst, CURRENT_SENSOR_ADC); // indicate the type of sensor that the next part of the payload is for
        sbufWriteU16(dst, currentSensorADCConfig()->scale);
        sbufWriteU16(dst, currentSensorADCConfig()->offset);
#ifdef USE_VIRTUAL_CURRENT_METER
        const int8_t virtualSensorSubframeLength = 1 + 1 + 2 + 2; // length of id, type, scale, offset, in bytes
        sbufWriteU8(dst, virtualSensorSubframeLength);
        sbufWriteU8(dst, CURRENT_METER_ID_VIRTUAL_1); // the id of the meter
        sbufWriteU8(dst, CURRENT_SENSOR_VIRTUAL); // indicate the type of sensor that the next part of the payload is for
        sbufWriteU16(dst, currentSensorVirtualConfig()->scale);
        sbufWriteU16(dst, currentSensorVirtualConfig()->offset);
#endif
        // if we had any other current sensors, this is where we would output any needed configuration
        break;
    }
    case MSP_BATTERY_CONFIG:
        sbufWriteU8(dst, (batteryConfig()->vbatmincellvoltage + 5) / 10);
        sbufWriteU8(dst, (batteryConfig()->vbatmaxcellvoltage + 5) / 10);
        sbufWriteU8(dst, (batteryConfig()->vbatwarningcellvoltage + 5) / 10);
        sbufWriteU16(dst, batteryConfig()->batteryCapacity);
        sbufWriteU8(dst, batteryConfig()->voltageMeterSource);
        sbufWriteU8(dst, batteryConfig()->currentMeterSource);
        // 0.01V cell voltages, added in 1.55.5
        sbufWriteU16(dst, batteryConfig()->vbatmincellvoltage);
        sbufWriteU16(dst, batteryConfig()->vbatmaxcellvoltage);
        sbufWriteU16(dst, batteryConfig()->vbatwarningcellvoltage);
        break;
    case MSP_TRANSPONDER_CONFIG: {
#ifdef USE_TRANSPONDER
        // Backward compatibility to BFC 3.1.1 is lost for this message type
        sbufWriteU8(dst, TRANSPONDER_PROVIDER_COUNT);
        for (unsigned int i = 0; i < TRANSPONDER_PROVIDER_COUNT; i++) {
            sbufWriteU8(dst, transponderRequirements[i].provider);
            sbufWriteU8(dst, transponderRequirements[i].dataLength);
        }
        uint8_t provider = transponderConfig()->provider;
        sbufWriteU8(dst, provider);
        if (provider) {
            uint8_t requirementIndex = provider - 1;
            uint8_t providerDataLength = transponderRequirements[requirementIndex].dataLength;
            for (unsigned int i = 0; i < providerDataLength; i++) {
                sbufWriteU8(dst, transponderConfig()->data[i]);
            }
        }
#else
        sbufWriteU8(dst, 0); // no providers
#endif
        break;
    }
    case MSP_OSD_CONFIG: {
#define OSD_FLAGS_OSD_FEATURE           (1 << 0)
#define OSD_FLAGS_RESERVED_1            (1 << 2)
#define OSD_FLAGS_RESERVED_2            (1 << 3)
#define OSD_FLAGS_OSD_HARDWARE_MAX_7456 (1 << 4)
#define OSD_FLAGS_OSD_HARDWARE_BEESIGN  (1 << 5)
        uint8_t osdFlags = 0;
#if defined(USE_OSD)
        osdFlags |= OSD_FLAGS_OSD_FEATURE;
#endif
#ifdef USE_MAX7456
        osdFlags |= OSD_FLAGS_OSD_HARDWARE_MAX_7456;
#endif
        sbufWriteU8(dst, osdFlags);
#ifdef USE_MAX7456
        // send video system (AUTO/PAL/NTSC)
        sbufWriteU8(dst, vcdProfile()->video_system);
#else
        sbufWriteU8(dst, 0);
#endif
#ifdef USE_OSD
        // OSD specific, not applicable to OSD slaves.
        // Configuration
        sbufWriteU8(dst, osdConfig()->units);
        // Alarms
        sbufWriteU8(dst, osdConfig()->rssi_alarm);
        sbufWriteU16(dst, osdConfig()->cap_alarm);
        // Reuse old timer alarm (U16) as OSD_ITEM_COUNT
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, OSD_ITEM_COUNT);
        sbufWriteU16(dst, osdConfig()->alt_alarm);
        // Element position and visibility
        for (int i = 0; i < OSD_ITEM_COUNT; i++) {
            sbufWriteU16(dst, osdConfig()->item_pos[i]);
        }
        // Post flight statistics
        sbufWriteU8(dst, OSD_STAT_COUNT);
        for (int i = 0; i < OSD_STAT_COUNT; i++ ) {
            sbufWriteU8(dst, osdStatGetState(i));
        }
        // Timers
        sbufWriteU8(dst, OSD_TIMER_COUNT);
        for (int i = 0; i < OSD_TIMER_COUNT; i++) {
            sbufWriteU16(dst, osdConfig()->timers[i]);
        }
        // Enabled warnings
        sbufWriteU16(dst, osdConfig()->enabledWarnings);
#endif
        break;
    }
    default:
        return false;
    }
    return true;
}

bool mspProcessOutCommand(uint8_t cmdMSP, sbuf_t *dst) {
    bool unsupportedCommand = false;
    switch (cmdMSP) {
    case MSP_STATUS_EX:
    case MSP_STATUS: {
        boxBitmask_t flightModeFlags;
        const int flagBits = packFlightModeFlags(&flightModeFlags);
        sbufWriteU16(dst, getTaskDeltaTime(TASK_GYROPID));
#ifdef USE_I2C
        sbufWriteU16(dst, i2cGetErrorCounter());
#else
        sbufWriteU16(dst, 0);
#endif
        sbufWriteU16(dst, sensors(SENSOR_ACC) | sensors(SENSOR_BARO) << 1 | sensors(SENSOR_MAG) << 2 | sensors(SENSOR_GPS) << 3 | sensors(SENSOR_RANGEFINDER) << 4 | sensors(SENSOR_GYRO) << 5);
        sbufWriteData(dst, &flightModeFlags, 4);        // unconditional part of flags, first 32 bits
        sbufWriteU8(dst, getCurrentPidProfileIndex());
        sbufWriteU16(dst, constrain(averageSystemLoadPercent, 0, 100));
        if (cmdMSP == MSP_STATUS_EX) {
            sbufWriteU8(dst, PID_PROFILE_COUNT);
            sbufWriteU8(dst, getCurrentControlRateProfileIndex());
        } else {  // MSP_STATUS
            sbufWriteU16(dst, 0); // gyro cycle time
        }
        // write flightModeFlags header. Lowest 4 bits contain number of bytes that follow
        // header is emited even when all bits fit into 32 bits to allow future extension
        int byteCount = (flagBits - 32 + 7) / 8;        // 32 already stored, round up
        byteCount = constrain(byteCount, 0, 15);        // limit to 16 bytes (128 bits)
        sbufWriteU8(dst, byteCount);
        sbufWriteData(dst, ((uint8_t*)&flightModeFlags) + 4, byteCount);
        // Write arming disable flags
        // 1 byte, flag count
        sbufWriteU8(dst, ARMING_DISABLE_FLAGS_COUNT);
        // 4 bytes, flags
        const uint32_t armingDisableFlags = getArmingDisableFlags();
        sbufWriteU32(dst, armingDisableFlags);
        if (cmdMSP == MSP_STATUS_EX) {
            sbufWriteU8(dst, CONTROL_RATE_PROFILE_COUNT);
        }
    }
    break;
    case MSP_RAW_IMU: {
        // Hack scale due to choice of units for sensor data in multiwii
        uint8_t scale = 1;
//#ifndef USE_GYRO_IMUF9001
        if (acc.dev.acc_1G > 512 * 4) {
            scale = 8;
        } else if (acc.dev.acc_1G > 512 * 2) {
            scale = 4;
        } else if (acc.dev.acc_1G >= 512) {
            scale = 2;
        }
//#endif //USE_GYRO_IMUF9001
        for (int i = 0; i < 3; i++) {
            sbufWriteU16(dst, lrintf(acc.accADC[i] / scale));
        }
        for (int i = 0; i < 3; i++) {
#ifdef USE_GYRO_IMUF9001
            sbufWriteU16(dst, gyroRateDps(i) * scale);
#else
            sbufWriteU16(dst, gyroRateDps(i));
#endif
        }
        for (int i = 0; i < 3; i++) {
            sbufWriteU16(dst, lrintf(mag.magADC[i]));
        }
    }
    break;
    case MSP_NAME: {
        // Show warning for DJI OSD instead of pilot name
        // works if osd warnings enabled, osd_warn_dji is on and usb is not connected
        if (osdWarnGetState(OSD_WARNING_DJI)) {
            sbufWriteString(dst, djiWarningBuffer);
            break;
        }
        const int nameLen = strlen(pilotConfig()->name);
        for (int i = 0; i < nameLen; i++) {
            sbufWriteU8(dst, pilotConfig()->name[i]);
        }
    }
    break;
#ifdef USE_SERVOS
    case MSP_SERVO:
        sbufWriteData(dst, &servo, MAX_SUPPORTED_SERVOS * 2);
        break;
    case MSP_SERVO_CONFIGURATIONS:
        for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
            sbufWriteU16(dst, servoParams(i)->min);
            sbufWriteU16(dst, servoParams(i)->max);
            sbufWriteU16(dst, servoParams(i)->middle);
            sbufWriteU8(dst, servoParams(i)->rate);
            sbufWriteU8(dst, servoParams(i)->forwardFromChannel);
            sbufWriteU32(dst, servoParams(i)->reversedSources);
        }
        break;
    case MSP_SERVO_MIX_RULES:
        for (int i = 0; i < MAX_SERVO_RULES; i++) {
            sbufWriteU8(dst, customServoMixers(i)->targetChannel);
            sbufWriteU8(dst, customServoMixers(i)->inputSource);
            sbufWriteU8(dst, customServoMixers(i)->rate);
            sbufWriteU8(dst, customServoMixers(i)->speed);
            sbufWriteU8(dst, customServoMixers(i)->min);
            sbufWriteU8(dst, customServoMixers(i)->max);
            sbufWriteU8(dst, customServoMixers(i)->box);
        }
        break;
#endif
    case MSP_MOTOR:
        for (unsigned i = 0; i < 8; i++) {
            if (i >= MAX_SUPPORTED_MOTORS || !pwmGetMotors()[i].enabled) {
                sbufWriteU16(dst, 0);
                continue;
            }
            sbufWriteU16(dst, convertMotorToExternal(motor[i]));
        }
        break;
    case MSP_RC:
        for (int i = 0; i < rxRuntimeConfig.channelCount; i++) {
            sbufWriteU16(dst, rcData[i]);
        }
        break;
    case MSP_ATTITUDE:
        sbufWriteU16(dst, attitude.values.roll);
        sbufWriteU16(dst, attitude.values.pitch);
        sbufWriteU16(dst, DECIDEGREES_TO_DEGREES(attitude.values.yaw));
        break;
    case MSP_ALTITUDE:
#if defined(USE_BARO) || defined(USE_RANGEFINDER) || defined(USE_GPS)
        sbufWriteU32(dst, getEstimatedAltitude());
#else
        sbufWriteU32(dst, 0);
#endif
        sbufWriteU16(dst, getEstimatedVario());
        break;
    case MSP_SONAR_ALTITUDE:
#if defined(USE_RANGEFINDER)
        sbufWriteU32(dst, rangefinderGetLatestAltitude());
#else
        sbufWriteU32(dst, 0);
#endif
        break;
    case MSP_BOARD_ALIGNMENT_CONFIG:
        sbufWriteU16(dst, boardAlignment()->rollDegrees);
        sbufWriteU16(dst, boardAlignment()->pitchDegrees);
        sbufWriteU16(dst, boardAlignment()->yawDegrees);
        break;
    case MSP_ARMING_CONFIG:
        sbufWriteU8(dst, armingConfig()->auto_disarm_delay);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, imuConfig()->small_angle);
        break;
    case MSP_RC_TUNING:
        //MSP 1.51
        sbufWriteU8(dst, currentControlRateProfile->rates_type);
        //end MSP 1.51
        sbufWriteU8(dst, currentControlRateProfile->rcRates[FD_ROLL]);
        sbufWriteU8(dst, currentControlRateProfile->rcExpo[FD_ROLL]);
        for (int i = 0 ; i < 3; i++) {
            sbufWriteU8(dst, currentControlRateProfile->rates[i]); // R,P,Y see flight_dynamics_index_t
        }
        sbufWriteU8(dst, currentControlRateProfile->dynThrP);
        sbufWriteU8(dst, currentControlRateProfile->thrMid8);
        sbufWriteU8(dst, currentControlRateProfile->thrExpo8);
        sbufWriteU16(dst, currentControlRateProfile->tpa_breakpoint);
        sbufWriteU8(dst, currentControlRateProfile->rcExpo[FD_YAW]);
        sbufWriteU8(dst, currentControlRateProfile->rcRates[FD_YAW]);
        sbufWriteU8(dst, currentControlRateProfile->rcRates[FD_PITCH]);
        sbufWriteU8(dst, currentControlRateProfile->rcExpo[FD_PITCH]);
        // added in 1.41
        sbufWriteU8(dst, currentControlRateProfile->throttle_limit_type);
        sbufWriteU8(dst, currentControlRateProfile->throttle_limit_percent);
        sbufWriteU8(dst, currentControlRateProfile->vbat_comp_type);
        sbufWriteU8(dst, (currentControlRateProfile->vbat_comp_ref + 5) / 10);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        // sitckpids added in 1.46
        sbufWriteU8(dst, currentControlRateProfile->rateDynamics.rateSensCenter);
        sbufWriteU8(dst, currentControlRateProfile->rateDynamics.rateSensEnd);
        sbufWriteU8(dst, currentControlRateProfile->rateDynamics.rateCorrectionCenter);
        sbufWriteU8(dst, currentControlRateProfile->rateDynamics.rateCorrectionEnd);
        sbufWriteU8(dst, currentControlRateProfile->rateDynamics.rateWeightCenter);
        sbufWriteU8(dst, currentControlRateProfile->rateDynamics.rateWeightEnd);
        //MSP 1.51
        sbufWriteU8(dst, currentControlRateProfile->addRollToYawRc);
        sbufWriteU8(dst, currentControlRateProfile->addYawToRollRc);
        //end MSP 1.51
        // 0.01V vbat_comp_ref, added in 1.55.5
        sbufWriteU16(dst, currentControlRateProfile->vbat_comp_ref);
        break;
    case MSP_EMUF:
        sbufWriteU8(dst, currentControlRateProfile->dynThrI);
        sbufWriteU8(dst, currentControlRateProfile->dynThrD);
        break;
    case MSP_PID:
        for (int i = 0; i < 3; i++) {
            sbufWriteU8(dst, currentPidProfile->pid[i].P);
            sbufWriteU8(dst, currentPidProfile->pid[i].I);
            sbufWriteU8(dst, currentPidProfile->pid[i].D);
        }
        break;
    case MSP_PIDNAMES:
        for (const char *c = pidNames; *c; c++) {
            sbufWriteU8(dst, *c);
        }
        break;
    case MSP_PID_CONTROLLER:
        sbufWriteU8(dst, PID_CONTROLLER_BETAFLIGHT);
        break;
    case MSP_MODE_RANGES:
        for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            const modeActivationCondition_t *mac = modeActivationConditions(i);
            const box_t *box = findBoxByBoxId(mac->modeId);
            sbufWriteU8(dst, box->permanentId);
            sbufWriteU8(dst, mac->auxChannelIndex);
            sbufWriteU8(dst, mac->range.startStep);
            sbufWriteU8(dst, mac->range.endStep);
        }
        break;
    case MSP_MODE_RANGES_EXTRA:
        sbufWriteU8(dst, MAX_MODE_ACTIVATION_CONDITION_COUNT); // number of elements, aligned with MSP_MODE_RANGES
        for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            const modeActivationCondition_t *mac = modeActivationConditions(i);
            const box_t *box = findBoxByBoxId(mac->modeId);
            const box_t *linkedBox = findBoxByBoxId(mac->linkedTo);
            sbufWriteU8(dst, box ? box->permanentId : 0);
            sbufWriteU8(dst, mac->modeLogic);
            sbufWriteU8(dst, linkedBox ? linkedBox->permanentId : 0);
        }
        break;
    case MSP_ADJUSTMENT_RANGES:
        for (int i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
            const adjustmentRange_t *adjRange = adjustmentRanges(i);
            sbufWriteU8(dst, adjRange->adjustmentIndex);
            sbufWriteU8(dst, adjRange->auxChannelIndex);
            sbufWriteU8(dst, adjRange->range.startStep);
            sbufWriteU8(dst, adjRange->range.endStep);
            sbufWriteU8(dst, adjRange->adjustmentFunction);
            sbufWriteU8(dst, adjRange->auxSwitchChannelIndex);
        }
        break;
    case MSP_MOTOR_CONFIG:
        sbufWriteU16(dst, motorConfig()->minthrottle);
        sbufWriteU16(dst, motorConfig()->maxthrottle);
        sbufWriteU16(dst, motorConfig()->mincommand);
        sbufWriteU8(dst, getMotorCount());
        break;
#ifdef USE_MAG
    case MSP_COMPASS_CONFIG:
        sbufWriteU16(dst, mspCompassDeclinationFromStored(compassConfig()->mag_declination));
        break;
#endif
#if defined(USE_ESC_SENSOR)
    case MSP_ESC_SENSOR_DATA:
        if (feature(FEATURE_ESC_SENSOR)) {
            sbufWriteU8(dst, getMotorCount());
            for (int i = 0; i < getMotorCount(); i++) {
                const escSensorData_t *escData = getEscSensorData(i);
                sbufWriteU8(dst, escData->temperature);
                sbufWriteU16(dst, escData->rpm);
            }
        } else {
            unsupportedCommand = true;
        }
        break;
#endif
#ifdef USE_GPS
    case MSP_GPS_CONFIG:
        mspGpsWriteConfig(dst, gpsConfig());
        break;
    case MSP_RAW_GPS:
        mspGpsWriteRaw(dst, STATE(GPS_FIX), &gpsSol);
        break;
    case MSP_COMP_GPS:
        sbufWriteU16(dst, GPS_distanceToHome);
        sbufWriteU16(dst, GPS_directionToHome);
        sbufWriteU8(dst, GPS_update & 1);
        break;
    case MSP_GPSSVINFO:
        mspGpsWriteSvInfo(dst);
        break;
#ifdef USE_GPS_RESCUE
    case MSP_GPS_RESCUE:
        sbufWriteU16(dst, gpsRescueConfig()->angle);
        sbufWriteU16(dst, gpsRescueConfig()->initialAltitude);
        sbufWriteU16(dst, gpsRescueConfig()->descentDistance);
        sbufWriteU16(dst, gpsRescueConfig()->rescueGroundspeed);
        sbufWriteU16(dst, gpsRescueConfig()->throttleMin);
        sbufWriteU16(dst, gpsRescueConfig()->throttleMax);
        sbufWriteU16(dst, gpsRescueConfig()->throttleHover);
        sbufWriteU8(dst,  gpsRescueConfig()->sanityChecks);
        sbufWriteU8(dst,  gpsRescueConfig()->minSats);
        break;
    case MSP_GPS_RESCUE_PIDS:
        sbufWriteU16(dst, gpsRescueConfig()->throttleP);
        sbufWriteU16(dst, gpsRescueConfig()->throttleI);
        sbufWriteU16(dst, gpsRescueConfig()->throttleD);
        sbufWriteU16(dst, gpsRescueConfig()->velP);
        sbufWriteU16(dst, gpsRescueConfig()->velI);
        sbufWriteU16(dst, gpsRescueConfig()->velD);
        sbufWriteU16(dst, gpsRescueConfig()->yawP);
        break;
#endif
#endif
    case MSP_ACC_TRIM:
        sbufWriteU16(dst, accelerometerConfig()->accelerometerTrims.values.pitch);
        sbufWriteU16(dst, accelerometerConfig()->accelerometerTrims.values.roll);
        break;
    case MSP_MIXER_CONFIG:
        sbufWriteU8(dst, mixerConfig()->mixerMode);
        sbufWriteU8(dst, mixerConfig()->yaw_motors_reversed);
        break;
    case MSP_RX_CONFIG:
        sbufWriteU8(dst, rxConfig()->serialrx_provider);
        sbufWriteU16(dst, rxConfig()->maxcheck);
        sbufWriteU16(dst, rxConfig()->midrc);
        sbufWriteU16(dst, rxConfig()->mincheck);
        sbufWriteU8(dst, rxConfig()->spektrum_sat_bind);
        sbufWriteU8(dst, rxConfigMutable()->cinematicYaw);
        sbufWriteU16(dst, rxConfig()->rx_min_usec);
        sbufWriteU16(dst, rxConfig()->rx_max_usec);
        sbufWriteU8(dst, rxConfig()->rcInterpolation);
        sbufWriteU8(dst, rxConfig()->rcInterpolationInterval);
        sbufWriteU16(dst, rxConfig()->airModeActivateThreshold * 10 + 1000);
#ifdef USE_RX_SPI
        sbufWriteU8(dst, rxSpiConfig()->rx_spi_protocol);
        sbufWriteU32(dst, rxSpiConfig()->rx_spi_id);
        sbufWriteU8(dst, rxSpiConfig()->rx_spi_rf_channel_count);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU8(dst, rxConfig()->fpvCamAngleDegrees);
        sbufWriteU8(dst, rxConfig()->rcInterpolationChannels);
#if defined(USE_RC_SMOOTHING_FILTER)
        sbufWriteU8(dst, rxConfig()->rc_smoothing_type);
        sbufWriteU8(dst, rxConfig()->rc_smoothing_input_cutoff);
        sbufWriteU8(dst, 0); // was rc_smoothing_derivative_cutoff
        sbufWriteU8(dst, rxConfig()->rc_smoothing_input_type);
        sbufWriteU8(dst, 0); // was rc_smoothing_derivative_type
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
        //MSP 1.51
        sbufWriteU8(dst, rxConfig()->sbus_baud_fast);
        //end MSP 1.51
#if defined(USE_USB_CDC_HID)
        sbufWriteU8(dst, usbDevConfig()->type);
#else
        sbufWriteU8(dst, 0);
#endif
        // Added in MSP API 1.55.3
#ifdef USE_RX_EXPRESSLRS
        sbufWriteData(dst, rxExpressLrsSpiConfig()->UID, sizeof(rxExpressLrsSpiConfig()->UID));
#else
        for (unsigned i = 0; i < 6; i++) {
            sbufWriteU8(dst, 0);
        }
#endif
        break;
    case MSP_FAILSAFE_CONFIG:
        sbufWriteU8(dst, failsafeConfig()->failsafe_delay);
        sbufWriteU8(dst, failsafeConfig()->failsafe_off_delay);
        sbufWriteU16(dst, failsafeConfig()->failsafe_throttle);
        sbufWriteU8(dst, failsafeConfig()->failsafe_switch_mode);
        sbufWriteU16(dst, failsafeConfig()->failsafe_throttle_low_delay);
        sbufWriteU8(dst, failsafeConfig()->failsafe_procedure);
        break;
    case MSP_RXFAIL_CONFIG:
        for (int i = 0; i < rxRuntimeConfig.channelCount; i++) {
            sbufWriteU8(dst, rxFailsafeChannelConfigs(i)->mode);
            sbufWriteU16(dst, RXFAIL_STEP_TO_CHANNEL_VALUE(rxFailsafeChannelConfigs(i)->step));
        }
        break;
    case MSP_RSSI_CONFIG:
        sbufWriteU8(dst, rxConfig()->rssi_channel);
        break;
    case MSP_RX_MAP:
        sbufWriteData(dst, rxConfig()->rcmap, RX_MAPPABLE_CHANNEL_COUNT);
        break;
    case MSP_CF_SERIAL_CONFIG:
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            if (!serialIsPortAvailable(serialConfig()->portConfigs[i].identifier)) {
                continue;
            };
            sbufWriteU8(dst, serialConfig()->portConfigs[i].identifier);
            sbufWriteU32(dst, serialConfig()->portConfigs[i].functionMask);
            sbufWriteU8(dst, serialConfig()->portConfigs[i].msp_baudrateIndex);
            sbufWriteU8(dst, serialConfig()->portConfigs[i].gps_baudrateIndex);
            sbufWriteU8(dst, serialConfig()->portConfigs[i].telemetry_baudrateIndex);
            sbufWriteU8(dst, serialConfig()->portConfigs[i].blackbox_baudrateIndex);
        }
        break;
#ifdef USE_LED_STRIP
    case MSP_LED_COLORS:
        for (int i = 0; i < LED_CONFIGURABLE_COLOR_COUNT; i++) {
            const hsvColor_t *color = &ledStripConfig()->colors[i];
            sbufWriteU16(dst, color->h);
            sbufWriteU8(dst, color->s);
            sbufWriteU8(dst, color->v);
        }
        break;
    case MSP_LED_STRIP_CONFIG:
        for (int i = 0; i < LED_MAX_STRIP_LENGTH; i++) {
            const ledConfig_t *ledConfig = &ledStripConfig()->ledConfigs[i];
            sbufWriteU32(dst, *ledConfig);
        }
        break;
    case MSP_LED_STRIP_MODECOLOR:
        for (int i = 0; i < LED_MODE_COUNT; i++) {
            for (int j = 0; j < LED_DIRECTION_COUNT; j++) {
                sbufWriteU8(dst, i);
                sbufWriteU8(dst, j);
                sbufWriteU8(dst, ledStripConfig()->modeColors[i].color[j]);
            }
        }
        for (int j = 0; j < LED_SPECIAL_COLOR_COUNT; j++) {
            sbufWriteU8(dst, LED_MODE_COUNT);
            sbufWriteU8(dst, j);
            sbufWriteU8(dst, ledStripConfig()->specialColors.color[j]);
        }
        sbufWriteU8(dst, LED_AUX_CHANNEL);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, ledStripConfig()->ledstrip_aux_channel);
        break;
#endif
    case MSP_DATAFLASH_SUMMARY:
        serializeDataflashSummaryReply(dst);
        break;
    case MSP_BLACKBOX_CONFIG:
#ifdef USE_BLACKBOX
        sbufWriteU8(dst, 1); //Blackbox supported
        sbufWriteU8(dst, blackboxConfig()->device);
        sbufWriteU8(dst, 1); // Rate numerator, not used anymore
        sbufWriteU8(dst, blackboxGetRateDenom());
        sbufWriteU16(dst, blackboxConfig()->p_ratio);
#else
        sbufWriteU8(dst, 0); // Blackbox not supported
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU16(dst, 0);
#endif
        break;
    case MSP_SDCARD_SUMMARY:
        serializeSDCardSummaryReply(dst);
        break;
    case MSP_MOTOR_3D_CONFIG:
        sbufWriteU16(dst, flight3DConfig()->deadband3d_low);
        sbufWriteU16(dst, flight3DConfig()->deadband3d_high);
        sbufWriteU16(dst, flight3DConfig()->neutral3d);
        break;
    case MSP_RC_DEADBAND:
        sbufWriteU8(dst, rcControlsConfig()->deadband);
        sbufWriteU8(dst, rcControlsConfig()->yaw_deadband);
        sbufWriteU8(dst, rcControlsConfig()->alt_hold_deadband);
        sbufWriteU16(dst, flight3DConfig()->deadband3d_throttle);
        break;
    case MSP_SENSOR_ALIGNMENT:
        sbufWriteU8(dst, gyroConfig()->gyro_align);
        sbufWriteU8(dst, accelerometerConfig()->acc_align);
        sbufWriteU8(dst, compassConfig()->mag_align);
        break;
    case MSP_ADVANCED_CONFIG:
        sbufWriteU8(dst, gyroConfig()->gyro_sync_denom);
        sbufWriteU8(dst, pidConfig()->pid_process_denom);
        sbufWriteU8(dst, motorConfig()->dev.useUnsyncedPwm);
        sbufWriteU8(dst, motorConfig()->dev.motorPwmProtocol);
        sbufWriteU16(dst, motorConfig()->dev.motorPwmRate);
        sbufWriteU16(dst, motorConfig()->digitalIdleOffsetValue);
        sbufWriteU8(dst, gyroConfig()->gyro_use_32khz);
        //MSP 1.54 - insert here to avoid new unnecessary Configurator code
        sbufWriteU8(dst, motorConfig()->motorPoleCount);
        //End MSP 1.54
        sbufWriteU8(dst, motorConfig()->dev.motorPwmInversion);
        sbufWriteU8(dst, gyroConfig()->gyro_to_use);
        sbufWriteU8(dst, gyroConfig()->gyro_high_fsr);
        sbufWriteU8(dst, gyroConfig()->gyroMovementCalibrationThreshold);
        sbufWriteU16(dst, gyroConfig()->gyroCalibrationDuration);
        sbufWriteU16(dst, gyroConfig()->gyro_offset_yaw);
        sbufWriteU8(dst, gyroConfig()->checkOverflow);
        break;
    case MSP_FILTER_CONFIG :
        sbufWriteU16(dst, currentPidProfile->dFilter[ROLL].dLpf);
        sbufWriteU16(dst, currentPidProfile->dFilter[PITCH].dLpf);
        sbufWriteU16(dst, currentPidProfile->dFilter[YAW].dLpf);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_hz_1);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_cutoff_1);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_hz_2);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_cutoff_2);
        sbufWriteU8(dst, currentPidProfile->dterm_filter_type);
        //MSP 1.51
        sbufWriteU8(dst, currentPidProfile->dterm_filter2_type);
        //end MSP 1.51
        sbufWriteU8(dst, gyroConfig()->gyro_hardware_lpf);
        sbufWriteU8(dst, gyroConfig()->gyro_32khz_hardware_lpf);
        sbufWriteU16(dst, gyroConfig()->gyro_lowpass_hz[ROLL]);
        sbufWriteU16(dst, gyroConfig()->gyro_lowpass_hz[PITCH]);
        sbufWriteU16(dst, gyroConfig()->gyro_lowpass_hz[YAW]);
#ifdef USE_GYRO_LPF2
        sbufWriteU16(dst, gyroConfig()->gyro_lowpass2_hz[ROLL]);
        sbufWriteU16(dst, gyroConfig()->gyro_lowpass2_hz[PITCH]);
        sbufWriteU16(dst, gyroConfig()->gyro_lowpass2_hz[YAW]);
#else
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
#endif
        sbufWriteU8(dst, gyroConfig()->gyro_lowpass_type);
#ifdef USE_GYRO_LPF2
        sbufWriteU8(dst, gyroConfig()->gyro_lowpass2_type);
#else
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU16(dst, currentPidProfile->dFilter[ROLL].dLpf2);
        sbufWriteU16(dst, currentPidProfile->dFilter[PITCH].dLpf2);
        sbufWriteU16(dst, currentPidProfile->dFilter[YAW].dLpf2);
        //MSP 1.51 removes SmartDTermSmoothing and WitchCraft
        //MSP 1.51 adds and refactors dynamic_filter
#ifdef USE_GYRO_DATA_ANALYSE
        sbufWriteU8(dst, gyroConfig()->dyn_notch_count);    //dynamic_gyro_notch_count
        sbufWriteU16(dst, gyroConfig()->dyn_notch_q);
        sbufWriteU16(dst, gyroConfig()->dyn_notch_min_hz);
        sbufWriteU16(dst, gyroConfig()->dyn_notch_max_hz);   //dynamic_gyro_notch_max_hz
#else
        sbufWriteU8(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
#endif
        //end MSP 1.51 add/refactor dynamic filter
        //MSP 1.51
        sbufWriteU16(dst, gyroConfig()->gyro_ABG_alpha);
        sbufWriteU16(dst, gyroConfig()->gyro_ABG_boost);
        sbufWriteU8(dst, gyroConfig()->gyro_ABG_half_life);
        sbufWriteU8(dst, gyroConfig()->smithPredictorEnabled);
        sbufWriteU16(dst, currentPidProfile->dterm_ABG_alpha);
        sbufWriteU16(dst, currentPidProfile->dterm_ABG_boost);
        sbufWriteU8(dst, currentPidProfile->dterm_ABG_half_life);
        //end MSP 1.51
        //MSP 1.51 dynamic dTerm notch
#ifdef USE_GYRO_DATA_ANALYSE
        sbufWriteU8(dst, currentPidProfile->dtermDynNotch);        //dterm_dyn_notch_enable
        sbufWriteU16(dst, currentPidProfile->dterm_dyn_notch_q);   //dterm_dyn_notch_q
#else
        sbufWriteU8(dst, 0);
        sbufWriteU16(dst, 0);
#endif
        //end MSP 1.51 dynamic dTerm notch
        break;
    /*#ifndef USE_GYRO_IMUF9001
        case MSP_FAST_KALMAN:
            sbufWriteU16(dst, gyroConfig()->imuf_roll_q);
            sbufWriteU16(dst, gyroConfig()->imuf_w);
            sbufWriteU16(dst, gyroConfig()->imuf_pitch_q);
            sbufWriteU16(dst, gyroConfig()->imuf_yaw_q);
            break;
#else*/
        case MSP_IMUF_CONFIG:
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, gyroConfig()->imuf_roll_q);
        sbufWriteU16(dst, gyroConfig()->imuf_pitch_q);
        sbufWriteU16(dst, gyroConfig()->imuf_yaw_q);
        sbufWriteU16(dst, gyroConfig()->imuf_w);
        //MSP 1.51 removes imuf_sharpness
#ifdef  USE_GYRO_IMUF9001
        sbufWriteU16(dst, gyroConfig()->imuf_ptn_order); //MSP 1.51 Helio only
        sbufWriteU16(dst, gyroConfig()->imuf_roll_lpf_cutoff_hz);
        sbufWriteU16(dst, gyroConfig()->imuf_pitch_lpf_cutoff_hz);
        sbufWriteU16(dst, gyroConfig()->imuf_yaw_lpf_cutoff_hz);
        sbufWriteU16(dst, gyroConfig()->imuf_acc_lpf_cutoff_hz);
#endif
        break;
#ifdef  USE_GYRO_IMUF9001
        case MSP_IMUF_INFO:
        sbufWriteU16(dst, imufCurrentVersion);
        break;
#endif
//#endif
        case MSP_PID_ADVANCED:
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, currentPidProfile->errorBoost);
        sbufWriteU8(dst, currentPidProfile->feathered_pids);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, currentPidProfile->errorBoostLimit);
        sbufWriteU8(dst, currentPidProfile->i_decay);
        sbufWriteU8(dst, 0); // reserved
        sbufWriteU8(dst, 0); // reserved
        sbufWriteU16(dst, currentPidProfile->rateAccelLimit);
        sbufWriteU16(dst, currentPidProfile->yawRateAccelLimit);
        sbufWriteU8(dst, currentPidProfile->levelAngleLimit);
        sbufWriteU8(dst, 0); // was pidProfile.levelSensitivity
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
        //modded msp 1.49 (next 1)
        sbufWriteU16(dst, currentPidProfile->dtermBoost); // was currentPidProfile->dtermSetpointWeight
        sbufWriteU8(dst, currentPidProfile->iterm_rotation);
        //modded msp 1.49 (next 3)
        sbufWriteU8(dst, currentPidProfile->iterm_relax_cutoff);
        sbufWriteU8(dst, currentPidProfile->iterm_relax_cutoff_yaw);
        sbufWriteU8(dst, currentPidProfile->dtermBoostLimit);
        sbufWriteU8(dst, 0);
#if defined(USE_THROTTLE_BOOST)
        sbufWriteU8(dst, currentPidProfile->throttle_boost);
#else
        sbufWriteU8(dst, 0);
#endif
        // level l and h
        sbufWriteU8(dst, currentPidProfile->pid[PID_LEVEL_LOW].P);
        sbufWriteU8(dst, currentPidProfile->pid[PID_LEVEL_LOW].D);
        sbufWriteU16(dst, currentPidProfile->pid[PID_LEVEL_LOW].F);
        sbufWriteU8(dst, currentPidProfile->pid[PID_LEVEL_HIGH].P);
        sbufWriteU8(dst, currentPidProfile->pid[PID_LEVEL_HIGH].D);
        sbufWriteU8(dst, currentPidProfile->horizonTransition);
        sbufWriteU8(dst, currentPidProfile->horizon_tilt_effect);
        sbufWriteU8(dst, currentPidProfile->angleExpo);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        //added in msp 1.43
        sbufWriteU16(dst, currentPidProfile->errorBoostYaw);
        sbufWriteU8(dst, currentPidProfile->errorBoostLimitYaw);
        sbufWriteU8(dst, currentPidProfile->setPointPTransition[ROLL]);
        sbufWriteU8(dst, currentPidProfile->setPointITransition[ROLL]);
        sbufWriteU8(dst, currentPidProfile->setPointDTransition[ROLL]);
        sbufWriteU8(dst, currentPidProfile->setPointPTransition[PITCH]);
        sbufWriteU8(dst, currentPidProfile->setPointITransition[PITCH]);
        sbufWriteU8(dst, currentPidProfile->setPointDTransition[PITCH]);
        sbufWriteU8(dst, currentPidProfile->setPointPTransition[YAW]);
        sbufWriteU8(dst, currentPidProfile->setPointITransition[YAW]);
        sbufWriteU8(dst, currentPidProfile->setPointDTransition[YAW]);
        sbufWriteU8(dst, 0); // was NFE_RACE_MODE now made into a flight mode
        //MSP 1.51
        sbufWriteU8(dst, currentPidProfile->linear_thrust_low_output);
        sbufWriteU8(dst, currentPidProfile->linear_thrust_high_output);
        sbufWriteU8(dst, currentPidProfile->linear_throttle);
        sbufWriteU8(dst, currentPidProfile->mixer_impl);
        sbufWriteU8(dst, currentPidProfile->mixer_laziness);
        sbufWriteU8(dst, currentPidProfile->mixer_yaw_throttle_comp);
        sbufWriteU8(dst, currentPidProfile->directFF_yaw);
        sbufWriteU8(dst, currentPidProfile->axis_lock_hz);
        sbufWriteU8(dst, currentPidProfile->axis_lock_multiplier);
        sbufWriteU8(dst, currentPidProfile->emuGravityGain);
        //end MSP 1.51
        break;
        case MSP_SENSOR_CONFIG:
        sbufWriteU8(dst, accelerometerConfig()->acc_hardware);
        sbufWriteU8(dst, barometerConfig()->baro_hardware);
        sbufWriteU8(dst, compassConfig()->mag_hardware);
        break;
#if defined(USE_VTX_COMMON)
        case MSP_VTX_CONFIG: {
    const vtxDevice_t *vtxDevice = vtxCommonDevice();
    if (vtxDevice) {
    uint8_t pitmode = 0;
    vtxCommonGetPitMode(vtxDevice, &pitmode);
    sbufWriteU8(dst, vtxCommonGetDeviceType(vtxDevice));
    sbufWriteU8(dst, vtxSettingsConfig()->band);
    sbufWriteU8(dst, vtxSettingsConfig()->channel);
    sbufWriteU8(dst, vtxSettingsConfig()->power);
    sbufWriteU8(dst, pitmode);
    sbufWriteU16(dst, vtxSettingsConfig()->freq);
    //MSP 1.54
    sbufWriteU8(dst, vtxSettingsConfig()->lowPowerDisarm);
    //END MSP 1.54
    // future extensions here...
    } else {
    sbufWriteU8(dst, VTXDEV_UNKNOWN); // no VTX detected
    }
    }
    break;
#endif
        case MSP_TX_INFO:
        sbufWriteU8(dst, rssiSource);
        uint8_t rtcDateTimeIsSet = 0;
#ifdef USE_RTC_TIME
        dateTime_t dt;
        if (rtcGetDateTime(&dt)) {
        rtcDateTimeIsSet = 1;
        }
#else
        rtcDateTimeIsSet = RTC_NOT_SUPPORTED;
#endif
        sbufWriteU8(dst, rtcDateTimeIsSet);
        break;
#ifdef USE_RTC_TIME
        case MSP_RTC: {
    dateTime_t dt;
    if (rtcGetDateTime(&dt)) {
    sbufWriteU16(dst, dt.year);
    sbufWriteU8(dst, dt.month);
    sbufWriteU8(dst, dt.day);
    sbufWriteU8(dst, dt.hours);
    sbufWriteU8(dst, dt.minutes);
    sbufWriteU8(dst, dt.seconds);
    sbufWriteU16(dst, dt.millis);
    }
    }
    break;
#endif
        default:
        unsupportedCommand = true;
        }
        return !unsupportedCommand;
        }

static mspResult_e mspFcProcessOutCommandWithArg(mspDescriptor_t srcDesc, uint8_t cmdMSP, sbuf_t *src, sbuf_t *dst, mspPostProcessFnPtr *mspPostProcessFn) {
    UNUSED(srcDesc);
    switch (cmdMSP) {
    case MSP_BOXNAMES: {
        const int page = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
        serializeBoxReply(dst, page, &serializeBoxNameFn);
    }
    break;
    case MSP_BOXIDS: {
        const int page = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
        serializeBoxReply(dst, page, &serializeBoxPermanentIdFn);
    }
    break;
    case MSP_REBOOT:
        if (!mspRebootIsAllowed()) {
            return MSP_RESULT_ERROR;
        }
        if (sbufBytesRemaining(src)) {
            rebootMode = sbufReadU8(src);
            if (rebootMode >= MSP_REBOOT_COUNT
#if !defined(USE_USB_MSC)
                    || rebootMode == MSP_REBOOT_MSC
                    || rebootMode == MSP_REBOOT_MSC_UTC
#endif
#if !defined(USE_FLASH_BOOT_LOADER)
                    || rebootMode == MSP_REBOOT_BOOTLOADER_FLASH
#endif
               ) {
                return MSP_RESULT_ERROR;
            }
        } else {
            rebootMode = MSP_REBOOT_FIRMWARE;
        }
        sbufWriteU8(dst, rebootMode);
#if defined(USE_USB_MSC)
        if (rebootMode == MSP_REBOOT_MSC || rebootMode == MSP_REBOOT_MSC_UTC) {
            if (mscCheckFilesystemReady()) {
                sbufWriteU8(dst, 1);
            } else {
                sbufWriteU8(dst, 0);
                return MSP_RESULT_ACK;
            }
        }
#endif
        if (mspPostProcessFn) {
            *mspPostProcessFn = mspRebootFn;
        }
        break;
    default:
        return MSP_RESULT_CMD_UNKNOWN;
    }
    return MSP_RESULT_ACK;
}

#ifdef USE_FLASHFS
static void mspFcDataFlashReadCommand(sbuf_t *dst, sbuf_t *src) {
    const unsigned int dataSize = sbufBytesRemaining(src);
    const uint32_t readAddress = sbufReadU32(src);
    uint16_t readLength;
    bool allowCompression = false;
    bool useLegacyFormat;
    if (dataSize >= sizeof(uint32_t) + sizeof(uint16_t)) {
        readLength = sbufReadU16(src);
        if (sbufBytesRemaining(src)) {
            allowCompression = sbufReadU8(src);
        }
        useLegacyFormat = false;
    } else {
        readLength = 128;
        useLegacyFormat = true;
    }
    serializeDataflashReadReply(dst, readAddress, readLength, useLegacyFormat, allowCompression);
}
#endif

#ifdef USE_RTC_TIME
static mspResult_e mspSetRtc(sbuf_t *src) {
    dateTime_t dt;
    dt.year = sbufReadU16(src);
    dt.month = sbufReadU8(src);
    dt.day = sbufReadU8(src);
    dt.hours = sbufReadU8(src);
    dt.minutes = sbufReadU8(src);
    dt.seconds = sbufReadU8(src);
    dt.millis = 0;
    return rtcSetDateTime(&dt) ? MSP_RESULT_ACK : MSP_RESULT_ERROR;
}
#endif

// A client that sends only 0.1V steps must not overwrite a finer stored value that rounds to the same step.
static uint16_t mspVbatFromLegacy(uint16_t stored, uint8_t legacy) {
    if ((stored + 5) / 10 == legacy) {
        return stored;
    }
    return constrain(legacy * 10, VBAT_CELL_VOTAGE_RANGE_MIN, VBAT_CELL_VOTAGE_RANGE_MAX);
}

mspResult_e mspProcessInCommand(mspDescriptor_t srcDesc, uint8_t cmdMSP, sbuf_t *src) {
    uint32_t i;
    uint8_t value;
    const unsigned int dataSize = sbufBytesRemaining(src);
    switch (cmdMSP) {
    case MSP_SELECT_SETTING:
        value = sbufReadU8(src);
        if ((value & RATEPROFILE_MASK) == 0) {
            if (!ARMING_FLAG(ARMED)) {
                if (value >= PID_PROFILE_COUNT) {
                    value = 0;
                }
                changePidProfile(value);
            }
        } else {
            value = value & ~RATEPROFILE_MASK;
            if (value >= CONTROL_RATE_PROFILE_COUNT) {
                value = 0;
            }
            changeControlRateProfile(value);
        }
        break;
    case MSP_COPY_PROFILE:
        value = sbufReadU8(src);        // 0 = pid profile, 1 = control rate profile
        uint8_t dstProfileIndex = sbufReadU8(src);
        uint8_t srcProfileIndex = sbufReadU8(src);
        if (value == 0) {
            pidCopyProfile(dstProfileIndex, srcProfileIndex);
        } else if (value == 1) {
            copyControlRateProfile(dstProfileIndex, srcProfileIndex);
        }
        break;
#if defined(USE_GPS) || defined(USE_MAG)
    case MSP_SET_HEADING:
        magHold = sbufReadU16(src);
        break;
#endif
    case MSP_SET_RAW_RC:
#ifdef USE_RX_MSP
    {
        uint8_t channelCount = dataSize / sizeof(uint16_t);
        if (channelCount > MAX_SUPPORTED_RC_CHANNEL_COUNT) {
            return MSP_RESULT_ERROR;
        } else {
            uint16_t frame[MAX_SUPPORTED_RC_CHANNEL_COUNT];
            for (int i = 0; i < channelCount; i++) {
                frame[i] = sbufReadU16(src);
            }
            rxMspFrameReceive(frame, channelCount);
        }
    }
#endif
    break;
    case MSP_SET_ACC_TRIM:
        accelerometerConfigMutable()->accelerometerTrims.values.pitch = sbufReadU16(src);
        accelerometerConfigMutable()->accelerometerTrims.values.roll  = sbufReadU16(src);
        break;
    case MSP_SET_ARMING_CONFIG:
        armingConfigMutable()->auto_disarm_delay = sbufReadU8(src);
        sbufReadU8(src); // reserved
        if (sbufBytesRemaining(src)) {
            imuConfigMutable()->small_angle = sbufReadU8(src);
        }
        break;
    case MSP_SET_PID_CONTROLLER:
        break;
    case MSP_SET_PID:
        for (int i = 0; i < 3; i++) {
            currentPidProfile->pid[i].P = sbufReadU8(src);
            currentPidProfile->pid[i].I = sbufReadU8(src);
            currentPidProfile->pid[i].D = sbufReadU8(src);
        }
        pidInitConfig(currentPidProfile);
        break;
    case MSP_SET_MODE_RANGE:
        {
            const int index = sbufReadU8(src);
            const box_t *box = findBoxByPermanentId(sbufReadU8(src));
            if (index >= MAX_MODE_ACTIVATION_CONDITION_COUNT || !box || sbufBytesRemaining(src) < 3) {
                return MSP_RESULT_ERROR;
            }
            const uint8_t auxChannelIndex = sbufReadU8(src);
            const uint8_t startStep = sbufReadU8(src);
            const uint8_t endStep = sbufReadU8(src);
            // optional trailing modeLogic and linkedTo; a client that omits both keeps the stored values
            uint8_t modeLogic = 0;
            boxId_e linkedTo = 0;
            const unsigned extraBytes = sbufBytesRemaining(src);
            if (extraBytes == 2) {
                modeLogic = sbufReadU8(src);
                const box_t *linkedBox = findBoxByPermanentId(sbufReadU8(src));
                if ((modeLogic != MODELOGIC_OR && modeLogic != MODELOGIC_AND) || !linkedBox) {
                    return MSP_RESULT_ERROR;
                }
                linkedTo = linkedBox->boxId;
                if (linkedTo && box->boxId == BOXARM) {
                    return MSP_RESULT_ERROR; // ARM may not be driven by a link
                }
            } else if (extraBytes != 0) {
                return MSP_RESULT_ERROR;
            }
            modeActivationCondition_t *mac = modeActivationConditionsMutable(index);
            mac->modeId = box->boxId;
            mac->auxChannelIndex = auxChannelIndex;
            mac->range.startStep = startStep;
            mac->range.endStep = endStep;
            if (extraBytes == 2) {
                mac->modeLogic = modeLogic;
                mac->linkedTo = linkedTo;
            }
            if (mac->modeId == BOXARM) {
                mac->linkedTo = 0; // a short frame must not leave a retained link driving ARM
            }
            rcControlsInit();
        }
        break;
    case MSP_SET_ADJUSTMENT_RANGE:
        i = sbufReadU8(src);
        if (i < MAX_ADJUSTMENT_RANGE_COUNT) {
            adjustmentRange_t *adjRange = adjustmentRangesMutable(i);
            i = sbufReadU8(src);
            if (i < MAX_SIMULTANEOUS_ADJUSTMENT_COUNT) {
                adjRange->adjustmentIndex = i;
                adjRange->auxChannelIndex = sbufReadU8(src);
                adjRange->range.startStep = sbufReadU8(src);
                adjRange->range.endStep = sbufReadU8(src);
                adjRange->adjustmentFunction = sbufReadU8(src);
                adjRange->auxSwitchChannelIndex = sbufReadU8(src);
            } else {
                return MSP_RESULT_ERROR;
            }
        } else {
            return MSP_RESULT_ERROR;
        }
        break;
    case MSP_SET_RC_TUNING:
        //MSP 1.51
        currentControlRateProfile->rates_type = sbufReadU8(src);
        //end MSP 1.51
        if (sbufBytesRemaining(src) >= 10) {
            value = sbufReadU8(src);
            if (currentControlRateProfile->rcRates[FD_PITCH] == currentControlRateProfile->rcRates[FD_ROLL]) {
                currentControlRateProfile->rcRates[FD_PITCH] = value;
            }
            currentControlRateProfile->rcRates[FD_ROLL] = value;
            value = sbufReadU8(src);
            if (currentControlRateProfile->rcExpo[FD_PITCH] == currentControlRateProfile->rcExpo[FD_ROLL]) {
                currentControlRateProfile->rcExpo[FD_PITCH] = value;
            }
            currentControlRateProfile->rcExpo[FD_ROLL] = value;
            for (int i = 0; i < 3; i++) {
                currentControlRateProfile->rates[i] = sbufReadU8(src);
            }
            value = sbufReadU8(src);
            currentControlRateProfile->dynThrP = MIN(value, CONTROL_RATE_CONFIG_TPA_MAX);
            currentControlRateProfile->thrMid8 = sbufReadU8(src);
            currentControlRateProfile->thrExpo8 = sbufReadU8(src);
            currentControlRateProfile->tpa_breakpoint = sbufReadU16(src);
            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rcExpo[FD_YAW] = sbufReadU8(src);
            }
            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rcRates[FD_YAW] = sbufReadU8(src);
            }
            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rcRates[FD_PITCH] = sbufReadU8(src);
            }
            if (sbufBytesRemaining(src) >= 1) {
                currentControlRateProfile->rcExpo[FD_PITCH] = sbufReadU8(src);
            }
            // version 1.41
            if (sbufBytesRemaining(src) >= 2) {
                currentControlRateProfile->throttle_limit_type = sbufReadU8(src);
                currentControlRateProfile->throttle_limit_percent = sbufReadU8(src);
            }
            if (sbufBytesRemaining(src) >= 4) {
                currentControlRateProfile->vbat_comp_type = constrain(sbufReadU8(src), 0, VBAT_COMP_TYPE_COUNT - 1);
                currentControlRateProfile->vbat_comp_ref = mspVbatFromLegacy(currentControlRateProfile->vbat_comp_ref, sbufReadU8(src));
                sbufReadU8(src);
                sbufReadU8(src);
            }
            if (sbufBytesRemaining(src) >= 6) {
                currentControlRateProfile->rateDynamics.rateSensCenter = sbufReadU8(src);
                currentControlRateProfile->rateDynamics.rateSensEnd = sbufReadU8(src);
                currentControlRateProfile->rateDynamics.rateCorrectionCenter = sbufReadU8(src);
                currentControlRateProfile->rateDynamics.rateCorrectionEnd = sbufReadU8(src);
                currentControlRateProfile->rateDynamics.rateWeightCenter = sbufReadU8(src);
                currentControlRateProfile->rateDynamics.rateWeightEnd = sbufReadU8(src);
            }
            //MSP 1.51
            if (sbufBytesRemaining(src) >= 2) {
                currentControlRateProfile->addRollToYawRc = sbufReadU8(src);
                currentControlRateProfile->addYawToRollRc = sbufReadU8(src);
            }
            //end MSP 1.51
            if (sbufBytesRemaining(src) >= 2) {
                currentControlRateProfile->vbat_comp_ref = constrain(sbufReadU16(src), VBAT_CELL_VOTAGE_RANGE_MIN, VBAT_CELL_VOTAGE_RANGE_MAX);
            }
            initRcProcessing();
        } else {
            return MSP_RESULT_ERROR;
        }
        break;
    case MSP_SET_EMUF:
        value = sbufReadU8(src);
        currentControlRateProfile->dynThrI = MIN(value, CONTROL_RATE_CONFIG_TPA_MAX);
        value = sbufReadU8(src);
        currentControlRateProfile->dynThrD = MIN(value, CONTROL_RATE_CONFIG_TPA_MAX);
        break;
    case MSP_SET_MOTOR_CONFIG:
        motorConfigMutable()->minthrottle = sbufReadU16(src);
        motorConfigMutable()->maxthrottle = sbufReadU16(src);
        motorConfigMutable()->mincommand = sbufReadU16(src);
        break;
#ifdef USE_GPS
    case MSP_SET_GPS_CONFIG:
        if (!mspGpsReadConfig(src, gpsConfigMutable())) {
            return MSP_RESULT_ERROR;
        }
        break;
#ifdef USE_GPS_RESCUE
    case MSP_SET_GPS_RESCUE:
        gpsRescueConfigMutable()->angle = sbufReadU16(src);
        gpsRescueConfigMutable()->initialAltitude = sbufReadU16(src);
        gpsRescueConfigMutable()->descentDistance = sbufReadU16(src);
        // Same range as the CLI and the OSD menu; a speed under 2 cm/s would give the stall check a limit of zero
        gpsRescueConfigMutable()->rescueGroundspeed = constrain(sbufReadU16(src), GPS_RESCUE_GROUND_SPEED_MIN, GPS_RESCUE_GROUND_SPEED_MAX);
        gpsRescueConfigMutable()->throttleMin = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleMax = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleHover = sbufReadU16(src);
        gpsRescueConfigMutable()->sanityChecks = sbufReadU8(src);
        gpsRescueConfigMutable()->minSats = constrain(sbufReadU8(src), GPS_RESCUE_MIN_SATS_MIN, GPS_RESCUE_MIN_SATS_MAX);
        break;
    case MSP_SET_GPS_RESCUE_PIDS:
        gpsRescueConfigMutable()->throttleP = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleI = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleD = sbufReadU16(src);
        gpsRescueConfigMutable()->velP = sbufReadU16(src);
        gpsRescueConfigMutable()->velI = sbufReadU16(src);
        gpsRescueConfigMutable()->velD = sbufReadU16(src);
        gpsRescueConfigMutable()->yawP = sbufReadU16(src);
        break;
#endif
#endif
#ifdef USE_MAG
    case MSP_SET_COMPASS_CONFIG:
        compassConfigMutable()->mag_declination = mspCompassDeclinationToStored((int16_t)sbufReadU16(src), MAG_DECLINATION_MAX);
        break;
#endif
    case MSP_SET_MOTOR:
        if (dataSize < getMotorCount() * sizeof(uint16_t)) {
            return MSP_RESULT_ERROR;
        }
        for (int i = 0; i < getMotorCount(); i++) {
            motor_disarmed[i] = convertExternalToMotor(sbufReadU16(src));
        }
        break;
    case MSP_SET_SERVO_CONFIGURATION:
#ifdef USE_SERVOS
        if (dataSize != 1 + 12) {
            return MSP_RESULT_ERROR;
        }
        i = sbufReadU8(src);
        if (i >= MAX_SUPPORTED_SERVOS) {
            return MSP_RESULT_ERROR;
        } else {
            servoParamsMutable(i)->min = sbufReadU16(src);
            servoParamsMutable(i)->max = sbufReadU16(src);
            servoParamsMutable(i)->middle = sbufReadU16(src);
            servoParamsMutable(i)->rate = sbufReadU8(src);
            servoParamsMutable(i)->forwardFromChannel = sbufReadU8(src);
            servoParamsMutable(i)->reversedSources = sbufReadU32(src);
        }
#endif
        break;
    case MSP_SET_SERVO_MIX_RULE:
#ifdef USE_SERVOS
        i = sbufReadU8(src);
        if (i >= MAX_SERVO_RULES) {
            return MSP_RESULT_ERROR;
        } else {
            const uint8_t targetChannel = sbufReadU8(src);
            const uint8_t inputSource = sbufReadU8(src);
            const uint8_t ruleRate = sbufReadU8(src);
            const uint8_t ruleSpeed = sbufReadU8(src);
            const uint8_t ruleMin = sbufReadU8(src);
            const uint8_t ruleMax = sbufReadU8(src);
            const uint8_t ruleBox = sbufReadU8(src);
            if (targetChannel >= MAX_SUPPORTED_SERVOS || inputSource >= INPUT_SOURCE_COUNT || ruleBox > MAX_SERVO_BOXES) {
                return MSP_RESULT_ERROR;
            }
            customServoMixersMutable(i)->targetChannel = targetChannel;
            customServoMixersMutable(i)->inputSource = inputSource;
            customServoMixersMutable(i)->rate = ruleRate;
            customServoMixersMutable(i)->speed = ruleSpeed;
            customServoMixersMutable(i)->min = ruleMin;
            customServoMixersMutable(i)->max = ruleMax;
            customServoMixersMutable(i)->box = ruleBox;
            loadCustomServoMixer();
        }
#endif
        break;
    case MSP_SET_MOTOR_3D_CONFIG:
        flight3DConfigMutable()->deadband3d_low = sbufReadU16(src);
        flight3DConfigMutable()->deadband3d_high = sbufReadU16(src);
        flight3DConfigMutable()->neutral3d = sbufReadU16(src);
        break;
    case MSP_SET_RC_DEADBAND:
        rcControlsConfigMutable()->deadband = sbufReadU8(src);
        rcControlsConfigMutable()->yaw_deadband = sbufReadU8(src);
        rcControlsConfigMutable()->alt_hold_deadband = sbufReadU8(src);
        flight3DConfigMutable()->deadband3d_throttle = sbufReadU16(src);
        break;
    case MSP_SET_RESET_CURR_PID:
        resetPidProfile(currentPidProfile);
        break;
    case MSP_SET_SENSOR_ALIGNMENT:
        gyroConfigMutable()->gyro_align = sbufReadU8(src);
        accelerometerConfigMutable()->acc_align = sbufReadU8(src);
        compassConfigMutable()->mag_align = sbufReadU8(src);
        break;
    case MSP_SET_ADVANCED_CONFIG:
        gyroConfigMutable()->gyro_sync_denom = sbufReadU8(src);
        pidConfigMutable()->pid_process_denom = sbufReadU8(src);
        motorConfigMutable()->dev.useUnsyncedPwm = sbufReadU8(src);
#ifdef USE_DSHOT
        motorConfigMutable()->dev.motorPwmProtocol = constrain(sbufReadU8(src), 0, PWM_TYPE_MAX - 1);
#else
        motorConfigMutable()->dev.motorPwmProtocol = constrain(sbufReadU8(src), 0, PWM_TYPE_BRUSHED);
#endif
        motorConfigMutable()->dev.motorPwmRate = sbufReadU16(src);
        if (sbufBytesRemaining(src) >= 2) {
            motorConfigMutable()->digitalIdleOffsetValue = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src)) {
            gyroConfigMutable()->gyro_use_32khz = sbufReadU8(src);
        }
        //MSP 1.54 - insert here to avoid new unnecessary Configurator code
        if (sbufBytesRemaining(src) >= 1) {
            motorConfigMutable()->motorPoleCount = sbufReadU8(src);
        }
        //End MSP 1.54
        if (sbufBytesRemaining(src)) {
            motorConfigMutable()->dev.motorPwmInversion = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 8) {
            gyroConfigMutable()->gyro_to_use = sbufReadU8(src);
            gyroConfigMutable()->gyro_high_fsr = sbufReadU8(src);
            gyroConfigMutable()->gyroMovementCalibrationThreshold = sbufReadU8(src);
            gyroConfigMutable()->gyroCalibrationDuration = sbufReadU16(src);
            gyroConfigMutable()->gyro_offset_yaw = sbufReadU16(src);
            gyroConfigMutable()->checkOverflow = sbufReadU8(src);
        }
        validateAndFixGyroConfig();
        break;
    case MSP_SET_FILTER_CONFIG:
        currentPidProfile->dFilter[ROLL].dLpf = sbufReadU16(src);
        currentPidProfile->dFilter[PITCH].dLpf = sbufReadU16(src);
        currentPidProfile->dFilter[YAW].dLpf = sbufReadU16(src);
        if (sbufBytesRemaining(src) >= 8) {
            gyroConfigMutable()->gyro_soft_notch_hz_1 = sbufReadU16(src);
            gyroConfigMutable()->gyro_soft_notch_cutoff_1 = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 4) {
            gyroConfigMutable()->gyro_soft_notch_hz_2 = sbufReadU16(src);
            gyroConfigMutable()->gyro_soft_notch_cutoff_2 = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 1) {
            currentPidProfile->dterm_filter_type = MIN(sbufReadU8(src), FILTER_PT3);
        }

        //MSP 1.51
        if (sbufBytesRemaining(src) >= 1) {
            currentPidProfile->dterm_filter2_type = MIN(sbufReadU8(src), FILTER_PT3);
        }
        //end MSP 1.51

        if (sbufBytesRemaining(src) >= 10) {
            gyroConfigMutable()->gyro_hardware_lpf = sbufReadU8(src);
            gyroConfigMutable()->gyro_32khz_hardware_lpf = sbufReadU8(src);
            gyroConfigMutable()->gyro_lowpass_hz[ROLL] = sbufReadU16(src);
            gyroConfigMutable()->gyro_lowpass_hz[PITCH] = sbufReadU16(src);
            gyroConfigMutable()->gyro_lowpass_hz[YAW] = sbufReadU16(src);
            gyroConfigMutable()->gyro_lowpass2_hz[ROLL] = sbufReadU16(src);
            gyroConfigMutable()->gyro_lowpass2_hz[PITCH] = sbufReadU16(src);
            gyroConfigMutable()->gyro_lowpass2_hz[YAW] = sbufReadU16(src);
            gyroConfigMutable()->gyro_lowpass_type = MIN(sbufReadU8(src), FILTER_PT3);
            gyroConfigMutable()->gyro_lowpass2_type = MIN(sbufReadU8(src), FILTER_PT3);
            currentPidProfile->dFilter[ROLL].dLpf2 = sbufReadU16(src);
            currentPidProfile->dFilter[PITCH].dLpf2 = sbufReadU16(src);
            currentPidProfile->dFilter[YAW].dLpf2 = sbufReadU16(src);
            //MSP 1.51 removes SmartDTermSmoothing and WitchCraft
            //MSP 1.51 adds and refactors dynamic_filter
            gyroConfigMutable()->dyn_notch_count = sbufReadU8(src); //dynamic_gyro_notch_count
            gyroConfigMutable()->dyn_notch_q = sbufReadU16(src);
            gyroConfigMutable()->dyn_notch_min_hz = sbufReadU16(src);
            gyroConfigMutable()->dyn_notch_max_hz = sbufReadU16(src); //dynamic_gyro_notch_max_hz
            //end 1.51 add/refactor dynamic_filter
            //MSP 1.51
            gyroConfigMutable()->gyro_ABG_alpha = sbufReadU16(src);
            gyroConfigMutable()->gyro_ABG_boost = sbufReadU16(src);
            gyroConfigMutable()->gyro_ABG_half_life = sbufReadU8(src);
            gyroConfigMutable()->smithPredictorEnabled = sbufReadU8(src);
            currentPidProfile->dterm_ABG_alpha = sbufReadU16(src);
            currentPidProfile->dterm_ABG_boost = sbufReadU16(src);
            currentPidProfile->dterm_ABG_half_life = sbufReadU8(src);
            //end MSP 1.51
            //MSP 1.51 dynamic dTerm notch
            currentPidProfile->dtermDynNotch = sbufReadU8(src);         //dterm_dyn_notch_enable
            currentPidProfile->dterm_dyn_notch_q = sbufReadU16(src);    //dterm_dyn_notch_q
            //end MSP 1.51 dynamic dTerm notch
        }
        // reinitialize the gyro filters with the new values
        validateAndFixGyroConfig();
#ifndef USE_GYRO_IMUF9001
        gyroInitFilters();
#endif
        // reinitialize the PID filters with the new values
        pidInitFilters(currentPidProfile);
        break;
    /*#ifndef USE_GYRO_IMUF9001
        case MSP_SET_FAST_KALMAN:
            gyroConfigMutable()->imuf_roll_q = sbufReadU16(src);
            gyroConfigMutable()->imuf_w = sbufReadU16(src);
            break;

#else*/
        case MSP_SET_IMUF_CONFIG :
        sbufReadU16(src);
        gyroConfigMutable()->imuf_roll_q = sbufReadU16(src);
        gyroConfigMutable()->imuf_pitch_q = sbufReadU16(src);
        gyroConfigMutable()->imuf_yaw_q = sbufReadU16(src);
        gyroConfigMutable()->imuf_w = sbufReadU16(src);
        //MSP 1.51 removes imuf_sharpness
#ifdef USE_GYRO_IMUF9001
        gyroConfigMutable()->imuf_ptn_order = sbufReadU16(src); //MSP 1.51 Helio only
        gyroConfigMutable()->imuf_roll_lpf_cutoff_hz = sbufReadU16(src);
        gyroConfigMutable()->imuf_pitch_lpf_cutoff_hz = sbufReadU16(src);
        gyroConfigMutable()->imuf_yaw_lpf_cutoff_hz = sbufReadU16(src);
        gyroConfigMutable()->imuf_acc_lpf_cutoff_hz = sbufReadU16(src);
#endif
        break;
//#endif
        case MSP_SET_PID_ADVANCED:
        sbufReadU16(src);
        sbufReadU16(src);
        currentPidProfile->errorBoost = sbufReadU16(src);
        currentPidProfile->feathered_pids = sbufReadU8(src);
        sbufReadU8(src);
        sbufReadU8(src);
        currentPidProfile->errorBoostLimit = sbufReadU8(src);
        currentPidProfile->i_decay = sbufReadU8(src);
        sbufReadU8(src);
        sbufReadU8(src);
        currentPidProfile->rateAccelLimit = sbufReadU16(src);
        currentPidProfile->yawRateAccelLimit = sbufReadU16(src);
        if (sbufBytesRemaining(src) >= 2) {
        currentPidProfile->levelAngleLimit = sbufReadU8(src);
        sbufReadU8(src); // was pidProfile.levelSensitivity
        }
        if (sbufBytesRemaining(src) >= 4) {
        sbufReadU16(src);
        sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 2) {
        //modded msp 1.49 (next 1)
        currentPidProfile->dtermBoost = sbufReadU16(src); // was currentPidProfile->dtermSetpointWeight
        }
        if (sbufBytesRemaining(src) >= 14) {
        // Added in MSP API 1.40
        currentPidProfile->iterm_rotation = sbufReadU8(src);
        //modded msp 1.49 (next 3)
        currentPidProfile->iterm_relax_cutoff = sbufReadU8(src);
        currentPidProfile->iterm_relax_cutoff_yaw = sbufReadU8(src);
        currentPidProfile->dtermBoostLimit = sbufReadU8(src);
        sbufReadU8(src);
#if defined(USE_THROTTLE_BOOST)
        currentPidProfile->throttle_boost = sbufReadU8(src);
#else
        sbufReadU8(src);
#endif
        // angle L and H
        currentPidProfile->pid[PID_LEVEL_LOW].P = sbufReadU8(src);
        currentPidProfile->pid[PID_LEVEL_LOW].D = sbufReadU8(src);
        currentPidProfile->pid[PID_LEVEL_LOW].F = sbufReadU16(src);
        currentPidProfile->pid[PID_LEVEL_HIGH].P = sbufReadU8(src);
        currentPidProfile->pid[PID_LEVEL_HIGH].D = sbufReadU8(src);
        currentPidProfile->horizonTransition = sbufReadU8(src);
        currentPidProfile->horizon_tilt_effect = sbufReadU8(src);
        currentPidProfile->angleExpo = sbufReadU8(src);
        sbufReadU8(src);
        sbufReadU8(src);
        //added in msp 1.43
        currentPidProfile->errorBoostYaw = sbufReadU16(src);
        currentPidProfile->errorBoostLimitYaw = sbufReadU8(src);
        currentPidProfile->setPointPTransition[ROLL] = sbufReadU8(src);
        currentPidProfile->setPointITransition[ROLL] = sbufReadU8(src);
        currentPidProfile->setPointDTransition[ROLL] = sbufReadU8(src);
        currentPidProfile->setPointPTransition[PITCH] = sbufReadU8(src);
        currentPidProfile->setPointITransition[PITCH] = sbufReadU8(src);
        currentPidProfile->setPointDTransition[PITCH] = sbufReadU8(src);
        currentPidProfile->setPointPTransition[YAW] = sbufReadU8(src);
        currentPidProfile->setPointITransition[YAW] = sbufReadU8(src);
        currentPidProfile->setPointDTransition[YAW] = sbufReadU8(src);
        sbufReadU8(src); // was NFE_RACE_MODE now its a flight mode.
        //added in MSP 1.51
        currentPidProfile->linear_thrust_low_output = sbufReadU8(src);
        currentPidProfile->linear_thrust_high_output = sbufReadU8(src);
        currentPidProfile->linear_throttle = sbufReadU8(src);
        currentPidProfile->mixer_impl = sbufReadU8(src);
        currentPidProfile->mixer_laziness = sbufReadU8(src);
        currentPidProfile->mixer_yaw_throttle_comp = sbufReadU8(src);
        currentPidProfile->directFF_yaw = sbufReadU8(src);
        currentPidProfile->axis_lock_hz = sbufReadU8(src);
        currentPidProfile->axis_lock_multiplier = sbufReadU8(src);
        currentPidProfile->emuGravityGain = sbufReadU8(src);
        //end 1.51
        }
        pidInitConfig(currentPidProfile);
        break;
        case MSP_SET_SENSOR_CONFIG:
        accelerometerConfigMutable()->acc_hardware = sbufReadU8(src);
        barometerConfigMutable()->baro_hardware = sbufReadU8(src);
        compassConfigMutable()->mag_hardware = sbufReadU8(src);
        break;
        case MSP_RESET_CONF:
        if (!ARMING_FLAG(ARMED)) {
        resetEEPROM();
        readEEPROM();
        }
        break;
        case MSP_ACC_CALIBRATION:
        if (!ARMING_FLAG(ARMED))
        gyroStartCalibration(false);
        accSetCalibrationCycles(CALIBRATING_ACC_CYCLES);
        break;
        case MSP_MAG_CALIBRATION:
        if (!ARMING_FLAG(ARMED))
        ENABLE_STATE(CALIBRATE_MAG);
        break;
        case MSP_EEPROM_WRITE:
        if (ARMING_FLAG(ARMED)) {
        return MSP_RESULT_ERROR;
        }
        schedulerIgnoreTaskStateTime(); // EEPROM write is slow; don't inflate task maxload
        writeEEPROM();
        readEEPROM();
        break;
#ifdef USE_BLACKBOX
        case MSP_SET_BLACKBOX_CONFIG:
        // Don't allow config to be updated while Blackbox is logging
        if (blackboxMayEditConfig()) {
        blackboxConfigMutable()->device = sbufReadU8(src);
        const int rateNum = sbufReadU8(src); // was rate_num
        const int rateDenom = sbufReadU8(src); // was rate_denom
        if (sbufBytesRemaining(src) >= 2) {
        // p_ratio specified, so use it directly
        blackboxConfigMutable()->p_ratio = sbufReadU16(src);
        } else {
        // p_ratio not specified in MSP, so calculate it from old rateNum and rateDenom
        blackboxConfigMutable()->p_ratio = blackboxCalculatePDenom(rateNum, rateDenom);
        }
        }
        break;
#endif
#ifdef USE_VTX_COMMON
        case MSP_SET_VTX_CONFIG: {
            vtxDevice_t *vtxDevice = vtxCommonDevice();
            if (vtxDevice) {
                if (vtxCommonGetDeviceType(vtxDevice) != VTXDEV_UNKNOWN) {
                    uint16_t newFrequency = sbufReadU16(src);
                    if (newFrequency <= VTXCOMMON_MSP_BANDCHAN_CHKVAL) {  //value is band and channel
                    const uint8_t newBand = (newFrequency / 8) + 1;
                    const uint8_t newChannel = (newFrequency % 8) + 1;
                    vtxSettingsConfigMutable()->band = newBand;
                    vtxSettingsConfigMutable()->channel = newChannel;
                    vtxSettingsConfigMutable()->freq = vtx58_Bandchan2Freq(newBand, newChannel);
                } else {  //value is frequency in MHz
                    vtxSettingsConfigMutable()->band = 0;
                    vtxSettingsConfigMutable()->freq = newFrequency;
                }
                bool pitModeRequested = false;
                uint8_t newPitmode = 0;
                if (sbufBytesRemaining(src) > 1) {
                    // An index outside the device's range keeps the stored power: the device driver would ignore it and the VTX loop would resend it.
                    const uint8_t newPower = sbufReadU8(src);
                    if (vtxIsPowerIndexValid(vtxDevice, newPower)) {
                        vtxSettingsConfigMutable()->power = newPower;
                    }
                    newPitmode = sbufReadU8(src);
                    pitModeRequested = true;
                }
                // MSP 1.54
                if (sbufBytesRemaining(src) >= 1) {
                    vtxSettingsConfigMutable()->lowPowerDisarm = sbufReadU8(src);
                }
                // END MSP 1.54
                // Delegate pitmode to vtx directly, after every setting is stored: pit exit reads the effective power.
                if (pitModeRequested) {
                    uint8_t currentPitmode = 0;
                    vtxCommonGetPitMode(vtxDevice, &currentPitmode);
                    if (currentPitmode != newPitmode) {
                        vtxCommonSetPitMode(vtxDevice, newPitmode);
                    }
                }
            }
        }
    }
    break;
#endif
#ifdef USE_CAMERA_CONTROL
        case MSP_CAMERA_CONTROL: {
    if (ARMING_FLAG(ARMED)) {
    return MSP_RESULT_ERROR;
    }
    const uint8_t key = sbufReadU8(src);
    cameraControlKeyPress(key, 0);
    }
    break;
#endif
        case MSP_SET_ARMING_DISABLED: {
    if (srcDesc < 0 || srcDesc >= (int)(sizeof(uint32_t) * 8)) {
    return MSP_RESULT_ERROR;
    }
    const uint8_t command = sbufReadU8(src);
    uint8_t disableRunawayTakeoff = 0;
#ifndef USE_RUNAWAY_TAKEOFF
    UNUSED(disableRunawayTakeoff);
#endif
    if (sbufBytesRemaining(src)) {
    disableRunawayTakeoff = sbufReadU8(src);
    }
    if (command) {
    mspArmingDisableByDescriptor(srcDesc);
    setArmingDisabled(ARMING_DISABLED_MSP);
    if (ARMING_FLAG(ARMED)) {
    disarm();
    }
#ifdef USE_RUNAWAY_TAKEOFF
    runawayTakeoffTemporaryDisable(false);
#endif
    } else {
    mspArmingEnableByDescriptor(srcDesc);
    if (mspIsMspArmingEnabled()) {
    unsetArmingDisabled(ARMING_DISABLED_MSP);
#ifdef USE_RUNAWAY_TAKEOFF
    runawayTakeoffTemporaryDisable(disableRunawayTakeoff);
#endif
    }
    }
    }
    break;
#ifdef USE_FLASHFS
        case MSP_DATAFLASH_ERASE:
        flashfsEraseCompletely();
        break;
#endif
#ifdef USE_GPS
        case MSP_SET_RAW_GPS:
        if (sbufReadU8(src)) {
        ENABLE_STATE(GPS_FIX);
        } else {
        DISABLE_STATE(GPS_FIX);
        }
        gpsSol.numSat = sbufReadU8(src);
        gpsSol.llh.lat = sbufReadU32(src);
        gpsSol.llh.lon = sbufReadU32(src);
        gpsSol.llh.alt = sbufReadU16(src) * 100; // alt changed from 1m to 0.01m per lsb since MSP API 1.39 by RTH. Received MSP altitudes in 1m per lsb have to upscaled.
        gpsSol.groundSpeed = sbufReadU16(src);
        GPS_update |= 2;        // New data signalisation to GPS functions // FIXME Magic Numbers
        break;
#endif // USE_GPS
        case MSP_SET_FEATURE_CONFIG:
        featureClearAll();
        featureSet(sbufReadU32(src)); // features bitmap
        break;
#ifdef USE_BEEPER
        case MSP_SET_BEEPER_CONFIG:
        beeperConfigMutable()->beeper_off_flags = sbufReadU32(src);
        if (sbufBytesRemaining(src) >= 1) {
        beeperConfigMutable()->dshotBeaconTone = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 4) {
        beeperConfigMutable()->dshotBeaconOffFlags = sbufReadU32(src);
        }
        break;
#endif
        case MSP_SET_BOARD_ALIGNMENT_CONFIG:
        boardAlignmentMutable()->rollDegrees = constrain((int16_t)sbufReadU16(src), BOARD_ALIGNMENT_MIN, BOARD_ALIGNMENT_MAX);
        boardAlignmentMutable()->pitchDegrees = constrain((int16_t)sbufReadU16(src), BOARD_ALIGNMENT_MIN, BOARD_ALIGNMENT_MAX);
        boardAlignmentMutable()->yawDegrees = constrain((int16_t)sbufReadU16(src), BOARD_ALIGNMENT_MIN, BOARD_ALIGNMENT_MAX);
        break;
        case MSP_SET_MIXER_CONFIG:
#ifndef USE_QUAD_MIXER_ONLY
        mixerConfigMutable()->mixerMode = sbufReadU8(src);
#else
        sbufReadU8(src);
#endif
        if (sbufBytesRemaining(src) >= 1) {
        mixerConfigMutable()->yaw_motors_reversed = sbufReadU8(src);
        }
        break;
        case MSP_SET_RX_CONFIG:
        rxConfigMutable()->serialrx_provider = sbufReadU8(src);
        rxConfigMutable()->maxcheck = sbufReadU16(src);
        rxConfigMutable()->midrc = sbufReadU16(src);
        rxConfigMutable()->mincheck = sbufReadU16(src);
        rxConfigMutable()->spektrum_sat_bind = sbufReadU8(src);
        rxConfigMutable()->cinematicYaw = sbufReadU8(src);
        if (sbufBytesRemaining(src) >= 4) {
        rxConfigMutable()->rx_min_usec = sbufReadU16(src);
        rxConfigMutable()->rx_max_usec = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 4) {
        rxConfigMutable()->rcInterpolation = MIN(sbufReadU8(src), RC_SMOOTHING_MANUAL);
        rxConfigMutable()->rcInterpolationInterval = constrain(sbufReadU8(src), RC_INTERP_INTERVAL_MIN, RC_INTERP_INTERVAL_MAX);
        rxConfigMutable()->airModeActivateThreshold = (sbufReadU16(src) - 1000) / 10;
        }
        if (sbufBytesRemaining(src) >= 6) {
#ifdef USE_RX_SPI
        rxSpiConfigMutable()->rx_spi_protocol = sbufReadU8(src);
        rxSpiConfigMutable()->rx_spi_id = sbufReadU32(src);
        rxSpiConfigMutable()->rx_spi_rf_channel_count = sbufReadU8(src);
#else
        sbufReadU8(src);
        sbufReadU32(src);
        sbufReadU8(src);
#endif
        }
        if (sbufBytesRemaining(src) >= 1) {
        rxConfigMutable()->fpvCamAngleDegrees = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 6) {
        // Added in MSP API 1.40
        rxConfigMutable()->rcInterpolationChannels = sbufReadU8(src);
#if defined(USE_RC_SMOOTHING_FILTER)
        rxConfigMutable()->rc_smoothing_type = MIN(sbufReadU8(src), RC_SMOOTHING_TYPE_FILTER);
        rxConfigMutable()->rc_smoothing_input_cutoff = sbufReadU8(src);
        sbufReadU8(src); // was rc_smoothing_derivative_cutoff
        rxConfigMutable()->rc_smoothing_input_type = MIN(sbufReadU8(src), RC_SMOOTHING_INPUT_PT3);
        sbufReadU8(src); // was rc_smoothing_derivative_type
#else
        sbufReadU8(src);
        sbufReadU8(src);
        sbufReadU8(src);
        sbufReadU8(src);
        sbufReadU8(src);
#endif
        }
        //added in MSP 1.51
        if (sbufBytesRemaining(src) >= 1) {
            rxConfigMutable()->sbus_baud_fast = sbufReadU8(src);
        }
        //end 1.51

        if (sbufBytesRemaining(src) >= 1) {
// Added in MSP API 1.40
// Kept separate from the section above to work around missing Configurator support in version < 10.4.2
#if defined(USE_USB_CDC_HID)
        usbDevConfigMutable()->type = sbufReadU8(src);
#else
        sbufReadU8(src);
#endif
        }
        // Added in MSP API 1.55.3
        if (sbufBytesRemaining(src) >= 6) {
#ifdef USE_RX_EXPRESSLRS
            sbufReadData(src, rxExpressLrsSpiConfigMutable()->UID, sizeof(rxExpressLrsSpiConfig()->UID));
#else
            sbufAdvance(src, 6);
#endif
        }
        break;
        case MSP_SET_FAILSAFE_CONFIG:
        failsafeConfigMutable()->failsafe_delay = sbufReadU8(src);
        failsafeConfigMutable()->failsafe_off_delay = sbufReadU8(src);
        failsafeConfigMutable()->failsafe_throttle = sbufReadU16(src);
        failsafeConfigMutable()->failsafe_switch_mode = sbufReadU8(src);
        failsafeConfigMutable()->failsafe_throttle_low_delay = sbufReadU16(src);
        failsafeConfigMutable()->failsafe_procedure = sbufReadU8(src);
        break;
        case MSP_SET_RXFAIL_CONFIG:
        i = sbufReadU8(src);
        if (i < MAX_SUPPORTED_RC_CHANNEL_COUNT) {
        rxFailsafeChannelConfigsMutable(i)->mode = sbufReadU8(src);
        rxFailsafeChannelConfigsMutable(i)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(sbufReadU16(src));
        } else {
        return MSP_RESULT_ERROR;
        }
        break;
        case MSP_SET_RSSI_CONFIG:
        rxConfigMutable()->rssi_channel = sbufReadU8(src);
        break;
        case MSP_SET_RX_MAP:
        for (int i = 0; i < RX_MAPPABLE_CHANNEL_COUNT; i++) {
        rxConfigMutable()->rcmap[i] = sbufReadU8(src);
        }
        break;
        case MSP_SET_CF_SERIAL_CONFIG: {
    uint8_t portConfigSize = sizeof(uint8_t) + sizeof(uint32_t) + (sizeof(uint8_t) * 4);
    if (dataSize % portConfigSize != 0) {
    return MSP_RESULT_ERROR;
    }
    uint8_t remainingPortsInPacket = dataSize / portConfigSize;
    while (remainingPortsInPacket--) {
    uint8_t identifier = sbufReadU8(src);
    serialPortConfig_t *portConfig = serialFindPortConfiguration(identifier);
    if (!portConfig) {
    return MSP_RESULT_ERROR;
    }
    portConfig->identifier = identifier;
    portConfig->functionMask = sbufReadU32(src);
    portConfig->msp_baudrateIndex = sbufReadU8(src);
    portConfig->gps_baudrateIndex = sbufReadU8(src);
    portConfig->telemetry_baudrateIndex = sbufReadU8(src);
    portConfig->blackbox_baudrateIndex = sbufReadU8(src);
    }
    }
    break;
#ifdef USE_LED_STRIP
        case MSP_SET_LED_COLORS:
        for (int i = 0; i < LED_CONFIGURABLE_COLOR_COUNT; i++) {
        hsvColor_t *color = &ledStripConfigMutable()->colors[i];
        color->h = sbufReadU16(src);
        color->s = sbufReadU8(src);
        color->v = sbufReadU8(src);
        }
        break;
        case MSP_SET_LED_STRIP_CONFIG: {
    i = sbufReadU8(src);
    if (i >= LED_MAX_STRIP_LENGTH || dataSize != (1 + 4)) {
    return MSP_RESULT_ERROR;
    }
    ledConfig_t *ledConfig = &ledStripConfigMutable()->ledConfigs[i];
    *ledConfig = sbufReadU32(src);
    reevaluateLedConfig();
    }
    break;
        case MSP_SET_LED_STRIP_MODECOLOR: {
    ledModeIndex_e modeIdx = sbufReadU8(src);
    int funIdx = sbufReadU8(src);
    int color = sbufReadU8(src);
    if (!setModeColor(modeIdx, funIdx, color))
    return MSP_RESULT_ERROR;
    }
    break;
#endif
        case MSP_SET_NAME:
        memset(pilotConfigMutable()->name, 0, ARRAYLEN(pilotConfig()->name));
        for (unsigned int i = 0; i < MIN(MAX_NAME_LENGTH, dataSize); i++) {
        pilotConfigMutable()->name[i] = sbufReadU8(src);
        }
        break;
#ifdef USE_RTC_TIME
        case MSP_SET_RTC:
        return mspSetRtc(src);
#endif
        case MSP_SET_TX_INFO:
        setRssiMsp(sbufReadU8(src));
        break;
#if defined(USE_BOARD_INFO)
        case MSP_SET_BOARD_INFO:
        if (!boardInformationIsSet()) {
        if (sbufBytesRemaining(src) < 1) {
            return MSP_RESULT_ERROR;
        }
        uint8_t length = sbufReadU8(src);
        if (sbufBytesRemaining(src) < length) {
            return MSP_RESULT_ERROR;
        }
        char boardName[MAX_BOARD_NAME_LENGTH + 1];
        sbufReadData(src, boardName, MIN(length, MAX_BOARD_NAME_LENGTH));
        if (length > MAX_BOARD_NAME_LENGTH) {
        sbufAdvance(src, length - MAX_BOARD_NAME_LENGTH);
        length = MAX_BOARD_NAME_LENGTH;
        }
        boardName[length] = '\0';
        if (sbufBytesRemaining(src) < 1) {
            return MSP_RESULT_ERROR;
        }
        length = sbufReadU8(src);
        if (sbufBytesRemaining(src) < length) {
            return MSP_RESULT_ERROR;
        }
        char manufacturerId[MAX_MANUFACTURER_ID_LENGTH + 1];
        sbufReadData(src, manufacturerId, MIN(length, MAX_MANUFACTURER_ID_LENGTH));
        if (length > MAX_MANUFACTURER_ID_LENGTH) {
        sbufAdvance(src, length - MAX_MANUFACTURER_ID_LENGTH);
        length = MAX_MANUFACTURER_ID_LENGTH;
        }
        manufacturerId[length] = '\0';
        setBoardName(boardName);
        setManufacturerId(manufacturerId);
        persistBoardInformation();
        } else {
        return MSP_RESULT_ERROR;
        }
        break;
#if defined(USE_SIGNATURE)
        case MSP_SET_SIGNATURE:
        if (!signatureIsSet()) {
        if (sbufBytesRemaining(src) < SIGNATURE_LENGTH) {
            return MSP_RESULT_ERROR;
        }
        uint8_t signature[SIGNATURE_LENGTH];
        sbufReadData(src, signature, SIGNATURE_LENGTH);
        setSignature(signature);
        persistSignature();
        } else {
        return MSP_RESULT_ERROR;
        }
        break;
#endif
#endif // USE_BOARD_INFO
        default:
        // we do not know how to handle the (valid) message, indicate error MSP $M!
        return MSP_RESULT_ERROR;
        }
        return MSP_RESULT_ACK;
        }

mspResult_e mspCommonProcessInCommand(mspDescriptor_t srcDesc, uint8_t cmdMSP, sbuf_t *src, mspPostProcessFnPtr *mspPostProcessFn) {
    UNUSED(mspPostProcessFn);
    const unsigned int dataSize = sbufBytesRemaining(src);
    UNUSED(dataSize); // maybe unused due to compiler options
    switch (cmdMSP) {
#ifdef USE_TRANSPONDER
    case MSP_SET_TRANSPONDER_CONFIG: {
        // Backward compatibility to BFC 3.1.1 is lost for this message type
        if (dataSize < 1) {
            return MSP_RESULT_ERROR;
        }
        uint8_t provider = sbufReadU8(src);
        uint8_t bytesRemaining = dataSize - 1;
        if (provider > TRANSPONDER_PROVIDER_COUNT) {
            return MSP_RESULT_ERROR;
        }
        const uint8_t requirementIndex = provider - 1;
        const uint8_t transponderDataSize = transponderRequirements[requirementIndex].dataLength;
        transponderConfigMutable()->provider = provider;
        if (provider == TRANSPONDER_NONE) {
            break;
        }
        if (bytesRemaining != transponderDataSize) {
            return MSP_RESULT_ERROR;
        }
        if (provider != transponderConfig()->provider) {
            transponderStopRepeating();
        }
        memset(transponderConfigMutable()->data, 0, sizeof(transponderConfig()->data));
        for (unsigned int i = 0; i < transponderDataSize; i++) {
            transponderConfigMutable()->data[i] = sbufReadU8(src);
        }
        transponderUpdateData();
        break;
    }
#endif
    case MSP_SET_VOLTAGE_METER_CONFIG: {
        int8_t id = sbufReadU8(src);
        //
        // find and configure an ADC voltage sensor
        //
        int8_t voltageSensorADCIndex;
        for (voltageSensorADCIndex = 0; voltageSensorADCIndex < MAX_VOLTAGE_SENSOR_ADC; voltageSensorADCIndex++) {
            if (id == voltageMeterADCtoIDMap[voltageSensorADCIndex]) {
                break;
            }
        }
        if (voltageSensorADCIndex < MAX_VOLTAGE_SENSOR_ADC) {
            voltageSensorADCConfigMutable(voltageSensorADCIndex)->vbatscale = sbufReadU8(src);
            voltageSensorADCConfigMutable(voltageSensorADCIndex)->vbatresdivval = constrain(sbufReadU8(src), VBAT_DIVIDER_MIN, VBAT_DIVIDER_MAX);
            voltageSensorADCConfigMutable(voltageSensorADCIndex)->vbatresdivmultiplier = constrain(sbufReadU8(src), VBAT_MULTIPLIER_MIN, VBAT_MULTIPLIER_MAX);
        } else {
            // if we had any other types of voltage sensor to configure, this is where we'd do it.
            sbufReadU8(src);
            sbufReadU8(src);
            sbufReadU8(src);
        }
        break;
    }
    case MSP_SET_CURRENT_METER_CONFIG: {
        int id = sbufReadU8(src);
        switch (id) {
        case CURRENT_METER_ID_BATTERY_1:
            currentSensorADCConfigMutable()->scale = sbufReadU16(src);
            currentSensorADCConfigMutable()->offset = sbufReadU16(src);
            break;
#ifdef USE_VIRTUAL_CURRENT_METER
        case CURRENT_METER_ID_VIRTUAL_1:
            currentSensorVirtualConfigMutable()->scale = sbufReadU16(src);
            currentSensorVirtualConfigMutable()->offset = sbufReadU16(src);
            break;
#endif
        default:
            sbufReadU16(src);
            sbufReadU16(src);
            break;
        }
        break;
    }
    case MSP_SET_BATTERY_CONFIG:
    {
        uint16_t vbatMin = mspVbatFromLegacy(batteryConfig()->vbatmincellvoltage, sbufReadU8(src));         // vbatlevel_warn1 in MWC2.3 GUI
        uint16_t vbatMax = mspVbatFromLegacy(batteryConfig()->vbatmaxcellvoltage, sbufReadU8(src));         // vbatlevel_warn2 in MWC2.3 GUI
        uint16_t vbatWarn = mspVbatFromLegacy(batteryConfig()->vbatwarningcellvoltage, sbufReadU8(src));    // vbatlevel when buzzer starts to alert
        batteryConfigMutable()->batteryCapacity = constrain(sbufReadU16(src), BATTERY_CAPACITY_MIN, BATTERY_CAPACITY_MAX);
        batteryConfigMutable()->voltageMeterSource = constrain(sbufReadU8(src), 0, VOLTAGE_METER_COUNT - 1);
        batteryConfigMutable()->currentMeterSource = constrain(sbufReadU8(src), 0, CURRENT_METER_COUNT - 1);
        if (sbufBytesRemaining(src) >= 6) {
            vbatMin = sbufReadU16(src);
            vbatMax = sbufReadU16(src);
            vbatWarn = sbufReadU16(src);
        }
        batteryConfigMutable()->vbatmincellvoltage = constrain(vbatMin, VBAT_CELL_VOTAGE_RANGE_MIN, VBAT_CELL_VOTAGE_RANGE_MAX);
        batteryConfigMutable()->vbatmaxcellvoltage = constrain(vbatMax, VBAT_CELL_VOTAGE_RANGE_MIN, VBAT_CELL_VOTAGE_RANGE_MAX);
        batteryConfigMutable()->vbatwarningcellvoltage = constrain(vbatWarn, VBAT_CELL_VOTAGE_RANGE_MIN, VBAT_CELL_VOTAGE_RANGE_MAX);
        break;
    }
#if defined(USE_OSD)
    case MSP_SET_OSD_CONFIG: {
        const uint8_t addr = sbufReadU8(src);
        if ((int8_t)addr == -1) {
            /* Set general OSD settings */
#ifdef USE_MAX7456
            vcdProfileMutable()->video_system = sbufReadU8(src);
#else
            sbufReadU8(src); // Skip video system
#endif
#if defined(USE_OSD)
            osdConfigMutable()->units = sbufReadU8(src);
            // Alarms
            osdConfigMutable()->rssi_alarm = sbufReadU8(src);
            osdConfigMutable()->cap_alarm = sbufReadU16(src);
            sbufReadU16(src); // Skip unused (previously fly timer)
            osdConfigMutable()->alt_alarm = sbufReadU16(src);
            if (sbufBytesRemaining(src) >= 2) {
                /* Enabled warnings */
                osdConfigMutable()->enabledWarnings = sbufReadU16(src);
            }
#endif
        } else if ((int8_t)addr == -2) {
#if defined(USE_OSD)
            // Timers
            uint8_t index = sbufReadU8(src);
            if (index > OSD_TIMER_COUNT) {
                return MSP_RESULT_ERROR;
            }
            osdConfigMutable()->timers[index] = sbufReadU16(src);
#endif
            return MSP_RESULT_ERROR;
        } else {
#if defined(USE_OSD)
            const uint16_t value = sbufReadU16(src);
            /* Get screen index, 0 is post flight statistics, 1 and above are in flight OSD screens */
            const uint8_t screen = (sbufBytesRemaining(src) >= 1) ? sbufReadU8(src) : 1;
            if (screen == 0 && addr < OSD_STAT_COUNT) {
                /* Set statistic item enable */
                osdStatSetState(addr, (value != 0));
            } else if (addr < OSD_ITEM_COUNT) {
                /* Set element positions */
                osdConfigMutable()->item_pos[addr] = value;
            } else {
                return MSP_RESULT_ERROR;
            }
#else
            return MSP_RESULT_ERROR;
#endif
        }
    }
    break;
    case MSP_OSD_CHAR_WRITE:
#ifdef USE_MAX7456
    {
        uint8_t font_data[64];
        const uint8_t addr = sbufReadU8(src);
        for (int i = 0; i < 54; i++) {
            font_data[i] = sbufReadU8(src);
        }
        // !!TODO - replace this with a device independent implementation
        max7456WriteNvm(addr, font_data);
    }
    break;
#else
    return MSP_RESULT_ERROR;
#endif
#endif // USE_OSD
    default:
        return mspProcessInCommand(srcDesc, cmdMSP, src);
    }
    return MSP_RESULT_ACK;
}

/*
 * Returns MSP_RESULT_ACK, MSP_RESULT_ERROR or MSP_RESULT_NO_REPLY
 */
mspResult_e mspFcProcessCommand(mspDescriptor_t srcDesc, mspPacket_t *cmd, mspPacket_t *reply, mspPostProcessFnPtr *mspPostProcessFn) {
    int ret = MSP_RESULT_ACK;
    sbuf_t *dst = &reply->buf;
    sbuf_t *src = &cmd->buf;
    const uint8_t cmdMSP = cmd->cmd;
    // initialize reply by default
    reply->cmd = cmd->cmd;
    if (mspCommonProcessOutCommand(cmdMSP, dst, mspPostProcessFn)) {
        ret = MSP_RESULT_ACK;
    } else if (mspProcessOutCommand(cmdMSP, dst)) {
        ret = MSP_RESULT_ACK;
    } else if ((ret = mspFcProcessOutCommandWithArg(srcDesc, cmdMSP, src, dst, mspPostProcessFn)) != MSP_RESULT_CMD_UNKNOWN) {
        /* ret */;
#ifdef USE_SERIAL_4WAY_BLHELI_INTERFACE
    } else if (cmdMSP == MSP_SET_4WAY_IF) {
        mspFc4waySerialCommand(dst, src, mspPostProcessFn);
        ret = MSP_RESULT_ACK;
#endif
#ifdef USE_NAV
    } else if (cmdMSP == MSP_WP) {
        mspFcWpCommand(dst, src);
        ret = MSP_RESULT_ACK;
#endif
#ifdef USE_FLASHFS
    } else if (cmdMSP == MSP_DATAFLASH_READ) {
        mspFcDataFlashReadCommand(dst, src);
        ret = MSP_RESULT_ACK;
#endif
    } else {
        ret = mspCommonProcessInCommand(srcDesc, cmdMSP, src, mspPostProcessFn);
    }
    reply->result = ret;
    return ret;
}

void mspFcProcessReply(mspPacket_t *reply) {
    sbuf_t *src = &reply->buf;
    UNUSED(src); // potentially unused depending on compile options.
    switch (reply->cmd) {
    case MSP_ANALOG: {
        uint8_t batteryVoltage = sbufReadU8(src);
        uint16_t mAhDrawn = sbufReadU16(src);
        uint16_t rssi = sbufReadU16(src);
        uint16_t amperage = sbufReadU16(src);
        UNUSED(rssi);
        UNUSED(batteryVoltage);
        UNUSED(amperage);
        UNUSED(mAhDrawn);
#ifdef USE_MSP_CURRENT_METER
        currentMeterMSPSet(amperage, mAhDrawn);
#endif
    }
    break;
    }
}

void mspInit(void) {
    initActiveBoxIds();
}
