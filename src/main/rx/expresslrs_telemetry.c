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

/*
 * Based on https://github.com/ExpressLRS/ExpressLRS
 * Thanks to AlessandroAU, original creator of the ExpressLRS project.
 *
 * Authors:
 * Phobos- - Original port.
 */

#include <string.h>
#include "platform.h"

#ifdef USE_RX_EXPRESSLRS

#include "common/maths.h"
#include "config/feature.h"
#include "fc/runtime_config.h"

#include "interface/msp_protocol.h"

#include "interface/crsf_protocol.h"
#include "rx/expresslrs_telemetry.h"

#include "telemetry/crsf.h"
#include "telemetry/msp_shared.h"
#include "telemetry/telemetry.h"

#include "sensors/battery.h"
#include "sensors/sensors.h"

static uint8_t tlmBuffer[CRSF_FRAME_SIZE_MAX];

typedef enum {
    CRSF_FRAME_GPS_INDEX = 0,
    CRSF_FRAME_BATTERY_SENSOR_INDEX,
    CRSF_FRAME_ATTITUDE_INDEX,
    CRSF_FRAME_FLIGHT_MODE_INDEX,
    CRSF_FRAME_PAYLOAD_TYPES_COUNT //should be last
} frameTypeIndex_e;

static const crsfFrameType_e payloadTypes[] = {
    CRSF_FRAMETYPE_GPS,
    CRSF_FRAMETYPE_BATTERY_SENSOR,
    CRSF_FRAMETYPE_ATTITUDE,
    CRSF_FRAMETYPE_FLIGHT_MODE
};

STATIC_UNIT_TESTED uint8_t tlmSensors = 0;
STATIC_UNIT_TESTED uint8_t currentPayloadIndex;

static uint8_t *data = NULL;
static uint8_t length = 0;
static uint8_t currentOffset;
static uint8_t bytesLastPayload;
static uint8_t currentPackage;
static bool waitUntilTelemetryConfirm;
static uint16_t waitCount;
static uint16_t maxWaitCount;
static volatile stubbornSenderState_e senderState;

static void telemetrySenderResetState(void)
{
    bytesLastPayload = 0;
    currentOffset = 0;
    currentPackage = 1;
    waitUntilTelemetryConfirm = true;
    waitCount = 0;
    // 80 corresponds to UpdateTelemetryRate(ANY, 2, 1), which is what the TX uses in boost mode
    maxWaitCount = 80;
    senderState = ELRS_SENDER_IDLE;
}

/***
 * Queues a message to send, will abort the current message if one is currently being transmitted
 ***/
void setTelemetryDataToTransmit(const uint8_t lengthToTransmit, uint8_t* dataToTransmit)
{
    length = lengthToTransmit;
    data = dataToTransmit;
    currentOffset = 0;
    currentPackage = 1;
    waitCount = 0;
    senderState = (senderState == ELRS_SENDER_IDLE) ? ELRS_SEND_PENDING : ELRS_RESYNC_THEN_SEND;
}

bool isTelemetrySenderActive(void)
{
    return senderState != ELRS_SENDER_IDLE;
}

/***
 * Copy up to maxLen bytes from the current package to outData
 * packageIndex
 ***/
uint8_t getCurrentTelemetryPayload(uint8_t *outData, uint8_t maxLen)
{
    uint8_t packageIndex;

    bytesLastPayload = 0;
    switch (senderState) {
    case ELRS_RESYNC:
    case ELRS_RESYNC_THEN_SEND:
        packageIndex = ELRS_TELEMETRY_MAX_PACKAGES;
        break;
    case ELRS_SEND_PENDING:
        // This package can now be acked
        senderState = ELRS_SENDING;
        FALLTHROUGH;
    case ELRS_SENDING:
        bytesLastPayload = MIN((uint8_t)(length - currentOffset), maxLen);
        // If this is the last data chunk, and there has been at least one other packet
        // skip the blank packet needed for WAIT_UNTIL_NEXT_CONFIRM
        if (currentPackage > 1 && (currentOffset + bytesLastPayload) >= length) {
            packageIndex = 0;
        } else {
            packageIndex = currentPackage;
        }
        memcpy(outData, &data[currentOffset], bytesLastPayload);

        break;
    default:
        packageIndex = 0;
    }

    return packageIndex;
}

void confirmCurrentTelemetryPayload(const bool telemetryConfirmValue)
{
    stubbornSenderState_e nextSenderState = senderState;

    switch (senderState) {
    case ELRS_SENDING:
        if (telemetryConfirmValue != waitUntilTelemetryConfirm) {
            waitCount++;
            if (waitCount > maxWaitCount) {
                waitUntilTelemetryConfirm = !telemetryConfirmValue;
                nextSenderState = ELRS_RESYNC;
            }
            break;
        }

        currentOffset += bytesLastPayload;
        if (currentOffset >= length) {
            // A 0th packet is always required so the receiver can
            // differentiate a new send from a resend, if this is
            // the first packet acked, send another, else IDLE
            if (currentPackage == 1) {
                nextSenderState = ELRS_WAIT_UNTIL_NEXT_CONFIRM;
            } else {
                nextSenderState = ELRS_SENDER_IDLE;
            }
        }

        currentPackage++;
        waitUntilTelemetryConfirm = !waitUntilTelemetryConfirm;
        waitCount = 0;
        break;

    case ELRS_RESYNC:
    case ELRS_RESYNC_THEN_SEND:
    case ELRS_WAIT_UNTIL_NEXT_CONFIRM:
        if (telemetryConfirmValue == waitUntilTelemetryConfirm) {
            nextSenderState = (senderState == ELRS_RESYNC_THEN_SEND) ? ELRS_SENDING : ELRS_SENDER_IDLE;
            waitUntilTelemetryConfirm = !telemetryConfirmValue;
        } else if (senderState == ELRS_WAIT_UNTIL_NEXT_CONFIRM) { // switch to resync if tx does not confirm value fast enough
            waitCount++;
            if (waitCount > maxWaitCount) {
                waitUntilTelemetryConfirm = !telemetryConfirmValue;
                nextSenderState = ELRS_RESYNC;
            }
        }

        break;

    case ELRS_SEND_PENDING:
        // TelemetryConfirm acks are not accepted before sending
        FALLTHROUGH;
    case ELRS_SENDER_IDLE:
        break;
    }

    senderState = nextSenderState;
}

#ifdef USE_MSP_OVER_TELEMETRY
static uint8_t *mspData = NULL;
static volatile bool finishedData;
static volatile uint8_t mspLength = 0;
static volatile uint8_t mspCurrentOffset;
static volatile uint8_t mspCurrentPackage;
static volatile bool mspConfirm;

STATIC_UNIT_TESTED volatile bool deviceInfoReplyPending;
static volatile uint8_t mspReplySize; // set by the RX task after the frame is complete, cleared by the radio interrupt
static bool mspReplyHasMore = false;

void mspReceiverResetState(void)
{
    mspCurrentOffset = 0;
    mspCurrentPackage = 1;
    mspConfirm = false;
    deviceInfoReplyPending = false;
    mspReplySize = 0;
    mspReplyHasMore = false;
}

bool getCurrentMspConfirm(void)
{
    return mspConfirm;
}

void setMspDataToReceive(const uint8_t maxLength, uint8_t* dataToReceive)
{
    mspLength = maxLength;
    mspData = dataToReceive;
    mspCurrentPackage = 1;
    mspCurrentOffset = 0;
    finishedData = false;
}

void receiveMspData(const uint8_t packageIndex, const volatile uint8_t* const receiveData)
{
    // Resync
    if (packageIndex == ELRS_MSP_MAX_PACKAGES) {
        mspConfirm = !mspConfirm;
        mspCurrentPackage = 1;
        mspCurrentOffset = 0;
        finishedData = false;
        return;
    }

    if (finishedData) {
        return;
    }

    bool acceptData = false;
    if (packageIndex == 0 && mspCurrentPackage > 1) {
        // PackageIndex 0 (the final packet) can also contain data
        acceptData = true;
        finishedData = true;
    } else if (packageIndex == mspCurrentPackage) {
        acceptData = true;
    }
    // If this is the first package from the sender, and we're mid-receive
    // assume the sender has restarted without resync or is freshly booted
    // skip the resync process entirely and just pretend this is a fresh boot too
    else if (packageIndex == 1 && mspCurrentPackage > 1) {
        mspCurrentPackage = 1;
        mspCurrentOffset = 0;
        acceptData = true;
    }

    if (acceptData && (receiveData != NULL)) {
        uint8_t len = MIN((uint8_t)(mspLength - mspCurrentOffset), ELRS_MSP_BYTES_PER_CALL);
        memcpy(&mspData[mspCurrentOffset], (const uint8_t*) receiveData, len);
        mspCurrentPackage++;
        mspCurrentOffset += len;
        mspConfirm = !mspConfirm;
    }
}

bool hasFinishedMspData(void)
{
    return finishedData;
}

void mspReceiverUnlock(void)
{
    if (finishedData) {
        mspCurrentPackage = 1;
        mspCurrentOffset = 0;
        finishedData = false;
    }
}

#define ELRS_MSP_REQ_RING_SIZE 4

static uint8_t mspReqRing[ELRS_MSP_REQ_RING_SIZE][CRSF_FRAME_RX_MSP_FRAME_SIZE];
static volatile uint8_t mspReqHead;  // written by the radio interrupt
static volatile uint8_t mspReqTail;  // written by the RX task
static uint8_t mspReplyFrame[CRSF_FRAME_SIZE_MAX];
static uint8_t mspFrameSize = 0;

static void bufferMspResponse(uint8_t *payload)
{
    mspFrameSize = getCrsfMspFrame(mspReplyFrame, payload, CRSF_FRAME_TX_MSP_FRAME_SIZE);
}

// Called from the radio interrupt: it only queues the request fragment for the RX task
void processMspPacket(uint8_t *packet)
{
    switch (packet[2]) {
    case CRSF_FRAMETYPE_DEVICE_PING:
        deviceInfoReplyPending = true;
        break;
    case CRSF_FRAMETYPE_MSP_REQ:
    case CRSF_FRAMETYPE_MSP_WRITE: {
        const uint8_t head = mspReqHead;
        const uint8_t next = (head + 1) % ELRS_MSP_REQ_RING_SIZE;
        // A full ring drops the fragment; the MSP sequence check restarts the request
        if (next != mspReqTail) {
            memcpy(mspReqRing[head], &packet[ELRS_MSP_PACKET_OFFSET], CRSF_FRAME_RX_MSP_FRAME_SIZE);
            __asm__ volatile ("" ::: "memory");
            mspReqHead = next;
        }
        break;
    }
    default:
        break;
    }
}

// Runs from the RX task: handles the queued fragments and builds at most one reply frame.
// MSP commands (including EEPROM writes) never run in the radio interrupt.
void expressLrsTelemetryTask(void)
{
    // The shared MSP buffers are set up only when telemetry is enabled
    if (mspReplySize || !feature(FEATURE_TELEMETRY)) {
        return;
    }
    mspFrameSize = 0;
    if (mspReplyHasMore) {
        mspReplyHasMore = sendMspReply(CRSF_FRAME_TX_MSP_FRAME_SIZE, &bufferMspResponse);
    } else {
        // Drain every queued fragment: several radio packets can arrive between two task runs.
        // The loop ends when a reply frame is ready or the ring is empty.
        while (mspReqTail != mspReqHead && mspFrameSize == 0 && !mspReplyHasMore) {
            const uint8_t tail = mspReqTail;
            bufferCrsfMspFrame(mspReqRing[tail], CRSF_FRAME_RX_MSP_FRAME_SIZE);
            mspReqTail = (tail + 1) % ELRS_MSP_REQ_RING_SIZE;
            // Both calls return true while more chunks remain, not when a chunk is ready
            mspReplyHasMore = handleCrsfMspFrameBuffer(CRSF_FRAME_TX_MSP_FRAME_SIZE, &bufferMspResponse);
        }
    }
    if (mspFrameSize > 0) {
        __asm__ volatile ("" ::: "memory");
        mspReplySize = mspFrameSize;
    }
}
#endif

/*
 * Called when the telemetry ratio or air rate changes, calculate
 * the new threshold for how many times the telemetryConfirmValue
 * can be wrong in a row before giving up and going to RESYNC
 */
void updateTelemetryRate(const uint16_t airRate, const uint8_t tlmRatio, const uint8_t tlmBurst)
{
    // consipicuously unused airRate parameter, the wait count is strictly based on number
    // of packets, not time between the telemetry packets, or a wall clock timeout
    UNUSED(airRate);
    // The expected number of packet periods between telemetry packets
    uint32_t packsBetween = tlmRatio * (1 + tlmBurst) / tlmBurst;
    maxWaitCount = packsBetween * ELRS_TELEMETRY_MAX_MISSED_PACKETS;
}

void initTelemetry(void)
{
    if (!feature(FEATURE_TELEMETRY)) {
        return;
    }

    if (sensors(SENSOR_ACC)) {
        tlmSensors |= BIT(CRSF_FRAME_ATTITUDE_INDEX);
    }
    if ((isBatteryVoltageConfigured())
        || (isAmperageConfigured())) {
        tlmSensors |= BIT(CRSF_FRAME_BATTERY_SENSOR_INDEX);
    }
    tlmSensors |= BIT(CRSF_FRAME_FLIGHT_MODE_INDEX);
#ifdef USE_GPS
    if (feature(FEATURE_GPS)) {
        tlmSensors |= BIT(CRSF_FRAME_GPS_INDEX);
    }
#endif

    telemetrySenderResetState();
#ifdef USE_MSP_OVER_TELEMETRY
    mspReceiverResetState();
#endif
}

bool getNextTelemetryPayload(uint8_t *nextPayloadSize, uint8_t **payloadData)
{
#ifdef USE_MSP_OVER_TELEMETRY
    if (deviceInfoReplyPending) {
        *nextPayloadSize = getCrsfFrame(tlmBuffer, CRSF_FRAMETYPE_DEVICE_INFO);
        *payloadData = tlmBuffer;
        deviceInfoReplyPending = false;
        return true;
    } else if (mspReplySize) {
        const uint8_t size = mspReplySize;
        memcpy(tlmBuffer, mspReplyFrame, size);
        *nextPayloadSize = size;
        *payloadData = tlmBuffer;
        mspReplySize = 0;
        return true;
    } else
#endif
    if (tlmSensors & BIT(currentPayloadIndex)) {
        *nextPayloadSize = getCrsfFrame(tlmBuffer, payloadTypes[currentPayloadIndex]);
        *payloadData = tlmBuffer;
        currentPayloadIndex = (currentPayloadIndex + 1) % CRSF_FRAME_PAYLOAD_TYPES_COUNT;
        return true;
    } else {
        currentPayloadIndex = (currentPayloadIndex + 1) % CRSF_FRAME_PAYLOAD_TYPES_COUNT;
        *nextPayloadSize = 0;
        *payloadData = 0;
        return false;
    }
}

#endif
