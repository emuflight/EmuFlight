/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

// MSP over ExpressLRS telemetry: the radio interrupt only queues request fragments and hands out finished
// reply frames. MSP commands run from the RX task.
#include <stdint.h>
#include <string.h>

extern "C" {
    #include "platform.h"
    #include "config/feature.h"
    #include "interface/crsf_protocol.h"
    #include "rx/expresslrs_telemetry.h"
    #include "telemetry/msp_shared.h"
    #include "sensors/sensors.h"
    #include "telemetry/crsf.h"

    void processMspPacket(uint8_t *packet);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {
    uint32_t enabledFeatures;
    int bufferCalls;
    int handleCalls;
    int sendReplyCalls;
    bool respondOnHandle;
    uint8_t lastFragment[CRSF_FRAME_RX_MSP_FRAME_SIZE];
    const uint8_t replyPayload[4] = {0xA1, 0xA2, 0xA3, 0xA4};
    const uint8_t otherFrame[1] = {0xEE};

    void makePacket(uint8_t *packet, uint8_t type, uint8_t fill)
    {
        memset(packet, 0, 16);
        packet[2] = type;
        for (int i = 0; i < CRSF_FRAME_RX_MSP_FRAME_SIZE; i++) {
            packet[ELRS_MSP_PACKET_OFFSET + i] = fill + i;
        }
    }

    // Consumes everything left in the queue by an earlier test, then clears the counters
    void resetState()
    {
        enabledFeatures = FEATURE_TELEMETRY;
        respondOnHandle = false;
        for (int i = 0; i < 8; i++) {
            expressLrsTelemetryTask();
        }
        mspReceiverResetState();
        initTelemetry();
        bufferCalls = handleCalls = sendReplyCalls = 0;
        memset(lastFragment, 0, sizeof(lastFragment));
        respondOnHandle = true;
    }

    bool nextIsMspReply(uint8_t *size, uint8_t **data)
    {
        return getNextTelemetryPayload(size, data) && *size == sizeof(replyPayload) && memcmp(*data, replyPayload, sizeof(replyPayload)) == 0;
    }
}

TEST(ExpressLrsTelemetryMsp, FragmentIsQueuedInInterruptAndHandledInTask)
{
    resetState();
    uint8_t packet[16];
    makePacket(packet, CRSF_FRAMETYPE_MSP_REQ, 10);
    processMspPacket(packet);

    uint8_t size = 0;
    uint8_t *data = NULL;
    EXPECT_FALSE(nextIsMspReply(&size, &data));
    EXPECT_EQ(0, bufferCalls);
    EXPECT_EQ(0, handleCalls);

    expressLrsTelemetryTask();
    EXPECT_EQ(1, bufferCalls);
    EXPECT_EQ(1, handleCalls);
    EXPECT_EQ(0, memcmp(lastFragment, &packet[ELRS_MSP_PACKET_OFFSET], CRSF_FRAME_RX_MSP_FRAME_SIZE));

    EXPECT_TRUE(nextIsMspReply(&size, &data));
    EXPECT_FALSE(nextIsMspReply(&size, &data));
    EXPECT_EQ(1, handleCalls);
}

TEST(ExpressLrsTelemetryMsp, SecondFragmentWaitsForTheReplySlot)
{
    resetState();
    uint8_t packet[16];
    makePacket(packet, CRSF_FRAMETYPE_MSP_WRITE, 20);
    processMspPacket(packet);
    processMspPacket(packet);

    expressLrsTelemetryTask();
    expressLrsTelemetryTask();
    EXPECT_EQ(1, handleCalls);

    uint8_t size = 0;
    uint8_t *data = NULL;
    EXPECT_TRUE(nextIsMspReply(&size, &data));
    expressLrsTelemetryTask();
    EXPECT_EQ(2, handleCalls);
}

TEST(ExpressLrsTelemetryMsp, FullQueueDropsTheNewestFragment)
{
    resetState();
    respondOnHandle = false;
    uint8_t packet[16];
    makePacket(packet, CRSF_FRAMETYPE_MSP_REQ, 30);
    for (int i = 0; i < 6; i++) {
        processMspPacket(packet);
    }
    for (int i = 0; i < 6; i++) {
        expressLrsTelemetryTask();
    }
    EXPECT_EQ(3, handleCalls); // the ring holds one entry less than its size
}

TEST(ExpressLrsTelemetryMsp, OneTaskRunDrainsAllQueuedFragments)
{
    resetState();
    respondOnHandle = false;
    uint8_t packet[16];
    makePacket(packet, CRSF_FRAMETYPE_MSP_WRITE, 50);
    for (int i = 0; i < 3; i++) {
        processMspPacket(packet);
    }
    expressLrsTelemetryTask();
    EXPECT_EQ(3, handleCalls);
}

TEST(ExpressLrsTelemetryMsp, DrainStopsWhenAReplyIsReady)
{
    resetState();
    uint8_t packet[16];
    makePacket(packet, CRSF_FRAMETYPE_MSP_REQ, 60);
    processMspPacket(packet);
    processMspPacket(packet);
    expressLrsTelemetryTask();
    EXPECT_EQ(1, handleCalls);
}

TEST(ExpressLrsTelemetryMsp, NoHandlingWithoutTelemetryFeature)
{
    resetState();
    uint8_t packet[16];
    makePacket(packet, CRSF_FRAMETYPE_MSP_REQ, 40);
    processMspPacket(packet);
    enabledFeatures = 0;
    expressLrsTelemetryTask();
    EXPECT_EQ(0, bufferCalls);
    EXPECT_EQ(0, handleCalls);
}

extern "C" {
    bool feature(uint32_t mask) { return (enabledFeatures & mask) != 0; }
    bool sensors(uint32_t) { return false; }
    bool isBatteryVoltageConfigured(void) { return false; }
    bool isAmperageConfigured(void) { return false; }
    int getCrsfFrame(uint8_t *frame, crsfFrameType_e) { memcpy(frame, otherFrame, sizeof(otherFrame)); return sizeof(otherFrame); }
    int getCrsfMspFrame(uint8_t *frame, const uint8_t *payload, const uint8_t payloadSize)
    {
        memcpy(frame, payload, payloadSize < sizeof(replyPayload) ? payloadSize : sizeof(replyPayload));
        return sizeof(replyPayload);
    }
    bool bufferCrsfMspFrame(uint8_t *frameStart, int frameLength)
    {
        bufferCalls++;
        memcpy(lastFragment, frameStart, frameLength);
        return true;
    }
    bool handleCrsfMspFrameBuffer(uint8_t, void (*responseFn)(uint8_t *payload))
    {
        handleCalls++;
        if (respondOnHandle) {
            responseFn(const_cast<uint8_t *>(replyPayload));
        }
        return false;
    }
    bool sendMspReply(uint8_t, mspResponseFnPtr)
    {
        sendReplyCalls++;
        return false;
    }
}
