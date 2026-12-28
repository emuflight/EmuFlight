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
    #include "build/debug.h"
    #include "io/serial.h"

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

namespace {

const int STATUS_FRAME_SIZE = 9;            // header, type, length, 5 payload bytes, CRC
const int STATUS_CRC_INDEX = STATUS_FRAME_SIZE - 1;
const uint8_t STATUS_PAYLOAD_LEN = 5;
const uint8_t CRC_POLY = 0xB2;

static_assert(BEESIGN_PL_MAX_LEN == 60, "payload limit changed: review the length boundary tests");

// Frame: header, type, length, payload, CRC. The CRC is reflected poly 0xB2 over the bytes before it (beesignCRC).
uint8_t crcOf(const uint8_t *data, int count)
{
    uint8_t crc = 0;
    for (int i = 0; i < count; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 1) ? (uint8_t)((crc >> 1) ^ CRC_POLY) : (uint8_t)(crc >> 1);
        }
    }
    return crc;
}

void feed(const uint8_t *data, int count)
{
    for (int i = 0; i < count; i++) {
        bsReceiveFrame(data[i]);
    }
}

} // namespace

TEST(BeesignReceiveTest, StatusFrameIsAccepted)
{
    memset(&bsDevice, 0, sizeof(bsDevice));
    uint8_t frame[] = { BEESIGN_HDR, BEESIGN_V_GET_STATUS | BEESIGN_TYPE_MASK_FM, STATUS_PAYLOAD_LEN, 7, 0x16, 0x5D, 0, 0, 0 };
    frame[STATUS_CRC_INDEX] = crcOf(frame, STATUS_CRC_INDEX);
    feed(frame, sizeof(frame));
    EXPECT_EQ(7, bsDevice.channel);
}

TEST(BeesignReceiveTest, LengthZeroFrameDoesNotSwallowTheNextStatusFrame)
{
    memset(&bsDevice, 0, sizeof(bsDevice));
    // Header, type, length 0: the parser must resync at the next header byte.
    const uint8_t bad[] = { BEESIGN_HDR, 0x11, 0x00 };
    uint8_t good[] = { BEESIGN_HDR, BEESIGN_V_GET_STATUS | BEESIGN_TYPE_MASK_FM, STATUS_PAYLOAD_LEN, 23, 0x17, 0x39, 0, 0, 0 };
    good[STATUS_CRC_INDEX] = crcOf(good, STATUS_CRC_INDEX);
    feed(bad, sizeof(bad));
    feed(good, sizeof(good));
    EXPECT_EQ(23, bsDevice.channel);
}

TEST(BeesignReceiveTest, OversizedLengthFrameDoesNotSwallowTheNextStatusFrame)
{
    memset(&bsDevice, 0, sizeof(bsDevice));
    const uint8_t bad[] = { BEESIGN_HDR, 0x11, BEESIGN_PL_MAX_LEN + 1 };
    uint8_t good[STATUS_FRAME_SIZE] = { BEESIGN_HDR, BEESIGN_V_GET_STATUS | BEESIGN_TYPE_MASK_FM, STATUS_PAYLOAD_LEN, 31, 0x16, 0x0A, 0, 0, 0 };
    good[STATUS_CRC_INDEX] = crcOf(good, STATUS_CRC_INDEX);
    feed(bad, sizeof(bad));
    feed(good, sizeof(good));
    EXPECT_EQ(31, bsDevice.channel);
}

TEST(BeesignReceiveTest, MaximumLengthFrameIsAccepted)
{
    memset(&bsDevice, 0, sizeof(bsDevice));
    uint8_t frame[BEESIGN_PL_MAX_LEN + 4] = { BEESIGN_HDR, BEESIGN_V_GET_STATUS | BEESIGN_TYPE_MASK_FM, BEESIGN_PL_MAX_LEN, 37, 0x16, 0xE0 };
    frame[sizeof(frame) - 1] = crcOf(frame, sizeof(frame) - 1);
    feed(frame, sizeof(frame));
    EXPECT_EQ(37, bsDevice.channel);
}

TEST(BeesignReceiveTest, BadCrcFrameIsRejected)
{
    memset(&bsDevice, 0, sizeof(bsDevice));
    uint8_t frame[STATUS_FRAME_SIZE] = { BEESIGN_HDR, BEESIGN_V_GET_STATUS | BEESIGN_TYPE_MASK_FM, STATUS_PAYLOAD_LEN, 9, 0x16, 0x5D, 0, 0, 0 };
    frame[STATUS_CRC_INDEX] = crcOf(frame, STATUS_CRC_INDEX) ^ 0x01;
    feed(frame, sizeof(frame));
    EXPECT_EQ(0, bsDevice.channel);
}

extern "C" {
int16_t debug[DEBUG16_VALUE_COUNT] = {};
uint8_t debugMode = 0;
serialPortConfig_t *findSerialPortConfig(serialPortFunction_e) { return nullptr; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) { return nullptr; }
void serialWrite(serialPort_t *, uint8_t) {}
uint32_t serialRxBytesWaiting(const serialPort_t *) { return 0; }
uint8_t serialRead(serialPort_t *) { return 0; }
}
