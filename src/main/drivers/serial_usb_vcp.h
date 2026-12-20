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

#pragma once

#include "drivers/serial.h"
#include "drivers/time.h"

#if defined(STM32F7) || defined(STM32H7)
#include "common/maths.h"

#include "usbd_cdc.h"

extern USBD_HandleTypeDef  USBD_Device;
#endif

// Transmit drain tracker for isSerialTransmitBufferEmpty() on USB VCP.
// Blocking callers poll until empty, so queued output must not read as empty,
// but a host that stops reading must not hang the FC.
typedef struct {
    uint32_t lastPending;
    timeMs_t lastSampleMs;
    timeMs_t lastChangeMs;
} usbVcpTxDrain_t;

// pending: count that shrinks as data leaves for the host.
// True when nothing is pending, or pending has not changed for timeoutMs of
// continuous polling. A poll gap longer than timeoutMs restarts the clock.
static inline bool usbVcpTxDrained(usbVcpTxDrain_t *drain, uint32_t pending, timeMs_t timeoutMs)
{
    const timeMs_t now = millis();

    if (pending != drain->lastPending || now - drain->lastSampleMs > timeoutMs) {
        drain->lastPending = pending;
        drain->lastChangeMs = now;
    }
    drain->lastSampleMs = now;

    return pending == 0 || now - drain->lastChangeMs > timeoutMs;
}

typedef struct {
    serialPort_t port;

    // Buffer used during bulk writes.
    uint8_t txBuf[20];
    uint8_t txAt;
    // Set if the port is in bulk write mode and can buffer.
    bool buffering;
} vcpPort_t;

serialPort_t *usbVcpOpen(void);
struct serialPort_s;
uint32_t usbVcpGetBaudRate(struct serialPort_s *instance);
uint8_t usbVcpIsConnected(void);
