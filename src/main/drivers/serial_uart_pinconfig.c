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

/*
 * UART pin configuration common to all MCUs.
 */

/*
 * Authors:
 * jflyper - Created as a part of configurable UART/refactoring.
*/

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#include "build/build_config.h"

#include "common/utils.h"

#include "drivers/rcc.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_uart_impl.h"

// uartPinConfigure() indexes the pin arrays with the device number.
STATIC_ASSERT(LPUARTDEV_1 == RESOURCE_LPUART_OFFSET, lpuart_pin_slot_mismatch);
STATIC_ASSERT(UARTDEV_10 < RESOURCE_LPUART_OFFSET, uart_pin_slot_overlaps_lpuart);

#if UARTDEV_COUNT > 0
FAST_RAM_ZERO_INIT uartDevice_t uartDevice[UARTDEV_COUNT];      // Only those configured in target.h
#endif
FAST_RAM_ZERO_INIT uartDevice_t *uartDevmap[UARTDEV_COUNT_MAX]; // Full array

void uartPinConfigure(const serialPinConfig_t *pSerialPinConfig) {
#if UARTDEV_COUNT > 0
    uartDevice_t *uartdev = uartDevice;
    for (size_t hindex = 0; hindex < UARTDEV_COUNT; hindex++) {
        const uartHardware_t *hardware = &uartHardware[hindex];
        const UARTDevice_e device = hardware->device;
#if defined(AT32F4)
        bool swap = false;
#endif
        for (int pindex = 0 ; pindex < UARTHARDWARE_MAX_PINS ; pindex++) {
#if defined(STM32H7) || defined(AT32F4)
            if (hardware->rxPins[pindex].pin && (hardware->rxPins[pindex].pin == pSerialPinConfig->ioTagRx[device]))
                uartdev->rx = hardware->rxPins[pindex];
            if (hardware->txPins[pindex].pin && (hardware->txPins[pindex].pin == pSerialPinConfig->ioTagTx[device]))
                uartdev->tx = hardware->txPins[pindex];
#if defined(AT32F4)
            // A TX pad wired to an RX-capable pin (and the reverse) needs the USART TX/RX swap.
            if (hardware->rxPins[pindex].pin && (hardware->rxPins[pindex].pin == pSerialPinConfig->ioTagTx[device])) {
                uartdev->tx = hardware->rxPins[pindex];
                swap = true;
            }
            if (hardware->txPins[pindex].pin && (hardware->txPins[pindex].pin == pSerialPinConfig->ioTagRx[device])) {
                uartdev->rx = hardware->txPins[pindex];
                swap = true;
            }
#endif
#else
            if (hardware->rxPins[pindex] && (hardware->rxPins[pindex] == pSerialPinConfig->ioTagRx[device]))
                uartdev->rx = pSerialPinConfig->ioTagRx[device];
            if (hardware->txPins[pindex] && (hardware->txPins[pindex] == pSerialPinConfig->ioTagTx[device]))
                uartdev->tx = pSerialPinConfig->ioTagTx[device];
#endif
        }
#if defined(STM32H7) || defined(AT32F4)
        if (uartdev->rx.pin || uartdev->tx.pin) {
#else
        if (uartdev->rx || uartdev->tx) {
#endif
            uartdev->hardware = hardware;
#if defined(AT32F4)
            uartdev->pinSwap = swap;
#endif
            uartDevmap[device] = uartdev++;
        }
    }
#else
    UNUSED(pSerialPinConfig);
#endif
}
