/*
 * This file is part of EmuFlight. It is derived from Cleanflight.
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

#include <stdint.h>
#include <stdbool.h>

#include <limits.h>
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "drivers/serial.h"
    #include "drivers/serial_softserial.h"
    #include "drivers/serial_uart.h"
    #include "drivers/system.h"

    #include "io/serial.h"

    void serialInit(bool softserialEnabled, serialPortIdentifier_e serialPortToDisable);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

TEST(IoSerialTest, TestFindPortConfig)
{
    // given
    serialInit(false, SERIAL_PORT_NONE);

    // when
    serialPortConfig_t *portConfig = findSerialPortConfig(FUNCTION_MSP);

    // then
    EXPECT_EQ(NULL, portConfig);
}

TEST(IoSerialTest, PortIdentifiersKeepWireValues)
{
    // MSP carries these values (BF 4.5 numbering)
    EXPECT_EQ(7, SERIAL_PORT_USART8);
    EXPECT_EQ(8, SERIAL_PORT_UART9);
    EXPECT_EQ(9, SERIAL_PORT_USART10);
    EXPECT_EQ(20, SERIAL_PORT_USB_VCP);
    EXPECT_EQ(30, SERIAL_PORT_SOFTSERIAL1);
    EXPECT_EQ(31, SERIAL_PORT_SOFTSERIAL2);
    EXPECT_EQ(40, SERIAL_PORT_LPUART1);
}

TEST(IoSerialTest, IdentifierToPinSlot)
{
    EXPECT_EQ(0, SERIAL_PORT_IDENTIFIER_TO_INDEX(SERIAL_PORT_USART1));
    EXPECT_EQ(7, SERIAL_PORT_IDENTIFIER_TO_INDEX(SERIAL_PORT_USART8));
    EXPECT_EQ(8, SERIAL_PORT_IDENTIFIER_TO_INDEX(SERIAL_PORT_UART9));
    EXPECT_EQ(9, SERIAL_PORT_IDENTIFIER_TO_INDEX(SERIAL_PORT_USART10));
    EXPECT_EQ(10, SERIAL_PORT_IDENTIFIER_TO_INDEX(SERIAL_PORT_LPUART1));
    // soft serial slots follow the LPUART slot, never overlap it
    EXPECT_EQ(RESOURCE_LPUART_OFFSET + 1, RESOURCE_SOFT_OFFSET);
    EXPECT_EQ(RESOURCE_SOFT_OFFSET, SERIAL_PORT_IDENTIFIER_TO_INDEX(SERIAL_PORT_SOFTSERIAL1));
    EXPECT_EQ(RESOURCE_SOFT_OFFSET + 1, SERIAL_PORT_IDENTIFIER_TO_INDEX(SERIAL_PORT_SOFTSERIAL2));
    EXPECT_EQ(UARTDEV_9, SERIAL_PORT_IDENTIFIER_TO_UARTDEV(SERIAL_PORT_UART9));
    EXPECT_EQ(UARTDEV_10, SERIAL_PORT_IDENTIFIER_TO_UARTDEV(SERIAL_PORT_USART10));
    EXPECT_EQ(LPUARTDEV_1, SERIAL_PORT_IDENTIFIER_TO_UARTDEV(SERIAL_PORT_LPUART1));
}

TEST(IoSerialTest, StoredIdentifiersFollowThePortTable)
{
    memset(serialConfigMutable(), 0, sizeof(serialConfig_t));
    // older firmware stored identifier 0 where the table now names another port
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        serialConfigMutable()->portConfigs[i].identifier = (i % 2) ? SERIAL_PORT_NONE : SERIAL_PORT_USART1;
        serialConfigMutable()->portConfigs[i].functionMask = 1u << i;
    }

    serialInit(false, SERIAL_PORT_NONE);

    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        EXPECT_EQ(serialPortIdentifiers[i], serialConfig()->portConfigs[i].identifier) << "slot " << i;
        // only the identifier is repaired; the function assignment of the slot stays
        EXPECT_EQ(1u << i, serialConfig()->portConfigs[i].functionMask) << "slot " << i;
    }

    // leave no function assignment behind for other tests
    memset(serialConfigMutable(), 0, sizeof(serialConfig_t));
}

static UARTDevice_e lastUartDevice;
static serialPort_t stubUartPort;

TEST(IoSerialTest, NewPortsReachUartOpen)
{
    const struct { serialPortIdentifier_e id; UARTDevice_e dev; } ports[] = {
        { SERIAL_PORT_UART9, UARTDEV_9 },
        { SERIAL_PORT_USART10, UARTDEV_10 },
        { SERIAL_PORT_LPUART1, LPUARTDEV_1 },
    };
    memset(serialPinConfigMutable(), 0, sizeof(serialPinConfig_t));
    for (const auto &p : ports) {
        // a port with no pin assigned is dropped by serialInit
        serialPinConfigMutable()->ioTagRx[SERIAL_PORT_IDENTIFIER_TO_INDEX(p.id)] = 1;
    }
    serialInit(false, SERIAL_PORT_NONE);
    for (const auto &p : ports) {
        bool listed = false;
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            listed = listed || serialPortIdentifiers[i] == p.id;
        }
        EXPECT_TRUE(listed) << "identifier " << p.id;
        lastUartDevice = (UARTDevice_e)-1;
        EXPECT_TRUE(openSerialPort(p.id, FUNCTION_MSP, NULL, NULL, 115200, MODE_RXTX, SERIAL_NOT_INVERTED) != NULL) << "identifier " << p.id;
        EXPECT_EQ(p.dev, lastUartDevice) << "identifier " << p.id;
    }
    // an identifier outside the port table must not reach uartOpen
    lastUartDevice = (UARTDevice_e)-1;
    EXPECT_TRUE(openSerialPort((serialPortIdentifier_e)41, FUNCTION_MSP, NULL, NULL, 115200, MODE_RXTX, SERIAL_NOT_INVERTED) == NULL);
    EXPECT_EQ((UARTDevice_e)-1, lastUartDevice);

    // LPUART1 without a pin is not offered
    serialPinConfigMutable()->ioTagRx[SERIAL_PORT_IDENTIFIER_TO_INDEX(SERIAL_PORT_LPUART1)] = 0;
    serialInit(false, SERIAL_PORT_NONE);
    EXPECT_TRUE(openSerialPort(SERIAL_PORT_LPUART1, FUNCTION_MSP, NULL, NULL, 115200, MODE_RXTX, SERIAL_NOT_INVERTED) == NULL);
    EXPECT_EQ((UARTDevice_e)-1, lastUartDevice);

    memset(serialPinConfigMutable(), 0, sizeof(serialPinConfig_t));
}

// STUBS
extern "C" {
    void delay(uint32_t) {}

    bool isSerialTransmitBufferEmpty(const serialPort_t *) { return true; }

    void systemResetToBootloader(bootloaderRequestType_e) {}

    bool telemetryCheckRxPortShared(const serialPortConfig_t *) { return false; }

    uint32_t serialRxBytesWaiting(const serialPort_t *) { return 0; }
    uint8_t serialRead(serialPort_t *) { return 0; }
    void serialWrite(serialPort_t *, uint8_t) {}

    serialPort_t *usbVcpOpen(void) { return NULL; }

    serialPort_t *uartOpen(UARTDevice_e device, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) {
      lastUartDevice = device;
      return &stubUartPort;
    }

    serialPort_t *openSoftSerial(softSerialPortIndex_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) {
      return NULL;
    }

    void serialSetCtrlLineStateCb(serialPort_t *, void (*)(void *, uint16_t ), void *) {}
    void serialSetCtrlLineState(serialPort_t *, uint16_t ) {}
    uint32_t serialTxBytesFree(const serialPort_t *) {return 1;}

    void serialSetBaudRateCb(serialPort_t *, void (*)(serialPort_t *context, uint32_t baud), serialPort_t *) {}

    void pinioSet(int, bool) {}
}
