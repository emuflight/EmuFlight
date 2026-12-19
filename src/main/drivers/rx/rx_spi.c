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

// This file is copied with modifications from project Deviation,
// see http://deviationtx.com

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "platform.h"

#ifdef USE_RX_SPI

#include "build/build_config.h"

#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "drivers/rcc.h"
#include "drivers/system.h"
#include "drivers/nvic.h"
#include "drivers/time.h"

#ifdef USE_RX_EXPRESSLRS
#include "common/utils.h"
#include "drivers/exti.h"
#include "rx/rx_spi.h"
#include "rx/expresslrs.h"
#endif

#include "pg/rx_spi.h"

#include "rx_spi.h"

#if defined(USE_RX_EXPRESSLRS) && (defined(USE_RX_CC2500) || defined(USE_RX_FLYSKY) || defined(USE_RX_V202) || defined(USE_RX_SYMA) || defined(USE_RX_CX10) || defined(USE_RX_H8_3D) || defined(USE_RX_KN) || defined(USE_RX_INAV))
#error "USE_RX_EXPRESSLRS cannot share a build with the polled SPI receivers: their transfers ignore commandData and the status byte here"
#endif

#ifdef USE_RX_EXPRESSLRS
// Interrupt-driven receiver: transfers go through the SPI segment queue
// 13.5 MHz max SPI frequency
#define RX_MAX_SPI_CLK_HZ 13500000
// 6.5 MHz max SPI frequency during startup
#define RX_STARTUP_MAX_SPI_CLK_HZ 6500000

static extDevice_t rxSpiDevice;
static extDevice_t *dev = &rxSpiDevice;

static IO_t extiPin = IO_NONE;
static bool extiLevel = true;
static extiCallbackRec_t rxSpiExtiCallbackRec;

static volatile bool extiHasOccurred = false;
static volatile timeUs_t lastExtiTimeUs = 0;

static uint32_t spiNormalSpeedMhz = RX_MAX_SPI_CLK_HZ;

extDevice_t *rxSpiGetDevice(void)
{
    return dev;
}

void rxSpiExtiHandler(extiCallbackRec_t* callback)
{
    UNUSED(callback);

    lastExtiTimeUs = microsISR();
    extiHasOccurred = true;

#ifdef USE_RX_EXPRESSLRS
    expressLrsISR(true);
#endif
}

void rxSpiSetNormalSpeedMhz(uint32_t mhz)
{
    spiNormalSpeedMhz = mhz;
}

void rxSpiNormalSpeed(void)
{
    spiSetClkDivisor(dev, spiCalculateDivider(spiNormalSpeedMhz));
}

void rxSpiStartupSpeed(void)
{
    spiSetClkDivisor(dev, spiCalculateDivider(RX_STARTUP_MAX_SPI_CLK_HZ));
}

bool rxSpiDeviceInit(const rxSpiConfig_t *rxSpiConfig)
{
    if (!spiSetBusInstance(dev, rxSpiConfig->spibus)) {
        return false;
    }

    const IO_t rxCsPin = IOGetByTag(rxSpiConfig->csnTag);
    IOInit(rxCsPin, OWNER_RX_SPI_CS, 0);
    IOConfigGPIO(rxCsPin, SPI_IO_CS_CFG);
    dev->busType_u.spi.csnPin = rxCsPin;

    // Set the clock phase/polarity
    spiSetClkPhasePolarity(dev, true);
    rxSpiNormalSpeed();

    IOHi(rxCsPin);

    extiPin = IOGetByTag(rxSpiConfig->extiIoTag);

    if (extiPin) {
        IOInit(extiPin, OWNER_RX_SPI_EXTI, 0);
    }

    return true;
}

void rxSpiExtiInit(ioConfig_t rxSpiExtiPinConfig, extiTrigger_t rxSpiExtiPinTrigger)
{
    if (extiPin) {
        // Use interrupts on the EXTI pin
        if (rxSpiExtiPinTrigger == EXTI_TRIGGER_FALLING) {
            extiLevel = false;
        }

        EXTIHandlerInit(&rxSpiExtiCallbackRec, rxSpiExtiHandler);
        EXTIConfig(extiPin, &rxSpiExtiCallbackRec, NVIC_PRIO_RX_INT_EXTI, rxSpiExtiPinConfig, rxSpiExtiPinTrigger);
        EXTIEnable(extiPin, true);

        // Check that we've not missed the rising edge on the interrupt line
        if (rxSpiGetExtiState()) {
            rxSpiExtiHandler(NULL);
        }
    }
}

void rxSpiDmaEnable(bool enable)
{
    spiDmaEnable(dev, enable);
}

uint8_t rxSpiTransferByte(uint8_t data)
{
    return spiReadWrite(dev, data);
}

uint8_t rxSpiWriteByte(uint8_t data)
{
    return spiReadWrite(dev, data);
}

uint8_t rxSpiWriteCommand(uint8_t command, uint8_t data)
{
    spiWriteReg(dev, command, data);
    return 0;
}

uint8_t rxSpiWriteCommandMulti(uint8_t command, const uint8_t *data, uint8_t length)
{
    spiWriteRegBuf(dev, command, (uint8_t *)data, length);
    return 0;
}

uint8_t rxSpiReadCommand(uint8_t command, uint8_t data)
{
    UNUSED(data);
    return spiReadReg(dev, command);
}

uint8_t rxSpiReadCommandMulti(uint8_t command, uint8_t commandData, uint8_t *retData, uint8_t length)
{
    UNUSED(commandData);
    spiReadRegBuf(dev, command, retData, length);
    return 0;
}

bool rxSpiExtiConfigured(void)
{
    return extiPin != IO_NONE;
}

bool rxSpiGetExtiState(void)
{
    return IORead(extiPin);
}

bool rxSpiPollExti(void)
{
    return extiHasOccurred;
}

void rxSpiResetExti(void)
{
    extiHasOccurred = false;
}

timeUs_t rxSpiGetLastExtiTimeUs(void)
{
    return lastExtiTimeUs;
}

bool rxSpiIsBusy(void)
{
    return spiIsBusy(dev);
}

void rxSpiTransferCommandMulti(uint8_t *data, uint8_t length)
{
    spiReadWriteBuf(dev, data, data, length);
}

#else
static extDevice_t rxSpiDevice;
static extDevice_t *dev = &rxSpiDevice;

#define DISABLE_RX()    {IOHi(dev->busType_u.spi.csnPin);}
#define ENABLE_RX()     {IOLo(dev->busType_u.spi.csnPin);}

bool rxSpiDeviceInit(const rxSpiConfig_t *rxSpiConfig) {
    if (!spiSetBusInstance(dev, rxSpiConfig->spibus)) {
        return false;
    }
    const IO_t rxCsPin = IOGetByTag(rxSpiConfig->csnTag);
    IOInit(rxCsPin, OWNER_RX_SPI_CS, 0);
    IOConfigGPIO(rxCsPin, SPI_IO_CS_CFG);
    dev->busType_u.spi.csnPin = rxCsPin;
    DISABLE_RX();
    spiSetDivisor(dev->bus->busType_u.spi.instance, SPI_CLOCK_STANDARD);
    return true;
}

uint8_t rxSpiTransferByte(uint8_t data) {
    return spiTransferByte(dev->bus->busType_u.spi.instance, data);
}

uint8_t rxSpiWriteByte(uint8_t data) {
    ENABLE_RX();
    const uint8_t ret = rxSpiTransferByte(data);
    DISABLE_RX();
    return ret;
}

uint8_t rxSpiWriteCommand(uint8_t command, uint8_t data) {
    ENABLE_RX();
    const uint8_t ret = rxSpiTransferByte(command);
    rxSpiTransferByte(data);
    DISABLE_RX();
    return ret;
}

uint8_t rxSpiWriteCommandMulti(uint8_t command, const uint8_t *data, uint8_t length) {
    ENABLE_RX();
    const uint8_t ret = rxSpiTransferByte(command);
    for (uint8_t i = 0; i < length; i++) {
        rxSpiTransferByte(data[i]);
    }
    DISABLE_RX();
    return ret;
}

uint8_t rxSpiReadCommand(uint8_t command, uint8_t data) {
    ENABLE_RX();
    rxSpiTransferByte(command);
    const uint8_t ret = rxSpiTransferByte(data);
    DISABLE_RX();
    return ret;
}

uint8_t rxSpiReadCommandMulti(uint8_t command, uint8_t commandData, uint8_t *retData, uint8_t length) {
    ENABLE_RX();
    const uint8_t ret = rxSpiTransferByte(command);
    for (uint8_t i = 0; i < length; i++) {
        retData[i] = rxSpiTransferByte(commandData);
    }
    DISABLE_RX();
    return ret;
}
#endif
#endif
