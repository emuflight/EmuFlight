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

// Compiles the real dma_reqmap_mcu.c under -DSTM32F7. Covers what an F4-only compile
// (dma_reqmap_unittest.cc) cannot exercise: the DMA_CHANNEL_x-macro variant of DMA()
// (F4 uses DMA_Channel_x, a different macro entirely) and the UARTDEV_7/UARTDEV_8 table
// rows that exist only under #if defined(STM32F7).

extern "C" {

#include "platform.h"
#include "drivers/adc.h"
#include "drivers/dma_reqmap.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/timer.h"

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// --- F7-exclusive UART entries: no F4 equivalent, unreachable from the F4 test binary ---

TEST(DmaReqmapF7Unittest, Uart7RxAndTxResolveToDistinctStreams)
{
    const dmaChannelSpec_t *rx = dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_RX, UARTDEV_7, 0);
    const dmaChannelSpec_t *tx = dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_TX, UARTDEV_7, 0);

    ASSERT_NE(rx, nullptr);
    ASSERT_NE(tx, nullptr);
    EXPECT_NE(rx->ref, tx->ref);
}

TEST(DmaReqmapF7Unittest, Uart8RxAndTxResolveToDistinctStreams)
{
    const dmaChannelSpec_t *rx = dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_RX, UARTDEV_8, 0);
    const dmaChannelSpec_t *tx = dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_TX, UARTDEV_8, 0);

    ASSERT_NE(rx, nullptr);
    ASSERT_NE(tx, nullptr);
    EXPECT_NE(rx->ref, tx->ref);
}

TEST(DmaReqmapF7Unittest, Uart7HasNoSecondAlternateOption)
{
    // UARTDEV_7/8 list exactly one silicon-valid option each -- unlike UARTDEV_1, opt 1 must fail closed.
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_RX, UARTDEV_7, 1), nullptr);
}

// --- Shared UART entries: confirm the same rows F4 covers also resolve under the F7 compile ---

TEST(DmaReqmapF7Unittest, Uart1RxAndTxResolveToDistinctStreams)
{
    const dmaChannelSpec_t *rx = dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_RX, UARTDEV_1, 0);
    const dmaChannelSpec_t *tx = dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_TX, UARTDEV_1, 0);

    ASSERT_NE(rx, nullptr);
    ASSERT_NE(tx, nullptr);
    EXPECT_NE(rx->ref, tx->ref);
}

// --- Adversarial: same fail-closed contract must hold under the F7 macro variant too ---

TEST(DmaReqmapF7Unittest, RejectsNegativeOptIndex)
{
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_RX, UARTDEV_7, -1), nullptr);
}

TEST(DmaReqmapF7Unittest, RejectsOptIndexPastTableWidth)
{
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_UART_RX, UARTDEV_7, MAX_PERIPHERAL_DMA_OPTIONS), nullptr);
}

// --- Timer table (IT #1396): dmaGetChannelSpecByTimerValue() was a stub returning NULL
// unconditionally on F4/F7 until this table was implemented -- verifies the real per-option
// data, not just that a value comes back. ---

TEST(DmaReqmapF7Unittest, Tim1Ch1AllThreeOptionsResolveToDistinctStreams)
{
    const dmaChannelSpec_t *opt0 = dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, TIM_CHANNEL_1, 0);
    const dmaChannelSpec_t *opt1 = dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, TIM_CHANNEL_1, 1);
    const dmaChannelSpec_t *opt2 = dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, TIM_CHANNEL_1, 2);

    ASSERT_NE(opt0, nullptr);
    ASSERT_NE(opt1, nullptr);
    ASSERT_NE(opt2, nullptr);
    EXPECT_NE(opt0->ref, opt1->ref);
    EXPECT_NE(opt0->ref, opt2->ref);
    EXPECT_NE(opt1->ref, opt2->ref);
}

TEST(DmaReqmapF7Unittest, Tim8Ch1SameStreamDifferentChannelOptionsAreDistinguishable)
{
    // TIM8_CH1's two options (DMA(2,2,0) and DMA(2,2,7)) share one physical DMA2_Stream2 --
    // only .channel (the mux selector) tells them apart. A table or lookup bug that ignores
    // .channel would make these two options indistinguishable.
    const dmaChannelSpec_t *opt0 = dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM8, TIM_CHANNEL_1, 0);
    const dmaChannelSpec_t *opt1 = dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM8, TIM_CHANNEL_1, 1);

    ASSERT_NE(opt0, nullptr);
    ASSERT_NE(opt1, nullptr);
    EXPECT_EQ(opt0->ref, opt1->ref);
    EXPECT_NE(opt0->channel, opt1->channel);
}

TEST(DmaReqmapF7Unittest, BurstOffAlternateOptionsMatchReferenceManualRequestMap)
{
    // Expected values come from the DMA request map tables in the reference manual
    // (DMA1: TIM2_CH4 on streams 7 and 6, channel 3; DMA2: TIM1_CH1 on streams 6, 1 and 3, TIM8_CH1-3
    // on stream 2 channel 0 and on streams 2, 3 and 4 channel 7). Targets move a pad to these options so
    // that no two DShot motors share a stream.
    const struct { TIM_TypeDef *tim; uint8_t channel; int opt; dmaResource_t *ref; uint32_t dmaChannel; } expected[] = {
        { (TIM_TypeDef *)TIM1, TIM_CHANNEL_1, 0, (dmaResource_t *)DMA2_Stream6, DMA_CHANNEL_0 },
        { (TIM_TypeDef *)TIM1, TIM_CHANNEL_1, 1, (dmaResource_t *)DMA2_Stream1, DMA_CHANNEL_6 },
        { (TIM_TypeDef *)TIM1, TIM_CHANNEL_1, 2, (dmaResource_t *)DMA2_Stream3, DMA_CHANNEL_6 },
        { (TIM_TypeDef *)TIM2, TIM_CHANNEL_4, 0, (dmaResource_t *)DMA1_Stream7, DMA_CHANNEL_3 },
        { (TIM_TypeDef *)TIM2, TIM_CHANNEL_4, 1, (dmaResource_t *)DMA1_Stream6, DMA_CHANNEL_3 },
        { (TIM_TypeDef *)TIM8, TIM_CHANNEL_1, 1, (dmaResource_t *)DMA2_Stream2, DMA_CHANNEL_7 },
        { (TIM_TypeDef *)TIM8, TIM_CHANNEL_2, 0, (dmaResource_t *)DMA2_Stream2, DMA_CHANNEL_0 },
        { (TIM_TypeDef *)TIM8, TIM_CHANNEL_2, 1, (dmaResource_t *)DMA2_Stream3, DMA_CHANNEL_7 },
        { (TIM_TypeDef *)TIM8, TIM_CHANNEL_3, 0, (dmaResource_t *)DMA2_Stream2, DMA_CHANNEL_0 },
        { (TIM_TypeDef *)TIM8, TIM_CHANNEL_3, 1, (dmaResource_t *)DMA2_Stream4, DMA_CHANNEL_7 },
    };

    for (const auto &e : expected) {
        const dmaChannelSpec_t *spec = dmaGetChannelSpecByTimerValue(e.tim, e.channel, e.opt);
        ASSERT_NE(spec, nullptr) << "channel " << (int)e.channel << " opt " << e.opt;
        EXPECT_EQ(spec->ref, e.ref) << "channel " << (int)e.channel << " opt " << e.opt;
        EXPECT_EQ(spec->channel, e.dmaChannel) << "channel " << (int)e.channel << " opt " << e.opt;
    }
}

TEST(DmaReqmapF7Unittest, Tim1Channels1To3ShareStream6Channel0OnOption0)
{
    // RM0090 Table 44 (DMA2 request mapping), stream 6 channel 0 lists TIM1_CH1, TIM1_CH2 and TIM1_CH3:
    // option 0 of all three channels is the same stream and channel, so a second TIM1 motor pad on option 0
    // gets no stream and the first pad's transfer also sees the other channels' requests.
    // Option 1 moves CH2 to stream 2 channel 6 and CH3 to stream 6 channel 6 (same stream, other channel).
    for (uint8_t channel : { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3 }) {
        const dmaChannelSpec_t *opt0 = dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, channel, 0);
        ASSERT_NE(opt0, nullptr) << "channel " << (int)channel;
        EXPECT_EQ(opt0->ref, (dmaResource_t *)DMA2_Stream6) << "channel " << (int)channel;
        EXPECT_EQ(opt0->channel, (uint32_t)DMA_CHANNEL_0) << "channel " << (int)channel;
    }

    const dmaChannelSpec_t *ch2opt1 = dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, TIM_CHANNEL_2, 1);
    ASSERT_NE(ch2opt1, nullptr);
    EXPECT_EQ(ch2opt1->ref, (dmaResource_t *)DMA2_Stream2);
    EXPECT_EQ(ch2opt1->channel, (uint32_t)DMA_CHANNEL_6);

    const dmaChannelSpec_t *ch3opt1 = dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, TIM_CHANNEL_3, 1);
    ASSERT_NE(ch3opt1, nullptr);
    EXPECT_EQ(ch3opt1->ref, (dmaResource_t *)DMA2_Stream6);
    EXPECT_EQ(ch3opt1->channel, (uint32_t)DMA_CHANNEL_6);

    // CH4 has no channel-0 option: stream 4 channel 6 only.
    EXPECT_EQ(dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, TIM_CHANNEL_4, 1), nullptr);
}

TEST(DmaReqmapF7Unittest, Tim4Ch4HasNoDmaOption)
{
    // The reference manual request map has no TIM4_CH4 entry, so a motor pad on it cannot run per-channel DShot.
    EXPECT_EQ(dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM4, TIM_CHANNEL_4, 0), nullptr);
    EXPECT_EQ(dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM4, TIM_CHANNEL_4, 1), nullptr);
}

TEST(DmaReqmapF7Unittest, RejectsUnmappedTimerChannel)
{
    // TIM3 is in the table, but a channel value past TIM_CHANNEL_4 has no entry.
    EXPECT_EQ(dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM3, TIM_CHANNEL_4 + 1, 0), nullptr);
}

TEST(DmaReqmapF7Unittest, RejectsNegativeTimerOptIndex)
{
    EXPECT_EQ(dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, TIM_CHANNEL_1, -1), nullptr);
}

TEST(DmaReqmapF7Unittest, RejectsTimerOptIndexPastTableWidth)
{
    EXPECT_EQ(dmaGetChannelSpecByTimerValue((TIM_TypeDef *)TIM1, TIM_CHANNEL_1, MAX_TIMER_DMA_OPTIONS), nullptr);
}

// --- dmaGetOptionByTimer()/dmaGetChannelSpecByTimer(): exercise the actual timerHardware_t
// matching path CodeRabbit flagged as untested -- the tests above only call
// dmaGetChannelSpecByTimerValue() with a hand-picked option index, never resolving that index
// from a timerHardware_t the way real call sites do. ---

TEST(DmaReqmapF7Unittest, GetOptionByTimerDisambiguatesSameStreamDifferentChannel)
{
    // TIM8_CH1's two table options (DMA(2,2,0) and DMA(2,2,7)) share DMA2_Stream2 -- only
    // .channel differs. A timer already configured with dmaChannel=7 must resolve to option 1,
    // not option 0, even though both share the same .ref.
    timerHardware_t timerOpt0 = {};
    timerOpt0.tim = (TIM_TypeDef *)TIM8;
    timerOpt0.channel = TIM_CHANNEL_1;
    timerOpt0.dmaRef = (DMA_Stream_TypeDef *)DMA2_Stream2;
    timerOpt0.dmaChannel = 0;

    timerHardware_t timerOpt1 = timerOpt0;
    timerOpt1.dmaChannel = 7;

    EXPECT_EQ(dmaGetOptionByTimer(&timerOpt0), 0);
    EXPECT_EQ(dmaGetOptionByTimer(&timerOpt1), 1);

    const dmaChannelSpec_t *spec0 = dmaGetChannelSpecByTimer(&timerOpt0);
    const dmaChannelSpec_t *spec1 = dmaGetChannelSpecByTimer(&timerOpt1);
    ASSERT_NE(spec0, nullptr);
    ASSERT_NE(spec1, nullptr);
    EXPECT_EQ(spec0->ref, spec1->ref);
    EXPECT_NE(spec0->channel, spec1->channel);
    EXPECT_EQ(spec0->channel, 0u);
    EXPECT_EQ(spec1->channel, 7u);
}

TEST(DmaReqmapF7Unittest, GetOptionByTimerRejectsNullTimer)
{
    EXPECT_EQ(dmaGetOptionByTimer(nullptr), DMA_OPT_UNUSED);
    EXPECT_EQ(dmaGetChannelSpecByTimer(nullptr), nullptr);
}

TEST(DmaReqmapF7Unittest, GetOptionByTimerIgnoresZeroInitializedSlots)
{
    // TIM4_CH2 has only one populated table option (DMA(1,3,2)) -- options 1 and 2 are
    // zero-initialized (.ref == NULL, .channel == 0). A timer with dmaRef == NULL and
    // dmaChannel == 0 must not falsely match one of those empty slots.
    timerHardware_t timer = {};
    timer.tim = (TIM_TypeDef *)TIM4;
    timer.channel = TIM_CHANNEL_2;
    timer.dmaRef = nullptr;
    timer.dmaChannel = 0;

    EXPECT_EQ(dmaGetOptionByTimer(&timer), DMA_OPT_UNUSED);
    EXPECT_EQ(dmaGetChannelSpecByTimer(&timer), nullptr);
}

// --- ADC entries (IT #1462): per-device two-option table, values from the DMA2 request map in the reference manual ---

TEST(DmaReqmapF7Unittest, AdcDevicesResolveToTheirFixedStreamAndChannelPairs)
{
    // ADC1: ST0/ST4 ch0. ADC2: ST2/ST3 ch1. ADC3: ST0/ST1 ch2.
    const struct { int device; int opt; dmaResource_t *ref; uint32_t channel; } expected[] = {
        { ADCDEV_1, 0, (dmaResource_t *)DMA2_Stream0, 0 },
        { ADCDEV_1, 1, (dmaResource_t *)DMA2_Stream4, 0 },
        { ADCDEV_2, 0, (dmaResource_t *)DMA2_Stream2, 1 },
        { ADCDEV_2, 1, (dmaResource_t *)DMA2_Stream3, 1 },
        { ADCDEV_3, 0, (dmaResource_t *)DMA2_Stream0, 2 },
        { ADCDEV_3, 1, (dmaResource_t *)DMA2_Stream1, 2 },
    };

    for (const auto &e : expected) {
        const dmaChannelSpec_t *spec = dmaGetChannelSpecByPeripheral(DMA_PERIPH_ADC, e.device, e.opt);
        ASSERT_NE(spec, nullptr) << "device " << e.device << " opt " << e.opt;
        EXPECT_EQ(spec->ref, e.ref) << "device " << e.device << " opt " << e.opt;
        EXPECT_EQ(spec->channel, e.channel) << "device " << e.device << " opt " << e.opt;
    }
}

TEST(DmaReqmapF7Unittest, AdcRejectsUnusedAndOutOfRangeOpt)
{
    for (int device = ADCDEV_1; device <= ADCDEV_3; device++) {
        EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_ADC, device, DMA_OPT_UNUSED), nullptr);
        EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_ADC, device, 2), nullptr);
        EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_ADC, device, INT8_MAX), nullptr);
        EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_ADC, device, INT8_MIN), nullptr);
    }
}

TEST(DmaReqmapF7Unittest, AdcRejectsDeviceWithNoTableEntry)
{
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_ADC, ADCDEV_COUNT, 0), nullptr);
}

// --- SDIO entry (IT #1477): one device (index 0), two options. Spec: DMA2 Stream3 ch4 (opt 0), DMA2 Stream6 ch4 (opt 1) ---

TEST(DmaReqmapF7Unittest, SdioOptionsResolveToTheirFixedStreamAndChannel)
{
    const dmaChannelSpec_t *opt0 = dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, 0, 0);
    ASSERT_NE(opt0, nullptr);
    EXPECT_EQ(opt0->ref, (dmaResource_t *)DMA2_Stream3);
    EXPECT_EQ(opt0->channel, 4u);

    const dmaChannelSpec_t *opt1 = dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, 0, 1);
    ASSERT_NE(opt1, nullptr);
    EXPECT_EQ(opt1->ref, (dmaResource_t *)DMA2_Stream6);
    EXPECT_EQ(opt1->channel, 4u);
}

TEST(DmaReqmapF7Unittest, SdioRejectsUnusedAndOutOfRangeOpt)
{
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, 0, DMA_OPT_UNUSED), nullptr);
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, 0, 2), nullptr);
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, 0, MAX_PERIPHERAL_DMA_OPTIONS), nullptr);
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, 0, INT8_MAX), nullptr);
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, 0, INT8_MIN), nullptr);
}

TEST(DmaReqmapF7Unittest, SdioHasOnlyDeviceIndexZero)
{
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, 1, 0), nullptr);
    EXPECT_EQ(dmaGetChannelSpecByPeripheral(DMA_PERIPH_SDIO, UINT8_MAX, 0), nullptr);
}
