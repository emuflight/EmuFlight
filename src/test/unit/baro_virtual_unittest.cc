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
#include <string.h>

#include <atomic>
#include <thread>

extern "C" {

#include "platform.h"
#include "target.h"
#include "drivers/barometer/barometer.h"
#include "drivers/barometer/barometer_virtual.h"
#include "drivers/bus.h"

}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static baroDev_t dev;

static void detectFresh(void)
{
    memset(&dev, 0, sizeof(dev));
    ASSERT_TRUE(virtualBaroDetect(&dev));
}

TEST(BaroVirtualTest, DetectSetsEveryOperation)
{
    detectFresh();
    EXPECT_TRUE(dev.combined_read);
    EXPECT_EQ(10000, dev.ut_delay);
    EXPECT_EQ(10000, dev.up_delay);
    EXPECT_NE(nullptr, dev.start_ut);
    EXPECT_NE(nullptr, dev.read_ut);
    EXPECT_NE(nullptr, dev.get_ut);
    EXPECT_NE(nullptr, dev.start_up);
    EXPECT_NE(nullptr, dev.read_up);
    EXPECT_NE(nullptr, dev.get_up);
    EXPECT_NE(nullptr, dev.calculate);
}

TEST(BaroVirtualTest, DetectGivesTheDeviceABusThatIsNotNull)
{
    // baroUpdate() calls busBusy(), which reads dev->bus->busType in builds with SPI
    detectFresh();
    ASSERT_NE(nullptr, dev.dev.bus);
    EXPECT_EQ(BUS_TYPE_NONE, dev.dev.bus->busType);
}

TEST(BaroVirtualTest, OperationsSucceed)
{
    detectFresh();
    EXPECT_TRUE(dev.start_up(&dev));
    EXPECT_TRUE(dev.read_up(&dev));
    EXPECT_TRUE(dev.get_up(&dev));
    EXPECT_TRUE(dev.start_ut(&dev));
    EXPECT_TRUE(dev.read_ut(&dev));
    EXPECT_TRUE(dev.get_ut(&dev));
}

TEST(BaroVirtualTest, DefaultsAreSeaLevelAnd25C)
{
    detectFresh();
    int32_t pressure = 0, temperature = 0;
    dev.calculate(&pressure, &temperature);
    EXPECT_EQ(101325, pressure);
    EXPECT_EQ(2500, temperature);
}

TEST(BaroVirtualTest, SetChangesReportedValues)
{
    detectFresh();
    virtualBaroSet(85000, -1000);
    int32_t pressure = 0, temperature = 0;
    dev.calculate(&pressure, &temperature);
    EXPECT_EQ(85000, pressure);
    EXPECT_EQ(-1000, temperature);
}

TEST(BaroVirtualTest, DetectRestoresDefaultsAfterSet)
{
    detectFresh();
    virtualBaroSet(1, 2);
    detectFresh();
    int32_t pressure = 0, temperature = 0;
    dev.calculate(&pressure, &temperature);
    EXPECT_EQ(101325, pressure);
    EXPECT_EQ(2500, temperature);
}

TEST(BaroVirtualTest, CalculateAcceptsNullOutputs)
{
    detectFresh();
    int32_t pressure = 7;
    dev.calculate(&pressure, nullptr);
    EXPECT_EQ(101325, pressure);
    int32_t temperature = 7;
    dev.calculate(nullptr, &temperature);
    EXPECT_EQ(2500, temperature);
    dev.calculate(nullptr, nullptr);
}

TEST(BaroVirtualTest, SetKeepsBothWordsAtTheExtremes)
{
    baroDev_t baro = {};
    virtualBaroDetect(&baro);
    const int32_t values[][2] = { { INT32_MIN, INT32_MAX }, { INT32_MAX, INT32_MIN }, { -1, 0 }, { 0, -1 } };
    for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); i++) {
        virtualBaroSet(values[i][0], values[i][1]);
        int32_t pressure = 0, temperature = 0;
        baro.calculate(&pressure, &temperature);
        EXPECT_EQ(values[i][0], pressure);
        EXPECT_EQ(values[i][1], temperature);
    }
}

TEST(BaroVirtualTest, AReadNeverMixesTwoConcurrentUpdates)
{
    baroDev_t baro = {};
    virtualBaroDetect(&baro);
    virtualBaroSet(0, 0);                           // start from a pair that sums to zero
    std::atomic<bool> stop(false);
    std::atomic<uint32_t> updates(0);
    // two writers: the UDP thread and the detection both call virtualBaroSet() in SITL
    auto writerLoop = [&stop, &updates](int32_t base) {
        int32_t n = base;
        while (!stop.load()) {
            virtualBaroSet(n, -n);                  // the pair always sums to zero
            n = (n >= base + 1000000) ? base : n + 1;
            updates.fetch_add(1);
        }
    };
    std::thread writerA(writerLoop, 1);
    std::thread writerB(writerLoop, 5000000);
    while (updates.load() < 1000) {                 // the writers run before the first read
    }
    const uint32_t updatesAtStart = updates.load();

    int mixed = 0;
    for (int i = 0; i < 40000000; i++) {
        int32_t pressure = 0, temperature = 0;
        baro.calculate(&pressure, &temperature);
        if (pressure + temperature != 0) {
            mixed++;
        }
    }
    const uint32_t updatesAtEnd = updates.load();
    stop.store(true);
    writerA.join();
    writerB.join();
    EXPECT_GT(updatesAtEnd, updatesAtStart + 1000); // the writers made progress during the reads
    EXPECT_EQ(0, mixed);
}
