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

#include "platform.h"

#ifdef USE_VIRTUAL_BARO

#include "common/utils.h"

#include "drivers/bus.h"

#include "barometer.h"
#include "barometer_virtual.h"


// The SITL UDP thread and the detection write while the scheduler reads, and a read must never mix two updates: a
// sequence counter, odd while a writer updates the pair, makes the reader retry and a second writer wait.
// 32 bit atomics only (Cortex-M4 has no 64 bit ones).
static uint32_t virtualSequence;
static int32_t virtualPressure;
static int32_t virtualTemperature;

// The virtual sensor has no bus. The scheduler still asks the bus layer whether the device is busy, and that reads
// dev->bus, so the pointer must not stay null.
static busDevice_t virtualBus = { .busType = BUS_TYPE_NONE };


static bool virtualBaroStart(baroDev_t *baro)
{
    UNUSED(baro);

    return true;
}

static bool virtualBaroReadGet(baroDev_t *baro)
{
    UNUSED(baro);

    return true;
}

static void virtualBaroCalculate(int32_t *pressure, int32_t *temperature)
{
    int32_t p, t;
    uint32_t sequence;
    do {
        sequence = __atomic_load_n(&virtualSequence, __ATOMIC_ACQUIRE);
        p = __atomic_load_n(&virtualPressure, __ATOMIC_RELAXED);
        t = __atomic_load_n(&virtualTemperature, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
    } while ((sequence & 1) || sequence != __atomic_load_n(&virtualSequence, __ATOMIC_RELAXED));

    if (pressure)
        *pressure = p;
    if (temperature)
        *temperature = t;
}

void virtualBaroSet(int32_t pressure, int32_t temperature)
{
    uint32_t sequence;
    do {
        sequence = __atomic_load_n(&virtualSequence, __ATOMIC_RELAXED);
        // take the odd value: update in progress; only one writer gets it
    } while ((sequence & 1) || !__atomic_compare_exchange_n(&virtualSequence, &sequence, sequence + 1, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED));
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&virtualPressure, pressure, __ATOMIC_RELAXED);
    __atomic_store_n(&virtualTemperature, temperature, __ATOMIC_RELAXED);
    __atomic_store_n(&virtualSequence, sequence + 2, __ATOMIC_RELEASE);
}

bool virtualBaroDetect(baroDev_t *baro)
{
    virtualBaroSet(101325, 2500);    // 0 m MSL in Pa, 25 deg in 0.01 C

    baro->dev.bus = &virtualBus;

    // these are dummy as temperature is measured as part of pressure
    baro->combined_read = true;
    baro->ut_delay = 10000;
    baro->get_ut = virtualBaroReadGet;
    baro->read_ut = virtualBaroReadGet;
    baro->start_ut = virtualBaroStart;

    // only _up part is executed, and gets both temperature and pressure
    baro->up_delay = 10000;
    baro->start_up = virtualBaroStart;
    baro->read_up = virtualBaroReadGet;
    baro->get_up = virtualBaroReadGet;
    baro->calculate = virtualBaroCalculate;

    return true;
}
#endif // USE_VIRTUAL_BARO
