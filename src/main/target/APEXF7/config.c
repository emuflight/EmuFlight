/*
 * This file is part of EmuFlight.
 *
 * EmuFlight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * EmuFlight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with EmuFlight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include "platform.h"
#ifdef USE_TARGET_CONFIG
#include "io/serial.h"
#include "pg/pinio.h"
#include "pg/piniobox.h"

void targetConfiguration(void) {
    pinioBoxConfigMutable()->permanentId[0] = 0;
    pinioBoxConfigMutable()->permanentId[1] = 40;
    pinioBoxConfigMutable()->permanentId[2] = 255;
    pinioBoxConfigMutable()->permanentId[3] = 255;
    pinioConfigMutable()->config[0] = 129;
    pinioConfigMutable()->config[1] = 129;

    // UART4 default: MSP DisplayPort for DJI Vista/O3 (matches BF: serial 3 1)
    serialPortConfig_t *uart4Port = serialFindPortConfiguration(SERIAL_PORT_UART4);
    if (uart4Port) {
        uart4Port->functionMask = FUNCTION_MSP;
    }
}
#endif
