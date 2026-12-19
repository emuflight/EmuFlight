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

#include <stdbool.h>

#include "platform.h"

#ifdef USE_RX_BIND

#include "config/feature.h"

#include "pg/rx_spi.h"

#include "rx/rx_bind.h"
#include "rx/rx_spi.h"
#include "rx/rx_spi_common.h"

bool startRxBind(void)
{
    if (!feature(FEATURE_RX_SPI)) {
        return false;
    }

    switch (rxSpiConfig()->rx_spi_protocol) {
    default:
        return false;
#ifdef USE_RX_CC2500_BIND
    case RX_SPI_FRSKY_D:
    case RX_SPI_FRSKY_X:
    case RX_SPI_REDPINE:
    case RX_SPI_SFHSS:
#endif
#ifdef USE_RX_FLYSKY
    case RX_SPI_A7105_FLYSKY:
    case RX_SPI_A7105_FLYSKY_2A:
#endif
#ifdef USE_RX_EXPRESSLRS
    case RX_SPI_EXPRESSLRS:
#endif
        rxSpiBind();
        return true;
    }
}
#endif
