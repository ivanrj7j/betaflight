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

#include "platform.h"

#ifdef USE_GPS

#include "io/gps.h"
#include "io/serial.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "gps.h"

PG_REGISTER_WITH_RESET_TEMPLATE(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 4);

#ifndef DEFAULT_GPS_PROVIDER
#if defined(USE_VIRTUAL_GPS)
#define DEFAULT_GPS_PROVIDER GPS_VIRTUAL
#else
#define DEFAULT_GPS_PROVIDER GPS_UBLOX
#endif
#endif
#ifndef DEFAULT_GPS_AUTOCONFIG
#define DEFAULT_GPS_AUTOCONFIG GPS_AUTOCONFIG_ON
#endif
#ifndef DEFAULT_GPS_AUTOBAUD
#define DEFAULT_GPS_AUTOBAUD GPS_AUTOBAUD_OFF
#endif
#ifndef DEFAULT_GPS_BAUD
#define DEFAULT_GPS_BAUD BAUD_57600
#endif

PG_RESET_TEMPLATE(gpsConfig_t, gpsConfig,
    .provider = DEFAULT_GPS_PROVIDER,
    .sbasMode = SBAS_NONE,
    .autoConfig = DEFAULT_GPS_AUTOCONFIG,
    .autoBaud = DEFAULT_GPS_AUTOBAUD,
    .gps_ublox_acquire_model = UBLOX_MODEL_STATIONARY,
    .gps_ublox_flight_model = UBLOX_MODEL_AIRBORNE_4G,
    .gps_update_rate_hz = 10,
    .gps_ublox_use_galileo = false,
    .gps_set_home_point_once = false,
    .gps_use_3d_speed = false,
    .sbas_integrity = false,
    .gps_ublox_utc_standard = UBLOX_UTC_STANDARD_AUTO,
    .gps_ublox_enable_ana = false,
    .nmeaCustomCommands = "",
#ifdef GPS_UART
    .gps_uart = GPS_UART,
#else
    .gps_uart = SERIAL_PORT_NONE,
#endif
    .gps_baud = DEFAULT_GPS_BAUD,
);

#endif // USE_GPS
