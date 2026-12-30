/*
 * This file is part of paparazzi.
 * Released under the GNU General Public License, version 2 or later.
 * See COPYING for details.
 */

/**
 * @file modules/gps/gps_uavcan_time.h
 * GPS week and time of week from a DroneCAN Fix2 timestamp.
 */

#ifndef GPS_UAVCAN_TIME_H
#define GPS_UAVCAN_TIME_H

#include <stdbool.h>
#include <stdint.h>

#define GPS_UAVCAN_TIME_STANDARD_NONE 0
#define GPS_UAVCAN_TIME_STANDARD_TAI  1
#define GPS_UAVCAN_TIME_STANDARD_UTC  2
#define GPS_UAVCAN_TIME_STANDARD_GPS  3

#define GPS_UAVCAN_MSEC_IN_WEEK (7ULL * 24 * 3600 * 1000)
#define GPS_UAVCAN_UNIX_TO_GPS_EPOCH_MS 315964800000ULL  ///< Unix time of the GPS epoch 1980-01-06 00:00:00 UTC
#define GPS_UAVCAN_DEFAULT_LEAP_SECONDS 27  ///< UTC leap seconds since 1972 (GPS - UTC = 18 s) since 2017

/**
 * Convert a Fix2 timestamp to GPS week and time of week.
 * The time standards follow uavcan.equipment.gnss.Fix2: GPS = TAI - 19 and GPS = UTC + num_leap_seconds - 9.
 * @param usec Fix2 gnss_timestamp in microseconds since 1970-01-01
 * @param standard Fix2 gnss_time_standard
 * @param num_leap_seconds Fix2 num_leap_seconds (0 is unknown)
 * @param[out] week GPS week
 * @param[out] tow GPS time of week in ms
 * @return false if the time is unknown
 */
static inline bool gps_uavcan_week_tow(uint64_t usec, uint8_t standard, uint8_t num_leap_seconds,
                                       uint16_t *week, uint32_t *tow)
{
  int64_t gps_ms = (int64_t)(usec / 1000) - (int64_t)GPS_UAVCAN_UNIX_TO_GPS_EPOCH_MS;
  switch (standard) {
    case GPS_UAVCAN_TIME_STANDARD_TAI:
      gps_ms -= 19000;
      break;
    case GPS_UAVCAN_TIME_STANDARD_UTC:
      if (num_leap_seconds == 0) {
        num_leap_seconds = GPS_UAVCAN_DEFAULT_LEAP_SECONDS;
      }
      gps_ms += ((int64_t)num_leap_seconds - 9) * 1000;
      break;
    case GPS_UAVCAN_TIME_STANDARD_GPS:
      break;
    default:
      return false;
  }
  if (gps_ms < 0) {
    return false;
  }
  *week = (uint16_t)(gps_ms / GPS_UAVCAN_MSEC_IN_WEEK);
  *tow = (uint32_t)(gps_ms % GPS_UAVCAN_MSEC_IN_WEEK);
  return true;
}

#endif /* GPS_UAVCAN_TIME_H */
