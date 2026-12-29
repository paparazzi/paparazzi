/*
 * This file is part of Paparazzi.
 * Released under the GNU General Public License, version 2 or later.
 * See COPYING for details.
 */

#include "tap.h"
#include "modules/gps/gps_uavcan_time.h"

int main(void)
{
  plan(9);

  // 2026-12-28 00:00:00 UTC is Monday of GPS week 2451, tow 1 day (+18 s GPS - UTC)
  const uint64_t utc_usec = 1798416000ULL * 1000000ULL;
  const uint32_t tow_gps = 86400000 + 18000;
  uint16_t week = 0;
  uint32_t tow = 0;

  ok(gps_uavcan_week_tow(utc_usec + 18000000ULL, GPS_UAVCAN_TIME_STANDARD_GPS, 0, &week, &tow), "GPS time valid");
  ok(week == 2451 && tow == tow_gps, "GPS: week %u tow %u", week, tow);

  gps_uavcan_week_tow(utc_usec, GPS_UAVCAN_TIME_STANDARD_UTC, 27, &week, &tow);
  ok(week == 2451 && tow == tow_gps, "UTC, 27 leap seconds: week %u tow %u", week, tow);

  week = 0; tow = 0;
  gps_uavcan_week_tow(utc_usec, GPS_UAVCAN_TIME_STANDARD_UTC, 0, &week, &tow);
  ok(week == 2451 && tow == tow_gps, "UTC, unknown leap seconds: week %u tow %u", week, tow);

  gps_uavcan_week_tow(utc_usec + 37000000ULL, GPS_UAVCAN_TIME_STANDARD_TAI, 0, &week, &tow);
  ok(week == 2451 && tow == tow_gps, "TAI: week %u tow %u", week, tow);

  // GPS epoch and the end of a week
  gps_uavcan_week_tow(315964800ULL * 1000000ULL, GPS_UAVCAN_TIME_STANDARD_GPS, 0, &week, &tow);
  ok(week == 0 && tow == 0, "GPS epoch: week %u tow %u", week, tow);
  gps_uavcan_week_tow((315964800ULL + 604800ULL) * 1000000ULL - 1000ULL, GPS_UAVCAN_TIME_STANDARD_GPS, 0, &week, &tow);
  ok(week == 0 && tow == 604799999, "End of week 0: week %u tow %u", week, tow);

  week = 7; tow = 7;
  ok(!gps_uavcan_week_tow(utc_usec, GPS_UAVCAN_TIME_STANDARD_NONE, 0, &week, &tow) && week == 7 && tow == 7,
     "Unknown time standard leaves week and tow");
  ok(!gps_uavcan_week_tow(0, GPS_UAVCAN_TIME_STANDARD_GPS, 0, &week, &tow), "Time before the GPS epoch is rejected");

  return 0;
}
