/*
 * Copyright (C) 2008-2011 The Paparazzi Team
 *
 * This file is part of paparazzi.
 *
 * paparazzi is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * paparazzi is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with paparazzi; see the file COPYING.  If not, write to
 * the Free Software Foundation, 59 Temple Place - Suite 330,
 * Boston, MA 02111-1307, USA.
 */

/**
 * @file gps.c
 * @brief Device independent GPS code.
 * This provides some general GPS functions and handles the selection of the
 * currently active GPS (if multiple ones are used).
 *
 * Each GPS implementation sends a GPS message via ABI for each new measurement,
 * which can be received by any other part (either from all or only one specific GPS).
 *
 * To make it easy to switch to the currently best (or simply the preferred) GPS at runtime,
 * the #multi_gps_mode can be set to #GPS_MODE_PRIMARY, #GPS_MODE_SECONDARY or #GPS_MODE_AUTO.
 * This re-sends the GPS message of the "selected" GPS with #GPS_MULTI_ID as sender id.
 * In the (default) GPS_MODE_AUTO mode, the GPS with the best fix is selected.
 *
 * The global #gps struct is also updated from the "selected" GPS
 * and used to send the normal GPS telemetry messages.
 */

#include "modules/core/abi.h"
#include "modules/gps/gps.h"
#include "led.h"
#include "modules/core/settings.h"
#include "generated/settings.h"
#include "math/pprz_geodetic_wgs84.h"
#include "math/pprz_geodetic.h"

#ifndef PRIMARY_GPS
#error "PRIMARY_GPS not set!"
#else
PRINT_CONFIG_VAR(PRIMARY_GPS)
#endif

#ifdef SECONDARY_GPS
PRINT_CONFIG_VAR(SECONDARY_GPS)
#endif

#ifdef GPS_POWER_GPIO
#include "mcu_periph/gpio.h"

#ifndef GPS_POWER_GPIO_ON
#define GPS_POWER_GPIO_ON gpio_set
#endif
#endif

/* Maximum number of relative positions */
#ifndef GPS_RELPOS_MAX
#define GPS_RELPOS_MAX 3
#endif

#define MSEC_PER_WEEK (1000*60*60*24*7)
#define TIME_TO_SWITCH 5000 //ten s in ms

struct GpsState gps = {0};
static struct RelPosNED gps_relposned[GPS_RELPOS_MAX];

#ifdef SECONDARY_GPS
static uint8_t current_gps_id = GpsId(PRIMARY_GPS);
#endif

uint8_t multi_gps_mode;
int gps_disable_fix = 0;              ///< Disable fix

void gps_periodic_fix_counter(void) {
#if GPS_LOSS_TEST_TIMER
  if (gps_disable_fix > 0) {
    gps_disable_fix--;
  }
#else
  gps_disable_fix = 0; // reset disable fix counter
#endif
}

#if PREFLIGHT_CHECKS
/* Preflight checks */
#include "modules/checks/preflight_checks.h"
static struct preflight_check_t gps_pfc;

static void gps_preflight(struct preflight_result_t *result) {
  if(!gps_fix_valid()) {
    preflight_error(result, "No valid GPS fix");
  } else {
    preflight_success(result, "GPS fix ok");
  }
}
#endif // PREFLIGHT_CHECKS


#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"

static void send_svinfo_id(struct transport_tx *trans, struct link_device *dev,
                           uint8_t svid)
{
  if (svid < GPS_NB_CHANNELS) {
    pprz_msg_send_SVINFO(trans, dev, AC_ID, &svid,
                         &gps.svinfos[svid].svid, &gps.svinfos[svid].flags,
                         &gps.svinfos[svid].qi, &gps.svinfos[svid].cno,
                         &gps.svinfos[svid].elev, &gps.svinfos[svid].azim);
  }
}

/** send SVINFO message (regardless of state) */
static void send_svinfo(struct transport_tx *trans, struct link_device *dev)
{
  static uint8_t i = 0;
  if (i >= gps.nb_channels) { i = 0; }
  send_svinfo_id(trans, dev, i);
  i++;
}

/** send SVINFO message if updated.
 * send SVINFO for all satellites while no GPS fix,
 * after 3D fix, send avialable sats only when there is new information
 */
static inline void send_svinfo_available(struct transport_tx *trans, struct link_device *dev)
{
  static uint8_t i = 0;
  static uint8_t last_cnos[GPS_NB_CHANNELS];
  if (i >= gps.nb_channels) { i = 0; }
  // send SVINFO for all satellites while no GPS fix,
  // after 3D fix, send avialable sats if they were updated
  if (gps.fix < GPS_FIX_3D) {
    send_svinfo_id(trans, dev, i);
  } else if (gps.svinfos[i].cno != last_cnos[i]) {
    send_svinfo_id(trans, dev, i);
    last_cnos[i] = gps.svinfos[i].cno;
  }
  i++;
}

static void send_gps(struct transport_tx *trans, struct link_device *dev)
{
  uint8_t zero = (gps_disable_fix <= 0)? 0 : gps_disable_fix;
  int16_t climb = -gps.ned_vel.z;
  int16_t course = (DegOfRad(gps.course) / ((int32_t)1e6));
  struct UtmCoor_i utm = utm_int_from_gps(&gps, 0);
#if PPRZLINK_DEFAULT_VER == 2 && GPS_POS_BROADCAST
  // broadcast GPS message
  struct pprzlink_msg msg;
  msg.trans = trans;
  msg.dev = dev;
  msg.sender_id = AC_ID;
  msg.receiver_id = PPRZLINK_MSG_BROADCAST;
  msg.component_id = 0;
  pprzlink_msg_send_GPS(&msg,
#else
  pprz_msg_send_GPS(trans, dev, AC_ID,
#endif
                    &gps.fix,
                    &utm.east, &utm.north,
                    &course, &gps.hmsl, &gps.gspeed, &climb,
                    &gps.week, &gps.tow, &utm.zone, &zero);
  // send SVINFO for available satellites that have new data
  send_svinfo_available(trans, dev);
}

static void send_gps_relpos(struct transport_tx *trans, struct link_device *dev)
{
  static uint8_t idx = 0;
  if(gps_relposned[idx].tow == 0)
    return;

  pprz_msg_send_GPS_RELPOS(trans, dev, AC_ID,
                        &gps_relposned[idx].reference_id,
                        &gps_relposned[idx].tow,
                        &gps_relposned[idx].pos.x, &gps_relposned[idx].pos.y, &gps_relposned[idx].pos.z,
                        &gps_relposned[idx].distance,
                        &gps_relposned[idx].heading,
                        &gps_relposned[idx].pos_acc.x, &gps_relposned[idx].pos_acc.y, &gps_relposned[idx].pos_acc.z,
                        &gps_relposned[idx].distance_acc,
                        &gps_relposned[idx].heading_acc);

  // Send the next index that is set
  idx++;
  if(idx >= GPS_RELPOS_MAX || gps_relposned[idx].tow == 0)
    idx = 0;
}

static void send_gps_int(struct transport_tx *trans, struct link_device *dev)
{
  // ECEF from the LLA position and NED velocity when the receiver doesn't send it
  struct EcefCoor_i ecef_pos = ecef_int_from_gps(&gps);
  struct EcefCoor_i ecef_vel = ecef_vel_int_from_gps(&gps);
#if PPRZLINK_DEFAULT_VER == 2 && GPS_POS_BROADCAST
  // broadcast GPS message
  struct pprzlink_msg msg;
  msg.trans = trans;
  msg.dev = dev;
  msg.sender_id = AC_ID;
  msg.receiver_id = PPRZLINK_MSG_BROADCAST;
  msg.component_id = 0;
  pprzlink_msg_send_GPS_INT(&msg,
#else
  pprz_msg_send_GPS_INT(trans, dev, AC_ID,
#endif
                        &ecef_pos.x, &ecef_pos.y, &ecef_pos.z,
                        &gps.lla_pos.lat, &gps.lla_pos.lon, &gps.lla_pos.alt,
                        &gps.hmsl,
                        &ecef_vel.x, &ecef_vel.y, &ecef_vel.z,
                        &gps.pacc, &gps.sacc,
                        &gps.tow,
                        &gps.pdop,
                        &gps.num_sv,
                        &gps.fix,
                        &gps.comp_id);
  // send SVINFO for available satellites that have new data
  send_svinfo_available(trans, dev);
}

static void send_gps_lla(struct transport_tx *trans, struct link_device *dev)
{
  uint8_t err = 0;
  int16_t climb = -gps.ned_vel.z;
  int16_t course = (DegOfRad(gps.course) / ((int32_t)1e6));
#if PPRZLINK_DEFAULT_VER == 2 && GPS_POS_BROADCAST
  // broadcast GPS message
  struct pprzlink_msg msg;
  msg.trans = trans;
  msg.dev = dev;
  msg.sender_id = AC_ID;
  msg.receiver_id = PPRZLINK_MSG_BROADCAST;
  msg.component_id = 0;
  pprzlink_msg_send_GPS_LLA(&msg,
#else
  pprz_msg_send_GPS_LLA(trans, dev, AC_ID,
#endif
                        &gps.lla_pos.lat, &gps.lla_pos.lon, &gps.lla_pos.alt,
                        &gps.hmsl, &course, &gps.gspeed, &climb,
                        &gps.week, &gps.tow,
                        &gps.fix, &err);
}

static void send_gps_sol(struct transport_tx *trans, struct link_device *dev)
{
  pprz_msg_send_GPS_SOL(trans, dev, AC_ID, &gps.pacc, &gps.sacc, &gps.pdop, &gps.num_sv);
}
#endif


#ifdef SECONDARY_GPS
static uint8_t gps_multi_switch(struct GpsState *gps_s)
{
  static uint32_t time_since_last_gps_switch = 0;

  if (multi_gps_mode == GPS_MODE_PRIMARY) {
    return GpsId(PRIMARY_GPS);
  } else if (multi_gps_mode == GPS_MODE_SECONDARY) {
    return GpsId(SECONDARY_GPS);
  } else {
    if (gps_s->fix > gps.fix) {
      return gps_s->comp_id;
    } else if (gps.fix > gps_s->fix) {
      return gps.comp_id;
    } else {
      if (get_sys_time_msec() - time_since_last_gps_switch > TIME_TO_SWITCH) {
        if (gps_s->num_sv > gps.num_sv) {
          current_gps_id = gps_s->comp_id;
          time_since_last_gps_switch = get_sys_time_msec();
        } else if (gps.num_sv > gps_s->num_sv) {
          current_gps_id = gps.comp_id;
          time_since_last_gps_switch = get_sys_time_msec();
        }
      }
    }
  }
  return current_gps_id;
}
#endif /*SECONDARY_GPS*/


void gps_periodic_check(struct GpsState *gps_s)
{
  if (sys_time.nb_sec - gps_s->last_msg_time > GPS_TIMEOUT) {
    gps_s->fix = GPS_FIX_NONE;
  }

#ifdef SECONDARY_GPS
  current_gps_id = gps_multi_switch(gps_s);
  if (gps_s->comp_id == current_gps_id) {
    gps = *gps_s;
  }
#else
  gps = *gps_s;
#endif
}

bool gps_fix_valid(void)
{
  bool gps_3d_timeout_valid = false;
#ifdef GPS_FIX_TIMEOUT
  if (get_sys_time_float() - gps_time_since_last_3dfix() < GPS_FIX_TIMEOUT) {
    gps_3d_timeout_valid = true;
  }
#endif
  return (gps.fix >= GPS_FIX_3D || gps_3d_timeout_valid);
}


static abi_event gps_ev;
static void gps_cb(uint8_t sender_id,
                   uint32_t stamp,
                   struct GpsState *gps_s)
{
  /* ignore callback from own AbiSendMsgGPS */
  if (sender_id == GPS_MULTI_ID) {
    return;
  }

  uint8_t old_fix = gps_s->fix;
  uint32_t now_ts = get_sys_time_usec();
#ifdef SECONDARY_GPS
  current_gps_id = gps_multi_switch(gps_s);
  if (gps_s->comp_id == current_gps_id) {
    gps = *gps_s;
#if GPS_LOSS_TEST_TIMER
    if(gps_disable_fix > 0) {
      gps_s->fix = GPS_FIX_NONE;
    }
#endif
    AbiSendMsgGPS(GPS_MULTI_ID, now_ts, gps_s);
    gps_s->fix = old_fix;
  }
#else
  gps = *gps_s;
#if GPS_LOSS_TEST_TIMER
  if(gps_disable_fix > 0) {
    gps_s->fix = GPS_FIX_NONE;
  }
#endif
  AbiSendMsgGPS(GPS_MULTI_ID, now_ts, gps_s);
  gps_s->fix = old_fix;
#endif
  // Sync the system time of week with the selected GPS (only with a valid time from a fix)
  if (gps.comp_id == gps_s->comp_id && gps.fix >= GPS_FIX_3D && gps.tow != 0) {
    sys_time_sync_gps(gps.week, gps.tow, stamp);
  }
}

static abi_event gps_relpos_ev;
static void gps_relpos_cb(uint8_t sender_id __attribute__((unused)),
                   uint32_t stamp __attribute__((unused)),
                   struct RelPosNED *relpos)
{
  for(uint8_t i = 0; i < GPS_RELPOS_MAX; i++) {
    // Find our index or a free index
    if(gps_relposned[i].tow == 0 || gps_relposned[i].reference_id == relpos->reference_id)
    {
      // Copy and save result
      gps_relposned[i] = *relpos;
      break;
    }
  }
}


void gps_init(void)
{
  multi_gps_mode = MULTI_GPS_MODE;

  gps.valid_fields = 0;
  gps.fix = GPS_FIX_NONE;
  gps.week = 0;
  gps.tow = 0;
  gps.cacc = 0;
  gps.hacc = 0;
  gps.vacc = 0;

  gps.last_3dfix_ticks = 0;
  gps.last_3dfix_time = 0;
  gps.last_msg_ticks = 0;
  gps.last_msg_time = 0;
  gps_disable_fix = 0;

#ifdef GPS_POWER_GPIO
  gpio_setup_output(GPS_POWER_GPIO);
  GPS_POWER_GPIO_ON(GPS_POWER_GPIO);
#endif
#ifdef GPS_LED
  LED_OFF(GPS_LED);
#endif

  AbiBindMsgGPS(ABI_BROADCAST, &gps_ev, gps_cb);
  AbiBindMsgRELPOS(ABI_BROADCAST, &gps_relpos_ev, gps_relpos_cb);

#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_GPS, send_gps);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_GPS_INT, send_gps_int);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_GPS_LLA, send_gps_lla);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_GPS_SOL, send_gps_sol);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_SVINFO, send_svinfo);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_GPS_RELPOS, send_gps_relpos);
#endif

  /* Register preflight checks */
#if PREFLIGHT_CHECKS
  preflight_check_register(&gps_pfc, gps_preflight);
#endif
}

uint32_t gps_tow_from_sys_ticks(uint32_t sys_ticks)
{
  // signed difference handles both timestamps in the past/future and tick counter wrap
  int32_t dt_ticks = (int32_t)(sys_time.nb_tick - sys_ticks);
  int32_t dt_ms = (int32_t)((int64_t)dt_ticks * 1000 / (int64_t)sys_time.ticks_per_sec);
  return (get_sys_time_tow() + MSEC_PER_WEEK - dt_ms % MSEC_PER_WEEK) % MSEC_PER_WEEK;
}

/**
 * Default parser for GPS injected data
 */
void WEAK gps_inject_data(uint8_t packet_id __attribute__((unused)), uint8_t length __attribute__((unused)),
                          uint8_t *data __attribute__((unused)))
{

}

void gps_parse_GPS_INJECT(uint8_t *buf)
{
  // Check if the GPS is for this AC
  if (DL_GPS_INJECT_ac_id(buf) != AC_ID) { return; }

  // GPS parse data
  gps_inject_data(
      DL_GPS_INJECT_packet_id(buf),
      DL_GPS_INJECT_data_length(buf),
      DL_GPS_INJECT_data(buf)
      );
}

void gps_parse_RTCM_INJECT(uint8_t *buf)
{
  // GPS parse data
  gps_inject_data(DL_RTCM_INJECT_packet_id(buf),
      DL_RTCM_INJECT_data_length(buf),
      DL_RTCM_INJECT_data(buf));
}

/**
 * Get GPS lla (float)
 * Converted on the fly if not available
 * @param[in] gps_s pointer to the gps structure
 * @return lla position in float (rad), altitude ellipsoid (m)
 */
struct LlaCoor_f lla_float_from_gps(struct GpsState *gps_s) {
  struct LlaCoor_i lla_i = lla_int_from_gps(gps_s);
  struct LlaCoor_f lla_f;
  LLA_FLOAT_OF_BFP(lla_f, lla_i);
  return lla_f;
}

/**
 * Get GPS lla (integer)
 * Converted on the fly if not available
 * @param[in] gps_s pointer to the gps structure
 * @return lla position (lat,lon: deg*1e7; alt: mm over ellipsoid)
 */
struct LlaCoor_i lla_int_from_gps(struct GpsState *gps_s) {
  struct LlaCoor_i lla_i = { 0, 0, 0 };
  if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_LLA_BIT)) {
    return gps_s->lla_pos;
  } else if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_ECEF_BIT)) {
    lla_of_ecef_i(&lla_i, &gps_s->ecef_pos);
  }
  return lla_i;
}

/**
 * Get GPS ecef pos (float)
 * Converted on the fly if not available
 * @param[in] gps_s pointer to the gps structure
 * @return ecef position in float (m)
 */
struct EcefCoor_f ecef_float_from_gps(struct GpsState *gps_s) {
  struct EcefCoor_i ecef_i = ecef_int_from_gps(gps_s);
  struct EcefCoor_f ecef_f;
  ECEF_FLOAT_OF_BFP(ecef_f, ecef_i);
  return ecef_f;
}

/**
 * Get GPS ecef pos (integer)
 * Converted on the fly if not available
 * @param[in] gps_s pointer to the gps structure
 * @return ecef position in cm
 */
struct EcefCoor_i ecef_int_from_gps(struct GpsState *gps_s) {
  struct EcefCoor_i ecef_i = { 0, 0, 0 };
  if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_ECEF_BIT)) {
    return gps_s->ecef_pos;
  } else if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_LLA_BIT)) {
    ecef_of_lla_i(&ecef_i, &gps_s->lla_pos);
  }
  return ecef_i;
}

/**
 * Get GPS ecef velocity (float)
 * Converted on the fly if not available
 * @param[in] gps_s pointer to the gps structure
 * @return ecef velocity in float (m/s)
 */
struct EcefCoor_f ecef_vel_float_from_gps(struct GpsState *gps_s) {
  struct EcefCoor_i ecef_vel_i = ecef_vel_int_from_gps(gps_s);
  struct EcefCoor_f ecef_vel_f;
  ECEF_FLOAT_OF_BFP(ecef_vel_f, ecef_vel_i);
  return ecef_vel_f;
}

/**
 * Get GPS ecef velocity (integer)
 * Converted on the fly if not available
 * @param[in] gps_s pointer to the gps structure
 * @return ecef velocity in cm/s
 */
struct EcefCoor_i ecef_vel_int_from_gps(struct GpsState *gps_s) {
  struct EcefCoor_i ecef_vel_i = { 0, 0, 0 };
  if (bit_is_set(gps_s->valid_fields, GPS_VALID_VEL_ECEF_BIT)) {
    return gps_s->ecef_vel;
  } else if (bit_is_set(gps_s->valid_fields, GPS_VALID_VEL_NED_BIT) ||
             bit_is_set(gps_s->valid_fields, GPS_VALID_VEL_NED_H_BIT)) {
    struct LtpDef_i def;
    if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_LLA_BIT)) {
      ltp_def_from_lla_i(&def, &gps_s->lla_pos);
    } else { // assume ECEF
      ltp_def_from_ecef_i(&def, &gps_s->ecef_pos);
    }
    ecef_of_ned_vect_i(&ecef_vel_i, &def, &gps_s->ned_vel);
  }
  return ecef_vel_i;
}

/**
 * Get GPS ned velocity (float)
 * Converted on the fly if not available
 * @param[in] gps_s pointer to the gps structure
 * @return ned velocity in float (m/s)
 */
struct NedCoor_f ned_vel_float_from_gps(struct GpsState *gps_s) {
  struct NedCoor_i ned_vel_i = ned_vel_int_from_gps(gps_s);
  struct NedCoor_f ned_vel_f;
  VECT3_FLOAT_OF_CM(ned_vel_f, ned_vel_i);
  return ned_vel_f;
}

/**
 * Get GPS ned velocity (integer)
 * Converted on the fly if not available
 * @param[in] gps_s pointer to the gps structure
 * @return ned velocity in cm/s
 */
struct NedCoor_i ned_vel_int_from_gps(struct GpsState *gps_s) {
  struct NedCoor_i ned_vel_i = { 0, 0, 0 };
  if (bit_is_set(gps_s->valid_fields, GPS_VALID_VEL_NED_BIT) ||
      bit_is_set(gps_s->valid_fields, GPS_VALID_VEL_NED_H_BIT)) {
    return gps_s->ned_vel;
  } else if (bit_is_set(gps_s->valid_fields, GPS_VALID_VEL_ECEF_BIT)) {
    struct LtpDef_i def;
    if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_LLA_BIT)) {
      ltp_def_from_lla_i(&def, &gps_s->lla_pos);
    } else { // assume ECEF
      ltp_def_from_ecef_i(&def, &gps_s->ecef_pos);
    }
    ned_of_ecef_vect_i(&ned_vel_i, &def, &gps_s->ecef_vel);
  }
  return ned_vel_i;
}

/**
 * Convenience functions to get utm position from GPS state
 */
#include "state.h"
struct UtmCoor_f utm_float_from_gps(struct GpsState *gps_s, uint8_t zone)
{
  struct UtmCoor_f utm = {.east = 0., .north = 0., .alt = 0., .zone = zone};

  if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_UTM_BIT)) {
    /* A real UTM position is available, use the correct zone */
    UTM_FLOAT_OF_BFP(utm, gps_s->utm_pos);
  } else if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_LLA_BIT)) {
    /* Recompute UTM coordinates in this zone */
    struct UtmCoor_i utm_i;
    utm_i.zone = zone;
    utm_of_lla_i(&utm_i, &gps_s->lla_pos);
    UTM_FLOAT_OF_BFP(utm, utm_i);

    /* set utm.alt in hmsl (ellipsoid height minus geoid separation without HMSL) */
    if (bit_is_set(gps_s->valid_fields, GPS_VALID_HMSL_BIT)) {
      utm.alt = gps_s->hmsl / 1000.;
    } else {
      utm.alt = (gps_s->lla_pos.alt - wgs84_ellipsoid_to_geoid_i(gps_s->lla_pos.lat, gps_s->lla_pos.lon)) / 1000.;
    }
  }

  return utm;
}

struct UtmCoor_i utm_int_from_gps(struct GpsState *gps_s, uint8_t zone)
{
  struct UtmCoor_i utm = {.east = 0, .north = 0, .alt = 0, .zone = zone};

  if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_UTM_BIT)) {
    // A real UTM position is available, use the correct zone
    UTM_COPY(utm, gps_s->utm_pos);
  } else if (bit_is_set(gps_s->valid_fields, GPS_VALID_POS_LLA_BIT)) {
    /* Recompute UTM coordinates in zone */
    utm_of_lla_i(&utm, &gps_s->lla_pos);

    /* set utm.alt in hmsl (ellipsoid height minus geoid separation without HMSL) */
    if (bit_is_set(gps_s->valid_fields, GPS_VALID_HMSL_BIT)) {
      utm.alt = gps_s->hmsl;
    } else {
      utm.alt = gps_s->lla_pos.alt - wgs84_ellipsoid_to_geoid_i(gps_s->lla_pos.lat, gps_s->lla_pos.lon);
    }
  }

  return utm;
}

/**
 * GPS week number roll-over workaround application note
 */

// known day_of_year for each month:
// Major index 0 is for non-leap years, and 1 is for leap years
// Minor index is for month number 1 .. 12, 0 at index 0 is number of days before January
static const uint16_t month_days[2][13] = {
  { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334, 365 },
  { 0, 31, 60, 91, 121, 152, 182, 213, 244, 274, 305, 335, 366 }
};

// Count the days since start of 1980, 6th of January
// Counts year * 356 days + leap days + month lengths + days in month
// The leap days counting needs the "+ 1" because GPS year 0 (i.e. 1980) was a leap year
uint16_t gps_day_number(uint16_t year, uint8_t month, uint8_t day)
{
  uint16_t gps_years = year - 1980;
  uint16_t leap_year = (gps_years % 4 == 0) ? 1 : 0;
  uint16_t day_of_year = month_days[leap_year][month - 1] + day;
  if (gps_years == 0)
    return day_of_year;
  return gps_years * 365 + ((gps_years - 1) / 4) + 1 + day_of_year - 6;
}

uint16_t gps_week_number(uint16_t year, uint8_t month, uint8_t day)
{
  return gps_day_number(year, month, day) / 7;
}

