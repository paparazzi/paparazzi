/*
 * Copyright (C) 2013 Gautier Hattenberger
 *               2014 Felix Ruess <felix.ruess@gmail.com>
 *
 * This file is part of paparazzi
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
 * along with paparazzi; see the file COPYING.  If not, see
 * <http://www.gnu.org/licenses/>.
 */

/**
 * @file modules/air_data/air_data.c
 * Air Data interface
 *  - pressures
 *  - airspeed
 *  - angle of attack and sideslip
 *  - wind (selected from the estimators and WIND_INFO from the ground)
 */

#include "modules/air_data/air_data.h"
#include "modules/core/abi.h"
#include "math/pprz_isa.h"
#include "state.h"
#include "autopilot.h"
#include "mcu_periph/sys_time.h"
#include "generated/airframe.h"
#include "generated/modules.h"
#include "pprzlink/dl_protocol.h"
#include "modules/datalink/downlink.h"
#include <string.h>
#include <stdio.h>

/** Calibration of the sensors in the airframe, in a section with prefix AIR_DATA_, for example
 * <define name="DIFF_CALIB" type="array">
 *   <field type="struct">
 *     <field name="abi_id" value="MS45XX_SENDER_ID"/>
 *     <field name="offset" value="12.3"/>
 *     <field name="filter_freq" value="2"/>
 *   </field>
 * </define>
 * The order sets the priority of the automatic selection. A barometer with calibrated.offset true keeps the offset
 * of the airframe at boot, otherwise it is lined up; a differential pressure always uses the offset of the airframe.
 * A sensor is low-pass filtered with a cut-off of filter_freq (Hz), without filter_freq it isn't filtered.
 */
#ifndef AIR_DATA_BARO_CALIB
#define AIR_DATA_BARO_CALIB {}
#endif
#ifndef AIR_DATA_DIFF_CALIB
#define AIR_DATA_DIFF_CALIB {}
#endif
#ifndef AIR_DATA_AIRSPEED_CALIB
#define AIR_DATA_AIRSPEED_CALIB {}
#endif
#ifndef AIR_DATA_TEMP_CALIB
#define AIR_DATA_TEMP_CALIB {}
#endif

/** Sensors to use (ABI id), ABI_BROADCAST for the first healthy one */
#ifndef AIR_DATA_BARO_ID
#define AIR_DATA_BARO_ID ABI_BROADCAST
#endif
#ifndef AIR_DATA_AIRSPEED_ID
#define AIR_DATA_AIRSPEED_ID ABI_BROADCAST
#endif
#ifndef AIR_DATA_TEMP_ID
#define AIR_DATA_TEMP_ID ABI_BROADCAST
#endif
#ifndef AIR_DATA_WIND_ID
#define AIR_DATA_WIND_ID ABI_BROADCAST
#endif

/** Sensors in the BARO_RAW and AIRSPEED_RAW telemetry (ABI id), ABI_BROADCAST for all in turn, ABI_DISABLE for none */
#ifndef AIR_DATA_BARO_SEND_ID
#define AIR_DATA_BARO_SEND_ID ABI_BROADCAST
#endif
#ifndef AIR_DATA_AIRSPEED_SEND_ID
#define AIR_DATA_AIRSPEED_SEND_ID ABI_BROADCAST
#endif
#ifndef AIR_DATA_WIND_SEND_ID
#define AIR_DATA_WIND_SEND_ID ABI_BROADCAST
#endif

/** Also send every calibrated sensor with its own ABI id, besides the one in use with AIR_DATA_SENDER_ID */
#ifndef AIR_DATA_SEND_ALL_SENSORS
#define AIR_DATA_SEND_ALL_SENSORS FALSE
#endif

/** A sensor is unhealthy without a valid value for AIR_DATA_TIMEOUT_FACTOR times its interval,
 * and at least AIR_DATA_TIMEOUT (s), so the slow sensors (1-2 Hz) stay healthy
 */
#ifndef AIR_DATA_TIMEOUT
#define AIR_DATA_TIMEOUT 0.5f
#endif
#ifndef AIR_DATA_TIMEOUT_FACTOR
#define AIR_DATA_TIMEOUT_FACTOR 5.f
#endif

/** Number of values to line up a barometer that starts after the calibration */
#ifndef AIR_DATA_ALIGN_NB
#define AIR_DATA_ALIGN_NB 20
#endif

/** Maximum differential pressure (Pa), about 130 m/s */
#ifndef AIR_DATA_DIFF_MAX
#define AIR_DATA_DIFF_MAX 10000.f
#endif

/** Calibration time (s) */
#ifndef AIR_DATA_CALIB_TIME
#define AIR_DATA_CALIB_TIME 2.f
#endif

/** Calibrate at boot after AIR_DATA_CALIB_BOOT_DELAY (s): line up the barometers without an offset in the airframe.
 * The differential pressures are not zeroed at boot (it could be a reboot in flight, or wind):
 * the ones in DIFF_CALIB use the offset of the airframe (0 by default) and are checked at rest,
 * the others are not zeroed until the ZeroAirspeed setting.
 */
#ifndef AIR_DATA_CALIB_AT_BOOT
#define AIR_DATA_CALIB_AT_BOOT TRUE
#endif
#ifndef AIR_DATA_CALIB_BOOT_DELAY
#define AIR_DATA_CALIB_BOOT_DELAY 3.f
#endif

/** Maximum differential pressure at rest (Pa), above it a warning is sent at boot and in the preflight checks.
 * 20 Pa is about 5.7 m/s.
 */
#ifndef AIR_DATA_DIFF_REST_MAX
#define AIR_DATA_DIFF_REST_MAX 20.f
#endif

/** Allow the calibration while the motors are armed */
#ifndef AIR_DATA_CALIB_ARMED
#define AIR_DATA_CALIB_ARMED FALSE
#endif

/** Airspeed estimates (not sensors): only used when no sensor is healthy, and not sent as AIRSPEED */
#define AIR_DATA_IS_ESTIMATE(_id) ((_id) == AIRSPEED_WE_QUAD_ID || (_id) == WIND_INFO_SENDER_ID || \
                                   (_id) == AIRSPEED_WIND_PITOT_ID)

/** Wind from the pitot and the GPS (see air_data_wind_pitot_periodic) */
#ifndef AIR_DATA_WIND_PITOT
#define AIR_DATA_WIND_PITOT FALSE
#endif
#ifndef AIR_DATA_WIND_PITOT_MIN_AIRSPEED
#define AIR_DATA_WIND_PITOT_MIN_AIRSPEED 8.f
#endif
#ifndef AIR_DATA_WIND_PITOT_MAX_TILT
#define AIR_DATA_WIND_PITOT_MAX_TILT 15.f
#endif
#ifndef AIR_DATA_WIND_PITOT_TAU
#define AIR_DATA_WIND_PITOT_TAU 15.f
#endif
#ifndef AIR_DATA_WIND_PITOT_RATIO
#define AIR_DATA_WIND_PITOT_RATIO 0.6f
#endif

/** Set the airspeed in the state interface */
#ifndef USE_AIRSPEED_AIR_DATA
#define USE_AIRSPEED_AIR_DATA TRUE
#endif

/** global AirData state
 * Statically initialized, the persistent settings are loaded before air_data_init()
 */
struct AirData air_data = {
  .baros = AIR_DATA_BARO_CALIB,
  .diffs = AIR_DATA_DIFF_CALIB,
  .airspeeds = AIR_DATA_AIRSPEED_CALIB,
  .temps = AIR_DATA_TEMP_CALIB,
  .baro_id = AIR_DATA_BARO_ID,
  .airspeed_id = AIR_DATA_AIRSPEED_ID,
  .temp_id = AIR_DATA_TEMP_ID,
  .wind_id = AIR_DATA_WIND_ID,
  .baro_send_id = AIR_DATA_BARO_SEND_ID,
  .airspeed_send_id = AIR_DATA_AIRSPEED_SEND_ID,
  .wind_send_id = AIR_DATA_WIND_SEND_ID,
  .calib_armed = AIR_DATA_CALIB_ARMED,
};

static abi_event baro_raw_ev, diff_raw_ev, airspeed_raw_ev, temp_raw_ev, wind_raw_ev, incidence_ev;

/** counter to check baro health */
static uint8_t baro_health_counter;

/** Calibration state */
static bool calib_running = false;  ///< Collecting the raw values
static bool calib_boot = false;     ///< Calibration at boot: keep the barometer offsets from the airframe
static bool calib_baro = false;     ///< Line up the barometers
static bool calib_diff = false;     ///< Zero the differential pressures (otherwise only check them at rest)
static float calib_start = 0.f;     ///< Start time of the calibration (s)

/*
 * Sensors
 */

/** Defaults of the values not set in the airframe calibration */
static void air_data_sensor_defaults(struct air_data_sensor_t *s)
{
  if (s->scale == 0.f) {
    s->scale = 1.f;
  }
}

/** (Re)initialize the low-pass filter with the measured interval, from its last output if running */
static void air_data_filter_init(struct air_data_sensor_t *s, float value)
{
  // the bilinear transform needs a cut-off below the Nyquist frequency
  float freq = Min(s->filter_freq, 0.4f / s->dt);
  float init = (s->filter_dt > 0.f) ? get_butterworth_2_low_pass(&s->filter) : value;
  init_butterworth_2_low_pass(&s->filter, 1.f / (2.f * M_PI * freq), s->dt, init);
  s->filter_dt = s->dt;
}

/** Low-pass filter of a raw value, the filter follows the rate of the sensor */
static float air_data_sensor_filter(struct air_data_sensor_t *s, float raw)
{
  if (s->filter_freq <= 0.f || s->dt <= 0.f) {
    s->filter_dt = 0.f;
    return raw;
  }
  if (s->filter_dt <= 0.f || fabsf(s->dt - s->filter_dt) > 0.2f * s->filter_dt) {
    air_data_filter_init(s, raw);
  }
  return update_butterworth_2_low_pass(&s->filter, raw);
}

struct air_data_sensor_t *air_data_get_sensor(struct air_data_sensor_t *sensors, uint8_t abi_id, bool create)
{
  if (abi_id == ABI_DISABLE || abi_id == ABI_BROADCAST) {
    return NULL;
  }
  // First the sensor itself (for example from the airframe calibration), then a free slot
  for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
    if (sensors[i].abi_id == abi_id) {
      return &sensors[i];
    }
  }
  if (create) {
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
      if (sensors[i].abi_id == ABI_DISABLE) {
        sensors[i].abi_id = abi_id;
        air_data_sensor_defaults(&sensors[i]);
        return &sensors[i];
      }
    }
  }
  return NULL;
}

/** Store a new raw value of a sensor */
static void air_data_sensor_update(struct air_data_sensor_t *s, uint32_t stamp, float raw, float now)
{
  if (s->time > 0.f) {
    float dt = now - s->time;
    s->dt = (s->dt > 0.f) ? 0.9f * s->dt + 0.1f * dt : dt;
  }
  s->raw = raw;
  s->value = (air_data_sensor_filter(s, raw) - s->offset) * s->scale;
  s->stamp = stamp;
  s->time = now;
  if (calib_running) {
    s->calib_sum += raw;
    s->calib_cnt++;
  }
}

/** Is a sensor or wind source sending valid values */
static bool air_data_healthy(uint8_t abi_id, float time, float dt, float now)
{
  return abi_id != ABI_DISABLE && time > 0.f &&
         (now - time) < Max(AIR_DATA_TIMEOUT, AIR_DATA_TIMEOUT_FACTOR * dt);
}

static bool air_data_sensor_healthy(struct air_data_sensor_t *s, float now)
{
  return !s->rejected && air_data_healthy(s->abi_id, s->time, s->dt, now);
}

/** Select a sensor: the one of the setting (id) if healthy, otherwise the healthy one with the lowest rank,
 * the first one in the order of the airframe calibration if equal (a rank of UINT8_MAX is never selected)
 */
static struct air_data_sensor_t *air_data_select(struct air_data_sensor_t *sensors[], uint8_t nb, uint8_t id,
    uint8_t (*rank)(struct air_data_sensor_t *s), float now)
{
  struct air_data_sensor_t *best = NULL;
  uint8_t best_rank = UINT8_MAX;
  for (uint8_t k = 0; k < nb; k++) {
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
      struct air_data_sensor_t *s = &sensors[k][i];
      if (!air_data_sensor_healthy(s, now)) {
        continue;
      }
      if (s->abi_id == id) {
        return s;
      }
      uint8_t r = rank(s);
      if (r < best_rank) {
        best = s;
        best_rank = r;
      }
    }
  }
  return best;
}

/** Barometers: first the calibrated ones (a barometer that starts late is lined up before it is used) */
static uint8_t air_data_rank_baro(struct air_data_sensor_t *s)
{
  return s->calibrated.offset ? 0 : 1;
}

/** Airspeed: first the differential pressures, then the airspeed sensors, then the pitot wind estimate (GPS minus
 * the wind of the pitot on board), then the other estimates (wind_estimation_quadrotor, WIND_INFO from the ground)
 */
static uint8_t air_data_rank_airspeed(struct air_data_sensor_t *s)
{
  if (s->abi_id == AIRSPEED_WIND_PITOT_ID) {
    return 1;
  }
  return AIR_DATA_IS_ESTIMATE(s->abi_id) ? 2 : 0;
}

/** Temperature: first an air temperature probe, then a differential pressure sensor, then a barometer,
 * then the ground temperature (WIND_INFO)
 */
static uint8_t air_data_rank_temp(struct air_data_sensor_t *s)
{
  switch (s->type) {
    case TEMPERATURE_TYPE_AIR: return 0;
    case TEMPERATURE_TYPE_DIFF: return 1;
    case TEMPERATURE_TYPE_BARO: return 2;
    case TEMPERATURE_TYPE_GROUND: return 3;
    default: return UINT8_MAX;
  }
}

static struct air_data_sensor_t *air_data_select_baro(float now)
{
  struct air_data_sensor_t *sensors[] = {air_data.baros};
  return air_data_select(sensors, 1, air_data.baro_id, air_data_rank_baro, now);
}

static struct air_data_sensor_t *air_data_select_airspeed(float now)
{
  struct air_data_sensor_t *sensors[] = {air_data.diffs, air_data.airspeeds};
  return air_data_select(sensors, 2, air_data.airspeed_id, air_data_rank_airspeed, now);
}

static struct air_data_sensor_t *air_data_select_temp(float now)
{
  struct air_data_sensor_t *sensors[] = {air_data.temps};
  return air_data_select(sensors, 1, air_data.temp_id, air_data_rank_temp, now);
}

/*
 * Wind sources
 */

static struct air_data_wind_t *air_data_get_wind(uint8_t abi_id, bool create)
{
  if (abi_id == ABI_DISABLE || abi_id == ABI_BROADCAST) {
    return NULL;
  }
  for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
    if (air_data.winds[i].abi_id == abi_id) {
      return &air_data.winds[i];
    }
  }
  if (create) {
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
      if (air_data.winds[i].abi_id == ABI_DISABLE) {
        air_data.winds[i].abi_id = abi_id;
        return &air_data.winds[i];
      }
    }
  }
  return NULL;
}

/** Wind: first the estimators on board, then WIND_INFO from the ground */
static uint8_t air_data_rank_wind(struct air_data_wind_t *w)
{
  return (w->abi_id == WIND_INFO_SENDER_ID) ? 1 : 0;
}

/** Select the wind source: the one of the setting if healthy, otherwise the healthy one with the lowest rank */
static struct air_data_wind_t *air_data_select_wind(float now)
{
  struct air_data_wind_t *best = NULL;
  uint8_t best_rank = UINT8_MAX;
  for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
    struct air_data_wind_t *w = &air_data.winds[i];
    if (!air_data_healthy(w->abi_id, w->time, w->dt, now)) {
      continue;
    }
    if (w->abi_id == air_data.wind_id) {
      return w;
    }
    uint8_t r = air_data_rank_wind(w);
    if (r < best_rank) {
      best = w;
      best_rank = r;
    }
  }
  return best;
}

/** Update the wind in use, in the state when known (the state keeps the last wind when none is healthy) */
static void air_data_update_wind(float now)
{
  struct air_data_wind_t *sel = air_data_select_wind(now);
  air_data.wind_used = (sel != NULL) ? sel->abi_id : ABI_DISABLE;
  if (sel == NULL) {
    air_data.wind.x = air_data.wind.y = air_data.wind.z = NAN;
    return;
  }
  air_data.wind = sel->wind;
}


/*
 * Outputs of the sensors in use
 */

static void air_data_set_pressure(uint32_t stamp, float pressure)
{
  air_data.pressure = pressure;

  // calculate QNH from pressure and absolute altitude if that is available
  if (air_data.calc_qnh_once && stateIsGlobalCoordinateValid()) {
    /// FIXME: use height above MSL (geoid) and not WGS84 ellipsoid here
    // in the meantime use geoid separation at local reference frame origin
    float geoid_separation = 0;
    if (state.ned_initialized_f) {
      geoid_separation = stateGetLlaOrigin_f().alt - stateGetHmslOrigin_f();
    }
    float h = stateGetPositionLla_f()->alt - geoid_separation;
    air_data.qnh = pprz_isa_ref_pressure_of_height_full(air_data.pressure, h) / 100.f;
    air_data.calc_qnh_once = false;
  }

  if (air_data.qnh > 0) {
    air_data.amsl_baro = pprz_isa_height_of_pressure_full(air_data.pressure,
                         air_data.qnh * 100.f);
    air_data.amsl_baro_valid = true;
  }

  /* reset baro health counter */
  baro_health_counter = 10;

  AbiSendMsgBARO_ABS(AIR_DATA_SENDER_ID, stamp, pressure);
}

static void air_data_set_airspeed(float eas, bool send_abi)
{
  air_data.airspeed = eas;
  air_data.tas = tas_from_eas(air_data.airspeed);
#if USE_AIRSPEED_AIR_DATA
  stateSetAirspeed_f(MODULE_AIR_DATA_ID, air_data.airspeed);
#endif
  if (send_abi) {
    AbiSendMsgAIRSPEED(AIR_DATA_SENDER_ID, air_data.airspeed);
  }
}

#if AIR_DATA_WIND_PITOT
#define WIND_PITOT_MAX_SIDESLIP 20.f                          ///< Sampled below this sideslip (deg)
#define WIND_PITOT_TIMEOUT (2.f * AIR_DATA_WIND_PITOT_TAU)    ///< Forgotten after this time without samples (s)
#define WIND_PITOT_RATIO_OK (AIR_DATA_WIND_PITOT_RATIO + 0.2f) ///< A rejected pitot is used again above this ratio

static struct FloatVect2 wind_pitot;                  ///< Wind estimate north/east (m/s)
static float wind_pitot_time = 0.f;                   ///< Time it sampled (s, up to AIR_DATA_WIND_PITOT_TAU): known at TAU
static float wind_pitot_last = 0.f;                   ///< Time of the last sample (s)
static float wind_pitot_eas = -INFINITY;              ///< Airspeed (EAS, m/s) a pitot should read, -INFINITY if no check

/** Airspeed (EAS) of a differential pressure or an airspeed sensor */
static float air_data_sensor_eas(struct air_data_sensor_t *s)
{
  bool is_diff = (s >= air_data.diffs && s < air_data.diffs + AIR_DATA_MAX_SENSORS);
  return is_diff ? eas_from_dynamic_pressure(s->value) : s->value;
}

/** Reject a pitot far below the GPS minus wind airspeed, at each value so a wrong one is never used.
 * A rejected pitot is used again above WIND_PITOT_RATIO_OK times that airspeed (hysteresis).
 * Without a check (below AIR_DATA_WIND_PITOT_MIN_AIRSPEED) a rejected pitot stays rejected in flight,
 * so it is not used again when slow, and released on the ground.
 * Only the sensors that send (not the empty slots or a silent sensor), not the estimates. */
static void air_data_wind_pitot_check(struct air_data_sensor_t *s, float now)
{
  if (!air_data_healthy(s->abi_id, s->time, s->dt, now) || AIR_DATA_IS_ESTIMATE(s->abi_id)) {
    s->rejected = false;
  } else if (isfinite(wind_pitot_eas)) {
    const float ratio = s->rejected ? WIND_PITOT_RATIO_OK : AIR_DATA_WIND_PITOT_RATIO;
    s->rejected = air_data_sensor_eas(s) < ratio * wind_pitot_eas;
  } else if (!autopilot_in_flight()) {
    s->rejected = false;
  }
}
#endif

/*
 * ABI callbacks of the drivers
 */

static void baro_raw_cb(uint8_t sender_id, uint32_t stamp, float pressure)
{
  // bad pressure (Pa), don't use
  if (!isfinite(pressure) || pressure < 1000.f || pressure > 120000.f) {
    return;
  }
  struct air_data_sensor_t *s = air_data_get_sensor(air_data.baros, sender_id, true);
  if (s == NULL) {
    return;
  }
  float now = get_sys_time_float();
  air_data_sensor_update(s, stamp, pressure, now);
#if AIR_DATA_SEND_ALL_SENSORS
  AbiSendMsgBARO_ABS(sender_id, stamp, s->value);
#endif

  struct air_data_sensor_t *sel = air_data_select_baro(now);
  air_data.baro_used = (sel != NULL) ? sel->abi_id : ABI_DISABLE;
  if (sel == s) {
    air_data_set_pressure(stamp, s->value);
  } else if (!calib_running && !s->calibrated.offset && sel != NULL && sel->calibrated.offset) {
    // a barometer that starts after the calibration: line it up with the one in use
    s->calib_sum += pressure - air_data.pressure / s->scale;
    s->calib_cnt++;
    if (s->calib_cnt >= AIR_DATA_ALIGN_NB) {
      s->offset = s->calib_sum / s->calib_cnt;
      s->calibrated.offset = true;
    }
  }
}

static void diff_raw_cb(uint8_t sender_id, uint32_t stamp, float pressure)
{
  if (!isfinite(pressure) || fabsf(pressure) > AIR_DATA_DIFF_MAX) {
    return;
  }
  struct air_data_sensor_t *s = air_data_get_sensor(air_data.diffs, sender_id, true);
  if (s == NULL) {
    return;
  }
  float now = get_sys_time_float();
  air_data_sensor_update(s, stamp, pressure, now);
#if AIR_DATA_WIND_PITOT
  air_data_wind_pitot_check(s, now);
#endif
#if AIR_DATA_SEND_ALL_SENSORS
  AbiSendMsgBARO_DIFF(sender_id, s->value);
  AbiSendMsgAIRSPEED(sender_id, eas_from_dynamic_pressure(s->value));
#endif

  struct air_data_sensor_t *sel = air_data_select_airspeed(now);
  air_data.airspeed_used = (sel != NULL) ? sel->abi_id : ABI_DISABLE;
  if (sel == s) {
    air_data.airspeed_filter = s->filter_freq;
    air_data.differential = s->value;
    AbiSendMsgBARO_DIFF(AIR_DATA_SENDER_ID, s->value);
    air_data_set_airspeed(eas_from_dynamic_pressure(s->value), true);
  }
}

static void airspeed_raw_cb(uint8_t sender_id, uint32_t stamp, float eas)
{
  if (!isfinite(eas)) {
    return;
  }
  struct air_data_sensor_t *s = air_data_get_sensor(air_data.airspeeds, sender_id, true);
  if (s == NULL) {
    return;
  }
  float now = get_sys_time_float();
  air_data_sensor_update(s, stamp, eas, now);
#if AIR_DATA_WIND_PITOT
  air_data_wind_pitot_check(s, now);
#endif
#if AIR_DATA_SEND_ALL_SENSORS
  if (!AIR_DATA_IS_ESTIMATE(sender_id)) {
    AbiSendMsgAIRSPEED(sender_id, s->value);
  }
#endif

  struct air_data_sensor_t *sel = air_data_select_airspeed(now);
  air_data.airspeed_used = (sel != NULL) ? sel->abi_id : ABI_DISABLE;
  if (sel == s) {
    air_data.airspeed_filter = s->filter_freq;
    // an estimate isn't sent, the estimators (e.g. ins_ekf2) would fuse it
    air_data_set_airspeed(s->value, !AIR_DATA_IS_ESTIMATE(sender_id));
  }
}

static void temp_raw_cb(uint8_t sender_id, uint32_t stamp, float temp, uint8_t type)
{
  if (!isfinite(temp) || temp < -100.f || temp > 150.f) {
    return;
  }
  // only air temperatures: not the IMU and other ones (their ids also overlap with the baro ids)
  if (type == TEMPERATURE_TYPE_IMU || type == TEMPERATURE_TYPE_OTHER) {
    return;
  }
  struct air_data_sensor_t *s = air_data_get_sensor(air_data.temps, sender_id, true);
  if (s == NULL) {
    return;
  }
  s->type = type;
  float now = get_sys_time_float();
  air_data_sensor_update(s, stamp, temp, now);

  struct air_data_sensor_t *sel = air_data_select_temp(now);
  air_data.temp_used = (sel != NULL) ? sel->abi_id : ABI_DISABLE;
  if (sel == s) {
    air_data.temperature = s->value;
    AbiSendMsgTEMPERATURE(AIR_DATA_SENDER_ID, air_data.temperature);
  }
}

static void wind_raw_cb(uint8_t sender_id, uint32_t stamp __attribute__((unused)), struct FloatVect3 *wind)
{
  if (!isfinite(wind->x) || !isfinite(wind->y)) {
    return;
  }
  struct air_data_wind_t *w = air_data_get_wind(sender_id, true);
  if (w == NULL) {
    return;
  }
  float now = get_sys_time_float();
  if (w->time > 0.f) {
    float dt = now - w->time;
    w->dt = (w->dt > 0.f) ? 0.9f * w->dt + 0.1f * dt : dt;
  }
  w->wind = *wind;
  w->time = now;

  air_data_update_wind(now);
  if (air_data.wind_used == sender_id) {
    struct FloatVect2 h = { w->wind.x, w->wind.y };
    stateSetHorizontalWindspeed_f(MODULE_AIR_DATA_ID, &h);
    if (isfinite(w->wind.z)) {
      stateSetVerticalWindspeed_f(MODULE_AIR_DATA_ID, w->wind.z);
    }
  }
}

static void incidence_cb(uint8_t __attribute__((unused)) sender_id, uint8_t flag, float aoa, float sideslip)
{
  if (bit_is_set(flag, 0)) {
    // update angle of attack
    air_data.aoa = aoa;
    stateSetAngleOfAttack_f(MODULE_AIR_DATA_ID, aoa);
  }
  if (bit_is_set(flag, 1)) {
    // update sideslip angle
    air_data.sideslip = sideslip;
    stateSetSideslip_f(MODULE_AIR_DATA_ID, sideslip);
  }
}

/*
 * Calibration
 */

static void air_data_start_calibration(bool boot, bool baro, bool diff)
{
  air_data.calibrate_baro = false;
  air_data.zero_airspeed = false;
  if (autopilot_get_motors_on() && !air_data.calib_armed) {
    // refused while armed
#if DOWNLINK
    char msg[] = "Air data calibration refused: armed";
    DOWNLINK_SEND_INFO_MSG(DefaultChannel, DefaultDevice, strlen(msg), msg);
#endif
    return;
  }
  struct air_data_sensor_t *sensors[] = {air_data.baros, air_data.diffs};
  for (uint8_t k = 0; k < 2; k++) {
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
      sensors[k][i].calib_sum = 0.f;
      sensors[k][i].calib_cnt = 0;
    }
  }
  calib_boot = boot;
  calib_baro = baro;
  calib_diff = diff;
  calib_start = get_sys_time_float();
  calib_running = true;
  air_data.calibrate_baro = baro;
  air_data.zero_airspeed = diff;
}

/** Zero the differential pressures (otherwise only check the ones with an offset at rest)
 * and/or line up the barometers with the one in use
 */
static void air_data_finish_calibration(void)
{
  calib_running = false;
  air_data.calibrate_baro = false;
  air_data.zero_airspeed = false;

  for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
    struct air_data_sensor_t *s = &air_data.diffs[i];
    if (s->calib_cnt == 0) {
      continue;
    }
    float mean = s->calib_sum / s->calib_cnt;
    if (calib_diff) {
      s->offset = mean;
      s->calibrated.offset = true;
    } else if (s->calibrated.offset && fabsf((mean - s->offset) * s->scale) > AIR_DATA_DIFF_REST_MAX) {
#if DOWNLINK
      char msg[64];
      int len = snprintf(msg, sizeof(msg), "Airspeed sensor %d: %d Pa at rest, check it or ZeroAirspeed",
                         s->abi_id, (int)((mean - s->offset) * s->scale));
      if (len > 0) {
        DOWNLINK_SEND_INFO_MSG(DefaultChannel, DefaultDevice, Min(len, (int)sizeof(msg) - 1), msg);
      }
#endif
    }
  }

  if (!calib_baro) {
    return;
  }
  struct air_data_sensor_t *ref = air_data_select_baro(get_sys_time_float());
  if (ref != NULL && ref->calib_cnt > 0) {
    float p_ref = (ref->calib_sum / ref->calib_cnt - ref->offset) * ref->scale;
    air_data.qfe = p_ref;
    ref->calibrated.offset = true;
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
      struct air_data_sensor_t *s = &air_data.baros[i];
      if (s != ref && s->calib_cnt > 0 && !(calib_boot && s->calibrated.offset)) {
        s->offset = s->calib_sum / s->calib_cnt - p_ref / s->scale;
        s->calibrated.offset = true;
      }
    }
    air_data.calc_qnh_once = true;
  }
}

void air_data_CalibrateBaro(bool calibrate)
{
  if (calibrate && !calib_running) {
    air_data_start_calibration(false, true, false);
  }
}

void air_data_ZeroAirspeed(bool zero)
{
  if (zero && !calib_running) {
    air_data_start_calibration(false, false, true);
  }
}

void air_data_SetAirspeedFilter(float freq)
{
  struct air_data_sensor_t *s = air_data_get_sensor(air_data.diffs, air_data.airspeed_used, false);
  if (s == NULL) {
    s = air_data_get_sensor(air_data.airspeeds, air_data.airspeed_used, false);
  }
  if (s == NULL) {
    return;
  }
  s->filter_freq = Max(freq, 0.f);
  air_data.airspeed_filter = s->filter_freq;
  if (s->filter_freq > 0.f && s->filter_dt > 0.f) {
    air_data_filter_init(s, s->raw);
  }
}

/*
 * Checks and telemetry
 */

#if PREFLIGHT_CHECKS
#include "modules/checks/preflight_checks.h"

static struct preflight_check_t air_data_pfc;

static void air_data_preflight(struct preflight_result_t *result)
{
  uint16_t fail_cnt = result->fail_cnt;
  uint16_t warning_cnt = result->warning_cnt;
  if (calib_running) {
    preflight_error(result, "Air data calibrating");
  }
  // Not zeroed (not in DIFF_CALIB): ZeroAirspeed before arming
  // At rest before arming: warn on a large differential pressure (wrong offset, broken sensor or wind), don't block
  float now = get_sys_time_float();
  for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
    struct air_data_sensor_t *s = &air_data.diffs[i];
    if (s->abi_id != ABI_DISABLE && !s->calibrated.offset) {
      preflight_error(result, "Airspeed sensor %d not zeroed, ZeroAirspeed", s->abi_id);
    } else if (air_data_sensor_healthy(s, now) && fabsf(s->value) > AIR_DATA_DIFF_REST_MAX) {
      preflight_warning(result, "Airspeed sensor %d: %d Pa at rest", s->abi_id, (int)s->value);
    }
  }
  if (result->fail_cnt == fail_cnt && result->warning_cnt == warning_cnt) {
    preflight_success(result, "Air data ok");
  }
}
#endif

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"

/** Temperature of a sensor (sent with the same ABI id), NAN if unknown */
static float air_data_sensor_temp(uint8_t abi_id)
{
  struct air_data_sensor_t *t = air_data_get_sensor(air_data.temps, abi_id, false);
  return (t != NULL && t->time > 0.f) ? t->value : NAN;
}

/** Next sensor in use for the round-robin telemetry, NULL if none */
static struct air_data_sensor_t *air_data_next(struct air_data_sensor_t *sensors, uint8_t *idx)
{
  for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
    uint8_t j = (*idx + i) % AIR_DATA_MAX_SENSORS;
    if (sensors[j].abi_id != ABI_DISABLE) {
      *idx = (j + 1) % AIR_DATA_MAX_SENSORS;
      return &sensors[j];
    }
  }
  return NULL;
}

static void send_baro_raw(struct transport_tx *trans, struct link_device *dev)
{
  static uint8_t idx = 0;
  if (air_data.baro_send_id == ABI_DISABLE) {
    return;
  }
  struct air_data_sensor_t *s = (air_data.baro_send_id == ABI_BROADCAST) ? air_data_next(air_data.baros, &idx) :
                                air_data_get_sensor(air_data.baros, air_data.baro_send_id, false);
  if (s == NULL) {
    return;
  }
  float temp = air_data_sensor_temp(s->abi_id);
  pprz_msg_send_BARO_RAW(trans, dev, AC_ID, &s->abi_id, &s->raw, &s->value, &s->offset, &temp);
}

static void send_airspeed_raw(struct transport_tx *trans, struct link_device *dev)
{
  // the differential pressure sensors, then the airspeed sensors
  static uint8_t idx = 0;
  if (air_data.airspeed_send_id == ABI_DISABLE) {
    return;
  }
  struct air_data_sensor_t *s = NULL;
  bool is_diff = false;
  for (uint8_t i = 0; i < 2 * AIR_DATA_MAX_SENSORS && s == NULL; i++) {
    uint8_t j = (idx + i) % (2 * AIR_DATA_MAX_SENSORS);
    is_diff = (j < AIR_DATA_MAX_SENSORS);
    struct air_data_sensor_t *c = is_diff ? &air_data.diffs[j] : &air_data.airspeeds[j - AIR_DATA_MAX_SENSORS];
    if (c->abi_id != ABI_DISABLE &&
        (air_data.airspeed_send_id == ABI_BROADCAST || c->abi_id == air_data.airspeed_send_id)) {
      s = c;
      idx = (j + 1) % (2 * AIR_DATA_MAX_SENSORS);
    }
  }
  if (s == NULL) {
    return;
  }
  uint16_t raw = 0;
  float temp = air_data_sensor_temp(s->abi_id);
  float diff = is_diff ? s->value : 0.f;
  float airspeed = is_diff ? eas_from_dynamic_pressure(s->value) : s->value;
  pprz_msg_send_AIRSPEED_RAW(trans, dev, AC_ID, &s->abi_id, &raw, &s->offset, &diff, &temp, &airspeed);
}

static void send_air_data(struct transport_tx *trans, struct link_device *dev)
{
  pprz_msg_send_AIR_DATA(trans, dev, AC_ID,
                         &air_data.pressure, &air_data.differential,
                         &air_data.temperature, &air_data.qnh,
                         &air_data.amsl_baro, &air_data.airspeed,
                         &air_data.tas, &air_data.baro_used, &air_data.airspeed_used,
                         (float *)&air_data.wind, &air_data.wind_used);
}

static void send_amsl(struct transport_tx *trans, struct link_device *dev)
{
  const float MeterPerFeet = 0.3048;
  float amsl_baro_ft = air_data.amsl_baro / MeterPerFeet;
  float amsl_gps_ft = stateGetPositionLla_f()->alt / MeterPerFeet;
  pprz_msg_send_AMSL(trans, dev, AC_ID, &amsl_baro_ft, &amsl_gps_ft);
}

static void send_wind_raw(struct transport_tx *trans, struct link_device *dev)
{
  static uint8_t idx = 0;
  if (air_data.wind_send_id == ABI_DISABLE) {
    return;
  }
  struct air_data_wind_t *w = NULL;
  if (air_data.wind_send_id == ABI_BROADCAST) {
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS && w == NULL; i++) {
      uint8_t j = (idx + i) % AIR_DATA_MAX_SENSORS;
      if (air_data.winds[j].abi_id != ABI_DISABLE) {
        w = &air_data.winds[j];
        idx = (j + 1) % AIR_DATA_MAX_SENSORS;
      }
    }
  } else {
    w = air_data_get_wind(air_data.wind_send_id, false);
  }
  if (w == NULL) {
    return;
  }
  pprz_msg_send_WIND_RAW(trans, dev, AC_ID, &w->abi_id, (float *)&w->wind);
}
#endif

/** AirData initialization. Called at startup.
 *  Bind ABI messages
 */
void air_data_init(void)
{
  /* the sensors of the airframe calibration, the settings are statically initialized */
  struct air_data_sensor_t *sensors[] = {air_data.baros, air_data.diffs, air_data.airspeeds, air_data.temps};
  for (uint8_t k = 0; k < 4; k++) {
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
      if (sensors[k][i].abi_id != ABI_DISABLE) {
        air_data_sensor_defaults(&sensors[k][i]);
      }
    }
  }
  /* the differential pressures in the airframe use its offset (0: the driver offset), the others are not zeroed */
  for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
    if (air_data.diffs[i].abi_id != ABI_DISABLE) {
      air_data.diffs[i].calibrated.offset = true;
    }
  }
  air_data.baro_used = ABI_DISABLE;
  air_data.airspeed_used = ABI_DISABLE;
  air_data.temp_used = ABI_DISABLE;
  air_data.calibrate_baro = false;
  air_data.zero_airspeed = false;
  air_data.qfe = -1.f;
  air_data.tas_factor = 1.f;
  air_data.calc_qnh_once = true;
  air_data.amsl_baro_valid = false;

  /* initialize the output variables
   * pressure, qnh, temperature and airspeed to invalid values,
   * rest to zero
   */
  air_data.pressure = -1.0f;
  air_data.qnh = -1.0f;
  air_data.airspeed = -1.0f;
  air_data.tas = -1.0f;
  air_data.temperature = -1000.0f;
  air_data.differential = 0.0f;
  air_data.amsl_baro = 0.0f;
  air_data.aoa = 0.0f;
  air_data.sideslip = 0.0f;
  air_data.wind_used = ABI_DISABLE;
  air_data.wind.x = air_data.wind.y = air_data.wind.z = NAN;

  /* internal variables */
  baro_health_counter = 0;

  AbiBindMsgBARO_ABS_RAW(ABI_BROADCAST, &baro_raw_ev, baro_raw_cb);
  AbiBindMsgBARO_DIFF_RAW(ABI_BROADCAST, &diff_raw_ev, diff_raw_cb);
  AbiBindMsgAIRSPEED_RAW(ABI_BROADCAST, &airspeed_raw_ev, airspeed_raw_cb);
  AbiBindMsgTEMPERATURE_RAW(ABI_BROADCAST, &temp_raw_ev, temp_raw_cb);
  AbiBindMsgWIND_RAW(ABI_BROADCAST, &wind_raw_ev, wind_raw_cb);
  AbiBindMsgINCIDENCE(ABI_BROADCAST, &incidence_ev, incidence_cb);

#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_BARO_RAW, send_baro_raw);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_AIRSPEED_RAW, send_airspeed_raw);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_AIR_DATA, send_air_data);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_AMSL, send_amsl);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_WIND_RAW, send_wind_raw);
#endif

#if PREFLIGHT_CHECKS
  preflight_check_register(&air_data_pfc, air_data_preflight);
#endif
}

float air_data_get_amsl(void)
{
  // If it has be calculated and baro is OK
  if (air_data.amsl_baro_valid) {
    return air_data.amsl_baro;
  }
  // Otherwise use real altitude (from GPS)
  return stateGetPositionLla_f()->alt;
}

#if AIR_DATA_WIND_PITOT
/** Wind from the pitot and the GPS: the wind triangle with the air flowing along the body x axis,
 * w = v_gps - TAS x_body, low-pass filtered with time constant AIR_DATA_WIND_PITOT_TAU (a mean until then).
 * It samples in flight, with a pitot in use above AIR_DATA_WIND_PITOT_MIN_AIRSPEED, the pitch and bank below
 * AIR_DATA_WIND_PITOT_MAX_TILT and no sideslip (the GPS minus wind velocity, at first the GPS velocity, within
 * WIND_PITOT_MAX_SIDESLIP of the body x axis).
 * Once known it is a wind source (WIND_PITOT_ID) and gives the airspeed the pitot should read, from the GPS minus
 * the wind (AIRSPEED_WIND_PITOT_ID, an estimate). In flight above AIR_DATA_WIND_PITOT_MIN_AIRSPEED, a pitot below
 * AIR_DATA_WIND_PITOT_RATIO times that estimate is blocked or failed: rejected (unhealthy), so the selection falls
 * back to another sensor or the estimate, until it reads above WIND_PITOT_RATIO_OK times the estimate.
 * A pitot that degrades slowly (over more than about AIR_DATA_WIND_PITOT_TAU) goes into the wind: not caught.
 * The wind is held while a pitot that still sends is rejected (it can't sample), and forgotten on the ground and
 * after WIND_PITOT_TIMEOUT without samples otherwise (long turns, sideslip). So a rejected pitot keeps the wind,
 * and its own rejection, until it reads above WIND_PITOT_RATIO_OK times the estimate or the landing: the trade-off
 * against a stale wind keeping a good pitot rejected. Called before the selection.
 */
static void air_data_wind_pitot_periodic(float now)
{
  static float last_time = 0.f;
  const float dt = now - last_time;
  last_time = now;
  struct air_data_sensor_t *sensors[] = {air_data.diffs, air_data.airspeeds};
  for (uint8_t k = 0; k < 2; k++) {
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
      if (sensors[k][i].rejected) {
        wind_pitot_last = now;  // held while a pitot is rejected (it sends)
      }
    }
  }
  if (!autopilot_in_flight() || now - wind_pitot_last > WIND_PITOT_TIMEOUT) {
    wind_pitot_time = 0.f;
    FLOAT_VECT2_ZERO(wind_pitot);
  }
  const bool known = wind_pitot_time >= AIR_DATA_WIND_PITOT_TAU;
  const bool flying = autopilot_in_flight() && dt > 0.f && dt < 0.5f;

  // the body axes in NED are the rows of the rotation matrix; the air velocity is the GPS minus the wind
  const struct FloatRMat *R = stateGetNedToBodyRMat_f();
  const struct FloatVect3 x_b = { MAT33_ELMT(*R, 0, 0), MAT33_ELMT(*R, 0, 1), MAT33_ELMT(*R, 0, 2) };
  const struct FloatVect3 y_b = { MAT33_ELMT(*R, 1, 0), MAT33_ELMT(*R, 1, 1), MAT33_ELMT(*R, 1, 2) };
  const struct NedCoor_f *v = stateGetSpeedNed_f();
  const struct FloatVect3 air = { v->x - wind_pitot.x, v->y - wind_pitot.y, v->z };
  const float tas_est = VECT3_DOT_PRODUCT(air, x_b);
  const float eas_est = eas_from_tas(tas_est);

  // reject a pitot far below the GPS minus wind airspeed (also checked at each pitot value)
  const bool check = known && flying && eas_est > AIR_DATA_WIND_PITOT_MIN_AIRSPEED;
  wind_pitot_eas = check ? eas_est : -INFINITY;
  for (uint8_t k = 0; k < 2; k++) {
    for (uint8_t i = 0; i < AIR_DATA_MAX_SENSORS; i++) {
      air_data_wind_pitot_check(&sensors[k][i], now);
    }
  }

  // learn the wind from the pitot in use, in forward flight without sideslip
  struct air_data_sensor_t *sel = air_data_select_airspeed(now);
  const float max_tilt = sinf(RadOfDeg(AIR_DATA_WIND_PITOT_MAX_TILT));
  const bool gentle = fabsf(x_b.z) < max_tilt && fabsf(y_b.z) < max_tilt;
  const bool forward = eas_est > AIR_DATA_WIND_PITOT_MIN_AIRSPEED &&
                       fabsf(VECT3_DOT_PRODUCT(air, y_b)) < tanf(RadOfDeg(WIND_PITOT_MAX_SIDESLIP)) * tas_est;
  if (flying && gentle && forward && sel != NULL && !AIR_DATA_IS_ESTIMATE(sel->abi_id)) {
    const float eas = air_data_sensor_eas(sel);
    if (eas > AIR_DATA_WIND_PITOT_MIN_AIRSPEED) {
      const float tas = tas_from_eas(eas);
      const float a = dt / (wind_pitot_time + dt);
      wind_pitot.x += a * (v->x - tas * x_b.x - wind_pitot.x);
      wind_pitot.y += a * (v->y - tas * x_b.y - wind_pitot.y);
      wind_pitot_time = Min(wind_pitot_time + dt, AIR_DATA_WIND_PITOT_TAU);
      wind_pitot_last = now;
    }
  }

  if (known) {
    uint32_t stamp = get_sys_time_usec();
    struct FloatVect3 wind = { wind_pitot.x, wind_pitot.y, NAN };
    AbiSendMsgWIND_RAW(WIND_PITOT_ID, stamp, &wind);
    AbiSendMsgAIRSPEED_RAW(AIRSPEED_WIND_PITOT_ID, stamp, eas_est);
  }
}
#endif

void air_data_periodic(void)
{
  // Watchdog on baro
  if (baro_health_counter > 0) {
    baro_health_counter--;
  } else {
    air_data.amsl_baro_valid = false;
  }

  // Sensors in use, also when they stop sending
  float now = get_sys_time_float();
#if AIR_DATA_WIND_PITOT
  air_data_wind_pitot_periodic(now);
#endif
  struct air_data_sensor_t *s = air_data_select_baro(now);
  air_data.baro_used = (s != NULL) ? s->abi_id : ABI_DISABLE;
  s = air_data_select_airspeed(now);
  air_data.airspeed_used = (s != NULL) ? s->abi_id : ABI_DISABLE;
  s = air_data_select_temp(now);
  air_data.temp_used = (s != NULL) ? s->abi_id : ABI_DISABLE;
  air_data_update_wind(now);

  // Calibration
#if AIR_DATA_CALIB_AT_BOOT
  static bool boot_calib_done = false;
  if (!boot_calib_done && now > AIR_DATA_CALIB_BOOT_DELAY) {
    boot_calib_done = true;
    if (!calib_running) {
      air_data_start_calibration(true, true, false);
    }
  }
#endif
  if (calib_running && (now - calib_start) > AIR_DATA_CALIB_TIME) {
    air_data_finish_calibration();
  }
}

void air_data_parse_WIND_INFO(struct link_device *dev __attribute__((unused)),
                              struct transport_tx *trans __attribute__((unused)), uint8_t *buf)
{
  if (DL_WIND_INFO_ac_id(buf) != AC_ID) {
    return;
  }
  uint32_t stamp = get_sys_time_usec();
  struct FloatVect3 wind;
  memcpy(&wind, DL_WIND_INFO_wind(buf), sizeof(wind)); // the payload may be unaligned
  if (isfinite(wind.x) && isfinite(wind.y)) {
    AbiSendMsgWIND_RAW(WIND_INFO_SENDER_ID, stamp, &wind);
  }
  float airspeed = DL_WIND_INFO_airspeed(buf);
  if (isfinite(airspeed)) {
    // an airspeed estimate: only used without a healthy airspeed sensor
    AbiSendMsgAIRSPEED_RAW(WIND_INFO_SENDER_ID, stamp, eas_from_tas(airspeed));
  }
  float temp = DL_WIND_INFO_temp(buf);
  if (isfinite(temp)) {
    // the ground temperature, only used without an air temperature on board
    AbiSendMsgTEMPERATURE_RAW(WIND_INFO_SENDER_ID, stamp, temp, TEMPERATURE_TYPE_GROUND);
  }
}

/**
 * Calculate equivalent airspeed from dynamic pressure.
 * Dynamic pressure @f$q@f$ (also called impact pressure) is the
 * difference between total(pitot) and static pressure.
 *
 * Airspeed from dynamic pressure:
 * @f[ v = \frac12 \sqrt{\frac{2q}{\rho}} @f]
 * with @f$\rho@f$ as air density.
 * Using standard sea level air density @f$\rho_0@f$ gives you equivalent airspeed (EAS).
 *
 * @param q dynamic pressure in Pa
 * @return equivalent airspeed in m/s
 */
float eas_from_dynamic_pressure(float q)
{
  /* q (dynamic pressure) = total pressure - static pressure
   * q = 1/2*rho*speed^2
   * speed = sqrt(2*q/rho)
   * With rho = air density at sea level.
   * Lower bound of q at zero, no flying backwards guys...
   */
  const float two_div_rho_0 = 2.0 / PPRZ_ISA_AIR_DENSITY;
  float sign = 1.0f;
  if (q < 0) {
    sign = -1.0f;
    q = -q;
  }
  return sqrtf(q * two_div_rho_0) * sign;
}

/**
 * Calculate true airspeed (TAS) factor.
 * TAS = tas_factor * EAS
 *
 * True airspeed (TAS) from equivalent airspeed (EAS):
 * @f[\mbox{TAS} = \mbox{EAS} \sqrt{\frac{\rho_0}{\rho}}@f]
 * and @f$ \frac{\rho_0}{\rho} = \frac{p_0T}{pT_0}@f$ where
 * - @f$p@f$ is the air pressure at the flight condition
 * - @f$p_0@f$ is the air pressure at sea level = 101325 Pa
 * - @f$T@f$ is the air temperature at the flight condition
 * - @f$T_0@f$ is the air temperature at sea level = 288.15 K
 *
 * @param p current air pressure in Pa
 * @param t current air temperature in degrees Celcius
 * @return tas factor
 */
float get_tas_factor(float p, float t)
{
  /* factor to convert EAS to TAS:
   * sqrt(rho0 / rho) = sqrt((p0 * T) / (p * T0))
   * convert input temp to Kelvin
   */
  return sqrtf((PPRZ_ISA_SEA_LEVEL_PRESSURE * KelvinOfCelsius(t)) /
               (p * PPRZ_ISA_SEA_LEVEL_TEMP));
}

/**
 * Internal utility function to compute the current tas factor
 */
static void compute_tas_factor(void)
{
  if (air_data.pressure > 0.f && air_data.temperature > -900.f) {
    // compute air density from pressure and temperature
    air_data.tas_factor = get_tas_factor(air_data.pressure, air_data.temperature);
  }
  else {
    // compute air density from altitude in ISA condition
    const float z = air_data_get_amsl();
    const float p = pprz_isa_pressure_of_altitude(z);
    const float t = pprz_isa_temperature_of_altitude(z);
    air_data.tas_factor = get_tas_factor(p, CelsiusOfKelvin(t));
  }
}

/**
 * Calculate true airspeed from equivalent airspeed.
 *
 * True airspeed (TAS) from EAS:
 * TAS = air_data.tas_factor * EAS
 *
 * @param eas equivalent airspeed (EAS) in m/s
 * @return true airspeed in m/s
 */
float tas_from_eas(float eas)
{
  compute_tas_factor();
  return air_data.tas_factor * eas;
}

/**
 * Calculate equivalent airspeed from true airspeed.
 *
 * EAS from True airspeed (TAS):
 * EAS = TAS / air_data.tas_factor
 *
 * @param tas true airspeed (TAS) in m/s
 * @return equivalent airspeed in m/s
 */
float eas_from_tas(float tas)
{
  compute_tas_factor();
  return tas / air_data.tas_factor;
}

/**
 * Calculate true airspeed from dynamic pressure.
 * Dynamic pressure @f$q@f$ (also called impact pressure) is the
 * difference between total(pitot) and static pressure.
 *
 * @param q dynamic pressure in Pa
 * @return true airspeed in m/s
 */
float tas_from_dynamic_pressure(float q)
{
  return tas_from_eas(eas_from_dynamic_pressure(q));
}
