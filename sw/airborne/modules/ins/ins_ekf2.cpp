/*
 * Copyright (C) 2022-2026 Freek van Tienen <freek.v.tienen@gmail.com>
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
 * @file modules/ins/ins_ekf2.cpp
 *
 * INS based in the EKF2 of PX4
 *
 * The EKF2 and the PX4 libraries it needs are copied in sw/ext/px4_ekf2
 * (see sync_px4_ekf2.py there). The GNSS checks, which PX4 runs in its sensors
 * module, are done here before the GNSS data is given to the EKF.
 */

#include "modules/ins/ins_ekf2.h"
#include "modules/nav/waypoints.h"
#include "modules/core/abi.h"
#include "modules/imu/imu.h"
#include "stabilization/stabilization_attitude.h"
#include "generated/airframe.h"
#include "generated/flight_plan.h"
#include "EKF/ekf.h"
#include "lib/gnss/gnss_checks.hpp"
#include "lib/world_magnetic_model/geo_mag_declination.h"
#include "math/pprz_isa.h"
#include "math/pprz_geodetic_wgs84.h"
#include "mcu_periph/sys_time.h"
#include "autopilot.h"

using namespace estimator;

/** For SITL and NPS we need special includes */
#if defined SITL && USE_NPS
#include "nps_autopilot.h"
#include <stdio.h>
#endif

/* Options of the previous EKF2 version, replaced by the PX4 parameters (see conf/modules/ins_ekf2.xml) */
#if defined(INS_EKF2_FUSION_MODE) || defined(INS_EKF2_VDIST_SENSOR_TYPE) || defined(INS_EKF2_MAG_FUSION_TYPE)
#error "INS_EKF2_FUSION_MODE, VDIST_SENSOR_TYPE and MAG_FUSION_TYPE are replaced by INS_EKF2_GPS_CTRL, EV_CTRL, OF_CTRL, DRAG_CTRL, HGT_REF and MAG_TYPE"
#endif
#if defined(INS_EKF2_GPS_CHECK_MASK) || defined(INS_EKF2_GPS_REQ_EPH) || defined(INS_EKF2_GPS_REQ_EPV) || defined(INS_EKF2_GPS_REQ_SACC) || defined(INS_EKF2_GPS_REQ_NSATS) || defined(INS_EKF2_GPS_REQ_PDOP)
#error "INS_EKF2_GPS_CHECK_MASK and GPS_REQ_* are replaced by INS_EKF2_GNSS_CHECK and GNSS_REQ_*"
#endif
#if defined(INS_EKF2_FLOW_SENSOR_DELAY) || defined(INS_EKF2_MIN_FLOW_QUALITY) || defined(INS_EKF2_MAX_FLOW_RATE) || defined(INS_EKF2_FLOW_NOISE) || defined(INS_EKF2_FLOW_NOISE_QMIN) || defined(INS_EKF2_FLOW_INNOV_GATE) || defined(INS_EKF2_FLOW_POS_X) || defined(INS_EKF2_FLOW_POS_Y) || defined(INS_EKF2_FLOW_POS_Z)
#error "INS_EKF2_FLOW_* are replaced by INS_EKF2_OF_DELAY, OF_QMIN, OF_MAX_RATE, OF_N_MIN, OF_N_MAX, OF_GATE and OF_POS_*"
#endif
#if defined(INS_EKF2_SONAR_MIN_RANGE) || defined(INS_EKF2_SONAR_MAX_RANGE) || defined(INS_EKF2_RANGE_MAIN_AGL)
#error "INS_EKF2_SONAR_* and RANGE_MAIN_AGL are replaced by INS_EKF2_RNG_MIN_DIST, RNG_MAX_DIST and RNG_CTRL"
#endif
#if defined(INS_EKF2_RELHEADING_DISTANCE) || defined(INS_EKF2_RELHEADING_ERR) || defined(INS_EKF2_GPS_COURSE_YAW)
#error "INS_EKF2_RELHEADING_DISTANCE/_ERR and GPS_COURSE_YAW are replaced by GPS_UBX_HEADING_BASELINE/_TOL (gps_ublox) and the EKF-GSF yaw estimator (yaw from the GNSS velocity)"
#endif
#if defined(INS_EKF2_GPS_ANTENNA_DISTANCE) || defined(INS_EKF2_GPS_ANTENNA_DISTANCE_ERR)
#error "INS_EKF2_GPS_ANTENNA_DISTANCE/_ERR are replaced by GPS_UBX_HEADING_BASELINE/_TOL in the gps_ublox module, which drops the heading itself"
#endif

/** INS reference from flight plan, true by default */
#ifndef USE_INS_NAV_INIT
#define USE_INS_NAV_INIT TRUE
#endif

/*
 * EKF2 parameters
 *
 * All PX4 EKF2 parameters have the PX4 default and can be changed in the airframe as
 * INS_EKF2_<name> for EKF2_<name>, e.g. INS_EKF2_GPS_CTRL, INS_EKF2_HGT_REF, INS_EKF2_MAG_TYPE
 * (see generated/ekf2_params.h in sw/ext/px4_ekf2 and the PX4 parameter reference).
 * The GNSS checks are INS_EKF2_GNSS_<name> for GNSS_<name>.
 */

/** GNSS checks (INS_EKF2_GNSS_CHECK), bits of the PX4 GNSS_CHECK parameter */
#define GNSS_CHECK_NSATS   (1<<0)  ///< number of satellites (INS_EKF2_GNSS_REQ_NSATS)
#define GNSS_CHECK_PDOP    (1<<1)  ///< position dilution of precision (INS_EKF2_GNSS_REQ_PDOP)
#define GNSS_CHECK_EPH     (1<<2)  ///< horizontal position accuracy (INS_EKF2_GNSS_REQ_EPH)
#define GNSS_CHECK_EPV     (1<<3)  ///< vertical position accuracy (INS_EKF2_GNSS_REQ_EPV)
#define GNSS_CHECK_SACC    (1<<4)  ///< speed accuracy (INS_EKF2_GNSS_REQ_SACC)
#define GNSS_CHECK_HDRIFT  (1<<5)  ///< horizontal position drift at rest on the ground (INS_EKF2_GNSS_REQ_HDRIFT)
#define GNSS_CHECK_VDRIFT  (1<<6)  ///< vertical position drift at rest on the ground (INS_EKF2_GNSS_REQ_VDRIFT)
#define GNSS_CHECK_HSPEED  (1<<7)  ///< horizontal speed at rest on the ground (INS_EKF2_GNSS_REQ_HDRIFT)
#define GNSS_CHECK_VSPEED  (1<<8)  ///< vertical speed at rest on the ground (INS_EKF2_GNSS_REQ_VDRIFT)
#define GNSS_CHECK_SPOOFED (1<<9)  ///< receiver reports spoofing
#define GNSS_CHECK_FIX     (1<<10) ///< fix type (INS_EKF2_GNSS_REQ_FIX)
#define GNSS_CHECK_JAMMED  (1<<11) ///< receiver reports jamming

/** GNSS checks used, PX4 enables all except jamming (2047) */
#ifndef INS_EKF2_GNSS_CHECK
#define INS_EKF2_GNSS_CHECK (GNSS_CHECK_NSATS | GNSS_CHECK_EPH | GNSS_CHECK_SACC | GNSS_CHECK_FIX)
#endif
PRINT_CONFIG_VAR(INS_EKF2_GNSS_CHECK)

/** Values of INS_EKF2_GPS_CTRL (bitmask) */
#define EKF2_GPS_CTRL_HPOS 1  ///< horizontal position
#define EKF2_GPS_CTRL_VPOS 2  ///< vertical position
#define EKF2_GPS_CTRL_VEL  4  ///< 3D velocity
#define EKF2_GPS_CTRL_YAW  8  ///< dual antenna heading

/** Values of INS_EKF2_EV_CTRL (bitmask) */
#define EKF2_EV_CTRL_HPOS 1  ///< horizontal position
#define EKF2_EV_CTRL_VPOS 2  ///< vertical position
#define EKF2_EV_CTRL_VEL  4  ///< 3D velocity
#define EKF2_EV_CTRL_YAW  8  ///< yaw

/** Values of INS_EKF2_HGT_REF */
#define EKF2_HGT_REF_BARO  0
#define EKF2_HGT_REF_GNSS  1
#define EKF2_HGT_REF_RANGE 2
#define EKF2_HGT_REF_EV    3

/** Values of INS_EKF2_MAG_TYPE */
#define EKF2_MAG_TYPE_AUTO    0  ///< heading on the ground, 3D in the air
#define EKF2_MAG_TYPE_HEADING 1  ///< heading only
#define EKF2_MAG_TYPE_NONE    5  ///< not used
#define EKF2_MAG_TYPE_INIT    6  ///< only to initialize the heading

/** Indoor configuration with only external vision (e.g. Optitrack): position, velocity, yaw and height
 *  from external vision, no GNSS, magnetometer and barometer, and the external vision noise and delay
 *  of the previous EKF2 version. Each value can still be changed in the airframe. */
#if INS_EKF2_OPTITRACK
#ifndef INS_EKF2_GPS_CTRL
#define INS_EKF2_GPS_CTRL 0
#endif
#ifndef INS_EKF2_EV_CTRL
#define INS_EKF2_EV_CTRL (EKF2_EV_CTRL_HPOS | EKF2_EV_CTRL_VPOS | EKF2_EV_CTRL_VEL | EKF2_EV_CTRL_YAW)
#endif
#ifndef INS_EKF2_HGT_REF
#define INS_EKF2_HGT_REF EKF2_HGT_REF_EV
#endif
#ifndef INS_EKF2_MAG_TYPE
#define INS_EKF2_MAG_TYPE EKF2_MAG_TYPE_NONE
#endif
#ifndef INS_EKF2_BARO_CTRL
#define INS_EKF2_BARO_CTRL 0
#endif
#ifndef INS_EKF2_EVP_NOISE
#define INS_EKF2_EVP_NOISE 0.02f
#endif
#ifndef INS_EKF2_EVA_NOISE
#define INS_EKF2_EVA_NOISE 0.05f
#endif
#ifndef INS_EKF2_EV_DELAY
#define INS_EKF2_EV_DELAY 15.f
#endif
#endif

/** GNSS accuracy thresholds of the previous version (PX4: EPH 3 m, speed accuracy 0.5 m/s),
 *  reached by the internal receivers of e.g. the Bebop2 */
#ifndef INS_EKF2_GNSS_REQ_EPH
#define INS_EKF2_GNSS_REQ_EPH 5.0f
#endif
#ifndef INS_EKF2_GNSS_REQ_SACC
#define INS_EKF2_GNSS_REQ_SACC 1.0f
#endif

/** Barometer as height reference (PX4 uses GNSS), as the previous version: the
 *  heights don't depend on the ground altitude of the flight plan */
#ifndef INS_EKF2_HGT_REF
#define INS_EKF2_HGT_REF EKF2_HGT_REF_BARO
#endif

/** At rest detection, as the PX4 land detector (at rest when landed and not moving for 1 s): the EKF then
 *  runs the GNSS drift checks on the ground, fuses zero velocity without other velocity aiding (so a drifting
 *  GNSS, e.g. indoors, doesn't tilt it) and fuses the gyro as its bias.
 *  At rest when disarmed, on the ground, the gyro and accelerometer deviation from their 2 s average (low-passed
 *  over 0.5 s) stay below the thresholds and the average rotation rate (without the gyro bias) below
 *  INS_EKF2_AT_REST_RATE, for INS_EKF2_AT_REST_TIME.
 *  Stricter than the PX4 vibration metric, which doesn't see the vehicle being turned by hand (and would then
 *  fuse that rotation as gyro bias).
 *  Disable it (FALSE) on a moving platform (e.g. a ship or car deck), where the IMU can look still while moving */
#ifndef INS_EKF2_AT_REST_DETECTION
#define INS_EKF2_AT_REST_DETECTION TRUE
#endif
#ifndef INS_EKF2_AT_REST_GYRO
#define INS_EKF2_AT_REST_GYRO 0.3f    ///< gyro threshold (deg/s), noise at rest about 0.15
#endif
#ifndef INS_EKF2_AT_REST_ACCEL
#define INS_EKF2_AT_REST_ACCEL 0.1f   ///< accelerometer threshold (m/s2), noise at rest about 0.04
#endif
#ifndef INS_EKF2_AT_REST_RATE
#define INS_EKF2_AT_REST_RATE 1.f     ///< average rotation rate threshold (deg/s), above the gyro bias before it is estimated
#endif
#ifndef INS_EKF2_AT_REST_TIME
#define INS_EKF2_AT_REST_TIME 1.f     ///< time below the thresholds before at rest (s)
#endif

/** Align the altitude to GNSS on the ground when the barometer is the height reference.
 *  The barometer gives a pressure altitude (standard atmosphere, 1013.25 hPa), which is off by
 *  about 8 m per hPa of the actual sea level pressure (e.g. 200 m at 989 hPa). Once, while disarmed on
 *  the ground with an accurate GNSS height (vertical accuracy below INS_EKF2_GNSS_ALT_ALIGN_VACC, so not
 *  indoors) that differs more than INS_EKF2_GNSS_ALT_ALIGN_THR, the altitude and the origin altitude are
 *  set to the GNSS height. The barometer offset follows, so the barometer stays the height reference with
 *  the GNSS altitude. It is done again only after another height reset of the EKF.
 *  Disabled by default if the flag INS_EKF2_FORCE_NAV_REF is set to TRUE. */
#ifndef INS_EKF2_GNSS_ALT_ALIGN
#if INS_EKF2_FORCE_NAV_REF
#define INS_EKF2_GNSS_ALT_ALIGN FALSE
#else
#define INS_EKF2_GNSS_ALT_ALIGN TRUE
#endif
#endif
#ifndef INS_EKF2_GNSS_ALT_ALIGN_THR
#define INS_EKF2_GNSS_ALT_ALIGN_THR 5.f   ///< GNSS height difference (m) before the altitude is aligned
#endif
#ifndef INS_EKF2_GNSS_ALT_ALIGN_VACC
#define INS_EKF2_GNSS_ALT_ALIGN_VACC 2.f  ///< maximum GNSS vertical accuracy (m) to align the altitude
#endif
#ifndef INS_EKF2_GNSS_ALT_ALIGN_TIME
#define INS_EKF2_GNSS_ALT_ALIGN_TIME 10.f ///< time (s) the GNSS vertical accuracy stays below INS_EKF2_GNSS_ALT_ALIGN_VACC before aligning, so the GNSS height bias has converged
#endif

/* Vehicle specific defaults, as PX4 (rc.fw_defaults and rc.mc_defaults) */
#if defined(FIXEDWING_FIRMWARE)
#ifndef INS_EKF2_ARSP_THR
#define INS_EKF2_ARSP_THR 8.f     ///< airspeed fusion above 8 m/s
#endif
#ifndef INS_EKF2_FUSE_BETA
#define INS_EKF2_FUSE_BETA 1      ///< sideslip fusion
#endif
#ifndef INS_EKF2_MAG_ACCLIM
#define INS_EKF2_MAG_ACCLIM 0.f
#endif
#ifndef INS_EKF2_RNG_QLTY_T
#define INS_EKF2_RNG_QLTY_T 3.f
#endif
#else
#ifndef INS_EKF2_RNG_FOG
#define INS_EKF2_RNG_FOG 1.f
#endif
#endif

/* All parameters with the PX4 defaults, the values above can be used in the airframe */
#if INS_EKF2_LOG_INPUTS
#define INS_EKF2_PARAM_TABLE  // parameters by name, to log them
#endif
#include "generated/ekf2_params.h"

PRINT_CONFIG_VAR(INS_EKF2_GPS_CTRL)
PRINT_CONFIG_VAR(INS_EKF2_EV_CTRL)
PRINT_CONFIG_VAR(INS_EKF2_HGT_REF)
PRINT_CONFIG_VAR(INS_EKF2_MAG_TYPE)

/** GNSS measurement delay (ms), as the PX4 SENS_GNSS0_DELAY parameter */
#ifndef INS_EKF2_GPS_DELAY
#define INS_EKF2_GPS_DELAY 110
#endif
PRINT_CONFIG_VAR(INS_EKF2_GPS_DELAY)

/** Minimum distance the range finder can measure (m) */
#ifndef INS_EKF2_RNG_MIN_DIST
#define INS_EKF2_RNG_MIN_DIST 0.001f
#endif
PRINT_CONFIG_VAR(INS_EKF2_RNG_MIN_DIST)

/** Maximum distance the range finder can measure (m) */
#ifndef INS_EKF2_RNG_MAX_DIST
#define INS_EKF2_RNG_MAX_DIST 4.f
#endif
PRINT_CONFIG_VAR(INS_EKF2_RNG_MAX_DIST)

/** Maximum flow rate the optical flow sensor can measure (rad/s) */
#ifndef INS_EKF2_OF_MAX_RATE
#define INS_EKF2_OF_MAX_RATE 200.f
#endif
PRINT_CONFIG_VAR(INS_EKF2_OF_MAX_RATE)

/** default airspeed sensor to use in INS (equivalent airspeed, only fused above INS_EKF2_ARSP_THR):
 *  any sensor, or the airspeed computed by air_data from a differential pressure sensor.
 *  The airspeed estimated from the wind (wind_estimation_quadrotor) is never used. */
#ifndef INS_EKF2_AIRSPEED_ID
#define INS_EKF2_AIRSPEED_ID AIR_DATA_SENDER_ID
#endif
PRINT_CONFIG_VAR(INS_EKF2_AIRSPEED_ID)

/** default barometer to use in INS */
#ifndef INS_EKF2_BARO_ID
#define INS_EKF2_BARO_ID AIR_DATA_SENDER_ID
#endif
PRINT_CONFIG_VAR(INS_EKF2_BARO_ID)

/** default temperature sensor to use in INS */
#ifndef INS_EKF2_TEMPERATURE_ID
#define INS_EKF2_TEMPERATURE_ID AIR_DATA_SENDER_ID
#endif
PRINT_CONFIG_VAR(INS_EKF2_TEMPERATURE_ID)

/** default AGL sensor to use in INS */
#ifndef INS_EKF2_AGL_ID
#define INS_EKF2_AGL_ID ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(INS_EKF2_AGL_ID)

/* default Gyro to use in INS */
#ifndef INS_EKF2_GYRO_ID
#define INS_EKF2_GYRO_ID ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(INS_EKF2_GYRO_ID)

/* default Accelerometer to use in INS */
#ifndef INS_EKF2_ACCEL_ID
#define INS_EKF2_ACCEL_ID ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(INS_EKF2_ACCEL_ID)

/* default Magnetometer to use in INS */
#ifndef INS_EKF2_MAG_ID
#define INS_EKF2_MAG_ID ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(INS_EKF2_MAG_ID)

/* default GPS to use in INS */
#ifndef INS_EKF2_GPS_ID
#define INS_EKF2_GPS_ID GPS_MULTI_ID
#endif
PRINT_CONFIG_VAR(INS_EKF2_GPS_ID)

/* default RELPOS to use for heading in INS */
#ifndef INS_EKF2_RELPOS_ID
#define INS_EKF2_RELPOS_ID ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(INS_EKF2_RELPOS_ID)

/* default Optical Flow to use in INS */
#ifndef INS_EKF2_OF_ID
#define INS_EKF2_OF_ID ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(INS_EKF2_OF_ID)

/* GPS antenna position from the CoG in meters, as the PX4 SENS_GNSS0_OFF* parameters */
#ifndef INS_EKF2_GPS_POS_X
#define INS_EKF2_GPS_POS_X 0
#endif
PRINT_CONFIG_VAR(INS_EKF2_GPS_POS_X)

#ifndef INS_EKF2_GPS_POS_Y
#define INS_EKF2_GPS_POS_Y 0
#endif
PRINT_CONFIG_VAR(INS_EKF2_GPS_POS_Y)

#ifndef INS_EKF2_GPS_POS_Z
#define INS_EKF2_GPS_POS_Z 0
#endif
PRINT_CONFIG_VAR(INS_EKF2_GPS_POS_Z)

/* GNSS heading measurement noise when the receiver gives no accuracy (rad) */
#ifndef INS_EKF2_GPS_YAW_NOISE
#define INS_EKF2_GPS_YAW_NOISE 0.1f
#endif
PRINT_CONFIG_VAR(INS_EKF2_GPS_YAW_NOISE)

#ifdef INS_EXT_VISION_ROTATION
struct FloatQuat ins_ext_vision_rot;
#endif

/* All registered ABI events */
static abi_event baro_ev;
static abi_event temperature_ev;
static abi_event agl_ev;
static abi_event gyro_int_ev;
static abi_event accel_int_ev;
static abi_event mag_ev;
static abi_event gps_ev;
static abi_event relpos_ev;
static abi_event optical_flow_ev;
static abi_event airspeed_ev;
static abi_event reset_ev;

/* All ABI callbacks */
static void baro_cb(uint8_t sender_id, uint32_t stamp, float pressure);
static void temperature_cb(uint8_t sender_id, float temp);
static void agl_cb(uint8_t sender_id, uint32_t stamp, float distance);
static void gyro_int_cb(uint8_t sender_id, uint32_t stamp, struct FloatRates *delta_gyro, uint16_t dt);
static void accel_int_cb(uint8_t sender_id, uint32_t stamp, struct FloatVect3 *delta_accel, uint16_t dt);
static void mag_cb(uint8_t sender_id, uint32_t stamp, struct Int32Vect3 *mag);
static void gps_cb(uint8_t sender_id, uint32_t stamp, struct GpsState *gps_s);
static void relpos_cb(uint8_t sender_id, uint32_t stamp, struct RelPosNED *relpos);
static void optical_flow_cb(uint8_t sender_id, uint32_t stamp, int32_t flow_x, int32_t flow_y, int32_t flow_der_x, int32_t flow_der_y, float quality, float size_divergence);
static void airspeed_cb(uint8_t sender_id, float eas);
static void reset_cb(uint8_t sender_id, uint8_t flag);

/* Static local functions */
static void ins_ekf2_publish_attitude(uint64_t time_us);

/* Static local variables */
static Ekf ekf;                                   ///< EKF class itself
static parameters *ekf_params;                    ///< The EKF parameters
static GnssChecks gnss_checks;                    ///< GNSS checks before the GNSS data is used
struct ekf2_t ekf2;                               ///< Local EKF2 status structure
static struct extVisionSample sample_ev;          ///< External vision sample

/** External pose sender-timestamp jitter tracker (for EXTERNAL_POSE.timestamp in ms) */
#ifndef INS_EKF2_EV_AGE_DRIFT
#define INS_EKF2_EV_AGE_DRIFT 0.01f
#endif
#ifndef INS_EKF2_EV_AGE_RESYNC
#define INS_EKF2_EV_AGE_RESYNC 1000.f
#endif
#ifndef INS_EKF2_EV_AGE_RESET_TIME
#define INS_EKF2_EV_AGE_RESET_TIME 300U
#endif

static struct {
  bool valid;            ///< capture time reference initialized
  uint32_t ts_last;      ///< last accepted capture timestamp [ms]
  uint32_t ok_time_ms;   ///< local receive time of last valid pose [ms]
  uint32_t delay_ref_ms; ///< reference (now_ms - ts_ms), includes unknown clock offset [ms]
  float delay_min_ms;    ///< lowest recent relative delay [ms]
} ekf2_ev_sync;

/**
 * Convert a 32 bit timestamp (us) of an ABI message to the 64 bit time of the EKF,
 * so the EKF time keeps increasing when the 32 bit time wraps (after 71 minutes).
 * Only a step back of more than half the range is a wrap: a time read just before a later one stored by
 * another caller is a little older, and taking it for a wrap would put the EKF time 71 minutes ahead.
 */
static uint64_t ekf2_time_us(uint32_t stamp)
{
  static uint32_t last_now = 0;
  static uint64_t wraps = 0;
  uint32_t now = get_sys_time_usec();
  if (now < last_now && (last_now - now) > (1UL << 31)) {
    wraps += (1ULL << 32);
  }
  last_now = now;

  // A stamp more than half the range later than now was taken before the last wrap
  uint64_t time_us = wraps + stamp;
  if (stamp > now && (stamp - now) > (1UL << 31) && time_us >= (1ULL << 32)) {
    time_us -= (1ULL << 32);
  }
  return time_us;
}

/** Time of a measurement that was taken delay_ms before it arrived */
static uint64_t ekf2_delayed_time_us(uint32_t stamp, uint32_t delay_ms)
{
  uint64_t time_us = ekf2_time_us(stamp);
  return (time_us > delay_ms * 1000ULL) ? time_us - delay_ms * 1000ULL : 0;
}

/*
 * Logging of the EKF inputs (INS_EKF2_LOG_INPUTS), to replay the EKF offline with
 * sw/tools/ekf2_replay. Every sample given to the EKF, every update and the parameters
 * are logged as EKF2_INPUT messages, in the order the EKF gets them. The EKF only starts
 * once the log is open (or after INS_EKF2_LOG_WAIT without log), so the replay sees
 * everything the EKF saw.
 */
enum ekf2_input_type {
  EKF2_IN_IMU, EKF2_IN_UPDATE, EKF2_IN_MAG, EKF2_IN_BARO, EKF2_IN_GNSS, EKF2_IN_GNSS_YAW,
  EKF2_IN_AIRSPEED, EKF2_IN_RANGE, EKF2_IN_FLOW, EKF2_IN_EV, EKF2_IN_FLAGS, EKF2_IN_ORIGIN,
  EKF2_IN_PARAMS, EKF2_IN_CONFIG, EKF2_IN_OUTPUT, EKF2_IN_ALT_RESET
};

#if INS_EKF2_LOG_INPUTS
#include "pprzlink/messages.h"

/** Maximum time to wait for the log before the EKF starts without logging (s) */
#ifndef INS_EKF2_LOG_WAIT
#define INS_EKF2_LOG_WAIT 60
#endif

/** Log the EKF output every this number of updates (0 to disable) */
#ifndef INS_EKF2_LOG_OUTPUT_DIV
#define INS_EKF2_LOG_OUTPUT_DIV 10
#endif

/* SD log (also on Linux and in NPS): the flight recorder log by default (as IMU_LOG_HIGHSPEED) */
#include "modules/loggers/pprzlog_tp.h"
#include "modules/loggers/sdlog_chibios.h"
#include "modules/loggers/flight_recorder.h"
#ifndef INS_EKF2_LOG_DEVICE
#define INS_EKF2_LOG_DEVICE flightrecorder_sdlog
#if !FLIGHTRECORDER_SDLOG
#error "INS_EKF2_LOG_INPUTS needs the flight_recorder module (also in the nps target) or INS_EKF2_LOG_DEVICE"
#endif
#endif
#define EKF2_LOG_TP (&pprzlog_tp.trans_tx)
#define EKF2_LOG_DEV (&(INS_EKF2_LOG_DEVICE).device)
static bool ekf2_log_ready(void) { return (INS_EKF2_LOG_DEVICE).file != NULL && *(INS_EKF2_LOG_DEVICE).file != -1; }

/** Logging state: waiting for the log (the EKF doesn't run yet), logging, or not logging */
static enum { EKF2_LOG_WAITING, EKF2_LOG_ON, EKF2_LOG_OFF } ekf2_log_state = EKF2_LOG_WAITING;
static struct { double lat, lon; float alt; bool set; } ekf2_log_origin;  ///< origin set before the log started

static void ekf2_log(uint8_t type, uint64_t time_us, uint8_t nb_ints, int32_t *ints, uint8_t nb_values, float *values)
{
  if (ekf2_log_state != EKF2_LOG_ON) {
    return;
  }
  uint32_t t = (uint32_t)time_us;
  int32_t no_int = 0;
  float no_value = 0;
  pprz_msg_send_EKF2_INPUT(EKF2_LOG_TP, EKF2_LOG_DEV, AC_ID, &t, &type,
                           nb_ints, nb_ints ? ints : &no_int, nb_values, nb_values ? values : &no_value);
}

/** Log all parameters (in messages of at most 32 values) */
static void ekf2_log_params(uint64_t time_us)
{
  for (int i = 0; i < ins_ekf2_params_nb; i += 32) {
    float values[32];
    uint8_t n = 0;
    for (int j = i; j < ins_ekf2_params_nb && n < 32; j++) {
      values[n++] = ins_ekf2_params[j].get(*ekf_params);
    }
    int32_t first = i;
    ekf2_log(EKF2_IN_PARAMS, time_us, 1, &first, n, values);
  }
}

/** Log one parameter changed while running */
static void ekf2_log_param_changed(uint64_t time_us, const char *name)
{
  for (int i = 0; i < ins_ekf2_params_nb; i++) {
    if (!strcmp(ins_ekf2_params[i].name, name)) {
      int32_t index = i;
      float value = ins_ekf2_params[i].get(*ekf_params);
      ekf2_log(EKF2_IN_PARAMS, time_us, 1, &index, 1, &value);
      return;
    }
  }
}

static void ekf2_log_origin_set(uint64_t time_us, double lat, double lon, float alt)
{
  if (ekf2_log_state == EKF2_LOG_WAITING) {
    ekf2_log_origin.lat = lat;
    ekf2_log_origin.lon = lon;
    ekf2_log_origin.alt = alt;
    ekf2_log_origin.set = true;
    return;
  }
  int32_t ints[2] = {(int32_t)lround(lat * 1e7), (int32_t)lround(lon * 1e7)};
  ekf2_log(EKF2_IN_ORIGIN, time_us, 2, ints, 1, &alt);
}

/** Start logging when the log is open, or give up after INS_EKF2_LOG_WAIT */
static void ekf2_log_check_start(void)
{
  if (ekf2_log_state != EKF2_LOG_WAITING) {
    return;
  }
  if (ekf2_log_ready()) {
    ekf2_log_state = EKF2_LOG_ON;
    uint64_t now = ekf2_time_us(get_sys_time_usec());
    ekf2_log_params(now);
    float config[6] = {INS_EKF2_TAU_POS, INS_EKF2_TAU_VEL, INS_EKF2_GPS_YAW_RST,
                       INS_EKF2_RNG_MIN_DIST, INS_EKF2_RNG_MAX_DIST, INS_EKF2_OF_MAX_RATE};
    ekf2_log(EKF2_IN_CONFIG, now, 0, NULL, 6, config);
    if (ekf2_log_origin.set) {
      ekf2_log_origin_set(now, ekf2_log_origin.lat, ekf2_log_origin.lon, ekf2_log_origin.alt);
    }
  } else if (get_sys_time_float() > INS_EKF2_LOG_WAIT) {
    ekf2_log_state = EKF2_LOG_OFF;
  }
}

/** The EKF gets no input while waiting for the log */
static inline bool ekf2_input_enabled(void) { return ekf2_log_state != EKF2_LOG_WAITING; }

static void ekf2_log_output(uint64_t time_us)
{
#if INS_EKF2_LOG_OUTPUT_DIV
  static uint16_t count = 0;
  if (++count < INS_EKF2_LOG_OUTPUT_DIV) {
    return;
  }
  count = 0;
  const Vector3f pos{ekf.getPosition()};
  const Vector3f vel{ekf.getVelocity()};
  const Quatf q{ekf.getQuaternion()};
  float values[10] = {pos(0), pos(1), pos(2), vel(0), vel(1), vel(2), q(0), q(1), q(2), q(3)};
  ekf2_log(EKF2_IN_OUTPUT, time_us, 0, NULL, 10, values);
#else
  (void)time_us;
#endif
}

#else /* INS_EKF2_LOG_INPUTS */
#define ekf2_log(...) {}
#define ekf2_log_param_changed(...) {}
#define ekf2_log_origin_set(...) {}
#define ekf2_log_check_start() {}
#define ekf2_log_output(...) {}
static inline bool ekf2_input_enabled(void) { return true; }
#endif /* INS_EKF2_LOG_INPUTS */

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"

static void send_ins(struct transport_tx *trans, struct link_device *dev)
{
  struct NedCoor_i pos, speed, accel;

  // Get it from the EKF
  const Vector3f pos_f{ekf.getPosition()};
  const Vector3f speed_f{ekf.getVelocity()};

  // Convert to integer
  pos.x = POS_BFP_OF_REAL(pos_f(0));
  pos.y = POS_BFP_OF_REAL(pos_f(1));
  pos.z = POS_BFP_OF_REAL(pos_f(2));
  speed.x = SPEED_BFP_OF_REAL(speed_f(0));
  speed.y = SPEED_BFP_OF_REAL(speed_f(1));
  speed.z = SPEED_BFP_OF_REAL(speed_f(2));
  accel.x = ACCEL_BFP_OF_REAL(ekf2.accel_ned.x);
  accel.y = ACCEL_BFP_OF_REAL(ekf2.accel_ned.y);
  accel.z = ACCEL_BFP_OF_REAL(ekf2.accel_ned.z);

  // Send the message
  pprz_msg_send_INS(trans, dev, AC_ID,
                    &pos.x, &pos.y, &pos.z,
                    &speed.x, &speed.y, &speed.z,
                    &accel.x, &accel.y, &accel.z);
}

static void send_ins_z(struct transport_tx *trans, struct link_device *dev)
{
  float baro_z = 0.0f;
  int32_t pos_z, speed_z, accel_z;

  // Get it from the EKF
  const Vector3f pos_f{ekf.getPosition()};
  const Vector3f speed_f{ekf.getVelocity()};

  // Convert to integer
  pos_z = POS_BFP_OF_REAL(pos_f(2));
  speed_z = SPEED_BFP_OF_REAL(speed_f(2));
  accel_z = ACCEL_BFP_OF_REAL(ekf2.accel_ned.z);

  // Send the message
  pprz_msg_send_INS_Z(trans, dev, AC_ID,
                      &baro_z, &pos_z, &speed_z, &accel_z);
}

static void send_ins_ref(struct transport_tx *trans, struct link_device *dev)
{
  float qfe = 101325.0; //TODO: this is qnh not qfe?
  if (ekf2.ltp_stamp > 0)
    pprz_msg_send_INS_REF(trans, dev, AC_ID,
                          &ekf2.ltp_def.ecef.x, &ekf2.ltp_def.ecef.y, &ekf2.ltp_def.ecef.z,
                          &ekf2.ltp_def.lla.lat, &ekf2.ltp_def.lla.lon, &ekf2.ltp_def.lla.alt,
                          &ekf2.ltp_def.hmsl, &qfe);
}

/** Innovation test ratio, 0 when not available */
static float test_ratio(float ratio)
{
  return PX4_ISFINITE(ratio) ? ratio : 0.f;
}

static void send_ins_ekf2(struct transport_tx *trans, struct link_device *dev)
{
  uint32_t control_mode = ekf.control_status().value; // lower 32 bits of the status flags
  uint16_t filter_fault_status = ekf.fault_status().value;
  uint16_t gps_check_status = gnss_checks.getStrictFailFlags();
  uint16_t soln_status = ekf.get_ekf_soln_status();

  // Innovation test ratios, a bit is set in innov_test_status when the test fails (ratio > 1)
  float mag = test_ratio(ekf.getHeadingInnovationTestRatio());
  float vel = test_ratio(math::max(test_ratio(ekf.getHorizontalVelocityInnovationTestRatio()),
                                   test_ratio(ekf.getVerticalVelocityInnovationTestRatio())));
  float pos = test_ratio(ekf.getHorizontalPositionInnovationTestRatio());
  float hgt = test_ratio(ekf.getVerticalPositionInnovationTestRatio());
  float tas = test_ratio(ekf.getAirspeedInnovationTestRatio());
  float hagl = test_ratio(ekf.getHeightAboveGroundInnovationTestRatio());
  float beta = test_ratio(ekf.getSyntheticSideslipInnovationTestRatio());
  float flow = test_ratio(math::max(test_ratio(ekf.aid_src_optical_flow().test_ratio[0]),
                                    test_ratio(ekf.aid_src_optical_flow().test_ratio[1])));
  const float ratios[] = {mag, vel, pos, hgt, tas, hagl, flow, beta};
  uint16_t innov_test_status = 0;
  for (uint8_t i = 0; i < sizeof(ratios) / sizeof(ratios[0]); i++) {
    if (ratios[i] > 1.f) {
      innov_test_status |= (1 << i);
    }
  }

  float mag_decl = 0.0f;
  ekf.get_mag_decl_deg(mag_decl);

  uint8_t terrain_valid = ekf.isTerrainEstimateValid() ? 1 : 0;
  uint8_t dead_reckoning = ekf.control_status_flags().inertial_dead_reckoning ? 1 : 0;

  pprz_msg_send_INS_EKF2(trans, dev, AC_ID,
                         &control_mode, &filter_fault_status, &gps_check_status, &soln_status,
                         &innov_test_status, &mag, &vel, &pos, &hgt, &tas, &hagl, &flow, &beta,
                         &mag_decl, &terrain_valid, &dead_reckoning);
}

static void send_ins_ekf2_ext(struct transport_tx *trans, struct link_device *dev)
{
  // GNSS drift on the ground, as computed by the GNSS checks
  float gps_drift[3] = {
    gnss_checks.horizontal_position_drift_rate_m_s(),
    gnss_checks.vertical_position_drift_rate_m_s(),
    gnss_checks.filtered_horizontal_velocity_m_s()
  };
  uint8_t gps_blocked = !PX4_ISFINITE(gps_drift[0]);

  // Upper 32 bits of the control status (the lower ones are in INS_EKF2)
  uint32_t control_mode_upper = (uint32_t)(ekf.control_status().value >> 32);

  // Estimated accuracies
  float pos_acc_h, pos_acc_v, vel_acc_h, vel_acc_v;
  ekf.get_ekf_gpos_accuracy(&pos_acc_h, &pos_acc_v);
  ekf.get_ekf_vel_accuracy(&vel_acc_h, &vel_acc_v);

  // Height above ground and height sensor biases
  float hagl = ekf.isTerrainEstimateValid() ? ekf.getHagl() : NAN;
  float baro_bias = ekf.getBaroBiasEstimatorStatus().bias;
  float gnss_hgt_bias = ekf.getGpsHgtBiasEstimatorStatus().bias;

  // EKF-GSF emergency yaw estimate (independent of the magnetometer)
  float yaw_gsf = NAN, yaw_gsf_var = NAN;
  float gsf_yaw[N_MODELS_EKFGSF], gsf_innov_vn[N_MODELS_EKFGSF], gsf_innov_ve[N_MODELS_EKFGSF], gsf_weight[N_MODELS_EKFGSF];
  if (!ekf.getDataEKFGSF(&yaw_gsf, &yaw_gsf_var, gsf_yaw, gsf_innov_vn, gsf_innov_ve, gsf_weight)) {
    yaw_gsf = NAN;
    yaw_gsf_var = NAN;
  }
  float yaw_gsf_std = (PX4_ISFINITE(yaw_gsf_var) && yaw_gsf_var >= 0.f) ? sqrtf(yaw_gsf_var) : NAN;

  // Magnetometer checks against the world magnetic model
  float mag_inc, mag_inc_ref, mag_strength, mag_strength_ref;
  ekf.get_mag_checks(mag_inc, mag_inc_ref, mag_strength, mag_strength_ref);

  pprz_msg_send_INS_EKF2_EXT(trans, dev, AC_ID,
                             &gps_drift[0], &gps_drift[1], &gps_drift[2], &gps_blocked,
                             &control_mode_upper,
                             &pos_acc_h, &pos_acc_v, &vel_acc_h, &vel_acc_v,
                             &hagl, &baro_bias, &gnss_hgt_bias,
                             &yaw_gsf, &yaw_gsf_std,
                             &mag_inc, &mag_inc_ref, &mag_strength, &mag_strength_ref);
}

static void send_filter_status(struct transport_tx *trans, struct link_device *dev)
{
  uint8_t ahrs_ekf2_id = AHRS_COMP_ID_EKF2;
  const auto &flags = ekf.control_status_flags();
  uint32_t filter_fault_status = ekf.fault_status().value;
  uint16_t filter_fault_status_16 = filter_fault_status; //FIXME
  uint8_t mde = 0;

  // Check the alignment and if GPS is fused
  if (flags.tilt_align && flags.yaw_align && (flags.gnss_pos || flags.ev_pos)) {
    mde = 3;
  } else if (flags.tilt_align && flags.yaw_align) {
    mde = 4;
  } else {
    mde = 2;
  }

  // Check if there is a covariance error
  if (filter_fault_status) {
    mde = 6;
  }

  pprz_msg_send_STATE_FILTER_STATUS(trans, dev, AC_ID, &ahrs_ekf2_id, &mde, &filter_fault_status_16);
}

static void send_ahrs_bias(struct transport_tx *trans, struct link_device *dev)
{
  Vector3f accel_bias = ekf.getAccelBias();
  Vector3f gyro_bias = ekf.getGyroBias();
  Vector3f mag_bias = ekf.getMagBias();

  pprz_msg_send_AHRS_BIAS(trans, dev, AC_ID, &accel_bias(0), &accel_bias(1), &accel_bias(2),
                          &gyro_bias(0), &gyro_bias(1), &gyro_bias(2), &mag_bias(0), &mag_bias(1), &mag_bias(2));
}

static void send_ahrs_quat(struct transport_tx *trans, struct link_device *dev)
{
  struct Int32Quat ltp_to_body_quat;
  const Quatf att_q{ekf.getQuaternion()};
  ltp_to_body_quat.qi = QUAT1_BFP_OF_REAL(att_q(0));
  ltp_to_body_quat.qx = QUAT1_BFP_OF_REAL(att_q(1));
  ltp_to_body_quat.qy = QUAT1_BFP_OF_REAL(att_q(2));
  ltp_to_body_quat.qz = QUAT1_BFP_OF_REAL(att_q(3));
  struct Int32Quat *quat = stateGetNedToBodyQuat_i();
  float foo = 0.f;
  uint8_t ahrs_id = 1; // generic
  pprz_msg_send_AHRS_QUAT_INT(trans, dev, AC_ID,
                              &foo,
                              &ltp_to_body_quat.qi,
                              &ltp_to_body_quat.qx,
                              &ltp_to_body_quat.qy,
                              &ltp_to_body_quat.qz,
                              &(quat->qi),
                              &(quat->qx),
                              &(quat->qy),
                              &(quat->qz),
                              &ahrs_id);
}


static void send_external_pose_down(struct transport_tx *trans, struct link_device *dev)
{
  if (sample_ev.time_us == 0) {
    return;
  }
  float sample_temp_ev[11];
  sample_temp_ev[0]  = (float) sample_ev.time_us;
  sample_temp_ev[1]  = sample_ev.pos(0) ;
  sample_temp_ev[2]  = sample_ev.pos(1) ;
  sample_temp_ev[3]  = sample_ev.pos(2) ;
  sample_temp_ev[4]  = sample_ev.vel(0) ;
  sample_temp_ev[5]  = sample_ev.vel(1) ;
  sample_temp_ev[6]  = sample_ev.vel(2) ;
  sample_temp_ev[7]  = sample_ev.quat(0);
  sample_temp_ev[8]  = sample_ev.quat(1);
  sample_temp_ev[9]  = sample_ev.quat(2);
  sample_temp_ev[10] = sample_ev.quat(3);
  pprz_msg_send_EXTERNAL_POSE_DOWN(trans, dev, AC_ID,
                                   &sample_temp_ev[0],
                                   &sample_temp_ev[1],
                                   &sample_temp_ev[2],
                                   &sample_temp_ev[3],
                                   &sample_temp_ev[4],
                                   &sample_temp_ev[5],
                                   &sample_temp_ev[6],
                                   &sample_temp_ev[7],
                                   &sample_temp_ev[8],
                                   &sample_temp_ev[9],
                                   &sample_temp_ev[10]);
}
#endif

/*
 * EKF events and status changes as text (INFO_MSG) to the GCS and the flight recorder
 */
#ifndef INS_EKF2_EVENT_MSGS
#define INS_EKF2_EVENT_MSGS TRUE
#endif

/** Send all the EKF events to the GCS, not only the important ones (alignment, dead reckoning, faults).
 *  All events are always written to the flight recorder. Can be changed from the GCS. */
#ifndef INS_EKF2_EVENTS_ALL
#define INS_EKF2_EVENTS_ALL FALSE
#endif
bool ins_ekf2_events_all = INS_EKF2_EVENTS_ALL;

/** Minimum time between two messages about the same status, so a flickering status can't flood the link [s] */
#ifndef INS_EKF2_EVENT_HOLDOFF
#define INS_EKF2_EVENT_HOLDOFF 5.f
#endif

#if INS_EKF2_EVENT_MSGS
#include "modules/datalink/downlink.h"
#if FLIGHTRECORDER_SDLOG
#include "modules/loggers/pprzlog_tp.h"
#include "modules/loggers/flight_recorder.h"
#endif

/** Text of a status bit when it is set and cleared (NULL: not reported) */
struct ekf2_status_text {
  uint8_t bit;
  const char *on;
  const char *off;
  bool important;   ///< Sent to the GCS (else only with ins_ekf2_events_all), always to the flight recorder
};

/** Control status bits (filter_control_status_u) */
static const struct ekf2_status_text ekf2_control_texts[] = {
  {0,  "tilt aligned", NULL, true},
  {1,  "yaw aligned", "yaw alignment lost", true},
  {2,  "GNSS pos fusion on", "GNSS pos fusion off", false},
  {44, "GNSS vel fusion on", "GNSS vel fusion off", false},
  {11, "GNSS hgt fusion on", "GNSS hgt fusion off", false},
  {22, "GNSS yaw fusion on", "GNSS yaw fusion off", false},
  {9,  "baro hgt fusion on", "baro hgt fusion off", false},
  {10, "range hgt fusion on", "range hgt fusion off", false},
  {3,  "flow fusion on", "flow fusion off", false},
  {12, "EV pos fusion on", "EV pos fusion off", false},
  {24, "EV vel fusion on", "EV vel fusion off", false},
  {13, "EV yaw fusion on", "EV yaw fusion off", false},
  {14, "EV hgt fusion on", "EV hgt fusion off", false},
  {4,  "mag hdg fusion on", "mag hdg fusion off", false},
  {5,  "mag 3D fusion on", "mag 3D fusion off", false},
  {19, "airspeed fusion on", "airspeed fusion off", false},
  {15, "sideslip fusion on", "sideslip fusion off", false},
  {16, "mag field disturbed", "mag field ok", false},
  {18, "mag fault", "mag fault cleared", true},
  {45, "GNSS fault", "GNSS fault cleared", true},
  {47, "GNSS hgt fault", "GNSS hgt fault cleared", true},
  {27, "GNSS yaw fault", "GNSS yaw fault cleared", true},
  {43, "baro fault", "baro fault cleared", true},
  {28, "range fault", "range fault cleared", true},
  {36, "EV yaw fault", "EV yaw fault cleared", true},
  {29, "dead reckoning", "dead reckoning ended", true},
  {30, "wind dead reckoning", "wind dead reckoning ended", true},
};

/** Fault status bits (fault_status_u), numerical errors */
static const struct ekf2_status_text ekf2_fault_texts[] = {
  {0,  "mag X fusion error", NULL, true},
  {1,  "mag Y fusion error", NULL, true},
  {2,  "mag Z fusion error", NULL, true},
  {3,  "heading fusion error", NULL, true},
  {4,  "mag decl fusion error", NULL, true},
  {5,  "airspeed fusion error", NULL, true},
  {6,  "sideslip fusion error", NULL, true},
  {7,  "flow X fusion error", NULL, true},
  {8,  "flow Y fusion error", NULL, true},
  {10, "bad vertical accel", NULL, true},
  {11, "accel clipping", NULL, true},
};

/** Information events (information_event_status_u), NULL when the control status already reports it
 *  (the fusion started events, reported as "... fusion on") */
static const char *const ekf2_info_texts[] = {
  "GNSS checks passed", "vel reset to GNSS", "vel reset to flow", "vel reset to EV", "vel reset to zero",
  "pos reset to last known", "pos reset to GNSS", "pos reset to EV", NULL,
  NULL, NULL, NULL, "yaw aligned to IMU/GNSS",
  "hgt reset to baro", "hgt reset to GNSS", "hgt reset to range", "hgt reset to EV",
  "pos reset to ext obs", "wind reset to ext obs",
};

/** Important information events (sent to the GCS): GNSS checks passed and the yaw reset to the IMU/GNSS yaw estimate */
#define EKF2_INFO_IMPORTANT ((1UL << 0) | (1UL << 12))

#define EKF2_CONTROL_TEXTS_NB (sizeof(ekf2_control_texts) / sizeof(ekf2_control_texts[0]))
#define EKF2_FAULT_TEXTS_NB (sizeof(ekf2_fault_texts) / sizeof(ekf2_fault_texts[0]))
#define EKF2_INFO_TEXTS_NB (sizeof(ekf2_info_texts) / sizeof(ekf2_info_texts[0]))

static struct {
  uint64_t control;                              ///< last reported control status bits
  uint32_t fault;                                ///< last reported fault status bits
  float control_time[EKF2_CONTROL_TEXTS_NB];     ///< time of the last message per control bit
  float fault_time[EKF2_FAULT_TEXTS_NB];         ///< time of the last message per fault bit
  float info_time[EKF2_INFO_TEXTS_NB];           ///< time of the last message per information event
  float last_check;
  struct {
    char text[120];
    uint8_t len;
  } gcs, log;                                    ///< messages for the GCS and the flight recorder
} ekf2_events;

static void ekf2_event_send(void)
{
#if defined SITL
  if (ekf2_events.log.len > 0) {
    printf("%s\n", ekf2_events.log.text);
  }
#endif
#if DOWNLINK
  if (ekf2_events.gcs.len > 0) {
    DOWNLINK_SEND_INFO_MSG(DefaultChannel, DefaultDevice, ekf2_events.gcs.len, ekf2_events.gcs.text);
  }
#endif
#if FLIGHTRECORDER_SDLOG
  if (ekf2_events.log.len > 0 && flightRecorderLogFile != -1) {
    pprz_msg_send_INFO_MSG(&pprzlog_tp.trans_tx, &flightrecorder_sdlog.device, AC_ID, ekf2_events.log.len, ekf2_events.log.text);
  }
#endif
  ekf2_events.gcs.len = 0;
  ekf2_events.log.len = 0;
}

/** Add a text to a message */
static void ekf2_event_append(char *msg, uint8_t *len, size_t size, const char *text)
{
  int n = snprintf(msg + *len, size - *len, *len == 0 ? "EKF2: %s" : ", %s", text);
  if (n > 0) {
    *len = Min(*len + n, (int)size - 1);
  }
}

/** Add a text to the flight recorder message, and to the GCS message when important (or all events are sent),
 *  the messages are sent when full or at the end of the check */
static void ekf2_event_add(const char *text, bool important)
{
  size_t tlen = strlen(text);
  if ((ekf2_events.log.len > 0 && ekf2_events.log.len + 2 + tlen >= sizeof(ekf2_events.log.text)) ||
      (ekf2_events.gcs.len > 0 && ekf2_events.gcs.len + 2 + tlen >= sizeof(ekf2_events.gcs.text))) {
    ekf2_event_send();
  }
  ekf2_event_append(ekf2_events.log.text, &ekf2_events.log.len, sizeof(ekf2_events.log.text), text);
  if (important || ins_ekf2_events_all) {
    ekf2_event_append(ekf2_events.gcs.text, &ekf2_events.gcs.len, sizeof(ekf2_events.gcs.text), text);
  }
}

/** Report the changed status bits, at most once per INS_EKF2_EVENT_HOLDOFF per bit */
template<typename T>
static void ekf2_event_bits(const struct ekf2_status_text *texts, uint8_t nb, float *times, T &reported, T current, float now)
{
  for (uint8_t i = 0; i < nb; i++) {
    T mask = ((T)1) << texts[i].bit;
    if ((current & mask) == (reported & mask) || (times[i] > 0.f && now - times[i] < INS_EKF2_EVENT_HOLDOFF)) {
      continue;
    }
    const char *text = (current & mask) ? texts[i].on : texts[i].off;
    if (text != NULL) {
      ekf2_event_add(text, texts[i].important);
      times[i] = now;
    }
    reported = (reported & ~mask) | (current & mask);
  }
}

/** Check the EKF events and status changes (twice per second) */
static void ins_ekf2_check_events(void)
{
  float now = get_sys_time_float();
  if (now - ekf2_events.last_check < 0.5f) {
    return;
  }
  ekf2_events.last_check = now;

  // Information events (e.g. the resets repeated without aiding), at most once per INS_EKF2_EVENT_HOLDOFF per event
  uint32_t info = ekf.information_event_status().value;
  ekf.clear_information_events();
  for (uint8_t i = 0; i < EKF2_INFO_TEXTS_NB; i++) {
    float *time = &ekf2_events.info_time[i];
    if ((info & (1UL << i)) && ekf2_info_texts[i] != NULL && (*time <= 0.f || now - *time >= INS_EKF2_EVENT_HOLDOFF)) {
      ekf2_event_add(ekf2_info_texts[i], (EKF2_INFO_IMPORTANT & (1UL << i)) != 0);
      *time = now;
    }
  }
  ekf2_event_bits<uint64_t>(ekf2_control_texts, EKF2_CONTROL_TEXTS_NB, ekf2_events.control_time,
                            ekf2_events.control, ekf.control_status().value, now);
  ekf2_event_bits<uint32_t>(ekf2_fault_texts, EKF2_FAULT_TEXTS_NB, ekf2_events.fault_time,
                            ekf2_events.fault, ekf.fault_status().value, now);
  ekf2_event_send();
}
#else
#define ins_ekf2_check_events() {}
#endif /* INS_EKF2_EVENT_MSGS */

/*
 * Preflight check: the EKF is aligned, without faults, and uses the configured position source
 */
#if PREFLIGHT_CHECKS
#include "modules/checks/preflight_checks.h"

/** Require the configured position source (GNSS or external vision) to be used before takeoff */
#ifndef INS_EKF2_PREFLIGHT_POS
#define INS_EKF2_PREFLIGHT_POS TRUE
#endif

/** Time constant of the low-pass filter of the innovation test ratios for the preflight check (s),
 *  so a single outlier doesn't block arming (as PX4) */
#ifndef INS_EKF2_PREFLIGHT_INNOV_TAU
#define INS_EKF2_PREFLIGHT_INNOV_TAU 1.f
#endif

static struct preflight_check_t ins_ekf2_pfc;

/** Innovation test ratios checked before takeoff */
#define EKF2_PREFLIGHT_INNOV_NB 4
static const char *const ekf2_preflight_innov_names[EKF2_PREFLIGHT_INNOV_NB] = {"heading", "velocity", "position", "height"};
static struct {
  float ratio[EKF2_PREFLIGHT_INNOV_NB];   ///< Filtered innovation test ratios, NAN when not available
  float last_time;                        ///< Last filter update (s)
} ekf2_preflight;

/** Low-pass filter the innovation test ratios, after each EKF update */
static void ins_ekf2_preflight_filter(void)
{
  float now = get_sys_time_float();
  float dt = now - ekf2_preflight.last_time;
  ekf2_preflight.last_time = now;
  const float ratio[EKF2_PREFLIGHT_INNOV_NB] = {
    ekf.getHeadingInnovationTestRatio(),
    math::max(ekf.getHorizontalVelocityInnovationTestRatio(), ekf.getVerticalVelocityInnovationTestRatio()),
    ekf.getHorizontalPositionInnovationTestRatio(),
    ekf.getVerticalPositionInnovationTestRatio()
  };
  float alpha = math::constrain(dt / (INS_EKF2_PREFLIGHT_INNOV_TAU + dt), 0.f, 1.f);
  for (uint8_t i = 0; i < EKF2_PREFLIGHT_INNOV_NB; i++) {
    if (!PX4_ISFINITE(ratio[i])) {
      ekf2_preflight.ratio[i] = NAN;
    } else if (!PX4_ISFINITE(ekf2_preflight.ratio[i])) {
      ekf2_preflight.ratio[i] = ratio[i];
    } else {
      ekf2_preflight.ratio[i] += alpha * (ratio[i] - ekf2_preflight.ratio[i]);
    }
  }
}

static void ins_ekf2_preflight(struct preflight_result_t *result)
{
  const auto &flags = ekf.control_status_flags();
  uint16_t fail_cnt = result->fail_cnt;

  if (!flags.tilt_align) {
    preflight_error(result, "EKF2 attitude not aligned");
  }
  if (!flags.yaw_align) {
    preflight_error(result, "EKF2 heading not aligned");
  }
  if (ekf.fault_status().value != 0) {
    preflight_error(result, "EKF2 numerical fault 0x%x", (unsigned int)ekf.fault_status().value);
  }
  if (flags.mag_fault || flags.gnss_fault || flags.baro_fault || flags.gnss_hgt_fault || flags.gnss_yaw_fault) {
    preflight_error(result, "EKF2 sensor fault (mag %d, GNSS %d, baro %d, GNSS hgt %d, GNSS yaw %d)",
                    flags.mag_fault, flags.gnss_fault, flags.baro_fault, flags.gnss_hgt_fault, flags.gnss_yaw_fault);
  }
  if (flags.inertial_dead_reckoning) {
    preflight_error(result, "EKF2 dead reckoning");
  }

#if INS_EKF2_PREFLIGHT_POS
  const int32_t gnss_pos = static_cast<int32_t>(GnssCtrl::HPOS) | static_cast<int32_t>(GnssCtrl::VEL);
  if ((ekf_params->ekf2_gps_ctrl & gnss_pos) && !(flags.gnss_pos || flags.gnss_vel)) {
    static const char *const names[] = {"nsats", "pdop", "hacc", "vacc", "sacc", "hdrift", "vdrift", "hspeed",
                                        "vspeed", "spoofed", "fix", "jammed"
                                       };
    char failed[80] = "";
    uint16_t flags_fail = gnss_checks.getStrictFailFlags();
    for (uint8_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
      if (flags_fail & (1 << i)) {
        size_t l = strlen(failed);
        snprintf(failed + l, sizeof(failed) - l, "%s%s", l ? "," : "", names[i]);
      }
    }
    preflight_error(result, "EKF2 not using GNSS (failed: %s)", failed[0] ? failed : "no data");
  }
  const int32_t ev_pos = static_cast<int32_t>(EvCtrl::HPOS) | static_cast<int32_t>(EvCtrl::VEL);
  if ((ekf_params->ekf2_ev_ctrl & ev_pos) && !(flags.ev_pos || flags.ev_vel)) {
    preflight_error(result, "EKF2 not using external vision");
  }
#endif

  // Filtered innovation test ratios above 1 mean the measurements are rejected
  for (uint8_t i = 0; i < EKF2_PREFLIGHT_INNOV_NB; i++) {
    if (PX4_ISFINITE(ekf2_preflight.ratio[i]) && ekf2_preflight.ratio[i] > 1.f) {
      preflight_error(result, "EKF2 %s innovation too high (%.1f)", ekf2_preflight_innov_names[i], ekf2_preflight.ratio[i]);
    }
  }

  if (flags.mag_field_disturbed) {
    preflight_warning(result, "EKF2 mag field disturbed");
  }
  if (result->fail_cnt == fail_cnt) {
    preflight_success(result, "EKF2 ok");
  }
}
#else
#define ins_ekf2_preflight_filter() {}
#endif /* PREFLIGHT_CHECKS */

/* Initialize the EKF */
void ins_ekf2_init(void)
{
  /* Get the ekf parameters, all with the PX4 defaults or the airframe values */
  ekf_params = ekf.getParamHandle();
  ins_ekf2_set_px4_params(ekf_params);

  /* The observation buffers must also hold the GNSS and external vision delays */
  ekf_params->ekf2_delay_max = math::max((float)INS_EKF2_DELAY_MAX,
                                         math::max((float)INS_EKF2_GPS_DELAY, ekf_params->ekf2_ev_delay));
  ekf2_ev_sync = {};

  ekf_params->ekf2_baro_ctrl = INS_EKF2_BARO_CTRL;

  /* Output predictor, as in the PX4 EKF2 module */
  ekf.output_predictor().set_imu_offset(ekf_params->imu_pos_body);
  ekf.output_predictor().set_pos_correction_tc(INS_EKF2_TAU_POS);
  ekf.output_predictor().set_vel_correction_tc(INS_EKF2_TAU_VEL);
  ekf.set_gnss_yaw_reset_wait(INS_EKF2_GPS_YAW_RST * 1000000);

  /* Enable all sensors, which ones are used follows from the parameters above */
  FusionControl *fc = ekf.getFusionControlHandle();
  fc->gps.enabled = true;
  fc->of.enabled = true;
  fc->ev.enabled = true;
  fc->baro.enabled = true;
  fc->rng.enabled = true;
  fc->mag.enabled = true;
  fc->aspd.enabled = true;
  ekf.updateParameters();

  /* GNSS checks before the GNSS data is used, as the PX4 GNSS_* parameters */
  GnssChecks::Params checks_params{};
  checks_params.check_mask = INS_EKF2_GNSS_CHECK;
  checks_params.req_nsats = INS_EKF2_GNSS_REQ_NSATS;
  checks_params.req_pdop = INS_EKF2_GNSS_REQ_PDOP;
  checks_params.req_eph = INS_EKF2_GNSS_REQ_EPH;
  checks_params.req_epv = INS_EKF2_GNSS_REQ_EPV;
  checks_params.req_sacc = INS_EKF2_GNSS_REQ_SACC;
  checks_params.req_hdrift = INS_EKF2_GNSS_REQ_HDRIFT;
  checks_params.req_vdrift = INS_EKF2_GNSS_REQ_VDRIFT;
  checks_params.req_fix = INS_EKF2_GNSS_REQ_FIX;
  checks_params.min_health_time_us = INS_EKF2_GNSS_REQ_TIME * 1000000;
  gnss_checks.setParams(checks_params);

  /* Initialize struct */
  ekf2.ltp_stamp = 0;
  ekf2.flow_stamp = 0;
  ekf2.gyro_valid = false;
  ekf2.accel_valid = false;
  ekf2.got_imu_data = false;
  ekf2.quat_reset_counter = 0;
  ekf2.temp = 20.0f; // Default temperature of 20 degrees celcius
  ekf2.in_air = false;
  ekf2.gnss_vacc = INFINITY;
  ekf2.gnss_vacc_ok_time = 0;
  ekf2.armed = false;
  ekf2.fixed_wing = false;
  ekf2.air_density = PPRZ_ISA_AIR_DENSITY;
  /* Field strength of the world magnetic model at the flight plan origin, for a magnetometer without
   * the strength where it was calibrated (strength in IMU_MAG_CALIB) */
  ekf2.mag_scale = 0.4f;
#if USE_INS_NAV_INIT
  float strength = get_mag_strength_gauss(NAV_LAT0 * 1e-7f, NAV_LON0 * 1e-7f);
  if (PX4_ISFINITE(strength) && strength > 0.1f && strength < 1.f) {
    ekf2.mag_scale = strength;
  }
#endif
  ekf2.system_flags_time = 0;
  FLOAT_VECT3_ZERO(ekf2.accel_ned);

  /* Initialize the range sensor limits */
  ekf.set_rangefinder_limits(INS_EKF2_RNG_MIN_DIST, INS_EKF2_RNG_MAX_DIST);

  /* Initialize the flow sensor limits */
  ekf.set_optical_flow_limits(INS_EKF2_OF_MAX_RATE, INS_EKF2_RNG_MIN_DIST, INS_EKF2_RNG_MAX_DIST);

  // Don't send external vision data by default
  sample_ev.time_us = 0;

  /* Initialize the origin from flight plan */
#if USE_INS_NAV_INIT
  ekf2_log_origin_set(ekf2_time_us(get_sys_time_usec()), NAV_LAT0 * 1e-7, NAV_LON0 * 1e-7, (NAV_ALT0) * 1e-3);
  if (ekf.setEkfGlobalOrigin(NAV_LAT0 * 1e-7, NAV_LON0 * 1e-7, (NAV_ALT0) * 1e-3)) { // EKF2 works HMSL
    struct LlaCoor_i llh_nav0; /* Height above the ellipsoid */
    llh_nav0.lat = NAV_LAT0;
    llh_nav0.lon = NAV_LON0;
    /* NAV_ALT0 = ground alt above msl, NAV_MSL0 = geoid-height (msl) over ellipsoid */
    llh_nav0.alt = NAV_ALT0 + NAV_MSL0; // in millimeters above WGS84 reference ellipsoid

    ltp_def_from_lla_i(&ekf2.ltp_def, &llh_nav0);
    ekf2.ltp_def.hmsl = NAV_ALT0;
    stateSetLocalOrigin_i(MODULE_INS_EKF2_ID, &ekf2.ltp_def);

    /* update local ENU coordinates of global waypoints */
    waypoints_localize_all();

    ekf2.ltp_stamp = 1;
  }
#endif

#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_INS, send_ins);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_INS_Z, send_ins_z);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_INS_REF, send_ins_ref);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_INS_EKF2, send_ins_ekf2);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_INS_EKF2_EXT, send_ins_ekf2_ext);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_STATE_FILTER_STATUS, send_filter_status);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_AHRS_BIAS, send_ahrs_bias);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_AHRS_QUAT_INT, send_ahrs_quat);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_EXTERNAL_POSE_DOWN, send_external_pose_down);
#endif

  /*
   * Subscribe to scaled IMU measurements and attach callbacks
   */
  AbiBindMsgBARO_ABS(INS_EKF2_BARO_ID, &baro_ev, baro_cb);
  AbiBindMsgTEMPERATURE(INS_EKF2_TEMPERATURE_ID, &temperature_ev, temperature_cb);
  AbiBindMsgAGL(INS_EKF2_AGL_ID, &agl_ev, agl_cb);
  AbiBindMsgIMU_GYRO_INT(INS_EKF2_GYRO_ID, &gyro_int_ev, gyro_int_cb);
  AbiBindMsgIMU_ACCEL_INT(INS_EKF2_ACCEL_ID, &accel_int_ev, accel_int_cb);
  AbiBindMsgIMU_MAG(INS_EKF2_MAG_ID, &mag_ev, mag_cb);
  AbiBindMsgGPS(INS_EKF2_GPS_ID, &gps_ev, gps_cb);
  AbiBindMsgRELPOS(INS_EKF2_RELPOS_ID, &relpos_ev, relpos_cb);
  AbiBindMsgOPTICAL_FLOW(INS_EKF2_OF_ID, &optical_flow_ev, optical_flow_cb);
  AbiBindMsgAIRSPEED(INS_EKF2_AIRSPEED_ID, &airspeed_ev, airspeed_cb);
  AbiBindMsgINS_RESET(ABI_BROADCAST, &reset_ev, reset_cb);

#if PREFLIGHT_CHECKS
  for (uint8_t i = 0; i < EKF2_PREFLIGHT_INNOV_NB; i++) {
    ekf2_preflight.ratio[i] = NAN;
  }
  preflight_check_register(&ins_ekf2_pfc, ins_ekf2_preflight);
#endif
}

static void reset_ref(void)
{
#if USE_GPS
  if (GpsFixValid()) {
    struct LlaCoor_i lla_pos = lla_int_from_gps(&gps);
    ekf2_log_origin_set(ekf2_time_us(get_sys_time_usec()), lla_pos.lat * 1e-7, lla_pos.lon * 1e-7, gps.hmsl * 1e-3);
    if (ekf.setEkfGlobalOrigin(lla_pos.lat * 1e-7, lla_pos.lon * 1e-7, gps.hmsl * 1e-3)) {
      ltp_def_from_lla_i(&ekf2.ltp_def, &lla_pos);
      ekf2.ltp_def.hmsl = gps.hmsl;
      stateSetLocalOrigin_i(MODULE_INS_EKF2_ID, &ekf2.ltp_def);
    }
  }
#endif
}

static void reset_vertical_ref(void)
{
#if USE_GPS
  if (GpsFixValid()) {
    struct LlaCoor_i lla_pos = lla_int_from_gps(&gps);
    struct LlaCoor_i lla = {
      .lat = stateGetLlaOrigin_i().lat,
      .lon = stateGetLlaOrigin_i().lon,
      .alt = lla_pos.alt
    };
    ekf2_log_origin_set(ekf2_time_us(get_sys_time_usec()), lla.lat * 1e-7, lla.lon * 1e-7, gps.hmsl * 1e-3);
    if (ekf.setEkfGlobalOrigin(lla.lat * 1e-7, lla.lon * 1e-7, gps.hmsl * 1e-3)) {
      ltp_def_from_lla_i(&ekf2.ltp_def, &lla);
      ekf2.ltp_def.hmsl = gps.hmsl;
      stateSetLocalOrigin_i(MODULE_INS_EKF2_ID, &ekf2.ltp_def);
    }
  }
#endif
}

static void reset_cb(uint8_t sender_id UNUSED, uint8_t flag)
{
  switch (flag) {
    case INS_RESET_REF:
      reset_ref();
      break;
    case INS_RESET_VERTICAL_REF:
      reset_vertical_ref();
      break;
    default:
      // unsupported cases
      break;
  }
}

/** At rest detection from the IMU samples given to the EKF */
static struct {
  Vector3f gyro_avg;      ///< 2 s average of the gyro (rad/s)
  Vector3f accel_avg;     ///< 2 s average of the accelerometer (m/s2)
  float gyro_metric;      ///< Low-passed deviation of the gyro from its average (rad/s)
  float accel_metric;     ///< Low-passed deviation of the accelerometer from its average (m/s2)
  float still_time;       ///< Time below the thresholds (s)
  bool init;
  volatile bool still;    ///< Below the thresholds for INS_EKF2_AT_REST_TIME
  bool at_rest;           ///< Last at rest flag given to the EKF
} ekf2_rest;

static void ins_ekf2_at_rest_update(const imuSample &imu, const Vector3f &gyro_bias)
{
  if (!(imu.delta_ang_dt > 0.f) || !(imu.delta_vel_dt > 0.f)) {
    return;
  }
  const float dt = imu.delta_ang_dt;
  const Vector3f gyro = imu.delta_ang / imu.delta_ang_dt;
  const Vector3f accel = imu.delta_vel / imu.delta_vel_dt;
  const float gyro_thr = INS_EKF2_AT_REST_GYRO * (float)M_PI / 180.f;
  if (!ekf2_rest.init) {
    ekf2_rest.gyro_avg = gyro;
    ekf2_rest.accel_avg = accel;
    ekf2_rest.gyro_metric = 10.f * gyro_thr;
    ekf2_rest.accel_metric = 10.f * INS_EKF2_AT_REST_ACCEL;
    ekf2_rest.init = true;
    return;
  }
  const float alpha_avg = fminf(dt / 2.f, 1.f);
  const float alpha = fminf(dt / 0.5f, 1.f);
  ekf2_rest.gyro_avg += (gyro - ekf2_rest.gyro_avg) * alpha_avg;
  ekf2_rest.accel_avg += (accel - ekf2_rest.accel_avg) * alpha_avg;
  ekf2_rest.gyro_metric += ((gyro - ekf2_rest.gyro_avg).norm() - ekf2_rest.gyro_metric) * alpha;
  ekf2_rest.accel_metric += ((accel - ekf2_rest.accel_avg).norm() - ekf2_rest.accel_metric) * alpha;
  const float rate = (ekf2_rest.gyro_avg - gyro_bias).norm();
  if (ekf2_rest.gyro_metric < gyro_thr && ekf2_rest.accel_metric < INS_EKF2_AT_REST_ACCEL
      && rate < INS_EKF2_AT_REST_RATE * (float)M_PI / 180.f) {
    ekf2_rest.still_time = fminf(ekf2_rest.still_time + dt, INS_EKF2_AT_REST_TIME);
  } else {
    ekf2_rest.still_time = 0.f;
  }
  ekf2_rest.still = (ekf2_rest.still_time >= INS_EKF2_AT_REST_TIME);
}

/** Give the arming, in-air and at rest state to the EKF when it changes, and every second
 *  (the EKF ignores them until it is initialised by the first IMU data) */
static void ins_ekf2_update_system_flags(void)
{
  bool in_air = autopilot_in_flight();
  bool armed = autopilot_get_motors_on();
  // airspeed and sideslip fusion, no ground effect, airspeed for the yaw estimator: always for the fixedwing
  // firmware, in forward flight for hybrids flown with the rotorcraft firmware (e.g. rotwing_state)
  bool fixed_wing = stateIsFixedWingFlight();
  bool at_rest = INS_EKF2_AT_REST_DETECTION && !armed && !in_air && ekf2_rest.still;
  uint64_t now = ekf2_time_us(get_sys_time_usec());
  if (in_air == ekf2.in_air && armed == ekf2.armed && fixed_wing == ekf2.fixed_wing && at_rest == ekf2_rest.at_rest
      && now < ekf2.system_flags_time + 1000000) {
    return;
  }

  systemFlagUpdate flags{};
  flags.time_us = now;
  flags.armed = armed;
  flags.in_air = in_air;
  flags.at_rest = at_rest;
  flags.is_fixed_wing = fixed_wing;
  {
    int32_t bits = (flags.armed << 0) | (flags.at_rest << 1) | (flags.in_air << 2) | (flags.is_fixed_wing << 3)
                   | (flags.gnd_effect << 4) | (flags.constant_pos << 5) | (flags.in_transition << 6);
    ekf2_log(EKF2_IN_FLAGS, flags.time_us, 1, &bits, 0, NULL);
  }
  ekf.setSystemFlagData(flags);

  ekf2.in_air = in_air;
  ekf2.armed = armed;
  ekf2.fixed_wing = fixed_wing;
  ekf2_rest.at_rest = at_rest;
  ekf2.system_flags_time = now;
}

/** Airspeed (equivalent airspeed) to the EKF as true airspeed */
/**
 * The airspeed can come from another thread (e.g. a UAVCAN sensor through air_data, in the CAN receive thread):
 * only keep it here, it is given to the EKF from ins_ekf2_update(), as the other samples.
 */
static struct {
  float eas;                ///< Equivalent airspeed (m/s)
  uint32_t stamp;           ///< Time of the measurement (us)
  volatile bool new_data;   ///< Set last by the callback, cleared once given to the EKF
} ekf2_airspeed;

static void airspeed_cb(uint8_t sender_id, float eas)
{
  if (sender_id == AIRSPEED_WE_QUAD_ID || !PX4_ISFINITE(eas) || eas < 0.f) {
    return;
  }
  ekf2_airspeed.eas = eas;
  ekf2_airspeed.stamp = get_sys_time_usec();
  ekf2_airspeed.new_data = true;
}

/** Give the last airspeed to the EKF, in the thread of the EKF */
static void ins_ekf2_airspeed_update(void)
{
  if (!ekf2_airspeed.new_data) {
    return;
  }
  const float eas = ekf2_airspeed.eas;
  const uint32_t stamp = ekf2_airspeed.stamp;
  ekf2_airspeed.new_data = false;
  if (ekf2.air_density <= 0.f) {
    return;
  }
  airspeedSample sample{};
  sample.time_us = ekf2_time_us(stamp);
  sample.eas2tas = sqrtf(PPRZ_ISA_AIR_DENSITY / ekf2.air_density);
  sample.true_airspeed = eas * sample.eas2tas;
  if (!ekf2_input_enabled()) {
    return;
  }
  {
    float values[2] = {sample.true_airspeed, sample.eas2tas};
    ekf2_log(EKF2_IN_AIRSPEED, sample.time_us, 0, NULL, 2, values);
  }
  ekf.setAirspeedData(sample);
}

/* Update the INS state */
/** Align the altitude to the GNSS height (see INS_EKF2_GNSS_ALT_ALIGN), logged for the replay */
static void ins_ekf2_gnss_alt_align(uint64_t time_us)
{
#if INS_EKF2_GNSS_ALT_ALIGN
  const auto &flags = ekf.control_status_flags();
  if (ekf_params->ekf2_hgt_ref != EKF2_HGT_REF_BARO || !flags.baro_hgt || !flags.gps_hgt || ekf2.armed || ekf2.in_air) {
    return;
  }
  // Once, until another height reset of the EKF (e.g. the barometer restarted, or a new origin)
  static bool aligned = false;
  static uint8_t aligned_reset_count = 0;
  if (aligned && ekf.get_posD_reset_count() == aligned_reset_count) {
    return;
  }
  aligned = false;
  // GNSS height bias (GNSS height - altitude), updated by each fused GNSS sample, with an accurate GNSS height
  // The bias follows the GNSS height with a time constant of a few seconds: only use it after the GNSS
  // vertical accuracy stayed good for INS_EKF2_GNSS_ALT_ALIGN_TIME (not a bias from earlier inaccurate samples)
  // and when the latest GNSS height agrees with it (innovation test passed)
  const auto &bias_status = ekf.getGpsHgtBiasEstimatorStatus();
  const float bias = bias_status.bias;
  if (!(ekf2.gnss_vacc < INS_EKF2_GNSS_ALT_ALIGN_VACC) || ekf2.gnss_vacc_ok_time == 0 ||
      time_us < ekf2.gnss_vacc_ok_time + (uint64_t)(INS_EKF2_GNSS_ALT_ALIGN_TIME * 1e6f) ||
      !(bias_status.innov_test_ratio < 1.f) || !(fabsf(bias) > INS_EKF2_GNSS_ALT_ALIGN_THR)) {
    return;
  }
  const LatLonAlt lla = ekf.getLatLonAlt();
  int32_t ints[2] = {(int32_t)lround(lla.latitude_deg() * 1e7), (int32_t)lround(lla.longitude_deg() * 1e7)};
  float alt = lla.altitude() + bias;
  ekf2_log(EKF2_IN_ALT_RESET, time_us, 2, ints, 1, &alt);
  ekf.resetGlobalPositionTo(ints[0] * 1e-7, ints[1] * 1e-7, alt);
  // The origin altitude at the aligned altitude, so the local height starts at 0 (as a vertical reference reset)
  uint64_t origin_time;
  double origin_lat, origin_lon;
  float origin_alt;
  ekf.getEkfGlobalOrigin(origin_time, origin_lat, origin_lon, origin_alt);
  ekf2_log_origin_set(time_us, origin_lat, origin_lon, alt);
  if (ekf.setEkfGlobalOrigin(origin_lat, origin_lon, alt)) {
    // alt is above MSL (as all EKF2 altitudes), the LTP lla.alt is above the WGS84 ellipsoid
    int32_t geoid_sep = ekf2.ltp_def.lla.alt - ekf2.ltp_def.hmsl; // geoid height over the ellipsoid (mm), unchanged
    struct LlaCoor_i lla_pos = {
      .lat = (int32_t)EM7DEG_OF_DEG(origin_lat),
      .lon = (int32_t)EM7DEG_OF_DEG(origin_lon),
      .alt = (int32_t)MM_OF_M(alt) + geoid_sep
    };
    ltp_def_from_lla_i(&ekf2.ltp_def, &lla_pos);
    ekf2.ltp_def.hmsl = (int32_t)MM_OF_M(alt);
    stateSetLocalOrigin_i(MODULE_INS_EKF2_ID, &ekf2.ltp_def);
    /* update local ENU coordinates of global waypoints */
    waypoints_localize_all();
    ekf2.ltp_stamp = origin_time;
  }
  aligned = true;
  aligned_reset_count = ekf.get_posD_reset_count();
#if INS_EKF2_EVENT_MSGS
  char text[48];
  snprintf(text, sizeof(text), "altitude aligned to GNSS (%+.1f m)", (double)bias);
  ekf2_event_add(text, true);
#endif
#else
  (void)time_us;
#endif
}

void ins_ekf2_update(void)
{
  ekf2_log_check_start();
  if (!ekf2_input_enabled()) {
    return;
  }
  ins_ekf2_update_system_flags();
  ins_ekf2_airspeed_update();

  /* Update the EKF */
  if (ekf2.got_imu_data) {
    // Update the EKF but ignore the response and also copy the faster intermediate filter
    uint64_t update_time = ekf2_time_us(get_sys_time_usec());
    ekf2_log(EKF2_IN_UPDATE, update_time, 0, NULL, 0, NULL);
    ekf.update();
    ins_ekf2_gnss_alt_align(update_time);
    ekf2_log_output(update_time);
    ins_ekf2_check_events();
    ins_ekf2_preflight_filter();

    /* Get the accelerations in NED frame (average since the last update) */
    const Vector3f vel_deriv_f{ekf.getVelocityDerivative()};
    ekf.resetVelocityDerivativeAccumulation();

    // Only publish position after successful alignment
    if (ekf.control_status_flags().tilt_align) {
      /* Get the position */
      const Vector3f pos_f{ekf.getPosition()};
      struct NedCoor_f pos;
      pos.x = pos_f(0);
      pos.y = pos_f(1);
      pos.z = pos_f(2);

      // Publish to the state
      stateSetPositionNed_f(MODULE_INS_EKF2_ID, &pos);

      /* Get the velocity in NED frame */
      const Vector3f vel_f{ekf.getVelocity()};
      struct NedCoor_f speed;
      speed.x = vel_f(0);
      speed.y = vel_f(1);
      speed.z = vel_f(2);

      // Publish to state
      stateSetSpeedNed_f(MODULE_INS_EKF2_ID, &speed);

      ekf2.accel_ned.x = vel_deriv_f(0);
      ekf2.accel_ned.y = vel_deriv_f(1);
      ekf2.accel_ned.z = vel_deriv_f(2);

      // Publish to state
      struct NedCoor_f accel;
      accel.x = ekf2.accel_ned.x;
      accel.y = ekf2.accel_ned.y;
      accel.z = ekf2.accel_ned.z;
      stateSetAccelNed_f(MODULE_INS_EKF2_ID, &accel);

      /* Wind to air_data (which selects the wind of the state), only while it is estimated (airspeed or drag fusion) */
      if (ekf.control_status_flags().wind) {
        const Vector2f wind_f = ekf.getWindVelocity();
        struct FloatVect3 wind = { wind_f(0), wind_f(1), NAN };
        AbiSendMsgWIND_RAW(WIND_EKF2_ID, get_sys_time_usec(), &wind);
      }

      /* Get local origin */
      // Position of local NED origin in GPS / WGS84 frame
      double ekf_origin_lat, ekf_origin_lon;
      float ref_alt;
      struct LlaCoor_i lla_ref;
      uint64_t origin_time;

      // Only update the origin when the state estimator has updated the origin
      if (ekf.global_origin_valid()) {
        ekf.getEkfGlobalOrigin(origin_time, ekf_origin_lat, ekf_origin_lon, ref_alt);
      } else {
        origin_time = 0;
      }
      // Also when only the origin altitude changed (it has no timestamp of its own)
      if (origin_time > ekf2.ltp_stamp || (origin_time > 0 && fabsf(ref_alt * 1e3f - ekf2.ltp_def.hmsl) > 10.f)) {
#if INS_EKF2_FORCE_NAV_REF && USE_INS_NAV_INIT
        ekf2_log_origin_set(ekf2_time_us(get_sys_time_usec()), NAV_LAT0 * 1e-7, NAV_LON0 * 1e-7, (NAV_ALT0) * 1e-3);
        if (ekf.setEkfGlobalOrigin(NAV_LAT0 * 1e-7, NAV_LON0 * 1e-7, (NAV_ALT0) * 1e-3)) {
          struct LlaCoor_i llh_nav0; /* Height above the ellipsoid */
          llh_nav0.lat = NAV_LAT0;
          llh_nav0.lon = NAV_LON0;
          llh_nav0.alt = NAV_ALT0 + NAV_MSL0; // in millimeters above WGS84 reference ellipsoid

          ltp_def_from_lla_i(&ekf2.ltp_def, &llh_nav0);
          ekf2.ltp_def.hmsl = NAV_ALT0;
          stateSetLocalOrigin_i(MODULE_INS_EKF2_ID, &ekf2.ltp_def);
        }
#else
        lla_ref.lat = ekf_origin_lat * 1e7; // WGS-84 lat
        lla_ref.lon = ekf_origin_lon * 1e7; // WGS-84 lon
        lla_ref.alt = ref_alt * 1e3 + wgs84_ellipsoid_to_geoid_i(lla_ref.lat, lla_ref.lon); // in millimeters above WGS84 reference ellipsoid (ref_alt is in HMSL)
        ltp_def_from_lla_i(&ekf2.ltp_def, &lla_ref);
        ekf2.ltp_def.hmsl = ref_alt * 1e3;
        stateSetLocalOrigin_i(MODULE_INS_EKF2_ID, &ekf2.ltp_def);
#endif
        /* update local ENU coordinates of global waypoints */
        waypoints_localize_all();

        ekf2.ltp_stamp = origin_time;
      }
    }
  }

#if defined SITL && USE_NPS
  if (nps_bypass_ins) {
    sim_overwrite_ins();
  }
#endif

  ekf2.got_imu_data = false;
}

/** Compute the EKF2 observation timestamp for an EXTERNAL_POSE message.
 *  Subtracts variable link/Wi-Fi queuing jitter measured from the sender's capture timestamp (ms),
 *  while EKF2's internal ekf2_ev_delay accounts for the constant minimum pipeline delay.
 *  @param ts_ms sender capture time [ms], 0 if not provided
 *  @param out_time_us resulting 64-bit EKF timestamp [us]
 *  @return false if the pose is duplicate, out-of-order, or older than the EKF2 IMU buffer
 */
static bool ins_ekf2_ev_sample_time_us(uint32_t ts_ms, uint64_t *out_time_us)
{
  const uint64_t now_us = ekf2_time_us(get_sys_time_usec());
  if (ts_ms == 0) {
    *out_time_us = now_us;
    return true;
  }

  const uint32_t now_ms = (uint32_t)(now_us / 1000ULL);
  const uint32_t delay_ms = now_ms - ts_ms;
  const float rel_delay = (float)((int32_t)(delay_ms - ekf2_ev_sync.delay_ref_ms));

  // First pose, or sender clock restarted / jumped by > 1 s
  if (!ekf2_ev_sync.valid || fabsf(rel_delay - ekf2_ev_sync.delay_min_ms) > INS_EKF2_EV_AGE_RESYNC) {
    ekf2_ev_sync.valid = true;
    ekf2_ev_sync.ts_last = ts_ms;
    ekf2_ev_sync.ok_time_ms = now_ms;
    ekf2_ev_sync.delay_ref_ms = delay_ms;
    ekf2_ev_sync.delay_min_ms = 0.f;
    *out_time_us = now_us;
    return true;
  }

  // Drop duplicate or out-of-order packets
  if ((int32_t)(ts_ms - ekf2_ev_sync.ts_last) <= 0) {
    return false;
  }
  ekf2_ev_sync.ts_last = ts_ms;

  // Track minimum delay envelope while allowing slow crystal drift
  ekf2_ev_sync.delay_min_ms = fminf(ekf2_ev_sync.delay_min_ms + INS_EKF2_EV_AGE_DRIFT, rel_delay);
  float jitter_ms = fmaxf(0.f, rel_delay - ekf2_ev_sync.delay_min_ms);

  const float max_jitter_ms = (ekf_params != NULL)
                                ? fmaxf(0.f, ekf_params->ekf2_delay_max - ekf_params->ekf2_ev_delay)
                                : (float)INS_EKF2_DELAY_MAX;
  if (jitter_ms > max_jitter_ms) {
    if ((uint32_t)(now_ms - ekf2_ev_sync.ok_time_ms) < INS_EKF2_EV_AGE_RESET_TIME) {
      return false;
    }
    // Lasting increase in link baseline delay: re-anchor minimum delay
    ekf2_ev_sync.delay_min_ms = rel_delay;
    jitter_ms = 0.f;
  }

  ekf2_ev_sync.ok_time_ms = now_ms;
  const uint64_t jitter_us = (uint64_t)(jitter_ms * 1000.f);
  *out_time_us = (now_us > jitter_us) ? (now_us - jitter_us) : 0ULL;
  return true;
}

void ins_ekf2_parse_EXTERNAL_POSE(uint8_t *buf)
{
  if (DL_EXTERNAL_POSE_ac_id(buf) != AC_ID) { return; } // not for this aircraft

  uint64_t ev_time_us = 0;
  if (!ins_ekf2_ev_sample_time_us(DL_EXTERNAL_POSE_timestamp(buf), &ev_time_us)) {
    return;
  }
  sample_ev.time_us = ev_time_us;
  sample_ev.pos(0) = DL_EXTERNAL_POSE_enu_y(buf);
  sample_ev.pos(1) = DL_EXTERNAL_POSE_enu_x(buf);
  sample_ev.pos(2) = -DL_EXTERNAL_POSE_enu_z(buf);
  sample_ev.vel(0) = DL_EXTERNAL_POSE_enu_yd(buf);
  sample_ev.vel(1) = DL_EXTERNAL_POSE_enu_xd(buf);
  sample_ev.vel(2) = -DL_EXTERNAL_POSE_enu_zd(buf);
  sample_ev.quat(0) = DL_EXTERNAL_POSE_body_qi(buf);
  sample_ev.quat(1) = DL_EXTERNAL_POSE_body_qy(buf);
  sample_ev.quat(2) = DL_EXTERNAL_POSE_body_qx(buf);
  sample_ev.quat(3) = -DL_EXTERNAL_POSE_body_qz(buf);

#ifdef INS_EXT_VISION_ROTATION
  // Rotate the quaternion
  struct FloatQuat body_q = {sample_ev.quat(0), sample_ev.quat(1), sample_ev.quat(2), sample_ev.quat(3)};
  struct FloatQuat rot_q;
  float_quat_comp(&rot_q, &body_q, &ins_ext_vision_rot);
  sample_ev.quat(0) = rot_q.qi;
  sample_ev.quat(1) = rot_q.qx;
  sample_ev.quat(2) = rot_q.qy;
  sample_ev.quat(3) = rot_q.qz;
#endif

  // The external pose is given in a north aligned frame (converted from ENU to NED above)
  sample_ev.position_var.setAll(INS_EKF2_EVP_NOISE * INS_EKF2_EVP_NOISE);
  sample_ev.velocity_var.setAll(INS_EKF2_EVV_NOISE * INS_EKF2_EVV_NOISE);
  sample_ev.orientation_var.setAll(INS_EKF2_EVA_NOISE * INS_EKF2_EVA_NOISE);
  sample_ev.pos_frame = PositionFrame::LOCAL_FRAME_NED;
  sample_ev.vel_frame = VelocityFrame::LOCAL_FRAME_NED;
  sample_ev.quality = 100;

  if (!ekf2_input_enabled()) {
    return;
  }
  {
    int32_t ints[4] = {(int32_t)sample_ev.pos_frame, (int32_t)sample_ev.vel_frame, sample_ev.quality, sample_ev.reset_counter};
    float values[19] = {sample_ev.pos(0), sample_ev.pos(1), sample_ev.pos(2), sample_ev.vel(0), sample_ev.vel(1), sample_ev.vel(2),
                        sample_ev.quat(0), sample_ev.quat(1), sample_ev.quat(2), sample_ev.quat(3),
                        sample_ev.position_var(0), sample_ev.position_var(1), sample_ev.position_var(2),
                        sample_ev.velocity_var(0), sample_ev.velocity_var(1), sample_ev.velocity_var(2),
                        sample_ev.orientation_var(0), sample_ev.orientation_var(1), sample_ev.orientation_var(2)};
    ekf2_log(EKF2_IN_EV, sample_ev.time_us, 4, ints, 19, values);
  }
  ekf.setExtVisionData(sample_ev);
}

void ins_ekf2_parse_EXTERNAL_POSE_SMALL(uint8_t __attribute__((unused)) *buf)
{

}

/** Publish the attitude and get the new state
 *  Directly called after a succeslfull gyro+accel reading
 */
static void ins_ekf2_publish_attitude(uint64_t time_us)
{
  imuSample imu_sample = {};
  imu_sample.time_us = time_us;
  imu_sample.delta_ang_dt = ekf2.gyro_dt * 1.e-6f;
  imu_sample.delta_ang = Vector3f{ekf2.delta_gyro.p, ekf2.delta_gyro.q, ekf2.delta_gyro.r};
  imu_sample.delta_vel_dt = ekf2.accel_dt * 1.e-6f;
  imu_sample.delta_vel = Vector3f{ekf2.delta_accel.x, ekf2.delta_accel.y, ekf2.delta_accel.z};
  if (!ekf2_input_enabled()) {
    return;
  }
  {
    int32_t ints[2] = {(int32_t)ekf2.gyro_dt, (int32_t)ekf2.accel_dt};
    float values[6] = {imu_sample.delta_ang(0), imu_sample.delta_ang(1), imu_sample.delta_ang(2),
                       imu_sample.delta_vel(0), imu_sample.delta_vel(1), imu_sample.delta_vel(2)};
    ekf2_log(EKF2_IN_IMU, imu_sample.time_us, 2, ints, 6, values);
  }
  ins_ekf2_at_rest_update(imu_sample, ekf.getGyroBias());
  ekf.setIMUData(imu_sample);

  if (ekf.attitude_valid()) {
    // Calculate the quaternion
    struct FloatQuat ltp_to_body_quat;
    const Quatf att_q{ekf.getQuaternion()};
    ltp_to_body_quat.qi = att_q(0);
    ltp_to_body_quat.qx = att_q(1);
    ltp_to_body_quat.qy = att_q(2);
    ltp_to_body_quat.qz = att_q(3);

    // Publish it to the state
    stateSetNedToBodyQuat_f(MODULE_INS_EKF2_ID, &ltp_to_body_quat);

    /* Check the quaternion reset state */
    float delta_q_reset[4];
    uint8_t quat_reset_counter;
    ekf.get_quat_reset(delta_q_reset, &quat_reset_counter);

#ifndef NO_RESET_UPDATE_SETPOINT_HEADING
    // FIXME is this hard reset of control setpoint really needed ? is it the right place ?
    if (ekf2.quat_reset_counter < quat_reset_counter) {
      float psi = matrix::Eulerf(matrix::Quatf(delta_q_reset)).psi();
      guidance_h.sp.heading += psi;
      guidance_h.rc_sp.heading += psi;
      nav.heading += psi;
      //guidance_h_read_rc(autopilot_in_flight());
      stabilization_attitude_enter();
      ekf2.quat_reset_counter = quat_reset_counter;
    }
#endif

    /* Get in-run gyro bias */
    struct FloatRates body_rates;
    Vector3f gyro_bias{ekf.getGyroBias()};
    body_rates.p = (ekf2.delta_gyro.p / (ekf2.gyro_dt * 1.e-6f)) - gyro_bias(0);
    body_rates.q = (ekf2.delta_gyro.q / (ekf2.gyro_dt * 1.e-6f)) - gyro_bias(1);
    body_rates.r = (ekf2.delta_gyro.r / (ekf2.gyro_dt * 1.e-6f)) - gyro_bias(2);

    // Publish it to the state
    stateSetBodyRates_f(MODULE_INS_EKF2_ID, &body_rates);

    /* Get the in-run acceleration bias */
    struct Int32Vect3 accel;
    Vector3f accel_bias{ekf.getAccelBias()};
    accel.x = ACCEL_BFP_OF_REAL((ekf2.delta_accel.x / (ekf2.accel_dt * 1e-6f)) - accel_bias(0));
    accel.y = ACCEL_BFP_OF_REAL((ekf2.delta_accel.y / (ekf2.accel_dt * 1e-6f)) - accel_bias(1));
    accel.z = ACCEL_BFP_OF_REAL((ekf2.delta_accel.z / (ekf2.accel_dt * 1e-6f)) - accel_bias(2));

    // Publish it to the state
    stateSetAccelBody_i(MODULE_INS_EKF2_ID, &accel);
  }

  ekf2.gyro_valid = false;
  ekf2.accel_valid = false;
  ekf2.got_imu_data = true;
}

/* Update INS based on Baro information */
static void baro_cb(uint8_t __attribute__((unused)) sender_id, uint32_t stamp, float pressure)
{
  if (!ekf2_input_enabled() || !ekf_params->ekf2_baro_ctrl) {
    return;
  }
  // Calculate the air density
  float rho = pprz_isa_density_of_pressure(pressure, ekf2.temp);
  ekf.set_air_density(rho);
  ekf2.air_density = rho;

  // Calculate the height above mean sea level based on pressure
  baroSample sample{};
  sample.time_us = ekf2_time_us(stamp);
  sample.hgt = pprz_isa_height_of_pressure_full(pressure, PPRZ_ISA_SEA_LEVEL_PRESSURE); // the EKF estimates the baro offset
  {
    float values[2] = {sample.hgt, rho};
    ekf2_log(EKF2_IN_BARO, sample.time_us, 0, NULL, 2, values);
  }
  ekf.setBaroData(sample);
}

/* Save the latest temperature measurement for air density calculations */
static void temperature_cb(uint8_t __attribute__((unused)) sender_id, float temp)
{
  ekf2.temp = temp;
}

/* Update INS based on AGL information */
static void agl_cb(uint8_t __attribute__((unused)) sender_id, uint32_t stamp, float distance)
{
  if (!ekf2_input_enabled()) {
    return;
  }
  estimator::sensor::rangeSample sample{};
  sample.time_us = ekf2_time_us(stamp);
  sample.rng = distance;
  sample.quality = -1; // unknown signal quality

  {
    int32_t quality = sample.quality;
    ekf2_log(EKF2_IN_RANGE, sample.time_us, 1, &quality, 1, &sample.rng);
  }
  ekf.setRangeData(sample);
}

/* Update INS based on Gyro information */
static void gyro_int_cb(uint8_t __attribute__((unused)) sender_id,
                        uint32_t stamp, struct FloatRates *delta_gyro, uint16_t dt)
{
  // Copy and save the gyro data
  RATES_COPY(ekf2.delta_gyro, *delta_gyro);
  ekf2.gyro_dt = dt;
  ekf2.gyro_valid = true;

  /* When Gyro and accelerometer are valid enter it into the EKF */
  if (ekf2.gyro_valid && ekf2.accel_valid) {
    ins_ekf2_publish_attitude(ekf2_time_us(stamp));
  }
}

/* Update INS based on Accelerometer information */
static void accel_int_cb(uint8_t sender_id __attribute__((unused)),
                         uint32_t stamp, struct FloatVect3 *delta_accel, uint16_t dt)
{
  // Copy and save the gyro data
  VECT3_COPY(ekf2.delta_accel, *delta_accel);
  ekf2.accel_dt = dt;
  ekf2.accel_valid = true;

  /* When Gyro and accelerometer are valid enter it into the EKF */
  if (ekf2.gyro_valid && ekf2.accel_valid) {
    ins_ekf2_publish_attitude(ekf2_time_us(stamp));
  }
}

/* Update INS based on Magnetometer information */
static void mag_cb(uint8_t sender_id,
                   uint32_t stamp,
                   struct Int32Vect3 *mag)
{
  if (!ekf2_input_enabled()) {
    return;
  }
  struct FloatVect3 mag_gauss;

  // The calibrated magnetometer is 1 where it was calibrated: scale it to the field strength there
  // (IMU_MAG_CALIB strength, written by the calibration tool), else to the field strength of the
  // world magnetic model at the flight plan origin. The scale is fixed (a change while the EKF runs
  // is learned as a magnetometer bias and gives a heading error)
  struct imu_mag_t *imu_mag = imu_get_mag(sender_id, false);
  const float scale = (imu_mag != NULL && imu_mag->strength > 0.1f && imu_mag->strength < 1.f) ? imu_mag->strength : ekf2.mag_scale;
  MAGS_FLOAT_OF_BFP(mag_gauss, *mag);
  mag_gauss.x *= scale;
  mag_gauss.y *= scale;
  mag_gauss.z *= scale;

  // Publish information to the EKF
  magSample sample{};
  sample.time_us = ekf2_time_us(stamp);
  sample.mag = Vector3f{mag_gauss.x, mag_gauss.y, mag_gauss.z};
  {
    float values[3] = {mag_gauss.x, mag_gauss.y, mag_gauss.z};
    ekf2_log(EKF2_IN_MAG, sample.time_us, 0, NULL, 3, values);
  }

  ekf.setMagData(sample);
  ekf2.got_imu_data = true;
}

/* Update INS based on GPS information */
static void gps_cb(uint8_t sender_id __attribute__((unused)),
                   uint32_t stamp,
                   struct GpsState *gps_s)
{
  if (!ekf2_input_enabled()) {
    return;
  }
  // The velocity is converted from ECEF when the receiver gives no NED velocity. Receivers
  // without any velocity (e.g. Furuno, NMEA, MTK) are used for the position only, as before.
  bool has_vel = bit_is_set(gps_s->valid_fields, GPS_VALID_VEL_NED_BIT) ||
                 bit_is_set(gps_s->valid_fields, GPS_VALID_VEL_ECEF_BIT);
  int32_t gps_ctrl = has_vel ? (int32_t)(INS_EKF2_GPS_CTRL) : ((INS_EKF2_GPS_CTRL) & ~EKF2_GPS_CTRL_VEL);
  if (ekf_params->ekf2_gps_ctrl != gps_ctrl) {
    ekf_params->ekf2_gps_ctrl = gps_ctrl;
    ekf2_log_param_changed(ekf2_time_us(stamp), "GPS_CTRL");
  }

  struct LlaCoor_i lla_pos = lla_int_from_gps(gps_s);
  struct NedCoor_f ned_vel = ned_vel_float_from_gps(gps_s);

  // Run the GNSS checks
  gnssChecksSample checks_sample{};
  checks_sample.time_us = ekf2_time_us(stamp);
  checks_sample.lat = lla_pos.lat * 1e-7;
  checks_sample.lon = lla_pos.lon * 1e-7;
  checks_sample.alt = gps_s->hmsl * 1e-3f; // EKF2 works with HMSL
  checks_sample.vel = Vector3f{ned_vel.x, ned_vel.y, ned_vel.z};
  checks_sample.hacc = gps_s->hacc / 100.0f;
  checks_sample.vacc = gps_s->vacc / 100.0f;
  ekf2.gnss_vacc = checks_sample.vacc;
  if (!(ekf2.gnss_vacc < INS_EKF2_GNSS_ALT_ALIGN_VACC)) {
    ekf2.gnss_vacc_ok_time = 0;
  } else if (ekf2.gnss_vacc_ok_time == 0) {
    ekf2.gnss_vacc_ok_time = ekf2_time_us(get_sys_time_usec()) + 1;  // never 0
  }
  checks_sample.sacc = gps_s->sacc / 100.0f;
  checks_sample.fix_type = gps_s->fix;
  checks_sample.nsats = gps_s->num_sv;
  checks_sample.pdop = gps_s->pdop / 100.0f;
  const bool at_rest = ekf.control_status_flags().vehicle_at_rest;
  gnss_checks.run(checks_sample, ekf2.armed, ekf2.in_air, at_rest);

  // The measurement was taken INS_EKF2_GPS_DELAY before it arrived
  gnssSample sample{};
  sample.time_us = ekf2_delayed_time_us(stamp, INS_EKF2_GPS_DELAY);
  sample.lat = checks_sample.lat;
  sample.lon = checks_sample.lon;
  sample.alt = checks_sample.alt;
  sample.vel = checks_sample.vel;
  sample.hacc = checks_sample.hacc;
  sample.vacc = checks_sample.vacc;
  sample.sacc = checks_sample.sacc;
  sample.fix_type = checks_sample.fix_type;
  sample.nsats = checks_sample.nsats;
  sample.pdop = checks_sample.pdop;
  sample.pos_body = Vector3f{INS_EKF2_GPS_POS_X, INS_EKF2_GPS_POS_Y, INS_EKF2_GPS_POS_Z};
  sample.usable = gnss_checks.passed();
  sample.sacc_passes_strict = !(gnss_checks.getStrictFailFlags() & vehicle_gnss_s::CHECK_SACC);
  {
    // Flags: the sample (bits 0-3), and to find why a sample isn't usable, the state of the GNSS checks (bits 4-5),
    // their inputs (bits 6-8), and the checks the sample failed at the strict and relaxed thresholds (GNSS_CHECK_*)
    int32_t flags = (sample.usable << 0) | (sample.sacc_passes_strict << 1) | (sample.spoofed << 2) | (sample.jammed << 3)
                    | (gnss_checks.strict() << 4) | (gnss_checks.passedStrict() << 5)
                    | (at_rest << 6) | (ekf2.armed << 7) | (ekf2.in_air << 8);
    int32_t ints[7] = {lla_pos.lat, lla_pos.lon, sample.fix_type, sample.nsats, flags,
                       gnss_checks.getStrictFailFlags(), gnss_checks.getRelaxedFailFlags()};
    float values[11] = {sample.alt, sample.vel(0), sample.vel(1), sample.vel(2), sample.hacc, sample.vacc, sample.sacc,
                        sample.pdop, sample.pos_body(0), sample.pos_body(1), sample.pos_body(2)};
    ekf2_log(EKF2_IN_GNSS, sample.time_us, 7, ints, 11, values);
  }
  ekf.setGpsData(sample);

}

/* Update the heading from the relative position (dual antenna RTK GNSS) */
static void relpos_cb(uint8_t sender_id __attribute__((unused)), uint32_t stamp, struct RelPosNED *relpos)
{
  if (!ekf2_input_enabled()) {
    return;
  }
  // Verify if we received a valid heading
  if (
#ifdef INS_EKF2_RELHEADING_REF_ID
    relpos->reference_id != INS_EKF2_RELHEADING_REF_ID ||
#endif
    !PX4_ISFINITE(relpos->heading)
  ) {
    return;
  }

#ifdef INS_EKF2_GPS_YAW_OFFSET
  // The heading is measured from antenna 1 to antenna 2, the offset is the yaw of that baseline in the body frame
  gnssYawSample yaw_sample{};
  yaw_sample.time_us = ekf2_delayed_time_us(stamp, INS_EKF2_GPS_DELAY);
  yaw_sample.yaw = wrap_pi(relpos->heading - RadOfDeg(INS_EKF2_GPS_YAW_OFFSET));
  yaw_sample.yaw_acc = (PX4_ISFINITE(relpos->heading_acc) && relpos->heading_acc > 0.f) ? relpos->heading_acc : NAN;
  yaw_sample.yaw_offset = RadOfDeg(INS_EKF2_GPS_YAW_OFFSET);
  yaw_sample.usable = true;
  {
    int32_t usable = yaw_sample.usable;
    float values[3] = {yaw_sample.yaw, yaw_sample.yaw_acc, yaw_sample.yaw_offset};
    ekf2_log(EKF2_IN_GNSS_YAW, yaw_sample.time_us, 1, &usable, 3, values);
  }
  ekf.setGnssYawData(yaw_sample);
#else
  (void)stamp;
#endif
}

/* Update INS based on Optical Flow information */
static void optical_flow_cb(uint8_t sender_id __attribute__((unused)),
                            uint32_t stamp,
                            int32_t flow_x,
                            int32_t flow_y,
                            int32_t flow_der_x __attribute__((unused)),
                            int32_t flow_der_y __attribute__((unused)),
                            float quality,
                            float size_divergence __attribute__((unused)))
{
  if (!ekf2_input_enabled()) {
    return;
  }
  // Wait for two measurements in order to know the integration time
  if (ekf2.flow_stamp <= 0) {
    ekf2.flow_stamp = stamp;
    return;
  }
  uint32_t dt = stamp - ekf2.flow_stamp;
  ekf2.flow_stamp = stamp;

  /* Flow rates of the image about the X and Y body axes (rad/s), RH rotation is positive
  NOTE: pure rotations should result in same flow_x and gyro_roll and same flow_y and gyro_pitch */
  flowSample sample{};
  sample.time_us = ekf2_delayed_time_us(stamp, 0) - dt / 2; // middle of the integration interval
  sample.flow_rate = Vector2f{(float)RadOfDeg(flow_y), -(float)RadOfDeg(flow_x)};
  sample.gyro_rate = Vector3f{NAN, NAN, NAN}; // the EKF uses its own gyro measurements
  sample.quality = quality;                   // quality indicator between 0 and 255

  {
    int32_t quality = sample.quality;
    float values[5] = {sample.flow_rate(0), sample.flow_rate(1), sample.gyro_rate(0), sample.gyro_rate(1), sample.gyro_rate(2)};
    ekf2_log(EKF2_IN_FLOW, sample.time_us, 1, &quality, 5, values);
  }
  // Update the optical flow data based on the callback
  ekf.setOpticalFlowData(sample);
}
