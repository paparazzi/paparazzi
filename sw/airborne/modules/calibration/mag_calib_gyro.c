/*
 * Copyright (C) 2026 Ewoud Smeur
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
 * along with paparazzi; see the file COPYING.  If not, see
 * <http://www.gnu.org/licenses/>.
 */

/**
 * @file modules/calibration/mag_calib_gyro.c
 *
 * Gyro-aided online magnetometer calibration, see mag_calib_gyro.h and mag_calib_gyro_ekf.h
 */

#include "modules/calibration/mag_calib_gyro.h"
#include "modules/imu/imu.h"
#include "modules/core/abi.h"
#include "modules/energy/electrical.h"
#include "autopilot.h"
#include "state.h"
#include "math/pprz_algebra_int.h"
#include "math/pprz_algebra_float.h"
#include "generated/airframe.h"
#include <math.h>
#include <string.h>

/** ABI id of the magnetometer to calibrate (default: the first one) */
#ifndef MAG_CALIB_GYRO_MAG_ID
#define MAG_CALIB_GYRO_MAG_ID ABI_BROADCAST
#endif

/** ABI id of the gyro (default: the first one) */
#ifndef MAG_CALIB_GYRO_GYRO_ID
#define MAG_CALIB_GYRO_GYRO_ID ABI_BROADCAST
#endif

#ifndef MAG_CALIB_GYRO_MODE
#define MAG_CALIB_GYRO_MODE MAG_CALIB_GYRO_MODE_FLIGHT
#endif

/** Minimum height in flight mode (m), the field is often disturbed near the takeoff spot */
#ifndef MAG_CALIB_GYRO_MIN_HEIGHT
#define MAG_CALIB_GYRO_MIN_HEIGHT 5.f
#endif

/** Send the corrected magnetometer on ABI with MAG_CALIB_GYRO_ID */
#ifndef MAG_CALIB_GYRO_SEND_MAG
#define MAG_CALIB_GYRO_SEND_MAG FALSE
#endif

/** Tuning, see struct MagCalibGyroParams */
#ifndef MAG_CALIB_GYRO_Q_FIELD
#define MAG_CALIB_GYRO_Q_FIELD 1e-6f
#endif
#ifndef MAG_CALIB_GYRO_Q_BIAS
#define MAG_CALIB_GYRO_Q_BIAS 1e-9f
#endif
#ifndef MAG_CALIB_GYRO_Q_CAL
#define MAG_CALIB_GYRO_Q_CAL 1e-9f
#endif
#ifndef MAG_CALIB_GYRO_R_MAG
#define MAG_CALIB_GYRO_R_MAG 1.6e-3f
#endif
#ifndef MAG_CALIB_GYRO_R_NORM
#define MAG_CALIB_GYRO_R_NORM 1e-4f
#endif
#ifndef MAG_CALIB_GYRO_CHI2_GATE
#define MAG_CALIB_GYRO_CHI2_GATE 25.f
#endif
#ifndef MAG_CALIB_GYRO_NORM_GATE
#define MAG_CALIB_GYRO_NORM_GATE 0.15f
#endif
#ifndef MAG_CALIB_GYRO_STD0_OFFSET
#define MAG_CALIB_GYRO_STD0_OFFSET 0.1f
#endif
#ifndef MAG_CALIB_GYRO_STD0_SCALE
#define MAG_CALIB_GYRO_STD0_SCALE 0.1f
#endif
#ifndef MAG_CALIB_GYRO_STD0_ROT
#define MAG_CALIB_GYRO_STD0_ROT 0.1f
#endif
#ifndef MAG_CALIB_GYRO_STD0_CURRENT
#define MAG_CALIB_GYRO_STD0_CURRENT 0.1f
#endif

/** Convergence thresholds (1-sigma): offset (unit field), rotation (rad), scale (relative) */
#ifndef MAG_CALIB_GYRO_CONV_OFFSET
#define MAG_CALIB_GYRO_CONV_OFFSET 0.01f
#endif
#ifndef MAG_CALIB_GYRO_CONV_ROT
#define MAG_CALIB_GYRO_CONV_ROT 0.0087f
#endif
#ifndef MAG_CALIB_GYRO_CONV_SCALE
#define MAG_CALIB_GYRO_CONV_SCALE 0.01f
#endif

/** Integrate the coning corrected gyro integrals of the IMU (IMU_GYRO_INT) instead of the last
 * gyro sample of each batch, when the IMU integrates (IMU_INTEGRATION, e.g. with ins_ekf2) */
#ifndef MAG_CALIB_GYRO_USE_GYRO_INT
#if defined(IMU_INTEGRATION) && IMU_INTEGRATION
#define MAG_CALIB_GYRO_USE_GYRO_INT TRUE
#else
#define MAG_CALIB_GYRO_USE_GYRO_INT FALSE
#endif
#endif

/** Restart the field state after a magnetometer gap longer than this (us) */
#define MAG_CALIB_GYRO_PAUSE 500000
/** Gyro gap (us): the rotation in it is unknown, the field state restarts */
#define MAG_CALIB_GYRO_GYRO_GAP 100000

struct MagCalibGyro mag_calib_gyro;

static abi_event mag_ev;
static abi_event gyro_ev;
static struct FloatVect3 dtheta;    ///< gyro integration since the last magnetometer sample (rad)
static uint32_t gyro_stamp;         ///< last gyro sample (us)
static uint32_t mag_stamp;          ///< last magnetometer sample (us)
static bool gyro_gap;               ///< gyro gap since the last magnetometer sample
static bool last_run;               ///< the last magnetometer sample updated the filter
static struct FloatRMat body_to_imu0;  ///< body to IMU rotation of the IMU module for cal0

/** Calibration of the IMU module of a magnetometer */
static void read_imu_cal(struct imu_mag_t *mag, struct MagCalibGyroCal *cal)
{
  VECT3_COPY(cal->neutral, mag->neutral);
  VECT3_SDIV(cal->scale, mag->scale_f, (float)(1 << INT32_MAG_FRAC));
  VECT3_COPY(cal->current_scale, mag->current_scale);
  RMAT_FLOAT_OF_BFP(cal->body_to_sensor, mag->body_to_sensor);
}

/** Restart the filter from the calibration of the IMU module */
static bool mag_calib_gyro_restart(void)
{
  struct imu_mag_t *mag = imu_get_mag(mag_calib_gyro.mag_id, false);
  if (mag == NULL) {
    return false;
  }
  read_imu_cal(mag, &mag_calib_gyro.cal0);
  body_to_imu0 = *orientationGetRMat_f(&imu.body_to_imu);
  mag_calib_gyro.cal = mag_calib_gyro.cal0;
  mag_calib_gyro_ekf_init(&mag_calib_gyro.ekf, &mag_calib_gyro.params, &mag_calib_gyro.cal0.body_to_sensor);
  last_run = false;
  mag_calib_gyro.initialized = true;
  return true;
}

/**
 * Follow a change of the calibration of the IMU module made elsewhere: the body to IMU settings
 * (the filter moves to the new body frame) or another calibration (the estimate is kept, as
 * corrections of the new calibration)
 */
static void mag_calib_gyro_follow_imu(struct imu_mag_t *mag)
{
  struct MagCalibGyroCal now;
  read_imu_cal(mag, &now);
  // same conversions of the same values: equal unless the IMU calibration changed
  if (memcmp(&now, &mag_calib_gyro.cal0, sizeof(now)) == 0) {
    return;
  }
  struct MagCalibGyroEkf *ekf = &mag_calib_gyro.ekf;
  struct FloatRMat *b2i = orientationGetRMat_f(&imu.body_to_imu);
  if (memcmp(b2i, &body_to_imu0, sizeof(body_to_imu0)) != 0) {
    // old body to new body = (new body to imu)^T old body to imu
    struct FloatRMat old_to_new, new_to_old, b2s;
    float_rmat_comp_inv(&old_to_new, &body_to_imu0, b2i);
    mag_calib_gyro_ekf_rotate_body(ekf, &old_to_new);
    float_rmat_inv(&new_to_old, &old_to_new);
    float_rmat_comp(&b2s, &new_to_old, &mag_calib_gyro.cal0.body_to_sensor);
    mag_calib_gyro.cal0.body_to_sensor = b2s;
    body_to_imu0 = *b2i;
  }
  struct MagCalibGyroCal est;
  mag_calib_gyro_ekf_calibration(ekf, &mag_calib_gyro.params, &mag_calib_gyro.cal0, &est);
  mag_calib_gyro_ekf_rebase(ekf, &mag_calib_gyro.params, &now, &est);
  mag_calib_gyro.cal0 = now;
}

/** Set the estimated calibration in the IMU module, the filter goes on from there */
static void mag_calib_gyro_set_imu(void)
{
  struct imu_mag_t *mag = imu_get_mag(mag_calib_gyro.mag_id, false);
  if (mag == NULL || !mag_calib_gyro.initialized) {
    return;
  }
  struct MagCalibGyroCal est;
  mag_calib_gyro_ekf_calibration(&mag_calib_gyro.ekf, &mag_calib_gyro.params, &mag_calib_gyro.cal0, &est);
  // The gyro doesn't give the overall scale of the calibration (the filter takes a unit field in
  // its input): keep the overall scale of the IMU calibration, so that its field strength stays
  // valid and the estimators see no jump of the field strength (ins_ekf2 would learn it as a bias)
  const struct FloatVect3 *s0 = &mag_calib_gyro.cal0.scale;
  float keep = (s0->x / est.scale.x + s0->y / est.scale.y + s0->z / est.scale.z) / 3.f;
  if (!(keep > 0.f && keep < 1e6f)) {
    keep = 1.f;
  }
  VECT3_ASSIGN(mag->neutral, lroundf(est.neutral.x), lroundf(est.neutral.y), lroundf(est.neutral.z));
  VECT3_SMUL(mag->scale_f, est.scale, keep * (float)(1 << INT32_MAG_FRAC));
  VECT3_COPY(mag->current_scale, est.current_scale);
  RMAT_BFP_OF_REAL(mag->body_to_sensor, est.body_to_sensor);
  mag->calibrated.neutral = true;
  mag->calibrated.scale_f = true;
  mag->calibrated.current = true;
  mag->calibrated.rotation = true;
  // the calibration now in the IMU (rounded), corrections relative to it
  struct MagCalibGyroCal set;
  read_imu_cal(mag, &set);
  mag_calib_gyro_ekf_rebase(&mag_calib_gyro.ekf, &mag_calib_gyro.params, &set, &est);
  mag_calib_gyro.cal0 = set;
}

static bool mag_calib_gyro_running(void)
{
  switch (mag_calib_gyro.mode) {
    case MAG_CALIB_GYRO_MODE_ALWAYS:
      return true;
    case MAG_CALIB_GYRO_MODE_FLIGHT:
      if (!autopilot_in_flight()) {
        return false;
      }
      if (mag_calib_gyro.min_height > 0.f && stateIsLocalCoordinateValid()
          && stateGetPositionEnu_f()->z < mag_calib_gyro.min_height) {
        return false;
      }
      return true;
    default:
      return false;
  }
}

static bool gyro_sender(uint8_t sender_id)
{
  if (mag_calib_gyro.gyro_id == ABI_BROADCAST) {
    mag_calib_gyro.gyro_id = sender_id;
  }
  return sender_id == mag_calib_gyro.gyro_id;
}

#if MAG_CALIB_GYRO_USE_GYRO_INT
static void gyro_int_cb(uint8_t sender_id, uint32_t stamp, struct FloatRates *delta_gyro, uint16_t dt)
{
  if (!gyro_sender(sender_id)) {
    return;
  }
  // the integral covers dt before stamp: a longer time since the last one is a gap (a message
  // missing, e.g. while the IMU rate estimate is invalid)
  uint32_t span = stamp - gyro_stamp;
  if (gyro_stamp != 0 && (span > MAG_CALIB_GYRO_GYRO_GAP || span > (uint32_t)dt + dt / 2 + 500u)) {
    gyro_gap = true;
  }
  dtheta.x += delta_gyro->p;
  dtheta.y += delta_gyro->q;
  dtheta.z += delta_gyro->r;
  gyro_stamp = stamp;
}
#else
static void gyro_cb(uint8_t sender_id, uint32_t stamp, struct Int32Rates *gyro)
{
  if (!gyro_sender(sender_id)) {
    return;
  }
  if (gyro_stamp != 0) {
    uint32_t dt_us = stamp - gyro_stamp;
    if (dt_us == 0) {
      return;   // same sample time
    } else if (dt_us < MAG_CALIB_GYRO_GYRO_GAP) {
      float dt = dt_us * 1e-6f;
      dtheta.x += RATE_FLOAT_OF_BFP(gyro->p) * dt;
      dtheta.y += RATE_FLOAT_OF_BFP(gyro->q) * dt;
      dtheta.z += RATE_FLOAT_OF_BFP(gyro->r) * dt;
    } else {
      gyro_gap = true;   // also a stamp going back
    }
  }
  gyro_stamp = stamp;
}
#endif

static void mag_cb(uint8_t sender_id, uint32_t stamp, struct Int32Vect3 *mag)
{
  if (sender_id == MAG_CALIB_GYRO_ID) {
    return;   // our own output
  }
  if (mag_calib_gyro.mag_id == ABI_BROADCAST) {
    if (imu_get_mag(sender_id, false) == NULL) {
      return;   // not a magnetometer of the IMU module, e.g. the output of a filter
    }
    mag_calib_gyro.mag_id = sender_id;
  } else if (sender_id != mag_calib_gyro.mag_id) {
    return;
  }
  if (!mag_calib_gyro.initialized && !mag_calib_gyro_restart()) {
    return;
  }
  struct imu_mag_t *imu_mag = imu_get_mag(sender_id, false);
  if (imu_mag != NULL) {
    mag_calib_gyro_follow_imu(imu_mag);
  }
  struct MagCalibGyroEkf *ekf = &mag_calib_gyro.ekf;
  const struct MagCalibGyroParams *p = &mag_calib_gyro.params;
  struct FloatVect3 m;
  MAGS_FLOAT_OF_BFP(m, *mag);
  float current = electrical.current;

  // gyro data up to this sample (the gyro stamp may also be slightly later)
  bool gyro_ok = gyro_stamp != 0 && (int32_t)(stamp - gyro_stamp) < MAG_CALIB_GYRO_GYRO_GAP;
  bool run = gyro_ok && mag_calib_gyro_running();
  if (run) {
    float dt = (stamp - mag_stamp) * 1e-6f;
    // the field state is only propagated when the gyro integration covers all the time since the
    // last update: else (the last sample was not used, a gyro or magnetometer gap) it restarts
    if (!ekf->started || !last_run || gyro_gap || stamp - mag_stamp > MAG_CALIB_GYRO_PAUSE) {
      mag_calib_gyro_ekf_start(ekf, p, &m, current);
    } else {
      mag_calib_gyro_ekf_predict(ekf, p, &dtheta, dt);
      mag_calib_gyro_ekf_update(ekf, p, &m, current);
    }
  }
  last_run = run;
  gyro_gap = false;
  FLOAT_VECT3_ZERO(dtheta);
  mag_stamp = stamp;

#if MAG_CALIB_GYRO_SEND_MAG
  struct FloatVect3 h;
  struct Int32Vect3 mag_corr;
  mag_calib_gyro_ekf_correct(ekf, p, &m, current, &h);
  MAGS_BFP_OF_REAL(mag_corr, h);
  AbiSendMsgIMU_MAG(MAG_CALIB_GYRO_ID, stamp, &mag_corr);
#endif
}

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"

/* MAG_CALIB_GYRO module message: the estimate in the units of the airframe calibration */
static void send_mag_calib_gyro(struct transport_tx *trans, struct link_device *dev)
{
  struct MagCalibGyroCal *cal = &mag_calib_gyro.cal;
  // imu to sensor = body to sensor * imu to body
  struct FloatRMat imu_to_body, imu_to_sensor;
  struct FloatEulers e;
  float_rmat_inv(&imu_to_body, orientationGetRMat_f(&imu.body_to_imu));
  float_rmat_comp(&imu_to_sensor, &imu_to_body, &cal->body_to_sensor);
  float_eulers_of_rmat(&e, &imu_to_sensor);
  float eulers[3] = { e.phi, e.theta, e.psi };
  float neutral[3] = { cal->neutral.x, cal->neutral.y, cal->neutral.z };
  float scale_f[3] = { cal->scale.x, cal->scale.y, cal->scale.z };
  float_vect_scale(scale_f, (float)(1 << INT32_MAG_FRAC), 3);
  float current_scale[3] = { cal->current_scale.x, cal->current_scale.y, cal->current_scale.z };
  float bias[3] = { mag_calib_gyro.ekf.x[MCG_BG], mag_calib_gyro.ekf.x[MCG_BG + 1], mag_calib_gyro.ekf.x[MCG_BG + 2] };
  float std_offset = 0.f, std_rot = 0.f, std_scale = 0.f;
  for (int i = 0; i < 3; i++) {
    std_offset = Max(std_offset, mag_calib_gyro_ekf_std(&mag_calib_gyro.ekf, MCG_DN + i));
    std_rot = Max(std_rot, mag_calib_gyro_ekf_std(&mag_calib_gyro.ekf, MCG_RHO + i));
    std_scale = Max(std_scale, mag_calib_gyro_ekf_std(&mag_calib_gyro.ekf, MCG_SIG + i));
  }
  float residual = sqrtf(mag_calib_gyro.ekf.res_var);
  pprz_msg_send_MAG_CALIB_GYRO(trans, dev, AC_ID, &mag_calib_gyro.mag_id, &mag_calib_gyro.status,
                               &mag_calib_gyro.ekf.updates, &mag_calib_gyro.ekf.rejected, neutral, scale_f, current_scale, eulers, bias,
                               &std_offset, &std_rot, &std_scale, &residual);
}
#endif

void mag_calib_gyro_init(void)
{
  mag_calib_gyro.mode = MAG_CALIB_GYRO_MODE;
  mag_calib_gyro.min_height = MAG_CALIB_GYRO_MIN_HEIGHT;
  mag_calib_gyro.apply = false;
  mag_calib_gyro.reset = false;
  mag_calib_gyro.status = MAG_CALIB_GYRO_STATUS_OFF;
  mag_calib_gyro.mag_id = MAG_CALIB_GYRO_MAG_ID;
  mag_calib_gyro.gyro_id = MAG_CALIB_GYRO_GYRO_ID;
  mag_calib_gyro.initialized = false;
  mag_calib_gyro.params = (struct MagCalibGyroParams) {
    .q_field = MAG_CALIB_GYRO_Q_FIELD,
    .q_bias = MAG_CALIB_GYRO_Q_BIAS,
    .q_cal = MAG_CALIB_GYRO_Q_CAL,
    .r_mag = MAG_CALIB_GYRO_R_MAG,
    .r_norm = MAG_CALIB_GYRO_R_NORM,
    .chi2_gate = MAG_CALIB_GYRO_CHI2_GATE,
    .norm_gate = MAG_CALIB_GYRO_NORM_GATE,
    .current_ref = 100.f,
    .std0_field = 0.2f,
    .std0_bias = 0.01f,
    .std0_offset = MAG_CALIB_GYRO_STD0_OFFSET,
    .std0_current = MAG_CALIB_GYRO_STD0_CURRENT,
    .std0_rot = MAG_CALIB_GYRO_STD0_ROT,
    .std0_scale = MAG_CALIB_GYRO_STD0_SCALE,
  };
  FLOAT_VECT3_ZERO(dtheta);
  gyro_stamp = 0;
  mag_stamp = 0;
  gyro_gap = false;
  last_run = false;

#if MAG_CALIB_GYRO_USE_GYRO_INT
  AbiBindMsgIMU_GYRO_INT(MAG_CALIB_GYRO_GYRO_ID, &gyro_ev, gyro_int_cb);
#else
  AbiBindMsgIMU_GYRO(MAG_CALIB_GYRO_GYRO_ID, &gyro_ev, gyro_cb);
#endif
  AbiBindMsgIMU_MAG(MAG_CALIB_GYRO_MAG_ID, &mag_ev, mag_cb);

#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_MAG_CALIB_GYRO, send_mag_calib_gyro);
#endif
}

void mag_calib_gyro_periodic(void)
{
  if (mag_calib_gyro.reset) {
    mag_calib_gyro.reset = false;
    if (mag_calib_gyro.mag_id != ABI_BROADCAST) {
      mag_calib_gyro_restart();
    }
  }
  if (!mag_calib_gyro.initialized) {
    mag_calib_gyro.apply = false;   // nothing estimated yet
    mag_calib_gyro.status = MAG_CALIB_GYRO_STATUS_OFF;
    return;
  }
  // converged: uncertainties below the thresholds, also when the filter stopped (e.g. after landing)
  bool conv = true;
  for (int i = 0; i < 3; i++) {
    conv &= mag_calib_gyro_ekf_std(&mag_calib_gyro.ekf, MCG_DN + i) < MAG_CALIB_GYRO_CONV_OFFSET;
    conv &= mag_calib_gyro_ekf_std(&mag_calib_gyro.ekf, MCG_RHO + i) < MAG_CALIB_GYRO_CONV_ROT;
    conv &= mag_calib_gyro_ekf_std(&mag_calib_gyro.ekf, MCG_SIG + i) < MAG_CALIB_GYRO_CONV_SCALE;
  }
  if (mag_calib_gyro.apply) {
    mag_calib_gyro.apply = false;
    if (conv) {
      mag_calib_gyro_set_imu();   // an estimate that hasn't converged is not applied
    }
  }
  mag_calib_gyro_ekf_calibration(&mag_calib_gyro.ekf, &mag_calib_gyro.params, &mag_calib_gyro.cal0,
                                 &mag_calib_gyro.cal);

  if (mag_calib_gyro.mode == MAG_CALIB_GYRO_MODE_OFF) {
    mag_calib_gyro.status = MAG_CALIB_GYRO_STATUS_OFF;
  } else if (!mag_calib_gyro_running() || !mag_calib_gyro.ekf.started) {
    mag_calib_gyro.status = MAG_CALIB_GYRO_STATUS_WAITING;
  } else {
    mag_calib_gyro.status = conv ? MAG_CALIB_GYRO_STATUS_CONVERGED : MAG_CALIB_GYRO_STATUS_RUNNING;
  }
}
