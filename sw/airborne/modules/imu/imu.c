/*
 * Copyright (C) 2008-2022 The Paparazzi Team
 *                         Freek van Tienen <freek.v.tienen@gmail.com>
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
 * @file modules/imu/imu.c
 * Inertial Measurement Unit interface.
 */

#ifdef BOARD_CONFIG
#include BOARD_CONFIG
#endif

#include "modules/imu/imu.h"
#include "state.h"
#include "modules/core/abi.h"
#include "modules/energy/electrical.h"
#include "mcu_periph/sys_time.h"
#include "filters/notch_filter_tpt.h"

/** Cutoff of each motor's RPM estimate (Hz). Zero disables smoothing. */
#ifndef IMU_RPM_LPF_HZ
#define IMU_RPM_LPF_HZ 150.0f
#endif

/** Reinitialize the estimate after this gap in valid feedback (us). */
#ifndef IMU_RPM_TIMEOUT_US
#define IMU_RPM_TIMEOUT_US 100000U
#endif

/** Select one RPM feedback source, or accept all global actuator indices. */
#ifndef IMU_RPM_FEEDBACK_ID
#define IMU_RPM_FEEDBACK_ID ABI_BROADCAST
#endif

/* IMU_GYRO_RPM_HARMONICS, IMU_ACCEL_RPM_HARMONICS and IMU_RPM_NB_MOTORS are in imu.h */
#ifndef IMU_RPM_NOTCH_Q
#define IMU_RPM_NOTCH_Q 5.0f
#endif
#ifndef IMU_RPM_NOTCH_MIN_HZ
#define IMU_RPM_NOTCH_MIN_HZ 100.0f
#endif
#ifndef IMU_RPM_NOTCH_FADE_HZ
#define IMU_RPM_NOTCH_FADE_HZ 50.0f
#endif
/** Only recompute notch coefficients when a harmonic moved more than this (Hz). */
#ifndef IMU_RPM_NOTCH_RETUNE_HZ
#define IMU_RPM_NOTCH_RETUNE_HZ 0.5f
#endif
/** Retune all notches when the sensor rate drifts by more than this relative amount. */
#ifndef IMU_RPM_NOTCH_RATE_TOL
#define IMU_RPM_NOTCH_RATE_TOL 0.01f
#endif
#if IMU_GYRO_RPM_HARMONICS > IMU_ACCEL_RPM_HARMONICS
#define IMU_RPM_NOTCH_HARMONICS IMU_GYRO_RPM_HARMONICS
#else
#define IMU_RPM_NOTCH_HARMONICS IMU_ACCEL_RPM_HARMONICS
#endif

/** By default disable IMU integration calculations */
#ifndef IMU_INTEGRATION
#define IMU_INTEGRATION false
#endif

/** Window to measure the sample rate for the integration (us) */
#ifndef IMU_RATE_EST_WINDOW
#define IMU_RATE_EST_WINDOW 1000000
#endif

/** Low-pass factor of the measured sample rate per window (0.1: averaged over ~10 windows) */
#ifndef IMU_RATE_EST_ALPHA
#define IMU_RATE_EST_ALPHA 0.1f
#endif

/** Maximum relative deviation of the measured sample rate from the calibrated sample_freq or driver rate */
#ifndef IMU_RATE_EST_BOUND
#define IMU_RATE_EST_BOUND 0.03f
#endif

/** Timestamp jitter (us) allowed before a callback interval is seen as a gap with lost samples */
#ifndef IMU_RATE_EST_JITTER
#define IMU_RATE_EST_JITTER 2000
#endif

/** Number of accepted windows after which the measured sample rate is reported once (INFO_MSG) */
#ifndef IMU_RATE_EST_REPORT
#define IMU_RATE_EST_REPORT 30
#endif

/** Report the measured sample rates (INFO_MSG), debug only (rejected rates are always reported) */
#ifndef IMU_RATE_EST_INFO
#define IMU_RATE_EST_INFO false
#endif

/** By default gyro signs are positive for single IMU with old format or defaults */
#if defined(IMU_GYRO_CALIB) && (defined(IMU_GYRO_P_SIGN) || defined(IMU_GYRO_Q_SIGN) || defined(IMU_GYRO_R_SIGN))
#warning "The IMU_GYRO_?_SIGN's aren't compatible with the IMU_GYRO_CALIB define in the airframe"
#endif
#ifndef IMU_GYRO_P_SIGN
#define IMU_GYRO_P_SIGN 1
#endif
#ifndef IMU_GYRO_Q_SIGN
#define IMU_GYRO_Q_SIGN 1
#endif
#ifndef IMU_GYRO_R_SIGN
#define IMU_GYRO_R_SIGN 1
#endif

/** Default gyro calibration is for single IMU with old format */
#if defined(IMU_GYRO_P_NEUTRAL) || defined(IMU_GYRO_Q_NEUTRAL) || defined(IMU_GYRO_R_NEUTRAL)
#define GYRO_NEUTRAL {IMU_GYRO_P_NEUTRAL, IMU_GYRO_Q_NEUTRAL, IMU_GYRO_R_NEUTRAL}
PRINT_CONFIG_MSG("Using single IMU gyro neutral calibration")
#endif

#if defined(IMU_GYRO_P_SENS) ||  defined(IMU_GYRO_Q_SENS) || defined(IMU_GYRO_R_SENS)
#define GYRO_SCALE {{IMU_GYRO_P_SIGN*IMU_GYRO_P_SENS_NUM, IMU_GYRO_Q_SIGN*IMU_GYRO_Q_SENS_NUM, IMU_GYRO_R_SIGN*IMU_GYRO_R_SENS_NUM}, {IMU_GYRO_P_SENS_DEN, IMU_GYRO_Q_SENS_DEN, IMU_GYRO_R_SENS_DEN}}
PRINT_CONFIG_MSG("Using single IMU gyro sensitivity calibration")
#endif

#if defined(GYRO_NEUTRAL) && defined(GYRO_SCALE)
#define IMU_GYRO_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.neutral=true, .scale=true}, .neutral=GYRO_NEUTRAL, .scale=GYRO_SCALE}}
#elif defined(GYRO_NEUTRAL)
#define IMU_GYRO_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.neutral=true}, .neutral=GYRO_NEUTRAL}}
#elif defined(GYRO_SCALE)
#define IMU_GYRO_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.scale=true}, .scale=GYRO_SCALE}}
#elif !defined(IMU_GYRO_CALIB)
#define IMU_GYRO_CALIB {}
#endif

#if defined(IMU_IMU_ACCEL_CALIB)
#error IMU_IMU_ACCEL_CALIB defined. Rename it "ACCEL_CALIB" if your calibration is in a section with the "IMU_" prefix.
#endif

/** By default accel signs are positive for single IMU with old format and defaults */
#if defined(IMU_ACCEL_CALIB) && (defined(IMU_ACCEL_X_SIGN) || defined(IMU_ACCEL_Y_SIGN) || defined(IMU_ACCEL_Z_SIGN))
#warning "The IMU_ACCEL_?_SIGN's aren't compatible with the IMU_ACCEL_CALIB define in the airframe"
#endif
#ifndef IMU_ACCEL_X_SIGN
#define IMU_ACCEL_X_SIGN 1
#endif
#ifndef IMU_ACCEL_Y_SIGN
#define IMU_ACCEL_Y_SIGN 1
#endif
#ifndef IMU_ACCEL_Z_SIGN
#define IMU_ACCEL_Z_SIGN 1
#endif

/** Default accel calibration is for single IMU with old format */
#if defined(IMU_ACCEL_X_NEUTRAL) || defined(IMU_ACCEL_Y_NEUTRAL) || defined(IMU_ACCEL_Z_NEUTRAL)
#define ACCEL_NEUTRAL {IMU_ACCEL_X_NEUTRAL, IMU_ACCEL_Y_NEUTRAL, IMU_ACCEL_Z_NEUTRAL}
PRINT_CONFIG_MSG("Using single IMU accel neutral calibration")
#endif

#if defined(IMU_ACCEL_X_SENS) ||  defined(IMU_ACCEL_Y_SENS) || defined(IMU_ACCEL_Z_SENS)
#define ACCEL_SCALE {{IMU_ACCEL_X_SIGN*IMU_ACCEL_X_SENS_NUM, IMU_ACCEL_Y_SIGN*IMU_ACCEL_Y_SENS_NUM, IMU_ACCEL_Z_SIGN*IMU_ACCEL_Z_SENS_NUM}, {IMU_ACCEL_X_SENS_DEN, IMU_ACCEL_Y_SENS_DEN, IMU_ACCEL_Z_SENS_DEN}}
PRINT_CONFIG_MSG("Using single IMU accel sensitivity calibration")
#endif

#if defined(ACCEL_NEUTRAL) && defined(ACCEL_SCALE)
#define IMU_ACCEL_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.neutral=true, .scale=true}, .neutral=ACCEL_NEUTRAL, .scale=ACCEL_SCALE}}
#elif defined(ACCEL_NEUTRAL)
#define IMU_ACCEL_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.neutral=true}, .neutral=ACCEL_NEUTRAL}}
#elif defined(ACCEL_SCALE)
#define IMU_ACCEL_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.scale=true}, .scale=ACCEL_SCALE}}
#elif !defined(IMU_ACCEL_CALIB)
#define IMU_ACCEL_CALIB {}
#endif

/** By default mag signs are positive for single IMU with old format and defaults */
#if defined(IMU_MAG_CALIB) && (defined(IMU_MAG_X_SIGN) || defined(IMU_MAG_Y_SIGN) || defined(IMU_MAG_Z_SIGN))
#warning "The IMU_MAG_?_SIGN's aren't compatible with the IMU_MAG_CALIB define in the airframe"
#endif
#ifndef IMU_MAG_X_SIGN
#define IMU_MAG_X_SIGN 1
#endif
#ifndef IMU_MAG_Y_SIGN
#define IMU_MAG_Y_SIGN 1
#endif
#ifndef IMU_MAG_Z_SIGN
#define IMU_MAG_Z_SIGN 1
#endif

/** Default mag calibration is for single IMU with old format */
#if defined(IMU_MAG_X_NEUTRAL) || defined(IMU_MAG_Y_NEUTRAL) || defined(IMU_MAG_Z_NEUTRAL)
#define MAG_NEUTRAL {IMU_MAG_X_NEUTRAL, IMU_MAG_Y_NEUTRAL, IMU_MAG_Z_NEUTRAL}
PRINT_CONFIG_MSG("Using single IMU mag neutral calibration")
#endif

#if defined(IMU_MAG_X_SENS) ||  defined(IMU_MAG_Y_SENS) || defined(IMU_MAG_Z_SENS)
#define MAG_SCALE {{IMU_MAG_X_SIGN*IMU_MAG_X_SENS_NUM, IMU_MAG_Y_SIGN*IMU_MAG_Y_SENS_NUM, IMU_MAG_Z_SIGN*IMU_MAG_Z_SENS_NUM}, {IMU_MAG_X_SENS_DEN, IMU_MAG_Y_SENS_DEN, IMU_MAG_Z_SENS_DEN}}
PRINT_CONFIG_MSG("Using single IMU mag sensitivity calibration")
#endif

#if defined(MAG_NEUTRAL) && defined(MAG_SCALE)
#define IMU_MAG_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.neutral=true, .scale=true}, .neutral=MAG_NEUTRAL, .scale=MAG_SCALE}}
#elif defined(MAG_NEUTRAL)
#define IMU_MAG_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.neutral=true}, .neutral=MAG_NEUTRAL}}
#elif defined(MAG_SCALE)
#define IMU_MAG_CALIB {{.abi_id=ABI_BROADCAST, .calibrated={.scale=true}, .scale=MAG_SCALE}}
#elif !defined(IMU_MAG_CALIB)
#define IMU_MAG_CALIB {}
#endif


/** Default body to imu is 0 (radians) */
#if !defined(IMU_BODY_TO_IMU_PHI) && !defined(IMU_BODY_TO_IMU_THETA) && !defined(IMU_BODY_TO_IMU_PSI)
#define IMU_BODY_TO_IMU_PHI   0
#define IMU_BODY_TO_IMU_THETA 0
#define IMU_BODY_TO_IMU_PSI   0
#endif
PRINT_CONFIG_VAR(IMU_BODY_TO_IMU_PHI)
PRINT_CONFIG_VAR(IMU_BODY_TO_IMU_THETA)
PRINT_CONFIG_VAR(IMU_BODY_TO_IMU_PSI)

/** Which gyro measurements to send over telemetry/logging */
#ifndef IMU_GYRO_ABI_SEND_ID
#define IMU_GYRO_ABI_SEND_ID  ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(IMU_GYRO_ABI_SEND_ID)

/** Which accel measurements to send over telemetry/logging */
#ifndef IMU_ACCEL_ABI_SEND_ID
#define IMU_ACCEL_ABI_SEND_ID ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(IMU_ACCEL_ABI_SEND_ID)

/** Which mag measurements to send over telemetry/logging */
#ifndef IMU_MAG_ABI_SEND_ID
#define IMU_MAG_ABI_SEND_ID   ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(IMU_MAG_ABI_SEND_ID)

/** By default log highspeed on the flightrecorder */
#ifndef IMU_LOG_HIGHSPEED_DEVICE
#define IMU_LOG_HIGHSPEED_DEVICE flightrecorder_sdlog
#endif


#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"

static void send_accel_raw(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.accel_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  pprz_msg_send_IMU_ACCEL_RAW(trans, dev, AC_ID, &imu.accels[id].abi_id, &imu.accels[id].temperature,
                              &imu.accels[id].unscaled.x, &imu.accels[id].unscaled.y, &imu.accels[id].unscaled.z);
  if(imu.accel_abi_send_id != ABI_BROADCAST && imu.accels[id].abi_id == imu.accel_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.accels[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_accel_scaled(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.accel_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  pprz_msg_send_IMU_ACCEL_SCALED(trans, dev, AC_ID, &imu.accels[id].abi_id,
                                 &imu.accels[id].scaled.x, &imu.accels[id].scaled.y, &imu.accels[id].scaled.z);
  if(imu.accel_abi_send_id != ABI_BROADCAST && imu.accels[id].abi_id == imu.accel_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.accels[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_accel(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.accel_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  struct FloatVect3 accel_float;
  ACCELS_FLOAT_OF_BFP(accel_float, imu.accels[id].scaled);
  pprz_msg_send_IMU_ACCEL(trans, dev, AC_ID, &imu.accels[id].abi_id,
                          &accel_float.x, &accel_float.y, &accel_float.z);
  if(imu.accel_abi_send_id != ABI_BROADCAST && imu.accels[id].abi_id == imu.accel_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.accels[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_gyro_raw(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.gyro_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  pprz_msg_send_IMU_GYRO_RAW(trans, dev, AC_ID, &imu.gyros[id].abi_id, &imu.gyros[id].temperature,
                             &imu.gyros[id].unscaled.p, &imu.gyros[id].unscaled.q, &imu.gyros[id].unscaled.r);
  if(imu.gyro_abi_send_id != ABI_BROADCAST && imu.gyros[id].abi_id == imu.gyro_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.gyros[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_gyro_scaled(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.gyro_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  pprz_msg_send_IMU_GYRO_SCALED(trans, dev, AC_ID, &imu.gyros[id].abi_id,
                                &imu.gyros[id].scaled.p, &imu.gyros[id].scaled.q, &imu.gyros[id].scaled.r);
  if(imu.gyro_abi_send_id != ABI_BROADCAST && imu.gyros[id].abi_id == imu.gyro_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.gyros[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_gyro(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.gyro_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  struct FloatRates gyro_float;
  RATES_FLOAT_OF_BFP(gyro_float, imu.gyros[id].scaled);
  pprz_msg_send_IMU_GYRO(trans, dev, AC_ID, &imu.gyros[id].abi_id,
                         &gyro_float.p, &gyro_float.q, &gyro_float.r);
  if(imu.gyro_abi_send_id != ABI_BROADCAST && imu.gyros[id].abi_id == imu.gyro_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.gyros[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_mag_raw(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.mag_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  pprz_msg_send_IMU_MAG_RAW(trans, dev, AC_ID, &imu.mags[id].abi_id,
                            &imu.mags[id].unscaled.x, &imu.mags[id].unscaled.y, &imu.mags[id].unscaled.z);
  if(imu.mag_abi_send_id != ABI_BROADCAST && imu.mags[id].abi_id == imu.mag_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.mags[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_mag_scaled(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.mag_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  pprz_msg_send_IMU_MAG_SCALED(trans, dev, AC_ID, &imu.mags[id].abi_id ,
                               &imu.mags[id].scaled.x, &imu.mags[id].scaled.y, &imu.mags[id].scaled.z);
  if(imu.mag_abi_send_id != ABI_BROADCAST && imu.mags[id].abi_id == imu.mag_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.mags[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_mag(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.mag_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  struct FloatVect3 mag_float;
  MAGS_FLOAT_OF_BFP(mag_float, imu.mags[id].scaled);
  pprz_msg_send_IMU_MAG(trans, dev, AC_ID, &imu.mags[id].abi_id,
                        &mag_float.x, &mag_float.y, &mag_float.z);
  if(imu.mag_abi_send_id != ABI_BROADCAST && imu.mags[id].abi_id == imu.mag_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.mags[id].abi_id == ABI_DISABLE)
    id = 0;
}

static void send_mag_current(struct transport_tx *trans, struct link_device *dev)
{
  if(imu.mag_abi_send_id == ABI_DISABLE)
    return;
  static uint8_t id = 0;
  pprz_msg_send_IMU_MAG_CURRENT_CALIBRATION(trans, dev, AC_ID,
      &imu.mags[id].abi_id,
      &imu.mags[id].unscaled.x,
      &imu.mags[id].unscaled.y,
      &imu.mags[id].unscaled.z,
      &electrical.current);
  if(imu.mag_abi_send_id != ABI_BROADCAST && imu.mags[id].abi_id == imu.mag_abi_send_id)
    return;
  id++;
  if(id >= IMU_MAX_SENSORS || imu.mags[id].abi_id == ABI_DISABLE)
    id = 0;
}

#endif /* PERIODIC_TELEMETRY */

#if USE_SHELL
#include "modules/core/shell.h"
#include "printf.h"
#include "string.h"

static void show_calibrated(shell_stream_t *sh, struct imu_calib_t *calibrated) {
  chprintf(sh, "  calibrated: neutral %d, scale %d, scale_f %d, rotation %d, current %d, filter %d\r\n",
      calibrated->neutral, calibrated->scale, calibrated->scale_f, calibrated->rotation, calibrated->current, calibrated->filter);
}

static void show_vect3(shell_stream_t *sh, char* name, struct Int32Vect3 *v) {
  chprintf(sh, "  %s: %ld, %ld, %ld\r\n", name, v->x, v->y, v->z);
}

static void show_vect3f(shell_stream_t *sh, char* name, struct FloatVect3 *v) {
  chprintf(sh, "  %s: %f, %f, %f\r\n", name, v->x, v->y, v->z);
}

static void show_rates(shell_stream_t *sh, char* name, struct Int32Rates *r) {
  chprintf(sh, "  %s: %ld, %ld, %ld\r\n", name, r->p, r->q, r->r);
}

static void show_ratesf(shell_stream_t *sh, char* name, struct FloatRates *r) {
  chprintf(sh, "  %s: %f, %f, %f\r\n", name, r->p, r->q, r->r);
}


static void show_matrix(shell_stream_t *sh, char* name, struct Int32RMat *m) {
  chprintf(sh, "  %s:\r\n", name);
  chprintf(sh, "    %ld, %ld, %ld\r\n", MAT33_ELMT(*m, 0, 0), MAT33_ELMT(*m, 0, 1), MAT33_ELMT(*m, 0, 2));
  chprintf(sh, "    %ld, %ld, %ld\r\n", MAT33_ELMT(*m, 1, 0), MAT33_ELMT(*m, 1, 1), MAT33_ELMT(*m, 1, 2));
  chprintf(sh, "    %ld, %ld, %ld\r\n", MAT33_ELMT(*m, 2, 0), MAT33_ELMT(*m, 2, 1), MAT33_ELMT(*m, 2, 2));
}

static void cmd_imu(shell_stream_t *sh, int argc, const char *const argv[])
{
  (void) argv;
  int i = 0;
  if (argc > 0) {
    chprintf(sh, "Usage: imu\r\n");
    return;
  }
  chprintf(sh, "GYRO IMU data\r\n");
  for (i = 0; i < IMU_MAX_SENSORS; i++) {
    if (imu.gyros[i].abi_id != 0) {
#if IMU_INTEGRATION
      chprintf(sh, " Gyro id: %u, time %lu, measured rate %.2f Hz (0: not measured yet)\r\n", imu.gyros[i].abi_id, imu.gyros[i].last_stamp, imu.gyros[i].rate_est.rate);
#else
      chprintf(sh, " Gyro id: %u, time %lu\r\n", imu.gyros[i].abi_id, imu.gyros[i].last_stamp);
#endif
      show_calibrated(sh, &imu.gyros[i].calibrated);
      show_rates(sh, "neutral", &imu.gyros[i].neutral);
      show_ratesf(sh, "scale", &imu.gyros[i].scale_f);
      show_matrix(sh, "body_to_sensor", &imu.gyros[i].body_to_sensor);
      show_rates(sh, "unscaled", &imu.gyros[i].unscaled);
      show_rates(sh, "scaled", &imu.gyros[i].scaled);
      struct FloatRates gf;
      RATES_FLOAT_OF_BFP(gf, imu.gyros[i].scaled);
      chprintf(sh, "  -> gyro (rad/s): %.3f, %.3f, %.3f\r\n", gf.p, gf.q, gf.r);
    }
  }
  chprintf(sh, "ACCEL IMU data\r\n");
  for (i = 0; i < IMU_MAX_SENSORS; i++) {
    if (imu.accels[i].abi_id != 0) {
#if IMU_INTEGRATION
      chprintf(sh, " Accel id: %u, time %lu, measured rate %.2f Hz (0: not measured yet)\r\n", imu.accels[i].abi_id, imu.accels[i].last_stamp, imu.accels[i].rate_est.rate);
#else
      chprintf(sh, " Accel id: %u, time %lu\r\n", imu.accels[i].abi_id, imu.accels[i].last_stamp);
#endif
      show_calibrated(sh, &imu.accels[i].calibrated);
      show_vect3(sh, "neutral", &imu.accels[i].neutral);
      show_vect3f(sh, "scale", &imu.accels[i].scale_f);
      show_matrix(sh, "body_to_sensor", &imu.accels[i].body_to_sensor);
      show_vect3(sh, "unscaled", &imu.accels[i].unscaled);
      show_vect3(sh, "scaled", &imu.accels[i].scaled);
      struct FloatVect3 af;
      ACCELS_FLOAT_OF_BFP(af, imu.accels[i].scaled);
      chprintf(sh, "  -> accel (m/s2): %.3f, %.3f, %.3f\r\n", af.x, af.y, af.z);
    }
  }
  chprintf(sh, "MAG IMU data\r\n");
  for (i = 0; i < IMU_MAX_SENSORS; i++) {
    if (imu.mags[i].abi_id != 0) {
      chprintf(sh, " Mag id: %u\r\n", imu.mags[i].abi_id);
      show_calibrated(sh, &imu.mags[i].calibrated);
      show_vect3(sh, "neutral", &imu.mags[i].neutral);
      show_vect3f(sh, "scale", &imu.mags[i].scale_f);
      show_matrix(sh, "body_to_sensor", &imu.mags[i].body_to_sensor);
      show_vect3(sh, "unscaled", &imu.mags[i].unscaled);
      show_vect3(sh, "scaled", &imu.mags[i].scaled);
      struct FloatVect3 mf;
      MAGS_FLOAT_OF_BFP(mf, imu.mags[i].scaled);
      chprintf(sh, "  -> mag (unit): %.3f, %.3f, %.3f\r\n", mf.x, mf.y, mf.z);
    }
  }
}

#endif

struct Imu imu = {0};
static abi_event imu_gyro_raw_ev, imu_accel_raw_ev, imu_mag_raw_ev;
static void imu_gyro_raw_cb(uint8_t sender_id, uint32_t stamp, struct Int32Rates *data, uint8_t samples, float rate, float temp);
static void imu_accel_raw_cb(uint8_t sender_id, uint32_t stamp, struct Int32Vect3 *data, uint8_t samples, float rate, float temp);
static void imu_mag_raw_cb(uint8_t sender_id, uint32_t stamp, struct Int32Vect3 *data);
static void imu_set_body_to_imu_eulers(struct FloatEulers *body_to_imu_eulers);

#if IMU_RPM_NOTCH_ENABLED
static abi_event act_feedback_ev;
static void act_feedback_cb(uint8_t sender_id, struct act_feedback_t *feedback, uint8_t num_act);

struct imu_rpm_notch_t {
  struct TptNotchCoefficients coeff;
  struct TptNotchState state[3];
  float frequency;                     ///< Unclamped harmonic frequency of the current coefficients (Hz)
  bool enabled;
  bool initialized;
};

struct imu_rpm_notch_bank_t {
  struct imu_rpm_notch_t notch[IMU_RPM_NB_MOTORS][IMU_RPM_NOTCH_HARMONICS];
  float sample_freq;                   ///< Sensor rate of the current coefficients (Hz)
  uint32_t last_update;
};

#if IMU_GYRO_RPM_HARMONICS > 0
static struct imu_rpm_notch_bank_t gyro_rpm_notches[IMU_MAX_SENSORS];
#endif
#if IMU_ACCEL_RPM_HARMONICS > 0
static struct imu_rpm_notch_bank_t accel_rpm_notches[IMU_MAX_SENSORS];
#endif

/** Retune once per sensor batch. Each sensor uses its own rate and state.
 * A zero weight keeps state tracking for smooth fading. Stale telemetry and
 * invalid rates bypass the bank; returning streams restart from their first sample.
 */
static bool imu_rpm_notch_prepare(struct imu_rpm_notch_bank_t *bank, float rate, unsigned harmonics, uint8_t samples)
{
  const uint32_t now = get_sys_time_usec();
  const float max_hz = 0.48f * rate;
  const bool valid_rate = isfinite(rate) && max_hz > IMU_RPM_NOTCH_MIN_HZ && IMU_RPM_NOTCH_MIN_HZ > 0.0f;
  // A normal FIFO batch can span more than the timeout; only reset on extra delay.
  const float batch_us = valid_rate ? samples * (1e6f / rate) : 0.0f;
  const bool reset = now - bank->last_update > batch_us + IMU_RPM_TIMEOUT_US;
  // Measured rates jitter: TPT retunes cleanly, so only retune on real drift, never reset.
  const bool retune_rate = fabsf(rate - bank->sample_freq) > IMU_RPM_NOTCH_RATE_TOL * bank->sample_freq;
  bool enabled = false;
  for (unsigned motor = 0; motor < IMU_RPM_NB_MOTORS; motor++) {
    const struct imu_rpm_t *rpm = &imu.motor_rpm[motor];
    const bool fresh = rpm->initialized && now - rpm->last_stamp <= IMU_RPM_TIMEOUT_US;
    for (unsigned h = 0; h < IMU_RPM_NOTCH_HARMONICS; h++) {
      struct imu_rpm_notch_t *notch = &bank->notch[motor][h];
      if (!valid_rate || !fresh || h >= harmonics) {
        notch->enabled = false;
        notch->initialized = false;
        continue;
      }
      const float frequency = (h + 1) * rpm->rpm / 60.0f;
      // RPM is a continuous float: a tolerance keeps the coefficient cache (and tanf) effective.
      if (reset || retune_rate || !notch->enabled ||
          fabsf(frequency - notch->frequency) > IMU_RPM_NOTCH_RETUNE_HZ) {
        const float centre = fminf(fmaxf(frequency, IMU_RPM_NOTCH_MIN_HZ), max_hz);
        // Fade at both ends of this sensor's usable frequency band.
        float weight = frequency > IMU_RPM_NOTCH_MIN_HZ && frequency < max_hz ? 1.0f : 0.0f;
        if (IMU_RPM_NOTCH_FADE_HZ > 0.0f) {
          const float margin = fminf(frequency - IMU_RPM_NOTCH_MIN_HZ, max_hz - frequency);
          weight = fminf(fmaxf(margin / IMU_RPM_NOTCH_FADE_HZ, 0.0f), 1.0f);
        }
        notch->enabled = tpt_notch_set_parameters(&notch->coeff, centre, IMU_RPM_NOTCH_Q, rate, weight);
        notch->frequency = frequency;
      }
      if (reset || !notch->enabled) {
        notch->initialized = false;
      }
      enabled |= notch->enabled;
    }
  }
  if (reset || retune_rate) {
    bank->sample_freq = rate;
  }
  bank->last_update = now;
  return enabled;
}

/** Cascade all motor/harmonic notches in float, sharing coefficients across axes. */
static void imu_rpm_notch_apply(struct imu_rpm_notch_bank_t *bank, float sample[3])
{
  for (unsigned motor = 0; motor < IMU_RPM_NB_MOTORS; motor++) {
    for (unsigned h = 0; h < IMU_RPM_NOTCH_HARMONICS; h++) {
      struct imu_rpm_notch_t *notch = &bank->notch[motor][h];
      if (!notch->enabled) {
        continue;
      }
      for (unsigned axis = 0; axis < 3; axis++) {
        if (!notch->initialized) {
          tpt_notch_reset(&notch->state[axis], sample[axis]);
        }
        sample[axis] = tpt_notch_apply(&notch->coeff, &notch->state[axis], sample[axis]);
      }
      notch->initialized = true;
    }
  }
}
#endif

/**
 * @brief Initialize the lowpass filters of a sensor on its first sample
 * @param filter The 3 filters of the sensor
 * @param freq The cutoff frequency (Hz)
 * @param sample_freq The sample frequency (Hz)
 * @param init The first sample to start the filters from
 * @return true if the filter is valid, false (filter disabled) if a frequency is not set or invalid
 */
static bool imu_filter_init(Butterworth2LowPass filter[3], float freq, float sample_freq, const float init[3])
{
  if (!(freq > 0.f) || !(sample_freq > 0.f) || !isfinite(sample_freq)) {
    return false;
  }
  float tau = 1.0 / (2.0 * M_PI * freq);
  float sample_time = 1.0 / sample_freq;
  for (uint8_t j = 0; j < 3; j++) {
    init_butterworth_2_low_pass(&filter[j], tau, sample_time, init[j]);
  }
  return true;
}

#if IMU_INTEGRATION
#include "modules/datalink/downlink.h"
#include "modules/loggers/flight_recorder.h"
#include <stdio.h>

/**
 * @brief Send a message about the measured sample rate to the GCS (and the flight recorder log)
 * @param name The sensor type
 * @param id The ABI id of the sensor
 * @param rate The measured rate (Hz)
 * @param ref The reference rate (Hz)
 * @param rejected The measured rate is rejected (warning), else it is reported
 */
static void imu_rate_est_info(const char *name, uint8_t id, float rate, float ref, bool rejected)
{
  char msg[100];
  int len;
  if(rejected) {
    len = snprintf(msg, sizeof(msg), "IMU %s %u: measured rate %.2f Hz rejected, too far from %.2f Hz (check sample_freq)",
                   name, id, rate, ref);
  } else {
    len = snprintf(msg, sizeof(msg), "IMU %s %u: measured rate %.2f Hz (ref %.2f Hz)", name, id, rate, ref);
  }
  if(len <= 0) {
    return;
  }
  len = Min(len, (int)sizeof(msg) - 1);
  DOWNLINK_SEND_INFO_MSG(DefaultChannel, DefaultDevice, len, msg);
#if FLIGHTRECORDER_SDLOG
  pprz_msg_send_INFO_MSG(&pprzlog_tp.trans_tx, &flightrecorder_sdlog.device, AC_ID, len, msg);
#endif
}

/**
 * @brief Measure the sample rate from the number of samples against the timestamps
 * The timestamps (us, MCU crystal) jitter with the scheduling, but only the window ends count, so the error
 * is about 2 * jitter / window, further averaged by the low-pass over the windows (consecutive windows share
 * their ends). Windows with a gap (lost samples, e.g. a FIFO overflow) or out of bounds are discarded.
 * The measured rate is reported once after IMU_RATE_EST_REPORT windows (if IMU_RATE_EST_INFO), and a warning is sent once
 * if a window is rejected for being out of bounds (e.g. a wrong calibrated sample_freq).
 * @param est The rate estimator of the sensor
 * @param name The sensor type for the messages
 * @param id The ABI id of the sensor for the messages
 * @param ref The reference rate (Hz), the calibrated sample_freq or the driver rate
 * @param stamp The timestamp of this callback (us)
 * @param last_stamp The timestamp of the previous callback (us), 0 if none
 * @param samples The number of samples in this callback
 * @return The measured rate if it is within IMU_RATE_EST_BOUND of the reference, else the reference,
 *         0 if there is no valid previous timestamp (nothing to integrate)
 */
static float imu_rate_est_update(struct imu_rate_est_t *est, const char *name, uint8_t id, float ref,
                                 uint32_t stamp, uint32_t last_stamp, uint8_t samples)
{
  if(!isfinite(ref) || !(ref > 0.f)) {
    return ref;
  }

  // No previous timestamp or the timer overflowed
  if(last_stamp == 0 || stamp <= last_stamp) {
    est->start = stamp;
    est->samples = 0;
    return 0.f;
  }

  const float bound = IMU_RATE_EST_BOUND * ref;
  const float max_interval = samples * (1e6f / ref) * (1.f + IMU_RATE_EST_BOUND) + IMU_RATE_EST_JITTER;
  if((float)(stamp - last_stamp) > max_interval) {
    // Start a new window from this callback (its samples are from before the timestamp)
    est->start = stamp;
    est->samples = 0;
  } else {
    est->samples += samples;
    const uint32_t window = stamp - est->start;
    if(window >= IMU_RATE_EST_WINDOW) {
      const float window_rate = (float)est->samples * 1e6f / (float)window;
      if(fabsf(window_rate - ref) <= bound) {
        est->rate = (est->rate > 0.f) ? est->rate + IMU_RATE_EST_ALPHA * (window_rate - est->rate) : window_rate;
        if(IMU_RATE_EST_INFO && est->windows < IMU_RATE_EST_REPORT && ++est->windows == IMU_RATE_EST_REPORT) {
          imu_rate_est_info(name, id, est->rate, ref, false);
        }
      } else if(!est->rejected) {
        est->rejected = true;
        imu_rate_est_info(name, id, window_rate, ref, true);
      }
      est->start = stamp;
      est->samples = 0;
    }
  }

  return (est->rate > 0.f && fabsf(est->rate - ref) <= bound) ? est->rate : ref;
}

/**
 * @brief Trapezoidal integration of one sample in the sensor frame
 * With a coning correction (as in PX4 IntegratorConing) if beta is not NULL:
 * beta += 0.5 * (alpha + last_delta / 6) x delta, alpha += delta
 * @param alpha The integrated value
 * @param beta The coning correction (NULL to disable)
 * @param last_sample The previous sample, updated to the new sample
 * @param last_delta The previous delta for the coning correction, updated (unused without beta)
 * @param sample The new sample
 * @param dt The sample time (s)
 */
static inline void imu_integrate_sample(struct FloatVect3 *alpha, struct FloatVect3 *beta, struct FloatVect3 *last_sample,
                                        struct FloatVect3 *last_delta, const struct FloatVect3 *sample, float dt)
{
  struct FloatVect3 delta;
  VECT3_SUM(delta, *last_sample, *sample);
  VECT3_SMUL(delta, delta, 0.5f * dt);
  if(beta != NULL) {
    struct FloatVect3 coning_arm, coning;
    VECT3_SUM_SCALED(coning_arm, *alpha, *last_delta, 1.f / 6.f);
    VECT3_CROSS_PRODUCT(coning, coning_arm, delta);
    VECT3_ADD_SCALED(*beta, coning, 0.5f);
    *last_delta = delta;
  }
  VECT3_ADD(*alpha, delta);
  *last_sample = *sample;
}
#endif

/*
 * Preflight check: warn for accelerometers and magnetometers that send data without a calibration
 * in the airframe (IMU_ACCEL_CALIB, IMU_MAG_CALIB), the estimators (e.g. ins_ekf2) need it.
 * Not for the simulated sensors of NPS and HITL (IMU_NPS_ID), which are ideal.
 */
#if PREFLIGHT_CHECKS
#include "modules/checks/preflight_checks.h"

static struct preflight_check_t imu_pfc;

static void imu_preflight(struct preflight_result_t *result)
{
  uint16_t fail_cnt = result->fail_cnt;
  uint16_t warning_cnt = result->warning_cnt;
  for (uint8_t i = 0; i < IMU_MAX_SENSORS; i++) {
    // only the real sensors that sent data (their ABI id is then set)
    if (imu.accels[i].abi_id != ABI_DISABLE && imu.accels[i].abi_id != ABI_BROADCAST && imu.accels[i].abi_id != IMU_NPS_ID
        && !(imu.accels[i].calibrated.neutral && imu.accels[i].calibrated.scale_f)) {
      preflight_warning(result, "IMU accel %d not calibrated", imu.accels[i].abi_id);
    }
    if (imu.mags[i].abi_id != ABI_DISABLE && imu.mags[i].abi_id != ABI_BROADCAST && imu.mags[i].abi_id != IMU_NPS_ID
        && !(imu.mags[i].calibrated.neutral && imu.mags[i].calibrated.scale_f)) {
      preflight_warning(result, "IMU mag %d not calibrated", imu.mags[i].abi_id);
    }
  }
  if (result->fail_cnt == fail_cnt && result->warning_cnt == warning_cnt) {
    preflight_success(result, "IMU calibrated");
  }
}
#endif

void imu_init(void)
{
  // Set the Body to IMU rotation
  struct FloatEulers body_to_imu_eulers = {IMU_BODY_TO_IMU_PHI, IMU_BODY_TO_IMU_THETA, IMU_BODY_TO_IMU_PSI};
  orientationSetEulers_f(&imu.body_to_imu, &body_to_imu_eulers);
  struct Int32RMat *body_to_imu_rmat = orientationGetRMat_i(&imu.body_to_imu);


  // Set the calibrated sensors
  struct Int32RMat body_to_sensor;
  const struct imu_gyro_t gyro_calib[] = IMU_GYRO_CALIB;
  const struct imu_accel_t accel_calib[] = IMU_ACCEL_CALIB;
  const struct imu_mag_t mag_calib[] = IMU_MAG_CALIB;
  const uint8_t gyro_calib_len = sizeof(gyro_calib) / sizeof(struct imu_gyro_t);
  const uint8_t accel_calib_len = sizeof(accel_calib) / sizeof(struct imu_accel_t);
  const uint8_t mag_calib_len = sizeof(mag_calib) / sizeof(struct imu_mag_t);

  // Initialize the sensors to default values
  for(uint8_t i = 0; i < IMU_MAX_SENSORS; i++) {
    /* Copy gyro calibration if needed */
    if(i >= gyro_calib_len) {
      imu.gyros[i].abi_id = ABI_DISABLE;
      imu.gyros[i].calibrated.neutral = false;
      imu.gyros[i].calibrated.scale = false;
      imu.gyros[i].calibrated.scale_f = false;
      imu.gyros[i].calibrated.rotation = false;
      imu.gyros[i].calibrated.rot_euler = false;
      imu.gyros[i].calibrated.filter = false;
    } else {
      imu.gyros[i] = gyro_calib[i];
    }

    // Set the default safe values if not calibrated
    if(!imu.gyros[i].calibrated.neutral) {
      INT_RATES_ZERO(imu.gyros[i].neutral);
    }

    if(!imu.gyros[i].calibrated.scale_f) {
      if(imu.gyros[i].calibrated.scale) {
        imu.gyros[i].scale_f.p = (float)imu.gyros[i].scale[0].p / (float)imu.gyros[i].scale[1].p;
        imu.gyros[i].scale_f.q = (float)imu.gyros[i].scale[0].q / (float)imu.gyros[i].scale[1].q;
        imu.gyros[i].scale_f.r = (float)imu.gyros[i].scale[0].r / (float)imu.gyros[i].scale[1].r;
        imu.gyros[i].calibrated.scale_f = true;
      } else {
        RATES_ASSIGN(imu.gyros[i].scale_f, IMU_GYRO_P_SIGN, IMU_GYRO_Q_SIGN, IMU_GYRO_R_SIGN);
      }
    }

    if(!imu.gyros[i].calibrated.rotation) {
      if (imu.gyros[i].calibrated.rot_euler) {
        struct Int32Eulers eulers_i;
        EULERS_BFP_OF_REAL(eulers_i, imu.gyros[i].body_to_sensor_f);
        int32_rmat_of_eulers(&imu.gyros[i].body_to_sensor, &eulers_i);
        imu.gyros[i].calibrated.rotation = true;
      } else {
        int32_rmat_identity(&imu.gyros[i].body_to_sensor);
      }
    }
    imu.gyros[i].last_stamp = 0;
    FLOAT_VECT3_ZERO(imu.gyros[i].last_sample);
    FLOAT_VECT3_ZERO(imu.gyros[i].last_delta_alpha);
    imu.gyros[i].rate_est = (struct imu_rate_est_t) {0};
    int32_rmat_comp(&body_to_sensor, body_to_imu_rmat, &imu.gyros[i].body_to_sensor);
    RMAT_COPY(imu.gyros[i].body_to_sensor, body_to_sensor);

    /* Copy accel calibration if needed */
    if(i >= accel_calib_len) {
      imu.accels[i].abi_id = ABI_DISABLE;
      imu.accels[i].calibrated.neutral = false;
      imu.accels[i].calibrated.scale = false;
      imu.accels[i].calibrated.scale_f = false;
      imu.accels[i].calibrated.rotation = false;
      imu.accels[i].calibrated.rot_euler = false;
      imu.accels[i].calibrated.filter = false;
    } else {
      imu.accels[i] = accel_calib[i];
    }

    // Set the default safe values if not calibrated
    if(!imu.accels[i].calibrated.neutral) {
      INT_VECT3_ZERO(imu.accels[i].neutral);
    }

    if(!imu.accels[i].calibrated.scale_f) {
      if(imu.accels[i].calibrated.scale) {
        imu.accels[i].scale_f.x = (float)imu.accels[i].scale[0].x / (float)imu.accels[i].scale[1].x;
        imu.accels[i].scale_f.y = (float)imu.accels[i].scale[0].y / (float)imu.accels[i].scale[1].y;
        imu.accels[i].scale_f.z = (float)imu.accels[i].scale[0].z / (float)imu.accels[i].scale[1].z;
        imu.accels[i].calibrated.scale_f = true;
      } else {
        VECT3_ASSIGN(imu.accels[i].scale_f, IMU_ACCEL_X_SIGN, IMU_ACCEL_Y_SIGN, IMU_ACCEL_Z_SIGN);
      }
    }

    if(!imu.accels[i].calibrated.rotation) {
      if (imu.accels[i].calibrated.rot_euler) {
        struct Int32Eulers eulers_i;
        EULERS_BFP_OF_REAL(eulers_i, imu.accels[i].body_to_sensor_f);
        int32_rmat_of_eulers(&imu.accels[i].body_to_sensor, &eulers_i);
        imu.accels[i].calibrated.rotation = true;
      } else {
        int32_rmat_identity(&imu.accels[i].body_to_sensor);
      }
    }
    imu.accels[i].last_stamp = 0;
    FLOAT_VECT3_ZERO(imu.accels[i].last_sample);
    imu.accels[i].rate_est = (struct imu_rate_est_t) {0};
    int32_rmat_comp(&body_to_sensor, body_to_imu_rmat, &imu.accels[i].body_to_sensor);
    RMAT_COPY(imu.accels[i].body_to_sensor, body_to_sensor);

    /* Copy mag calibrated if needed */
    if(i >= mag_calib_len) {
      imu.mags[i].abi_id = ABI_DISABLE;
      imu.mags[i].calibrated.neutral = false;
      imu.mags[i].calibrated.scale = false;
      imu.mags[i].calibrated.scale_f = false;
      imu.mags[i].calibrated.rotation = false;
      imu.mags[i].calibrated.rot_euler = false;
      imu.mags[i].calibrated.current = false;
      imu.mags[i].strength = 0;
    } else {
      imu.mags[i] = mag_calib[i];
    }

    // Set the default safe values if not calibrated
    if(!imu.mags[i].calibrated.neutral) {
      INT_VECT3_ZERO(imu.mags[i].neutral);
    }

    if(!imu.mags[i].calibrated.scale_f) {
      if(imu.mags[i].calibrated.scale) {
        imu.mags[i].scale_f.x = (float)imu.mags[i].scale[0].x / (float)imu.mags[i].scale[1].x;
        imu.mags[i].scale_f.y = (float)imu.mags[i].scale[0].y / (float)imu.mags[i].scale[1].y;
        imu.mags[i].scale_f.z = (float)imu.mags[i].scale[0].z / (float)imu.mags[i].scale[1].z;
        imu.mags[i].calibrated.scale_f = true;
      }else {
        VECT3_ASSIGN(imu.mags[i].scale_f, IMU_MAG_X_SIGN, IMU_MAG_Y_SIGN, IMU_MAG_Z_SIGN);
      }
    }
    if(!imu.mags[i].calibrated.rotation) {
      if (imu.mags[i].calibrated.rot_euler) {
        struct Int32Eulers eulers_i;
        EULERS_BFP_OF_REAL(eulers_i, imu.mags[i].body_to_sensor_f);
        int32_rmat_of_eulers(&imu.mags[i].body_to_sensor, &eulers_i);
        imu.mags[i].calibrated.rotation = true;
      } else {
        int32_rmat_identity(&imu.mags[i].body_to_sensor);
      }
    }
    if(!imu.mags[i].calibrated.current) {
      FLOAT_VECT3_ZERO(imu.mags[i].current_scale);
    }
    int32_rmat_comp(&body_to_sensor, body_to_imu_rmat, &imu.mags[i].body_to_sensor);
    RMAT_COPY(imu.mags[i].body_to_sensor, body_to_sensor);
  }

  // Bind to raw measurements
  AbiBindMsgIMU_GYRO_RAW(ABI_BROADCAST, &imu_gyro_raw_ev, imu_gyro_raw_cb);
  AbiBindMsgIMU_ACCEL_RAW(ABI_BROADCAST, &imu_accel_raw_ev, imu_accel_raw_cb);
  AbiBindMsgIMU_MAG_RAW(ABI_BROADCAST, &imu_mag_raw_ev, imu_mag_raw_cb);
#if IMU_RPM_NOTCH_ENABLED
  AbiBindMsgACT_FEEDBACK(IMU_RPM_FEEDBACK_ID, &act_feedback_ev, act_feedback_cb);
#endif

#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_ACCEL_RAW, send_accel_raw);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_ACCEL_SCALED, send_accel_scaled);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_ACCEL, send_accel);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_GYRO_RAW, send_gyro_raw);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_GYRO_SCALED, send_gyro_scaled);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_GYRO, send_gyro);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_MAG_RAW, send_mag_raw);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_MAG_SCALED, send_mag_scaled);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_MAG, send_mag);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_IMU_MAG_CURRENT_CALIBRATION, send_mag_current);
#endif // DOWNLINK

#if USE_SHELL
  shell_add_entry("imu", cmd_imu);
#endif

  // Set defaults
  imu.gyro_abi_send_id = IMU_GYRO_ABI_SEND_ID;
  imu.accel_abi_send_id = IMU_ACCEL_ABI_SEND_ID;
  imu.mag_abi_send_id = IMU_MAG_ABI_SEND_ID;
  imu.initialized = true;

#if PREFLIGHT_CHECKS
  preflight_check_register(&imu_pfc, imu_preflight);
#endif
}

/**
 * @brief Set the defaults for a gyro sensor
 * WARNING: Should be called before sensor is publishing messages to ensure correct values
 * @param abi_id The ABI sender id to set the defaults for
 * @param imu_to_sensor Imu to sensor rotation matrix
 * @param neutral Neutral values
 * @param scale_f Scale values
 */
void imu_set_defaults_gyro(uint8_t abi_id, const struct Int32RMat *imu_to_sensor, const struct Int32Rates *neutral, const struct FloatRates *scale_f)
{
  // Find the correct gyro
  struct imu_gyro_t *gyro = imu_get_gyro(abi_id, true);
  if(gyro == NULL)
    return;

  // Copy the defaults
  if(imu_to_sensor != NULL && !gyro->calibrated.rotation) {
    struct Int32RMat body_to_sensor;
    struct Int32RMat *body_to_imu = orientationGetRMat_i(&imu.body_to_imu);
    int32_rmat_comp(&body_to_sensor, body_to_imu, imu_to_sensor);
    RMAT_COPY(gyro->body_to_sensor, body_to_sensor);
  }
  if(neutral != NULL && !gyro->calibrated.neutral)
    RATES_COPY(gyro->neutral, *neutral);
  if(scale_f != NULL && !gyro->calibrated.scale_f) {
    RATES_ASSIGN(gyro->scale_f, IMU_GYRO_P_SIGN*scale_f->p, IMU_GYRO_Q_SIGN*scale_f->q, IMU_GYRO_R_SIGN*scale_f->r);
  }
}

/**
 * @brief Set the defaults for a accel sensor
 * WARNING: Should be called before sensor is publishing messages to ensure correct values
 * @param abi_id The ABI sender id to set the defaults for
 * @param imu_to_sensor Imu to sensor rotation matrix
 * @param neutral Neutral values
 * @param scale_f Scale values
 */
void imu_set_defaults_accel(uint8_t abi_id, const struct Int32RMat *imu_to_sensor, const struct Int32Vect3 *neutral, const struct FloatVect3 *scale_f)
{
  // Find the correct accel
  struct imu_accel_t *accel = imu_get_accel(abi_id, true);
  if(accel == NULL)
    return;

  // Copy the defaults
  if(imu_to_sensor != NULL && !accel->calibrated.rotation) {
    struct Int32RMat body_to_sensor;
    struct Int32RMat *body_to_imu = orientationGetRMat_i(&imu.body_to_imu);
    int32_rmat_comp(&body_to_sensor, body_to_imu, imu_to_sensor);
    RMAT_COPY(accel->body_to_sensor, body_to_sensor);
  }
  if(neutral != NULL && !accel->calibrated.neutral)
    VECT3_COPY(accel->neutral, *neutral);
  if(scale_f != NULL && !accel->calibrated.scale_f) {
    VECT3_ASSIGN(accel->scale_f, IMU_ACCEL_X_SIGN*scale_f->x, IMU_ACCEL_Y_SIGN*scale_f->y, IMU_ACCEL_Z_SIGN*scale_f->z);
  }
}

/**
 * @brief Set the defaults for a mag sensor
 * WARNING: Should be called before sensor is publishing messages to ensure correct values
 * @param abi_id The ABI sender id to set the defaults for
 * @param imu_to_sensor Imu to sensor rotation matrix
 * @param neutral Neutral values
 * @param scale_f Scale values
 */
void imu_set_defaults_mag(uint8_t abi_id, const struct Int32RMat *imu_to_sensor, const struct Int32Vect3 *neutral, const struct FloatVect3 *scale_f)
{
  // Find the correct mag
  struct imu_mag_t *mag = imu_get_mag(abi_id, true);
  if(mag == NULL)
    return;

  // Copy the defaults
  if(imu_to_sensor != NULL && !mag->calibrated.rotation) {
    struct Int32RMat body_to_sensor;
    struct Int32RMat *body_to_imu = orientationGetRMat_i(&imu.body_to_imu);
    int32_rmat_comp(&body_to_sensor, body_to_imu, imu_to_sensor);
    RMAT_COPY(mag->body_to_sensor, body_to_sensor);
  }
  if(neutral != NULL && !mag->calibrated.neutral)
    VECT3_COPY(mag->neutral, *neutral);
  if(scale_f != NULL && !mag->calibrated.scale_f) {
    VECT3_ASSIGN(mag->scale_f, IMU_MAG_X_SIGN*scale_f->x, IMU_MAG_Y_SIGN*scale_f->y, IMU_MAG_Z_SIGN*scale_f->z);
  }
}

static void imu_gyro_raw_cb(uint8_t sender_id, uint32_t stamp, struct Int32Rates *data, uint8_t samples, float rate, float temp)
{
  // Find the correct gyro
  struct imu_gyro_t *gyro = imu_get_gyro(sender_id, true);
  if(gyro == NULL || samples < 1)
    return;

  // Reference rate for the filter and the measured integration rate:
  // the calibrated sample frequency (e.g. measured from a log) instead of the nominal one of the driver
  if(gyro->sample_freq > 0.f) {
    rate = gyro->sample_freq;
  }

  // Initialize the filter on the first sample, it is disabled without a valid cutoff and sample frequency
  if(gyro->calibrated.filter && gyro->last_stamp == 0) {
    const float init[3] = {data[0].p, data[0].q, data[0].r};
    gyro->calibrated.filter = imu_filter_init(gyro->filter, gyro->filter_freq, rate, init);
  }

  bool rpm_filter = false;
#if IMU_RPM_NOTCH_ENABLED && IMU_GYRO_RPM_HARMONICS > 0
  struct imu_rpm_notch_bank_t *notches = &gyro_rpm_notches[gyro - imu.gyros];
  rpm_filter = imu_rpm_notch_prepare(notches, rate, IMU_GYRO_RPM_HARMONICS, samples);
#endif

  // Notch every raw sample before the existing lowpass, scaling and integration.
  const bool filter_samples = gyro->calibrated.filter || rpm_filter;
  struct Int32Rates data_filtered[filter_samples ? samples : 1];
  if (filter_samples) {
    for (uint8_t i = 0; i < samples; i++) {
      float sample[3] = {data[i].p, data[i].q, data[i].r};
#if IMU_RPM_NOTCH_ENABLED && IMU_GYRO_RPM_HARMONICS > 0
      if (rpm_filter) {
        imu_rpm_notch_apply(notches, sample);
      }
#endif
      if (gyro->calibrated.filter) {
        for (unsigned axis = 0; axis < 3; axis++) {
          sample[axis] = update_butterworth_2_low_pass(&gyro->filter[axis], sample[axis]);
        }
      }
      // Round rather than truncate toward zero, to avoid a bias of up to 1 LSB.
      data_filtered[i].p = lroundf(sample[0]);
      data_filtered[i].q = lroundf(sample[1]);
      data_filtered[i].r = lroundf(sample[2]);
    }
    data = data_filtered;
  }

  // Copy last sample as unscaled
  RATES_COPY(gyro->unscaled, data[samples-1]);

  // Scale the gyro
  struct Int32Rates scaled, scaled_rot;
  scaled.p = (gyro->unscaled.p - gyro->neutral.p) * gyro->scale_f.p;
  scaled.q = (gyro->unscaled.q - gyro->neutral.q) * gyro->scale_f.q;
  scaled.r = (gyro->unscaled.r - gyro->neutral.r) * gyro->scale_f.r;

  // Rotate the sensor
  int32_rmat_transp_ratemult(&scaled_rot, &gyro->body_to_sensor, &scaled);

#if IMU_INTEGRATION
  // Only integrate if we have gotten a previous measurement and didn't overflow the timer (rate 0)
  // and the rate is valid (positive and finite, NaN if unknown)
  // The measured sample rate is used if it is within IMU_RATE_EST_BOUND of the calibrated or driver rate
  const float int_rate = imu_rate_est_update(&gyro->rate_est, "gyro", sender_id, rate, stamp, gyro->last_stamp, samples);
  const bool integrate = isfinite(int_rate) && int_rate > 0.f;

  // Integrate in the sensor frame (coning is independent of a fixed rotation), rotate to body frame at the end
  struct FloatVect3 alpha = {0.f, 0.f, 0.f}, beta = {0.f, 0.f, 0.f};
  const float sample_dt = integrate ? 1.f / int_rate : 0.f;
  for(uint8_t i = 0; i < samples; i++) {
    struct FloatVect3 f_sample;
    f_sample.x = RATE_FLOAT_OF_BFP((data[i].p - gyro->neutral.p) * gyro->scale_f.p);
    f_sample.y = RATE_FLOAT_OF_BFP((data[i].q - gyro->neutral.q) * gyro->scale_f.q);
    f_sample.z = RATE_FLOAT_OF_BFP((data[i].r - gyro->neutral.r) * gyro->scale_f.r);

#if IMU_LOG_HIGHSPEED
    // Scaled values in the sensor frame (not rotated to body frame), unlike the IMU_GYRO telemetry
    // The last sample is logged below
    if(i < samples - 1) {
      pprz_msg_send_IMU_GYRO(&pprzlog_tp.trans_tx, &(IMU_LOG_HIGHSPEED_DEVICE).device, AC_ID, &sender_id, &f_sample.x, &f_sample.y, &f_sample.z);
    }
#endif

    if(integrate) {
      imu_integrate_sample(&alpha, &beta, &gyro->last_sample, &gyro->last_delta_alpha, &f_sample, sample_dt);
    } else {
      // Restart the integration and the coning correction from this sample
      gyro->last_sample = f_sample;
      FLOAT_VECT3_ZERO(gyro->last_delta_alpha);
    }
  }

  if(integrate) {
    // Coning corrected delta angle rotated to the body frame
    struct FloatRMat body_to_sensor;
    struct FloatRates integrated, integrated_sensor;
    RMAT_FLOAT_OF_BFP(body_to_sensor, gyro->body_to_sensor);
    RATES_ASSIGN(integrated_sensor, alpha.x + beta.x, alpha.y + beta.y, alpha.z + beta.z);
    float_rmat_transp_ratemult(&integrated, &body_to_sensor, &integrated_sensor);

    // Send the integrated values
    // Only if dt (rounded to us) fits in the uint16_t of the ABI message (up to 65.5ms)
    float dt = (1e6f / int_rate) * samples + 0.5f;
    if(dt < UINT16_MAX + 1.f) {
      AbiSendMsgIMU_GYRO_INT(sender_id, stamp, &integrated, (uint16_t)dt);
    }
  }
#else
  (void)rate; // Surpress compile warning not used
#endif

#if IMU_LOG_HIGHSPEED
  // Scaled values in the sensor frame (not rotated to body frame), unlike the IMU_GYRO telemetry
  struct FloatRates f_sample;
  RATES_FLOAT_OF_BFP(f_sample, scaled);
  pprz_msg_send_IMU_GYRO(&pprzlog_tp.trans_tx, &(IMU_LOG_HIGHSPEED_DEVICE).device, AC_ID, &sender_id, &f_sample.p, &f_sample.q, &f_sample.r);
#endif

  // Copy and send
  gyro->temperature = temp;
  RATES_COPY(gyro->scaled, scaled_rot);
  AbiSendMsgIMU_GYRO(sender_id, stamp, &gyro->scaled);
  gyro->last_stamp = stamp;
}

static void imu_accel_raw_cb(uint8_t sender_id, uint32_t stamp, struct Int32Vect3 *data, uint8_t samples, float rate, float temp)
{
  // Find the correct accel
  struct imu_accel_t *accel = imu_get_accel(sender_id, true);
  if(accel == NULL || samples < 1)
    return;

  // Reference rate for the filter and the measured integration rate:
  // the calibrated sample frequency (e.g. measured from a log) instead of the nominal one of the driver
  if(accel->sample_freq > 0.f) {
    rate = accel->sample_freq;
  }

  // Initialize the filter on the first sample, it is disabled without a valid cutoff and sample frequency
  if(accel->calibrated.filter && accel->last_stamp == 0) {
    const float init[3] = {data[0].x, data[0].y, data[0].z};
    accel->calibrated.filter = imu_filter_init(accel->filter, accel->filter_freq, rate, init);
  }

  bool rpm_filter = false;
#if IMU_RPM_NOTCH_ENABLED && IMU_ACCEL_RPM_HARMONICS > 0
  struct imu_rpm_notch_bank_t *notches = &accel_rpm_notches[accel - imu.accels];
  rpm_filter = imu_rpm_notch_prepare(notches, rate, IMU_ACCEL_RPM_HARMONICS, samples);
#endif

  // Notch every raw sample before the existing lowpass, scaling and integration.
  const bool filter_samples = accel->calibrated.filter || rpm_filter;
  struct Int32Vect3 data_filtered[filter_samples ? samples : 1];
  if (filter_samples) {
    for (uint8_t i = 0; i < samples; i++) {
      float sample[3] = {data[i].x, data[i].y, data[i].z};
#if IMU_RPM_NOTCH_ENABLED && IMU_ACCEL_RPM_HARMONICS > 0
      if (rpm_filter) {
        imu_rpm_notch_apply(notches, sample);
      }
#endif
      if (accel->calibrated.filter) {
        for (unsigned axis = 0; axis < 3; axis++) {
          sample[axis] = update_butterworth_2_low_pass(&accel->filter[axis], sample[axis]);
        }
      }
      // Round rather than truncate toward zero, to avoid a bias of up to 1 LSB.
      data_filtered[i].x = lroundf(sample[0]);
      data_filtered[i].y = lroundf(sample[1]);
      data_filtered[i].z = lroundf(sample[2]);
    }
    data = data_filtered;
  }

  // Copy last sample as unscaled
  VECT3_COPY(accel->unscaled, data[samples-1]);

  // Scale the accel
  struct Int32Vect3 scaled, scaled_rot;
  scaled.x = (accel->unscaled.x - accel->neutral.x) * accel->scale_f.x;
  scaled.y = (accel->unscaled.y - accel->neutral.y) * accel->scale_f.y;
  scaled.z = (accel->unscaled.z - accel->neutral.z) * accel->scale_f.z;


  // Rotate the sensor
  int32_rmat_transp_vmult(&scaled_rot, &accel->body_to_sensor, &scaled);

#if IMU_INTEGRATION
  // Only integrate if we have gotten a previous measurement and didn't overflow the timer (rate 0)
  // and the rate is valid (positive and finite, NaN if unknown)
  // The measured sample rate is used if it is within IMU_RATE_EST_BOUND of the calibrated or driver rate
  const float int_rate = imu_rate_est_update(&accel->rate_est, "accel", sender_id, rate, stamp, accel->last_stamp, samples);
  const bool integrate = isfinite(int_rate) && int_rate > 0.f;

  // Integrate in the sensor frame, rotate to body frame at the end
  struct FloatVect3 alpha = {0.f, 0.f, 0.f};
  const float sample_dt = integrate ? 1.f / int_rate : 0.f;
  for(uint8_t i = 0; i < samples; i++) {
    struct FloatVect3 f_sample;
    f_sample.x = ACCEL_FLOAT_OF_BFP((data[i].x - accel->neutral.x) * accel->scale_f.x);
    f_sample.y = ACCEL_FLOAT_OF_BFP((data[i].y - accel->neutral.y) * accel->scale_f.y);
    f_sample.z = ACCEL_FLOAT_OF_BFP((data[i].z - accel->neutral.z) * accel->scale_f.z);

#if IMU_LOG_HIGHSPEED
    // Scaled values in the sensor frame (not rotated to body frame), unlike the IMU_ACCEL telemetry
    // The last sample is logged below
    if(i < samples - 1) {
      pprz_msg_send_IMU_ACCEL(&pprzlog_tp.trans_tx, &(IMU_LOG_HIGHSPEED_DEVICE).device, AC_ID, &sender_id, &f_sample.x, &f_sample.y, &f_sample.z);
    }
#endif

    if(integrate) {
      imu_integrate_sample(&alpha, NULL, &accel->last_sample, NULL, &f_sample, sample_dt);
    } else {
      accel->last_sample = f_sample;
    }
  }

  if(integrate) {
    // Delta velocity rotated to the body frame
    struct FloatRMat body_to_sensor;
    struct FloatVect3 integrated;
    RMAT_FLOAT_OF_BFP(body_to_sensor, accel->body_to_sensor);
    float_rmat_transp_vmult(&integrated, &body_to_sensor, &alpha);

    // Send the integrated values
    // Only if dt (rounded to us) fits in the uint16_t of the ABI message (up to 65.5ms)
    float dt = (1e6f / int_rate) * samples + 0.5f;
    if(dt < UINT16_MAX + 1.f) {
      AbiSendMsgIMU_ACCEL_INT(sender_id, stamp, &integrated, (uint16_t)dt);
    }
  }
#else
  (void)rate; // Surpress compile warning not used
#endif

#if IMU_LOG_HIGHSPEED
  // Scaled values in the sensor frame (not rotated to body frame), unlike the IMU_ACCEL telemetry
  struct FloatVect3 f_sample;
  ACCELS_FLOAT_OF_BFP(f_sample, scaled);
  pprz_msg_send_IMU_ACCEL(&pprzlog_tp.trans_tx, &(IMU_LOG_HIGHSPEED_DEVICE).device, AC_ID, &sender_id, &f_sample.x, &f_sample.y, &f_sample.z);
#endif

  // Copy and send
  accel->temperature = temp;
  VECT3_COPY(accel->scaled, scaled_rot);
  AbiSendMsgIMU_ACCEL(sender_id, stamp, &accel->scaled);
  accel->last_stamp = stamp;
}

static void imu_mag_raw_cb(uint8_t sender_id, uint32_t stamp, struct Int32Vect3 *data)
{
  // Find the correct mag
  struct imu_mag_t *mag = imu_get_mag(sender_id, true);
  if(mag == NULL)
    return;

  // Calculate current compensation
  struct Int32Vect3 mag_correction;
  mag_correction.x = (int32_t)(mag->current_scale.x * (float) electrical.current);
  mag_correction.y = (int32_t)(mag->current_scale.y * (float) electrical.current);
  mag_correction.z = (int32_t)(mag->current_scale.z * (float) electrical.current);

  // Copy last sample as unscaled
  VECT3_COPY(mag->unscaled, *data);

  // Scale the mag
  struct Int32Vect3 scaled;
  scaled.x = (mag->unscaled.x - mag_correction.x - mag->neutral.x) * mag->scale_f.x;
  scaled.y = (mag->unscaled.y - mag_correction.y - mag->neutral.y) * mag->scale_f.y;
  scaled.z = (mag->unscaled.z - mag_correction.z - mag->neutral.z) * mag->scale_f.z;


  // Rotate the sensor
  int32_rmat_transp_vmult(&mag->scaled, &mag->body_to_sensor, &scaled);
  AbiSendMsgIMU_MAG(sender_id, stamp, &mag->scaled);
}

#if IMU_RPM_NOTCH_ENABLED
/** Find the slot of an actuator index, assigning a free one on first use. */
static struct imu_rpm_t *imu_rpm_get_slot(uint8_t idx)
{
  for (unsigned i = 0; i < IMU_RPM_NB_MOTORS; i++) {
    struct imu_rpm_t *motor = &imu.motor_rpm[i];
    if (!motor->used) {
      motor->used = true;
      motor->idx = idx;
      return motor;
    }
    if (motor->idx == idx) {
      return motor;
    }
  }
  return NULL;
}

static void act_feedback_cb(uint8_t sender_id UNUSED, struct act_feedback_t *feedback, uint8_t num_act)
{
  const uint32_t now = get_sys_time_usec();
  for (uint8_t i = 0; i < num_act; i++) {
    if (!feedback[i].set.rpm || feedback[i].idx >= ACTUATORS_NB) {
      continue;
    }
    struct imu_rpm_t *motor = imu_rpm_get_slot(feedback[i].idx);
    if (motor == NULL) {
      continue;
    }
    // Vibration frequency depends on speed magnitude, including reverse rotation.
    const float rpm = fabsf((float)feedback[i].rpm);
    const uint32_t elapsed = now - motor->last_stamp;
    if (!motor->initialized || elapsed > IMU_RPM_TIMEOUT_US || IMU_RPM_LPF_HZ <= 0.0f) {
      motor->rpm = rpm;
      motor->initialized = true;
    } else if (elapsed > 0) {
      // Backward-Euler PT1, using this motor's actual feedback interval.
      const float dt = elapsed * 1e-6f;
      const float tau = 1.0f / (2.0f * M_PI * IMU_RPM_LPF_HZ);
      motor->rpm += dt / (tau + dt) * (rpm - motor->rpm);
    }
    motor->last_stamp = now;
  }
}
#endif

/**
 * @brief Find or create the gyro in the imu structure
 * 
 * @param sender_id The ABI sender id to search for
 * @param create Create a new index if not found
 * @return struct imu_gyro_t* The gyro structure if found/created else NULL
 */
struct imu_gyro_t *imu_get_gyro(uint8_t sender_id, bool create) {
  // Find the correct gyro or create index
  // If abi_id was set to broadcast (assuming a single IMU case), the first request takes the index for himself
  struct imu_gyro_t *gyro = NULL;
  for(uint8_t i = 0; i < IMU_MAX_SENSORS; i++) {
    if(imu.gyros[i].abi_id == sender_id || (create && (imu.gyros[i].abi_id == ABI_BROADCAST || imu.gyros[i].abi_id == ABI_DISABLE))) {
      gyro = &imu.gyros[i];
      gyro->abi_id = sender_id;
      break;
    } else if(sender_id == ABI_BROADCAST && imu.gyros[i].abi_id != ABI_DISABLE) {
      gyro = &imu.gyros[i];
    }
  }
  return gyro;
}

/**
 * @brief Find or create the accel in the imu structure
 * 
 * @param sender_id The ABI sender id to search for
 * @param create Create a new index if not found
 * @return struct imu_accel_t* The accel structure if found/created else NULL
 */
struct imu_accel_t *imu_get_accel(uint8_t sender_id, bool create) {
  // Find the correct accel
  // If abi_id was set to broadcast (assuming a single IMU case), the first request takes the index for himself
  struct imu_accel_t *accel = NULL;
  for(uint8_t i = 0; i < IMU_MAX_SENSORS; i++) {
    if(imu.accels[i].abi_id == sender_id || (create && (imu.accels[i].abi_id == ABI_BROADCAST || imu.accels[i].abi_id == ABI_DISABLE))) {
      accel = &imu.accels[i];
      accel->abi_id = sender_id;
      break;
    } else if(sender_id == ABI_BROADCAST && imu.accels[i].abi_id != ABI_DISABLE) {
      accel = &imu.accels[i];
    }
  }

  return accel;
}

/**
 * @brief Find or create the mag in the imu structure
 * 
 * @param sender_id The ABI sender id to search for
 * @param create Create a new index if not found
 * @return struct imu_mag_t* The mag structure if found/created else NULL
 */
struct imu_mag_t *imu_get_mag(uint8_t sender_id, bool create) {
  // Find the correct mag
  // If abi_id was set to broadcast (assuming a single IMU case), the first request takes the index for himself
  struct imu_mag_t *mag = NULL;
  for(uint8_t i = 0; i < IMU_MAX_SENSORS; i++) {
    if(imu.mags[i].abi_id == sender_id || (create && (imu.mags[i].abi_id == ABI_BROADCAST || imu.mags[i].abi_id == ABI_DISABLE))) {
      mag = &imu.mags[i];
      mag->abi_id = sender_id;
      break;
    } else if(sender_id == ABI_BROADCAST && imu.mags[i].abi_id != ABI_DISABLE) {
      mag = &imu.mags[i];
    }
  }

  return mag;
}

/**
 * @brief Set the body to IMU rotation in eulers
 * This will update all the sensor values
 * @param body_to_imu_eulers 321 Euler angles in radians
 */
static void imu_set_body_to_imu_eulers(struct FloatEulers *body_to_imu_eulers)
{
  struct Int32RMat new_body_to_imu, diff_body_to_imu;
  struct Int32Eulers body_to_imu_eulers_i;
  // Convert to RMat
  struct Int32RMat *old_body_to_imu = orientationGetRMat_i(&imu.body_to_imu);
  EULERS_BFP_OF_REAL(body_to_imu_eulers_i, *body_to_imu_eulers);
  int32_rmat_of_eulers(&new_body_to_imu, &body_to_imu_eulers_i);

  // Calculate the difference between old and new
  int32_rmat_comp_inv(&diff_body_to_imu, &new_body_to_imu, old_body_to_imu);

  // Apply the difference to all sensors
  struct Int32RMat old_rmat;
  for(uint8_t i = 0; i < IMU_MAX_SENSORS; i++) {
    old_rmat = imu.gyros[i].body_to_sensor;
    int32_rmat_comp(&imu.gyros[i].body_to_sensor, &diff_body_to_imu, &old_rmat);

    old_rmat = imu.accels[i].body_to_sensor;
    int32_rmat_comp(&imu.accels[i].body_to_sensor, &diff_body_to_imu, &old_rmat);

    old_rmat = imu.mags[i].body_to_sensor;
    int32_rmat_comp(&imu.mags[i].body_to_sensor, &diff_body_to_imu, &old_rmat);
  }

  // Set the current body to imu
  orientationSetEulers_f(&imu.body_to_imu, body_to_imu_eulers);
}

void imu_SetBodyToImuPhi(float phi)
{
  struct FloatEulers body_to_imu_eulers;
  body_to_imu_eulers = *orientationGetEulers_f(&imu.body_to_imu);
  body_to_imu_eulers.phi = phi;
  imu_set_body_to_imu_eulers(&body_to_imu_eulers);
}

void imu_SetBodyToImuTheta(float theta)
{
  struct FloatEulers body_to_imu_eulers;
  body_to_imu_eulers = *orientationGetEulers_f(&imu.body_to_imu);
  body_to_imu_eulers.theta = theta;
  imu_set_body_to_imu_eulers(&body_to_imu_eulers);
}

void imu_SetBodyToImuPsi(float psi)
{
  struct FloatEulers body_to_imu_eulers;
  body_to_imu_eulers = *orientationGetEulers_f(&imu.body_to_imu);
  body_to_imu_eulers.psi = psi;
  imu_set_body_to_imu_eulers(&body_to_imu_eulers);
}

void imu_SetBodyToImuCurrent(bool set)
{
  imu.b2i_set_current = set;

  if (imu.b2i_set_current) {
    // adjust imu_to_body roll and pitch by current NedToBody roll and pitch
    struct FloatEulers body_to_imu_eulers;
    body_to_imu_eulers = *orientationGetEulers_f(&imu.body_to_imu);
    if (stateIsAttitudeValid()) {
      // adjust imu_to_body roll and pitch by current NedToBody roll and pitch
      body_to_imu_eulers.phi += stateGetNedToBodyEulers_f()->phi;
      body_to_imu_eulers.theta += stateGetNedToBodyEulers_f()->theta;
      imu_set_body_to_imu_eulers(&body_to_imu_eulers);
    } else {
      // indicate that we couldn't set to current roll/pitch
      imu.b2i_set_current = false;
    }
  } else {
    // reset to BODY_TO_IMU as defined in airframe file
    struct FloatEulers body_to_imu_eulers = {IMU_BODY_TO_IMU_PHI, IMU_BODY_TO_IMU_THETA, IMU_BODY_TO_IMU_PSI};
    imu_set_body_to_imu_eulers(&body_to_imu_eulers);
  }
}

