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
 * @file modules/calibration/mag_calib_gyro_ekf.h
 *
 * EKF of the gyro-aided magnetometer calibration, as a correction of the calibration of the IMU
 * module (only depends on the math library).
 *
 * The earth field in the body frame h only turns with the body: dh/dt = -(w - b) x h, with the
 * gyro rates w and their bias b. The magnetometer m (body frame, as calibrated by the IMU module)
 * is modelled as
 *
 *   k m = dn + dk I/I_ref + R^T diag(1/(1+sig)) R exp(-[rho]x) h,    |h| = 1
 *
 * with R the body to sensor rotation of the IMU calibration and the corrections: offset dn,
 * current coefficient dk (battery current I), scale sig (sensor axes) and rotation rho (body
 * frame). These are exactly the parameters of the IMU calibration (neutral, current_scale,
 * scale_f, body_to_sensor), see mag_calib_gyro_ekf_calibration(). The input scale k (mscale)
 * brings the field to a unit norm, set from the first measurement, so the IMU calibration may
 * have any scale (e.g. none from the driver) and sig stays a small correction.
 */

#ifndef MAG_CALIB_GYRO_EKF_H
#define MAG_CALIB_GYRO_EKF_H

#include "std.h"
#include "math/pprz_algebra_float.h"

#define MCG_NX 18     ///< number of states
#define MCG_H 0       ///< earth field in the body frame (unit field)
#define MCG_BG 3      ///< gyro bias (rad/s)
#define MCG_DN 6      ///< offset correction (unit field, body frame)
#define MCG_DK 9      ///< current coefficient correction (unit field per I_ref, body frame)
#define MCG_RHO 12    ///< rotation correction (rad, body frame)
#define MCG_SIG 15    ///< scale correction (relative, sensor axes)

/** Tuning of the filter */
struct MagCalibGyroParams {
  float q_field;      ///< random walk of the field (unit^2/s), gyro errors and field changes
  float q_bias;       ///< random walk of the gyro bias ((rad/s)^2/s)
  float q_cal;        ///< random walk of the calibration (unit^2/s, rad^2/s)
  float r_mag;        ///< measurement noise variance (unit^2), including the errors of the model
  float r_norm;       ///< variance of the unit norm pseudo-measurement
  float chi2_gate;    ///< innovation gate (3 dof)
  float norm_gate;    ///< reject samples with a field norm off by more than this (fraction)
  float current_ref;  ///< current of the unit of the current coefficient state (A)
  float std0_field;   ///< initial standard deviations
  float std0_bias;
  float std0_offset;
  float std0_current;
  float std0_rot;
  float std0_scale;
};

/** Calibration of a magnetometer of the IMU module (raw to body frame, unit field):
 * body = body_to_sensor^T diag(scale) (raw - neutral - current_scale I) */
struct MagCalibGyroCal {
  struct FloatVect3 neutral;          ///< raw units
  struct FloatVect3 scale;            ///< scale_f of the IMU module divided by 2^INT32_MAG_FRAC
  struct FloatVect3 current_scale;    ///< raw units per A
  struct FloatRMat body_to_sensor;    ///< rotation body to sensor
};

struct MagCalibGyroEkf {
  float x[MCG_NX];                    ///< state
  float P[MCG_NX][MCG_NX];            ///< covariance
  struct FloatRMat body_to_sensor;    ///< rotation of the IMU calibration the filter corrects
  float mscale;                       ///< scale of the magnetometer input (unit field norm)
  bool started;                       ///< the field state is initialized
  uint32_t updates;                   ///< accepted measurements
  uint32_t rejected;                  ///< rejected measurements
  float res_var;                      ///< low-passed squared innovation (unit^2)
};

extern void mag_calib_gyro_ekf_init(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                    const struct FloatRMat *body_to_sensor);
extern void mag_calib_gyro_ekf_start(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                     const struct FloatVect3 *m, float current);
extern void mag_calib_gyro_ekf_predict(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                       const struct FloatVect3 *dtheta, float dt);
extern bool mag_calib_gyro_ekf_update(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                      const struct FloatVect3 *m, float current);
extern void mag_calib_gyro_ekf_correct(const struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                       const struct FloatVect3 *m, float current, struct FloatVect3 *h);
extern void mag_calib_gyro_ekf_calibration(const struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                           const struct MagCalibGyroCal *cal0, struct MagCalibGyroCal *cal);
extern void mag_calib_gyro_ekf_rebase(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                      const struct MagCalibGyroCal *cal_set, const struct MagCalibGyroCal *cal_est);
extern void mag_calib_gyro_ekf_rotate_body(struct MagCalibGyroEkf *ekf, const struct FloatRMat *old_to_new);
extern float mag_calib_gyro_ekf_std(const struct MagCalibGyroEkf *ekf, int idx);

#endif /* MAG_CALIB_GYRO_EKF_H */
