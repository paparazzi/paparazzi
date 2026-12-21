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
 * @file modules/calibration/mag_calib_gyro.h
 *
 * Gyro-aided online magnetometer calibration: estimates the calibration of the IMU module
 * (neutral, scale_f, current_scale and the rotation) in flight from the gyros, the magnetometer
 * and the battery current, without the attitude or heading of the estimator.
 */

#ifndef MAG_CALIB_GYRO_H
#define MAG_CALIB_GYRO_H

#include "std.h"
#include "modules/calibration/mag_calib_gyro_ekf.h"

/** When the filter runs */
#define MAG_CALIB_GYRO_MODE_OFF 0     ///< never
#define MAG_CALIB_GYRO_MODE_FLIGHT 1  ///< in flight, above the minimum height
#define MAG_CALIB_GYRO_MODE_ALWAYS 2  ///< always (turning the vehicle by hand on the ground)

/** Status in the telemetry */
#define MAG_CALIB_GYRO_STATUS_OFF 0
#define MAG_CALIB_GYRO_STATUS_WAITING 1    ///< not running (on the ground, below the minimum height)
#define MAG_CALIB_GYRO_STATUS_RUNNING 2
#define MAG_CALIB_GYRO_STATUS_CONVERGED 3  ///< running, uncertainty below the thresholds

struct MagCalibGyro {
  uint8_t mode;                       ///< when the filter runs (MAG_CALIB_GYRO_MODE_x)
  float min_height;                   ///< minimum height in flight mode (m above the local origin)
  bool apply;                         ///< setting: set the estimated calibration in the IMU module, once converged
  bool reset;                         ///< setting: restart from the calibration of the IMU module
  uint8_t status;                     ///< MAG_CALIB_GYRO_STATUS_x
  uint8_t mag_id;                     ///< ABI id of the magnetometer
  uint8_t gyro_id;                    ///< ABI id of the gyro
  struct MagCalibGyroParams params;   ///< tuning
  struct MagCalibGyroEkf ekf;         ///< filter
  struct MagCalibGyroCal cal0;        ///< calibration of the IMU module the filter corrects
  struct MagCalibGyroCal cal;         ///< estimated calibration
  bool initialized;                   ///< cal0 read from the IMU module
};

extern struct MagCalibGyro mag_calib_gyro;

extern void mag_calib_gyro_init(void);
extern void mag_calib_gyro_periodic(void);

#endif /* MAG_CALIB_GYRO_H */
