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
 * @file modules/imu/imu.h
 * Inertial Measurement Unit interface.
 */

#ifndef IMU_H
#define IMU_H

#include "math/pprz_algebra_int.h"
#include "math/pprz_algebra_float.h"
#include "math/pprz_orientation_conversion.h"
#include "filters/low_pass_filter.h"
#include "generated/airframe.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef IMU_MAX_SENSORS
#define IMU_MAX_SENSORS 4
#endif

struct imu_calib_t {
  bool neutral: 1;    ///< Neutral values calibrated
  bool scale: 1;      ///< Scale calibrated
  bool scale_f: 1;    ///< Scale calibrated with floating point
  bool rotation: 1;   ///< Rotation calibrated
  bool rot_euler: 1;  ///< Rotation calibrated with floating point eulers
  bool current: 1;    ///< Current calibrated
  bool filter: 1;     ///< Enable the lowpass filter (gyro and accel only, ignored for the mag)
};

/** Measured sample rate of a sensor, counted against the timestamps */
struct imu_rate_est_t {
  uint32_t start;                     ///< Timestamp of the current window start (us)
  uint32_t samples;                   ///< Samples received since the window start
  float rate;                         ///< Filtered measured sample rate (Hz), 0 until the first window
  uint16_t windows;                   ///< Accepted windows, up to IMU_RATE_EST_REPORT when the rate is reported
  bool rejected;                      ///< A window was rejected (out of bounds), only warned once
};

struct imu_gyro_t {
  uint8_t abi_id;                     ///< ABI sensor ID
  uint32_t last_stamp;                ///< Last measurement timestamp for integration
  struct imu_calib_t calibrated;      ///< Calibration bitmask
  struct Int32Rates scaled;           ///< Last scaled values in body frame
  struct Int32Rates unscaled;         ///< Last unscaled values in sensor frame
  float temperature;                  ///< Temperature in degrees celcius
  struct Int32Rates neutral;          ///< Neutral values, compensation on unscaled->scaled
  struct Int32Rates scale[2];         ///< Scaling, first is numerator and second denominator
  struct FloatRates scale_f;          ///< Scaling
  struct Int32RMat body_to_sensor;    ///< Rotation from body to sensor frame, set as imu to sensor in the airframe calibration and combined with body_to_imu at init
  struct FloatEulers body_to_sensor_f;///< Rotation from imu to sensor frame in eulers (airframe calibration, only used at init)
  float filter_freq;                  ///< Lowpass filter cutoff frequency (Hz)
  float sample_freq;                  ///< Calibrated sample frequency (Hz) for the filter, and reference of the measured integration rate (the driver rate if not set)
  Butterworth2LowPass filter[3];      ///< Lowpass filter optional
  struct FloatVect3 last_sample;      ///< Last scaled sample in sensor frame for the integration (IMU_INTEGRATION)
  struct FloatVect3 last_delta_alpha; ///< Last integrated sample delta angle in sensor frame for the coning correction (IMU_INTEGRATION)
  struct imu_rate_est_t rate_est;     ///< Measured sample rate for the integration (IMU_INTEGRATION)
};

struct imu_accel_t {
  uint8_t abi_id;                     ///< ABI sensor ID
  uint32_t last_stamp;                ///< Last measurement timestamp for integration
  struct imu_calib_t calibrated;      ///< Calibration bitmask
  struct Int32Vect3 scaled;           ///< Last scaled values in body frame
  struct Int32Vect3 unscaled;         ///< Last unscaled values in sensor frame
  float temperature;                  ///< Temperature in degrees celcius
  struct Int32Vect3 neutral;          ///< Neutral values, compensation on unscaled->scaled
  struct Int32Vect3 scale[2];         ///< Scaling, first is numerator and second denominator
  struct FloatVect3 scale_f;          ///< Scaling
  struct Int32RMat body_to_sensor;    ///< Rotation from body to sensor frame, set as imu to sensor in the airframe calibration and combined with body_to_imu at init
  struct FloatEulers body_to_sensor_f;///< Rotation from imu to sensor frame in eulers (airframe calibration, only used at init)
  float filter_freq;                  ///< Lowpass filter cutoff frequency (Hz)
  float sample_freq;                  ///< Calibrated sample frequency (Hz) for the filter, and reference of the measured integration rate (the driver rate if not set)
  Butterworth2LowPass filter[3];      ///< Lowpass filter optional
  struct FloatVect3 last_sample;      ///< Last scaled sample in sensor frame for the integration (IMU_INTEGRATION)
  struct imu_rate_est_t rate_est;     ///< Measured sample rate for the integration (IMU_INTEGRATION)
};

struct imu_mag_t {
  uint8_t abi_id;                     ///< ABI sensor ID
  struct imu_calib_t calibrated;      ///< Calibration bitmask
  struct Int32Vect3 scaled;           ///< Last scaled values in body frame
  struct Int32Vect3 unscaled;         ///< Last unscaled values in sensor frame
  struct Int32Vect3 neutral;          ///< Neutral values, compensation on unscaled->scaled
  struct Int32Vect3 scale[2];         ///< Scaling, first is numerator and second denominator
  struct FloatVect3 scale_f;          ///< Scaling
  struct FloatVect3 current_scale;    ///< Current scaling multiplying
  struct Int32RMat body_to_sensor;    ///< Rotation from body to sensor frame, set as imu to sensor in the airframe calibration and combined with body_to_imu at init
  struct FloatEulers body_to_sensor_f;///< Rotation from imu to sensor frame in eulers (airframe calibration, only used at init)
  float strength;                     ///< Earth field strength where it was calibrated (gauss), the scaled values are 1 there; 0 if unknown
};

/** RPM notch harmonics per motor on each gyro/accel (0 disables, maximum 3).
 * Disabled by default: the RPM estimates and notches are only compiled in when enabled.
 */
#ifndef IMU_GYRO_RPM_HARMONICS
#define IMU_GYRO_RPM_HARMONICS 0
#endif
#ifndef IMU_ACCEL_RPM_HARMONICS
#define IMU_ACCEL_RPM_HARMONICS 0
#endif
#if IMU_GYRO_RPM_HARMONICS < 0 || IMU_GYRO_RPM_HARMONICS > 3 || \
    IMU_ACCEL_RPM_HARMONICS < 0 || IMU_ACCEL_RPM_HARMONICS > 3
#error "IMU RPM harmonic counts must be between zero and three"
#endif

#if defined(ACTUATORS_NB) && ACTUATORS_NB > 0 && (IMU_GYRO_RPM_HARMONICS > 0 || IMU_ACCEL_RPM_HARMONICS > 0)
#define IMU_RPM_NOTCH_ENABLED 1
#else
#define IMU_RPM_NOTCH_ENABLED 0
#endif

#if IMU_RPM_NOTCH_ENABLED
/** Number of RPM tracked motors. Slots are assigned to actuator indices
 * in order of their first RPM feedback, so servos without RPM do not use one.
 */
#ifndef IMU_RPM_NB_MOTORS
#define IMU_RPM_NB_MOTORS ACTUATORS_NB
#endif

/** RPM estimate of one motor slot. */
struct imu_rpm_t {
  float rpm;                         ///< Low-pass filtered mechanical speed (RPM magnitude)
  uint32_t last_stamp;               ///< Last accepted feedback time (us), also used to detect stale estimates
  uint8_t idx;                       ///< Global actuator index from ACT_FEEDBACK
  bool used;                         ///< Slot assigned to an actuator index
  bool initialized;                  ///< At least one valid RPM measurement received
};
#endif


/** abstract IMU interface providing fixed point interface  */
struct Imu {
  bool initialized;                           ///< Check if the IMU is initialized
  struct imu_gyro_t gyros[IMU_MAX_SENSORS];   ///< The gyro sensors
  struct imu_accel_t accels[IMU_MAX_SENSORS]; ///< The accelerometer sensors
  struct imu_mag_t mags[IMU_MAX_SENSORS];     ///< The magnetometer sensors
#if IMU_RPM_NOTCH_ENABLED
  struct imu_rpm_t motor_rpm[IMU_RPM_NB_MOTORS]; ///< Independent PT1 estimates, including timestamps for freshness checks
#endif
  struct OrientationReps body_to_imu;         ///< Rotation from body to imu (all sensors) frame
  uint8_t gyro_abi_send_id;                   ///< Filter out and send only a specific ABI id in telemetry for the gyro
  uint8_t accel_abi_send_id;                  ///< Filter out and send only a specific ABI id in telemetry for the accelerometer
  uint8_t mag_abi_send_id;                    ///< Filter out and send only a specific ABI id in telemetry for the magnetometer

  /** flag for adjusting body_to_imu via settings.
   * if FALSE, reset to airframe values, if TRUE set current roll/pitch
   */
  bool b2i_set_current;
};

/** global IMU state */
extern struct Imu imu;

/** External functions */
extern void imu_init(void);

extern void imu_set_defaults_gyro(uint8_t abi_id, const struct Int32RMat *imu_to_sensor, const struct Int32Rates *neutral, const struct FloatRates *scale_f);
extern void imu_set_defaults_accel(uint8_t abi_id, const struct Int32RMat *imu_to_sensor, const struct Int32Vect3 *neutral, const struct FloatVect3 *scale_f);
extern void imu_set_defaults_mag(uint8_t abi_id, const struct Int32RMat *imu_to_sensor, const struct Int32Vect3 *neutral, const struct FloatVect3 *scale_f);

extern struct imu_gyro_t *imu_get_gyro(uint8_t sender_id, bool create);
extern struct imu_accel_t *imu_get_accel(uint8_t sender_id, bool create);
extern struct imu_mag_t *imu_get_mag(uint8_t sender_id, bool create);

extern void imu_SetBodyToImuPhi(float phi);
extern void imu_SetBodyToImuTheta(float theta);
extern void imu_SetBodyToImuPsi(float psi);
extern void imu_SetBodyToImuCurrent(bool set);
extern void imu_ResetBodyToImu(float reset);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
