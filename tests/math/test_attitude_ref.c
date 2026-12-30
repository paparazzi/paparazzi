/*
 * Copyright (C) 2026 Paparazzi Team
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
 * @file tests/math/test_attitude_ref.c
 *
 * Attitude reference models of the rotorcraft stabilization:
 * - euler float: the q and r damping must use omega.q / omega.r
 * - euler int: the reference rate must stay within STABILIZATION_ATTITUDE_REF_MAX_P,
 *   and the step response must not depend on the update rate
 * - quat int: the step response must not depend on the update rate, and must settle on the setpoint
 */

#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include "tap.h"
#include "generated/airframe.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_ref_euler_float.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_ref_euler_int.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_ref_quat_int.h"

/** 90 % rise time of the ideal second order model for a step of size step */
static float ideal_rise_time(float omega, float zeta, float step, float dt)
{
  float x = 0, v = 0;
  for (int k = 0; k < (int)(10.f / dt); k++) {
    float a = -2 * zeta * omega * v - omega * omega * (x - step);
    v += a * dt;
    x += v * dt;
    if (x > 0.9f * step) { return k * dt; }
  }
  return -1;
}

static void test_euler_float(void)
{
  /* pitch step 0.3 rad, omega_q = 4, zeta = 0.85, omega_p = 12 */
  struct AttRefEulerFloat ref;
  attitude_ref_euler_float_init(&ref);
  ref.model.omega.p = 12; ref.model.omega.q = 4; ref.model.omega.r = 3;
  ref.model.zeta.p = ref.model.zeta.q = ref.model.zeta.r = 0.85f;
  ref.saturation.max_rate.p = ref.saturation.max_rate.q = ref.saturation.max_rate.r = 100.f;
  ref.saturation.max_accel.p = ref.saturation.max_accel.q = ref.saturation.max_accel.r = 1000.f;
  struct FloatEulers sp = {0, 0.3f, 0};
  float t90 = -1, dt = 1.f / 512;
  for (int k = 0; k < 512 * 10; k++) {
    attitude_ref_euler_float_update(&ref, &sp, dt);
    if (t90 < 0 && ref.euler.theta > 0.27f) { t90 = k * dt; }
  }
  float t90i = ideal_rise_time(4, 0.85f, 0.3f, dt);
  note("euler_float: pitch step 0.3 rad, omega_q=4, zeta=0.85, omega_p=12: 90%% rise %.2f s, ideal model %.2f s",
       t90, t90i);
  ok(fabsf(t90 - t90i) < 0.05f, "euler float ref: pitch damping uses omega.q");
}

static void test_euler_int(void)
{
  /* roll step 1 rad with REF_MAX_P = 3 rad/s */
  struct AttRefEulerInt ref;
  attitude_ref_euler_int_init(&ref);
  struct Int32Eulers sp = { ANGLE_BFP_OF_REAL(1.0f), 0, 0 };
  float pmax = 0;
  for (int k = 0; k < 512 * 3; k++) {
    attitude_ref_euler_int_update(&ref, &sp, 1.f / 512);
    float p = ref.rate.p / (float)(1 << REF_RATE_FRAC);
    if (p > pmax) { pmax = p; }
  }
  note("euler_int: roll step 1 rad, REF_MAX_P = 3 rad/s: peak ref rate %.2f rad/s", pmax);
  ok(pmax < 3.05f, "euler int ref: reference rate saturated at REF_MAX_P");
}

/** euler int ref, 0.2 rad roll step at freq Hz: 90 % rise time */
static float euler_int_rise_time(int freq)
{
  struct AttRefEulerInt ref;
  attitude_ref_euler_int_init(&ref);
  struct Int32Eulers sp = { ANGLE_BFP_OF_REAL(0.2f), 0, 0 };
  const float dt = 1.f / freq;
  for (int k = 1; k <= freq * 5; k++) {
    attitude_ref_euler_int_update(&ref, &sp, dt);
    if (ref.euler.phi / (float)(1 << REF_ANGLE_FRAC) > 0.18f) { return k * dt; }
  }
  return -1;
}

static void test_euler_int_rate(void)
{
  const int freqs[] = {160, 512, 1000};
  const float ti = ideal_rise_time(12, 0.85f, 0.2f, 1.f / 1000);
  bool rise_ok = true;
  for (int i = 0; i < 3; i++) {
    const float t90 = euler_int_rise_time(freqs[i]);
    note("euler_int: roll step 0.2 rad, omega 12, zeta 0.85, %4d Hz: 90%% rise %.3f s (ideal %.3f)", freqs[i], t90, ti);
    rise_ok &= fabsf(t90 - ti) < 0.06f * ti;
  }
  ok(rise_ok, "euler int ref: step response independent of the update rate");
}

/** quat int ref, 0.5 rad roll step at freq Hz: 90 % rise time and roll after 8 s */
static void quat_int_step(int freq, float *t90, float *phi_end)
{
  struct AttRefQuatInt ref;
  attitude_ref_quat_int_init(&ref);
  struct FloatRates omega = {6, 6, 3};
  attitude_ref_quat_int_set_omega(&ref, &omega);
  struct FloatEulers e = {0.5f, 0, 0};
  struct FloatQuat qf;
  float_quat_of_eulers(&qf, &e);
  struct Int32Quat sp;
  QUAT_BFP_OF_REAL(sp, qf);
  const float dt = 1.f / freq;
  *t90 = -1;
  for (int k = 1; k <= freq * 8; k++) {
    attitude_ref_quat_int_update(&ref, &sp, dt);
    if (*t90 < 0 && ANGLE_FLOAT_OF_BFP(ref.euler.phi) > 0.45f) { *t90 = k * dt; }
  }
  *phi_end = ANGLE_FLOAT_OF_BFP(ref.euler.phi);
}

static void test_quat_int(void)
{
  const int freqs[] = {160, 512, 1000};
  float t90[3], phi[3];
  const float ti = ideal_rise_time(6, 0.85f, 0.5f, 1.f / 1000);
  bool rise_ok = true, settle_ok = true;
  for (int i = 0; i < 3; i++) {
    quat_int_step(freqs[i], &t90[i], &phi[i]);
    note("quat_int: roll step 0.5 rad, omega 6, zeta 0.85, %4d Hz: 90%% rise %.3f s (ideal %.3f), "
         "roll after 8 s %.2f deg (sp %.2f)", freqs[i], t90[i], ti, phi[i] * 180 / M_PI, 0.5 * 180 / M_PI);
    /* fixed-point quaternion integration: allow a few % on the rise time */
    rise_ok &= fabsf(t90[i] - ti) < 0.06f * ti;
    settle_ok &= fabsf(phi[i] - 0.5f) < 0.001f;
  }
  ok(rise_ok, "quat int ref: step response independent of the update rate");
  ok(settle_ok, "quat int ref: settles on the setpoint (no dead zone at low ref rate)");
}

int main(void)
{
  plan(5);
  test_euler_float();
  test_euler_int();
  test_euler_int_rate();
  test_quat_int();
  done_testing();
}
