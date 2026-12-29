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
 * - euler int: the reference rate must stay within STABILIZATION_ATTITUDE_REF_MAX_P
 */

#include <stdio.h>
#include <math.h>
#include "tap.h"
#include "generated/airframe.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_ref_euler_float.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_ref_euler_int.h"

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
    attitude_ref_euler_int_update(&ref, &sp);
    float p = ref.rate.p / (float)(1 << REF_RATE_FRAC);
    if (p > pmax) { pmax = p; }
  }
  note("euler_int: roll step 1 rad, REF_MAX_P = 3 rad/s: peak ref rate %.2f rad/s", pmax);
  ok(pmax < 3.05f, "euler int ref: reference rate saturated at REF_MAX_P");
}

int main(void)
{
  plan(2);
  test_euler_float();
  test_euler_int();
  done_testing();
}
