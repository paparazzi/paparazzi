/*
 * Copyright (C) 2014 Felix Ruess <felix.ruess@gmail.com>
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
 * @file test_pprz_math.c
 * @brief Tests for Paparazzi math libary.
 *
 * Using libtap to create a TAP (TestAnythingProtocol) producer:
 * https://github.com/zorgnax/libtap
 *
 */

#include "tap.h"
#include "math/pprz_algebra_int.h"
#include "math/pprz_algebra_float.h"
#include "math/pprz_algebra_double.h"
#include "math/pprz_isa.h"

int main()
{
  note("running algebra math tests");
  plan(16); // number of tests in this file to run

  /* test int32_vect2_normalize */
  struct Int32Vect2 v = {2300, -4200};
  int32_vect2_normalize(&v, 10);

  ok((v.x == 491 && v.y == -898),
     "int32_vect2_normalize([2300, -4200], 10) returned [%d, %d]", v.x, v.y);

  /*test float_eulers_of_quat_zxy*/
  struct FloatQuat quat = {0.9266,   -0.2317,    0.1165,    0.2722};
  struct FloatEulers eulers_zxy;
  float_eulers_of_quat_zxy(&eulers_zxy, &quat);

  ok((fabs(eulers_zxy.psi - 0.6436) < 0.01 && fabs(eulers_zxy.phi - -0.3746) < 0.01 && fabs(eulers_zxy.theta - 0.3763) < 0.01),
     "float_eulers_of_quat_zxy(0.9266,   -0.2317,    0.1165,    0.2722) returned [%f, %f, %f]", eulers_zxy.phi, eulers_zxy.theta, eulers_zxy.psi);

  /*test float_quat_of_eulers_zxy*/
  struct FloatQuat quat_zxy;
  float_quat_of_eulers_zxy(&quat_zxy, &eulers_zxy);
  ok((fabs(quat_zxy.qi - 0.9266) < 0.01 && fabs(quat_zxy.qx - -0.2317) < 0.01 && fabs(quat_zxy.qy - 0.1165) < 0.01) && fabs(quat_zxy.qz - 0.2722),
     "float_quat_of_eulers_zxy(float_eulers_of_quat_zxy(0.9266,   -0.2317,    0.1165,    0.2722)) returned [%f, %f, %f, %f]", quat_zxy.qi, quat_zxy.qx, quat_zxy.qy, quat_zxy.qz);

  /* test int32_quat_normalize */
  struct Int32Quat q = {32768, 0, 0, 0}; // 1.0 in Q15 format
  q.qx = 16384; // 0.5 in Q15
  q.qy = 0;
  q.qz = 0;
  int32_quat_normalize(&q);
  // After normalization, the quaternion should be unit length (|q| = 1.0 in Q15)
  // For [1, 0.5, 0, 0], norm = sqrt(1^2 + 0.5^2) = sqrt(1.25) ≈ 1.118
  // Normalized: [1/1.118, 0.5/1.118, 0, 0] ≈ [0.894, 0.447, 0, 0]
  // In Q15: 0.894*32768 ≈ 29300, 0.447*32768 ≈ 14650
  ok((q.qi >= 29295 && q.qi <= 29315) && (q.qx >= 14645 && q.qx <= 14655), // allowing a small margin of error due to integer rounding
     "int32_quat_normalize([32768,16384,0,0]) returned [%d, %d, %d, %d] (expected approx [29300,14650,0,0] +/- 15)", q.qi, q.qx, q.qy, q.qz);

  ok(int32_sqrt(0) == 0, "int32_sqrt(0) == 0");
  ok(int32_sqrt(1) == 1, "int32_sqrt(1) == 1");
  ok(int32_sqrt(8) == 2, "int32_sqrt rounds down just below a square");
  ok(int32_sqrt(UINT32_MAX) == 65535, "int32_sqrt handles UINT32_MAX");

  uint32_t sqrt_100 = int32_sqrt(100);
  ok(sqrt_100 == 10, "int32_sqrt(100) == %d (expected 10)", sqrt_100);

  uint32_t sqrt_12345 = int32_sqrt(12345);
  ok(sqrt_12345 == 111, "int32_sqrt(12345) == %d (expected 111)", sqrt_12345);

  /* A rotation's inverse is its transpose, including the diagonal. */
  struct DoubleEulers angles = {0.1, -0.2, 0.3};
  struct DoubleRMat rotation, inverse = {0};
  double_rmat_of_eulers(&rotation, &angles);
  struct DoubleRMat in_place = rotation;
  double_rmat_inv(&inverse, &rotation);
  double_rmat_inv(&in_place, &in_place);
  bool inverse_ok = true;
  bool in_place_ok = true;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      inverse_ok &= RMAT_ELMT(inverse, i, j) == RMAT_ELMT(rotation, j, i);
      in_place_ok &= RMAT_ELMT(in_place, i, j) == RMAT_ELMT(rotation, j, i);
    }
  }
  ok(inverse_ok, "double_rmat_inv writes all nine entries of the transpose");
  ok(in_place_ok, "double_rmat_inv transposes in place");

  note("running ISA temperature conversion tests");
  ok(fabsf(CelsiusOfKelvin(273.15f)) < 1e-4f, "273.15 K is 0 deg C");
  ok(fabsf(KelvinOfCelsius(0.0f) - 273.15f) < 1e-4f, "0 deg C is 273.15 K");

  const bool use_isa = true;
  ok(fabsf(CelsiusOfKelvin(use_isa ? 288.15f : 273.15f) - 15.0f) < 1e-4f,
     "CelsiusOfKelvin converts the result of a conditional expression");
  ok(fabsf(KelvinOfCelsius(use_isa ? 15.0f : 0.0f) - 288.15f) < 1e-4f,
     "KelvinOfCelsius converts the result of a conditional expression");

  done_testing();
}
