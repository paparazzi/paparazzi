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
 */

/**
 * @file test/test_int_quat_of_rmat.c
 * Regression test: int32_quat_of_rmat against float_quat_of_rmat
 * over random attitudes. Returns non-zero on failure.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "math/pprz_algebra_float.h"
#include "math/pprz_algebra_int.h"

#define N_TESTS 20000
#define MAX_ERR 2e-3f

static float rand_angle(float max)
{
  return max * (2.f * (float)rand() / (float)RAND_MAX - 1.f);
}

int main(void)
{
  srand(42);
  int fail = 0;
  float worst = 0.f;
  for (int i = 0; i < N_TESTS; i++) {
    struct FloatEulers e = { rand_angle(M_PI), rand_angle(M_PI_2), rand_angle(M_PI) };
    struct FloatRMat rf;
    float_rmat_of_eulers(&rf, &e);
    struct FloatQuat qf;
    float_quat_of_rmat(&qf, &rf);

    struct Int32RMat ri;
    RMAT_BFP_OF_REAL(ri, rf);
    struct Int32Quat qi;
    int32_quat_of_rmat(&qi, &ri);
    struct FloatQuat qif;
    QUAT_FLOAT_OF_BFP(qif, qi);

    /* q and -q are the same rotation */
    float dot = qf.qi * qif.qi + qf.qx * qif.qx + qf.qy * qif.qy + qf.qz * qif.qz;
    float err = 1.f - fabsf(dot);
    float norm_err = fabsf(float_quat_norm(&qif) - 1.f);
    if (norm_err > err) { err = norm_err; }
    if (err > worst) { worst = err; }
    if (err > MAX_ERR) {
      if (fail < 5) {
        printf("FAIL eulers (%f %f %f): float q (%f %f %f %f) int q (%f %f %f %f)\n",
               e.phi, e.theta, e.psi, qf.qi, qf.qx, qf.qy, qf.qz, qif.qi, qif.qx, qif.qy, qif.qz);
      }
      fail++;
    }
  }
  printf("int32_quat_of_rmat: %d/%d failed, worst error %g\n", fail, N_TESTS, worst);
  return fail ? 1 : 0;
}
