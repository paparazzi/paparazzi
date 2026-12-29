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
 * @file test_int32_quat_of_rmat.c
 * @brief Regression test: int32_quat_of_rmat against float_quat_of_rmat
 * over random attitudes (negative components were wrong with an unsigned divisor).
 */

#include <stdlib.h>
#include "tap.h"
#include "math/pprz_algebra_int.h"
#include "math/pprz_algebra_float.h"

#define N_TESTS 20000
#define MAX_ERR 2e-3f

static float rand_angle(float max)
{
  return max * (2.f * (float)rand() / (float)RAND_MAX - 1.f);
}

int main()
{
  note("running int32_quat_of_rmat tests");
  plan(4);

  srand(42);
  int fail = 0;
  float worst = 0.f;
  /* one case per branch of the conversion: trace > 0, then largest qx, qy, qz */
#define N_BRANCH 4
  struct FloatEulers branch_eulers[N_BRANCH] = {{0.1, 0.2, 0.3}, {M_PI, 0.2, 0.3}, {M_PI, 0.2, M_PI - 0.3}, {0.3, 0.2, M_PI}};
  int branch_fail = 0;

  for (int i = 0; i < N_TESTS + N_BRANCH; i++) {
    struct FloatEulers e;
    if (i < N_BRANCH) {
      e = branch_eulers[i];
    } else {
      e.phi = rand_angle(M_PI);
      e.theta = rand_angle(M_PI_2);
      e.psi = rand_angle(M_PI);
    }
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
      if (i < N_BRANCH) { branch_fail++; } else { fail++; }
    }
  }

  ok(branch_fail == 0, "int32_quat_of_rmat matches float on one attitude per branch (%d failed)", branch_fail);
  ok(fail == 0, "int32_quat_of_rmat matches float_quat_of_rmat over %d random attitudes (%d failed)", N_TESTS, fail);
  ok(worst < MAX_ERR, "worst quaternion error %g < %g", worst, MAX_ERR);

  struct Int32RMat ident;
  int32_rmat_identity(&ident);
  struct Int32Quat qid;
  int32_quat_of_rmat(&qid, &ident);
  ok(qid.qi == QUAT1_BFP_OF_REAL(1) && qid.qx == 0 && qid.qy == 0 && qid.qz == 0,
     "int32_quat_of_rmat(identity) returned [%d, %d, %d, %d]", qid.qi, qid.qx, qid.qy, qid.qz);

  done_testing();
}
