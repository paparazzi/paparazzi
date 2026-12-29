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
 * @file tests/math/test_pprz_matrix_inv.c
 *
 * 4x4 matrix inverse (math/pprz_algebra_float.c) on the INDI pseudo inverse
 * and the linear fit of math/pprz_matrix_decomp_float.c.
 */

#include <stdio.h>
#include "tap.h"
#include <string.h>
#include <math.h>
#include "std.h"
#include "math/pprz_algebra_float.h"
#include "math/pprz_algebra_double.h"
#include "math/pprz_matrix_decomp_float.h"

/* TAP: one test per check */
#define check(_ok, _name) ok((_ok), "%s", (_name))

/* max |A * Ainv - I| for a 4x4 matrix */
static float inv4_err(float a[4][4], float ai[4][4])
{
  float e = 0;
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      float s = 0;
      for (int k = 0; k < 4; k++) { s += a[i][k] * ai[k][j]; }
      e = fmaxf(e, fabsf(s - (i == j ? 1.f : 0.f)));
    }
  }
  return e;
}

/* g1g2 * g1g2^T * 1000 as in stabilization_indi.c calc_g1g2_pseudo_inv(),
 * g1g2 = (G1 [+ G2 on yaw]) / MAX_PPRZ, scaled by s */
static void indi_gg(float out[4][4], const float g1[4][4], const float g2[4], float s)
{
  float g[4][4];
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      g[i][j] = s * (g1[i][j] + (i == 2 ? g2[j] : 0.f)) / 9600.f;
    }
  }
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      float e = 0;
      for (int i = 0; i < 4; i++) { e += g[r][i] * g[c][i]; }
      out[r][c] = 1000.f * e;
    }
  }
}

int main(void)
{
  plan(NO_PLAN);

  /* float_mat_inv_4d on the stabilization_indi.c pseudo inverse (calc_g1g2_pseudo_inv) */
  {
    const float bebop_g1[4][4] = {{172.8f, -172.8f, -172.8f, 172.8f}, {144.f, 144.f, -144.f, -144.f},
                                  {6.24f, -6.24f, 6.24f, -6.24f}, {-6.72f, -6.72f, -6.72f, -6.72f}};
    const float bebop_g2[4] = {1056.f, -1056.f, 1056.f, -1056.f};
    const float aiof7_g1[4][4] = {{-192.f, -192.f, 192.f, 192.f}, {192.f, -192.f, -192.f, 192.f},
                                  {-28.8f, 28.8f, -28.8f, 28.8f}, {-9.6f, -9.6f, -9.6f, -9.6f}};
    const float aiof7_g2[4] = {-768.f, 768.f, -768.f, 768.f};
    float gg[4][4], ggi[4][4];
    indi_gg(gg, bebop_g1, bebop_g2, 1.f);
    bool rb = float_mat_inv_4d(ggi, gg);
    note("  stabilization_indi bebop2_indi G1/G2: inv_4d returns %d, |A Ainv - I| = %.2g", rb, inv4_err(gg, ggi));
    indi_gg(gg, aiof7_g1, aiof7_g2, 1.f);
    bool ra = float_mat_inv_4d(ggi, gg);
    note("  stabilization_indi aiof7 (PSEUDO_INVERSE) G1/G2: inv_4d returns %d, |A Ainv - I| = %.2g", ra,
           inv4_err(gg, ggi));
    check(!rb && !ra, "float_mat_inv_4d works for the PSEUDO_INVERSE airframes");
  }

  /* fit_linear_model on an exact line */
  {
    float t[10], smp[10][1], params[2], err;
    for (int i = 0; i < 10; i++) { smp[i][0] = i; t[i] = 2.f * i + 1.f; }
    fit_linear_model(t, 1, smp, 10, true, params, &err);
    note("  fit_linear_model y = 2x + 1 (exact): params %.4f %.4f", params[0], params[1]);
    check(fabsf(params[0] - 2.f) < 1e-3f && fabsf(params[1] - 1.f) < 1e-3f, "fit_linear_model parameters");
  }

  done_testing();
}
