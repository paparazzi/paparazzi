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
 * @file tests/math/test_pprz_trig_int.c
 *
 * Fixed point atan2 of math/pprz_trig_int.c with the range of a caller.
 */

#define _DEFAULT_SOURCE
#include <stdio.h>
#include "tap.h"
#include <math.h>
#include "std.h"
#include "math/pprz_algebra_int.h"
#include "math/pprz_trig_int.h"

/* TAP: one test per check */
#define check(_ok, _name) ok((_ok), "%s", (_name))

/* max atan2 error in deg over a circle of radius r (input units) */
static double atan2_err(int32_t (*f)(int32_t, int32_t), double r)
{
  double me = 0;
  for (int i = 0; i < 720; i++) {
    double th = i * M_PI / 360. + 0.003;
    int32_t y = (int32_t)lround(r * sin(th)), x = (int32_t)lround(r * cos(th));
    double e = fabs(remainder(ANGLE_FLOAT_OF_BFP(f(y, x)) - atan2(y, x), 2. * M_PI));
    if (e > me) { me = e; }
  }
  return me * 180. / M_PI;
}

int main(void)
{
  plan(NO_PLAN);

  /* rotorcraft_cam.c:153: diff is shifted to meters before int32_atan2 */
  double e_cam = atan2_err(int32_atan2, 1000.);
  double e_cam_big = atan2_err(int32_atan2, 200000.);
  note("  int32_atan2 on rotorcraft_cam diff in m: 1 km %.1f deg, 200 km %.1f deg", e_cam, e_cam_big);
  check(e_cam < 5., "rotorcraft_cam pan at 1 km (diff in meters, no overflow)");

  done_testing();
}
