/*
 * Copyright (C) 2025 Gautier Hattenberger <gautier.hattenberger@enac.fr>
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
 * @file firmwares/rotorcraft/guidance/guidance_indi_quadrotor.c
 *
 */

#include "firmwares/rotorcraft/guidance/guidance_indi.h"
#include "math/pprz_isa.h"
#include "filters/low_pass_filter.h"
#include "state.h"
#include "autopilot.h"
#include "generated/modules.h"

/**
 * @param Gmat array to write the matrix to [3x3]
 *
 * Calculate the matrix of partial derivatives of the pitch, roll and thrust.
 * w.r.t. the NED accelerations for YXZ eulers
 * ddx = G*[dtheta,dphi,dT]
 */
static void guidance_indi_calcG_yxz(float Gmat[3][3], struct FloatEulers euler_yxz)
{
  float sphi = sinf(euler_yxz.phi);
  float cphi = cosf(euler_yxz.phi);
  float stheta = sinf(euler_yxz.theta);
  float ctheta = cosf(euler_yxz.theta);
  // minus gravity is a guesstimate of the thrust force, thrust measurement would be better
  float T = -(float)PPRZ_ISA_GRAVITY;

  Gmat[0][0] = ctheta * cphi * T;
  Gmat[1][0] = 0;
  Gmat[2][0] = -stheta * cphi * T;
  Gmat[0][1] = -stheta * sphi * T;
  Gmat[1][1] = -cphi * T;
  Gmat[2][1] = -ctheta * sphi * T;
  Gmat[0][2] = stheta * cphi;
  Gmat[1][2] = -sphi;
  Gmat[2][2] = ctheta * cphi;
}

/** Compute effectiveness matrix for guidance
 *
 * @param Gmat Dynamics matrix
 */
void guidance_indi_calcG(float Gmat[3][3], const struct FloatQuat *att) {
  struct FloatEulers eulers_yxz;
  float_eulers_of_quat_yxz(&eulers_yxz, att);
  guidance_indi_calcG_yxz(Gmat, eulers_yxz);
}

