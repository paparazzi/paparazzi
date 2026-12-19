/*
 * Copyright (C) Anton Naruta && Daniel Hoppener
 * MAVLab Delft University of Technology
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
 * @brief active set algorithm for control allocation
 *
 * Takes the control objective and max and min inputs from pprz and calculates
 * the inputs that will satisfy most of the control objective, subject to the
 * weighting matrices Wv and Wu
 *
 * The dimension of the input vectors u and v are defined at compilation time
 * and must be large enough for all the considered cases.
 *
 * Cost function, legacy mode (normalize == false):
 *
 *   J = sum_i (gamma_sq * Wv_i * (B_i u - v_i))^2 + sum_j (Wu_j * (u_j - u_pref_j))^2
 *
 * All weights enter squared. gamma_sq is the square root of gamma in the
 * notation of Haerkegaard (min ||Wu (u - u_pref)||^2 + gamma ||Wv (B u - v)||^2).
 * Wv and Wu carry the units of v and u, so how closely an unsaturated axis is
 * tracked depends on the size of B: for an axis i that shares no actuators with
 * other axes, the fraction of v_i that is produced is s / (1 + s), with
 * s = gamma_sq^2 * Wv_i^2 * sum_j B_ij^2 / Wu_j^2.
 *
 * Cost function, normalized mode (normalize == true):
 *
 *   J = sum_i (gamma * Wv_i * (B_i u - v_i))^2 + sum_j (Wu_j * (u_j - u_pref_j) / r_j)^2
 *
 * with r_j = u_scale[j], a fixed range of actuator j (not the current bounds).
 * - Wu_j is the cost of using a fraction of the range of actuator j, so it is
 *   comparable between actuators of different types and units.
 * - Wv_i keeps the physical meaning of the legacy mode (it is never rescaled
 *   with B): it sets the priority between axes when v cannot be met.
 * - gamma is computed in every call from B, so that the weakest axis gets the
 *   tracking strength gamma_n:
 *     gamma = gamma_n / min_i ( Wv_i * || B_ij * r_j / Wu_j ||_j )
 *   An unsaturated axis that shares no actuators with other axes then
 *   produces at least gamma_n^2 / (1 + gamma_n^2) of its command (99.99 % for
 *   gamma_n = 100), whatever the units or the size of B. When axes share
 *   actuators this holds approximately. Axes without authority (zero row of B,
 *   or Wv_i = 0) are left out, and gamma is capped so that the strongest axis
 *   stays below WLS_MAX_AXIS_STRENGTH (float accuracy of the solver).
 *   Because gamma follows the weakest axis, an axis with very small but
 *   nonzero authority (e.g. a surface scheduled on airspeed^2 near hover)
 *   drives gamma up to its cap: Wu and the preferred u then hardly matter, and
 *   gamma changes with B. Give such an axis Wv_i = 0, or a B row of exactly 0,
 *   when it should not set gamma.
 * - r_j is a fixed scale, not necessarily the full span: with r_j = MAX_PPRZ
 *   for all actuators (stabilization_indi), a motor spans 0..1 r_j but a servo
 *   -1..1 r_j, so Wu_j is per half of the servo span.
 * - Only the ratios within Wv and within Wu matter: scaling all of Wv or all
 *   of Wu by the same factor does not change the solution.
 * - The share that actuator j takes of an axis i goes with
 *   (B_ij * r_j)^2 / Wu_j^2: with equal Wu, actuators that can do more over
 *   their range do more.
 *
 * @param WLS_p Struct that contains the WLS parameters (see struct WLS_t)
 * @param B The control effectiveness matrix (n_v x n_u)
 * @param u_guess Initial value for u
 * @param W_init Initial working set, if known
 * @param imax Max number of iterations
 */

#ifndef WLS_ALLOC_HEADER
#define WLS_ALLOC_HEADER

#ifndef TEST_ALLOC
#include "generated/airframe.h"
#endif

#ifndef WLS_N_U_MAX
#define WLS_N_U_MAX 6
#endif

#ifndef WLS_N_V_MAX
#define WLS_N_V_MAX 4
#endif

#include <stdbool.h>

/** Normalized mode: default tracking strength of the weakest axis */
#ifndef WLS_DEFAULT_GAMMA_N
#define WLS_DEFAULT_GAMMA_N 100.f
#endif

/** Normalized mode: cap on gamma * (strength of the strongest axis), to keep
 * the primary and secondary objectives within the float accuracy of the solver.
 * Up to 1e6 the float solution stays within 2 % of the double precision cost in
 * the worst case (typically 1e-10); above 1e6 it degrades quickly. A quadrotor
 * with the default legacy weights of stabilization_indi runs at about 4e5. */
#ifndef WLS_MAX_AXIS_STRENGTH
#define WLS_MAX_AXIS_STRENGTH 1e6f
#endif

struct WLS_t{
  int nu;                    // number of actuators
  int nv;                    // number of controlled axes
  float gamma_sq;            // weighting factor WLS (legacy mode, square root of gamma)
  float v[WLS_N_V_MAX];      // Pseudo Control Vector
  float u[WLS_N_U_MAX];      // Allocation of Controls
  float Wv[WLS_N_V_MAX];     // Weighting on different control objectives
  float Wu[WLS_N_U_MAX];     // Weighting on different actuators
  float u_pref[WLS_N_U_MAX]; // Preferred control vector
  float u_min[WLS_N_U_MAX];  // Minimum control vector
  float u_max[WLS_N_U_MAX];  // Maximum control vector
  float PC;                  // Primary cost
  float SC;                  // Secondary cost
  int   iter;                // Number of iterations
  bool  normalize;           // Use the normalized cost function (see wls_alloc)
  float u_scale[WLS_N_U_MAX];// Normalized mode: fixed range of each actuator
  float gamma_n;             // Normalized mode: tracking strength of the weakest axis (0: WLS_DEFAULT_GAMMA_N)
  float gamma;               // Output: factor on the primary objective used in the last call (gamma_sq in legacy mode)
};

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"
extern void send_wls_v(char *name, struct WLS_t* WLS_p, struct transport_tx *trans, struct link_device *dev);
extern void send_wls_u(char *name, struct WLS_t* WLS_p, struct transport_tx *trans, struct link_device *dev);
#endif


extern void wls_alloc(struct WLS_t* WLS_p, float **B, float *u_guess, float *W_init, int imax);


#endif