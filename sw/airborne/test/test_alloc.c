/*
 * Copyright (C) 2009 Antoine Drouin <poinix@gmail.com>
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
 * @file test_alloc.c
 *
 * Test routine for WLS (weighted least squares) control allocation
 *
 * Checks the legacy cost function against a precomputed solution from Matlab,
 * and the properties of the normalized cost function (see wls_alloc.h).
 * Build and run with: make test_alloc && ./test_alloc
 * The program returns non-zero if a check fails.
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "std.h"
#include "math/wls/wls_alloc.h"

static int failures = 0;

static void check(bool ok, const char *name)
{
  printf("%s: %s\n", ok ? "PASS" : "FAIL", name);
  if (!ok) { failures++; }
}

/** Set up a problem with the rows of B (n_v x n_u, row major) */
static void setup(struct WLS_t *w, float **Bp, float *B, int nu, int nv)
{
  memset(w, 0, sizeof(*w));
  w->nu = nu;
  w->nv = nv;
  for (int i = 0; i < nv; i++) {
    Bp[i] = &B[i * nu];
  }
}

/** Produced pseudo-control B u for axis i */
static float produced(struct WLS_t *w, float **B, int i)
{
  float a = 0.f;
  for (int j = 0; j < w->nu; j++) {
    a += B[i][j] * w->u[j];
  }
  return a;
}

/** Largest relative difference between two control vectors */
static float max_rel_diff(const float *a, const float *b, int n, float scale)
{
  float d = 0.f;
  for (int j = 0; j < n; j++) {
    d = Max(d, fabsf(a[j] - b[j]) / scale);
  }
  return d;
}

/*
 * CargoUAS1 in hover: 4 motors (0..3) and 4 flaps (4..7), axes roll, pitch,
 * yaw, thrust. Effectiveness per pprz unit.
 */
#define CARGO_NU 8
#define CARGO_NV 4
static const float cargo_B[CARGO_NV * CARGO_NU] = {
  2.2e-3f, -2.2e-3f, 2.2e-3f, -2.2e-3f, 0.f, 0.f, 0.f, 0.f,
  2.2e-3f, 2.2e-3f, -2.2e-3f, -2.2e-3f, 0.f, 0.f, 0.f, 0.f,
  0.21e-3f, -0.21e-3f, -0.21e-3f, 0.21e-3f, -0.0314e-3f, 0.0314e-3f, -0.0528e-3f, 0.0528e-3f,
  -0.55e-3f, -0.55e-3f, -0.55e-3f, -0.55e-3f, 0.f, 0.f, 0.f, 0.f
};

static void setup_cargo(struct WLS_t *w, float **Bp, float *B, bool normalize)
{
  memcpy(B, cargo_B, sizeof(cargo_B));
  setup(w, Bp, B, CARGO_NU, CARGO_NV);
  const float Wv[CARGO_NV] = {1000.f, 1000.f, 1.f, 100.f};
  const float v[CARGO_NV] = {0.f, 0.f, 1.f, -9.81f}; // no actuator saturates
  for (int i = 0; i < CARGO_NV; i++) {
    w->Wv[i] = Wv[i];
    w->v[i] = v[i];
  }
  for (int j = 0; j < CARGO_NU; j++) {
    bool servo = j >= 4;
    w->Wu[j] = servo ? 1.f : 10.f;
    w->u_min[j] = servo ? -9600.f : 1500.f;
    w->u_max[j] = 9600.f;
    w->u_scale[j] = 9600.f;
  }
  w->gamma_sq = 10000.f;
  w->normalize = normalize;
}

/* Legacy mode, compared to the solution of Matlab's lsqlin */
static void test_legacy_matlab(void)
{
  float u_c[6] = {4614, 4210, 4210, 4614, 4210, 4210};
  float B[4 * 6] = {
    0.0f, -0.015f, 0.015f, 0.0f, -0.015f, 0.015f,
    0.015f, -0.010f, -0.010f, 0.015f, -0.010f, -0.010f,
    0.103f, 0.103f, 0.103f, -0.103f, -0.103f, -0.103f,
    -0.0009f, -0.0009f, -0.0009f, -0.0009f, -0.0009f, -0.0009f
  };
  float *Bp[4];
  struct WLS_t w;
  setup(&w, Bp, B, 6, 4);
  const float Wv[4] = {100, 100, 1, 10};
  const float v[4] = {240.f, -240.5658f, 600.f, 1.8532f};
  for (int i = 0; i < 4; i++) {
    w.Wv[i] = Wv[i];
    w.v[i] = v[i];
  }
  for (int j = 0; j < 6; j++) {
    w.Wu[j] = 1.f;
    w.u_min[j] = -u_c[j];
    w.u_max[j] = 9600.f - u_c[j];
    w.u_pref[j] = w.u_min[j];
  }
  wls_alloc(&w, Bp, NULL, NULL, 10);

  const float du_matlab[6] = {-4614.0f, 426.064612091305f, 5390.0f, -4614.0f, -4210.0f, 5390.0f};
  check(w.gamma == 100000.f, "legacy: gamma_sq = 0 gives the default 1e5, reported in gamma");
  check(max_rel_diff(w.u, du_matlab, 6, 9600.f) < 1e-3f, "legacy: matches Matlab lsqlin within 0.1 % of the range");
}

/* Legacy mode tracks only part of a weakly weighted axis; normalized mode tracks it */
static void test_cargo_hover(void)
{
  float B[CARGO_NV * CARGO_NU];
  float *Bp[CARGO_NV];
  struct WLS_t w;

  setup_cargo(&w, Bp, B, false);
  wls_alloc(&w, Bp, NULL, NULL, 10);
  float yaw_legacy = produced(&w, Bp, 2) / w.v[2];
  printf("      legacy yaw tracking %.4f\n", yaw_legacy);
  check(yaw_legacy > 0.47f && yaw_legacy < 0.49f, "legacy: CargoUAS1 hover yaw is only ~48 % tracked");

  setup_cargo(&w, Bp, B, true);
  wls_alloc(&w, Bp, NULL, NULL, 10);
  float yaw = produced(&w, Bp, 2) / w.v[2];
  float thrust = produced(&w, Bp, 3) / w.v[3];
  printf("      normalized yaw tracking %.6f, thrust %.6f, gamma %g\n", yaw, thrust, w.gamma);
  // bound 1e4 / (1 + 1e4) = 0.99990 (exact in double); float leaves the flaps ~0.1 pprz off
  check(yaw > 0.9998f && fabsf(thrust - 1.f) < 1e-4f
        && fabsf(produced(&w, Bp, 0)) < 1e-3f && fabsf(produced(&w, Bp, 1)) < 1e-3f,
        "normalized: CargoUAS1 hover tracks all axes (yaw 99.99 % within float accuracy)");
}

/* Normalized mode: only the ratios within Wv and within Wu matter */
static void test_scale_invariance(void)
{
  float B[CARGO_NV * CARGO_NU];
  float *Bp[CARGO_NV];
  struct WLS_t w;

  setup_cargo(&w, Bp, B, true);
  w.v[0] = 3.f; // also some roll
  wls_alloc(&w, Bp, NULL, NULL, 10);
  float u_ref[CARGO_NU];
  memcpy(u_ref, w.u, sizeof(u_ref));

  setup_cargo(&w, Bp, B, true);
  w.v[0] = 3.f;
  for (int j = 0; j < CARGO_NU; j++) { w.Wu[j] *= 7.f; }
  for (int i = 0; i < CARGO_NV; i++) { w.Wv[i] *= 0.3f; }
  wls_alloc(&w, Bp, NULL, NULL, 10);
  float d = max_rel_diff(w.u, u_ref, CARGO_NU, 9600.f);
  printf("      max difference %g of the range\n", d);
  check(d < 1e-4f, "normalized: scaling all Wu and all Wv does not change u");
}

/* Normalized mode: the unit of an actuator does not matter */
static void test_unit_invariance(void)
{
  float B[CARGO_NV * CARGO_NU];
  float *Bp[CARGO_NV];
  struct WLS_t w;

  setup_cargo(&w, Bp, B, true);
  w.v[1] = -4.f; // some pitch
  wls_alloc(&w, Bp, NULL, NULL, 10);
  float u_ref[CARGO_NU];
  memcpy(u_ref, w.u, sizeof(u_ref));

  // flap 6 and motor 1 in other units: u' = u / k, B' = B * k
  const int idx[2] = {6, 1};
  const float k[2] = {1000.f, 0.01f};
  setup_cargo(&w, Bp, B, true);
  w.v[1] = -4.f;
  for (int n = 0; n < 2; n++) {
    int j = idx[n];
    for (int i = 0; i < CARGO_NV; i++) { Bp[i][j] *= k[n]; }
    w.u_min[j] /= k[n];
    w.u_max[j] /= k[n];
    w.u_pref[j] /= k[n];
    w.u_scale[j] /= k[n];
  }
  wls_alloc(&w, Bp, NULL, NULL, 10);
  for (int n = 0; n < 2; n++) { w.u[idx[n]] *= k[n]; }
  float d = max_rel_diff(w.u, u_ref, CARGO_NU, 9600.f);
  printf("      max difference %g of the range\n", d);
  check(d < 1e-4f, "normalized: changing the unit of an actuator does not change the physical u");
}

/*
 * Normalized mode: decoupled axes (each with its own actuators) track at least
 * gamma_n^2 / (1 + gamma_n^2) of their command, whatever the overall size of B.
 * The axis strengths stay within a factor 1e4 of each other, so the cap on gamma
 * is not active.
 */
static uint32_t seed = 12345;
static float rand_unit(void)
{
  seed = seed * 1664525u + 1013904223u;
  return (float)(seed >> 8) / 16777216.f;
}

static void test_tracking_guarantee(void)
{
  const float gamma_n = 10.f; // 99.0 %, so the bound is visible in float
  const float bound = gamma_n * gamma_n / (1.f + gamma_n * gamma_n);
  float worst = 1.f;
  for (int t = 0; t < 500; t++) {
    float B[3 * 6] = {0};
    float *Bp[3];
    struct WLS_t w;
    setup(&w, Bp, B, 6, 3);
    w.normalize = true;
    w.gamma_n = gamma_n;
    float scale = powf(10.f, -8.f + 8.f * rand_unit()); // overall size of B: 1e-8 .. 1
    for (int i = 0; i < 3; i++) {
      float axis = powf(10.f, 2.f * rand_unit()); // axis authority within 2 decades
      for (int a = 0; a < 2; a++) {
        int j = 2 * i + a;
        float e = scale * axis * (0.3f + rand_unit());
        Bp[i][j] = (rand_unit() < 0.5f) ? e : -e;
        w.Wu[j] = 0.5f + 4.5f * rand_unit();
        w.u_scale[j] = 9600.f;
        w.u_min[j] = -1e20f; // unsaturated
        w.u_max[j] = 1e20f;
      }
      w.Wv[i] = powf(10.f, rand_unit()); // 1 .. 10
      w.v[i] = (rand_unit() < 0.5f) ? 1.f : -1.f;
    }
    wls_alloc(&w, Bp, NULL, NULL, 10);
    for (int i = 0; i < 3; i++) {
      worst = Min(worst, produced(&w, Bp, i) / w.v[i]);
    }
  }
  printf("      worst tracking %.6f, bound %.6f\n", worst, bound);
  check(worst >= bound - 1e-4f, "normalized: decoupled axes track at least gamma_n^2/(1+gamma_n^2), for any size of B");
}

/* Normalized mode: axes without authority or weight do not drive gamma */
static void test_zero_axes(void)
{
  float B[CARGO_NV * CARGO_NU];
  float *Bp[CARGO_NV];
  struct WLS_t w;

  setup_cargo(&w, Bp, B, true);
  wls_alloc(&w, Bp, NULL, NULL, 10);
  float gamma_ref = w.gamma;

  // roll row without authority (like taxi mode) and pitch without weight:
  // yaw stays the weakest axis, so gamma is the same
  setup_cargo(&w, Bp, B, true);
  for (int j = 0; j < CARGO_NU; j++) { Bp[0][j] = 0.f; }
  w.Wv[1] = 0.f;
  wls_alloc(&w, Bp, NULL, NULL, 10);
  bool finite = true;
  for (int j = 0; j < CARGO_NU; j++) { finite &= isfinite(w.u[j]); }
  check(finite && fabsf(w.gamma - gamma_ref) <= 1e-6f * gamma_ref,
        "normalized: zero row and Wv = 0 are left out of gamma");

  // nothing has authority: gamma = gamma_n
  setup_cargo(&w, Bp, B, true);
  memset(B, 0, sizeof(B));
  wls_alloc(&w, Bp, NULL, NULL, 10);
  check(w.gamma == WLS_DEFAULT_GAMMA_N, "normalized: without any authority, gamma = gamma_n");
}

/* Normalized mode: gamma is capped for very different axis strengths */
static void test_cap(void)
{
  float B[CARGO_NV * CARGO_NU];
  float *Bp[CARGO_NV];
  struct WLS_t w;

  setup_cargo(&w, Bp, B, true);
  w.Wv[2] = 1e-6f; // yaw extremely weak compared to roll and pitch
  wls_alloc(&w, Bp, NULL, NULL, 10);
  // strength of the strongest axis (roll or pitch, both motors only)
  float sum = 0.f;
  for (int j = 0; j < 4; j++) {
    float b = Bp[0][j] * 9600.f / w.Wu[j];
    sum += b * b;
  }
  float strength_max = w.Wv[0] * sqrtf(sum);
  printf("      gamma %g, gamma * max strength %g\n", w.gamma, w.gamma * strength_max);
  check(w.gamma * strength_max <= WLS_MAX_AXIS_STRENGTH * 1.0001f, "normalized: gamma is capped");
  float roll = produced(&w, Bp, 0), pitch = produced(&w, Bp, 1);
  check(fabsf(roll) < 1e-3f && fabsf(pitch) < 1e-3f
        && fabsf(produced(&w, Bp, 3) / w.v[3] - 1.f) < 1e-4f,
        "normalized: strong axes are still tracked when the cap is active");
}

int main(void)
{
  test_legacy_matlab();
  test_cargo_hover();
  test_scale_invariance();
  test_unit_invariance();
  test_tracking_guarantee();
  test_zero_axes();
  test_cap();
  printf("%s: %d failure(s)\n", failures ? "FAILED" : "ALL PASSED", failures);
  return failures ? 1 : 0;
}
