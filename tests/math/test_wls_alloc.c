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
 * @file tests/math/test_wls_alloc.c
 *
 * Convergence of the WLS control allocation (math/wls/wls_alloc.c) within
 * the iteration limit of the flight code (imax = 10), compared with the
 * exact optimum (enumeration of all active sets in double precision).
 */

#include <stdio.h>
#include "tap.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "std.h"
#include "math/wls/wls_alloc.h"


/* TAP: one test per check */
#define check(_ok, _name) ok((_ok), "%s", (_name))

#define NU_MAX WLS_N_U_MAX
#define NV_MAX WLS_N_V_MAX
#define NC_MAX (NU_MAX + NV_MAX)

struct Problem {
  int nu, nv;
  double B[NV_MAX][NU_MAX];
  double v[NV_MAX], Wv[NV_MAX], Wu[NU_MAX], up[NU_MAX], lo[NU_MAX], hi[NU_MAX], gamma;
};

static double urand(double a, double b) { return a + (b - a) * rand() / (double)RAND_MAX; }

/* legacy cost: sum (gamma Wv (B u - v))^2 + sum (Wu (u - up))^2 */
static double cost(const struct Problem *p, const double *u)
{
  double J = 0;
  for (int i = 0; i < p->nv; i++) {
    double r = -p->v[i];
    for (int j = 0; j < p->nu; j++) { r += p->B[i][j] * u[j]; }
    r *= p->gamma * p->Wv[i];
    J += r * r;
  }
  for (int j = 0; j < p->nu; j++) {
    double r = p->Wu[j] * (u[j] - p->up[j]);
    J += r * r;
  }
  return J;
}

/* solve n x n system in place, partial pivoting */
static int solve(int n, double M[NU_MAX][NU_MAX + 1])
{
  for (int c = 0; c < n; c++) {
    int piv = c;
    for (int r = c + 1; r < n; r++) { if (fabs(M[r][c]) > fabs(M[piv][c])) { piv = r; } }
    if (fabs(M[piv][c]) < 1e-300) { return 0; }
    if (piv != c) { for (int k = 0; k <= n; k++) { double t = M[c][k]; M[c][k] = M[piv][k]; M[piv][k] = t; } }
    for (int r = 0; r < n; r++) {
      if (r == c) { continue; }
      double f = M[r][c] / M[c][c];
      for (int k = c; k <= n; k++) { M[r][k] -= f * M[c][k]; }
    }
  }
  for (int r = 0; r < n; r++) { M[r][n] /= M[r][r]; }
  return 1;
}

/* exact optimum: every actuator free, at its min or at its max */
static double optimum(const struct Problem *p, double *ubest)
{
  int nu = p->nu, ncomb = 1;
  for (int j = 0; j < nu; j++) { ncomb *= 3; }
  double best = INFINITY;
  double A[NC_MAX][NU_MAX], b[NC_MAX];
  int nc = p->nv + nu;
  for (int i = 0; i < p->nv; i++) {
    for (int j = 0; j < nu; j++) { A[i][j] = p->gamma * p->Wv[i] * p->B[i][j]; }
    b[i] = p->gamma * p->Wv[i] * p->v[i];
  }
  for (int i = 0; i < nu; i++) {
    for (int j = 0; j < nu; j++) { A[p->nv + i][j] = (i == j) ? p->Wu[i] : 0.; }
    b[p->nv + i] = p->Wu[i] * p->up[i];
  }
  for (int c = 0; c < ncomb; c++) {
    int st[NU_MAX], fr[NU_MAX], nf = 0, code = c;
    double u[NU_MAX];
    for (int j = 0; j < nu; j++) {
      st[j] = code % 3; code /= 3;
      if (st[j] == 0) { fr[nf++] = j; u[j] = 0; } else { u[j] = (st[j] == 1) ? p->lo[j] : p->hi[j]; }
    }
    if (nf > 0) {
      double M[NU_MAX][NU_MAX + 1];
      for (int r = 0; r < nf; r++) {
        for (int k = 0; k < nf; k++) {
          double s = 0;
          for (int i = 0; i < nc; i++) { s += A[i][fr[r]] * A[i][fr[k]]; }
          M[r][k] = s;
        }
        double s = 0;
        for (int i = 0; i < nc; i++) {
          double bi = b[i];
          for (int j = 0; j < nu; j++) { if (st[j]) { bi -= A[i][j] * u[j]; } }
          s += A[i][fr[r]] * bi;
        }
        M[r][nf] = s;
      }
      if (!solve(nf, M)) { continue; }
      int ok = 1;
      for (int r = 0; r < nf; r++) {
        int j = fr[r];
        double tol = 1e-9 * (p->hi[j] - p->lo[j]);
        if (M[r][nf] < p->lo[j] - tol || M[r][nf] > p->hi[j] + tol) { ok = 0; break; }
        u[j] = M[r][nf];
      }
      if (!ok) { continue; }
    }
    double J = cost(p, u);
    if (J < best) { best = J; memcpy(ubest, u, nu * sizeof(double)); }
  }
  return best;
}

typedef void (*alloc_fn)(struct WLS_t *, float **, float *, float *, int);

struct Stats { int n, notconv, bad; double worst; };

static void run_one(const struct Problem *p, alloc_fn f, int imax, double Jopt, struct Stats *s)
{
  struct WLS_t w;
  float Bf[NV_MAX][NU_MAX], *Bp[NV_MAX];
  memset(&w, 0, sizeof(w));
  w.nu = p->nu; w.nv = p->nv; w.gamma_sq = p->gamma;
  for (int i = 0; i < p->nv; i++) {
    Bp[i] = Bf[i];
    for (int j = 0; j < p->nu; j++) { Bf[i][j] = p->B[i][j]; }
    w.v[i] = p->v[i]; w.Wv[i] = p->Wv[i];
  }
  for (int j = 0; j < p->nu; j++) { w.Wu[j] = p->Wu[j]; w.u_pref[j] = p->up[j]; w.u_min[j] = p->lo[j]; w.u_max[j] = p->hi[j]; }
  f(&w, Bp, NULL, NULL, imax);
  double u[NU_MAX];
  for (int j = 0; j < p->nu; j++) { u[j] = w.u[j]; }
  double rel = (cost(p, u) - Jopt) / fmax(Jopt, 1e-12);
  s->n++;
  if (w.iter > imax) { s->notconv++; }
  if (rel > 0.01) { s->bad++; }
  if (rel > s->worst) { s->worst = rel; }
}

/* quadrotor, stabilization_indi defaults (bebop2_indi G1/G2, legacy weights):
 * u in PPRZ [0, 9600], v = G u_target with u_target partly outside the range */
static void gen_quad(struct Problem *p)
{
  static const double g1[4][4] = {{172.8, -172.8, -172.8, 172.8}, {144., 144., -144., -144.},
                                  {6.24, -6.24, 6.24, -6.24}, {-6.72, -6.72, -6.72, -6.72}};
  static const double g2[4] = {1056., -1056., 1056., -1056.};
  static const double wv[4] = {1000, 1000, 1, 100};
  p->nu = 4; p->nv = 4; p->gamma = 10000.;
  for (int i = 0; i < 4; i++) {
    p->Wv[i] = wv[i];
    for (int j = 0; j < 4; j++) { p->B[i][j] = (g1[i][j] + (i == 2 ? g2[j] : 0.)) / 9600.; }
  }
  double ut[4];
  for (int j = 0; j < 4; j++) {
    p->Wu[j] = 1.; p->up[j] = 0.; p->lo[j] = 0.; p->hi[j] = 9600.;
    ut[j] = urand(-0.5, 1.5) * 9600.;
  }
  for (int i = 0; i < 4; i++) {
    p->v[i] = 0;
    for (int j = 0; j < 4; j++) { p->v[i] += p->B[i][j] * ut[j]; }
  }
}

/* hexacopter, same per-motor effectiveness, motors every 60 deg */
static void gen_hexa(struct Problem *p)
{
  static const double wv[4] = {1000, 1000, 1, 100};
  p->nu = 6; p->nv = 4; p->gamma = 10000.;
  for (int j = 0; j < 6; j++) {
    double a = M_PI / 6. + j * M_PI / 3.;
    double dir = (j % 2) ? 1. : -1.;
    p->B[0][j] = -200. * sin(a) / 9600.;
    p->B[1][j] = 170. * cos(a) / 9600.;
    p->B[2][j] = dir * (6.24 + 1056.) / 9600.;
    p->B[3][j] = -6.72 / 9600.;
    p->Wu[j] = 1.; p->up[j] = 0.; p->lo[j] = 0.; p->hi[j] = 9600.;
  }
  for (int i = 0; i < 4; i++) { p->Wv[i] = wv[i]; }
  double ut[6];
  for (int j = 0; j < 6; j++) { ut[j] = urand(-0.5, 1.5) * 9600.; }
  for (int i = 0; i < 4; i++) {
    p->v[i] = 0;
    for (int j = 0; j < 6; j++) { p->v[i] += p->B[i][j] * ut[j]; }
  }
}

/* generic: 4..8 actuators (motors and servos), random effectiveness */
static void gen_rand(struct Problem *p)
{
  p->nu = 4 + rand() % (NU_MAX - 3); p->nv = 4;
  static const double gs[3] = {1., 10., 100.};
  p->gamma = gs[rand() % 3];
  for (int i = 0; i < 4; i++) {
    double sc = (rand() % 3 == 0) ? 0.01 : ((rand() % 2) ? 1. : 10.);
    p->Wv[i] = urand(0.5, 10.);
    p->v[i] = urand(-1., 1.) * ((rand() % 2) ? 1. : 5.);
    for (int j = 0; j < p->nu; j++) { p->B[i][j] = sc * urand(-1.7, 1.7); }
  }
  for (int j = 0; j < p->nu; j++) {
    p->Wu[j] = urand(0.5, 2.); p->up[j] = 0.; p->lo[j] = urand(-1., 0.); p->hi[j] = urand(0.1, 1.);
  }
}

static void study(const char *name, void (*gen)(struct Problem *), int n, int *bad10, int *bad100)
{
  struct Stats s10 = {0}, s100 = {0};
  srand(1);
  for (int k = 0; k < n; k++) {
    struct Problem p;
    double uo[NU_MAX];
    gen(&p);
    double Jopt = optimum(&p, uo);
    run_one(&p, wls_alloc, 10, Jopt, &s10);
    run_one(&p, wls_alloc, 100, Jopt, &s100);
  }
  note("  %-26s n=%d  imax=10: not converged %d, cost >1%% above optimum %d, worst %.3g x  |  imax=100: %d, %d, %.3g x",
       name, n, s10.notconv, s10.bad, 1. + s10.worst, s100.notconv, s100.bad, 1. + s100.worst);
  *bad10 = s10.bad;
  *bad100 = s100.bad;
}

int main(void)
{
  plan(NO_PLAN);

  int q10, q100, h10, h100, r10, r100;
  study("quad (bebop2 G, legacy)", gen_quad, 500, &q10, &q100);
  study("hexa (legacy)", gen_hexa, 500, &h10, &h100);
  study("random 4..8 act, 4 axes", gen_rand, 500, &r10, &r100);
  check(q10 == 0, "quad: WLS within 1% of optimum in 10 iterations");
  check(h10 == 0, "hexa: WLS within 1% of optimum in 10 iterations");
  check(r100 == 0, "random: WLS within 1% of optimum in 100 iterations");

  done_testing();
}
