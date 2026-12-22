/*
 * Copyright (C) 2026 Ewoud Smeur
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
 * @file modules/calibration/mag_calib_gyro_ekf.c
 *
 * EKF of the gyro-aided magnetometer calibration, see mag_calib_gyro_ekf.h
 */

#include "modules/calibration/mag_calib_gyro_ekf.h"
#include <string.h>

#define MCG_MAX_ROT 0.5f      ///< limit of the rotation correction (rad)
#define MCG_MAX_SCALE 0.5f    ///< limit of the scale correction (relative)
#define MCG_MIN_VAR 1e-12f    ///< minimum variance on the diagonal

/** [v]x, the cross product matrix */
static void skew(float S[3][3], const struct FloatVect3 *v)
{
  S[0][0] = 0.f;   S[0][1] = -v->z; S[0][2] = v->y;
  S[1][0] = v->z;  S[1][1] = 0.f;   S[1][2] = -v->x;
  S[2][0] = -v->y; S[2][1] = v->x;  S[2][2] = 0.f;
}

/** R = exp([v]x), the rotation of a rotation vector
 * (the math library gives the frame rotation by v, exp(-[v]x)) */
static void rmat_of_rotvec(struct FloatRMat *R, const struct FloatVect3 *v)
{
  struct FloatVect3 mv;
  struct FloatQuat q;
  VECT3_SMUL(mv, *v, -1.f);
  float_quat_of_orientation_vect(&q, &mv);
  float_rmat_of_quat(R, &q);
}

/** v with R = exp([v]x) */
static void rotvec_of_rmat(struct FloatVect3 *v, const struct FloatRMat *R)
{
  struct FloatQuat q;
  float_quat_of_rmat(&q, R);
  float_quat_wrap_shortest(&q);
  float n = sqrtf(q.qx * q.qx + q.qy * q.qy + q.qz * q.qz);
  float a = n > 1e-7f ? 2.f * atan2f(n, q.qi) / n : 2.f;
  // q is the frame rotation by -v
  VECT3_ASSIGN(*v, -a * q.qx, -a * q.qy, -a * q.qz);
}

/** M = R as a float[3][3], for the matrix functions */
static void mat_of_rmat(float M[3][3], const struct FloatRMat *R)
{
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      M[i][j] = RMAT_ELMT(*R, i, j);
    }
  }
}

/** W = R^T diag(1/(1+sig)) R */
static void scale_matrix(float W[3][3], const struct MagCalibGyroEkf *ekf)
{
  float d[3];
  for (int k = 0; k < 3; k++) {
    d[k] = 1.f / (1.f + ekf->x[MCG_SIG + k]);
  }
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      W[i][j] = 0.f;
      for (int k = 0; k < 3; k++) {
        W[i][j] += RMAT_ELMT(ekf->body_to_sensor, k, i) * d[k] * RMAT_ELMT(ekf->body_to_sensor, k, j);
      }
    }
  }
}

/** Symmetric covariance with a positive diagonal */
static void symmetrize(struct MagCalibGyroEkf *ekf)
{
  for (int i = 0; i < MCG_NX; i++) {
    for (int j = i + 1; j < MCG_NX; j++) {
      float v = 0.5f * (ekf->P[i][j] + ekf->P[j][i]);
      ekf->P[i][j] = v;
      ekf->P[j][i] = v;
    }
    if (ekf->P[i][i] < MCG_MIN_VAR) {
      ekf->P[i][i] = MCG_MIN_VAR;
    }
  }
}

static void limit_states(struct MagCalibGyroEkf *ekf)
{
  for (int i = 0; i < 3; i++) {
    BoundAbs(ekf->x[MCG_RHO + i], MCG_MAX_ROT);
    BoundAbs(ekf->x[MCG_SIG + i], MCG_MAX_SCALE);
  }
}

/** P = J P J^T, with J the identity except the block M at the rows and columns i0 to i0+2 */
static void cov_block_transform(struct MagCalibGyroEkf *ekf, int i0, float M[3][3])
{
  float rows[3][MCG_NX], cols[MCG_NX][3];
  float *_Pr[3], *_Pc[MCG_NX];
  for (int i = 0; i < MCG_NX; i++) {
    _Pc[i] = &ekf->P[i][i0];
  }
  for (int i = 0; i < 3; i++) {
    _Pr[i] = ekf->P[i0 + i];
  }
  MAKE_MATRIX_PTR(_M, M, 3);
  MAKE_MATRIX_PTR(_rows, rows, 3);
  MAKE_MATRIX_PTR(_cols, cols, MCG_NX);
  float_mat_mul(_rows, _M, _Pr, 3, 3, MCG_NX);              // M P(i0:i0+3, :)
  float_mat_copy(_Pr, _rows, 3, MCG_NX);
  float_mat_mul_transpose(_cols, _Pc, _M, MCG_NX, 3, 3);    // P(:, i0:i0+3) M^T
  float_mat_copy(_Pc, _cols, MCG_NX, 3);
}

/**
 * Initialize the filter: no correction of the calibration of the IMU module
 * @param body_to_sensor rotation of the IMU calibration
 */
void mag_calib_gyro_ekf_init(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                             const struct FloatRMat *body_to_sensor)
{
  memset(ekf, 0, sizeof(*ekf));
  ekf->body_to_sensor = *body_to_sensor;
  ekf->mscale = 1.f;
  float std0[MCG_NX];
  for (int i = 0; i < 3; i++) {
    std0[MCG_H + i] = p->std0_field;
    std0[MCG_BG + i] = p->std0_bias;
    std0[MCG_DN + i] = p->std0_offset;
    std0[MCG_DK + i] = p->std0_current;
    std0[MCG_RHO + i] = p->std0_rot;
    std0[MCG_SIG + i] = p->std0_scale;
  }
  for (int i = 0; i < MCG_NX; i++) {
    ekf->P[i][i] = std0[i] * std0[i];
  }
  ekf->started = false;
}

/**
 * Start (or restart after a pause) the field state from a measurement, keeping the calibration
 * @param m magnetometer, body frame (as calibrated by the IMU module)
 * @param current battery current (A)
 */
void mag_calib_gyro_ekf_start(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                              const struct FloatVect3 *m, float current)
{
  if (!ekf->started && ekf->updates == 0) {
    // scale the input to a unit field norm, for an IMU calibration of any scale (e.g. a driver
    // without one): the scale corrections are then small
    float n = float_vect3_norm(m);
    if (n > 1e-3f && fabsf(n - 1.f) > 0.05f) {
      ekf->mscale = 1.f / n;
    }
  }
  struct FloatVect3 h;
  mag_calib_gyro_ekf_correct(ekf, p, m, current, &h);
  float n = float_vect3_norm(&h);
  if (n > 0.1f) {
    VECT3_SDIV(h, h, n);
  } else {
    FLOAT_VECT3_ZERO(h);
  }
  ekf->x[MCG_H] = h.x;
  ekf->x[MCG_H + 1] = h.y;
  ekf->x[MCG_H + 2] = h.z;
  // field uncertain, uncorrelated
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < MCG_NX; j++) {
      ekf->P[MCG_H + i][j] = 0.f;
      ekf->P[j][MCG_H + i] = 0.f;
    }
    ekf->P[MCG_H + i][MCG_H + i] = p->std0_field * p->std0_field;
  }
  ekf->started = true;
}

/**
 * Propagation with the gyros
 * @param dtheta integrated gyro rates since the last step (rad, body frame, bias included)
 * @param dt time since the last step (s)
 */
void mag_calib_gyro_ekf_predict(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                const struct FloatVect3 *dtheta, float dt)
{
  if (!ekf->started || dt <= 0.f) {
    return;
  }
  float *x = ekf->x;
  // h+ = exp(-[dtheta - b dt]x) h
  struct FloatVect3 v, h, hn;
  struct FloatRMat Phi;
  VECT3_ASSIGN(v, x[MCG_BG] * dt - dtheta->x, x[MCG_BG + 1] * dt - dtheta->y, x[MCG_BG + 2] * dt - dtheta->z);
  rmat_of_rotvec(&Phi, &v);
  VECT3_ASSIGN(h, x[MCG_H], x[MCG_H + 1], x[MCG_H + 2]);
  float_rmat_vmult(&hn, &Phi, &h);
  x[MCG_H] = hn.x;
  x[MCG_H + 1] = hn.y;
  x[MCG_H + 2] = hn.z;

  // F = I except the field rows G = [Phi, -dt [h+]x, 0 ...], so P = F P F^T only changes the
  // field rows and columns: A = G P(0:6, :), then the field columns [A; P(3:, :)](:, 0:6) G^T
  float G[3][6], S[3][3], Gp[3][3];
  mat_of_rmat(Gp, &Phi);
  skew(S, &hn);
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      G[i][j] = Gp[i][j];
      G[i][3 + j] = -dt * S[i][j];
    }
  }
  float A[3][MCG_NX], B[MCG_NX][3];
  float *_M[MCG_NX];
  MAKE_MATRIX_PTR(_G, G, 3);
  MAKE_MATRIX_PTR(_P, ekf->P, MCG_NX);
  MAKE_MATRIX_PTR(_A, A, 3);
  MAKE_MATRIX_PTR(_B, B, MCG_NX);
  float_mat_mul(_A, _G, _P, 3, 6, MCG_NX);
  for (int i = 0; i < MCG_NX; i++) {
    _M[i] = (i < 3) ? A[i] : ekf->P[i];
  }
  float_mat_mul_transpose(_B, _M, _G, MCG_NX, 6, 3);
  float_mat_copy(_P, _A, 3, MCG_NX);
  float_mat_copy(_P, _B, MCG_NX, 3);

  for (int i = 0; i < 3; i++) {
    ekf->P[MCG_H + i][MCG_H + i] += p->q_field * dt;
    ekf->P[MCG_BG + i][MCG_BG + i] += p->q_bias * dt;
    for (int k = MCG_DN; k < MCG_NX; k += 3) {
      ekf->P[k + i][k + i] += p->q_cal * dt;
    }
  }
}

/**
 * Measurement update of nz (1 or 3) rows H with the innovation y and noise variances r
 * @param gate innovation gate (chi2 = y^T S^-1 y), 0 for none
 * @return false if rejected by the gate
 */
static bool kalman_update(struct MagCalibGyroEkf *ekf, int nz, float H[][MCG_NX], float *y, const float *r,
                          float gate)
{
  float PHt[MCG_NX][3], S[3][3], Si[3][3], K[MCG_NX][3], dx[MCG_NX], row[MCG_NX];
  MAKE_MATRIX_PTR(_P, ekf->P, MCG_NX);
  MAKE_MATRIX_PTR(_H, H, nz);
  MAKE_MATRIX_PTR(_PHt, PHt, MCG_NX);
  MAKE_MATRIX_PTR(_S, S, 3);
  MAKE_MATRIX_PTR(_Si, Si, 3);
  MAKE_MATRIX_PTR(_K, K, MCG_NX);
  float *_row[1] = { row };

  // S = H P H^T + R
  float_mat_mul_transpose(_PHt, _P, _H, MCG_NX, MCG_NX, nz);
  float_mat_mul(_S, _H, _PHt, nz, MCG_NX, nz);
  for (int a = 0; a < nz; a++) {
    S[a][a] += r[a];
  }
  // S^-1 (S is positive definite: no pivoting needed; float_mat_inv_3d can't be used, it takes a
  // determinant below FLT_EPSILON as singular and S is of the order of r_mag)
  float_mat_invert(_Si, _S, nz);
  if (gate > 0.f) {
    float Siy[3];
    float_mat_vect_mul(Siy, _Si, y, nz, nz);
    float chi2 = 0.f;
    for (int a = 0; a < nz; a++) {
      chi2 += y[a] * Siy[a];
    }
    if (chi2 > gate) {
      return false;
    }
  }
  // K = P H^T S^-1
  float_mat_mul(_K, _PHt, _Si, MCG_NX, nz, nz);
  // x = x + K y
  float_mat_vect_mul(dx, _K, y, MCG_NX, nz);
  float_vect_add(ekf->x, dx, MCG_NX);
  // P = P - K (P H^T)^T, a row at a time
  for (int i = 0; i < MCG_NX; i++) {
    float_mat_mul_transpose(_row, &_K[i], _PHt, 1, nz, MCG_NX);
    float_vect_sub(ekf->P[i], row, MCG_NX);
  }
  symmetrize(ekf);
  limit_states(ekf);
  return true;
}

/**
 * Update with a magnetometer measurement
 * @param m magnetometer, body frame (calibrated by the IMU module, scaled by mscale in the filter)
 * @param current battery current (A)
 * @return true if accepted
 */
bool mag_calib_gyro_ekf_update(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                               const struct FloatVect3 *m, float current)
{
  if (!ekf->started) {
    return false;
  }
  const float *x = ekf->x;
  float ic = current / p->current_ref;

  // field norm gate (local disturbances, e.g. near steel)
  struct FloatVect3 hc;
  mag_calib_gyro_ekf_correct(ekf, p, m, current, &hc);
  if (fabsf(float_vect3_norm(&hc) - 1.f) > p->norm_gate) {
    ekf->rejected++;
    return false;
  }

  // prediction: m = dn + dk ic + W g, g = exp(-[rho]x) h
  struct FloatVect3 mrho, h, g, Rg;
  struct FloatRMat Dt_r;
  float W[3][3], Dt[3][3], Gs[3][3], Wg[3];
  scale_matrix(W, ekf);
  VECT3_ASSIGN(mrho, -x[MCG_RHO], -x[MCG_RHO + 1], -x[MCG_RHO + 2]);
  VECT3_ASSIGN(h, x[MCG_H], x[MCG_H + 1], x[MCG_H + 2]);
  rmat_of_rotvec(&Dt_r, &mrho);
  float_rmat_vmult(&g, &Dt_r, &h);
  mat_of_rmat(Dt, &Dt_r);
  skew(Gs, &g);
  float gv[3] = { g.x, g.y, g.z };
  MAKE_MATRIX_PTR(_W, W, 3);
  MAKE_MATRIX_PTR(_Dt, Dt, 3);
  MAKE_MATRIX_PTR(_Gs, Gs, 3);
  float_mat_vect_mul(Wg, _W, gv, 3, 3);

  float H[3][MCG_NX];
  memset(H, 0, sizeof(H));
  float *_Hh[3] = { &H[0][MCG_H], &H[1][MCG_H], &H[2][MCG_H] };
  float *_Hr[3] = { &H[0][MCG_RHO], &H[1][MCG_RHO], &H[2][MCG_RHO] };
  float_mat_mul(_Hh, _W, _Dt, 3, 3, 3);   // d/dh = W exp(-[rho]x)
  // d/drho = W [g]x, with the Jacobian of exp(-[rho]x) taken as the identity (an error of about
  // |rho|/2 in the gain: slower convergence for a large rotation correction, no bias since the
  // innovation uses the exact model)
  float_mat_mul(_Hr, _W, _Gs, 3, 3, 3);
  // d/dsig_j = -R_j^T (R_j g) / (1+sig_j)^2, with R_j the row j of body_to_sensor
  float_rmat_vmult(&Rg, &ekf->body_to_sensor, &g);
  float rg[3] = { Rg.x, Rg.y, Rg.z };
  float mv[3] = { ekf->mscale * m->x, ekf->mscale * m->y, ekf->mscale * m->z };
  float y[3], r[3];
  for (int i = 0; i < 3; i++) {
    y[i] = mv[i] - (x[MCG_DN + i] + x[MCG_DK + i] * ic + Wg[i]);
    r[i] = p->r_mag;
    H[i][MCG_DN + i] = 1.f;
    H[i][MCG_DK + i] = ic;
    for (int j = 0; j < 3; j++) {
      float d = 1.f + x[MCG_SIG + j];
      H[i][MCG_SIG + j] = -RMAT_ELMT(ekf->body_to_sensor, j, i) * rg[j] / (d * d);
    }
  }
  if (!kalman_update(ekf, 3, H, y, r, p->chi2_gate)) {
    ekf->rejected++;
    return false;
  }
  ekf->res_var += 0.002f * ((y[0] * y[0] + y[1] * y[1] + y[2] * y[2]) / 3.f - ekf->res_var);

  // unit field norm (fixes the scale)
  float Hn[1][MCG_NX];
  memset(Hn, 0, sizeof(Hn));
  float h2 = 0.f;
  for (int i = 0; i < 3; i++) {
    Hn[0][MCG_H + i] = 2.f * x[MCG_H + i];
    h2 += x[MCG_H + i] * x[MCG_H + i];
  }
  float yn = 1.f - h2;
  kalman_update(ekf, 1, Hn, &yn, &p->r_norm, 0.f);

  ekf->updates++;
  return true;
}

/**
 * Corrected magnetometer (body frame, unit field)
 * h = exp([rho]x) R^T diag(1+sig) R (mscale m - dn - dk I/I_ref)
 */
void mag_calib_gyro_ekf_correct(const struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                const struct FloatVect3 *m, float current, struct FloatVect3 *h)
{
  const float *x = ekf->x;
  float ic = current / p->current_ref;
  struct FloatVect3 u, v, w, rho;
  struct FloatRMat D;
  const float k = ekf->mscale;
  VECT3_ASSIGN(u, k * m->x - x[MCG_DN] - x[MCG_DK] * ic, k * m->y - x[MCG_DN + 1] - x[MCG_DK + 1] * ic,
               k * m->z - x[MCG_DN + 2] - x[MCG_DK + 2] * ic);
  float_rmat_vmult(&v, &ekf->body_to_sensor, &u);
  v.x *= 1.f + x[MCG_SIG];
  v.y *= 1.f + x[MCG_SIG + 1];
  v.z *= 1.f + x[MCG_SIG + 2];
  float_rmat_transp_vmult(&w, &ekf->body_to_sensor, &v);
  VECT3_ASSIGN(rho, x[MCG_RHO], x[MCG_RHO + 1], x[MCG_RHO + 2]);
  rmat_of_rotvec(&D, &rho);
  float_rmat_vmult(h, &D, &w);
}

/**
 * Calibration of the IMU module with the corrections applied
 * @param cal0 calibration the filter corrects (the one of the IMU module when it started)
 * @param cal corrected calibration
 */
void mag_calib_gyro_ekf_calibration(const struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                                    const struct MagCalibGyroCal *cal0, struct MagCalibGyroCal *cal)
{
  const float *x = ekf->x;
  struct FloatVect3 s0, dn, dk, sdn, sdk, sig1, mrho;
  struct FloatRMat Dt;
  // scale of the filter input: the calibration of the IMU module times mscale
  VECT3_SMUL(s0, cal0->scale, ekf->mscale);
  // offsets in the sensor frame: diag(1/s0) R0 dn
  VECT3_ASSIGN(dn, x[MCG_DN], x[MCG_DN + 1], x[MCG_DN + 2]);
  VECT3_ASSIGN(dk, x[MCG_DK], x[MCG_DK + 1], x[MCG_DK + 2]);
  float_rmat_vmult(&sdn, &cal0->body_to_sensor, &dn);
  float_rmat_vmult(&sdk, &cal0->body_to_sensor, &dk);
  VECT3_EW_DIV(sdn, sdn, s0);
  VECT3_EW_DIV(sdk, sdk, s0);
  VECT3_SDIV(sdk, sdk, p->current_ref);
  VECT3_SUM(cal->neutral, cal0->neutral, sdn);
  VECT3_SUM(cal->current_scale, cal0->current_scale, sdk);
  VECT3_ASSIGN(sig1, 1.f + x[MCG_SIG], 1.f + x[MCG_SIG + 1], 1.f + x[MCG_SIG + 2]);
  VECT3_EW_MUL(cal->scale, s0, sig1);
  // body_to_sensor = R0 exp([rho]x)^T = R0 exp(-[rho]x)
  VECT3_ASSIGN(mrho, -x[MCG_RHO], -x[MCG_RHO + 1], -x[MCG_RHO + 2]);
  rmat_of_rotvec(&Dt, &mrho);
  float_rmat_comp(&cal->body_to_sensor, &Dt, &cal0->body_to_sensor);
}

/**
 * Corrections relative to a new calibration of the IMU module (after it is set to the estimate,
 * possibly rounded), so the filter goes on without a jump
 * @param cal_set calibration now in the IMU module
 * @param cal_est estimated calibration (mag_calib_gyro_ekf_calibration)
 */
void mag_calib_gyro_ekf_rebase(struct MagCalibGyroEkf *ekf, const struct MagCalibGyroParams *p,
                               const struct MagCalibGyroCal *cal_set, const struct MagCalibGyroCal *cal_est)
{
  float *x = ekf->x;
  float s_est[3] = { cal_est->scale.x, cal_est->scale.y, cal_est->scale.z };
  float s_set[3] = { cal_set->scale.x, cal_set->scale.y, cal_set->scale.z };
  float s_old[3];
  // input scale so the estimate is a small scale correction of the new calibration (1 when it is
  // set to the estimate), s_set the scale of the filter input from now on
  float mscale = 0.f;
  for (int i = 0; i < 3; i++) {
    s_old[i] = s_est[i] / (1.f + x[MCG_SIG + i]);
    mscale += s_est[i] / s_set[i] / 3.f;
  }
  ekf->mscale = mscale > 0.f ? mscale : 1.f;
  for (int i = 0; i < 3; i++) {
    s_set[i] *= ekf->mscale;
  }

  // Jacobian of the new corrections to the old ones (first order, small rotation correction),
  // block diagonal: offsets and current T = R_set^T diag(s_set / s_old) R_old, scales
  // diag(s_old / s_set), the identity for the others
  float T[3][3], D[3][3];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      T[i][j] = 0.f;
      for (int k = 0; k < 3; k++) {
        T[i][j] += RMAT_ELMT(cal_set->body_to_sensor, k, i) * s_set[k] / s_old[k]
                   * RMAT_ELMT(ekf->body_to_sensor, k, j);
      }
      D[i][j] = (i == j) ? s_old[i] / s_set[i] : 0.f;
    }
  }
  cov_block_transform(ekf, MCG_DN, T);
  cov_block_transform(ekf, MCG_DK, T);
  cov_block_transform(ekf, MCG_SIG, D);
  symmetrize(ekf);

  // states relative to the calibration now set
  struct FloatVect3 dn, dk, bdn, bdk, mrho;
  struct FloatRMat Dt;
  struct FloatVect3 s_setv = { s_set[0], s_set[1], s_set[2] };
  VECT3_DIFF(dn, cal_est->neutral, cal_set->neutral);
  VECT3_EW_MUL(dn, dn, s_setv);
  VECT3_DIFF(dk, cal_est->current_scale, cal_set->current_scale);
  VECT3_EW_MUL(dk, dk, s_setv);
  VECT3_SMUL(dk, dk, p->current_ref);
  for (int i = 0; i < 3; i++) {
    x[MCG_SIG + i] = s_est[i] / s_set[i] - 1.f;
  }
  ekf->body_to_sensor = cal_set->body_to_sensor;
  // offsets to the body frame
  float_rmat_transp_vmult(&bdn, &ekf->body_to_sensor, &dn);
  float_rmat_transp_vmult(&bdk, &ekf->body_to_sensor, &dk);
  x[MCG_DN] = bdn.x;
  x[MCG_DN + 1] = bdn.y;
  x[MCG_DN + 2] = bdn.z;
  x[MCG_DK] = bdk.x;
  x[MCG_DK + 1] = bdk.y;
  x[MCG_DK + 2] = bdk.z;
  // exp([rho]x)^T = R_set^T R_est
  float_rmat_comp_inv(&Dt, &cal_est->body_to_sensor, &cal_set->body_to_sensor);
  rotvec_of_rmat(&mrho, &Dt);
  x[MCG_RHO] = -mrho.x;
  x[MCG_RHO + 1] = -mrho.y;
  x[MCG_RHO + 2] = -mrho.z;
}

/**
 * Express the filter in a new body frame (the body to IMU rotation of the IMU module changed):
 * the body frame vectors (field, gyro bias, offset and current corrections, rotation correction)
 * and their covariance are rotated, the model is unchanged
 * @param old_to_new rotation from the old to the new body frame
 */
void mag_calib_gyro_ekf_rotate_body(struct MagCalibGyroEkf *ekf, const struct FloatRMat *old_to_new)
{
  float M[3][3];
  mat_of_rmat(M, old_to_new);
  const int blocks[5] = { MCG_H, MCG_BG, MCG_DN, MCG_DK, MCG_RHO };
  for (int b = 0; b < 5; b++) {
    struct FloatVect3 v, w;
    VECT3_ASSIGN(v, ekf->x[blocks[b]], ekf->x[blocks[b] + 1], ekf->x[blocks[b] + 2]);
    float_rmat_vmult(&w, old_to_new, &v);
    ekf->x[blocks[b]] = w.x;
    ekf->x[blocks[b] + 1] = w.y;
    ekf->x[blocks[b] + 2] = w.z;
    cov_block_transform(ekf, blocks[b], M);
  }
  symmetrize(ekf);
  // new body to sensor = old body to sensor * new to old body
  struct FloatRMat new_to_old, b2s;
  float_rmat_inv(&new_to_old, old_to_new);
  float_rmat_comp(&b2s, &new_to_old, &ekf->body_to_sensor);
  ekf->body_to_sensor = b2s;
}

/** Standard deviation of a state */
float mag_calib_gyro_ekf_std(const struct MagCalibGyroEkf *ekf, int idx)
{
  return sqrtf(ekf->P[idx][idx]);
}
