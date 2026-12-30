/*
 * Copyright (C) Ewoud Smeur <ewoud_smeur@msn.com>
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
 * along with paparazzi; see the file COPYING.  If not, see
 * <http://www.gnu.org/licenses/>.
 */

/** @file stabilization_attitude_quat_indi.c
 * @brief MAVLab Delft University of Technology
 * This control algorithm is Incremental Nonlinear Dynamic Inversion (INDI)
 *
 * This is an implementation of the publication in the
 * journal of Control Guidance and Dynamics: Adaptive Incremental Nonlinear
 * Dynamic Inversion for Attitude Control of Micro Aerial Vehicles
 * http://arc.aiaa.org/doi/pdf/10.2514/1.G001490
 */

#include "firmwares/rotorcraft/stabilization/stabilization_indi.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_rc_setpoint.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_quat_transformations.h"

#include "math/pprz_algebra_float.h"
#include "state.h"
#include "generated/airframe.h"
#include "modules/radio_control/radio_control.h"
#include "modules/actuators/actuators.h"
#include "modules/core/abi.h"
#include "filters/low_pass_filter.h"
#include "math/wls/wls_alloc.h"
#include <stdio.h>

// Factor that the estimated G matrix is allowed to deviate from initial one
#define INDI_ALLOWED_G_FACTOR 2.0

#ifdef STABILIZATION_INDI_FILT_CUTOFF_P
#define STABILIZATION_INDI_FILTER_ROLL_RATE TRUE
#else
#define STABILIZATION_INDI_FILT_CUTOFF_P 20.0
#endif

#ifdef STABILIZATION_INDI_FILT_CUTOFF_Q
#define STABILIZATION_INDI_FILTER_PITCH_RATE TRUE
#else
#define STABILIZATION_INDI_FILT_CUTOFF_Q 20.0
#endif

#ifdef STABILIZATION_INDI_FILT_CUTOFF_R
#define STABILIZATION_INDI_FILTER_YAW_RATE TRUE
#else
#define STABILIZATION_INDI_FILT_CUTOFF_R 20.0
#endif

// Default is WLS
#ifndef STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
#define STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE FALSE
#endif

#ifndef STABILIZATION_INDI_FILTER_RATES_SECOND_ORDER
#define STABILIZATION_INDI_FILTER_RATES_SECOND_ORDER FALSE
#endif

// Airspeed [m/s] at which the forward flight throttle limit is used instead of
// the hover throttle limit.
#ifndef STABILIZATION_INDI_THROTTLE_LIMIT_AIRSPEED_FWD
#define STABILIZATION_INDI_THROTTLE_LIMIT_AIRSPEED_FWD 8.0
#endif

#ifndef STABILIZATION_INDI_USE_ADAPTIVE
#define STABILIZATION_INDI_USE_ADAPTIVE false
#endif

/*
 * The control effectiveness (G1, G2, and the values of the effectiveness scheduling
 * modules) is given per normalized command, i.e. per MAX_PPRZ of command (see
 * stabilization_indi.h). It used to be given per 1000 PPRZ units, so old values
 * would be 9.6 times too small: the airframe has to confirm the new unit.
 */
#if !defined(STABILIZATION_INDI_EFF_U_NORMALIZED) || !STABILIZATION_INDI_EFF_U_NORMALIZED
#error "STABILIZATION_INDI: the control effectiveness (G1*, G2 and scheduling values such as G1_*_FWD and FWD_G1*) is now given per normalized command (per MAX_PPRZ) instead of per 1000 PPRZ units. Multiply these values by 9.6, remove ADAPTIVE_MU and add <define name=\"EFF_U_NORMALIZED\" value=\"TRUE\"/> to the STABILIZATION_ATTITUDE_INDI section. sw/tools/control_effectiveness/indi_eff_u_normalized.py converts an airframe file."
#endif

#ifdef STABILIZATION_INDI_ADAPTIVE_MU
#error "STABILIZATION_INDI_ADAPTIVE_MU has been removed (it duplicated the effectiveness scaling): remove it from the airframe file"
#endif

#ifndef STABILIZATION_INDI_ACT_IS_SERVO
#define STABILIZATION_INDI_ACT_IS_SERVO {0}
#endif

#ifndef STABILIZATION_INDI_ACT_IS_THRUSTER_X
#define STABILIZATION_INDI_ACT_IS_THRUSTER_X {0}
#endif

#ifndef STABILIZATION_INDI_ACT_IS_THRUSTER_Y
#define STABILIZATION_INDI_ACT_IS_THRUSTER_Y {0}
#endif

/**
 * Limit the maximum specific moment that can be compensated (units rad/s^2)
*/
#ifndef STABILIZATION_INDI_YAW_DISTURBANCE_LIMIT
#define STABILIZATION_INDI_YAW_DISTURBANCE_LIMIT 99999.f
#endif

/**
 * Maximum yaw rate setpoint of the attitude controller (units rad/s), 0 for no limit
 */
/** Vertical thrust setpoint (pprz units) below which the vehicle is treated as on the ground:
 * no disturbance estimation, so the increments are not integrated, as when not in flight.
 * A thrust increment is first converted to an absolute setpoint. Set to 0 to disable.
 */
#ifndef STABILIZATION_INDI_GROUND_THRUST
#define STABILIZATION_INDI_GROUND_THRUST 500
#endif

/** Row of the vertical thrust in the effectiveness matrix */
#if INDI_OUTPUTS == 6
#define INDI_THRUST_Z_ROW 5
#else
#define INDI_THRUST_Z_ROW 3
#endif

#ifndef STABILIZATION_INDI_MAX_R
#define STABILIZATION_INDI_MAX_R 0.f
#endif

#if INDI_OUTPUTS == 5
#ifndef STABILIZATION_INDI_G1_THRUST_X
#error "You must define STABILIZATION_INDI_G1_THRUST_X for your number of INDI_OUTPUTS"
#endif
#endif

#ifdef SetCommandsFromRC
#warning SetCommandsFromRC not used: STAB_INDI writes actuators directly
#endif

#ifdef SetAutoCommandsFromRC
#warning SetAutoCommandsFromRC not used: STAB_INDI writes actuators directly
#endif

#if !STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE // e.g. use WLS

// Weighting of different control objectives in the cost function
#ifndef STABILIZATION_INDI_WLS_PRIORITIES
#if INDI_OUTPUTS == 5
#define STABILIZATION_INDI_WLS_PRIORITIES {1000, 1000, 1, 100, 100} // roll, pitch, yaw, thrust_z, thrust_x
#else
#define STABILIZATION_INDI_WLS_PRIORITIES {1000, 1000, 1, 100} // default: roll, pitch, yaw, thrust_z
#endif
#endif

// Weighting of different actuators in the cost function
#ifndef STABILIZATION_INDI_WLS_WU
#define STABILIZATION_INDI_WLS_WU {[0 ... INDI_NUM_ACT - 1] = 1.0}
#endif

// Use the normalized WLS cost function (see math/wls/wls_alloc.h):
// WLS_WU is then the cost per fraction of the actuator range (MAX_PPRZ), and the
// weight on the control objective is set in every step so that the weakest axis
// gets the tracking strength WLS_GAMMA_N
#ifndef STABILIZATION_INDI_WLS_NORMALIZE
#define STABILIZATION_INDI_WLS_NORMALIZE FALSE
#endif

// Normalized WLS: tracking strength of the weakest axis (100: an unsaturated axis
// produces at least 99.99 % of its command)
#ifndef STABILIZATION_INDI_WLS_GAMMA_N
#define STABILIZATION_INDI_WLS_GAMMA_N 100.f
#endif

// Preferred (neutral, least energy) actuator value
// Assume 0 is neutral
#ifndef STABILIZATION_INDI_ACT_PREF
#define STABILIZATION_INDI_ACT_PREF {0.0}
#endif

#if INDI_NUM_ACT > WLS_N_U_MAX
#error Matrix-WLS_N_U_MAX too small or not defined: define WLS_N_U_MAX >= INDI_NUM_ACT in airframe file
#endif
#if INDI_OUTPUTS > WLS_N_V_MAX
#error Matrix-WLS_N_V_MAX too small or not defined: define WLS_N_V_MAX >= INDI_OUTPUTS in airframe file
#endif

struct WLS_t wls_stab_p = {
  .nu        = INDI_NUM_ACT,
  .nv        = INDI_OUTPUTS,
  .gamma_sq  = 10000.0,
  .v         = {0.0},
  .Wv        = STABILIZATION_INDI_WLS_PRIORITIES,
  .Wu        = STABILIZATION_INDI_WLS_WU,
  .u_pref    = {0.0},
  .u_min     = {0.0},
  .u_max     = {0.0},
  .PC        = 0.0,
  .SC        = 0.0,
  .iter      = 0,
  .normalize = STABILIZATION_INDI_WLS_NORMALIZE,
  .u_scale   = {[0 ... INDI_NUM_ACT - 1] = MAX_PPRZ},
  .gamma_n   = STABILIZATION_INDI_WLS_GAMMA_N
};

float act_pref[INDI_NUM_ACT] = STABILIZATION_INDI_ACT_PREF;

#endif // !STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE (e.g. use WLS)

float indi_v[INDI_OUTPUTS];
float *Bwls[INDI_OUTPUTS];


static void lms_estimation(void);
static void calc_g1_element(float dx_error, int8_t i, int8_t j, float mu_extra);
static void calc_g2_element(float dx_error, int8_t j, float mu_extra);
#if STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
static void calc_g1g2_pseudo_inv(void);
#endif
static void bound_g_mat(void);

int32_t stabilization_att_indi_cmd[COMMANDS_NB];
struct Indi_gains indi_gains = {
  .att = {
    STABILIZATION_INDI_REF_ERR_P,
    STABILIZATION_INDI_REF_ERR_Q,
    STABILIZATION_INDI_REF_ERR_R
  },
  .rate = {
    STABILIZATION_INDI_REF_RATE_P,
    STABILIZATION_INDI_REF_RATE_Q,
    STABILIZATION_INDI_REF_RATE_R
  },
};

bool indi_use_adaptive = STABILIZATION_INDI_USE_ADAPTIVE;

#ifdef STABILIZATION_INDI_ACT_RATE_LIMIT
float act_rate_limit[INDI_NUM_ACT] = STABILIZATION_INDI_ACT_RATE_LIMIT;
#endif

// Vector of boolean telling if an actuator is a servo
bool act_is_servo[INDI_NUM_ACT] = STABILIZATION_INDI_ACT_IS_SERVO;

// [3 x INDI_NUM_ACT] matrix representing the contribution (True/False) of an
// actuator to the total 3D thrust vector
#ifdef STABILIZATION_INDI_ACT_THRUST_MAT
static bool act_thrust_mat[3][INDI_NUM_ACT] = STABILIZATION_INDI_ACT_THRUST_MAT;
#else // backward compatibility
static bool act_thrust_mat[3][INDI_NUM_ACT] = {
  STABILIZATION_INDI_ACT_IS_THRUSTER_X,
  STABILIZATION_INDI_ACT_IS_THRUSTER_Y,
#ifdef STABILIZATION_INDI_ACT_IS_THRUSTER_Z
  STABILIZATION_INDI_ACT_IS_THRUSTER_Z
#else
  {0}
#endif
};
#endif

#ifdef STABILIZATION_INDI_COMMANDS
static uint8_t act_to_commands[INDI_NUM_ACT] = STABILIZATION_INDI_COMMANDS;
#endif

#ifdef STABILIZATION_INDI_ACT_DYN
#warning STABILIZATION_INDI_ACT_DYN is deprecated, use STABILIZATION_INDI_ACT_FREQ instead.
#warning You now have to define the continuous time corner frequency in rad/s of the actuators.
#warning "Use -ln(1 - old_number) * PERIODIC_FREQUENCY to compute it from the old values."
float act_dyn_discrete[INDI_NUM_ACT] = STABILIZATION_INDI_ACT_DYN;
#else
float act_first_order_cutoff[INDI_NUM_ACT] = STABILIZATION_INDI_ACT_FREQ;
float act_dyn_discrete[INDI_NUM_ACT]; // will be computed from freq at init
#endif

float stablization_indi_yaw_dist_limit = STABILIZATION_INDI_YAW_DISTURBANCE_LIMIT;
float stabilization_indi_max_r = STABILIZATION_INDI_MAX_R;

// variables needed for control
float actuator_state_filt_vect[INDI_NUM_ACT];
struct FloatRates angular_accel_ref = {0., 0., 0.};
struct FloatRates angular_rate_ref = {0., 0., 0.};
float angular_acceleration[3] = {0., 0., 0.};
float actuator_state[INDI_NUM_ACT];
float indi_u[INDI_NUM_ACT];
struct FloatVect3 stab_thrust_filt = { 0.f, 0.f, 0.f };

float q_filt = 0.0;
float r_filt = 0.0;

// Cutoff frequencies of the rate feedback filters (Hz), for the setting handlers
struct FloatRates stabilization_indi_filt_cutoff = {
  STABILIZATION_INDI_FILT_CUTOFF_P,
  STABILIZATION_INDI_FILT_CUTOFF_Q,
  STABILIZATION_INDI_FILT_CUTOFF_R
};

// variables needed for estimation
float g1g2_trans_mult[INDI_OUTPUTS][INDI_OUTPUTS];
float g1g2inv[INDI_OUTPUTS][INDI_OUTPUTS];
float actuator_state_filt_vectd[INDI_NUM_ACT];
float actuator_state_filt_vectdd[INDI_NUM_ACT];
float estimation_rate_d[INDI_NUM_ACT];
float estimation_rate_dd[INDI_NUM_ACT];
float du_estimation[INDI_NUM_ACT];
float ddu_estimation[INDI_NUM_ACT];

#if INDI_OUTPUTS < 4 || INDI_OUTPUTS > 6
#error "stabilization_indi supports INDI_OUTPUTS 4, 5 or 6"
#endif

// Row of the Z thrust in the effectiveness matrix
// (4 outputs: p q r Tz, 5 outputs: p q r Tz Tx, 6 outputs: p q r Tx Ty Tz)
#if INDI_OUTPUTS == 6
#define INDI_THRUST_Z_ROW 5
#else
#define INDI_THRUST_Z_ROW 3
#endif

// The learning rate per axis (roll, pitch, yaw, thrust), for the effectiveness
// per normalized command. Same adaptation speed as before the change of unit:
// former rates {1e-5, 1e-5, 3e-6, 2e-6} times (MAX_PPRZ / 1000)^2 = 92.16
// Only the Z thrust row is adapted (from the z jerk), the X and Y thrust rows are not.
float mu1[INDI_OUTPUTS] = {0.0009216, 0.0009216, 0.00027648,
#if INDI_OUTPUTS == 4
                           0.00018432
#elif INDI_OUTPUTS == 5
                           0.00018432, 0.
#elif INDI_OUTPUTS == 6
                           0., 0., 0.00018432
#endif
                          };
// The learning rate for the propeller inertia (200 times mu1 of roll)
float mu2 = 0.18432;

// other variables
float act_obs[INDI_NUM_ACT];

// Number of actuators used to provide thrust
int32_t num_thrusters;

static struct Int32Eulers stab_att_sp_euler;
static struct Int32Quat   stab_att_sp_quat;

// Register actuator feedback if we rely on RPM information
#if STABILIZATION_INDI_RPM_FEEDBACK
#ifndef STABILIZATION_INDI_ACT_FEEDBACK_ID
#define STABILIZATION_INDI_ACT_FEEDBACK_ID ABI_BROADCAST
#endif
PRINT_CONFIG_VAR(STABILIZATION_INDI_ACT_FEEDBACK_ID)

abi_event act_feedback_ev;
static void act_feedback_cb(uint8_t sender_id, struct act_feedback_t *feedback, uint8_t num_act);
PRINT_CONFIG_MSG("STABILIZATION_INDI_RPM_FEEDBACK")
#endif

float g1g2_pseudo_inv[INDI_NUM_ACT][INDI_OUTPUTS];
float g2[INDI_NUM_ACT] = STABILIZATION_INDI_G2; // per normalized command, like G1
#ifdef STABILIZATION_INDI_G1
float g1[INDI_OUTPUTS][INDI_NUM_ACT] = STABILIZATION_INDI_G1;
#else // old defines TODO remove
#if INDI_OUTPUTS == 5
float g1[INDI_OUTPUTS][INDI_NUM_ACT] = {STABILIZATION_INDI_G1_ROLL,
                                        STABILIZATION_INDI_G1_PITCH, STABILIZATION_INDI_G1_YAW,
                                        STABILIZATION_INDI_G1_THRUST, STABILIZATION_INDI_G1_THRUST_X
                                       };

#else
float g1[INDI_OUTPUTS][INDI_NUM_ACT] = {STABILIZATION_INDI_G1_ROLL,
                                        STABILIZATION_INDI_G1_PITCH, STABILIZATION_INDI_G1_YAW, STABILIZATION_INDI_G1_THRUST
                                       };
#endif
#endif

float g1g2[INDI_OUTPUTS][INDI_NUM_ACT];
float g1_est[INDI_OUTPUTS][INDI_NUM_ACT];
float g2_est[INDI_NUM_ACT];
float g1_init[INDI_OUTPUTS][INDI_NUM_ACT];
float g2_init[INDI_NUM_ACT];

// Can be used to directly control each actuator from the control algorithm
int16_t actuators_pprz[INDI_NUM_ACT+1];

Butterworth2LowPass actuator_lowpass_filters[INDI_NUM_ACT];
Butterworth2LowPass estimation_input_lowpass_filters[INDI_NUM_ACT];
Butterworth2LowPass measurement_lowpass_filters[3];
Butterworth2LowPass estimation_output_lowpass_filters[3];
Butterworth2LowPass acceleration_lowpass_filter;
#if STABILIZATION_INDI_FILTER_RATES_SECOND_ORDER
Butterworth2LowPass rates_filt_so[3];
#else
static struct FirstOrderLowPass rates_filt_fo[3];
#endif
struct FloatVect3 body_accel_f;

static void init_filters(void);
static struct FloatRates filter_rates(struct FloatRates *rates);
static void sum_g1_g2(void);

#if PERIODIC_TELEMETRY
#include "modules/datalink/telemetry.h"
#if !STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
static void send_wls_v_stab(struct transport_tx *trans, struct link_device *dev)
{
  send_wls_v("stab", &wls_stab_p, trans, dev);
}
static void send_wls_u_stab(struct transport_tx *trans, struct link_device *dev)
{
  send_wls_u("stab", &wls_stab_p, trans, dev);
}
#endif
static void send_eff_mat_g_indi(struct transport_tx *trans, struct link_device *dev)
{ 
  pprz_msg_send_EFF_MAT_STAB(trans, dev, AC_ID,
                      INDI_NUM_ACT, g1g2[0],
                      INDI_NUM_ACT, g1g2[1],
                      INDI_NUM_ACT, g1g2[2],
                      INDI_NUM_ACT, g2_est);


#if INDI_OUTPUTS <= 5
  float zero = 0;
#endif
#if INDI_OUTPUTS > 3
  pprz_msg_send_EFF_MAT_STAB_THRUST(trans, dev, AC_ID,
#if INDI_OUTPUTS == 4
                      1, &zero,
                      1, &zero,
                      INDI_NUM_ACT, g1g2[3]
#elif INDI_OUTPUTS == 5
                      INDI_NUM_ACT, g1g2[4],
                      1, &zero,
                      INDI_NUM_ACT, g1g2[3]
#elif INDI_OUTPUTS == 6
                      INDI_NUM_ACT, g1g2[3],
                      INDI_NUM_ACT, g1g2[4],
                      INDI_NUM_ACT, g1g2[5]
#endif
  );
#endif
}

static void send_ahrs_ref_quat(struct transport_tx *trans, struct link_device *dev)
{
  struct Int32Quat *quat = stateGetNedToBodyQuat_i();
  pprz_msg_send_AHRS_REF_QUAT(trans, dev, AC_ID,
                              &stab_att_sp_quat.qi,
                              &stab_att_sp_quat.qx,
                              &stab_att_sp_quat.qy,
                              &stab_att_sp_quat.qz,
                              &(quat->qi),
                              &(quat->qx),
                              &(quat->qy),
                              &(quat->qz));
}

static void send_att_full_indi(struct transport_tx *trans, struct link_device *dev)
{
  float zero = 0.0;
  struct FloatRates *body_rates = stateGetBodyRates_f();
  struct FloatEulers att, att_sp;
#if GUIDANCE_INDI_HYBRID
  att = *stateGetNedToBodyEulersZxy_f();
  struct FloatQuat stab_att_sp_quat_f;
  QUAT_FLOAT_OF_BFP(stab_att_sp_quat_f, stab_att_sp_quat);
  float_eulers_of_quat_zxy(&att_sp, &stab_att_sp_quat_f);
#else
  att = *stateGetNedToBodyEulers_f();
  EULERS_FLOAT_OF_BFP(att_sp, stab_att_sp_euler);
#endif
  float temp_att[3] = {att.phi, att.theta, att.psi};
  float temp_att_ref[3] = {att_sp.phi, att_sp.theta, att_sp.psi};
  float temp_rate[3] = {body_rates->p, body_rates->q, body_rates->r};
  float temp_rate_ref[3] = {angular_rate_ref.p, angular_rate_ref.q, angular_rate_ref.r};
  float temp_ang_acc_ref[3] = {angular_accel_ref.p, angular_accel_ref.q, angular_accel_ref.r};
  pprz_msg_send_STAB_ATTITUDE(trans, dev, AC_ID,
                                      1, &zero,                    // att des
                                      3, temp_att,                 // att
                                      3, temp_att_ref,             // att ref
                                      3, temp_rate,                // rate
                                      3, temp_rate_ref,            // rate ref
                                      3, angular_acceleration,     // ang.acc = rate.diff
                                      3, temp_ang_acc_ref,         // ang.acc.ref
                                      1, &zero,                    // jerk ref
                                      1, &zero);                   // u
}
#endif

/**
 * Function that initializes important values upon engaging INDI
 */
void stabilization_indi_init(void)
{
  // Initialize filters
  init_filters();

  int8_t i;
// If the deprecated STABILIZATION_INDI_ACT_DYN is used, convert it to the new FREQUENCY format
#ifdef STABILIZATION_INDI_ACT_FREQ
  // Initialize the array of pointers to the rows of g1g2
  for (i = 0; i < INDI_NUM_ACT; i++) {
    act_dyn_discrete[i] = 1-exp(-act_first_order_cutoff[i]/PERIODIC_FREQUENCY);
  }
#endif

#if STABILIZATION_INDI_RPM_FEEDBACK
  AbiBindMsgACT_FEEDBACK(STABILIZATION_INDI_ACT_FEEDBACK_ID, &act_feedback_ev, act_feedback_cb);
#endif

  float_vect_zero(actuator_state_filt_vectd, INDI_NUM_ACT);
  float_vect_zero(actuator_state_filt_vectdd, INDI_NUM_ACT);
  float_vect_zero(estimation_rate_d, INDI_NUM_ACT);
  float_vect_zero(estimation_rate_dd, INDI_NUM_ACT);
  float_vect_zero(actuator_state_filt_vect, INDI_NUM_ACT);

  //Calculate G1G2
  sum_g1_g2();

  // Do not compute if not needed
#if STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
  //Calculate G1G2_PSEUDO_INVERSE
  calc_g1g2_pseudo_inv();
#endif

  // Initialize the array of pointers to the rows of g1g2
  for (i = 0; i < INDI_OUTPUTS; i++) {
    Bwls[i] = g1g2[i];
  }

  // Initialize the estimator matrices
  float_vect_copy(g1_est[0], g1[0], INDI_OUTPUTS * INDI_NUM_ACT);
  float_vect_copy(g2_est, g2, INDI_NUM_ACT);
  // Remember the initial matrices
  float_vect_copy(g1_init[0], g1[0], INDI_OUTPUTS * INDI_NUM_ACT);
  float_vect_copy(g2_init, g2, INDI_NUM_ACT);

  num_thrusters = 0; // sum of Z thrusters
  for (i = 0; i < INDI_NUM_ACT; i++) {
#ifndef STABILIZATION_INDI_ACT_IS_THRUSTER_Z
    // Assume non-servos and non thrust-x/y motors, not already set to true, are delivering (Z) thrust
    act_thrust_mat[2][i] = act_thrust_mat[2][i] || (!act_thrust_mat[0][i] && !act_thrust_mat[1][i] && !act_is_servo[i]);
#endif
    if (act_thrust_mat[2][i]) {
      num_thrusters++;
    }
  }

#if PERIODIC_TELEMETRY
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_EFF_MAT_STAB, send_eff_mat_g_indi);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_AHRS_REF_QUAT, send_ahrs_ref_quat);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_STAB_ATTITUDE, send_att_full_indi);
  #if !STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_WLS_V, send_wls_v_stab);
  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_WLS_U, send_wls_u_stab);
  #endif
#endif
}

/**
 * Function that resets important values upon engaging INDI.
 *
 * Don't reset inputs and filters, because it is unlikely to switch stabilization in flight,
 * and there are multiple modes that use (the same) stabilization. Resetting the controller
 * is not so nice when you are flying.
 * FIXME: Ideally we should detect when coming from something that is not INDI
 */
void stabilization_indi_enter(void)
{
  float_vect_zero(du_estimation, INDI_NUM_ACT);
  float_vect_zero(ddu_estimation, INDI_NUM_ACT);
}

/**
 * (Re)initialize the rate feedback filter of one axis
 * @param axis 0 = p, 1 = q, 2 = r
 * @param cutoff cutoff frequency (Hz)
 * @param rate current body rate of this axis, to start the filter without a jump
 */
static void init_rate_filter(uint8_t axis, float cutoff, float rate)
{
  float tau = 1.0 / (2.0 * M_PI * cutoff);
  float sample_time = 1.0 / PERIODIC_FREQUENCY;
#if STABILIZATION_INDI_FILTER_RATES_SECOND_ORDER
  init_butterworth_2_low_pass(&rates_filt_so[axis], tau, sample_time, rate);
#else
  init_first_order_low_pass(&rates_filt_fo[axis], tau, sample_time, rate);
#endif
}

// Setting handlers, change the cutoff of one axis only
void stabilization_indi_update_filt_cutoff_p(float cutoff)
{
  stabilization_indi_filt_cutoff.p = cutoff;
  init_rate_filter(0, cutoff, stateGetBodyRates_f()->p);
}

void stabilization_indi_update_filt_cutoff_q(float cutoff)
{
  stabilization_indi_filt_cutoff.q = cutoff;
  init_rate_filter(1, cutoff, stateGetBodyRates_f()->q);
}

void stabilization_indi_update_filt_cutoff_r(float cutoff)
{
  stabilization_indi_filt_cutoff.r = cutoff;
  init_rate_filter(2, cutoff, stateGetBodyRates_f()->r);
}

/**
 * Function that resets the filters to zeros
 */
static void init_filters(void)
{
  // tau = 1/(2*pi*Fc)
  float tau = 1.0 / (2.0 * M_PI * STABILIZATION_INDI_FILT_CUTOFF);
  float tau_est = 1.0 / (2.0 * M_PI * STABILIZATION_INDI_ESTIMATION_FILT_CUTOFF);
  float sample_time = 1.0 / PERIODIC_FREQUENCY;
  // Filtering of the gyroscope
  int8_t i;
  for (i = 0; i < 3; i++) {
    init_butterworth_2_low_pass(&measurement_lowpass_filters[i], tau, sample_time, 0.0);
    init_butterworth_2_low_pass(&estimation_output_lowpass_filters[i], tau_est, sample_time, 0.0);
  }

  // Filtering of the actuators
  for (i = 0; i < INDI_NUM_ACT; i++) {
    init_butterworth_2_low_pass(&actuator_lowpass_filters[i], tau, sample_time, 0.0);
    init_butterworth_2_low_pass(&estimation_input_lowpass_filters[i], tau_est, sample_time, 0.0);
  }

  // Filtering of the accel body z
  init_butterworth_2_low_pass(&acceleration_lowpass_filter, tau_est, sample_time, 0.0);

  // Rate filters for feedback
  init_rate_filter(0, stabilization_indi_filt_cutoff.p, stateGetBodyRates_f()->p);
  init_rate_filter(1, stabilization_indi_filt_cutoff.q, stateGetBodyRates_f()->q);
  init_rate_filter(2, stabilization_indi_filt_cutoff.r, stateGetBodyRates_f()->r);
}

static struct FloatRates filter_rates(struct FloatRates *rates)
{
  struct FloatRates rates_filt;
#if STABILIZATION_INDI_FILTER_ROLL_RATE
#if STABILIZATION_INDI_FILTER_RATES_SECOND_ORDER
  rates_filt.p = update_butterworth_2_low_pass(&rates_filt_so[0], rates->p);
#else
  rates_filt.p = update_first_order_low_pass(&rates_filt_fo[0], rates->p);
#endif
#else
  rates_filt.p = rates->p;
#endif
#if STABILIZATION_INDI_FILTER_PITCH_RATE
#if STABILIZATION_INDI_FILTER_RATES_SECOND_ORDER
  rates_filt.q = update_butterworth_2_low_pass(&rates_filt_so[1], rates->q);
#else
  rates_filt.q = update_first_order_low_pass(&rates_filt_fo[1], rates->q);
#endif
#else
  rates_filt.q = rates->q;
#endif
#if STABILIZATION_INDI_FILTER_YAW_RATE
#if STABILIZATION_INDI_FILTER_RATES_SECOND_ORDER
  rates_filt.r = update_butterworth_2_low_pass(&rates_filt_so[2], rates->r);
#else
  rates_filt.r = update_first_order_low_pass(&rates_filt_fo[2], rates->r);
#endif
#else
  rates_filt.r = rates->r;
#endif
  return rates_filt;
}

/**
 * @param in_flight boolean that states if the UAV is in flight or not
 * @param sp rate setpoint
 * @param thrust thrust setpoint
 * @param cmd output command array
 *
 * Function that calculates the INDI commands
 */
/** Vertical thrust setpoint of the last run, for in-flight detection */
static int32_t indi_thrust_sp_z = 0;
static bool indi_thrust_sp_valid = false; ///< absolute setpoint, or an increment converted to one
static int32_t indi_thrust_cmd_z = 0;     ///< thrust command written by the last run

/** Thrust setpoint from the guidance instead of the mean of the actuators,
 * which the rate loop can raise on the ground (in-flight end would never come).
 * An increment is converted with the thrust effectiveness. Falls back to the thrust command
 * when that is not possible, or when something else has written the command since the last run.
 */
int32_t stabilization_get_thrust_sp(void)
{
  if (indi_thrust_sp_valid && stabilization.cmd[COMMAND_THRUST] == indi_thrust_cmd_z) {
    return indi_thrust_sp_z;
  }
  return stabilization.cmd[COMMAND_THRUST];
}

void stabilization_indi_rate_run(bool in_flight, struct StabilizationSetpoint *sp, struct ThrustSetpoint *thrust, int32_t *cmd)
{
  // Store the absolute vertical thrust setpoint, if the guidance gives one.
  // An increment is converted below, so the previous run's value is used here.
  if (thrust->type == THRUST_SP) {
    indi_thrust_sp_z = th_sp_to_thrust_i(thrust, 0, THRUST_AXIS_Z);
    indi_thrust_sp_valid = true;
  }
  // Integrate the increments only in flight and with a thrust setpoint above the ground threshold
  bool integrate = in_flight &&
                   !(indi_thrust_sp_valid && indi_thrust_sp_z < STABILIZATION_INDI_GROUND_THRUST);

  // Propagate actuator filters
  stabilization_indi_get_actuator_state();
  float actuator_state_filt_vect_prev[INDI_NUM_ACT];
  for (int i = 0; i < INDI_NUM_ACT; i++) {
    update_butterworth_2_low_pass(&actuator_lowpass_filters[i], actuator_state[i]);
    update_butterworth_2_low_pass(&estimation_input_lowpass_filters[i], actuator_state[i]);
    actuator_state_filt_vect[i] = actuator_lowpass_filters[i].o[0];
    actuator_state_filt_vect_prev[i] = actuator_lowpass_filters[i].o[1];

    // calculate derivatives for estimation
    float actuator_state_filt_vectd_prev = actuator_state_filt_vectd[i];
    actuator_state_filt_vectd[i] = (estimation_input_lowpass_filters[i].o[0] - estimation_input_lowpass_filters[i].o[1]) *
                                   PERIODIC_FREQUENCY;
    actuator_state_filt_vectdd[i] = (actuator_state_filt_vectd[i] - actuator_state_filt_vectd_prev) * PERIODIC_FREQUENCY;
  }

  // Use the last actuator state for this computation
  float g2_times_u_act_filt = float_vect_dot_product(g2, actuator_state_filt_vect_prev, INDI_NUM_ACT) / MAX_PPRZ;

  // Predict angular acceleration u*B
  float angular_acc_prediction_filt[INDI_OUTPUTS];
  float_mat_vect_mul(angular_acc_prediction_filt, Bwls, actuator_state_filt_vect, INDI_OUTPUTS, INDI_NUM_ACT);
  angular_acc_prediction_filt[2] -= g2_times_u_act_filt;

  /* Propagate the filter on the gyroscopes */
  struct FloatRates *body_rates = stateGetBodyRates_f();
  float rate_vect[3] = {body_rates->p, body_rates->q, body_rates->r};

  // Get the acceleration in body axes
  struct Int32Vect3 *body_accel_i;
  body_accel_i = stateGetAccelBody_i();
  ACCELS_FLOAT_OF_BFP(body_accel_f, *body_accel_i);

  int8_t i;
  for (i = 0; i < 3; i++) {
    update_butterworth_2_low_pass(&measurement_lowpass_filters[i], rate_vect[i]);
    update_butterworth_2_low_pass(&estimation_output_lowpass_filters[i], rate_vect[i]);

    // Calculate the angular acceleration via finite difference
    angular_acceleration[i] = (measurement_lowpass_filters[i].o[0]
                               - measurement_lowpass_filters[i].o[1]) * PERIODIC_FREQUENCY;

    // Calculate derivatives for estimation
    float estimation_rate_d_prev = estimation_rate_d[i];
    estimation_rate_d[i] = (estimation_output_lowpass_filters[i].o[0] - estimation_output_lowpass_filters[i].o[1]) *
                           PERIODIC_FREQUENCY;
    estimation_rate_dd[i] = (estimation_rate_d[i] - estimation_rate_d_prev) * PERIODIC_FREQUENCY;
  }

  // subtract u*B from angular acceleration
  float angular_acc_disturbance_estimate[INDI_OUTPUTS];
  float_vect_diff(angular_acc_disturbance_estimate, angular_acceleration, angular_acc_prediction_filt, 3);

  if (integrate) {
    // Limit the estimated disturbance in yaw for drones that are stable in sideslip
    BoundAbs(angular_acc_disturbance_estimate[2], stablization_indi_yaw_dist_limit);
  } else {
    // Not in flight, so don't estimate disturbance
    float_vect_zero(angular_acc_disturbance_estimate, INDI_OUTPUTS);
  }

  // The rates used for feedback are by default the measured rates.
  // If there is a lot of noise on the gyroscope, it might be good to use the filtered value for feedback.
  // Note that due to the delay, the controller may need relaxed gains.
  struct FloatRates rates_filt = filter_rates(body_rates);

  // calculate the virtual control (reference acceleration) based on a controller
  struct FloatRates rates_sp = stab_sp_to_rates_f(sp);
  angular_accel_ref = stabilization_indi_rate_controller(rates_filt, rates_sp);

  // Compute estimated thrust
  FLOAT_VECT3_ZERO(stab_thrust_filt);
  for (i = 0; i < INDI_NUM_ACT; i++) {
#if INDI_OUTPUTS == 4
    stab_thrust_filt.z += Bwls[3][i] * actuator_lowpass_filters[i].o[0] * (int32_t) act_thrust_mat[2][i];
#endif
#if INDI_OUTPUTS == 5 // FIXME change order of Z and X, or better detect that automatically ?
    stab_thrust_filt.x += Bwls[4][i] * actuator_lowpass_filters[i].o[0] * (int32_t) act_thrust_mat[0][i];
    stab_thrust_filt.z += Bwls[3][i] * actuator_lowpass_filters[i].o[0] * (int32_t) act_thrust_mat[2][i];
#endif
#if INDI_OUTPUTS == 6
    stab_thrust_filt.x += Bwls[3][i] * actuator_lowpass_filters[i].o[0] * (int32_t) act_thrust_mat[0][i];
    stab_thrust_filt.y += Bwls[4][i] * actuator_lowpass_filters[i].o[0] * (int32_t) act_thrust_mat[1][i];
    stab_thrust_filt.z += Bwls[5][i] * actuator_lowpass_filters[i].o[0] * (int32_t) act_thrust_mat[2][i];
#endif
  }

  // compute virtual thrust
  struct FloatVect3 v_thrust = { 0.f, 0.f, 0.f };
  if (thrust->type == THRUST_INCR_SP) {
    v_thrust.x = th_sp_to_incr_f(thrust, 0, THRUST_AXIS_X);
    v_thrust.y = th_sp_to_incr_f(thrust, 0, THRUST_AXIS_Y);
    v_thrust.z = th_sp_to_incr_f(thrust, 0, THRUST_AXIS_Z);
    // Add the current estimated thrust to the increment
    VECT3_ADD(v_thrust, stab_thrust_filt);
    // Absolute vertical thrust setpoint from the summed vertical thrust effectiveness
    float thrust_eff_z = 0.f;
    for (i = 0; i < INDI_NUM_ACT; i++) {
      thrust_eff_z += Bwls[INDI_THRUST_Z_ROW][i] * (int32_t) act_thrust_mat[2][i];
    }
    indi_thrust_sp_valid = (fabsf(thrust_eff_z) > 1e-6f);
    if (indi_thrust_sp_valid) {
      indi_thrust_sp_z = (int32_t) Clip(v_thrust.z / thrust_eff_z, 0.f, (float) MAX_PPRZ);
    }
  }
  else {
    // build incremental thrust
    struct FloatVect3 th_cmd;
    th_cmd.x = (float)th_sp_to_thrust_i(thrust, 0, THRUST_AXIS_X);
    th_cmd.y = (float)th_sp_to_thrust_i(thrust, 0, THRUST_AXIS_Y);
    th_cmd.z = (float)th_sp_to_thrust_i(thrust, 0, THRUST_AXIS_Z);
#if (INDI_OUTPUTS == 5) && (defined RADIO_CONTROL_THRUST_X) && (defined COMMAND_THRUST_X)
    // TODO set X thrust from RC in the thrust input setpoint
    cmd[COMMAND_THRUST_X] = radio_control.values[RADIO_CONTROL_THRUST_X];
    th_cmd.x = (float)cmd[COMMAND_THRUST_X];
#endif
    // compute v_thrust based on the efficiency matrix
    // this will work if internal forces are not equilibrated
    // which is usually the case for Z thrust
    for (i = 0; i < INDI_NUM_ACT; i++) {
#if INDI_OUTPUTS == 4
      v_thrust.z += th_cmd.z * Bwls[3][i] * (int32_t) act_thrust_mat[2][i];
#endif
#if INDI_OUTPUTS == 5 // FIXME change order of Z and X, or better detect that automatically ?
      v_thrust.x += th_cmd.x * Bwls[4][i] * (int32_t) act_thrust_mat[0][i];
      v_thrust.z += th_cmd.z * Bwls[3][i] * (int32_t) act_thrust_mat[2][i];
#endif
#if INDI_OUTPUTS == 6
      v_thrust.x += th_cmd.x * Bwls[3][i] * (int32_t) act_thrust_mat[0][i];
      v_thrust.y += th_cmd.y * Bwls[4][i] * (int32_t) act_thrust_mat[1][i];
      v_thrust.z += th_cmd.z * Bwls[5][i] * (int32_t) act_thrust_mat[2][i];
#endif
    }
    // overwritte v_thrust if needed
    // this can be the case for multirotor with fixed tilted motors
#ifdef STABILIZATION_INDI_V_THRUST_X
    v_thrust.x = th_cmd.x * STABILIZATION_INDI_V_THRUST_X / MAX_PPRZ;
#endif
#ifdef STABILIZATION_INDI_V_THRUST_Y
    v_thrust.y = th_cmd.y * STABILIZATION_INDI_V_THRUST_Y / MAX_PPRZ;
#endif
#ifdef STABILIZATION_INDI_V_THRUST_Z
    v_thrust.z = th_cmd.z * STABILIZATION_INDI_V_THRUST_Z / MAX_PPRZ;
#endif
  }

  // This term compensates for the spinup torque in the yaw axis
  float g2_times_u = float_vect_dot_product(g2, indi_u, INDI_NUM_ACT) / MAX_PPRZ;

  if (integrate) {
    // Limit the estimated disturbance in yaw for drones that are stable in sideslip
    BoundAbs(angular_acc_disturbance_estimate[2], stablization_indi_yaw_dist_limit);
  } else {
    // Not in flight, so don't estimate disturbance
    float_vect_zero(angular_acc_disturbance_estimate, INDI_OUTPUTS);
  }

  // The control objective in array format
  indi_v[0] = (angular_accel_ref.p - angular_acc_disturbance_estimate[0]);
  indi_v[1] = (angular_accel_ref.q - angular_acc_disturbance_estimate[1]);
  indi_v[2] = (angular_accel_ref.r - angular_acc_disturbance_estimate[2]) + g2_times_u;
#if INDI_OUTPUTS == 4
  indi_v[3] = v_thrust.z;
#endif
#if INDI_OUTPUTS == 5 // FIXME order of Z/X is reversed
  indi_v[3] = v_thrust.z;
  indi_v[4] = v_thrust.x;
#endif
#if INDI_OUTPUTS == 6
  indi_v[3] = v_thrust.x;
  indi_v[4] = v_thrust.y;
  indi_v[5] = v_thrust.z;
#endif

#if STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
  // Calculate the increment for each actuator
  for (i = 0; i < INDI_NUM_ACT; i++) {
    indi_u[i] = (g1g2_pseudo_inv[i][0] * indi_v[0])
                + (g1g2_pseudo_inv[i][1] * indi_v[1])
                + (g1g2_pseudo_inv[i][2] * indi_v[2])
                + (g1g2_pseudo_inv[i][3] * indi_v[3]);
  }
#else
  stabilization_indi_set_wls_settings();

  // WLS Control Allocator
  for (i = 0; i < INDI_OUTPUTS; i++) {
    wls_stab_p.v[i] = indi_v[i];
  }
  wls_alloc(&wls_stab_p, Bwls, 0, 0, 10);
  for (i = 0; i < INDI_NUM_ACT; i++) {
    indi_u[i] = wls_stab_p.u[i];
  }
#endif

  // Use online effectiveness estimation only when flying
  if (in_flight && indi_use_adaptive) {
    lms_estimation();
  }

  // update actuators and thrust commands
  cmd[COMMAND_THRUST] = 0;
  for (i = 0; i < INDI_NUM_ACT; i++) {
    // bound actuator command
    if (act_is_servo[i]) {
      BoundAbs(indi_u[i], MAX_PPRZ);
    } else {
      if (autopilot_get_motors_on()) {
        Bound(indi_u[i], 0, MAX_PPRZ);
      } else {
        indi_u[i] = -MAX_PPRZ;
      }
    }
  }

  /*Commit the actuator command*/
  stabilization_indi_commit_actuator_cmd(cmd);
  indi_thrust_cmd_z = cmd[COMMAND_THRUST];
}

/**
 * @param in_flight enable integrator only in flight
 * @param att_sp attitude stabilization setpoint
 * @param thrust thrust setpoint
 * @param[out] output command vector
 *
 * Function that should be called to run the INDI controller
 */
void stabilization_indi_attitude_run(bool in_flight, struct StabilizationSetpoint *att_sp, struct ThrustSetpoint *thrust, int32_t *cmd)
{
  stab_att_sp_euler = stab_sp_to_eulers_i(att_sp);  // stab_att_sp_euler.psi still used in ref..
  stab_att_sp_quat = stab_sp_to_quat_i(att_sp);     // quat attitude setpoint

  struct FloatQuat quat_att = *stateGetNedToBodyQuat_f();
  struct FloatQuat quat_sp = stab_sp_to_quat_f(att_sp);
  struct FloatRates rates_ff = stab_sp_to_rates_f(att_sp);

  // calculate the virtual control (reference acceleration) based on a controller
  angular_rate_ref = stabilization_indi_attitude_controller(quat_att, quat_sp, rates_ff);
  if (stabilization_indi_max_r > 0.f) {
    BoundAbs(angular_rate_ref.r, stabilization_indi_max_r);
  }

  /* compute the INDI command */
  struct StabilizationSetpoint sp = stab_sp_from_rates_f(&angular_rate_ref);
  stabilization_indi_rate_run(in_flight, &sp, thrust, cmd);
}

/** Default PD angular rate controller.
 *
 * Takes the current attitude filtered state and setpoint and compute the desired rates.
 * Can be redefined elsewhere to use an other control scheme.
 */
struct FloatRates WEAK stabilization_indi_attitude_controller(struct FloatQuat att, struct FloatQuat att_sp, struct FloatRates rates_ff)
{
  /* attitude error */
  struct FloatQuat att_err;
  float_quat_inv_comp_norm_shortest(&att_err, &att, &att_sp);

  struct FloatVect3 att_fb;
#if TILT_TWIST_CTRL
  struct FloatQuat tilt;
  struct FloatQuat twist;
  float_quat_tilt_twist(&tilt, &twist, &att_err);
  att_fb.x = tilt.qx;
  att_fb.y = tilt.qy;
  att_fb.z = twist.qz;
#else
  att_fb.x = att_err.qx;
  att_fb.y = att_err.qy;
  att_fb.z = att_err.qz;
#endif

  struct FloatRates rates_ref;
  rates_ref.p = indi_gains.att.p * att_fb.x / indi_gains.rate.p;
  rates_ref.q = indi_gains.att.q * att_fb.y / indi_gains.rate.q;
  rates_ref.r = indi_gains.att.r * att_fb.z / indi_gains.rate.r;
  // add feed-forward term
  RATES_ADD(rates_ref, rates_ff);
  return rates_ref;
}

/** Default PD angular acceleration controller.
 *
 * Takes the current rates filtered state and setpoint and compute the desired acceleration.
 * Can be redefined elsewhere to use an other control scheme.
 */
struct FloatRates WEAK stabilization_indi_rate_controller(struct FloatRates rates, struct FloatRates sp)
{
  struct FloatRates accel_ref;
  accel_ref.p = (sp.p - rates.p) * indi_gains.rate.p;
  accel_ref.q = (sp.q - rates.q) * indi_gains.rate.q;
  accel_ref.r = (sp.r - rates.r) * indi_gains.rate.r;
  return accel_ref;
}


/**
 * Function that sets the u_min, u_max and u_pref if function not elsewhere defined
 */
#if !STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
void WEAK stabilization_indi_set_wls_settings(void)
{
  // Calculate the min and max increments
  for (uint8_t i = 0; i < INDI_NUM_ACT; i++) {
    wls_stab_p.u_min[i] = -MAX_PPRZ * act_is_servo[i];
    wls_stab_p.u_max[i] = MAX_PPRZ;
    wls_stab_p.u_pref[i] = act_pref[i];

#ifdef GUIDANCE_INDI_MIN_THROTTLE
    float airspeed = stateGetAirspeed_f();
    //limit minimum thrust ap can give
    if (!act_is_servo[i]) {
      if ((guidance_h.mode == GUIDANCE_H_MODE_HOVER) || (guidance_h.mode == GUIDANCE_H_MODE_NAV)) {
        if (airspeed < STABILIZATION_INDI_THROTTLE_LIMIT_AIRSPEED_FWD) {
          wls_stab_p.u_min[i] = GUIDANCE_INDI_MIN_THROTTLE;
        } else {
          wls_stab_p.u_min[i] = GUIDANCE_INDI_MIN_THROTTLE_FWD;
        }
      }
    }
#endif
  }
}
#endif

/**
 * Function that tries to get actuator feedback.
 *
 * If this is not available it will use a first order filter to approximate the actuator state.
 * It is also possible to model rate limits (unit: PPRZ/loop cycle)
 */
void WEAK stabilization_indi_get_actuator_state(void)
{
#if STABILIZATION_INDI_RPM_FEEDBACK
  float_vect_copy(actuator_state, act_obs, INDI_NUM_ACT);
#else
  //actuator dynamics
  int8_t i;
  float UNUSED prev_actuator_state;
  for (i = 0; i < INDI_NUM_ACT; i++) {
    prev_actuator_state = actuator_state[i];

    actuator_state[i] = actuator_state[i]
                        + act_dyn_discrete[i] * (indi_u[i] - actuator_state[i]);

#ifdef STABILIZATION_INDI_ACT_RATE_LIMIT
    if ((actuator_state[i] - prev_actuator_state) > act_rate_limit[i]) {
      actuator_state[i] = prev_actuator_state + act_rate_limit[i];
    } else if ((actuator_state[i] - prev_actuator_state) < -act_rate_limit[i]) {
      actuator_state[i] = prev_actuator_state - act_rate_limit[i];
    }
#endif
  }

#endif
}

#ifdef STABILIZATION_INDI_COMMANDS
/** Redefine if actuators to commands mapping is defined
 *
 * copy stabilization commands to general commands
 * if corresponding actuator axis is producing thrust, stop motor is needed
 */
void set_rotorcraft_commands(pprz_t *cmd_out, int32_t *cmd_in, bool in_flight __attribute__((unused)), bool motors_on)
{
  for (int i = 0; i < INDI_NUM_ACT; i++) {
    bool is_motor = (act_thrust_mat[0][i] || act_thrust_mat[1][i] || act_thrust_mat[2][i]) && !act_is_servo[i];
    if (is_motor && !motors_on) {
      cmd_out[act_to_commands[i]] = MIN_PPRZ;
    } else {
      cmd_out[act_to_commands[i]] = cmd_in[act_to_commands[i]];
    }
  }
  // for GCS display
  if (!motors_on) {
    cmd_in[COMMAND_THRUST] = 0;
  }
  cmd_out[COMMAND_THRUST] = cmd_in[COMMAND_THRUST];
}
#endif

/**
 * @param ddx_error error in output change
 * @param i row of the matrix element
 * @param j column of the matrix element
 * @param mu learning rate
 *
 * Function that calculates an element of the G1 matrix.
 * The elements are stored in a different matrix,
 * because the old matrix is necessary to caclulate more elements.
 */
void calc_g1_element(float ddx_error, int8_t i, int8_t j, float mu)
{
  g1_est[i][j] = g1_est[i][j] - du_estimation[j] * mu * ddx_error;
}

/**
 * @param ddx_error error in output change
 * @param j column of the matrix element
 * @param mu learning rate
 *
 * Function that calculates an element of the G2 matrix.
 * The elements are stored in a different matrix,
 * because the old matrix is necessary to caclulate more elements.
 */
void calc_g2_element(float ddx_error, int8_t j, float mu)
{
  g2_est[j] = g2_est[j] - ddu_estimation[j] * mu * ddx_error;
}

/**
 * Function that estimates the control effectiveness of each actuator online.
 * It is assumed that disturbances do not play a large role.
 * All elements of the G1 and G2 matrices are be estimated.
 */
void lms_estimation(void)
{

  // Get the acceleration in body axes
  struct Int32Vect3 *body_accel_i;
  body_accel_i = stateGetAccelBody_i();
  ACCELS_FLOAT_OF_BFP(body_accel_f, *body_accel_i);

  // Filter the acceleration in z axis
  update_butterworth_2_low_pass(&acceleration_lowpass_filter, body_accel_f.z);

  // Calculate the derivative of the acceleration via finite difference
  float indi_accel_d = (acceleration_lowpass_filter.o[0]
                        - acceleration_lowpass_filter.o[1]) * PERIODIC_FREQUENCY;

  // actuator rates as normalized commands, the unit of the effectiveness
  float_vect_smul(du_estimation, actuator_state_filt_vectd, 1.f / MAX_PPRZ, INDI_NUM_ACT);
  float_vect_smul(ddu_estimation, actuator_state_filt_vectdd, 1.f / ((float)MAX_PPRZ * PERIODIC_FREQUENCY), INDI_NUM_ACT);

  // Only the rows with a measured output are adapted (see mu1)
  float ddx_estimation[INDI_OUTPUTS] = {estimation_rate_dd[0], estimation_rate_dd[1], estimation_rate_dd[2]};
  ddx_estimation[INDI_THRUST_Z_ROW] = indi_accel_d;

  //Estimation of G
  // TODO: only estimate when du_norm2 is large enough (enough input)
  /*float du_norm2 = du_estimation[0]*du_estimation[0] + du_estimation[1]*du_estimation[1] +du_estimation[2]*du_estimation[2] + du_estimation[3]*du_estimation[3];*/
  int8_t i;
  for (i = 0; i < INDI_OUTPUTS; i++) {
    // Calculate the error between prediction and measurement
    float ddx_error = - ddx_estimation[i];
    int8_t j;
    for (j = 0; j < INDI_NUM_ACT; j++) {
      ddx_error += g1_est[i][j] * du_estimation[j];
      if (i == 2) {
        // Changing the momentum of the rotors gives a counter torque
        ddx_error += g2_est[j] * ddu_estimation[j];
      }
    }

    // when doing the yaw axis, also use G2
    if (i == 2) {
      for (j = 0; j < INDI_NUM_ACT; j++) {
        calc_g2_element(ddx_error, j, mu2);
      }
    } else if (i == INDI_THRUST_Z_ROW) {
      // If the acceleration change is very large (rough landing), don't adapt
      if (fabs(indi_accel_d) > 60.0) {
        ddx_error = 0.0;
      }
    }

    // Calculate the row of the G1 matrix corresponding to this axis
    for (j = 0; j < INDI_NUM_ACT; j++) {
      calc_g1_element(ddx_error, i, j, mu1[i]);
    }
  }

  bound_g_mat();

  // Save the calculated matrix to G1 and G2
  // until thrust is included, first part of the array
  float_vect_copy(g1[0], g1_est[0], INDI_OUTPUTS * INDI_NUM_ACT);
  float_vect_copy(g2, g2_est, INDI_NUM_ACT);

  // Calculate sum of G1 and G2 for Bwls
  sum_g1_g2();

#if STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
  // Calculate the inverse of (G1+G2)
  calc_g1g2_pseudo_inv();
#endif
}

/**
 * Function that sums g1 and g2 to obtain the g1g2 matrix
 * It also converts the effectiveness per normalized command to per PPRZ unit
 */
void sum_g1_g2(void)
{
  int8_t i;
  int8_t j;
  for (i = 0; i < INDI_OUTPUTS; i++) {
    for (j = 0; j < INDI_NUM_ACT; j++) {
      if (i != 2) {
        g1g2[i][j] = g1[i][j] / MAX_PPRZ;
      } else {
        g1g2[i][j] = (g1[i][j] + g2[j]) / MAX_PPRZ;
      }
    }
  }
}

#if STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
/**
 * Function that calculates the pseudo-inverse of (G1+G2).
 * Make sure to sum of G1 and G2 before running this!
 */
void calc_g1g2_pseudo_inv(void)
{
  //G1G2*transpose(G1G2)
  //calculate matrix multiplication of its transpose INDI_OUTPUTSxnum_act x num_actxINDI_OUTPUTS
  float element = 0;
  int8_t row;
  int8_t col;
  int8_t i;
  for (row = 0; row < INDI_OUTPUTS; row++) {
    for (col = 0; col < INDI_OUTPUTS; col++) {
      element = 0;
      for (i = 0; i < INDI_NUM_ACT; i++) {
        element = element + g1g2[row][i] * g1g2[col][i];
      }
      g1g2_trans_mult[row][col] = element;
    }
  }

  //there are numerical errors if the scaling is not right.
  float_vect_scale(g1g2_trans_mult[0], 1000.0, INDI_OUTPUTS * INDI_OUTPUTS);

  //inverse of 4x4 matrix
  float_mat_inv_4d(g1g2inv, g1g2_trans_mult);

  //scale back
  float_vect_scale(g1g2inv[0], 1000.0, INDI_OUTPUTS * INDI_OUTPUTS);

  //G1G2'*G1G2inv
  //calculate matrix multiplication INDI_NUM_ACTxINDI_OUTPUTS x INDI_OUTPUTSxINDI_OUTPUTS
  for (row = 0; row < INDI_NUM_ACT; row++) {
    for (col = 0; col < INDI_OUTPUTS; col++) {
      element = 0;
      for (i = 0; i < INDI_OUTPUTS; i++) {
        element = element + g1g2[i][row] * g1g2inv[col][i];
      }
      g1g2_pseudo_inv[row][col] = element;
    }
  }
}
#endif

#if STABILIZATION_INDI_RPM_FEEDBACK
static void act_feedback_cb(uint8_t sender_id UNUSED, struct act_feedback_t *feedback, uint8_t num_act)
{
  int8_t i;
  for (i = 0; i < num_act; i++) {
    // Sanity check that index is valid
    if (feedback[i].idx < INDI_NUM_ACT && feedback[i].set.rpm) {
      int8_t idx = feedback[i].idx;
      act_obs[idx] = (feedback[i].rpm - get_servo_min(idx));
      act_obs[idx] *= (MAX_PPRZ / (float)(get_servo_max(idx) - get_servo_min(idx)));
      Bound(act_obs[idx], 0, MAX_PPRZ);
    }
  }
}
#endif

static void bound_g_mat(void)
{
  int8_t i;
  int8_t j;
  for (j = 0; j < INDI_NUM_ACT; j++) {
    float max_limit;
    float min_limit;

    // Limit the values of the estimated G1 matrix
    for (i = 0; i < INDI_OUTPUTS; i++) {
      if (g1_init[i][j] > 0.0) {
        max_limit = g1_init[i][j] * INDI_ALLOWED_G_FACTOR;
        min_limit = g1_init[i][j] / INDI_ALLOWED_G_FACTOR;
      } else {
        max_limit = g1_init[i][j] / INDI_ALLOWED_G_FACTOR;
        min_limit = g1_init[i][j] * INDI_ALLOWED_G_FACTOR;
      }

      if (g1_est[i][j] > max_limit) {
        g1_est[i][j] = max_limit;
      }
      if (g1_est[i][j] < min_limit) {
        g1_est[i][j] = min_limit;
      }
    }

    // Do the same for the G2 matrix
    if (g2_init[j] > 0.0) {
      max_limit = g2_init[j] * INDI_ALLOWED_G_FACTOR;
      min_limit = g2_init[j] / INDI_ALLOWED_G_FACTOR;
    } else {
      max_limit = g2_init[j] / INDI_ALLOWED_G_FACTOR;
      min_limit = g2_init[j] * INDI_ALLOWED_G_FACTOR;
    }

    if (g2_est[j] > max_limit) {
      g2_est[j] = max_limit;
    }
    if (g2_est[j] < min_limit) {
      g2_est[j] = min_limit;
    }
  }
}

void WEAK stabilization_indi_commit_actuator_cmd(int32_t *cmd) {
  for (uint8_t i = 0; i < INDI_NUM_ACT; i++) {
    actuators_pprz[i] = (int16_t) indi_u[i];

#ifdef STABILIZATION_INDI_COMMANDS
    // copy to actuators to specified commands
    cmd[act_to_commands[i]] = actuators_pprz[i];
#endif
  }
  
  //update thrust command such that the current is correctly estimated
  cmd[COMMAND_THRUST] = 0;
  for (uint8_t i = 0; i < INDI_NUM_ACT; i++) {
    cmd[COMMAND_THRUST] += actuator_state[i] * (int32_t) act_thrust_mat[2][i];
  }
  cmd[COMMAND_THRUST] /= num_thrusters;
}


float* stabilization_indi_get_act_state(void) {
  return actuator_state;
}

float* stabilization_indi_get_act_dyn(void) {
  return act_dyn_discrete;
}

float* stabilization_indi_get_indi_u(void) {
  return indi_u;
}

bool* stabilization_indi_get_act_is_thruster_z(void) {
  return act_thrust_mat[2];
}

int32_t stabilization_indi_get_num_thrusters(void) {
  return num_thrusters;
}


uint8_t* stabilization_indi_get_act_to_commands(void) {
#ifdef STABILIZATION_INDI_COMMANDS
  return act_to_commands;  
#else
  return NULL;
#endif
}