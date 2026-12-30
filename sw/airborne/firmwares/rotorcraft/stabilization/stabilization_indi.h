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

#ifndef STABILIZATION_INDI
#define STABILIZATION_INDI

#include "firmwares/rotorcraft/stabilization.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_common_int.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude_ref_quat_int.h"

/* The control effectiveness in the airframe file (G1, G2) is given per normalized
 * command: the angular (rad/s^2) or specific (m/s^2) acceleration for MAX_PPRZ of
 * command, so for a motor from 0 to full throttle and for a servo from neutral to
 * full deflection. Internally the commands stay in PPRZ units: g1g2 is per PPRZ unit. */

extern float g1g2[INDI_OUTPUTS][INDI_NUM_ACT];
extern float actuator_state_filt_vect[INDI_NUM_ACT];
extern struct FloatVect3 stab_thrust_filt;

/** PPRZ command to each actuator
 * Can be used to directly control actuators from the control algorithm
 * if the command_laws are set up appropriately in the airframe file
 *
 * FIXME add an extra slot for specific case (e.g. rotwing in simulation)
 */
extern int16_t actuators_pprz[INDI_NUM_ACT+1];

extern bool act_is_servo[INDI_NUM_ACT];

extern bool indi_use_adaptive;

extern float *Bwls[INDI_OUTPUTS];

extern float thrust_bx_eff;
extern float thrust_bx_act_dyn;
extern float actuator_thrust_bx_pprz;
extern float thrust_bx_state_filt;

extern float act_pref[INDI_NUM_ACT];

struct Indi_gains {
  struct FloatRates att;
  struct FloatRates rate;
};

extern float stablization_indi_yaw_dist_limit;
extern float stabilization_indi_max_r;

extern struct Indi_gains indi_gains;
extern struct FloatRates stabilization_indi_filt_cutoff; // rate filter cutoffs (Hz), for the setting handlers

extern void stabilization_indi_get_actuator_state(void);
extern void stabilization_indi_commit_actuator_cmd(int32_t *cmd);
extern void stabilization_indi_init(void);
extern void stabilization_indi_enter(void);
extern void stabilization_indi_rate_run(bool in_flight, struct StabilizationSetpoint *rate_sp, struct ThrustSetpoint *thrust, int32_t *cmd);
extern void stabilization_indi_attitude_run(bool in_flight, struct StabilizationSetpoint *att_sp, struct ThrustSetpoint *thrust, int32_t *cmd);
extern void stabilization_indi_set_wls_settings(void);
extern void stabilization_indi_update_filt_cutoff_p(float cutoff); // setting handler
extern void stabilization_indi_update_filt_cutoff_q(float cutoff); // setting handler
extern void stabilization_indi_update_filt_cutoff_r(float cutoff); // setting handler

// outer-loop indi controller, a simple PD by default
// but can be redefined elsewhere
extern struct FloatRates stabilization_indi_attitude_controller(struct FloatQuat att, struct FloatQuat att_sp, struct FloatRates rates_ff);
extern struct FloatRates stabilization_indi_rate_controller(struct FloatRates rates, struct FloatRates sp);

float* stabilization_indi_get_act_state(void);
float* stabilization_indi_get_act_dyn(void);
float* stabilization_indi_get_indi_u(void);
bool* stabilization_indi_get_act_is_thruster_z(void);
int32_t stabilization_indi_get_num_thrusters(void);
uint8_t* stabilization_indi_get_act_to_commands(void);

#if !STABILIZATION_INDI_ALLOCATION_PSEUDO_INVERSE
#include "math/wls/wls_alloc.h"
extern struct WLS_t wls_stab_p;
#endif
#endif /* STABILIZATION_INDI */

