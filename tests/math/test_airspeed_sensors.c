/*
 * Copyright (C) 2026 Freek van Tienen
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
 * Host test of the MS45xx and SDP3x airspeed drivers (the real .c files, with stubs).
 * MS45XX_CFG: 0 = 1 psi differential type A (default), 1 = 1 psi differential type B,
 *             2 = 4 inH2O gauge type B (Disco board)
 */

#include <math.h>
#include "tap.h"
#include "std.h"

/* Stubs, the real headers are skipped by their guards */
#define MCU_PERIPH_I2C_H
#define ABI_H
#define SYS_TIME_H
#define MCU_PERIPH_UART_H
#define DOWNLINK_H
enum I2CTransactionStatus { I2CTransPending, I2CTransRunning, I2CTransSuccess, I2CTransFailed, I2CTransDone };
struct i2c_transaction { volatile uint8_t buf[32]; volatile enum I2CTransactionStatus status; };
struct i2c_periph { int dummy; };
static struct i2c_periph i2c1, i2c2;
static int i2c_tx_count;
static bool i2c_tx_ok = true;
static bool i2c_receive(struct i2c_periph *p, struct i2c_transaction *t, uint8_t a, uint16_t l)
{
  (void)p; (void)a; (void)l; t->status = I2CTransPending; return true;
}
static bool i2c_transmit(struct i2c_periph *p, struct i2c_transaction *t, uint8_t a, uint8_t l)
{
  (void)p; (void)a; (void)l; i2c_tx_count++;
  t->status = i2c_tx_ok ? I2CTransPending : I2CTransFailed;
  return i2c_tx_ok;
}
static uint32_t get_sys_time_usec(void) { return 0; }
static float last_dp;
#define AbiSendMsgBARO_DIFF_RAW(id, ts, p) do { last_dp = (p); } while (0)
#define AbiSendMsgTEMPERATURE_RAW(id, ts, t, ty) do {} while (0)
#define MS45XX_SENDER_ID 1
#define SDP3X_SENDER_ID 2
#define TEMPERATURE_TYPE_DIFF 0
#define MS45XX_I2C_DEV i2c1
#define SDP3X_I2C_DEV i2c2

#if MS45XX_CFG == 1
#define MS45XX_OUTPUT_TYPE 1
#elif MS45XX_CFG == 2
#define MS45XX_PRESSURE_RANGE 4
#define MS45XX_PRESSURE_TYPE 1
#define MS45XX_OUTPUT_TYPE 1
#define MS45XX_PRESSURE_OUTPUT_TYPE_InH2O 1
#endif

#include "modules/sensors/airspeed_ms45xx_i2c.c"
#include "modules/sensors/airspeed_sdp3x.c"

static float ms_read(uint16_t counts)
{
  const uint16_t t = 1023;
  ms45xx_trans.buf[0] = (counts >> 8) & 0x3F;
  ms45xx_trans.buf[1] = counts & 0xFF;
  ms45xx_trans.buf[2] = (t >> 3) & 0xFF;
  ms45xx_trans.buf[3] = (t << 5) & 0xE0;
  ms45xx_trans.status = I2CTransSuccess;
  ms45xx_i2c_event();
  return last_dp;
}

/* TE MS4525DO transfer function: P = (counts - k1*16383) * (Pmax - Pmin) / (k2*16383) + Pmin */
static void test_ms45xx(void)
{
#if MS45XX_CFG == 0
  const double k1 = 0.1, k2 = 0.8, pmin = -6894.757, pmax = 6894.757;
#elif MS45XX_CFG == 1
  const double k1 = 0.05, k2 = 0.9, pmin = -6894.757, pmax = 6894.757;
#else
  const double k1 = 0.05, k2 = 0.9, pmin = 0., pmax = 4 * 249.08891;
#endif
  ms45xx_i2c_init();
  const uint16_t c_min = lround(k1 * 16383), c_max = lround((1. - k1) * 16383);
  const double tol = 0.002 * (pmax - pmin);
  float p_min = ms_read(c_min);
  ok(fabs(p_min - pmin) < tol, "MS45XX_CFG %d: %f Pa at Pmin counts %d, expected %f", MS45XX_CFG, p_min, c_min, pmin);
  float p_max = ms_read(c_max);
  ok(fabs(p_max - pmax) < tol, "MS45XX_CFG %d: %f Pa at Pmax counts %d, expected %f", MS45XX_CFG, p_max, c_max, pmax);
}

/* SDP3x: a failed start command is sent again, reads start once it is accepted */
static void test_sdp3x(void)
{
  sdp3x_init();
  i2c_tx_count = 0;
  sdp3x_periodic();
  sdp3x_trans.status = I2CTransFailed;  // start command not acknowledged (sensor still booting)
  sdp3x_event();
  sdp3x_periodic();
  ok(i2c_tx_count == 2 && !sdp3x.initialized, "SDP3x start command sent again after a NACK (%d sent)", i2c_tx_count);

  sdp3x_trans.status = I2CTransFailed;
  sdp3x_event();
  i2c_tx_ok = false;  // I2C queue full, the transaction fails at once
  sdp3x_periodic();
  i2c_tx_ok = true;
  sdp3x_event();
  ok(!sdp3x.initialized, "SDP3x not started when the start command is not queued");

  sdp3x_periodic();
  sdp3x_trans.status = I2CTransSuccess;
  sdp3x_event();
  ok(sdp3x.initialized, "SDP3x reads once the start command is accepted");
}

int main(void)
{
  note("running airspeed sensor tests");
  plan(5);
  test_ms45xx();
  test_sdp3x();
  done_testing();
}
