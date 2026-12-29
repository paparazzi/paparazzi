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
static uint16_t i2c_tx_cmd;  // last 2-byte command sent
static bool i2c_tx_ok = true;
static bool i2c_receive(struct i2c_periph *p, struct i2c_transaction *t, uint8_t a, uint16_t l)
{
  (void)p; (void)a; (void)l; t->status = I2CTransPending; return true;
}
static bool i2c_transmit(struct i2c_periph *p, struct i2c_transaction *t, uint8_t a, uint8_t l)
{
  (void)p; (void)a; (void)l; i2c_tx_count++;
  i2c_tx_cmd = (uint16_t)((t->buf[0] << 8) | t->buf[1]);
  t->status = i2c_tx_ok ? I2CTransPending : I2CTransFailed;
  return i2c_tx_ok;
}
static uint32_t sys_time_us;
static uint32_t get_sys_time_usec(void) { return sys_time_us; }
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
/* one sdp3x periodic step; returns the command sent or 0 */
static uint16_t sdp_step(void)
{
  int n = i2c_tx_count;
  sdp3x_periodic();
  return (i2c_tx_count != n) ? i2c_tx_cmd : 0;
}

static void sdp_result(enum I2CTransactionStatus st)
{
  sdp3x_trans.status = st;
  sdp3x_event();
}

static void test_sdp3x(void)
{
  sdp3x_init();
  i2c_tx_count = 0;
  sys_time_us = 1000;
  uint16_t c1 = sdp_step();
  sdp_result(I2CTransSuccess);           // stop accepted (sensor was still measuring)
  sys_time_us += 400;
  uint16_t c2 = sdp_step();               // before the 500 us wait
  sys_time_us += 100;
  uint16_t c3 = sdp_step();
  ok(c1 == 0x3FF9 && c2 == 0 && c3 == 0x3615, "SDP3x stop, 500 us wait, start (0x%04X 0x%04X 0x%04X)", c1, c2, c3);

  sdp_result(I2CTransFailed);            // start not acknowledged
  uint16_t c4 = sdp_step();
  sdp_result(I2CTransFailed);            // stop not acknowledged (sensor idle or booting)
  sys_time_us += 500;
  uint16_t c5 = sdp_step();
  ok(c4 == 0x3FF9 && c5 == 0x3615 && !sdp3x.initialized,
     "SDP3x stop and start again after a start NACK, start after a stop NACK (0x%04X 0x%04X)", c4, c5);

  sdp_result(I2CTransFailed);
  i2c_tx_ok = false;                      // I2C queue full, the transaction fails at once
  sdp3x_periodic();
  i2c_tx_ok = true;
  sdp3x_event();
  ok(!sdp3x.initialized, "SDP3x not started when a command is not queued");

  for (int i = 0; i < 4 && !sdp3x.initialized; i++) {
    sys_time_us += 500;
    if (sdp_step() != 0) {
      sdp_result(I2CTransSuccess);
    }
  }
  ok(sdp3x.initialized && i2c_tx_cmd == 0x3615, "SDP3x reads once the start command is accepted");
}

int main(void)
{
  note("running airspeed sensor tests");
  plan(6);
  test_ms45xx();
  test_sdp3x();
  done_testing();
}
