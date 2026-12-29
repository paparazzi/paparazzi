/*
 * Copyright (C) 2019 Gautier Hattenberger <gautier.hattenberger@enac.fr>
 *
 * This file is part of paparazzi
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

/** @file modules/sensors/airspeed_sdp3x.c
 *  Airspeed driver for the SDP3X pressure sensor via I2C.
 */

#include "std.h"
#include "mcu_periph/i2c.h"
#include "modules/sensors/airspeed_sdp3x.h"
#include "modules/core/abi.h"
#include "mcu_periph/sys_time.h"

/** Commands and scales
 */
#define SDP3X_SCALE_TEMPERATURE   200.0f
#define SDP3X_RESET_ADDR          0x00
#define SDP3X_RESET_CMD           0x06

#define SDP3X_CONT_MEAS_AVG_MODE  0x3615
#define SDP3X_CONT_NONE_MODE      0x361E
#define SDP3X_CONT_STOP           0x3FF9

/** Wait after the stop command before the next command (datasheet: 500 us)
 */
#ifndef SDP3X_STOP_WAIT_US
#define SDP3X_STOP_WAIT_US 500
#endif

#define SDP3X_SCALE_PRESSURE_SDP31  60
#define SDP3X_SCALE_PRESSURE_SDP32  240
#define SDP3X_SCALE_PRESSURE_SDP33  20

/** Sensor I2C slave address (existing defaults 0x42, 0x44 and 0x46)
 */
#ifndef SDP3X_I2C_ADDR
#define SDP3X_I2C_ADDR 0x42
#endif

/** Default operation mode
 */
#ifndef SDP3X_MODE
#define SDP3X_MODE SDP3X_CONT_MEAS_AVG_MODE
#endif

/** Default scale for SDP31
 */
#ifndef SDP3X_PRESSURE_SCALE
#define SDP3X_PRESSURE_SCALE SDP3X_SCALE_PRESSURE_SDP31
#endif

PRINT_CONFIG_VAR(SDP3X_PRESSURE_SCALE)

struct AirspeedSdp3x sdp3x;
/** Start sequence: stop a running continuous measurement (warm reboot: the sensor only
 * accepts the stop command then), wait, start, then read */
enum Sdp3xInitState {
  SDP3X_INIT_STOP,          ///< send the stop command
  SDP3X_INIT_STOP_PENDING,  ///< stop command sent, waiting for its result
  SDP3X_INIT_START,         ///< send the start command after the stop wait
  SDP3X_INIT_START_PENDING, ///< start command sent, waiting for its result
  SDP3X_INIT_DONE           ///< measuring
};
static enum Sdp3xInitState sdp3x_init_state;
static uint32_t sdp3x_stop_time; ///< time of the stop command result (us)
static struct i2c_transaction sdp3x_trans;

static bool sdp3x_crc(const uint8_t data[], unsigned size, uint8_t checksum)
{
  uint8_t crc_value = 0xff;

  // calculate 8-bit checksum with polynomial 0x31 (x^8 + x^5 + x^4 + 1)
  for (unsigned i = 0; i < size; i++) {
    crc_value ^= (data[i]);

    for (int bit = 8; bit > 0; --bit) {
      if (crc_value & 0x80) {
        crc_value = (crc_value << 1) ^ 0x31;

      } else {
        crc_value = (crc_value << 1);
      }
    }
  }

  // verify checksum
  return (crc_value == checksum);
}

void sdp3x_init(void)
{
  sdp3x.pressure = 0.f;
  sdp3x.temperature = 0.f;
  sdp3x.pressure_scale = SDP3X_PRESSURE_SCALE;
  sdp3x.initialized = false;
  sdp3x_init_state = SDP3X_INIT_STOP;

  sdp3x_trans.status = I2CTransDone;
}

void sdp3x_periodic(void)
{
  if (sdp3x_trans.status != I2CTransDone) {
    return; // not ready
  }

  if (sdp3x.initialized) {
    // Initiate next read
    i2c_receive(&SDP3X_I2C_DEV, &sdp3x_trans, SDP3X_I2C_ADDR, 6);
  }
  else if (sdp3x_init_state == SDP3X_INIT_STOP) {
    // Stop a continuous measurement that may still run
    sdp3x_trans.buf[0] = SDP3X_CONT_STOP >> 8;
    sdp3x_trans.buf[1] = SDP3X_CONT_STOP & 0xFF;
    if (i2c_transmit(&SDP3X_I2C_DEV, &sdp3x_trans, SDP3X_I2C_ADDR, 2)) {
      sdp3x_init_state = SDP3X_INIT_STOP_PENDING;
    }
  }
  else if (sdp3x_init_state == SDP3X_INIT_START &&
           get_sys_time_usec() - sdp3x_stop_time >= SDP3X_STOP_WAIT_US) {
    // Init sensor in continuous mode
    sdp3x_trans.buf[0] = SDP3X_MODE >> 8;
    sdp3x_trans.buf[1] = SDP3X_MODE & 0xFF;
    if (i2c_transmit(&SDP3X_I2C_DEV, &sdp3x_trans, SDP3X_I2C_ADDR, 2)) {
      sdp3x_init_state = SDP3X_INIT_START_PENDING;
    }
  }
}

void sdp3x_event(void)
{
  /* Check if transaction is succesfull */
  if (sdp3x_trans.status == I2CTransSuccess) {

    if (sdp3x_init_state == SDP3X_INIT_STOP_PENDING) {
      // Stopped, start after the wait
      sdp3x_stop_time = get_sys_time_usec();
      sdp3x_init_state = SDP3X_INIT_START;
    } else if (sdp3x_init_state == SDP3X_INIT_START_PENDING) {
      // Sensor accepted the start command, read from the next periodic on
      sdp3x_init_state = SDP3X_INIT_DONE;
      sdp3x.initialized = true;
    } else if (sdp3x.initialized) {
      uint8_t buf[6];
      for (uint8_t i = 0; i < 6; i++) {
        buf[i] = sdp3x_trans.buf[i];
      }

      // Check the CRC
      if (!sdp3x_crc(&buf[0], 2, buf[2]) || !sdp3x_crc(&buf[3], 2, buf[5])) {
        // error
        sdp3x_trans.status = I2CTransDone;
        return;
      }

      int16_t p_raw = ((int16_t)(buf[0]) << 8) | (int16_t)(buf[1]);

      float p_out = (float)p_raw / sdp3x.pressure_scale;

      sdp3x.pressure = p_out;

      int16_t t_raw = ((int16_t)(buf[3]) << 8) | (int16_t)(buf[4]);
      sdp3x.temperature = (float)t_raw / SDP3X_SCALE_TEMPERATURE;

      // Send (differential) pressure via ABI, air_data filters and zeroes it and computes the airspeed
      uint32_t now_ts = get_sys_time_usec();
      AbiSendMsgBARO_DIFF_RAW(SDP3X_SENDER_ID, now_ts, sdp3x.pressure);
      // Send temperature as float in deg Celcius via ABI
      AbiSendMsgTEMPERATURE_RAW(SDP3X_SENDER_ID, now_ts, sdp3x.temperature, TEMPERATURE_TYPE_DIFF);
    }

    // Set to done
    sdp3x_trans.status = I2CTransDone;
  } else if (sdp3x_trans.status == I2CTransFailed) {
    if (sdp3x_init_state == SDP3X_INIT_STOP_PENDING) {
      // Not acknowledged (e.g. sensor still booting): try to start anyway after the wait
      sdp3x_stop_time = get_sys_time_usec();
      sdp3x_init_state = SDP3X_INIT_START;
    } else if (sdp3x_init_state == SDP3X_INIT_START_PENDING) {
      // Start not acknowledged: stop and start again
      sdp3x_init_state = SDP3X_INIT_STOP;
    }
    // A failed read is just retried
    sdp3x_trans.status = I2CTransDone;
  }
}
