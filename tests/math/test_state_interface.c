/*
 * Copyright (C) 2014 Felix Ruess <felix.ruess@gmail.com>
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
 * @file test_state_interface.c
 * @brief Tests for Paparazzi state interface.
 *
 * Which heavily uses the math libary.
 *
 * Using libtap to create a TAP (TestAnythingProtocol) producer:
 * https://github.com/zorgnax/libtap
 *
 */

#include "tap.h"
#include "state.h"
#include "math/pprz_geodetic_double.h"

static void test_pos_lla_i(void)
{
  struct LlaCoor_d lla_ref = {.lat=0.749999999392454875,
                              .lon=0.019999999054505127,
                              .alt=180.0};
  note("LLA reference: lat: %.10f deg, lon: %.10f deg, alt %.4f m",
       DegOfRad(lla_ref.lat), DegOfRad(lla_ref.lon), lla_ref.alt);

  struct LlaCoor_i lla_ref_i;
  LLA_BFP_OF_REAL(lla_ref_i, lla_ref);

  struct EcefCoor_d ecef_ref;
  ecef_of_lla_d(&ecef_ref, &lla_ref);
  note("ECEF reference: x: %.4f m, y: %.4f m, z: %.4f m",
       ecef_ref.x, ecef_ref.y, ecef_ref.z);

  /* calc lla_i from ecef_f */
  struct EcefCoor_f ecef_f;
  VECT3_COPY(ecef_f, ecef_ref);
  stateSetPositionEcef_f(1, &ecef_f);

  struct LlaCoor_i *lla_result;
  lla_result = stateGetPositionLla_i();

  /* compare LLA result with reference (directly convered from double) */
  int32_t lat_err = abs(lla_result->lat - lla_ref_i.lat);
  int32_t lon_err = abs(lla_result->lon - lla_ref_i.lon);
  int32_t alt_err = abs(lla_result->alt - lla_ref_i.alt);

  /* max error is 1e-6 deg in lat/lon and 10cm in alt (lla_i is in 1e7deg and mm) */
  const int32_t max_err_i = 1e-6 * 1e7; // convert to 1e7 deg
  if (lat_err < max_err_i && lon_err < max_err_i && alt_err < 100) {
    pass("stateGetPositionLla_i() from ecef_f has max error of 1e-6deg in lat/lon and 10cm in lat");
  }
  else {
    note("lat is %d, should be %d", lla_result->lat, lla_ref_i.lat);
    note("lon is %d, should be %d", lla_result->lon, lla_ref_i.lon);
    note("alt is %d, should be %d", lla_result->alt, lla_ref_i.alt);
    fail("stateGetPositionLla_i() from ecef_f exceeded error of 1e-6deg in lat/lon and 10cm in lat");
  }
}

/* overwrite the cached norms, so a norm that is not computed can not pass on an old value */
static void clear_horizontal_speed_norm(void)
{
  state.h_speed_norm_i = SPEED_BFP_OF_REAL(777.f);
  state.h_speed_norm_f = 777.f;
}

/* Set a speed and check both norms, in both orders because the second getter converts from the first */
#define CHECK_HORIZONTAL_SPEED_NORM(_set, _speed, _ref) {                                           \
    _set(0, _speed);                                                                                \
    clear_horizontal_speed_norm();                                                                  \
    float norm_i = SPEED_FLOAT_OF_BFP(stateGetHorizontalSpeedNorm_i());                             \
    float norm_f = stateGetHorizontalSpeedNorm_f();                                                 \
    ok(fabsf(norm_i - (_ref)) < 1e-3f && fabsf(norm_f - (_ref)) < 1e-3f,                            \
       #_set ", int norm first: int %.4f, float %.4f (expected %.4f m/s)", norm_i, norm_f, (_ref)); \
    _set(0, _speed);                                                                                \
    clear_horizontal_speed_norm();                                                                  \
    norm_f = stateGetHorizontalSpeedNorm_f();                                                       \
    norm_i = SPEED_FLOAT_OF_BFP(stateGetHorizontalSpeedNorm_i());                                   \
    ok(fabsf(norm_i - (_ref)) < 1e-3f && fabsf(norm_f - (_ref)) < 1e-3f,                            \
       #_set ", float norm first: int %.4f, float %.4f (expected %.4f m/s)", norm_i, norm_f, (_ref)); \
  }

static void test_horizontal_speed_norm(void)
{
  /* 3-4-5 triangles: below and above the speed where the 32 bit squares overflow (0.09 m/s) */
  const float scale[] = {0.01f, 1.f, 10.f};

  for (int i = 0; i < 3; i++) {
    const float ref = 5.f * scale[i];
    struct NedCoor_f ned_f = {3.f * scale[i], -4.f * scale[i], 2.f};
    struct NedCoor_i ned_i;
    SPEEDS_BFP_OF_REAL(ned_i, ned_f);
    struct EnuCoor_f enu_f;
    VECT3_ENU_OF_NED(enu_f, ned_f);
    struct EnuCoor_i enu_i;
    VECT3_ENU_OF_NED(enu_i, ned_i);

    CHECK_HORIZONTAL_SPEED_NORM(stateSetSpeedNed_i, &ned_i, ref);
    CHECK_HORIZONTAL_SPEED_NORM(stateSetSpeedEnu_i, &enu_i, ref);
    CHECK_HORIZONTAL_SPEED_NORM(stateSetSpeedNed_f, &ned_f, ref);
    CHECK_HORIZONTAL_SPEED_NORM(stateSetSpeedEnu_f, &enu_f, ref);
  }

  /* at lat = lon = 0: north = ecef z, east = ecef y, up = ecef x */
  struct EcefCoor_f ecef_f = {2.f, -4.f, 3.f};
  struct EcefCoor_i ecef_i;
  SPEEDS_BFP_OF_REAL(ecef_i, ecef_f);

  /* without a local origin the norm can not be computed, so it must not be marked as valid */
  stateSetSpeedEcef_i(0, &ecef_i);
  stateGetHorizontalSpeedNorm_i();
  stateGetHorizontalSpeedNorm_f();
  ok(!bit_is_set(state.speed_status, SPEED_HNORM_I) && !bit_is_set(state.speed_status, SPEED_HNORM_F),
     "horizontal speed norm from ecef is not valid without a local origin");

  struct LlaCoor_i lla0 = {0, 0, 0};
  struct LtpDef_i ltp = {0};
  ltp_def_from_lla_i(&ltp, &lla0);
  stateSetLocalOrigin_i(0, &ltp);
  CHECK_HORIZONTAL_SPEED_NORM(stateSetSpeedEcef_i, &ecef_i, 5.f);
  CHECK_HORIZONTAL_SPEED_NORM(stateSetSpeedEcef_f, &ecef_f, 5.f);
}

/* Set a speed and return the largest error of both directions, the int direction is read first if int_first */
#define HORIZONTAL_SPEED_DIR_ERROR(_err, _set, _speed, _ref, _int_first) {      \
    _set(0, _speed);                                                            \
    /* overwrite the cached directions, so an old value can not pass */         \
    state.h_speed_dir_i = ANGLE_BFP_OF_REAL(777.f);                             \
    state.h_speed_dir_f = 777.f;                                                \
    int32_t dir_i = 0;                                                          \
    if (_int_first) { dir_i = stateGetHorizontalSpeedDir_i(); }                 \
    float dir_f = stateGetHorizontalSpeedDir_f();                               \
    dir_i = stateGetHorizontalSpeedDir_i();                                     \
    _err = fmaxf(_err, horizontal_speed_dir_error(dir_i, dir_f, _ref));         \
  }

/* largest error of the int and float direction in rad, or 100 if one is outside its range */
static float horizontal_speed_dir_error(int32_t dir_i, float dir_f, float ref)
{
  /* int: 0 to 2 pi, float: -pi to pi */
  if (dir_i < 0 || dir_i >= INT32_ANGLE_2_PI || !(fabsf(dir_f) <= (float)M_PI)) {
    return 100.f;
  }
  float err_i = ANGLE_FLOAT_OF_BFP(dir_i) - ref;
  float err_f = dir_f - ref;
  FLOAT_ANGLE_NORMALIZE(err_i);
  FLOAT_ANGLE_NORMALIZE(err_f);
  return fmaxf(fabsf(err_i), fabsf(err_f));
}

static void test_horizontal_speed_dir(void)
{
  const float max_err = 1e-3f; // rad, resolution of the int direction is 2.4e-4 rad
  const float speed[] = {0.05f, 5.f, 50.f};

  /* without a local origin the direction can not be computed from ecef, so it must not be marked as valid */
  state.ned_initialized_i = false;
  state.ned_initialized_f = false;
  struct EcefCoor_i ecef_east = {0, SPEED_BFP_OF_REAL(1.f), 0};
  stateSetSpeedEcef_i(0, &ecef_east);
  stateGetHorizontalSpeedDir_i();
  stateGetHorizontalSpeedDir_f();
  ok(!bit_is_set(state.speed_status, SPEED_HDIR_I) && !bit_is_set(state.speed_status, SPEED_HDIR_F),
     "horizontal speed direction from ecef is not valid without a local origin");

  /* at lat = lon = 0: north = ecef z, east = ecef y, up = ecef x */
  struct LlaCoor_i lla0 = {0, 0, 0};
  struct LtpDef_i ltp = {0};
  ltp_def_from_lla_i(&ltp, &lla0);
  stateSetLocalOrigin_i(0, &ltp);

  for (int i = 0; i < 3; i++) {
    for (int int_first = 0; int_first < 2; int_first++) {
      float err_ned_i = 0.f, err_enu_i = 0.f, err_ecef_i = 0.f;
      float err_ned_f = 0.f, err_enu_f = 0.f, err_ecef_f = 0.f;

      /* all around the compass, including north, east, south and west */
      for (int deg = 0; deg < 360; deg += 5) {
        const float ref = RadOfDeg((float)deg);
        struct NedCoor_f ned_f = {speed[i] * cosf(ref), speed[i] * sinf(ref), 2.f};
        struct EnuCoor_f enu_f;
        VECT3_ENU_OF_NED(enu_f, ned_f);
        struct EcefCoor_f ecef_f = {-ned_f.z, ned_f.y, ned_f.x};
        struct NedCoor_i ned_i;
        SPEEDS_BFP_OF_REAL(ned_i, ned_f);
        struct EnuCoor_i enu_i;
        SPEEDS_BFP_OF_REAL(enu_i, enu_f);
        struct EcefCoor_i ecef_i;
        SPEEDS_BFP_OF_REAL(ecef_i, ecef_f);

        HORIZONTAL_SPEED_DIR_ERROR(err_ned_i, stateSetSpeedNed_i, &ned_i, ref, int_first);
        HORIZONTAL_SPEED_DIR_ERROR(err_enu_i, stateSetSpeedEnu_i, &enu_i, ref, int_first);
        HORIZONTAL_SPEED_DIR_ERROR(err_ecef_i, stateSetSpeedEcef_i, &ecef_i, ref, int_first);
        HORIZONTAL_SPEED_DIR_ERROR(err_ned_f, stateSetSpeedNed_f, &ned_f, ref, int_first);
        HORIZONTAL_SPEED_DIR_ERROR(err_enu_f, stateSetSpeedEnu_f, &enu_f, ref, int_first);
        HORIZONTAL_SPEED_DIR_ERROR(err_ecef_f, stateSetSpeedEcef_f, &ecef_f, ref, int_first);
      }

      const char *order = int_first ? "int" : "float";
      ok(err_ned_i < max_err, "direction from ned_i at %.2f m/s, %s first: error %.5f rad", speed[i], order, err_ned_i);
      ok(err_enu_i < max_err, "direction from enu_i at %.2f m/s, %s first: error %.5f rad", speed[i], order, err_enu_i);
      ok(err_ecef_i < max_err, "direction from ecef_i at %.2f m/s, %s first: error %.5f rad", speed[i], order, err_ecef_i);
      ok(err_ned_f < max_err, "direction from ned_f at %.2f m/s, %s first: error %.5f rad", speed[i], order, err_ned_f);
      ok(err_enu_f < max_err, "direction from enu_f at %.2f m/s, %s first: error %.5f rad", speed[i], order, err_enu_f);
      ok(err_ecef_f < max_err, "direction from ecef_f at %.2f m/s, %s first: error %.5f rad", speed[i], order, err_ecef_f);
    }
  }
}

int main()
{
  note("\n *** running state interface tests ***");
  plan(67);

  stateInit();

  test_pos_lla_i();
  test_horizontal_speed_norm();
  test_horizontal_speed_dir();

  done_testing();
}
