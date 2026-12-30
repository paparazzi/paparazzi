/*
 * This file is part of Paparazzi.
 * Released under the GNU General Public License, version 2 or later.
 * See COPYING for details.
 */

/**
 * @file test_pprz_stat.c
 * @brief Variance and covariance, also of large values with a small spread (pressure in Pa).
 */

#include "tap.h"
#include "math/pprz_stat.h"

#define MANY 65536

int main(void)
{
  float p1[] = {101320, 101322, 101324, 101326, 101328};
  float p2[] = {90003, 90002, 90001, 90000, 89999};
  int32_t i1[] = {101320, 101322, 101324, 101326, 101328};
  int32_t i2[] = {90003, 90002, 90001, 90000, 89999};
  int32_t low[] = {INT32_MIN, INT32_MIN + 3}, high[] = {INT32_MAX, INT32_MAX - 3};
  int32_t wide[] = {-1600000000, 1600000000, 1600000000, 1600000000};
  int32_t step[] = {0, 1, 1, 1};
  int32_t first[] = {10002, 0, 0, 0}, last[] = {0, 0, 0, 3};
  int32_t up[] = {0, 3}, down[] = {3, 0};
  float small[] = {-0.5f, 0.25f, 1.f, 0.25f};
  float rounded[] = {16777216, 16777216, 16777216, 16777220};
  float spike[10] = {8e18f};
  static float many[MANY];
  for (int i = 0; i < MANY; i++) {
    many[i] = i % 2;
  }

  plan(17);
  // large values
  cmp_ok((int)(variance_f(p1, 5) * 100.f), "==", 800, "variance_f of a pressure");
  cmp_ok((int)(covariance_f(p1, p2, 5) * 100.f), "==", -400, "covariance_f of two pressures");
  cmp_ok(variance_i(i1, 5), "==", 8, "variance_i of a pressure");
  cmp_ok(covariance_i(i1, i2, 5), "==", -4, "covariance_i of two pressures");
  cmp_ok(variance_i(low, 2), "==", 2, "variance_i close to INT32_MIN");
  cmp_ok(variance_i(high, 2), "==", 2, "variance_i close to INT32_MAX");
  cmp_ok(covariance_i(wide, step, 4), "==", 600000000, "covariance_i of a difference above INT32_MAX");
  ok(variance_f(rounded, 4) == 3.f, "variance_f with a rounded mean");
  ok(variance_f(many, MANY) == 0.25f, "variance_f of %d elements", MANY);
  ok(variance_f(spike, 10) > 5e36f && variance_f(spike, 10) < 6e36f, "variance_f of one huge value");
  cmp_ok(variance_i(first, 4), "==", 18757500, "variance_i of a large first value");

  // small values, the integer result is truncated
  ok(variance_f(small, 4) == 0.28125f, "variance_f of small values");
  cmp_ok(variance_i(up, 2), "==", 2, "variance_i of small values");
  cmp_ok(variance_i(last, 4), "==", 1, "variance_i with a truncated mean");
  cmp_ok(covariance_i(up, down, 2), "==", -2, "covariance_i of small values");
  ok(variance_f(p1, 1) == 0.f && variance_i(i1, 1) == 0, "one element");
  ok(variance_f(p1, 0) == 0.f && variance_i(i1, 0) == 0, "no elements");
  done_testing();
}
