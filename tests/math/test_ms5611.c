/*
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
 * @file test_ms5611.c
 * @brief Temperature and pressure of the MS5611 and MS5607 barometers.
 *
 * PROM values, D1 and the first D2 of each sensor are the example in its
 * datasheet. The cold values follow from the datasheet's formulas.
 */

#include "tap.h"
#include "peripherals/ms5611.h"

static void check(const char *name, bool (*calc)(struct Ms5611Data *), struct Ms5611Data ms,
                  uint32_t d2, int32_t temperature, uint32_t pressure)
{
  ms.d2 = d2;
  bool valid = calc(&ms);
  ok(valid && ms.temperature == temperature && ms.pressure == pressure,
     "%s D2=%u: %d (expected %d) 0.01 degC, %u (expected %u) Pa", name, (unsigned)d2,
     (int)ms.temperature, (int)temperature, (unsigned)ms.pressure, (unsigned)pressure);
}

int main(void)
{
  const struct Ms5611Data ms5611 = {.c = {0, 40127, 36924, 23317, 23282, 33464, 28312}, .d1 = 9085466};
  const struct Ms5611Data ms5607 = {.c = {0, 46372, 43981, 29059, 27842, 31553, 28165}, .d1 = 6465444};

  plan(6);
  check("MS5611", ms5611_calc, ms5611, 8569150, 2007, 100009);
  check("MS5611", ms5611_calc, ms5611, 8000000, -61, 95989);
  check("MS5611", ms5611_calc, ms5611, 7500000, -2129, 91910);
  check("MS5607", ms5607_calc, ms5607, 8077636, 2000, 110002);
  check("MS5607", ms5607_calc, ms5607, 7500000, -94, 105063);
  check("MS5607", ms5607_calc, ms5607, 7000000, -2157, 100348);
  done_testing();
}
