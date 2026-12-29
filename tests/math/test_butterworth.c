/*
 * This file is part of Paparazzi.
 * Released under the GNU General Public License, version 2 or later.
 * See COPYING for details.
 */

#include "tap.h"
#include "filters/low_pass_filter.h"

int main(void)
{
  plan(2);

  const float cutoff = 10.0f;
  const int samples_per_cycle = 40;
  const float dt = 1.0f / (cutoff * samples_per_cycle);
  Butterworth4LowPass filter;
  Butterworth4LowPass_int filter_int;
  init_butterworth_4_low_pass(&filter, 1.0f / (2.0f * M_PI * cutoff), dt, 0.0f);
  init_butterworth_4_low_pass_int(&filter_int, cutoff, dt, 0);

  // Let the filters settle, then compare power over one full cycle at the cutoff.
  float input_power = 0.0f, output_power = 0.0f, output_power_int = 0.0f;
  const int warmup_cycles = 9;
  for (int cycle = 0; cycle <= warmup_cycles; cycle++) {
    for (int i = 0; i < samples_per_cycle; i++) {
      int32_t input = lroundf(5000.0f * sinf(2.0f * M_PI * i / samples_per_cycle));
      float output = update_butterworth_4_low_pass(&filter, input);
      float output_int = update_butterworth_4_low_pass_int(&filter_int, input);
      if (cycle == warmup_cycles) {
        input_power += input * input;
        output_power += output * output;
        output_power_int += output_int * output_int;
      }
    }
  }

  float ratio = output_power / input_power;
  float ratio_int = output_power_int / input_power;
  ok(fabsf(ratio - 0.5f) < 0.001f, "Fourth-order cutoff power ratio (float): %f", ratio);
  // The fixed-point implementation also approximates the frequency transform.
  ok(fabsf(ratio_int - 0.5f) < 0.015f, "Fourth-order cutoff power ratio (fixed point): %f", ratio_int);

  done_testing();
}
